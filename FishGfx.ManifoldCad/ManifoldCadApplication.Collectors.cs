using FishGfx.Cad;
using FishGfx.Im3d;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private void AddCollector(IReadOnlyList<Guid> eligible)
	{
		if (eligible == null || eligible.Count < 2)
		{
			ui.SetStatus("Add at least two unbound runners before creating a collector.", true);
			return;
		}
		if (!project.TryCreateCollectorSystem(
			eligible,
			CollectorLayoutPreset.Radial,
			null,
			evaluations,
			out CadCollectorSystem system,
			out string error
		))
		{
			ui.SetStatus(error, true);
			return;
		}
		project.SetActiveCollector(system.Id);
		project.SetActiveRunner(system.Inlets[0].Binding.RunnerId);
		viewport.SetActiveRunner(ActiveRunner.Id);
		RegenerateCollectorSystem(system);
		RefreshUi();
	}

	private void DeleteActiveCollector()
	{
		CadCollectorSystem system = project.ActiveCollectorSystem;
		if (system == null)
		{
			return;
		}
		WaitForRegeneration();
		Guid[] members = system.Inlets.Select(inlet => inlet.Binding.RunnerId).ToArray();
		if (!project.TryDeleteCollectorSystem(system.Id, evaluations, out string error))
		{
			ui.SetStatus(error, true);
			return;
		}
		document.RemoveCollectorSystemAsync(system.Id).GetAwaiter().GetResult();
		viewport.RemoveRunner(system.Id);
		foreach (Guid runnerId in members)
		{
			CadRunner runner = project.Runners.Single(item => item.Id == runnerId);
			RegenerateRunner(runner);
		}
		RefreshUi();
	}

	private void RenameCollector(string name)
	{
		CadCollectorSystem active = project.ActiveCollectorSystem;
		if (active == null
			|| string.IsNullOrWhiteSpace(name)
			|| string.Equals(active.Name, name.Trim(), StringComparison.Ordinal))
		{
			return;
		}
		WaitForRegeneration();
		CollectorSystemTransaction transaction = CollectorSystemTransaction.Begin(project);
		if (!transaction.TryRename(active.Id, name, out string error)
			|| !transaction.Commit(out error))
		{
			ui.SetStatus(error, true);
			RefreshUi();
			return;
		}
		CadCollectorSystem renamed = project.CollectorSystems.Single(system => system.Id == active.Id);
		try
		{
			document.RenameCollectorSystemAsync(renamed).GetAwaiter().GetResult();
			ui.SetStatus($"Renamed collector to {renamed.Name}.");
		}
		catch (Exception exception)
		{
			ui.SetStatus($"Collector renamed in project, but exact document metadata failed: {exception.Message}", true);
		}
		RefreshUi();
	}

	private void ApplyCollectorPreset(CollectorLayoutPreset preset)
	{
		CadCollectorSystem system = project.ActiveCollectorSystem;
		if (system == null)
		{
			ui.SetStatus("Select a collector system before applying a layout preset.", true);
			return;
		}
		CollectorSystemTransaction transaction = CollectorSystemTransaction.Begin(project);
		if (!transaction.TryApplyPreset(system.Id, preset, evaluations, out string error)
			|| !transaction.Commit(out error))
		{
			ui.SetStatus(error, true);
			return;
		}
		if (preset == CollectorLayoutPreset.Radial) project.SetActiveCollector(system.Id);
		RegenerateCollectorSystem(project.CollectorSystems.Single(item => item.Id == system.Id));
		RefreshUi();
	}

	private void SelectCollector(Guid systemId)
	{
		DiscardCollectorDraft();
		DiscardPartDraft();
		CadCollectorSystem system = project.CollectorSystems.FirstOrDefault(item => item.Id == systemId);
		if (system == null)
		{
			return;
		}
		project.SetActiveCollector(system.Id);
		nodeCanvas.ClearSelection();
		selectedPart = null;
		selectedMate = null;
		RefreshUi();
	}

	private void SelectCollectorInlet(Guid inletId)
	{
		DiscardCollectorDraft();
		DiscardPartDraft();
		CadCollectorSystem system = project.CollectorSystems.FirstOrDefault(candidate =>
			candidate.Inlets.Any(inlet => inlet.Id == inletId));
		if (system == null)
		{
			return;
		}
		CadCollectorInlet inlet = system.Inlets.Single(item => item.Id == inletId);
		project.SetActiveCollector(system.Id, inlet.Id);
		selectedPart = null;
		selectedMate = null;
		SelectRunner(inlet.Binding.RunnerId);
	}

	private void TransformSelection(CadPoint3 translation, CadPoint3 euler)
	{
		CadCollectorSystem active = project.ActiveCollectorSystem;
		if (active == null)
		{
			TransformPart(translation, euler);
			return;
		}
		CadQuaternion rotation = CadQuaternion.FromEulerDegrees(euler);
		CadFrame frame = new(
			translation,
			rotation.Rotate(new CadPoint3(1, 0, 0)),
			rotation.Rotate(new CadPoint3(0, 1, 0))
		);
		CollectorSystemTransaction transaction = CollectorSystemTransaction.Begin(project);
		Guid? inletId = project.View.ActiveCollectorInletId;
		if (!transaction.TryUpdateConstrainedGeometry(
			active.Id,
			system =>
			{
				if (inletId.HasValue)
				{
					system.Inlets.Single(inlet => inlet.Id == inletId.Value).LocalFrame = frame;
					system.RecalculateBranchPaths();
				}
				else
				{
					if (system.CompactRadial) system.OutletFrame = frame;
					else system.SetOutletFramePreservingWorldInlets(frame);
				}
			},
			evaluations,
			out string error
		) || !transaction.Commit(out error))
		{
			ui.SetStatus(error, true);
			return;
		}
		RegenerateCollectorSystem(project.CollectorSystems.Single(system => system.Id == active.Id));
		RefreshUi();
	}

	private void BeginGizmoDraft(Im3dPose _)
	{
		if (builder.Routing is { } route) { route.BeforeDrag = route.Layout.OutletFrame; return; }
		if (project.ActiveCollectorSystem != null)
		{
			EnsureCollectorDraft();
			return;
		}
		if (selectedPart == null)
		{
			return;
		}

		partDraft ??= new PartTransformDraftState(selectedPart);
		viewport.SetPartDraft(selectedPart, partDraft.OriginalTransform, partDraft.Transform);
		viewport.MarkAffectedGeometryStale(project, selectedPart.Id);
		viewport.UpdatePartAttachedPreviews(
			project,
			evaluations,
			selectedPart.Id,
			partDraft.OriginalTransform,
			partDraft.Transform);
	}

	private void PreviewGizmoPose(Im3dPose pose)
	{
		if (builder.Routing is { } route)
		{
			route.Invalidate();
			route.Layout.OutletFrame = CadViewport.ToCadFrame(pose);
			return;
		}
		if (project.ActiveCollectorSystem != null)
		{
			CollectorDraftState draft = EnsureCollectorDraft();
			draft.Frame = CadViewport.ToCadFrame(pose);
			viewport.SetSelectedFrame(draft.SystemId, draft.InletId, draft.Frame);
			if (ui.InspectorOpen)
			{
				var system = project.ActiveCollectorSystem;
				var inlet = system.Inlets.FirstOrDefault(i => i.Id == draft.InletId);
				var local = inlet == null ? draft.Frame : draft.Frame.RelativeTo(system.OutletFrame);
				ui.SetCollector(system, inlet, local.Origin, local.ToEulerDegrees());
			}
			return;
		}
		if (selectedPart == null)
		{
			return;
		}

		partDraft ??= new PartTransformDraftState(selectedPart);
		partDraft.Transform = new CadTransform(
			CadPoint3.FromVector3(pose.Position),
			CadViewport.ToCadQuaternion(pose.Rotation));
		viewport.SetPartDraft(selectedPart, partDraft.OriginalTransform, partDraft.Transform);
		viewport.UpdatePartAttachedPreviews(project, evaluations, selectedPart.Id, partDraft.OriginalTransform, partDraft.Transform);
		ui.SetPart(
			selectedPart,
			partDraft.Transform.Translation,
			partDraft.Transform.Rotation.ToEulerDegrees());
	}

	private void CommitGizmoDraft(Im3dPose pose)
	{
		if (builder.Routing is { } route) { route.BeforeDrag = null; StartRouting(); return; }
		PreviewGizmoPose(pose);
		if (project.ActiveCollectorSystem != null)
		{
			UpdateCollectorDraftPreview(collectorDraft);
			CommitCollectorDraft();
			return;
		}

		CommitPartDraft();
	}

	private CollectorDraftState EnsureCollectorDraft()
	{
		CadCollectorSystem system = project.ActiveCollectorSystem
			?? throw new InvalidOperationException("No collector system is selected.");
		Guid? inletId = project.View.ActiveCollectorInletId;
		if (collectorDraft?.SystemId == system.Id && collectorDraft.InletId == inletId)
		{
			return collectorDraft;
		}
		CadCollectorInlet inlet = inletId.HasValue
			? system.Inlets.Single(item => item.Id == inletId.Value)
			: null;
		CadFrame frame = inlet == null ? system.OutletFrame : system.GetWorldInletFrame(inlet);
		collectorDraft = new CollectorDraftState(system.Id, inletId, frame);
		viewport.MarkRunnerStale(system.Id);
		return collectorDraft;
	}

	private void UpdateCollectorDraftPreview(CollectorDraftState draft)
	{
		viewport.SetSelectedFrame(draft.SystemId, draft.InletId, draft.Frame);
		CadCollectorSystem system = project.CollectorSystems.Single(
			item => item.Id == draft.SystemId);
		CadFrame outletFrame = draft.InletId.HasValue ? system.OutletFrame : draft.Frame;
		if (system.CompactRadial)
		{
			draft.IsFeasible = true;
			ui.SetCollector(system,null,draft.Frame.Origin,draft.Frame.ToEulerDegrees());
			return;
		}
		Dictionary<Guid, CadCollectorBranchPath> previousPaths =
			draft.BranchPaths.ToDictionary(pair => pair.Key, pair => pair.Value);
		draft.BranchPaths.Clear();
		draft.IsFeasible = true;
		draft.Diagnostic = null;
		foreach (CadCollectorInlet branchInlet in system.Inlets)
		{
			CadFrame inletFrame = branchInlet.Id == draft.InletId
				? draft.Frame
				: outletFrame.Compose(branchInlet.LocalFrame);
			double outerRadius = branchInlet.BranchOuterRadiusMillimetres;
			if (branchInlet.Binding != null
				&& evaluations.TryGetValue(
					branchInlet.Binding.RunnerId,
					out RunnerEvaluationResult evaluatedRunner
				)
				&& evaluatedRunner.Success)
			{
				outerRadius = evaluatedRunner.Chain.ActiveProfile
					.ApproximateOuterRadiusMillimetres;
			}
			CadCollectorBranchPath path = CadCollectorBranchSolver.Solve(
				inletFrame,
				outletFrame,
				outerRadius,
				branchInlet.BranchStartHandleLength,
				system.BranchEndHandleLength,
				previousPaths.TryGetValue(branchInlet.Id, out CadCollectorBranchPath previousPath)
					? previousPath
					: branchInlet.BranchPath
			);
			draft.BranchPaths[branchInlet.Id] = path;
			if (!path.IsFeasible)
			{
				draft.IsFeasible = false;
				draft.Diagnostic ??= $"{branchInlet.Name}: {path.Diagnostic}";
			}
		}
		viewport.SetCollectorDraft(
			system,
			draft.InletId,
			draft.Frame,
			!draft.IsFeasible,
			evaluations,
			draft.BranchPaths
		);
		CadCollectorInlet inlet = draft.InletId.HasValue
			? system.Inlets.Single(item => item.Id == draft.InletId.Value)
			: null;
		CadFrame inspectorFrame = inlet == null
			? draft.Frame
			: draft.Frame.RelativeTo(system.OutletFrame);
		ui.SetCollector(
			system,
			inlet,
			inspectorFrame.Origin,
			inspectorFrame.ToEulerDegrees()
		);
		if (!draft.IsFeasible)
		{
			ui.SetStatus(draft.Diagnostic, true);
		}
		else
		{
			ui.SetStatus($"{system.Name}: branch preview ready; exact geometry is stale.");
		}
	}

	private void CommitCollectorDraft()
	{
		CollectorDraftState draft = collectorDraft;
		if (draft == null)
		{
			return;
		}
		collectorDraft = null;
		CollectorSystemTransaction transaction = CollectorSystemTransaction.Begin(project);
		if (!transaction.TryUpdateConstrainedGeometry(
			draft.SystemId,
			system =>
			{
				if (draft.InletId.HasValue)
				{
					system.Inlets.Single(inlet => inlet.Id == draft.InletId.Value).LocalFrame =
						draft.Frame.RelativeTo(system.OutletFrame);
				}
				else
				{
					// The viewport Move tool moves the complete collector as a rigid unit.
					// Numeric outlet editing still preserves world-space inlets.
					system.OutletFrame = draft.Frame;
				}
				foreach (CadCollectorInlet inlet in system.Inlets)
				{
					if (draft.BranchPaths.TryGetValue(
						inlet.Id,
						out CadCollectorBranchPath path
					))
					{
						inlet.BranchOuterRadiusMillimetres = path.OuterRadiusMillimetres;
						if (draft.InletId.HasValue)
						{
							inlet.BranchPath = path.DeepClone();
						}
					}
				}
				system.IsResolved = draft.IsFeasible;
				system.Diagnostic = draft.IsFeasible ? null : draft.Diagnostic;
			},
			evaluations,
			out string error
		) || !transaction.Commit(out error))
		{
			ui.SetStatus(error, true);
			RefreshUi();
			return;
		}
		RegenerateCollectorSystem(project.CollectorSystems.Single(system => system.Id == draft.SystemId));
		RefreshUi();
	}

	private bool CancelCollectorDraft()
	{
		if (collectorDraft == null)
		{
			return false;
		}
		Guid systemId = collectorDraft.SystemId;
		collectorDraft = null;
		RestoreCollectorVisualFreshness(systemId);
		RefreshUi();
		return true;
	}

	private bool CancelGizmoDraft()
	{
		if (builder.Routing is { BeforeDrag: { } prior } route)
		{
			route.Layout.OutletFrame = prior;
			route.BeforeDrag = null;
			viewport.SetSelectedFrame(route.Layout.Id,null,prior);
			return true;
		}
		bool cancelled = CancelCollectorDraft();
		if (partDraft == null)
		{
			return cancelled;
		}

		Guid partId = partDraft.PartId;
		partDraft = null;
		viewport.RestoreAffectedGeometryFreshness(project, partId);
		viewport.ClearPartDraft();
		RefreshUi();
		return true;
	}

	private void DiscardCollectorDraft()
	{
		if (collectorDraft != null)
		{
			RestoreCollectorVisualFreshness(collectorDraft.SystemId);
			collectorDraft = null;
		}
	}

	private void RestoreCollectorVisualFreshness(Guid systemId)
	{
		CadCollectorSystem system = project.CollectorSystems.FirstOrDefault(item => item.Id == systemId);
		if (system?.ExactBuild.IsCurrent == true)
		{
			viewport.MarkRunnerCurrent(systemId);
		}
		else
		{
			viewport.MarkRunnerStale(systemId);
		}
	}

	private void DiscardPartDraft()
	{
		if (partDraft == null)
		{
			return;
		}

		Guid partId = partDraft.PartId;
		partDraft = null;
		viewport.RestoreAffectedGeometryFreshness(project, partId);
		viewport.ClearPartDraft();
	}

	private void ChangeCollectorOutlet(CollectorOutletKind kind)
	{
		var active = project.ActiveCollectorSystem;
		if (active?.CompactRadial != true || active.OutletKind == kind) return;
		var edit = CollectorSystemTransaction.Begin(project);
		// Changing just the outlet keeps the sealing plane, inlet frames and user-edited handles.
		if (!edit.TryUpdate(active.Id, system =>
		{
			system.OutletKind = kind;
			CompactCollector.Pack(system, CollectorProfiles(system));
			system.RecalculateBranchPaths();
		}, out var error) || !edit.Commit(out error))
			ui.SetStatus(error,true);
		else RegenerateCollectorSystem(project.ActiveCollectorSystem);
		RefreshUi();
	}

	private void ChangeCollectorParameter(int index, double value)
	{
		CadCollectorSystem active = project.ActiveCollectorSystem;
		if (active == null || !double.IsFinite(value))
		{
			return;
		}
		Guid? inletId = project.View.ActiveCollectorInletId;
		if (active.CompactRadial)
		{
			if (index is < 0 or > 3) return;
			var edit = CollectorSystemTransaction.Begin(project);
			if (!edit.TryUpdateConstrainedGeometry(active.Id, system =>
			{
				if (index == 0)
				{
					system.AutoLength = value == 0;
					if (!system.AutoLength) system.MergeLength = value;
				}
				else if (index == 1) system.InletClearance = value;
				else if (index == 2) system.OutletProfile = system.OutletProfile with { WallThicknessMillimetres = value };
				CompactCollector.Pack(system, CollectorProfiles(system), entryDegrees: index == 3 ? value : null);
			},evaluations,out string failure) || !edit.Commit(out failure))
				ui.SetStatus(failure,true);
			else RegenerateCollectorSystem(project.ActiveCollectorSystem);
			RefreshUi();
			return;
		}
		if (!inletId.HasValue && index == 2)
		{
			RefreshUi();
			return;
		}
		CollectorSystemTransaction transaction = CollectorSystemTransaction.Begin(project);
		if (!transaction.TryUpdate(
			active.Id,
			system =>
			{
				bool recalculateBranchPaths = false;
				if (inletId.HasValue)
				{
					CadCollectorInlet inlet = system.Inlets.Single(item => item.Id == inletId.Value);
					recalculateBranchPaths = true;
					switch (index)
					{
						case 0:
							inlet.MergeStation = value;
							break;
						case 1:
							inlet.BranchStartHandleLength = value;
							break;
						case 2:
							inlet.ClockingTransitionLength = value;
							break;
					}
				}
				else
				{
					switch (index)
					{
						case 0:
							system.BranchEndHandleLength = value;
							recalculateBranchPaths = true;
							break;
						case 1:
							system.OutletTransitionSetback = value;
							break;
					}
				}
				if (recalculateBranchPaths)
				{
					system.RecalculateBranchPaths();
				}
			},
			out string error
		) || !transaction.Commit(out error))
		{
			ui.SetStatus(error, true);
			RefreshUi();
			return;
		}
		RegenerateCollectorSystem(project.CollectorSystems.Single(system => system.Id == active.Id));
		RefreshUi();
	}

	private RunnerSectionProfile[] CollectorProfiles(CadCollectorSystem system)
	{
		return system.Inlets.Select(i =>
		{
			var runner = project.Runners.Single(r => r.Id == i.Binding.RunnerId);
			var plan = project.PlanRunner(runner);
			if (!plan.Success) throw new InvalidOperationException(string.Join(" ",plan.Diagnostics.Select(d => d.Message)));
			return plan.Features[^1].OutputProfile;
		}).ToArray();
	}

	private void RegenerateCollectorSystem(
		CadCollectorSystem system,
		bool exactBuild = false
	)
	{
		bool synchronous = autoMode && !autoBuilder;
		QueueCollectorRegeneration(system, exactBuild || synchronous);
		if (synchronous) WaitForRegeneration();
	}
}
