using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private void SaveProject(string path)
	{
		TryOperation(() =>
		{
			try { EnsureFinishedMetal(); }
			catch (Exception error)
			{
				throw new InvalidOperationException(
					$"Project not saved. Use File > Save Draft to keep edits. {error.Message}",error);
			}
			SaveArchive(path);
			ui.SetStatus($"Saved {Path.GetFileName(path)} atomically.");
		});
	}

	private void SaveDraft(string path)
	{
		TryOperation(() =>
		{
			WaitForRegeneration();
			SaveArchive(path, true);
			ui.SetStatus(
				$"Saved draft {Path.GetFileName(path)} with previous exact geometry marked stale."
			);
		});
	}

	private void SaveArchive(string path, bool draft = false)
	{
		if (project.View.Reference is { } reference && !string.IsNullOrEmpty(reference.SourcePath))
			reference.RelativePath = Path.GetRelativePath(Path.GetDirectoryName(Path.GetFullPath(path)), reference.SourcePath);
		foreach(var id in project.View.Turbos.Keys.ToArray())
			if(!project.CollectorSystems.Any(c=>c.Id==id)) project.View.Turbos.Remove(id);
		viewport.CaptureView(project.View);
		nodeCanvas.CaptureView(project.View);
		string temporary = Path.Combine(Path.GetTempPath(), $"fishgfx-{Guid.NewGuid():N}.xbf");
		try
		{
			document.SaveXcafAsync(temporary).GetAwaiter().GetResult();
			CadProjectArchive.Save(
				path,
				project,
				File.ReadAllBytes(temporary),
				draft
			);
			RememberProject(path);
		}
		finally
		{
			File.Delete(temporary);
		}
	}

	private void NewProject()
	{
		WaitForRegeneration();
		// Allocate the replacement before discarding the current model. The scan
		// renderer and its source index are independent of the native document.
		var fresh = new ManifoldProject();
		var replacement = CadDocument.CreateAsync().GetAwaiter().GetResult();
		var old = document;
		try
		{
			SwitchTool(BuildTool.Select);
			builder.GraphOpen = false;
			if (ui.ModelOpen) ui.ToggleModel();
			viewport.CaptureView(fresh.View);
			if (project.View.Reference is { } reference)
			{
				fresh.View.Reference = reference with { };
				if (currentScan != null) currentScan.State = fresh.View.Reference;
			}
		}
		catch
		{
			replacement.Dispose();
			throw;
		}
		document = replacement;
		old.Dispose();
		ResetProjectState(fresh);
		RememberProject(null);
		nodeCanvas.RestoreView(project.View);
		RefreshUi();
		ui.SetStatus("New project. Choose File > Import STEP to load a flange.");
	}

	private void ResetProjectState(ManifoldProject next)
	{
		afterBuild = null;
		CancelTurboDrag();
		ui.FinishAngle(true);
		if(ui.TurboOpen) ui.Inspect(false);
		turboScan.Dispose();
		viewport.Turbos=[];
		viewport.TurboHits=[];
		ClearFinish();
		partTopology.Clear();
		Interlocked.Increment(ref projectEpoch);
		while (mainThreadActions.TryDequeue(out _)) { }
		CancelProposal();
		if (builder.Routing != null) SwitchTool(BuildTool.Select);
		viewport.ClearScene();
		evaluations.Clear();
		lengthRadii.Clear();
		firstRunner=0;
		lastRunnerClick=-1;
		runnerBuildErrors.Clear();
		hasSelectedTopology = false;
		selectedTopology = null;
		selectedPart = null;
		selectedMate = null;
		evaluation = null;
		collectorDraft = null;
		partDraft = null;
		curveHistory.Clear();
		viewport.EndBezierDraft();
		viewport.Isolated = null;
		curveDrag = null;
		curveSession = null;
		project = next;
	}

	private void OpenProject(string path)
	{
		TryOperation(() =>
		{
			WaitForRegeneration();
			CadProjectPackage package = CadProjectArchive.Load(path);
			string temporary = Path.Combine(Path.GetTempPath(), $"fishgfx-{Guid.NewGuid():N}.xbf");

			try
			{
				File.WriteAllBytes(temporary, package.ModelDocument);
				document.LoadXcafAsync(temporary).GetAwaiter().GetResult();
			}
			finally
			{
				File.Delete(temporary);
			}

			RemoveScan();
			ui.ShowReference(false);
			ResetProjectState(package.Project);
			RestoreResolvedMateSelectorsAsync(document, project)
				.GetAwaiter()
				.GetResult();
			selectedPart = project.Parts.FirstOrDefault();
			selectedMate = project.Mates.FirstOrDefault();

			foreach (CadPart part in project.Parts)
			{
				UploadPart(part);
			}
			var hidden = new HashSet<Guid>();
			foreach (CadCollectorSystem system in project.CollectorSystems)
			{
				try
				{
					CadTessellation stored = document.TessellateCollectorSystemAsync(
						system.Id,
						InteractiveLinearDeflection,
						InteractiveAngularDeflection
					)
						.GetAwaiter().GetResult().Value;
					viewport.AddOrReplace(
						null,
						system.Id,
						stored,
						true,
						!system.ExactBuild.IsCurrent
					);
					foreach (CadCollectorInlet inlet in system.Inlets)
					{
						hidden.Add(inlet.Binding.RunnerId);
					}
				}
				catch (CadKernelException)
				{
					system.ExactBuild.MarkStale(system.GenerationRevision);
				}
			}
			foreach (CadRunner runner in project.Runners.Where(r => !hidden.Contains(r.Id)))
			{
				try
				{
					CadTessellation stored = document.TessellateRunnerAsync(
						runner.Id,
						InteractiveLinearDeflection,
						InteractiveAngularDeflection
					)
						.GetAwaiter().GetResult().Value;
					viewport.AddOrReplace(
						null,
						runner.Id,
						stored,
						true,
						!runner.ExactBuild.IsCurrent
					);
				}
				catch (CadKernelException)
				{
					runner.ExactBuild.MarkStale(runner.EditRevision);
				}
			}
			RestoreArchivedEvaluations();
			foreach (var runner in project.Runners)
			{
				if (!runner.ExactBuild.IsCurrent && project.GetEndpointConstraint(runner) == null &&
					evaluations.TryGetValue(runner.Id, out var restored) && restored.Success)
					viewport.AddOrReplace(null, runner.Id, viewport.PreviewMesh([restored]), true, true);
			}
			foreach (var system in project.CollectorSystems.Where(s => !s.ExactBuild.IsCurrent))
			{
				var members = system.Inlets.Select(i => evaluations.GetValueOrDefault(i.Binding.RunnerId)).ToArray();
				if (!members.All(e => e?.Success == true)) continue;
				foreach (var result in members) viewport.RemoveRunner(result.RunnerId);
				viewport.AddOrReplace(null, system.Id, viewport.PreviewMesh(members, system), true, true);
			}

			viewport.SetActiveRunner(ActiveRunner?.Id);
			viewport.RestoreView(project.View);
			nodeCanvas.RestoreView(project.View);
			RefreshUi();
			ui.SetStatus(package.ExactGeometryFresh
				&& project.Runners.All(r => r.ExactBuild.IsCurrent)
				&& project.CollectorSystems.All(c => c.ExactBuild.IsCurrent)
				? $"Opened {Path.GetFileName(path)} with current archived exact geometry."
				: $"Opened {Path.GetFileName(path)}; archived exact geometry is stale.");
			RestoreScan(path);
			RememberProject(path);
		});
	}

	internal static async Task RestoreResolvedMateSelectorsAsync(
		CadDocument document,
		ManifoldProject project,
		CancellationToken cancellationToken = default
	)
	{
		ArgumentNullException.ThrowIfNull(document);
		ArgumentNullException.ThrowIfNull(project);

		foreach (CadMate mate in project.Mates.Where(candidate => candidate.IsResolved))
		{
			await document.BindMateSelectorAsync(mate, cancellationToken);
		}
	}

	private void RestoreArchivedEvaluations()
	{
		foreach (CadRunner runner in project.Runners)
		{
			try
			{
				RunnerEvaluationResult restored = project.EvaluateRunnerAsync(document, runner)
					.GetAwaiter()
					.GetResult();
				evaluations[runner.Id] = restored;
				if (restored.Success)
				{
					runnerBuildErrors.Remove(runner.Id);
				}
				else
				{
					runnerBuildErrors[runner.Id] = string.Join(
						Environment.NewLine,
						restored.Diagnostics.Select(diagnostic => diagnostic.Message)
					);
				}
			}
			catch (Exception exception)
			{
				runnerBuildErrors[runner.Id] = exception.Message;
			}
		}
		evaluation = ActiveRunner != null
			&& evaluations.TryGetValue(ActiveRunner.Id, out RunnerEvaluationResult active)
				? active
				: null;
		foreach (CadCollectorSystem system in project.CollectorSystems)
		{
			string[] failures = system.Inlets
				.Select(inlet => inlet.Binding?.RunnerId)
				.Where(runnerId => runnerId.HasValue
					&& runnerBuildErrors.ContainsKey(runnerId.Value))
				.Select(runnerId => runnerBuildErrors[runnerId.Value])
				.Distinct(StringComparer.Ordinal)
				.ToArray();
			if (failures.Length > 0)
			{
				system.IsResolved = false;
				system.Diagnostic = string.Join(Environment.NewLine, failures);
			}
		}
	}

	private void ExportStep(string path) => ExportMetal(path,false);

	private void ExportMetal(string path,bool fit)
	{
		TryOperation(() =>
		{
			if(fit && (builder.Active || collectorDraft!=null || partDraft!=null || turboBefore!=null))
				throw new InvalidOperationException("Apply or discard pending placement before exporting.");
			bool reviewed = FinishReady;
			EnsureFinishedMetal();
			if (project.FlangeFillets && !reviewed)
			{
				ui.SetStatus($"{FinishLabel}. Review the fillets and choose {(fit?"Export Fit Study STEP":"Export STEP")} again.");
				return;
			}
			if (!CanExportProject(project, evaluations, runnerBuildErrors))
			{
				throw new InvalidOperationException(
					"Export is disabled until every runner and collector has current exact geometry."
				);
			}
			if(fit)
			{
				var poses=TurboPlacements().Where(p=>project.View.ShowTurbos && p.Settings.Visible)
					.Select(p=>new TurboFitPlacement(p.Inlet,p.Compressor,p.RodStart,p.RodEnd)).ToArray();
				document.ExportTurboFitAsync(path,project,finish,poses).GetAwaiter().GetResult();
				ui.SetStatus($"Fit study exported with {poses.Length} approximate turbo(s). Layout only.");
				return;
			}
			document.ExportManifoldStepAsync(path, project, finish).GetAwaiter().GetResult();
			ui.SetStatus(project.FlangeFillets
				? $"Exported one AP242 solid with R{finish.Radius:F1} mm fillets to {Path.GetFileName(path)}."
				: $"Exported complete AP242 assembly to {Path.GetFileName(path)}.");
		});
	}

	private void ExportGasStep(string path)
	{
		TryOperation(() =>
		{
			EnsureExactSnapshotCurrent();
			if (!CanExportProject(project, evaluations, runnerBuildErrors))
			{
				throw new InvalidOperationException(
					"Gas export is disabled until every runner and collector has current exact geometry."
				);
			}
			document.ExportGasStepAsync(path).GetAwaiter().GetResult();
			ui.SetStatus($"Exported gas-volume AP242 assembly to {Path.GetFileName(path)}.");
		});
	}

	private void ExportGasPackage(string path)
	{
		TryOperation(() =>
		{
			EnsureExactSnapshotCurrent();
			if (!CanExportProject(project, evaluations, runnerBuildErrors))
			{
				throw new InvalidOperationException(
					"CFD export is disabled until every runner and collector has current exact geometry."
				);
			}
			CadGasPackageInfo package = document.ExportGasPackageAsync(path)
				.GetAwaiter().GetResult();
			ui.SetStatus(
				$"Exported CFD gas package {Path.GetFileName(package.Path)} ({package.PackageFileHash[..12]})."
			);
		});
	}

	internal static bool CanExportRunners(
		IReadOnlyList<CadRunner> runners,
		IReadOnlyDictionary<Guid, RunnerEvaluationResult> runnerEvaluations,
		IReadOnlyDictionary<Guid, string> buildErrors
	)
	{
		ArgumentNullException.ThrowIfNull(runners);
		ArgumentNullException.ThrowIfNull(runnerEvaluations);
		ArgumentNullException.ThrowIfNull(buildErrors);

		return runners.Count > 0 && runners.All(runner =>
			runner.ExactBuild.IsCurrent
			&&
			!buildErrors.ContainsKey(runner.Id)
			&& runnerEvaluations.TryGetValue(runner.Id, out RunnerEvaluationResult result)
			&& result.Success
			&& result.RunnerId == runner.Id
			&& result.EditRevision == runner.EditRevision);
	}

	internal static bool CanExportProject(
		ManifoldProject project,
		IReadOnlyDictionary<Guid, RunnerEvaluationResult> runnerEvaluations,
		IReadOnlyDictionary<Guid, string> buildErrors
	)
	{
		ArgumentNullException.ThrowIfNull(project);
		if (!CanExportRunners(project.Runners, runnerEvaluations, buildErrors)
			|| project.Runners.Any(runner =>
				project.Mates.All(mate =>
					mate.Id != runner.StartMateId || !mate.IsResolved))
			|| project.CollectorSystems.Any(system =>
				!system.IsResolved || !system.ExactBuild.IsCurrent))
		{
			return false;
		}
		foreach (CadCollectorSystem system in project.CollectorSystems)
		{
			foreach (CadCollectorInlet inlet in system.Inlets)
			{
				if (!runnerEvaluations.TryGetValue(
					inlet.Binding.RunnerId,
					out RunnerEvaluationResult evaluation)
					|| evaluation.GenerationStamp.OwnerKind
						!= CadGenerationOwnerKind.CollectorSystem
					|| evaluation.GenerationStamp.OwnerId != system.Id
					|| evaluation.GenerationStamp.Revision != system.GenerationRevision)
				{
					return false;
				}
			}
		}
		return true;
	}

}
