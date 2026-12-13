using System.Runtime.InteropServices;
using System.Collections.Concurrent;

namespace FishGfx.Cad;

public readonly record struct TurboFitPlacement(CadFrame Inlet,CadFrame Compressor,CadPoint3 RodStart,CadPoint3 RodEnd);

public sealed class CadKernelException : Exception
{
	public CadKernelException(string operation, string message)
		: base($"{operation}: {message}")
	{
		Operation = operation;
	}

	public string Operation { get; }
}

public readonly record struct CadRevisioned<T>(long Revision, T Value);

public sealed record FlangeFinish(double Radius, double Clearance, double AddedVolume, int Port,
	string LimitingFeature, CadPoint3 Nearest, CadTessellation Mesh)
{
	internal CadDocument Owner { get; init; }
	internal ulong Generation { get; init; }
}

public sealed class CadDocument : IAsyncDisposable, IDisposable
{
	private readonly BlockingCollection<Action> queue = new();
	private readonly Thread worker;
	// Native curve evaluation is a pure function of the planned profiles, frame
	// and feature specifications. Keep only the last successful chain per runner
	// on the document worker. Native solid reuse still checks source topology.
	private sealed record EvaluatedPlan(CadFrame Frame, RunnerSectionProfile Profile,
		RunnerFeatureSpec[] Features, RunnerFeatureChain Chain);
	private readonly Dictionary<Guid, EvaluatedPlan> evaluatedPlans = new();
	private CadDocumentSafeHandle handle;
	private long revision;
	private bool disposed;

	private CadDocument()
	{
		worker = new Thread(WorkerMain)
		{
			IsBackground = true,
			Name = "FishGfx CAD document worker",
		};
		worker.Start();
	}

	public long Revision => Interlocked.Read(ref revision);

	public static async Task<CadDocument> CreateAsync(CancellationToken cancellationToken = default)
	{
		CadDocument document = new();

		try
		{
			await document.InvokeAsync(() =>
			{
				const uint requiredApiVersion = CadBuildCompatibility.NativeAbiVersion;
				uint apiVersion = NativeMethods.ApiVersion();

				if (apiVersion != requiredApiVersion)
				{
					throw new CadKernelException(
						"Initialize",
						$"Unsupported native CAD ABI version {apiVersion}; expected {requiredApiVersion}."
					);
				}

				Check(NativeMethods.DocumentCreate(out nint nativeHandle), "Create CAD document");
				document.handle = new CadDocumentSafeHandle(nativeHandle);
				return true;
			}, cancellationToken).ConfigureAwait(false);

			return document;
		}
		catch
		{
			document.Dispose();
			throw;
		}
	}

	public Task<long> ImportStepAsync(CadPart part, string path, CancellationToken cancellationToken = default)
	{
		ArgumentNullException.ThrowIfNull(part);
		ArgumentException.ThrowIfNullOrWhiteSpace(path);

		return MutateAsync(() => Check(
			NativeMethods.DocumentImportStep(handle, part.Id.ToString("D"), Path.GetFullPath(path), part.Name),
			"Import STEP"
		), cancellationToken);
	}

	public Task<long> ReplaceStepAsync(CadPart part, string path, CancellationToken cancellationToken = default)
	{
		ArgumentNullException.ThrowIfNull(part);
		ArgumentException.ThrowIfNullOrWhiteSpace(path);

		return MutateAsync(() => Check(
			NativeMethods.DocumentReplaceStep(handle, part.Id.ToString("D"), Path.GetFullPath(path), part.Name),
			"Replace STEP"
		), cancellationToken);
	}

	public Task<long> SetPartTransformAsync(CadPart part, CancellationToken cancellationToken = default)
	{
		ArgumentNullException.ThrowIfNull(part);
		NativeTransform transform = new(part.Transform);

		return MutateAsync(() => Check(
			NativeMethods.DocumentSetPartTransform(handle, part.Id.ToString("D"), in transform),
			"Set part transform"
		), cancellationToken);
	}

	public Task<CadRevisioned<IReadOnlyList<NativeTopologyDescriptor>>> GetTopologyAsync(
		Guid partId,
		CancellationToken cancellationToken = default
	)
	{
		return InvokeAsync(() =>
		{
			string id = partId.ToString("D");
			Check(NativeMethods.DocumentGetTopologyCount(handle, id, out nuint count), "Count topology");
			NativeTopologyInfo[] native = new NativeTopologyInfo[checked((int)count)];

			unsafe
			{
				fixed (NativeTopologyInfo* pointer = native)
				{
					Check(NativeMethods.DocumentCopyTopology(handle, id, pointer, count), "Read topology");
				}
			}

			NativeTopologyDescriptor[] result = native.Select(item => new NativeTopologyDescriptor(
				new CadTopologyRef(partId, item.Id, item.Kind),
				item.Center.ToManaged(),
				item.Axis.ToManaged(),
				item.Radius
			)).ToArray();

			return new CadRevisioned<IReadOnlyList<NativeTopologyDescriptor>>(
				Revision,
				Array.AsReadOnly(result)
			);
		}, cancellationToken);
	}

	internal Task<double> CommonVolumeAsync(Guid first, Guid second, CancellationToken token)
	{
		return InvokeAsync(() =>
		{
			Check(NativeMethods.DocumentCommonVolume(handle, first.ToString("D"), second.ToString("D"), out var volume),
				"Check solid interference");
			return volume;
		}, token);
	}

	internal Task<GeometryMeasurement> MeasureGeometryAsync(Guid id, CancellationToken token)
	{
		return InvokeAsync(() =>
		{
			Check(NativeMethods.DocumentMeasureGeometry(handle, id.ToString("D"), out var result), "Measure exact geometry");
			return result;
		}, token);
	}

	public Task<CadRevisioned<CadBuildMetrics>> GetBuildMetricsAsync(
		Guid ownerId,
		CancellationToken cancellationToken = default
	)
	{
		return InvokeAsync(() =>
		{
			Check(
				NativeMethods.DocumentGetBuildMetrics(
					handle,
					ownerId.ToString("D"),
					out NativeBuildMetrics metrics
				),
				"Read CAD build metrics"
			);
			return new CadRevisioned<CadBuildMetrics>(Revision, metrics.ToManaged());
		}, cancellationToken);
	}

	public Task<CadRevisioned<MateFrameResult>> GetMateFrameAsync(
		CadTopologyRef topology,
		CadPoint3 localHit,
		CancellationToken cancellationToken = default
	)
	{
		return InvokeAsync(() =>
		{
			NativePoint3 hit = new(localHit);
			Check(NativeMethods.DocumentGetMateFrame(
				handle,
				topology.PartId.ToString("D"),
				topology.TopologyId,
				in hit,
				out NativeFrame frame,
				out double radius
			), "Create mate frame");

			return new CadRevisioned<MateFrameResult>(
				Revision,
				new MateFrameResult(frame.ToManaged(), radius)
			);
		}, cancellationToken);
	}

	public Task<long> BuildRunnerAsync(
		CadRunner runner,
		RunnerEvaluationResult evaluation,
		CancellationToken cancellationToken = default
	)
	{
		if (evaluation?.GenerationStamp.OwnerKind == CadGenerationOwnerKind.CollectorSystem)
		{
			throw new ArgumentException(
				"A bound runner build requires its collector-system generation owner.",
				nameof(evaluation)
			);
		}
		return BuildRunnerCoreAsync(runner, evaluation, null, cancellationToken);
	}

	public Task<long> BeginRunnerBuildAsync(
		Guid runnerId,
		CancellationToken cancellationToken = default
	)
	{
		return MutateAsync(() => Check(
			NativeMethods.DocumentBeginRunnerBuild(handle, runnerId.ToString("D")),
			"Begin exact runner publication"
		), cancellationToken);
	}

	public Task<long> CommitRunnerBuildAsync(
		Guid runnerId,
		CancellationToken cancellationToken = default
	)
	{
		return MutateAsync(() => Check(
			NativeMethods.DocumentCommitRunnerBuild(handle, runnerId.ToString("D")),
			"Commit exact runner publication"
		), cancellationToken);
	}

	public Task<long> AbortRunnerBuildAsync(
		Guid runnerId,
		CancellationToken cancellationToken = default
	)
	{
		return MutateAsync(() => Check(
			NativeMethods.DocumentAbortRunnerBuild(handle, runnerId.ToString("D")),
			"Abort exact runner publication"
		), cancellationToken);
	}

	public Task<long> BuildRunnerAsync(
		CadRunner runner,
		RunnerEvaluationResult evaluation,
		CadCollectorSystem collectorSystem,
		CancellationToken cancellationToken = default
	)
	{
		ArgumentNullException.ThrowIfNull(collectorSystem);
		return BuildRunnerCoreAsync(runner, evaluation, collectorSystem, cancellationToken);
	}

	private Task<long> BuildRunnerCoreAsync(
		CadRunner runner,
		RunnerEvaluationResult evaluation,
		CadCollectorSystem collectorSystem,
		CancellationToken cancellationToken
	)
	{
		ArgumentNullException.ThrowIfNull(runner);
		ArgumentNullException.ThrowIfNull(evaluation);

		if (!evaluation.Success || evaluation.RunnerId != runner.Id)
		{
			throw new ArgumentException("Only a valid evaluation of the selected runner can be built.", nameof(evaluation));
		}
		if (evaluation.EditRevision != runner.EditRevision)
		{
			throw new InvalidOperationException("A stale runner evaluation cannot replace current exact geometry.");
		}
		if (evaluation.GenerationStamp.OwnerKind == CadGenerationOwnerKind.CollectorSystem
			&& (collectorSystem == null
				|| evaluation.GenerationStamp.OwnerId != collectorSystem.Id
				|| evaluation.GenerationStamp.Revision != collectorSystem.GenerationRevision))
		{
			throw new InvalidOperationException(
				"A stale collector-system runner evaluation cannot replace current exact geometry.");
		}

		long expectedEditRevision = evaluation.EditRevision;
		Guid runnerId = runner.Id;
		string runnerName = runner.Name;
		NativeRunnerFeature[] features = evaluation.Chain.Features
			.Select(NativeRunnerFeature.FromManaged)
			.ToArray();

		return MutateAsync(() =>
		{
			if (runner.EditRevision != expectedEditRevision)
			{
				throw new InvalidOperationException("A stale runner evaluation cannot replace current exact geometry.");
			}
			if (evaluation.GenerationStamp.OwnerKind == CadGenerationOwnerKind.CollectorSystem
				&& (collectorSystem == null
					|| evaluation.GenerationStamp.OwnerId != collectorSystem.Id
					|| evaluation.GenerationStamp.Revision != collectorSystem.GenerationRevision))
			{
				throw new InvalidOperationException(
					"A stale collector-system runner evaluation cannot replace current exact geometry.");
			}

			unsafe
			{
				fixed (NativeRunnerFeature* pointer = features)
				{
					Check(NativeMethods.DocumentBuildRunner(
						handle,
						runnerId.ToString("D"),
						runnerName,
						pointer,
						(nuint)features.Length
					), "Build exact runner");
				}
			}
		}, cancellationToken);
	}

	internal Task<RunnerEvaluationResult> EvaluateRunnerAsync(
		CadRunner runner,
		IReadOnlyDictionary<Guid, CadMate> mates,
		IReadOnlyDictionary<Guid, CadPart> parts,
		RunnerEndpointConstraint? endpointConstraint = null,
		CancellationToken cancellationToken = default
	)
	{
		RunnerGraphPlan plan = RunnerGraphPlanner.Plan(runner, mates, parts, endpointConstraint);
		return EvaluateRunnerAsync(runner, plan, cancellationToken);
	}

	internal Task<RunnerEvaluationResult> EvaluateRunnerAsync(
		CadRunner runner,
		RunnerGraphPlan plan,
		CancellationToken cancellationToken = default
	)
	{
		ArgumentNullException.ThrowIfNull(runner);
		ArgumentNullException.ThrowIfNull(plan);
		if (plan.RunnerId != runner.Id || plan.EditRevision != runner.EditRevision)
		{
			throw new ArgumentException(
				"The runner plan does not match the queued runner snapshot.",
				nameof(plan));
		}
		if (!plan.Success)
		{
			return Task.FromResult(new RunnerEvaluationResult
			{
				RunnerId = runner.Id,
				OutputNodeId = plan.OutputNodeId,
				EditRevision = plan.EditRevision,
				GenerationStamp = plan.GenerationStamp,
				Diagnostics = plan.Diagnostics,
			});
		}

		return InvokeAsync(() => EvaluatePlan(runner, plan), cancellationToken);
	}

	private static RunnerEvaluationResult EvaluationFailure(
		CadRunner runner,
		RunnerGraphPlan plan,
		CadKernelException exception,
		nuint evaluatedCount,
		IReadOnlyList<RunnerFeature> recoveryFeatures
	)
	{
		Guid? nodeId = evaluatedCount < (nuint)plan.Features.Count
			? plan.Features[checked((int)evaluatedCount)].NodeId
			: null;
		return new RunnerEvaluationResult
		{
			RunnerId = runner.Id,
			OutputNodeId = plan.OutputNodeId,
			EditRevision = plan.EditRevision,
			GenerationStamp = plan.GenerationStamp,
			RecoveryFeatures = recoveryFeatures,
			Diagnostics = new[]
			{
				new CadDiagnostic("RUN051", exception.Message, CadDiagnosticSeverity.Error, nodeId),
			},
		};
	}

	private RunnerEvaluationResult EvaluatePlan(CadRunner runner, RunnerGraphPlan plan)
	{
		RunnerEvaluationResult Success(RunnerFeatureChain chain) => new()
		{
			RunnerId = runner.Id,
			OutputNodeId = plan.OutputNodeId,
			EditRevision = plan.EditRevision,
			GenerationStamp = plan.GenerationStamp,
			Chain = chain,
			Diagnostics = Array.Empty<CadDiagnostic>(),
		};

		if (evaluatedPlans.TryGetValue(runner.Id, out var cached)
			&& cached.Chain.StartMateId == runner.StartMateId
			&& cached.Frame == plan.StartFrame && cached.Profile == plan.StartProfile
			&& cached.Features.SequenceEqual(plan.Features))
			return Success(cached.Chain);

		NativeRunnerFeatureSpec[] specifications = plan.Features
			.Select(NativeRunnerFeatureSpec.FromManaged)
			.ToArray();
		NativeRunnerFeature[] evaluated = new NativeRunnerFeature[specifications.Length];
		NativeFrame startFrame = new(plan.StartFrame);
		NativeRunnerProfile startProfile = NativeRunnerProfile.FromManaged(plan.StartProfile);

		nuint evaluatedCount = 0;
		CadKernelException failure = null;
		try
		{
			unsafe
			{
				fixed (NativeRunnerFeatureSpec* specificationPointer = specifications)
				fixed (NativeRunnerFeature* evaluatedPointer = evaluated)
				{
					Check(NativeMethods.EvaluateRunnerFeatures(
						in startFrame,
						in startProfile,
						specificationPointer,
						(nuint)specifications.Length,
						evaluatedPointer,
						(nuint)evaluated.Length,
						out evaluatedCount
					), "Evaluate exact runner");
				}
			}
		}
		catch (CadKernelException exception)
		{
			failure = exception;
		}

		List<RunnerFeature> features = new(evaluated.Length);
		RunnerSectionProfile activeProfile = plan.StartProfile;
		for (int index = 0; index < checked((int)evaluatedCount); ++index)
		{
			RunnerFeatureSpec specification = plan.Features[index];
			NativeRunnerFeature native = evaluated[index];
			RunnerSectionProfile outputProfile = specification.Kind == RunnerFeatureKind.LoftTransition
				? specification.OutputProfile
				: activeProfile;
			features.Add(new RunnerFeature(
				specification.NodeId,
				specification.Kind,
				native.EntryFrame.ToManaged(),
				native.ExitFrame.ToManaged(),
				activeProfile,
				outputProfile,
				native.Length,
				native.Center.ToManaged(),
				native.Radius,
				native.SweepRadians,
				native.RotationRadians,
				native.Control1.ToManaged(),
				native.Control2.ToManaged()
			));
			activeProfile = outputProfile;
		}

		if (failure != null)
		{
			// Native evaluation publishes each completed feature before advancing the count.
			// Keep its exact prefix and reconstruct only the unvalidated suffix for editing.
			var recovery = RunnerEditPreview.Complete(plan, features);
			return EvaluationFailure(runner, plan, failure, evaluatedCount, recovery);
		}

		RunnerFeatureChain chain = new(
			runner.StartMateId,
			features[^1].ExitFrame,
			activeProfile,
			features.AsReadOnly()
		);
		evaluatedPlans[runner.Id] = new(plan.StartFrame, plan.StartProfile, plan.Features.ToArray(), chain);
		return Success(chain);
	}

	public Task<long> RemoveRunnerAsync(Guid runnerId, CancellationToken cancellationToken = default)
	{
		return MutateAsync(() =>
		{
			Check(NativeMethods.DocumentRemoveRunner(handle, runnerId.ToString("D")), "Remove exact runner");
			evaluatedPlans.Remove(runnerId);
		}, cancellationToken);
	}

	public Task<long> RenameRunnerAsync(CadRunner runner, CancellationToken cancellationToken = default)
	{
		ArgumentNullException.ThrowIfNull(runner);
		return MutateAsync(() => Check(
			NativeMethods.DocumentRenameRunner(handle, runner.Id.ToString("D"), runner.Name),
			"Rename exact runner"
		), cancellationToken);
	}

	internal Task<long> BuildMembersAsync(CadCollectorSystem system,
		IReadOnlyDictionary<Guid, CadRunner> runners,
		IReadOnlyDictionary<Guid, RunnerEvaluationResult> evaluations, uint workers, CancellationToken token)
	{
		var stamp = system.GenerationStamp;
		var members = system.Inlets.Select(i => runners[i.Binding.RunnerId]).ToArray();
		var features = members.SelectMany(r => evaluations[r.Id].Chain.Features)
			.Select(NativeRunnerFeature.FromManaged).ToArray();
		return MutateAsync(() =>
		{
			if (system.GenerationStamp != stamp || members.Any(r =>
				!evaluations[r.Id].Success || evaluations[r.Id].RunnerId != r.Id ||
				evaluations[r.Id].GenerationStamp != stamp || evaluations[r.Id].EditRevision != r.EditRevision))
				throw new InvalidOperationException("Stale or invalid collector member evaluation.");
			var jobs = new NativeMemberJob[members.Length];
			try
			{
				for (int i = 0; i < members.Length; i++)
				{
					var runner = members[i];
					jobs[i].Id = Marshal.StringToCoTaskMemUTF8(runner.Id.ToString("D"));
					jobs[i].Name = Marshal.StringToCoTaskMemUTF8(runner.Name);
					jobs[i].FeatureCount = (nuint)evaluations[runner.Id].Chain.Features.Count;
				}
				unsafe
				{
					fixed (NativeMemberJob* batch = jobs)
					fixed (NativeRunnerFeature* data = features)
						Check(NativeMethods.DocumentBuildMembers(handle, batch, (nuint)jobs.Length,
							data, (nuint)features.Length, workers), "Build independent collector members");
				}
			}
			finally
			{
				foreach (var job in jobs)
				{
					Marshal.FreeCoTaskMem(job.Name);
					Marshal.FreeCoTaskMem(job.Id);
				}
			}
		}, token);
	}

	public Task<long> BuildCollectorSystemAsync(
		CadCollectorSystem system,
		IReadOnlyDictionary<Guid, RunnerEvaluationResult> memberEvaluations,
		CancellationToken cancellationToken = default
	)
	{
		return BuildCollectorCoreAsync(system, memberEvaluations, CollectorAssembly.Boolean, cancellationToken);
	}

	internal Task<long> BuildCollectorCoreAsync(CadCollectorSystem system,
		IReadOnlyDictionary<Guid, RunnerEvaluationResult> memberEvaluations, CollectorAssembly mode, CancellationToken cancellationToken)
	{
		ArgumentNullException.ThrowIfNull(system);
		ArgumentNullException.ThrowIfNull(memberEvaluations);
		if (system.Inlets.Count < 2)
		{
			throw new ArgumentException("A collector system requires at least two inlets.", nameof(system));
		}
		long expectedRevision = system.GenerationRevision;
		NativeCollectorSystemSpec specification = NativeCollectorSystemSpec.FromManaged(system);
		specification.AssemblyMode = (uint)mode;
		NativeCollectorInlet[] inlets = system.Inlets.Select(inlet =>
		{
			if (inlet.Binding == null
				|| !memberEvaluations.TryGetValue(inlet.Binding.RunnerId, out RunnerEvaluationResult evaluation)
				|| !evaluation.Success
				|| evaluation.GenerationStamp.OwnerKind != CadGenerationOwnerKind.CollectorSystem
				|| evaluation.GenerationStamp.OwnerId != system.Id
				|| evaluation.GenerationStamp.Revision != expectedRevision)
			{
				throw new ArgumentException(
					$"Collector inlet '{inlet.Name}' requires a current successful member evaluation.",
					nameof(memberEvaluations)
				);
			}
			return NativeCollectorInlet.FromManaged(
				system,
				inlet,
				evaluation.Chain.ActiveProfile,
				evaluation.Chain.Features[0].EntryFrame
			);
		}).ToArray();

		return MutateAsync(() =>
		{
			if (system.GenerationRevision != expectedRevision)
			{
				throw new InvalidOperationException(
					"A stale collector-system generation cannot replace current exact geometry.");
			}
			unsafe
			{
				fixed (NativeCollectorInlet* inletPointer = inlets)
				{
					Check(NativeMethods.DocumentBuildCollectorSystem(
						handle,
						in specification,
						inletPointer,
						(nuint)inlets.Length
					), "Build exact collector system");
				}
			}
		}, cancellationToken);
	}

	public Task<long> BeginCollectorSystemBuildAsync(
		CadCollectorSystem system,
		CancellationToken cancellationToken = default
	)
	{
		ArgumentNullException.ThrowIfNull(system);
		long expectedRevision = system.GenerationRevision;
		return MutateAsync(() =>
		{
			if (system.GenerationRevision != expectedRevision)
			{
				throw new InvalidOperationException(
					"A stale collector-system generation cannot begin staging.");
			}
			Check(
				NativeMethods.DocumentBeginCollectorSystemBuild(
					handle,
					system.Id.ToString("D"),
					checked((ulong)expectedRevision)
				),
				"Begin exact collector-system build"
			);
		}, cancellationToken);
	}

	public Task<long> AbortCollectorSystemBuildAsync(
		Guid systemId,
		long generationRevision,
		CancellationToken cancellationToken = default
	)
	{
		return MutateAsync(() => Check(
			NativeMethods.DocumentAbortCollectorSystemBuild(
				handle,
				systemId.ToString("D"),
				checked((ulong)generationRevision)
			),
			"Abort exact collector-system build"
		), cancellationToken);
	}

	public Task<long> CommitCollectorSystemBuildAsync(
		Guid systemId,
		long generationRevision,
		CancellationToken cancellationToken = default
	)
	{
		return MutateAsync(() => Check(
			NativeMethods.DocumentCommitCollectorSystemBuild(
				handle,
				systemId.ToString("D"),
				checked((ulong)generationRevision)
			),
			"Commit exact collector-system publication"
		), cancellationToken);
	}

	public Task<long> RemoveCollectorSystemAsync(
		Guid systemId,
		CancellationToken cancellationToken = default
	)
	{
		return MutateAsync(() => Check(
			NativeMethods.DocumentRemoveCollectorSystem(handle, systemId.ToString("D")),
			"Remove exact collector system"
		), cancellationToken);
	}

	public Task<long> RenameCollectorSystemAsync(
		CadCollectorSystem system,
		CancellationToken cancellationToken = default
	)
	{
		ArgumentNullException.ThrowIfNull(system);
		return MutateAsync(() => Check(
			NativeMethods.DocumentRenameCollectorSystem(
				handle,
				system.Id.ToString("D"),
				system.Name
			),
			"Rename exact collector system"
		), cancellationToken);
	}

	internal Task<long> UnbindMateSelectorAsync(Guid id) =>
		MutateAsync(() => Check(NativeMethods.DocumentUnbindTopologySelector(handle, id.ToString("D")),
			"Remove OCAF topology selector"), CancellationToken.None);

	public Task<long> BindMateSelectorAsync(CadMate mate, CancellationToken cancellationToken = default)
	{
		ArgumentNullException.ThrowIfNull(mate);

		if (!mate.Topology.HasValue)
		{
			throw new ArgumentException("An unresolved mate cannot create an OCAF selector.", nameof(mate));
		}

		CadTopologyRef topology = mate.Topology.Value;
		return MutateAsync(() => Check(
			NativeMethods.DocumentBindTopologySelector(
				handle,
				mate.Id.ToString("D"),
				topology.PartId.ToString("D"),
				topology.TopologyId
			),
			"Bind OCAF topology selector"
		), cancellationToken);
	}

	public Task<CadRevisioned<CadTessellation>> TessellatePartAsync(
		Guid partId,
		double linearDeflection = 0.1,
		double angularDeflection = Math.PI / 18,
		CancellationToken cancellationToken = default
	)
	{
		return InvokeAsync(() =>
		{
			Check(NativeMethods.DocumentTessellatePart(
				handle,
				partId.ToString("D"),
				linearDeflection,
				angularDeflection,
				out nint nativeTessellation
			), "Tessellate part");
			using CadTessellationSafeHandle tessellation = new(nativeTessellation);

			return new CadRevisioned<CadTessellation>(Revision, CopyTessellation(tessellation));
		}, cancellationToken);
	}

	public Task<CadRevisioned<CadTessellation>> TessellateRunnerAsync(
		Guid runnerId,
		double linearDeflection = 0.1,
		double angularDeflection = Math.PI / 18,
		CancellationToken cancellationToken = default
	)
	{
		return InvokeAsync(() =>
		{
			Check(NativeMethods.DocumentTessellateRunner(
				handle,
				runnerId.ToString("D"),
				linearDeflection,
				angularDeflection,
				out nint nativeTessellation
			), "Tessellate runner");
			using CadTessellationSafeHandle tessellation = new(nativeTessellation);

			return new CadRevisioned<CadTessellation>(Revision, CopyTessellation(tessellation));
		}, cancellationToken);
	}

	public Task<CadRevisioned<CadTessellation>> TessellateCollectorSystemAsync(
		Guid systemId,
		double linearDeflection = 0.1,
		double angularDeflection = Math.PI / 18,
		CancellationToken cancellationToken = default
	)
	{
		return InvokeAsync(() =>
		{
			Check(NativeMethods.DocumentTessellateCollectorSystem(
				handle,
				systemId.ToString("D"),
				linearDeflection,
				angularDeflection,
				out nint nativeTessellation
			), "Tessellate collector system");
			using CadTessellationSafeHandle tessellation = new(nativeTessellation);
			return new CadRevisioned<CadTessellation>(Revision, CopyTessellation(tessellation));
		}, cancellationToken);
	}

	public Task SaveXcafAsync(string path, CancellationToken cancellationToken = default)
	{
		return InvokeAsync(() =>
		{
			Check(NativeMethods.DocumentSaveXcaf(handle, Path.GetFullPath(path)), "Save XCAF document");
			return true;
		}, cancellationToken);
	}

	public Task<long> LoadXcafAsync(string path, CancellationToken cancellationToken = default)
	{
		return MutateAsync(() =>
		{
			Check(NativeMethods.DocumentLoadXcaf(handle, Path.GetFullPath(path)), "Load XCAF document");
			evaluatedPlans.Clear();
		}, cancellationToken);
	}

	public Task<FlangeFinish> FinishFlangeAsync(ManifoldProject project, CancellationToken token = default)
	{
		var part = project.Parts.Count == 1 ? project.Parts[0] :
			throw new InvalidOperationException("Flange fillets require exactly one imported flange.");
		var centers = project.Runners.Select(runner =>
		{
			var mate = project.Mates.Single(m => m.Id == runner.StartMateId);
			if (!mate.IsResolved || mate.PartId != part.Id || !mate.LocalFrame.HasValue)
				throw new InvalidOperationException($"Resolve the flange connection for {runner.Name}.");
			return new NativePoint3(part.Transform.TransformPoint(mate.LocalFrame.Value.Origin));
		}).ToArray();
		return InvokeAsync(() =>
		{
			Check(NativeMethods.DocumentFinishFlange(handle, centers, centers.Length, out var result, out var mesh),
				"Build flange fillets");
			using CadTessellationSafeHandle tessellation = new(mesh);
			return new FlangeFinish(result.Radius, result.Clearance, result.AddedVolume, result.Port,
				result.Feature switch { 0 => "outer edge", 1 => "window", 2 => "bolt pad", _ => "adjacent blend" },
				result.Nearest.ToManaged(), CopyTessellation(tessellation)) { Owner = this, Generation = result.Generation };
		}, token);
	}

	public Task ExportManifoldStepAsync(string path, ManifoldProject project, FlangeFinish finish, CancellationToken token = default)
	{
		if (!project.FlangeFillets) return ExportStepAsync(path, token);
		if (finish?.Owner != this || !project.Runners.All(r => r.ExactBuild.IsCurrent) ||
			!project.CollectorSystems.All(c => c.ExactBuild.IsCurrent))
			throw new InvalidOperationException("Rebuild and review flange fillets before exporting.");
		return ExportStepFileAsync(path, false, token, finish.Generation);
	}

	public Task ExportStepAsync(string path, CancellationToken cancellationToken = default)
		=> ExportStepFileAsync(path, false, cancellationToken);

	public Task ExportGasStepAsync(string path, CancellationToken cancellationToken = default)
		=> ExportStepFileAsync(path, true, cancellationToken);

	public Task ExportTurboFitAsync(string path, ManifoldProject project, FlangeFinish finish,
		IReadOnlyList<TurboFitPlacement> placements, CancellationToken token=default)
	{
		if(placements.Count==0 || !project.Runners.All(r=>r.ExactBuild.IsCurrent) ||
			!project.CollectorSystems.All(c=>c.ExactBuild.IsCurrent) || project.FlangeFillets && finish?.Owner!=this)
			throw new InvalidOperationException("Enable a G25 turbo and rebuild before exporting the fit study.");
		var poses=placements.Select(p=>new NativeTurboPlacement(new(p.Inlet),new(p.Compressor),new(p.RodStart),new(p.RodEnd))).ToArray();
		return ExportStepFileAsync(path,false,token,project.FlangeFillets?finish.Generation:null,poses);
	}

	private Task ExportStepFileAsync(string path, bool gas, CancellationToken token, ulong? finish = null,
		NativeTurboPlacement[] poses=null)
	{
		return InvokeAsync(() =>
		{
			string destination = Path.GetFullPath(path);
			string temporary = Path.Combine(Path.GetDirectoryName(destination), $".{Guid.NewGuid():N}.step");
			try
			{
				Check(poses!=null ? NativeMethods.DocumentExportTurboFit(handle,finish??0,poses,poses.Length,
					Path.Combine(AppContext.BaseDirectory,"TurboAssets"),temporary)
					: gas ? NativeMethods.DocumentExportGasStep(handle, temporary)
					: finish.HasValue ? NativeMethods.DocumentExportFinishedStep(handle, finish.Value, temporary)
					: NativeMethods.DocumentExportStep(handle, temporary), "Export STEP AP242");
				using (var stream = File.OpenRead(temporary))
				{
					Span<byte> trailer = stackalloc byte[64];
					if (stream.Length < trailer.Length) throw new InvalidDataException("Empty STEP output.");
					stream.Seek(-trailer.Length, SeekOrigin.End);
					stream.ReadExactly(trailer);
					if (trailer.IndexOf("END-ISO-10303-21;"u8) < 0) throw new InvalidDataException("Incomplete STEP output.");
				}
				token.ThrowIfCancellationRequested();
				File.Move(temporary, destination, true);
				return true;
			}
			finally { File.Delete(temporary); }
		}, token);
	}

	public Task<CadGasPackageInfo> ExportGasPackageAsync(
		string path, CancellationToken cancellationToken = default)
		=> ExportGasPackageAsync(path, null, cancellationToken);

	internal Task<CadGasPackageInfo> ExportGasPackageAsync(
		string path, Action<string> validate, CancellationToken cancellationToken)
	{
		return InvokeAsync(() =>
		{
			string manifest = CopyGasManifestJson();
			validate?.Invoke(manifest);
			string fullPath = Path.GetFullPath(path);
			string directory = Path.GetDirectoryName(fullPath)
				?? throw new ArgumentException("The package path has no parent directory.", nameof(path));
			Directory.CreateDirectory(directory);
			string stepPath = Path.Combine(
				directory,
				$".{Path.GetFileName(fullPath)}.{Guid.NewGuid():N}.step");
			try
			{
				Check(
					NativeMethods.DocumentExportGasStep(handle, stepPath),
					"Export gas STEP AP242");
				return CadGasPackageWriter.Write(fullPath, stepPath, manifest);
			}
			finally
			{
				File.Delete(stepPath);
			}
		}, cancellationToken);
	}

	private string CopyGasManifestJson()
	{
		Check(NativeMethods.DocumentGasManifest(handle, out nint json), "Read gas package manifest");
		return Marshal.PtrToStringUTF8(json) ?? throw new InvalidDataException("Missing gas manifest.");
	}

	public void Dispose()
	{
		if (disposed)
		{
			return;
		}

		Task dispose = InvokeAsync(() =>
		{
			handle?.Dispose();
			handle = null;
			return true;
		}, CancellationToken.None);
		dispose.GetAwaiter().GetResult();
		disposed = true;
		queue.CompleteAdding();
		worker.Join();
		queue.Dispose();
	}

	public ValueTask DisposeAsync()
	{
		Dispose();
		return ValueTask.CompletedTask;
	}

	private Task<long> MutateAsync(Action action, CancellationToken cancellationToken)
	{
		return InvokeAsync(() =>
		{
			action();
			return Interlocked.Increment(ref revision);
		}, cancellationToken);
	}

	private Task<T> InvokeAsync<T>(Func<T> action, CancellationToken cancellationToken)
	{
		if (disposed)
		{
			throw new ObjectDisposedException(nameof(CadDocument));
		}

		TaskCompletionSource<T> completion = new(TaskCreationOptions.RunContinuationsAsynchronously);
		int executionState = 0;
		CancellationTokenRegistration registration = cancellationToken.Register(() =>
		{
			if (Interlocked.CompareExchange(ref executionState, 2, 0) == 0)
			{
				completion.TrySetCanceled(cancellationToken);
			}
		});

		try
		{
			queue.Add(() =>
			{
				if (Interlocked.CompareExchange(ref executionState, 1, 0) != 0)
				{
					registration.Dispose();
					return;
				}

				try
				{
					completion.TrySetResult(action());
				}
				catch (Exception exception)
				{
					completion.TrySetException(exception);
				}
				finally
				{
					registration.Dispose();
				}
			});
		}
		catch
		{
			registration.Dispose();
			throw;
		}

		return completion.Task;
	}

	private void WorkerMain()
	{
		foreach (Action action in queue.GetConsumingEnumerable())
		{
			action();
		}
	}

	internal static unsafe CadTessellation CopyTessellation(CadTessellationSafeHandle handle)
	{
		NativeMeshVertex[] vertices = new NativeMeshVertex[checked((int)NativeMethods.TessellationVertexCount(handle))];
		uint[] indices = new uint[checked((int)NativeMethods.TessellationIndexCount(handle))];
		NativeFaceRange[] faces = new NativeFaceRange[checked((int)NativeMethods.TessellationFaceCount(handle))];
		NativeGeometrySourceRef[] sources = new NativeGeometrySourceRef[
			checked((int)NativeMethods.TessellationSourceCount(handle))];
		NativeEdgeRange[] edges = new NativeEdgeRange[checked((int)NativeMethods.TessellationEdgeCount(handle))];
		NativePoint3[] edgePoints = new NativePoint3[checked((int)NativeMethods.TessellationEdgePointCount(handle))];

		fixed (NativeMeshVertex* vertexPointer = vertices)
		fixed (uint* indexPointer = indices)
		fixed (NativeFaceRange* facePointer = faces)
		fixed (NativeGeometrySourceRef* sourcePointer = sources)
		fixed (NativeEdgeRange* edgePointer = edges)
		fixed (NativePoint3* edgePointPointer = edgePoints)
		{
			Check(NativeMethods.TessellationCopy(
				handle,
				vertexPointer,
				(nuint)vertices.Length,
				indexPointer,
				(nuint)indices.Length,
				facePointer,
				(nuint)faces.Length,
				sourcePointer,
				(nuint)sources.Length,
				edgePointer,
				(nuint)edges.Length,
				edgePointPointer,
				(nuint)edgePoints.Length,
				out NativePoint3 minimum,
				out NativePoint3 maximum
			), "Copy tessellation");

			var polylines = edges.Select(edge => new CadEdgePolyline(
				edge.TopologyId,
				edge.Kind,
				edgePoints
					.Skip(checked((int)edge.FirstPoint))
					.Take(checked((int)edge.PointCount))
					.Select(point => point.ToManaged())
					.ToArray()
			)).ToArray();
			return new CadTessellation
			{
				Vertices = vertices.Select(vertex => new CadMeshVertex(
					vertex.X,
					vertex.Y,
					vertex.Z,
					vertex.NormalX,
					vertex.NormalY,
					vertex.NormalZ
				)).ToArray(),
				Indices = indices,
				Faces = faces.Select(face =>
				{
					CadGeometrySourceRef[] faceSources = sources
						.Skip(checked((int)face.FirstSource))
						.Take(checked((int)face.SourceCount))
						.Select(source => source.ToManaged())
						.ToArray();
					Guid? sourceNodeId = faceSources.FirstOrDefault(source =>
						source.SourceKind == CadGeometrySourceKind.RunnerNode).ElementGuid;
					return new CadFaceRange(
						face.TopologyId,
						sourceNodeId,
						checked((int)face.FirstIndex),
						checked((int)face.IndexCount)
					)
					{
						Sources = faceSources,
					};
				}).ToArray(),
				Edges = polylines.Where(e => e.Kind != CadTopologyKind.ClosedProfile).ToArray(),
				ProfileEdges = polylines.Where(e => e.Kind == CadTopologyKind.ClosedProfile).ToArray(),
				Minimum = minimum.ToManaged(),
				Maximum = maximum.ToManaged(),
			};
		}
	}

	internal static void Check(NativeStatus status, string operation)
	{
		if (status != NativeStatus.Ok)
		{
			throw new CadKernelException(operation, NativeMethods.LastError());
		}
	}
}

public sealed record NativeTopologyDescriptor(
	CadTopologyRef Topology,
	CadPoint3 Center,
	CadPoint3 Axis,
	double RadiusMillimetres
);

public readonly record struct MateFrameResult(CadFrame Frame, double RadiusMillimetres);
