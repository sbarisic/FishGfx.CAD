using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal static class ExactGeneration
{
	internal static CollectorAssembly Assembly => Environment.GetEnvironmentVariable("FGCAD_ASSEMBLY") switch
	{
		"sew" => CollectorAssembly.Sew,
		"obb" => CollectorAssembly.Obb,
		"classic" => CollectorAssembly.Classic,
		_ => CollectorAssembly.Boolean,
	};

	internal static uint Workers => Environment.GetEnvironmentVariable("FGCAD_RUNNER_WORKERS") switch
	{
		"2" => 2, "4" => 4, _ => 1,
	};

	internal static void ResolveProfiles(ManifoldProject project, CadCollectorSystem system)
	{
		if (!system.CompactRadial) return;
		var profiles = system.Inlets.Select(inlet =>
		{
			var runner = project.Runners.Single(r => r.Id == inlet.Binding.RunnerId);
			var plan = project.PlanRunner(runner);
			if (!plan.Success) throw new InvalidOperationException(string.Join(" ", plan.Diagnostics.Select(d => d.Message)));
			return plan.Features[^1].OutputProfile;
		}).ToArray();
		var outlet = CadCollectorSystem.AreaPreservingOutletProfile(profiles, system.OutletProfile.WallThicknessMillimetres);
		if (outlet == system.OutletProfile && profiles.Select((p, i) =>
			p.ApproximateOuterRadiusMillimetres == system.Inlets[i].BranchOuterRadiusMillimetres).All(x => x)) return;

		// Check the complete layout on a copy before touching the live collector.
		var candidate = system.DeepClone();
		CompactCollector.Pack(candidate, profiles);
		candidate.RecalculateBranchPaths();
		CompactCollector.Pack(system, profiles);
		system.RecalculateBranchPaths();
		system.CommitEdit();
	}

	// All callers own the staging transaction and decide when it is safe to publish.
	internal static async Task<int> StageAsync(CadDocument document, CadCollectorSystem system,
		IReadOnlyDictionary<Guid, CadRunner> runners, IReadOnlyDictionary<Guid, RunnerEvaluationResult> evaluations,
		Action checkCurrent, CancellationToken token, Action<string> progress = null)
	{
		uint workers = Workers;
		var mode = Assembly;
		bool canRetry = workers > 1 || mode != CollectorAssembly.Classic;
		try
		{
			return await BuildAsync(workers).ConfigureAwait(false);
		}
		catch (CadKernelException error) when (canRetry && !token.IsCancellationRequested
			&& error.Operation is "Build exact collector system" or "Build independent collector members")
		{
			checkCurrent();
			ApplicationLog.Current?.Error($"Assembly failed, retrying original serial Boolean build. {error.Message}");
			await document.AbortCollectorSystemBuildAsync(system.Id, system.GenerationRevision).ConfigureAwait(false);
			await document.BeginCollectorSystemBuildAsync(system, token).ConfigureAwait(false);
			return await BuildAsync(1, true).ConfigureAwait(false);
		}

		async Task<int> BuildAsync(uint parallelism, bool fallback = false)
		{
			if (parallelism > 1)
			{
				progress?.Invoke($"Building {system.Inlets.Count} runners");
				await document.BuildMembersAsync(system, runners, evaluations, parallelism, token).ConfigureAwait(false);
			}
			else
			{
				int index = 0;
				foreach (var inlet in system.Inlets)
				{
					var runner = runners[inlet.Binding.RunnerId];
					checkCurrent();
					progress?.Invoke($"Building {runner.Name} ({++index}/{system.Inlets.Count})");
					try
					{
						await document.BuildRunnerAsync(runner, evaluations[runner.Id], system, token).ConfigureAwait(false);
					}
					catch (CadKernelException error)
					{
						throw new InvalidOperationException($"{runner.Name} failed to build. {error.Message}",error);
					}
				}
			}
			checkCurrent();
			progress?.Invoke(fallback ? "Retrying collector assembly" : "Joining collector and runners");
			await document.BuildCollectorCoreAsync(system, evaluations, fallback ? CollectorAssembly.Retry : mode, token).ConfigureAwait(false);
			int rebuilt = 0;
			foreach (var inlet in system.Inlets)
			{
				var metrics = (await document.GetBuildMetricsAsync(inlet.Binding.RunnerId, token).ConfigureAwait(false)).Value;
				if (!metrics.CacheLayers.HasFlag(CadBuildCacheLayers.RunnerSolid)) rebuilt++;
			}
			return rebuilt;
		}
	}
}
