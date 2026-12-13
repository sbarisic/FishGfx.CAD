using System.Text.Json;
using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal static class HeadlessCfdExport
{
	internal static void Export(string projectPath, string packagePath)
	{
		string fullProjectPath = Path.GetFullPath(projectPath);
		string fullPackagePath = Path.GetFullPath(packagePath);
		if (string.Equals(fullProjectPath, fullPackagePath, StringComparison.OrdinalIgnoreCase))
			throw new ArgumentException("The CFD export destination must differ from the source project.");
		CadProjectPackage package = CadProjectArchive.Load(fullProjectPath);
		CadDocument document = CadDocument.CreateAsync().GetAwaiter().GetResult();
		string temporaryXcaf = Path.Combine(
			Path.GetTempPath(),
			$"fishgfx-cfd-export-{Guid.NewGuid():N}.xbf");
		try
		{
			File.WriteAllBytes(temporaryXcaf, package.ModelDocument);
			document.LoadXcafAsync(temporaryXcaf).GetAwaiter().GetResult();
			ManifoldCadApplication.RestoreResolvedMateSelectorsAsync(document, package.Project)
				.GetAwaiter().GetResult();
			CadGasPackageInfo result = ExportLoaded(document, package, fullPackagePath, out bool reused);
			ApplicationLog.Current?.Info(reused ? "Reused current archived gas paths." : "Built exact gas paths.");
			Console.WriteLine(
				$"FISHGFX_CFD_EXPORT_OK package={result.Path} "
					+ $"packageHash={result.PackageFileHash} geometryHash={result.GeometryStepHash}");
		}
		finally
		{
			document.DisposeAsync().AsTask().GetAwaiter().GetResult();
			File.Delete(temporaryXcaf);
		}
	}

	internal static CadGasPackageInfo ExportLoaded(CadDocument document, CadProjectPackage package,
		string output, out bool reused)
	{
		var project = package.Project;
		reused = false;
		if (package.ExactGeometryFresh && project.Runners.Count > 0
			&& project.Runners.All(r => r.ExactBuild.IsCurrent && project.Mates.Any(m => m.Id == r.StartMateId && m.IsResolved))
			&& project.CollectorSystems.All(c => c.ExactBuild.IsCurrent && c.IsResolved))
		{
			try
			{
				var result = ExportChecked(document, project, output);
				reused = true;
				return result;
			}
			catch (Exception error) when (error is CadKernelException { Operation: "Read gas package manifest" }
				or InvalidDataException or JsonException)
			{
				ApplicationLog.Current?.Info($"Archived openings unavailable, rebuilding. {error.Message}");
			}
		}
		RebuildPublishedGasGeometry(document, project);
		return ExportChecked(document, project, output);
	}

	private static CadGasPackageInfo ExportChecked(CadDocument document, ManifoldProject project, string path)
	{
		return document.ExportGasPackageAsync(path, json => ValidatePaths(project, json), CancellationToken.None)
			.GetAwaiter().GetResult();
	}

	internal static void ValidatePaths(ManifoldProject project, string json)
	{
		using var manifest = JsonDocument.Parse(json);
		var expected = new Dictionary<Guid, (string Kind, HashSet<Guid> Inlets)>();
		var members = new HashSet<Guid>();
		foreach (var system in project.CollectorSystems)
		{
			var ids = system.Inlets.Select(i => i.Binding.RunnerId).ToHashSet();
			members.UnionWith(ids);
			expected.Add(system.Id, ("collector", ids));
		}
		foreach (var runner in project.Runners.Where(r => !members.Contains(r.Id)))
			expected.Add(runner.Id, ("runner", [runner.Id]));
		foreach (var path in manifest.RootElement.GetProperty("paths").EnumerateArray())
		{
			Guid id = path.GetProperty("id").GetGuid();
			if (!expected.Remove(id, out var item) || item.Kind != path.GetProperty("kind").GetString())
				throw new InvalidDataException($"Unexpected gas path {id}.");
			bool outlet = false;
			foreach (var opening in path.GetProperty("openings").EnumerateArray())
			{
				var component = opening.GetProperty("componentId").GetGuid();
				string role = opening.GetProperty("role").GetString();
				if (role == "inlet" && item.Inlets.Remove(component)) continue;
				if (role == "outlet" && component == id && !outlet) outlet = true;
				else throw new InvalidDataException($"Unexpected gas opening on {id}.");
			}
			if (!outlet || item.Inlets.Count != 0) throw new InvalidDataException($"Missing gas opening on {id}.");
		}
		if (expected.Count != 0) throw new InvalidDataException("Archived gas paths are incomplete.");
	}

	internal static void RebuildPublishedGasGeometry(CadDocument document, ManifoldProject project)
	{
		HashSet<Guid> collectorMembers = project.CollectorSystems
			.SelectMany(system => system.Inlets)
			.Select(inlet => inlet.Binding.RunnerId)
			.ToHashSet();
		foreach (CadRunner runner in project.Runners.Where(runner => !collectorMembers.Contains(runner.Id)))
		{
			RunnerEvaluationResult evaluation = project.EvaluateRunnerAsync(document, runner)
				.GetAwaiter().GetResult();
			RequireSuccessful(evaluation, runner.Name);
			document.BuildRunnerAsync(runner, evaluation).GetAwaiter().GetResult();
			Publish(runner.ExactBuild, runner.EditRevision, CadGeometryDependencyHash.Runner(project, runner));
		}

		foreach (CadCollectorSystem system in project.CollectorSystems)
		{
			ExactGeneration.ResolveProfiles(project, system);
			Dictionary<Guid, RunnerEvaluationResult> members = new();
			foreach (CadCollectorInlet inlet in system.Inlets)
			{
				CadRunner runner = project.Runners.Single(item => item.Id == inlet.Binding.RunnerId);
				RunnerEvaluationResult evaluation = project.EvaluateRunnerAsync(document, runner)
					.GetAwaiter().GetResult();
				RequireSuccessful(evaluation, runner.Name);
				members.Add(runner.Id, evaluation);
			}

			bool staged = false;
			try
			{
				document.BeginCollectorSystemBuildAsync(system).GetAwaiter().GetResult();
				staged = true;
				ExactGeneration.StageAsync(document, system, project.Runners.ToDictionary(r => r.Id),
					members, () => { }, CancellationToken.None).GetAwaiter().GetResult();
				document.CommitCollectorSystemBuildAsync(system.Id, system.GenerationRevision)
					.GetAwaiter().GetResult();
				staged = false;
				system.IsResolved = true;
				foreach (var runner in project.Runners.Where(r => members.ContainsKey(r.Id)))
					Publish(runner.ExactBuild, runner.EditRevision, CadGeometryDependencyHash.Runner(project, runner));
				Publish(system.ExactBuild, system.GenerationRevision, CadGeometryDependencyHash.Collector(project, system));
			}
			finally
			{
				if (staged)
				{
					document.AbortCollectorSystemBuildAsync(system.Id, system.GenerationRevision)
						.GetAwaiter().GetResult();
				}
			}
		}
	}

	private static void Publish(CadExactBuildState state, long revision, string hash)
	{
		state.Request(revision, hash);
		if (!state.TryBegin(revision, hash) || !state.TryPublish(revision, hash))
			throw new InvalidOperationException("The headless generation changed during publication.");
	}

	private static void RequireSuccessful(RunnerEvaluationResult evaluation, string runnerName)
	{
		if (!evaluation.Success)
		{
			throw new InvalidOperationException(
				$"Runner '{runnerName}' could not be evaluated: "
					+ string.Join("; ", evaluation.Diagnostics.Select(item => item.Message)));
		}
	}
}
