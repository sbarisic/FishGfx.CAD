using System.Diagnostics;
using System.Globalization;
using System.Text.Json;
using System.Text.Json.Serialization;
using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal static class CadBenchmark
{
	internal static void Run(string[] args)
	{
		string path = null;
		int iterations = 5;
		for (int i = 0; i < args.Length; i++)
		{
			if (args[i] == "--iterations")
			{
				if (++i >= args.Length || !int.TryParse(args[i], out iterations) || iterations is < 1 or > 100)
					throw new ArgumentException("Expected --iterations 1..100");
				continue;
			}
			if (path == null && args[i].EndsWith(".fgcad", StringComparison.OrdinalIgnoreCase))
				path = Path.GetFullPath(args[i]);
			else throw new ArgumentException("Expected --benchmark-cad [project.fgcad] [--iterations 1..100]");
		}
		string output = Path.GetFullPath("artifacts/cad-perf");
		Directory.CreateDirectory(output);
		string mode = ExactGeneration.Assembly.ToString().ToLowerInvariant();
		string report = Path.Combine(output, $"{Path.GetFileNameWithoutExtension(path) ?? "corsa"}-{mode}-{ExactGeneration.Workers}.json");
		var samples = new List<Sample>();
		for (int i = 0; i <= iterations; ++i)
		{
			var sample = Measure(path, i == 1);
			if (i != 0) samples.Add(sample);
			Console.WriteLine($"CAD iteration={i} coldMs={sample.Times["cold"]:F1} unchangedMs={sample.Times["unchanged"]:F1}");
		}
		using var process = Process.GetCurrentProcess();
		var summary = samples[0].Times.Keys.ToDictionary(key => key, key =>
		{
			var times = samples.Select(s => s.Times[key]).Order().ToArray();
			return new { MedianMs = (times[(times.Length-1)/2] + times[times.Length/2])/2, WorstMs = times[^1] };
		});
		File.WriteAllText(report, JsonSerializer.Serialize(new
		{
			Fixture = path ?? "Corsa G25", Mode = mode, ExactGeneration.Workers,
			process.PeakWorkingSet64, Summary = summary, Samples = samples
		}, new JsonSerializerOptions { WriteIndented = true, Converters = { new JsonStringEnumConverter() } }));
		Console.WriteLine($"CAD_BENCHMARK_OK report={report}");
	}

	private sealed class Sample
	{
		public Dictionary<string, double> Times { get; } = new();
		public Dictionary<string, CadBuildMetrics[]> Builds { get; } = new();
		public string GeometryHash { get; set; }
		public string ManifestHash { get; set; }
		public GeometryMeasurement[] Geometry { get; set; }
	}

	private static Sample Measure(string path, bool verify)
	{
		var sample = new Sample();
		var temp = Directory.CreateTempSubdirectory("fgcad-benchmark-");
		try
		{
			string model = Path.Combine(temp.FullName, "model.xbf");
			string archive = Path.Combine(temp.FullName, "model.fgcad");
			string gas = Path.Combine(temp.FullName, "model.fggas");
			using var doc = CadDocument.CreateAsync().GetAwaiter().GetResult();
			var project = path == null ? CreateCorsa(doc) : Load(doc, path, Path.Combine(temp.FullName, "source.xbf")).Project;
			void Time(string key, Action action)
			{
				long start = Stopwatch.GetTimestamp();
				action();
				sample.Times[key] = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
			}
			void Build(string key)
			{
				Time(key, () => HeadlessCfdExport.RebuildPublishedGasGeometry(doc, project));
				sample.Builds[key] = project.Runners.Select(r => r.Id).Concat(project.CollectorSystems.Select(s => s.Id))
					.Select(id => doc.GetBuildMetricsAsync(id).GetAwaiter().GetResult().Value).ToArray();
			}
			Build("cold");
			Time("mesh", () =>
			{
				foreach (var system in project.CollectorSystems)
					doc.TessellateCollectorSystemAsync(system.Id, 0.5, Math.PI/12).GetAwaiter().GetResult();
				foreach (var runner in project.Runners.Where(r => project.GetEndpointConstraint(r) == null))
					doc.TessellateRunnerAsync(runner.Id, 0.5, Math.PI/12).GetAwaiter().GetResult();
			});
			Build("unchanged");
			FlangeFinish finish = null;
			if (project.FlangeFillets)
			{
				Time("fillets", () => finish = doc.FinishFlangeAsync(project).GetAwaiter().GetResult());
				project.LastFilletRadius = finish.Radius;
			}
			Time("save", () =>
			{
				doc.SaveXcafAsync(model).GetAwaiter().GetResult();
				CadProjectArchive.Save(archive, project, File.ReadAllBytes(model));
			});
			Time("step", () => doc.ExportManifoldStepAsync(Path.Combine(temp.FullName,"metal.step"),project,finish).GetAwaiter().GetResult());
			Time("gasStep", () => doc.ExportGasStepAsync(Path.Combine(temp.FullName,"flow.step")).GetAwaiter().GetResult());
			Time("cfd", () =>
			{
				var info = doc.ExportGasPackageAsync(gas).GetAwaiter().GetResult();
				sample.GeometryHash = info.GeometryStepHash;
				sample.ManifestHash = info.CanonicalManifestHash;
			});
			using (var reopened = CadDocument.CreateAsync().GetAwaiter().GetResult())
			{
				CadProjectPackage package = null;
				Time("reopen", () => package = Load(reopened, archive, Path.Combine(temp.FullName, "reopen.xbf")));
				Time("archiveCfd", () =>
				{
					HeadlessCfdExport.ExportLoaded(reopened, package, gas, out bool reused);
					if (!reused) throw new InvalidOperationException("Fresh benchmark archive was rebuilt.");
				});
			}
			// Only once per process, outside the timed operations.
			if (verify)
				sample.Geometry = project.CollectorSystems.Select(c => c.Id)
					.Concat(project.Runners.Where(r => project.GetEndpointConstraint(r) == null).Select(r => r.Id))
					.Select(id => doc.MeasureGeometryAsync(id, CancellationToken.None).GetAwaiter().GetResult()).ToArray();
			var runner = project.Runners.FirstOrDefault(r => r.Graph.Nodes.Any(n => n.DefinitionId == RunnerNodes.LoftTransition));
			if (runner != null)
			{
				var loft = runner.Graph.Nodes.First(n => n.DefinitionId == RunnerNodes.LoftTransition);
				double length = double.Parse(loft.Properties["length"], CultureInfo.InvariantCulture);
				loft.Properties["length"] = (length + 1).ToString("R", CultureInfo.InvariantCulture);
				runner.CommitEdit();
				project.CollectorSystems.FirstOrDefault(s => s.Inlets.Any(i => i.Binding.RunnerId == runner.Id))?.CommitEdit();
				Build("runnerEdit");
			}
			var collector = project.CollectorSystems.FirstOrDefault(c => c.CompactRadial);
			if (collector != null)
			{
				collector.AutoLength = false;
				collector.MergeLength += 1;
				CompactCollector.Pack(collector, collector.Inlets.Select(i => project.PlanRunner(
					project.Runners.Single(r => r.Id == i.Binding.RunnerId)).Features[^1].OutputProfile).ToArray());
				collector.RecalculateBranchPaths();
				collector.CommitEdit();
				Build("collectorEdit");
			}
			return sample;
		}
		finally { temp.Delete(true); }
	}

	private static CadProjectPackage Load(CadDocument doc, string path, string model)
	{
		var package = CadProjectArchive.Load(path);
		File.WriteAllBytes(model, package.ModelDocument);
		doc.LoadXcafAsync(model).GetAwaiter().GetResult();
		ManifoldCadApplication.RestoreResolvedMateSelectorsAsync(doc, package.Project).GetAwaiter().GetResult();
		return package;
	}

	private static ManifoldProject CreateCorsa(CadDocument doc)
	{
		var project = new ManifoldProject();
		var part = project.AddPart("Corsa flange");
		doc.ImportStepAsync(part, "data/corsa_flange.step").GetAwaiter().GetResult();
		var profiles = doc.GetTopologyAsync(part.Id).GetAwaiter().GetResult().Value
			.Where(t => t.Topology.Kind == CadTopologyKind.ClosedProfile).OrderByDescending(t => t.RadiusMillimetres).ToArray();
		var evaluations = new Dictionary<Guid, RunnerEvaluationResult>();
		foreach (var opening in profiles.Where(t => CadPoint3.Dot(t.Axis.Normalized(), profiles[0].Axis.Normalized()) > 0.99).Take(4))
		{
			var frame = doc.GetMateFrameAsync(opening.Topology, opening.Center).GetAwaiter().GetResult().Value;
			var mate = project.AddMate(part.Id, $"Port {evaluations.Count + 1}");
			mate.Rebind(opening.Topology, frame.Frame, frame.RadiusMillimetres);
			doc.BindMateSelectorAsync(mate).GetAwaiter().GetResult();
			var runner = project.AddRunner(mate.Id);
			evaluations.Add(runner.Id, project.EvaluateRunnerAsync(doc, runner).GetAwaiter().GetResult());
		}
		if (evaluations.Count != 4) throw new InvalidOperationException("Expected four Corsa ports.");
		if (!project.TryCreateCollectorSystem(evaluations.Keys, CollectorLayoutPreset.Radial,
			"Corsa G25", evaluations, out _, out string error)) throw new InvalidOperationException(error);
		return project;
	}
}
