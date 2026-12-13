using System.Diagnostics;
using System.IO.Compression;
using System.Text.Json;
using FishGfx.Cad;
using Xunit;

namespace FishGfx.ManifoldCad.Tests;

public sealed class CorsaFlangeCollectorTests
{
	private readonly ITestOutputHelper output;

	public CorsaFlangeCollectorTests(ITestOutputHelper output)
	{
		this.output = output;
	}

	[Fact]
	public async Task LegacyArchiveWithoutNativeSelectorsRestoresResolvedMates()
	{
		CancellationToken cancellationToken = TestContext.Current.CancellationToken;
		string stepPath = Path.Combine(AppContext.BaseDirectory, "TestData", "corsa_flange.step");
		string xcafPath = Path.Combine(
			Path.GetTempPath(),
			$"fishgfx-corsa-legacy-{Guid.NewGuid():N}.xbf"
		);

		try
		{
			ManifoldProject project = new();
			await using (CadDocument source = await CadDocument.CreateAsync(cancellationToken))
			{
				CadPart part = project.AddPart("Corsa flange");
				await source.ImportStepAsync(part, stepPath, cancellationToken);
				NativeTopologyDescriptor opening = (await source.GetTopologyAsync(
					part.Id,
					cancellationToken
				)).Value
					.Where(item => item.Topology.Kind == CadTopologyKind.ClosedProfile)
					.MaxBy(item => item.RadiusMillimetres);
				MateFrameResult mateFrame = (await source.GetMateFrameAsync(
					opening.Topology,
					opening.Center,
					cancellationToken
				)).Value;
				CadMate mate = project.AddMate(part.Id, "Legacy Corsa port");
				mate.Rebind(opening.Topology, mateFrame.Frame, mateFrame.RadiusMillimetres);
				project.AddRunner(mate.Id, "Legacy runner");

				// Schema-v3 archives could contain resolved logical mates without native
				// FGSELECTOR labels. Preserve that legacy condition in this fixture.
				await source.SaveXcafAsync(xcafPath, cancellationToken);
			}

			await using CadDocument reopened = await CadDocument.CreateAsync(cancellationToken);
			await reopened.LoadXcafAsync(xcafPath, cancellationToken);
			CadRunner runner = Assert.Single(project.Runners);
			RunnerEvaluationResult evaluation = await project.EvaluateRunnerAsync(
				reopened,
				runner,
				cancellationToken
			);
			Assert.True(evaluation.Success, FormatDiagnostics(evaluation));
			await reopened.BeginRunnerBuildAsync(runner.Id, cancellationToken);
			CadKernelException missingSelector = await Assert.ThrowsAsync<CadKernelException>(() =>
				reopened.BuildRunnerAsync(runner, evaluation, cancellationToken)
			);
			Assert.Contains(
				"selector was not found",
				missingSelector.Message,
				StringComparison.OrdinalIgnoreCase
			);
			await reopened.AbortRunnerBuildAsync(runner.Id, CancellationToken.None);

			await ManifoldCadApplication.RestoreResolvedMateSelectorsAsync(
				reopened,
				project,
				cancellationToken
			);
			await reopened.BeginRunnerBuildAsync(runner.Id, cancellationToken);
			await reopened.BuildRunnerAsync(runner, evaluation, cancellationToken);
			await reopened.CommitRunnerBuildAsync(runner.Id, cancellationToken);
		}
		finally
		{
			File.Delete(xcafPath);
		}
	}

	[Fact]
	public async Task FourLargestOpeningsProduceValidCircularRunnerConstraints()
	{
		await using CorsaCollectorFixture fixture = await CorsaCollectorFixture.CreateAsync(
			TestContext.Current.CancellationToken
		);

		Assert.Equal(4, fixture.Runners.Count);
		Assert.All(fixture.Openings, opening => Assert.Equal(
			CadTopologyKind.ClosedProfile,
			opening.Topology.Kind
		));
		Assert.True(fixture.Openings.Min(opening => opening.RadiusMillimetres) > 20);
		Assert.All(
			fixture.Openings.SelectMany((left, leftIndex) =>
				fixture.Openings.Skip(leftIndex + 1).Select(right => (left, right))),
			pair => Assert.True((pair.left.Center - pair.right.Center).Length > 20)
		);
		Assert.All(fixture.MemberEvaluations.Values, result => Assert.True(
			result.Success,
			FormatDiagnostics(result)
		));
	}

	[Fact]
	public async Task RotatingOutletPreservesCorsaRunnerCurves()
	{
		CancellationToken cancellationToken = TestContext.Current.CancellationToken;
		await using CorsaCollectorFixture fixture = await CorsaCollectorFixture.CreateAsync(
			cancellationToken
		);
		Dictionary<Guid, CadFrame> inletFrames = fixture.Collector.Inlets.ToDictionary(
			inlet => inlet.Id,
			fixture.Collector.GetWorldInletFrame
		);
		Dictionary<Guid, CadPoint3[]> originalBranchControls = fixture.Collector.Inlets
			.ToDictionary(
				inlet => inlet.Id,
				inlet => BranchControlPoints(fixture.Collector, inlet)
			);
		CadFrame rotatedOutlet = new(
			fixture.Collector.OutletFrame.Origin,
			new CadPoint3(1, 0, 0),
			new CadPoint3(0, 1, 0)
		);

		fixture.Collector.SetOutletFramePreservingWorldInlets(rotatedOutlet);
		fixture.Collector.CommitEdit();

		foreach (CadCollectorInlet inlet in fixture.Collector.Inlets)
		{
			CadFrame expected = inletFrames[inlet.Id];
			CadFrame actual = fixture.Collector.GetWorldInletFrame(inlet);
			Assert.Equal(expected.Origin.X, actual.Origin.X, 9);
			Assert.Equal(expected.Origin.Y, actual.Origin.Y, 9);
			Assert.Equal(expected.Origin.Z, actual.Origin.Z, 9);
			Assert.Equal(expected.Tangent.X, actual.Tangent.X, 9);
			Assert.Equal(expected.Tangent.Y, actual.Tangent.Y, 9);
			Assert.Equal(expected.Tangent.Z, actual.Tangent.Z, 9);
			Assert.True(inlet.BranchPath.IsFeasible, inlet.BranchPath.Diagnostic);
			Assert.True(CadCollectorBranchSolver.ValidatePath(
				inlet.BranchPath,
				fixture.Collector.OutletFrame,
				actual,
				out string branchError
			), branchError);
		}
		Assert.Contains(fixture.Collector.Inlets, inlet => !originalBranchControls[inlet.Id]
			.SequenceEqual(BranchControlPoints(fixture.Collector, inlet)));
		foreach (CadRunner runner in fixture.Runners)
		{
			RunnerEvaluationResult result = await fixture.Project.EvaluateRunnerAsync(
				fixture.Document,
				runner,
				cancellationToken
			);
			Assert.True(result.Success, $"{runner.Name}: {FormatDiagnostics(result)}");
		}
	}

	[Fact]
	public async Task IndependentWorkersCanImportTheSameFlangeConcurrently()
	{
		var token = TestContext.Current.CancellationToken;
		string path = Path.Combine(AppContext.BaseDirectory, "TestData", "corsa_flange.step");
		await Task.WhenAll(Enumerable.Range(0, 4).Select(async index =>
		{
			await using var document = await CadDocument.CreateAsync(token);
			var part = new ManifoldProject().AddPart($"Flange {index}");
			await document.ImportStepAsync(part, path, token);
			var topology = (await document.GetTopologyAsync(part.Id, token)).Value;
			Assert.NotEmpty(topology);
		}));
	}

	[Theory]
	[InlineData(2)]
	[InlineData(3)]
	public async Task CompactMixedInletsBuildOneHollowSolid(int count)
	{
		var token = TestContext.Current.CancellationToken;
		await using var fixture = await CorsaCollectorFixture.CreateAsync(token,count,true);
		var system = fixture.Collector;
		var profiles = fixture.MemberEvaluations.Values.Select(r => r.Chain.ActiveProfile).ToArray();
		Assert.Equal(2,profiles.Select(p => p.InnerAreaMillimetresSquared).Distinct().Count());
		Assert.Equal(profiles.Sum(p => p.InnerAreaMillimetresSquared),
			Math.PI * Math.Pow(system.OutletProfile.InnerRadiusMillimetres,2),8);
		await fixture.Document.BeginCollectorSystemBuildAsync(system,token);
		foreach (var runner in fixture.Runners)
			await fixture.Document.BuildRunnerAsync(runner,fixture.MemberEvaluations[runner.Id],system,token);
		await fixture.Document.BuildCollectorSystemAsync(system,fixture.MemberEvaluations,token);
		await fixture.Document.CommitCollectorSystemBuildAsync(system.Id,system.GenerationRevision,CancellationToken.None);
		var metrics = (await fixture.Document.GetBuildMetricsAsync(system.Id,token)).Value;
		Assert.Equal(1u,metrics.Topology.SolidCount);
		Assert.Equal(1u,metrics.Topology.ShellCount);
		Assert.Equal((uint)count,metrics.Operations.GasOverlapCount);
	}

	[Fact]
	public async Task ParallelSewnAssemblyMatchesSerialBooleanGeometry()
	{
		var token = TestContext.Current.CancellationToken;
		await using var fixture = await CorsaCollectorFixture.CreateAsync(token);
		var system = fixture.Collector;
		var doc = fixture.Document;
		var members = fixture.MemberEvaluations;
		await doc.BeginCollectorSystemBuildAsync(system, token);
		await doc.BuildMembersAsync(system, fixture.Runners.ToDictionary(r => r.Id), members, 2, token);
		await doc.BuildCollectorCoreAsync(system, members, CollectorAssembly.Sew, token);
		var sewn = (await doc.GetBuildMetricsAsync(system.Id, token)).Value;
		Assert.Equal(0u, sewn.FallbackCount);
		Assert.Equal(0u, sewn.Operations.FinalBooleanCount);
		var actual = await doc.MeasureGeometryAsync(system.Id, token);
		var mesh = (await doc.TessellateCollectorSystemAsync(system.Id, 0.35, Math.PI/12, token)).Value;
		await doc.AbortCollectorSystemBuildAsync(system.Id, system.GenerationRevision, token);

		await doc.BeginCollectorSystemBuildAsync(system, token);
		foreach (var runner in fixture.Runners)
			await doc.BuildRunnerAsync(runner, members[runner.Id], system, token);
		await doc.BuildCollectorSystemAsync(system, members, token);
		await doc.CommitCollectorSystemBuildAsync(system.Id, system.GenerationRevision, CancellationToken.None);
		var expected = await doc.MeasureGeometryAsync(system.Id, token);
		var reference = (await doc.TessellateCollectorSystemAsync(system.Id, 0.35, Math.PI/12, token)).Value;
		var serial = (await doc.GetBuildMetricsAsync(system.Id, token)).Value;
		Assert.Equal(1u, serial.Operations.FinalBooleanCount);
		Assert.Equal(serial.Topology.SolidCount, sewn.Topology.SolidCount);
		Assert.Equal(serial.Topology.ShellCount, sewn.Topology.ShellCount);
		Assert.Equal(serial.Topology.FaceCount, sewn.Topology.FaceCount);
		static void Close(double a, double b) => Assert.InRange(Math.Abs(a-b), 0, Math.Abs(a) * 1e-6);
		Close(expected.MetalVolume, actual.MetalVolume);
		Close(expected.MetalArea, actual.MetalArea);
		Close(expected.GasVolume, actual.GasVolume);
		Close(expected.GasArea, actual.GasArea);
		Assert.InRange((expected.Minimum.ToManaged() - actual.Minimum.ToManaged()).Length, 0, 0.0001);
		Assert.InRange((expected.Maximum.ToManaged() - actual.Maximum.ToManaged()).Length, 0, 0.0001);
		static string[] Mappings(CadTessellation value) => value.Faces
			.Select(f => string.Join("|", f.Sources.Select(s => s.ToString()).Order()))
			.Order().ToArray();
		Assert.Equal(Mappings(reference), Mappings(mesh));
	}

	[Fact]
	public async Task ReturnBendCanPassBeyondTheOutletPlaneAwayFromTheFlange()
	{
		var token = TestContext.Current.CancellationToken;
		await using var fixture = await CorsaCollectorFixture.CreateAsync(token,2,returnBend:true);
		var system = fixture.Collector;
		var document = fixture.Document;
		await document.BeginCollectorSystemBuildAsync(system,token);
		foreach (var runner in fixture.Runners)
		{
			var result = fixture.MemberEvaluations[runner.Id];
			Assert.True(result.Success, FormatDiagnostics(result));
			await document.BuildRunnerAsync(runner,result,system,token);
		}
		await document.BuildCollectorSystemAsync(system,fixture.MemberEvaluations,token);
		await document.CommitCollectorSystemBuildAsync(system.Id,system.GenerationRevision,CancellationToken.None);
		var mesh = (await document.TessellateCollectorSystemAsync(system.Id,0.35,Math.PI/12,token)).Value;
		var points = mesh.Vertices.Select(v => system.OutletFrame.InverseTransformPoint(new(v.X,v.Y,v.Z))).ToArray();
		Assert.Contains(points, p => p.X > 10 && Math.Sqrt(p.Y*p.Y+p.Z*p.Z) > 100);
		Assert.Equal(1,points.Where(p => Math.Sqrt(p.Y*p.Y+p.Z*p.Z) < 38.11).Max(p => p.X),3);
	}

	[Fact]
	public async Task FourLargestOpeningsBuildAndTessellateCircularCollector()
	{
		CancellationToken cancellationToken = TestContext.Current.CancellationToken;
		await using CorsaCollectorFixture fixture = await CorsaCollectorFixture.CreateAsync(
			cancellationToken
		);
		Assert.True(fixture.Collector.CompactRadial);
		Assert.Equal(80.8, fixture.Collector.MergeLength, 9);
		Assert.True(fixture.Collector.HasG25);
		Assert.Equal(16.2 + 64.6 * 0.46, fixture.Collector.OutletTransitionSetback, 9);
		fixture.Collector.OutletProfile = CadCollectorSystem.AreaPreservingOutletProfile(
			fixture.MemberEvaluations.Values.Select(result => result.Chain.ActiveProfile),
			fixture.Collector.OutletProfile.WallThicknessMillimetres
		);
		Assert.Equal(80.8, fixture.Collector.OutletProfile.OuterDiameterMillimetres, 9);
		bool staging = false;
		try
		{
			Stopwatch preview = Stopwatch.StartNew();
			RunnerEvaluationResult previewResult = await fixture.Project.EvaluateRunnerAsync(
				fixture.Document,
				fixture.Runners[0],
				cancellationToken
			);
			preview.Stop();
			Assert.True(previewResult.Success, FormatDiagnostics(previewResult));

			Stopwatch coldSystem = Stopwatch.StartNew();
			await fixture.Document.BeginCollectorSystemBuildAsync(
				fixture.Collector,
				cancellationToken
			);
			staging = true;
			foreach (CadRunner runner in fixture.Runners)
			{
				await fixture.Document.BuildRunnerAsync(
					runner,
					fixture.MemberEvaluations[runner.Id],
					fixture.Collector,
					cancellationToken
				);
			}
			await fixture.Document.BuildCollectorSystemAsync(
				fixture.Collector,
				fixture.MemberEvaluations,
				cancellationToken
			);
			await fixture.Document.CommitCollectorSystemBuildAsync(
				fixture.Collector.Id,
				fixture.Collector.GenerationRevision,
				CancellationToken.None
			);
			staging = false;
			coldSystem.Stop();
			CadBuildMetrics coldCollectorMetrics = (await fixture.Document
				.GetBuildMetricsAsync(fixture.Collector.Id, cancellationToken)).Value;
			CadBuildMetrics[] coldRunnerMetrics = await Task.WhenAll(
				fixture.Runners.Select(async runner => (await fixture.Document
					.GetBuildMetricsAsync(runner.Id, cancellationToken)).Value)
			);
			Assert.Equal(6u, coldCollectorMetrics.Operations.MergeBooleanCount);
			Assert.Equal(0u, coldCollectorMetrics.Operations.InterfaceBooleanCount);
			Assert.Equal(1u, coldCollectorMetrics.Operations.FinalBooleanCount);
			Assert.Equal(1u, coldCollectorMetrics.Operations.GasFusionCount);
			Assert.Equal((uint)fixture.Collector.Inlets.Count,
				coldCollectorMetrics.Operations.GasOverlapCount);
			Assert.Equal(0u, coldCollectorMetrics.Operations.SweepCount);
			Assert.Equal(1u, coldCollectorMetrics.Operations.CutCount);
			Assert.Equal(10u, coldCollectorMetrics.Operations.LoftCount);
			Assert.Equal(1u, coldCollectorMetrics.Topology.SolidCount);
			Assert.Equal(1u, coldCollectorMetrics.Topology.ShellCount);
			Assert.Equal(
				(uint)(fixture.Collector.Inlets.Count + 2),
				coldCollectorMetrics.Operations.ClassificationCount
			);
			Assert.All(coldRunnerMetrics, metrics =>
			{
				Assert.Equal(0u, metrics.Operations.MergeBooleanCount);
				Assert.Equal(0u, metrics.Operations.CutCount);
			});

			CadTessellation tessellation = (await fixture.Document
				.TessellateCollectorSystemAsync(
					fixture.Collector.Id,
					0.35,
					Math.PI / 12,
					cancellationToken
				)).Value;
			Assert.NotEmpty(tessellation.Vertices);
			Assert.NotEmpty(tessellation.Indices);
			Assert.NotEmpty(tessellation.Faces);
			Assert.Contains(
				tessellation.Faces.SelectMany(face => face.Sources),
				source => source.SourceKind == CadGeometrySourceKind.CollectorInlet
			);
			double furthestDownstream = tessellation.Vertices.Max(vertex =>
				CadPoint3.Dot(
					new CadPoint3(vertex.X, vertex.Y, vertex.Z)
						- fixture.Collector.OutletFrame.Origin,
					fixture.Collector.OutletFrame.Tangent
				)
			);
			Assert.InRange(furthestDownstream, 0.999, 1.001);
			var points = tessellation.Vertices.Select(v =>
				fixture.Collector.OutletFrame.InverseTransformPoint(new(v.X,v.Y,v.Z))).ToArray();
			foreach (var (axial, radius) in new[] { (1d,27d), (1,30), (0,30), (0,38.1),
				(-4.1,38.1), (-4.1-6.4*Math.Tan(Math.PI/9),31.7), (-16.2,31.7), (-16.2,27) })
				Assert.Contains(points, p => Math.Abs(p.X-axial) < 0.001 &&
					Math.Abs(Math.Sqrt(p.Y*p.Y+p.Z*p.Z)-radius) < 0.001);

			_ = await fixture.Document.TessellateCollectorSystemAsync(
				fixture.Collector.Id,
				0.35,
				Math.PI / 12,
				cancellationToken
			);
			CadBuildMetrics tessellationCacheMetrics = (await fixture.Document
				.GetBuildMetricsAsync(fixture.Collector.Id, cancellationToken)).Value;
			Assert.True(tessellationCacheMetrics.CacheLayers.HasFlag(
				CadBuildCacheLayers.Tessellation
			));

			Stopwatch unchanged = Stopwatch.StartNew();
			await fixture.Document.BeginCollectorSystemBuildAsync(
				fixture.Collector,
				cancellationToken
			);
			staging = true;
			foreach (CadRunner runner in fixture.Runners)
			{
				await fixture.Document.BuildRunnerAsync(
					runner,
					fixture.MemberEvaluations[runner.Id],
					fixture.Collector,
					cancellationToken
				);
			}
			await fixture.Document.BuildCollectorSystemAsync(
				fixture.Collector,
				fixture.MemberEvaluations,
				cancellationToken
			);
			await fixture.Document.CommitCollectorSystemBuildAsync(
				fixture.Collector.Id,
				fixture.Collector.GenerationRevision,
				CancellationToken.None
			);
			staging = false;
			unchanged.Stop();
			CadBuildMetrics unchangedMetrics = (await fixture.Document
				.GetBuildMetricsAsync(fixture.Collector.Id, cancellationToken)).Value;
			Assert.True(unchangedMetrics.CacheLayers.HasFlag(
				CadBuildCacheLayers.SystemAssembly
			));
			Assert.Equal(0u, unchangedMetrics.Operations.MergeBooleanCount);
			Assert.All(fixture.Runners, runner =>
			{
				CadBuildMetrics runnerMetrics = fixture.Document
					.GetBuildMetricsAsync(runner.Id, cancellationToken)
					.GetAwaiter().GetResult().Value;
				Assert.True(runnerMetrics.CacheLayers.HasFlag(
					CadBuildCacheLayers.RunnerSolid
				));
			});

			CadRunner changedRunner = fixture.Runners[0];
			RunnerNode changedLoft = changedRunner.Graph.Nodes.First(node =>
				node.DefinitionId == RunnerNodes.LoftTransition);
			changedLoft.Properties["length"] = "31";
			changedRunner.CommitEdit();
			fixture.Collector.CommitEdit();
			Dictionary<Guid, RunnerEvaluationResult> changedEvaluations = new();
			foreach (CadRunner runner in fixture.Runners)
			{
				changedEvaluations[runner.Id] = await fixture.Project.EvaluateRunnerAsync(
					fixture.Document,
					runner,
					cancellationToken
				);
			}
			Assert.All(changedEvaluations.Values, result => Assert.True(
				result.Success,
				FormatDiagnostics(result)
			));

			Stopwatch changedRunnerSystem = Stopwatch.StartNew();
			await fixture.Document.BeginCollectorSystemBuildAsync(
				fixture.Collector,
				cancellationToken
			);
			staging = true;
			foreach (CadRunner runner in fixture.Runners)
			{
				await fixture.Document.BuildRunnerAsync(
					runner,
					changedEvaluations[runner.Id],
					fixture.Collector,
					cancellationToken
				);
			}
			await fixture.Document.BuildCollectorSystemAsync(
				fixture.Collector,
				changedEvaluations,
				cancellationToken
			);
			await fixture.Document.CommitCollectorSystemBuildAsync(
				fixture.Collector.Id,
				fixture.Collector.GenerationRevision,
				CancellationToken.None
			);
			staging = false;
			changedRunnerSystem.Stop();
			CadBuildMetrics changedSystemMetrics = (await fixture.Document
				.GetBuildMetricsAsync(fixture.Collector.Id, cancellationToken)).Value;
			Assert.True(changedSystemMetrics.CacheLayers.HasFlag(
				CadBuildCacheLayers.CollectorBody
			));
			Assert.False(changedSystemMetrics.CacheLayers.HasFlag(
				CadBuildCacheLayers.SystemAssembly
			));
			Assert.Equal(0u, changedSystemMetrics.Operations.MergeBooleanCount);
			Assert.True(changedSystemMetrics.CacheLayers.HasFlag(CadBuildCacheLayers.GasOverlap));
			Assert.Equal(1u, changedSystemMetrics.Operations.GasOverlapCount);
			Assert.True(coldCollectorMetrics.Stages.GasFusion > TimeSpan.Zero);
			Assert.True(coldCollectorMetrics.Stages.MetalFusion > TimeSpan.Zero);

			double[] runnerMilliseconds = coldRunnerMetrics
				.Select(metrics => metrics.Stages.Total.TotalMilliseconds)
				.OrderBy(value => value)
				.ToArray();
			double runnerMedianMilliseconds = 0.5 * (
				runnerMilliseconds[(runnerMilliseconds.Length - 1) / 2]
				+ runnerMilliseconds[runnerMilliseconds.Length / 2]
			);
			output.WriteLine(JsonSerializer.Serialize(new
			{
				Fixture = "corsa-flange-four-largest-openings",
				PreviewMilliseconds = preview.Elapsed.TotalMilliseconds,
				ColdRunnerMilliseconds = runnerMilliseconds,
				RunnerMedianMilliseconds = runnerMedianMilliseconds,
				RunnerP95Milliseconds = runnerMilliseconds[^1],
				ColdCollectorMilliseconds = coldCollectorMetrics.Stages.Total.TotalMilliseconds,
				ColdSystemMilliseconds = coldSystem.Elapsed.TotalMilliseconds,
				UnchangedWallMilliseconds = unchanged.Elapsed.TotalMilliseconds,
				ChangedRunnerSystemMilliseconds = changedRunnerSystem.Elapsed.TotalMilliseconds,
				ColdCollector = coldCollectorMetrics,
				ColdRunners = coldRunnerMetrics,
				UnchangedCacheLayers = unchangedMetrics.CacheLayers,
				ChangedCacheLayers = changedSystemMetrics.CacheLayers,
				TessellationCacheLayers = tessellationCacheMetrics.CacheLayers,
			}, new JsonSerializerOptions { WriteIndented = true }));

			if (string.Equals(
				Environment.GetEnvironmentVariable("FGCAD_ENFORCE_PERFORMANCE_TARGETS"),
				"1",
				StringComparison.Ordinal
			))
			{
				Assert.InRange(preview.Elapsed.TotalMilliseconds, 0, 100);
				Assert.InRange(coldSystem.Elapsed.TotalMilliseconds, 0, 8000);
				Assert.InRange(runnerMedianMilliseconds, 0, 500);
				Assert.InRange(runnerMilliseconds[^1], 0, 750);
				Assert.InRange(unchanged.Elapsed.TotalMilliseconds, 0, 250);
				Assert.InRange(changedRunnerSystem.Elapsed.TotalMilliseconds, 0, 2000);
			}

			await VerifySaveReopenAndStepRoundTripAsync(
				fixture,
				cancellationToken
			);
		}
		finally
		{
			if (staging)
			{
				await fixture.Document.AbortCollectorSystemBuildAsync(
					fixture.Collector.Id,
					fixture.Collector.GenerationRevision,
					CancellationToken.None
				);
			}
		}
	}

	private async Task VerifySaveReopenAndStepRoundTripAsync(
		CorsaCollectorFixture fixture,
		CancellationToken cancellationToken
	)
	{
		foreach (CadRunner runner in fixture.Runners)
		{
			string hash = CadGeometryDependencyHash.Runner(fixture.Project, runner);
			runner.ExactBuild.Request(runner.EditRevision, hash);
			Assert.True(runner.ExactBuild.TryBegin(runner.EditRevision, hash));
			Assert.True(runner.ExactBuild.TryPublish(runner.EditRevision, hash));
		}
		string collectorHash = CadGeometryDependencyHash.Collector(
			fixture.Project,
			fixture.Collector
		);
		fixture.Collector.ExactBuild.Request(
			fixture.Collector.GenerationRevision,
			collectorHash
		);
		Assert.True(fixture.Collector.ExactBuild.TryBegin(
			fixture.Collector.GenerationRevision,
			collectorHash
		));
		Assert.True(fixture.Collector.ExactBuild.TryPublish(
			fixture.Collector.GenerationRevision,
			collectorHash
		));

		string directory = Path.Combine(
			Path.GetTempPath(),
			$"fishgfx-corsa-acceptance-{Guid.NewGuid():N}"
		);
		Directory.CreateDirectory(directory);
		try
		{
			string xcafPath = Path.Combine(directory, "model.xbf");
			string archivePath = Path.Combine(directory, "corsa.fgcad");
			string reopenedXcafPath = Path.Combine(directory, "reopened.xbf");
			string stepPath = Path.Combine(directory, "corsa-ap242.step");
			string gasStepPath = Path.Combine(directory, "corsa-gas-ap242.step");
			string gasPackagePath = Path.Combine(directory, "corsa-gas.fggas");
			await fixture.Document.SaveXcafAsync(xcafPath, cancellationToken);
			CadProjectArchive.Save(
				archivePath,
				fixture.Project,
				await File.ReadAllBytesAsync(xcafPath, cancellationToken)
			);
			CadProjectPackage reopenedPackage = CadProjectArchive.Load(archivePath);
			if (!reopenedPackage.ExactGeometryFresh)
			{
				foreach (CadRunner savedRunner in fixture.Runners)
				{
					CadRunner loadedRunner = reopenedPackage.Project.Runners.Single(
						candidate => candidate.Id == savedRunner.Id
					);
					output.WriteLine(
						$"Runner freshness {savedRunner.Id}: "
							+ $"saved={CadGeometryDependencyHash.Runner(fixture.Project, savedRunner)}; "
							+ $"loaded={CadGeometryDependencyHash.Runner(reopenedPackage.Project, loadedRunner)}; "
							+ $"exact={loadedRunner.ExactBuild.Snapshot}"
					);
				}
				CadCollectorSystem loadedCollector = reopenedPackage.Project.CollectorSystems
					.Single(candidate => candidate.Id == fixture.Collector.Id);
				output.WriteLine(
					$"Collector freshness {fixture.Collector.Id}: "
						+ $"saved={CadGeometryDependencyHash.Collector(fixture.Project, fixture.Collector)}; "
						+ $"loaded={CadGeometryDependencyHash.Collector(reopenedPackage.Project, loadedCollector)}; "
						+ $"exact={loadedCollector.ExactBuild.Snapshot}"
				);
			}
			Assert.True(reopenedPackage.ExactGeometryFresh);
			await File.WriteAllBytesAsync(
				reopenedXcafPath,
				reopenedPackage.ModelDocument,
				cancellationToken
			);

			await using (CadDocument reopened = await CadDocument.CreateAsync(cancellationToken))
			{
				await reopened.LoadXcafAsync(reopenedXcafPath, cancellationToken);
				CadTessellation reopenedCollector = (await reopened
					.TessellateCollectorSystemAsync(
						fixture.Collector.Id,
						0.35,
						Math.PI / 12,
						cancellationToken
					)).Value;
				Assert.NotEmpty(reopenedCollector.Indices);
				Dictionary<Guid, RunnerEvaluationResult> reopenedEvaluations = new();
				foreach (CadRunner runner in reopenedPackage.Project.Runners)
				{
					reopenedEvaluations[runner.Id] = await reopenedPackage.Project
						.EvaluateRunnerAsync(reopened, runner, cancellationToken);
				}
				Assert.True(ManifoldCadApplication.CanExportProject(
					reopenedPackage.Project,
					reopenedEvaluations,
					new Dictionary<Guid, string>()
				));
				await reopened.ExportStepAsync(stepPath, cancellationToken);
				await reopened.ExportGasStepAsync(gasStepPath, cancellationToken);
				CadGasPackageInfo packageInfo = await reopened.ExportGasPackageAsync(
					gasPackagePath,
					cancellationToken);
				Assert.Equal(gasPackagePath, packageInfo.Path, ignoreCase: true);
				var revision = reopened.Revision;
				var archived = HeadlessCfdExport.ExportLoaded(reopened, reopenedPackage, gasPackagePath, out bool reused);
				Assert.True(reused);
				Assert.Equal(revision, reopened.Revision);
				Assert.Equal(packageInfo, archived);
			}

			Assert.True(new FileInfo(stepPath).Length > 0);
			Assert.True(new FileInfo(gasStepPath).Length > 0);
			Assert.True(new FileInfo(gasPackagePath).Length > 0);
			using (ZipArchive gasPackage = ZipFile.OpenRead(gasPackagePath))
			{
				Assert.Equal(new[] { "geometry.step", "patches.json" },
					gasPackage.Entries.Select(entry => entry.FullName));
				using JsonDocument manifest = JsonDocument.Parse(
					gasPackage.GetEntry("patches.json")!.Open());
				Assert.Equal("fishgfx.gas-patches",
					manifest.RootElement.GetProperty("schema").GetString());
				JsonElement gasPath = Assert.Single(
					manifest.RootElement.GetProperty("paths").EnumerateArray());
				Assert.Equal(4, gasPath.GetProperty("openings").EnumerateArray()
					.Count(opening => opening.GetProperty("role").GetString() == "inlet"));
			}
			string gasStepText = await File.ReadAllTextAsync(
				gasStepPath,
				cancellationToken);
			Assert.Contains("FGGASPATH:V1:COLLECTOR:", gasStepText);
			Assert.DoesNotContain("FGPART:", gasStepText);
			await using CadDocument reimported = await CadDocument.CreateAsync(cancellationToken);
			CadPart imported = new() { Id = Guid.NewGuid(), Name = "Reimported Corsa assembly" };
			await reimported.ImportStepAsync(imported, stepPath, cancellationToken);
			Assert.NotEmpty((await reimported.GetTopologyAsync(
				imported.Id,
				cancellationToken
			)).Value);
			CadPart importedGas = new()
			{
				Id = Guid.NewGuid(),
				Name = "Reimported Corsa gas domain",
			};
			await reimported.ImportStepAsync(importedGas, gasStepPath, cancellationToken);
			Assert.NotEmpty((await reimported.GetTopologyAsync(
				importedGas.Id,
				cancellationToken
			)).Value);
		}
		finally
		{
			Directory.Delete(directory, true);
		}
	}

	private static string FormatDiagnostics(RunnerEvaluationResult result)
	{
		return string.Join(
			Environment.NewLine,
			result.Diagnostics.Select(diagnostic => diagnostic.Message)
		);
	}

	private static CadPoint3[] BranchControlPoints(
		CadCollectorSystem system,
		CadCollectorInlet inlet
	)
	{
		return CadCollectorBranchSolver.ToWorldSpans(
			inlet.BranchPath,
			system.OutletFrame,
			system.GetWorldInletFrame(inlet).Origin
		).SelectMany(span => new[] { span.Control1, span.Control2, span.End }).ToArray();
	}

	private sealed class CorsaCollectorFixture : IAsyncDisposable
	{
		private CorsaCollectorFixture(
			CadDocument document,
			ManifoldProject project,
			CadCollectorSystem collector,
			IReadOnlyList<NativeTopologyDescriptor> openings,
			IReadOnlyList<CadRunner> runners,
			IReadOnlyDictionary<Guid, RunnerEvaluationResult> memberEvaluations
		)
		{
			Document = document;
			Project = project;
			Collector = collector;
			Openings = openings;
			Runners = runners;
			MemberEvaluations = memberEvaluations;
		}

		public CadDocument Document { get; }

		public ManifoldProject Project { get; }

		public CadCollectorSystem Collector { get; }

		public IReadOnlyList<NativeTopologyDescriptor> Openings { get; }

		public IReadOnlyList<CadRunner> Runners { get; }

		public IReadOnlyDictionary<Guid, RunnerEvaluationResult> MemberEvaluations { get; }

		public static async Task<CorsaCollectorFixture> CreateAsync(
			CancellationToken cancellationToken, int count = 4, bool mixed = false, bool returnBend = false
		)
		{
			string path = Path.Combine(
				AppContext.BaseDirectory,
				"TestData",
				"corsa_flange.step"
			);
			Assert.True(File.Exists(path), $"Missing STEP fixture: {path}");

			CadDocument document = await CadDocument.CreateAsync(cancellationToken);
			try
			{
				ManifoldProject project = new();
				CadPart part = project.AddPart("Corsa flange");
				await document.ImportStepAsync(part, path, cancellationToken);
				IReadOnlyList<NativeTopologyDescriptor> topology = (await document
					.GetTopologyAsync(part.Id, cancellationToken)).Value;
				NativeTopologyDescriptor[] openings = SelectFourLargestOpenings(topology);
				Assert.Equal(4, openings.Length);
				openings = openings.Take(count).ToArray();

				List<CadRunner> runners = new();
				for (int index = 0; index < openings.Length; index++)
				{
					NativeTopologyDescriptor opening = openings[index];
					MateFrameResult mateFrame = (await document.GetMateFrameAsync(
						opening.Topology,
						opening.Center,
						cancellationToken
					)).Value;
					CadMate mate = project.AddMate(part.Id, $"Corsa port {index + 1}");
					mate.Rebind(
						opening.Topology,
						mateFrame.Frame,
						mateFrame.RadiusMillimetres
					);
					await document.BindMateSelectorAsync(mate, cancellationToken);
					var runner = project.AddRunner(mate.Id, $"Corsa runner {index + 1}");
					if (returnBend)
					{
						// Double back beside the ports, leaving the outlet clear while the
						// first leg extends past its plane on the other side of the bend.
						var bend = runner.Graph.Nodes.Single(n => n.DefinitionId == RunnerNodes.Bend);
						bend.Properties["angle"] = "180";
						bend.Properties["radius"] = "85";
						var frame = mateFrame.Frame;
						var side = CadPoint3.Cross(frame.Tangent, openings[1].Center-openings[0].Center);
						double angle = Math.Atan2(CadPoint3.Dot(side,frame.Binormal),CadPoint3.Dot(side,frame.Normal));
						bend.Properties["rotation"] = (angle*180/Math.PI).ToString(System.Globalization.CultureInfo.InvariantCulture);
						runner.Graph.Nodes.First(n => n.DefinitionId == RunnerNodes.Straight).Properties["length"] = "230";
					}
					if (mixed && index == 0)
						runner.Graph.Nodes.Single(n => n.DefinitionId == RunnerNodes.CircularPipe).Properties["outerDiameter"] = "38";
					runners.Add(runner);
				}

				Dictionary<Guid, RunnerEvaluationResult> initialEvaluations = new();
				foreach (CadRunner runner in runners)
				{
					initialEvaluations[runner.Id] = await project.EvaluateRunnerAsync(
						document,
						runner,
						cancellationToken
					);
				}
				Assert.All(initialEvaluations.Values, result => Assert.True(
					result.Success,
					FormatDiagnostics(result)
				));

				Assert.True(project.TryCreateCollectorSystem(
					runners.Select(runner => runner.Id),
					CollectorLayoutPreset.Radial,
					"Corsa circular 4 into 1",
					initialEvaluations,
					out CadCollectorSystem collector,
					out string collectorError
				), collectorError);

				Dictionary<Guid, RunnerEvaluationResult> memberEvaluations = new();
				foreach (CadRunner runner in runners)
				{
					memberEvaluations[runner.Id] = await project.EvaluateRunnerAsync(
						document,
						runner,
						cancellationToken
					);
				}

				return new CorsaCollectorFixture(
					document,
					project,
					collector,
					openings,
					runners,
					memberEvaluations
				);
			}
			catch
			{
				await document.DisposeAsync();
				throw;
			}
		}

		public ValueTask DisposeAsync()
		{
			return Document.DisposeAsync();
		}

		private static NativeTopologyDescriptor[] SelectFourLargestOpenings(
			IReadOnlyList<NativeTopologyDescriptor> topology
		)
		{
			NativeTopologyDescriptor[] profiles = topology
				.Where(item => item.Topology.Kind == CadTopologyKind.ClosedProfile)
				.OrderByDescending(item => item.RadiusMillimetres)
				.ToArray();
			Assert.NotEmpty(profiles);
			CadPoint3 side = profiles[0].Axis.Normalized();
			return profiles
				.Where(item => CadPoint3.Dot(item.Axis.Normalized(), side) > 0.99)
				.OrderByDescending(item => item.RadiusMillimetres)
				.Take(4)
				.ToArray();
		}
	}
}
