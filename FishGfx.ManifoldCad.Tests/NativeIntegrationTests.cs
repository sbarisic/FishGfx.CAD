using FishGfx.Cad;
using System.IO.Compression;
using System.Text.Json;
using Xunit;

namespace FishGfx.ManifoldCad.Tests;

public sealed class NativeIntegrationTests
{
	[Fact]
	public async Task FaceSourcesSurviveRepeatedXcafRoundTrips()
	{
		CancellationToken cancellationToken = TestContext.Current.CancellationToken;
		var (project, _, runner) = RunnerGraphTests.CreateProject();
		using CadDocument document = await CadDocument.CreateAsync(cancellationToken);
		await document.BuildRunnerAsync(runner,
			await project.EvaluateRunnerAsync(document, runner, cancellationToken), cancellationToken);
		string[] Sources(CadTessellation mesh) => mesh.Faces.Select(face =>
			$"{face.TopologyId}:" + string.Join("|", face.Sources.Select(source =>
				$"{source.SourceKind}:{source.OwnerId}:{source.ElementId}").Order())).ToArray();
		CadTessellation before = (await document.TessellateRunnerAsync(
			runner.Id, cancellationToken: cancellationToken)).Value;
		Assert.All(before.Faces, face => Assert.NotEmpty(face.Sources));
		string[] expected = Sources(before);
		string path = Path.Combine(Path.GetTempPath(), $"fishgfx-provenance-{Guid.NewGuid():N}.xbf");
		try
		{
			for (int index = 0; index < 2; ++index)
			{
				await document.SaveXcafAsync(path, cancellationToken);
				await document.LoadXcafAsync(path, cancellationToken);
				CadTessellation after = (await document.TessellateRunnerAsync(
					runner.Id, cancellationToken: cancellationToken)).Value;
				Assert.Equal(expected, Sources(after));
			}
		}
		finally { File.Delete(path); }
	}

	[Fact]
	public async Task FailedStepExportKeepsPreviousDestination()
	{
		using var doc = await CadDocument.CreateAsync(TestContext.Current.CancellationToken);
		var directory = Directory.CreateTempSubdirectory("fgcad-export-");
		try
		{
			var path = Path.Combine(directory.FullName, "existing.step");
			File.WriteAllText(path, "existing");
			await Assert.ThrowsAsync<CadKernelException>(() => doc.ExportStepAsync(path, TestContext.Current.CancellationToken));
			await Assert.ThrowsAsync<CadKernelException>(() => doc.ExportGasStepAsync(path, TestContext.Current.CancellationToken));
			Assert.Equal("existing", File.ReadAllText(path));
			Assert.Single(directory.GetFiles());
		}
		finally { directory.Delete(true); }
	}

	[Fact]
	public async Task EvaluationReusesOnlyMatchingPlansWithCurrentRevision()
	{
		var token = TestContext.Current.CancellationToken;
		var (project, _, runner) = RunnerGraphTests.CreateProject();
		using var doc = await CadDocument.CreateAsync(token);
		var first = await project.EvaluateRunnerAsync(doc, runner, token);
		Assert.True(first.Success);
		runner.CommitEdit();
		var next = await project.EvaluateRunnerAsync(doc, runner, token);
		Assert.Same(first.Chain, next.Chain);
		Assert.Equal(runner.EditRevision, next.EditRevision);
		Assert.NotEqual(first.EditRevision, next.EditRevision);

		var straight = runner.Graph.Nodes.First(n => n.DefinitionId == RunnerNodes.Straight);
		straight.Properties["length"] = "142";
		var changed = await project.EvaluateRunnerAsync(doc, runner, token);
		Assert.True(changed.Success);
		Assert.Equal(next.EditRevision, changed.EditRevision);
		Assert.NotEqual(first.Chain.LengthMillimetres, changed.Chain.LengthMillimetres);
		straight.Properties["length"] = "-1";
		Assert.False((await project.EvaluateRunnerAsync(doc, runner, token)).Success);
	}

	[Fact]
	public async Task DraftWithStoredGasGeometryRebuildsBeforeExport()
	{
		var token = TestContext.Current.CancellationToken;
		var (project, _, runner) = RunnerGraphTests.CreateProject();
		var directory = Directory.CreateTempSubdirectory("fgcad-draft-");
		try
		{
			using var doc = await CadDocument.CreateAsync(token);
			HeadlessCfdExport.RebuildPublishedGasGeometry(doc, project);
			string model = Path.Combine(directory.FullName, "model.xbf");
			string archive = Path.Combine(directory.FullName, "draft.fgcad");
			await doc.SaveXcafAsync(model, token);
			var straight = runner.Graph.Nodes.First(n => n.DefinitionId == RunnerNodes.Straight);
			straight.Properties["length"] = "137";
			runner.CommitEdit();
			CadProjectArchive.Save(archive, project, File.ReadAllBytes(model), true);
			Assert.Throws<ArgumentException>(() => HeadlessCfdExport.Export(archive, archive));
			var package = CadProjectArchive.Load(archive);
			Assert.False(package.ExactGeometryFresh);
			using var loaded = await CadDocument.CreateAsync(token);
			await loaded.LoadXcafAsync(model, token);
			var before = await loaded.ExportGasPackageAsync(Path.Combine(directory.FullName, "before.fggas"), token);
			var after = HeadlessCfdExport.ExportLoaded(loaded, package,
				Path.Combine(directory.FullName, "after.fggas"), out bool reused);
			Assert.False(reused);
			Assert.True(Assert.Single(package.Project.Runners).ExactBuild.IsCurrent);
			Assert.NotEqual(before.GeometryStepHash, after.GeometryStepHash);
		}
		finally { directory.Delete(true); }
	}

	[Fact]
	public async Task StandaloneRunnerGasPackageIsDeterministicAndSurvivesXcafReload()
	{
		CancellationToken cancellationToken = TestContext.Current.CancellationToken;
		(ManifoldProject project, _, CadRunner runner) = RunnerGraphTests.CreateProject();
		string directory = Path.Combine(Path.GetTempPath(), $"fishgfx-gas-package-{Guid.NewGuid():N}");
		Directory.CreateDirectory(directory);
		try
		{
			await using CadDocument document = await CadDocument.CreateAsync(cancellationToken);
			RunnerEvaluationResult evaluation = await project.EvaluateRunnerAsync(
				document, runner, cancellationToken);
			Assert.True(evaluation.Success);
			await document.BuildRunnerAsync(runner, evaluation, cancellationToken);
			string first = Path.Combine(directory, "first.fggas");
			string second = Path.Combine(directory, "second.fggas");
			CadGasPackageInfo firstInfo = await document.ExportGasPackageAsync(first, cancellationToken);
			CadGasPackageInfo secondInfo = await document.ExportGasPackageAsync(second, cancellationToken);
			if (firstInfo.GeometryStepHash != secondInfo.GeometryStepHash)
			{
				string[] firstLines = PackageEntryText(first, "geometry.step").Split('\n');
				string[] secondLines = PackageEntryText(second, "geometry.step").Split('\n');
				string difference = string.Join(Environment.NewLine, firstLines.Zip(secondLines)
					.Where(pair => pair.First != pair.Second).Take(10)
					.Select(pair => $"FIRST: {pair.First}{Environment.NewLine}SECOND: {pair.Second}"));
				Assert.Fail($"Geometry STEP is nondeterministic.{Environment.NewLine}{difference}");
			}
			Assert.Equal(firstInfo.CanonicalManifestHash, secondInfo.CanonicalManifestHash);
			Assert.Equal(firstInfo.PackageFileHash, secondInfo.PackageFileHash);
			Assert.Equal(await File.ReadAllBytesAsync(first, cancellationToken),
				await File.ReadAllBytesAsync(second, cancellationToken));

			using (ZipArchive archive = ZipFile.OpenRead(first))
			using (JsonDocument manifest = JsonDocument.Parse(archive.GetEntry("patches.json")!.Open()))
			{
				JsonElement path = Assert.Single(manifest.RootElement.GetProperty("paths").EnumerateArray());
				Assert.Equal("runner", path.GetProperty("kind").GetString());
				Assert.Equal(2, path.GetProperty("openings").GetArrayLength());
			}

			string xcaf = Path.Combine(directory, "model.xbf");
			await document.SaveXcafAsync(xcaf, cancellationToken);
			await using CadDocument reopened = await CadDocument.CreateAsync(cancellationToken);
			await reopened.LoadXcafAsync(xcaf, cancellationToken);
			CadGasPackageInfo reopenedInfo = await reopened.ExportGasPackageAsync(
				Path.Combine(directory, "reopened.fggas"), cancellationToken);
			Assert.False(string.IsNullOrWhiteSpace(reopenedInfo.GeometryStepHash));
			using ZipArchive reopenedArchive = ZipFile.OpenRead(reopenedInfo.Path);
			using JsonDocument reopenedManifest = JsonDocument.Parse(
				reopenedArchive.GetEntry("patches.json")!.Open());
			Assert.Single(reopenedManifest.RootElement.GetProperty("paths").EnumerateArray());
		}
		finally
		{
			Directory.Delete(directory, true);
		}
	}

	private static string PackageEntryText(string packagePath, string entryName)
	{
		using ZipArchive archive = ZipFile.OpenRead(packagePath);
		using StreamReader reader = new(archive.GetEntry(entryName)!.Open());
		return reader.ReadToEnd();
	}

	[Fact]
	public async Task ReverseFacingExactMateProfileBuildsAndTessellates()
	{
		CancellationToken cancellationToken = TestContext.Current.CancellationToken;
		string fixture = Path.Combine(
			AppContext.BaseDirectory,
			"TestData",
			"corsa_flange.step"
		);
		Assert.True(File.Exists(fixture), $"Missing STEP fixture: {fixture}");

		ManifoldProject project = new();
		CadPart part = project.AddPart("Reverse-facing flange profile");
		await using CadDocument document = await CadDocument.CreateAsync(cancellationToken);
		await document.ImportStepAsync(part, fixture, cancellationToken);
		NativeTopologyDescriptor[] profiles = (await document.GetTopologyAsync(
			part.Id,
			cancellationToken
		)).Value
			.Where(item => item.Topology.Kind == CadTopologyKind.ClosedProfile)
			.OrderByDescending(item => item.RadiusMillimetres)
			.ToArray();
		Assert.NotEmpty(profiles);
		NativeTopologyDescriptor forward = profiles[0];
		NativeTopologyDescriptor reverse = profiles.First(item =>
			Math.Abs(item.RadiusMillimetres - forward.RadiusMillimetres) < 1e-6
				&& CadPoint3.Dot(item.Axis, forward.Axis) < -0.99);

		CadMate mate = project.AddMate(part.Id, "Reverse profile");
		MateFrameResult frame = (await document.GetMateFrameAsync(
			reverse.Topology,
			reverse.Center,
			cancellationToken
		)).Value;
		mate.Rebind(reverse.Topology, frame.Frame, frame.RadiusMillimetres);
		await document.BindMateSelectorAsync(mate, cancellationToken);
		CadRunner runner = project.AddRunner(mate.Id);
		RunnerEvaluationResult evaluation = await project.EvaluateRunnerAsync(
			document,
			runner,
			cancellationToken
		);
		Assert.True(
			evaluation.Success,
			string.Join(Environment.NewLine, evaluation.Diagnostics.Select(item => item.Message))
		);

		await document.BuildRunnerAsync(runner, evaluation, cancellationToken);
		CadTessellation tessellation = (await document.TessellateRunnerAsync(
			runner.Id,
			cancellationToken: cancellationToken
		)).Value;
		Assert.NotEmpty(tessellation.Vertices);
		Assert.NotEmpty(tessellation.Indices);
		Assert.NotEmpty(tessellation.Faces);
	}

	[Fact]
	public async Task KernelEvaluatesBuildsAndMapsCubicBezierFeature()
	{
		CancellationToken cancellationToken = TestContext.Current.CancellationToken;
		(ManifoldProject project, _, CadRunner runner) = RunnerGraphTests.CreateProject();
		RunnerNode lastStraight = runner.Graph.Nodes.Last(node => node.DefinitionId == RunnerNodes.Straight);
		RunnerNode output = runner.Graph.Nodes.Single(node => node.DefinitionId == RunnerNodes.RunnerOutput);
		RunnerConnection tail = runner.Graph.Connections.Single(connection =>
			connection.OutputNodeId == lastStraight.Id && connection.InputNodeId == output.Id);
		Assert.True(runner.Graph.TrySpliceConnection(
			tail.Id,
			RunnerNodes.CubicBezier,
			1300,
			220,
			out RunnerNode bezier,
			out string error
		), error);
		runner.CommitEdit();

		await using CadDocument document = await CadDocument.CreateAsync(cancellationToken);
		RunnerEvaluationResult evaluation = await project.EvaluateRunnerAsync(document, runner, cancellationToken);
		Assert.True(evaluation.Success, string.Join(Environment.NewLine, evaluation.Diagnostics.Select(item => item.Message)));
		RunnerFeature feature = evaluation.Chain.Features.Single(item => item.NodeId == bezier.Id);
		Assert.Equal(RunnerFeatureKind.CubicBezier, feature.Kind);
		Assert.InRange(feature.LengthMillimetres, 99.999, 100.001);
		Assert.Equal(100, (feature.ExitFrame.Origin - feature.EntryFrame.Origin).Length, 3);

		long revision = await document.BuildRunnerAsync(runner, evaluation, cancellationToken);
		CadRevisioned<CadTessellation> tessellation = await document.TessellateRunnerAsync(
			runner.Id,
			cancellationToken: cancellationToken
		);
		Assert.Equal(revision, tessellation.Revision);
		Assert.Contains(tessellation.Value.Faces, face => face.SourceNodeId == bezier.Id);

		int validVertexCount = tessellation.Value.Vertices.Length;
		bezier.Properties["endT"] = bezier.Properties["control2T"];
		bezier.Properties["endU"] = bezier.Properties["control2U"];
		bezier.Properties["endV"] = bezier.Properties["control2V"];
		runner.CommitEdit();
		RunnerEvaluationResult invalid = await project.EvaluateRunnerAsync(document, runner, cancellationToken);
		Assert.False(invalid.Success);
		Assert.Contains(invalid.Diagnostics, diagnostic => diagnostic.NodeId == bezier.Id);
		Assert.Null(invalid.Chain);
		Assert.Equal(evaluation.Chain.Features.Count, invalid.EditFeatures.Count);
		Assert.Equal(feature.EntryFrame, invalid.EditFeatures[^1].EntryFrame);
		Assert.Equal(feature.Control2, invalid.EditFeatures[^1].ExitFrame.Origin);
		Assert.Equal(feature.Control2, invalid.EditFeatures[^1].Control2);
		CadRevisioned<CadTessellation> stale = await document.TessellateRunnerAsync(
			runner.Id,
			cancellationToken: cancellationToken
		);
		Assert.Equal(validVertexCount, stale.Value.Vertices.Length);

		await Assert.ThrowsAsync<InvalidOperationException>(
			() => document.BuildRunnerAsync(runner, evaluation, cancellationToken)
		);
	}

	[Fact]
	public async Task ManagedSafeHandlesRevisionAndExactSweepWorkEndToEnd()
	{
		CancellationToken cancellationToken = TestContext.Current.CancellationToken;
		(ManifoldProject project, CadMate _, CadRunner runner) = RunnerGraphTests.CreateProject();
		RunnerEvaluationResult evaluation = project.EvaluateRunner(runner);
		await using CadDocument document = await CadDocument.CreateAsync(cancellationToken);
		long buildRevision = await document.BuildRunnerAsync(runner, evaluation, cancellationToken);
		CadRevisioned<CadTessellation> preview = await document.TessellateRunnerAsync(runner.Id,
			cancellationToken: cancellationToken);

		Assert.Equal(buildRevision, preview.Revision);
		Assert.NotEmpty(preview.Value.Vertices);
		Assert.NotEmpty(preview.Value.Indices);
		Assert.NotEmpty(preview.Value.Faces);
		Assert.Contains(preview.Value.Faces, face => face.SourceNodeId.HasValue);

		string path = Path.Combine(Path.GetTempPath(), $"fishgfx-managed-{Guid.NewGuid():N}.xbf");

		try
		{
			await document.SaveXcafAsync(path, cancellationToken);
			Assert.True(new FileInfo(path).Length > 0);
			await using CadDocument reopened = await CadDocument.CreateAsync(cancellationToken);
			long loadRevision = await reopened.LoadXcafAsync(path, cancellationToken);
			CadRevisioned<CadTessellation> reopenedPreview = await reopened.TessellateRunnerAsync(runner.Id,
				cancellationToken: cancellationToken);
			Assert.Equal(loadRevision, reopenedPreview.Revision);
			Assert.NotEmpty(reopenedPreview.Value.Vertices);
		}
		finally
		{
			File.Delete(path);
		}
	}
}
