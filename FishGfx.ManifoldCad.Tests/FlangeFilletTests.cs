using FishGfx.Cad;
using Xunit;

namespace FishGfx.ManifoldCad.Tests;

public sealed class FlangeFilletTests
{
	[Fact]
	public void FinishIsOptionalAndIndependentOfRunnerHashes()
	{
		var (project, _, runner) = RunnerGraphTests.CreateProject();
		var hash = CadGeometryDependencyHash.Runner(project,runner);
		project.FlangeFillets = true;
		project.LastFilletRadius = 2.6;
		var json = RunnerCollectionJson.Serialize(project);
		var loaded = RunnerCollectionJson.Deserialize(json);
		Assert.True(loaded.Success && loaded.FlangeFillets);
		Assert.Equal(2.6, loaded.LastFilletRadius);
		Assert.Equal(hash, CadGeometryDependencyHash.Runner(project,runner));
		var legacy = System.Text.Json.Nodes.JsonNode.Parse(json).AsObject();
		legacy["lastFilletRadius"] = -1;
		Assert.False(RunnerCollectionJson.Deserialize(legacy.ToJsonString()).Success);
		legacy["version"] = 8;
		var old = RunnerCollectionJson.Deserialize(legacy.ToJsonString());
		Assert.True(old.Success);
		Assert.False(old.FlangeFillets);
		Assert.Null(old.LastFilletRadius);
	}

	[Fact]
	public async Task RebuildAndExportOutsideFillets()
	{
		string path = Environment.GetEnvironmentVariable("FGCAD_FILLET_FIXTURE");
		if (string.IsNullOrEmpty(path)) return;
		var temp = Directory.CreateTempSubdirectory("fgcad-fillets-");
		var token = TestContext.Current.CancellationToken;
		try
		{
			var package = CadProjectArchive.Load(path);
			var project = package.Project;
			var xbf = Path.Combine(temp.FullName, "copy.xbf");
			File.WriteAllBytes(xbf, package.ModelDocument);
			using var doc = await CadDocument.CreateAsync(token);
			await doc.LoadXcafAsync(xbf,token);
			await ManifoldCadApplication.RestoreResolvedMateSelectorsAsync(doc,project,token);
			project.FlangeFillets = true;
			HeadlessCfdExport.RebuildPublishedGasGeometry(doc,project);
			var result = await doc.FinishFlangeAsync(project,token);
			Assert.Equal(2.6,result.Radius);
			Assert.InRange(result.Clearance,0.5,0.55);
			Assert.InRange(result.AddedVolume,730,740);
			Assert.NotEmpty(result.Mesh.Indices);
			var cached = await doc.FinishFlangeAsync(project,token);
			Assert.Equal(result.Radius,cached.Radius);
			var step = Path.Combine(temp.FullName, "print.step");
			await doc.ExportManifoldStepAsync(step,project,result,token);
			var text = File.ReadAllText(step);
			Assert.Equal(1,text.Split("MANIFOLD_SOLID_BREP(").Length - 1);
			Assert.Contains("AP242",text);
			var reload = Path.Combine(temp.FullName, "reopen.xbf");
			File.Copy(xbf,reload);
			await doc.LoadXcafAsync(reload,token);
			await Assert.ThrowsAsync<CadKernelException>(() => doc.ExportManifoldStepAsync(step,project,result,token));
			Assert.Equal(text,File.ReadAllText(step));
		}
		finally { temp.Delete(true); }
	}
}
