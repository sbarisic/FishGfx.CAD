using System.Numerics;
using System.Text;
using FishGfx.Cad;
using FishGfx.Graphics;
using Xunit;

namespace FishGfx.ManifoldCad.Tests;

public class ReferenceMeshTests
{
	private static void Triangle(string path, bool rgb, bool normals, string newline, int lastIndex = 2)
	{
		using var writer = new BinaryWriter(File.Create(path));
		var lines = new List<string> { "ply", "format binary_little_endian 1.0", "comment fixture",
			"element vertex 3", "property float x", "property float y", "property float z" };
		if (normals) lines.AddRange(["property float nx","property float ny","property float nz"]);
		if (rgb) lines.AddRange(["property uchar red","property uchar green","property uchar blue"]);
		lines.AddRange(["element face 1","property list uchar int vertex_indices","end_header",""]);
		writer.Write(Encoding.ASCII.GetBytes(string.Join(newline,lines)));
		foreach (var p in new[] { Vector3.Zero, Vector3.UnitX, Vector3.UnitY })
		{
			writer.Write(p.X); writer.Write(p.Y); writer.Write(p.Z);
			if (normals) { writer.Write(0f); writer.Write(0f); writer.Write(1f); }
			if (rgb) writer.Write(new byte[] { 221, 110, 50 });
		}
		writer.Write((byte)3); writer.Write(0); writer.Write(1); writer.Write(lastIndex);
	}

	[Theory]
	[InlineData(true,true,"\r\n")]
	[InlineData(true,false,"\n")]
	[InlineData(false,true,"\n")]
	[InlineData(false,false,"\r\n")]
	public void ReadsMeshAndPicksInSourceSpace(bool rgb, bool normals, string newline)
	{
		string path = Path.GetTempFileName();
		try
		{
			Triangle(path,rgb,normals,newline);
			using var source = new PlyReferenceLoader(path,default);
			for (int level = 0; level < 3; level++)
			{
				var mesh = source.Simplify(level, TestContext.Current.CancellationToken);
				Assert.Equal(new uint[] {0,1,2}, mesh.Indices);
				Assert.All(mesh.Normals, n => Assert.Equal(Vector3.UnitZ,n));
				Assert.Equal(rgb ? 221 : 166, (int)mesh.Colors[0].R);
			}
			var state = new ReferenceMeshState { Position = new(20,30,40), Scale = 78.5,
				Rotation = CadQuaternion.FromEulerDegrees(new(32,54,22)) };
			var model = state.Model(source.Center);
			var expected = new Vector3(0.25f,0.2f,0);
			var ray = new PickingRay(Vector3.Transform(expected + Vector3.UnitZ,model),
				Vector3.TransformNormal(-Vector3.UnitZ,model));
			Assert.True(source.Pick(ray,model,out var actual));
			Assert.True(Vector3.Distance(actual,expected) < 1e-5f);
			Assert.False(source.Pick(new PickingRay(ray.Origin,-ray.Direction),model,out _));
		}
		finally { File.Delete(path); }
	}

	[Fact]
	public void FlipsUseWorldAxesAtTheScanCenterAndPreserveLandmarks()
	{
		var center = new Vector3(3,-1,8);
		var original = new ReferenceMeshState { Position = new(84.504,-16.402,68.003), Scale = 70,
			Rotation = CadQuaternion.FromEulerDegrees(new(-65.195,-147.641,-18.034)) };
		CadPoint3[] points = [new(0,0,0), new(1,0,0), new(1,2,0), new(2,1,-1), new(-3,4,5)];
		for (int mask = 0; mask < 8; mask++)
		{
			var state = original with { FlipX = (mask&1)!=0, FlipY = (mask&2)!=0, FlipZ = (mask&4)!=0 };
			var model = state.Model(center);
			var targets = points.Select(p =>
			{
				var d = original.Rotation.Rotate(p)*original.Scale;
				return original.Position + new CadPoint3(state.FlipX ? -d.X : d.X,
					state.FlipY ? -d.Y : d.Y, state.FlipZ ? -d.Z : d.Z);
			}).ToArray();
			var (fit, rms) = ReferenceAlignment.Fit(state with { Rotation = CadQuaternion.Identity },points,targets);
			Assert.True(rms < 1e-8);
			for (int i = 0; i < points.Length; i++)
			{
				Assert.True((state.ToWorld(points[i])-targets[i]).Length < 1e-8);
				Assert.True((fit.ToWorld(points[i])-targets[i]).Length < 1e-8);
				var rendered = Vector3.Transform(center+points[i].ToVector3(),model);
				Assert.True(Vector3.Distance(rendered,targets[i].ToVector3()) < 0.0003f);
			}
			var scaled = ReferenceAlignment.Calibrate(state,points[2],points[3],240);
			Assert.True((scaled.ToWorld(points[2])-targets[2]).Length < 1e-8);
			Assert.Equal(state.Orientation(),state.GizmoRotation(state.GizmoRotation(state.Orientation())));
		}
	}

	[Fact]
	public void PicksMirroredSourceSurface()
	{
		string path = Path.GetTempFileName();
		try
		{
			Triangle(path,false,false,"\n");
			using var source = new PlyReferenceLoader(path,default);
			var state = new ReferenceMeshState { FlipX = true };
			var sample = new Vector3(0.1f,0.6f,0);
			var ray = new PickingRay(new Vector3(0.9f,0.6f,1)-source.Center,-Vector3.UnitZ);
			Assert.True(source.Pick(ray,state.Model(source.Center),out var actual));
			Assert.True(Vector3.Distance(sample,actual) < 1e-5f);
			state.FlipX = false;
			Assert.False(source.Pick(ray,state.Model(source.Center),out _));
		}
		finally { File.Delete(path); }
	}

	[Fact]
	public void RejectsInvalidIndicesTruncationAndCancellation()
	{
		string path = Path.GetTempFileName();
		try
		{
			Triangle(path,true,true,"\n",3);
			Assert.Throws<InvalidDataException>(() => new PlyReferenceLoader(path,default));
			Triangle(path,true,true,"\n");
			Assert.Throws<OperationCanceledException>(() => new PlyReferenceLoader(path,new CancellationToken(true)));
			using (var stream = File.OpenWrite(path)) stream.SetLength(stream.Length - 1);
			Assert.Throws<InvalidDataException>(() => new PlyReferenceLoader(path,default));
			File.WriteAllText(path,"ply\nformat ascii 1.0\n");
			Assert.Throws<InvalidDataException>(() => new PlyReferenceLoader(path,default));
		}
		finally { File.Delete(path); }
	}

	[Theory]
	[InlineData(3,180)]
	[InlineData(5,68)]
	public void RecoversProperSimilarity(int count, double angle)
	{
		CadPoint3[] points = [new(0,0,0), new(1,0,0), new(1,2,0), new(2,1,-1), new(-3,4,5)];
		var rotation = CadQuaternion.FromEulerDegrees(new(0,angle,0));
		CadPoint3 position = new(70,80,-99);
		var targets = points.Select(p => rotation.Rotate(p) * 112.6 + position).ToArray();
		var (fit, rms) = ReferenceAlignment.Fit(new(),points[..count],targets[..count]);
		Assert.True(rms < 1e-8);
		Assert.True(fit.Calibrated && fit.Locked);
		Assert.Equal(112.6,fit.Scale,8);
		for (int i = 0; i < points.Length; i++)
			Assert.True((fit.Rotation.Rotate(points[i]) * fit.Scale + fit.Position - targets[i]).Length < 1e-8);
	}

	[Fact]
	public void RefusesDegeneratePointsAndPreservesScaleAnchor()
	{
		CadPoint3[] line = [new(0,0,0), new(1,0,0), new(2,0.00001,0)];
		Assert.Throws<ArgumentException>(() => ReferenceAlignment.Fit(new(),line,line));
		CadPoint3[] duplicate = [new(0,0,0), new(1,0,0), new(1,1,0), new(0,0,0)];
		Assert.Throws<ArgumentException>(() => ReferenceAlignment.Fit(new(),duplicate,duplicate));
		var state = new ReferenceMeshState { Scale = 2, Position = new(3,1,2), Rotation = CadQuaternion.FromEulerDegrees(new(15,35,55)) };
		var anchor = line[1];
		var fit = ReferenceAlignment.Calibrate(state,anchor,line[0],235.5);
		Assert.Equal(235.5,fit.Scale);
		Assert.True((state.Position + state.Rotation.Rotate(anchor)*state.Scale - fit.Position - fit.Rotation.Rotate(anchor)*fit.Scale).Length < 1e-9);
		Assert.Throws<ArgumentException>(() => ReferenceAlignment.Calibrate(state,anchor,anchor,235.5));
	}

	[Fact]
	public void ArchiveKeepsReferenceOptionalAndIndependentOfExactGeometry()
	{
		var (project,_,_) = RunnerGraphTests.CreateProject();
		string path = Path.GetTempFileName();
		try
		{
			byte[] document = [1,2,3];
			CadProjectArchive.Save(path,project,document);
			Assert.Null(CadProjectArchive.Load(path).Project.View.Reference);
			project.View.Reference = new() { SourcePath = @"Z:\missing.ply", RelativePath = "missing.ply",
				Position = new(1,5,8), Rotation = CadQuaternion.FromEulerDegrees(new(10,20,45)),
				Scale = 235.5, Visible = false, Calibrated = true, FlipX = true, FlipZ = true, Quality = ReferenceQuality.High,
				Opacity = 0.3f, Display = ReferenceDisplay.XRay };
			CadProjectArchive.Save(path,project,document,true);
			var loaded = CadProjectArchive.Load(path);
			Assert.Equal(project.View.Reference,loaded.Project.View.Reference);
			Assert.Equal(document,loaded.ModelDocument);
		}
		finally { File.Delete(path); }
	}

	[Fact]
	public void QualitySettlesAfterInteraction()
	{
		Assert.Equal(0,ReferenceMeshRenderer.Detail(ReferenceQuality.Adaptive,149));
		Assert.Equal(1,ReferenceMeshRenderer.Detail(ReferenceQuality.Adaptive,150));
		Assert.Equal(2,ReferenceMeshRenderer.Detail(ReferenceQuality.Adaptive,500));
		Assert.Equal(2,ReferenceMeshRenderer.Detail(ReferenceQuality.High,0));
	}
}
