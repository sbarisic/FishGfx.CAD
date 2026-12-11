using FishGfx.Cad;
using Xunit;

namespace FishGfx.ManifoldCad.Tests;

public sealed class CompactCollectorTests
{
	[Theory]
	[InlineData(2)]
	[InlineData(3)]
	[InlineData(4)]
	public void PackingPreservesTipPlaneClearanceAndBoreArea(int count)
	{
		var system = new CadCollectorSystem();
		var tips = new List<CadFrame>();
		var profiles = new List<RunnerSectionProfile>();
		for (int i = 0; i < count; ++i)
		{
			system.Inlets.Add(new());
			tips.Add(new(new(200, 80*i, 0),new(1,0,0),new(0,1,0)));
			profiles.Add(RunnerSectionProfile.FromCircular(new(i == 0 ? 38 : 42.4,2)));
		}
		CompactCollector.Pack(system,profiles,tips);
		double area = profiles.Sum(p => p.InnerAreaMillimetresSquared);
		Assert.Equal(area,Math.PI*Math.Pow(system.OutletProfile.InnerRadiusMillimetres,2),8);
		Assert.Equal(system.OutletProfile.OuterDiameterMillimetres,system.MergeLength);
		var frames = system.Inlets.Select(system.GetWorldInletFrame).ToArray();
		for (int i = 0; i < count; ++i)
		{
			Assert.Equal(200,frames[i].Origin.X,8);
			Assert.Equal(1,frames[i].Tangent.X,8);
			for (int j = 0; j < i; ++j)
				Assert.True((frames[i].Origin-frames[j].Origin).Length >=
					profiles[i].ApproximateOuterRadiusMillimetres + profiles[j].ApproximateOuterRadiusMillimetres + 2 - 1e-8);
		}
		system.AutoLength = false;
		system.MergeLength = 62;
		CompactCollector.Pack(system,profiles);
		for (int i = 0; i < count; ++i)
			Assert.True((frames[i].Origin-system.GetWorldInletFrame(system.Inlets[i]).Origin).Length < 1e-8);
		Assert.Equal(262,system.OutletFrame.Origin.X,8);
		var vertices = new List<CadMeshVertex>();
		var indices = new List<uint>();
		var faces = new List<CadFaceRange>();
		double minimum = CompactCollectorMesh.Append(system,system.OutletFrame,
			profiles.Select(p => p.CircularProfile.Value.InnerRadiusMillimetres).ToArray(),vertices,indices,faces);
		Assert.InRange(minimum,area*0.94,area*1.001);
		Assert.Equal(count+1,faces.Count);
		Assert.True(indices.All(i => i < vertices.Count));
		var rim = vertices.Where(v => Math.Abs(v.X-262) < 0.0001).ToArray();
		Assert.NotEmpty(rim);
		var center = system.OutletFrame.Origin;
		Assert.All(rim, v =>
		{
			double radius = (new CadPoint3(v.X,v.Y,v.Z)-center).Length;
			Assert.True(Math.Abs(radius-system.OutletProfile.InnerRadiusMillimetres) < 0.001 ||
				Math.Abs(radius-system.OutletProfile.OuterRadiusMillimetres) < 0.001);
		});
	}

	[Theory]
	[InlineData(2)]
	[InlineData(3)]
	[InlineData(4)]
	public void G25PreviewHasAnOpenPilotAndNoRestrictionAtTheFourWayJoin(int count)
	{
		var system = new CadCollectorSystem { OutletKind = CollectorOutletKind.GarrettG25 };
		for (int i = 0; i < count; i++) system.Inlets.Add(new());
		var profiles = Enumerable.Repeat(RunnerSectionProfile.FromCircular(new(42.4,2)),count).ToArray();
		var tips = Enumerable.Range(0,count).Select(i =>
			new CadFrame(new(0,60*i,0),new(1,0,0),new(0,1,0))).ToArray();
		CompactCollector.Pack(system,profiles,tips);
		var vertices = new List<CadMeshVertex>();
		var indices = new List<uint>();
		var faces = new List<CadFaceRange>();
		double min = CompactCollectorMesh.Append(system,new(CadPoint3.Zero,new(1,0,0),new(0,1,0)),
			Enumerable.Repeat(19.2,count).ToArray(),vertices,indices,faces);
		Assert.Equal(54,system.OutletBore);
		Assert.Equal(Math.PI*27*27,system.OutletArea,7);
		Assert.True(indices.All(i => i < vertices.Count));
		Assert.Equal(count+1,faces.Count);
		double Radius(CadMeshVertex v) => Math.Sqrt(v.Y*v.Y+v.Z*v.Z);
		var pilot = vertices.Where(v => Math.Abs(v.X-1) < 0.0001).Select(Radius).ToArray();
		Assert.Equal(27,pilot.Min(),4);
		Assert.Equal(30,pilot.Max(),4);
		Assert.Equal(38.1,vertices.Where(v => Math.Abs(v.X) < 0.0001).Max(Radius),4);
		if (count != 4) return;
		Assert.InRange(min, system.OutletArea*0.999,system.OutletArea);
		// Exposed exterior arcs must approach the neck from outside its radius.
		var outer = vertices.Where(v => v.X >= -system.OutletTransitionSetback+0.001 && v.X < -16.2 &&
			v.NormalY*v.Y + v.NormalZ*v.Z > 0);
		Assert.True(outer.Min(Radius) >= 31.7-0.0001);
	}

	[Fact]
	public void UnorderedTipsUseTheNearestMatchingSlots()
	{
		var system = new CadCollectorSystem { Inlets = [new(),new(),new(),new()] };
		var tips = new[] { (1,1),(-1,-1),(-1,1),(1,-1) }.Select(p =>
			new CadFrame(new(42,p.Item1*22.2,p.Item2*22.2),new(1,0,0),new(0,1,0))).ToArray();
		CompactCollector.Pack(system,Enumerable.Repeat(RunnerSectionProfile.FromCircular(new(42.4,2)),4).ToArray(),tips);
		for (int i = 0; i < tips.Length; ++i)
			Assert.True((system.GetWorldInletFrame(system.Inlets[i]).Origin-tips[i].Origin).Length < 1e-8);
	}
}
