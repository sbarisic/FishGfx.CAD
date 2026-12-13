using FishGfx.Cad;
using FishGfx.ManifoldCad;
using Xunit;

namespace FishGfx.ManifoldCad.Tests;

public class TurboTests
{
	internal static CadFrame Frame => new(new(116.27749,22.21907,168.90874),new(-.0077,.97809,.20802),new(.584586,.173179,-.792634));
	[Fact]
	public void ReflectedScanUsesProjectAlignment()
	{
		var p=new TurboPlacement(Guid.NewGuid(),Frame,TurboPlacement.Default(Frame));
		var inside=TurboPlacement.Point(p.Inlet,new(0,-39,75)).ToVector3();
		for(int mask=0;mask<8;mask++)
		{
			var scan=new ReferenceMeshState { Position=new(70,-40,30),Scale=70,Rotation=CadQuaternion.FromEulerDegrees(new(13,42,-8)),
				FlipX=(mask&1)!=0,FlipY=(mask&2)!=0,FlipZ=(mask&4)!=0 };
			var model=scan.Model(new(17,9,-2));
			Assert.True(System.Numerics.Matrix4x4.Invert(model,out var inverse));
			var point=System.Numerics.Vector3.Transform(inside,inverse);
			var samples=TurboScanAnalysis.Samples.Build([point],70);
			var hits=TurboScanAnalysis.Measure(p,samples,model,TestContext.Current.CancellationToken);
			Assert.Equal(1,hits.Counts[0]);
		}
	}

	[Fact]
	public void NeverReusePreviousPoseWhenChangingScanOrCollector()
	{
		using var analysis=new TurboScanAnalysis();
		var p=new TurboPlacement(Guid.NewGuid(),Frame,TurboPlacement.Default(Frame));
		var point=TurboPlacement.Point(p.Inlet,new(0,-39,75)).ToVector3();
		var samples=TurboScanAnalysis.Samples.Build([point],1);
		var old=new TurboScanAnalysis.Request(1,samples,System.Numerics.Matrix4x4.Identity,[p]);
		Assert.Equal(1,analysis.Update(old).Single().Counts[0]);
		var moved=old with {Model=System.Numerics.Matrix4x4.CreateTranslation(700,0,0)};
		Assert.Empty(analysis.Update(moved).Single().Points);
		var next=old with {Epoch=2,Poses=[new(Guid.NewGuid(),Frame,p.Settings)]};
		Assert.Equal(next.Poses[0].Id,analysis.Update(next).Single().Id);
		Assert.Empty(analysis.Update(null));
	}

	[Fact]
	public void HitsRespectClockingAndVisibility()
	{
		var p=new TurboPlacement(Guid.NewGuid(),Frame,TurboPlacement.Default(Frame));
		var link=CadPoint3.Lerp(p.RodStart,p.RodEnd,.5).ToVector3();
		var inside=TurboPlacement.Point(p.Inlet,new(0,-39,75)).ToVector3();
		var a=TurboScanAnalysis.Measure(p,TurboScanAnalysis.Samples.Build([inside,link,inside*500],1),System.Numerics.Matrix4x4.Identity,TestContext.Current.CancellationToken);
		Assert.Equal(1,a.Counts[0]);
		Assert.Equal(1,a.Counts[3]);
		var b=new TurboPlacement(p.Id,Frame,p.Settings with {Parts=1});
		var hit=TurboScanAnalysis.Measure(b,TurboScanAnalysis.Samples.Build([inside,link],1),System.Numerics.Matrix4x4.Identity,TestContext.Current.CancellationToken);
		Assert.Single(hit.Points);
		Assert.Equal(0,hit.Counts[3]);
	}
	[Fact]
	public void ClockingSeparatesActuatorAndTurbine()
	{
		var s=TurboPlacement.Default(Frame);
		var p=new TurboPlacement(Guid.NewGuid(),Frame,s);
		var rotated=new TurboPlacement(p.Id,Frame,s with {CompressorDegrees=90});
		Assert.Equal(p.RodEnd,rotated.RodEnd);
		Assert.Equal(p.Inlet,rotated.Inlet);
		Assert.True((p.RodStart-rotated.RodStart).Length>100);
		Assert.True((TurboPlacement.Point(p.Inlet,TurboPlacement.Shaft)-TurboPlacement.Point(rotated.Compressor,TurboPlacement.Shaft)).Length<1e-8);
		Assert.True(System.Numerics.Vector3.Distance(System.Numerics.Vector3.Transform(System.Numerics.Vector3.UnitZ,rotated.Matrix(4)),p.RodEnd.ToVector3())<.001);
	}

	[Fact]
	public void AttachmentAndAssets()
	{
		var settings=TurboPlacement.Default(Frame);
		var pose=new TurboPlacement(Guid.NewGuid(),Frame,settings);
		var zero=new TurboPlacement(pose.Id,Frame,settings with {InletDegrees=0});
		Assert.True(zero.Inlet.Normal.X>.999);
		Assert.Equal(Frame.Origin,pose.Inlet.Origin);
		Assert.True((Frame.Tangent-pose.Inlet.Tangent).Length<1e-10);
		Assert.Equal(5,TurboModelDefinition.All.Value.Length);
		foreach(var asset in TurboModelDefinition.All.Value) Assert.NotEmpty(asset.Faces);
		var turn=new TurboPlacement(pose.Id,Frame,settings with {InletDegrees=400});
		Assert.True((turn.Inlet.Normal-pose.Inlet.Normal).Length<1e-10);
	}
}
