using System.Numerics;
using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

// Local X points towards the downpipe. Local Z points into the turbine.
// CadFrame stores these as Normal and Tangent respectively.
internal sealed record TurboPlacement(Guid Id, CadFrame Outlet, TurboOverlayState Settings)
{
	internal static readonly CadPoint3 Shaft = new(0,-46,70);
	internal static readonly CadPoint3 Link = new(-67,47,111);
	internal static readonly CadPoint3 Lever = new(48,32,108);
	internal static double Wrap(double angle) => (angle % 360 + 360) % 360;
	internal static TurboOverlayState Default(CadFrame frame)
	{
		// Freeze the projected world-X datum relative to the collector on attachment.
		var x = Math.Abs(frame.Tangent.X) > .999999 ? new CadPoint3(0,1,0) : new CadPoint3(1,0,0);
		return new() { BaseDegrees = Math.Atan2(CadPoint3.Dot(x,frame.Binormal),
			CadPoint3.Dot(x,frame.Normal))*180/Math.PI };
	}

	internal CadFrame Inlet { get; } = new(Outlet.Origin, Outlet.Tangent,
		CadFrame.RotateAround(Outlet.Normal, Outlet.Tangent, (Settings.BaseDegrees+Settings.InletDegrees)*Math.PI/180));
	internal static CadPoint3 Point(CadFrame f, CadPoint3 p) =>
		f.Origin + f.Normal*p.X + f.Binormal*p.Y + f.Tangent*p.Z;
	internal CadFrame Compressor
	{
		get
		{
			var face = Inlet;
			var turned = new CadFrame(CadPoint3.Zero, CadFrame.RotateAround(face.Tangent,face.Normal,
				Settings.CompressorDegrees*Math.PI/180),face.Normal);
			return new(Point(face,Shaft)-Point(turned,Shaft),turned.Tangent,turned.Normal);
		}
	}
	internal CadPoint3 RodStart => Point(Compressor,Link);
	internal CadPoint3 RodEnd => Point(Inlet,Lever);
	internal double RodLength => (RodEnd-RodStart).Length;
	internal double Deviation => Math.Acos(Math.Clamp(CadPoint3.Dot((RodEnd-RodStart).Normalized(),
		(RodEnd-Point(Inlet,Link)).Normalized()),-1,1))*180/Math.PI;
	internal bool Shows(int part) => Settings.Visible && (Settings.Parts & (1<<Math.Min(part,3))) != 0;

	internal Matrix4x4 Matrix(int part)
	{
		var f = part switch
		{
			2 or 3 => Compressor,
			4 => new CadFrame(RodStart,RodEnd-RodStart,Inlet.Tangent),
			_ => Inlet
		};
		var x = f.Normal.ToVector3();
		var y = f.Binormal.ToVector3();
		var z = (f.Tangent*(part==4 ? RodLength : 1)).ToVector3();
		var p = f.Origin.ToVector3();
		return new(x.X,x.Y,x.Z,0,y.X,y.Y,y.Z,0,z.X,z.Y,z.Z,0,p.X,p.Y,p.Z,1);
	}
}

internal sealed partial class ManifoldCadApplication
{
	private IEnumerable<TurboPlacement> TurboPlacements()
	{
		var route = builder.Routing;
		if(builder.Collector is { HasG25:true } preview)
			yield return new(preview.Id,preview.OutletFrame,builder.CollectorTurbo??=TurboPlacement.Default(preview.OutletFrame));
		if (route?.Layout is { HasG25:true } layout)
		{
			route.Turbo ??= project.View.Turbos.GetValueOrDefault(layout.Id) ?? TurboPlacement.Default(layout.OutletFrame);
			yield return new(layout.Id,layout.OutletFrame,route.Turbo);
		}
		foreach (var c in project.CollectorSystems)
		{
			if (!c.HasG25 || c.Id == route?.Layout?.Id) continue;
			if (!project.View.Turbos.TryGetValue(c.Id,out var settings))
				project.View.Turbos[c.Id] = settings = TurboPlacement.Default(c.OutletFrame);
			var frame = collectorDraft is { InletId:null } draft && draft.SystemId == c.Id ? draft.Frame : c.OutletFrame;
			yield return new(c.Id,frame,settings);
		}
	}
}
