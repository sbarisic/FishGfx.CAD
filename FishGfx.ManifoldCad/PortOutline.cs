using System.Numerics;
using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

// The STEP wire describes the gas opening. The preview displays the outside wall.
internal sealed class PortOutline(Vector3[] lines)
{
	internal const int Sides = 48;
	private CadFrame cachedFrame;
	private double cachedWall;
	private float[] radii;

	internal float[] OuterRadii(CadFrame frame, double wall)
	{
		if (lines.Length == 0) return null;
		if (radii != null && cachedFrame == frame && cachedWall == wall) return radii;
		var result = new float[Sides];
		var origin = frame.Origin.ToVector3();
		var axis = frame.Tangent.ToVector3();
		for (int i = 0; i < Sides; i++)
		{
			var (sin, cos) = MathF.SinCos(i * MathF.Tau / Sides);
			var direction = frame.Normal.ToVector3() * cos + frame.Binormal.ToVector3() * sin;
			var perpendicular = Vector3.Cross(axis, direction);
			float radius = 0;
			for (int j = 0; j < lines.Length; j += 2)
			{
				var a = lines[j] - origin;
				var b = lines[j+1] - origin;
				radius = Math.Max(radius, OuterReach(
					new(Vector3.Dot(a, direction), Vector3.Dot(a, perpendicular)),
					new(Vector3.Dot(b, direction), Vector3.Dot(b, perpendicular)), (float)wall));
			}
			if (radius <= 0 || !float.IsFinite(radius)) return null;
			result[i] = radius;
		}
		cachedFrame = frame;
		cachedWall = wall;
		return radii = result;
	}

	// In ray coordinates, intersect y=0 with the wall around each edge.
	// The outer envelope includes the round joins at the ends of the segments.
	private static float OuterReach(Vector2 a, Vector2 b, float wall)
	{
		float reach = Math.Max(Cap(a, wall), Cap(b, wall));
		var d = b - a;
		if (Math.Abs(d.Y) < 1e-8f) return reach;
		var offset = new Vector2(d.Y, -d.X) * (MathF.CopySign(wall, d.Y) / d.Length());
		float t = -(a.Y + offset.Y) / d.Y;
		if (t >= 0 && t <= 1) reach = Math.Max(reach, a.X + offset.X + t * d.X);
		return reach;

		static float Cap(Vector2 p, float r) =>
			Math.Abs(p.Y) <= r ? p.X + MathF.Sqrt(Math.Max(0, r*r - p.Y*p.Y)) : 0;
	}
}
