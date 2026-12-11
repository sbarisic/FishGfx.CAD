using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;
using FishGfx.Graphics.Drawables;

namespace FishGfx.ManifoldCad;

// Display-only geometry. It never participates in picking, saving or export.
internal sealed class RunnerPreviewMesh(GraphicsContext graphics) : IDisposable
{
	private int sides;
	private readonly Mesh3D mesh = graphics.CreateMesh3D(BufferUsage.Dynamic);
	private Vertex3[] vertices = [];
	private uint[] indices = [];
	private int rings, indexedSides;
	private Vector3 carried;
	private CadPoint3 previous;
	internal double Length { get; private set; }
	internal double MinimumRadius { get; private set; }
	internal bool Invalid { get; private set; }

	internal void Begin()
	{
		rings = 0;
		Length = 0;
		MinimumRadius = double.PositiveInfinity;
		Invalid = false;
		carried = default;
	}

	internal void Append(CubicSpan span, double radius, RunnerDraft loft = null, int circularSides = 12)
	{
		var radii = loft?.Opening?.OuterRadii(loft.Frame, loft.Wall);
		if (rings == 0)
		{
			sides = radii?.Length ?? circularSides;
			if (radii != null) carried = loft.Frame.Normal.ToVector3();
		}
		double polygon = (span.B - span.A).Length + (span.C - span.B).Length + (span.D - span.C).Length;
		int steps = Math.Clamp((int)Math.Ceiling(polygon / 10 + (polygon - (span.D - span.A).Length) / 2), 8, 64);
		int required = (rings + steps + 1) * sides;
		if (vertices.Length < required) Array.Resize(ref vertices, Math.Max(required, vertices.Length * 2));
		for (int i = 0; i <= steps; i++)
		{
			double t = (double)i / steps;
			var p = span.At(t);
			double bend = span.Radius(t);
			MinimumRadius = Math.Min(MinimumRadius, bend);
			bool invalid = bend <= radius;
			Invalid |= invalid;
			if (i == 0 && rings > 0) continue;
			if (rings > 0) Length += (p - previous).Length;
			previous = p;
			var d = span.At(Math.Min(1, t + 0.0001)) - span.At(Math.Max(0, t - 0.0001));
			Vector3 tangent = d.Length > 1e-10 ? d.Normalized().ToVector3() : Vector3.UnitX;
			carried -= tangent * Vector3.Dot(carried, tangent);
			if (carried.LengthSquared() < 1e-6f)
				carried = Vector3.Cross(tangent, Math.Abs(tangent.Y) > 0.9 ? Vector3.UnitZ : Vector3.UnitY);
			carried = Vector3.Normalize(carried);
			Vector3 binormal = Vector3.Cross(tangent, carried);
			for (int side = 0; side < sides; side++)
			{
				var (sin, cos) = MathF.SinCos(side * MathF.Tau / sides);
				Vector3 normal = carried * cos + binormal * sin;
				double start = radii != null ? radii[side] : loft == null ? radius : loft.Mate.RadiusMillimetres + loft.Wall;
				float r = (float)(start + (radius - start) * t);
				float light = 0.6f + 0.4f * MathF.Abs(normal.Y);
				var color = invalid ? new Color(255, 64, 49, 205)
					: new Color(38, (byte)(223 * light), (byte)(250 * light), 170);
				vertices[rings * sides + side] = new Vertex3(p.ToVector3() + normal * r, color);
			}
			rings++;
		}
	}

	internal void Upload()
	{
		if (rings < 2) return;
		mesh.SetVertices(vertices, rings * sides, false, true);
		int count = (rings - 1) * sides * 6;
		if (indices.Length == count && indexedSides == sides) return;
		indexedSides = sides;
		indices = new uint[count];
		for (int j = 0; j < count / 6; j++)
		{
			uint a = (uint)j, b = j % sides == sides - 1 ? a + 1 - (uint)sides : a + 1;
			int k = j * 6;
			indices[k] = a;
			indices[k+1] = b;
			indices[k+2] = b + (uint)sides;
			indices[k+3] = a;
			indices[k+4] = b + (uint)sides;
			indices[k+5] = a + (uint)sides;
		}
		mesh.SetElements(indices);
	}

	internal void Draw(RenderPass pass)
	{
		if (rings > 1) pass.DrawMesh(mesh);
	}

	public void Dispose() => mesh.Dispose();
}
