using System.Numerics;

namespace FishGfx.ManifoldCad;

internal readonly record struct CadRect(float X, float Y, float Width, float Height)
{
	internal Vector2 Minimum => new(X, Y);

	internal Vector2 Maximum => new(X + Width, Y + Height);

	internal bool Contains(Vector2 point)
	{
		return point.X >= X
			&& point.X <= X + Width
			&& point.Y >= Y
			&& point.Y <= Y + Height;
	}
}

internal static class CadLayout
{
	internal const float ToolbarHeight = 48;
	internal const float LeftWidth = 260;
	internal const float RightWidth = 320;
	internal const float GraphHeight = 320;

	internal static CadRect Viewport(int width, int height, bool graphOpen = false)
	{
		float bottom = graphOpen ? GraphHeight : 0;
		return new CadRect(0, bottom, Math.Max(1, width), Math.Max(1, height - bottom));
	}

	internal static CadRect Graph(int width) => new(0, 0, Math.Max(1, width), GraphHeight);
}
