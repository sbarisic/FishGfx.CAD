using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal sealed partial class CadViewport
{
	private readonly record struct Pose(Vector3 Focus, float Distance, float Yaw, float Pitch, bool Ortho);
	private readonly Pose[] poses = new Pose[4];
	private readonly RenderTarget[] panels = new RenderTarget[4];
	private int pane = 3;
	internal bool Quad { get; private set; }
	internal int Pane => pane;
	internal bool IsOrtho => orthographic;
	internal bool Secondary;
	internal Vector2 CubeProject(Vector3 p) => new(Vector3.Dot(p, camera.WorldRightNormal), Vector3.Dot(p, camera.WorldUpNormal));
	internal float Facing(Vector3 p) => -Vector3.Dot(p, camera.WorldForwardNormal);

	internal void SetQuad(bool enabled)
	{
		if (enabled == Quad) return;
		if (enabled)
		{
			poses[0] = new(focus, distance, 0, 90, true);
			poses[1] = new(focus, distance, 0, 0, true);
			poses[2] = new(focus, distance, 90, 0, true);
		}
		else
		{
			UsePane(3);
			for (int i = 0; i < 3; i++) { panels[i]?.Dispose(); panels[i] = null; }
		}
		Quad = enabled;
	}

	internal void UsePane(int id)
	{
		if (pane == id) return;
		poses[pane] = new(focus, distance, yaw, pitch, orthographic);
		panels[pane] = target;
		target = panels[id];
		panels[id] = null;
		pane = id;
		(focus, distance, yaw, pitch, orthographic) = poses[id];
	}
	internal void Align(CadFrame frame)
	{
		var d = frame.Tangent;
		focus = frame.Origin.ToVector3();
		yaw = (float)(Math.Atan2(d.X, d.Z) * 180 / Math.PI);
		pitch = (float)(Math.Asin(Math.Clamp(d.Y, -1, 1)) * 180 / Math.PI);
		orthographic = true;
	}

	internal static CadRect PanelRect(CadRect bounds, int id)
	{
		float w = MathF.Floor(bounds.Width / 2), h = MathF.Floor(bounds.Height / 2);
		return new(bounds.X + (id % 2) * w, bounds.Y + (id < 2 ? h : 0), w, h);
	}

	internal CadRect InputPane(CadRect bounds, Vector2 mouse, bool available)
	{
		if (!Quad) return bounds;
		if (available && !PointerBusy && Dragging == null)
			for (int i = 0; i < 4; i++) if (PanelRect(bounds, i).Contains(mouse)) { UsePane(i); break; }
		return PanelRect(bounds, pane);
	}

	internal RenderTarget[] RenderPanels(RenderFrame frame, CadRect bounds, Guid? selected)
	{
		int current = pane;
		var result = new RenderTarget[4];
		for (int i = 0; i < 4; i++)
		{
			UsePane(i);
			Secondary = i != current;
			result[i] = Render(frame, PanelRect(bounds, i), selected);
		}
		Secondary = false;
		UsePane(current);
		ConfigureCamera(target.Width, target.Height);
		return result;
	}

	internal void DrawPanels(RenderPass pass, RenderTarget[] images, CadRect bounds)
	{
		int current = pane;
		for (int i = 0; i < 4; i++)
		{
			var box = PanelRect(bounds, i);
			UsePane(i);
			ConfigureCamera(target.Width, target.Height);
			pass.DrawTexturedRectangle(box.X, box.Y, box.Width, box.Height, 0, 1, 1, 0, Color.White, images[i].ColorAttachments[0]);
			DrawCurveHandles(pass, box);
			Color border = i == current ? new(255, 179, 62) : new(78, 93, 107);
			pass.FillRectangle(box.X, box.Y, box.Width, 2, border);
			pass.FillRectangle(box.X, box.Y, 2, box.Height, border);
		}
		UsePane(current);
		ConfigureCamera(target.Width, target.Height);
	}
}
