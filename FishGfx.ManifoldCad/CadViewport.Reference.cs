using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;
using FishGfx.Im3d;

namespace FishGfx.ManifoldCad;

internal enum ReferenceTool { None, Match, Scale, Measure, Move, Rotate }

internal sealed partial class CadViewport
{
	internal ReferenceMeshRenderer Reference;
	internal ReferenceTool ScanTool;
	internal bool EditingScan => ScanTool != ReferenceTool.None;

	internal void BenchmarkZoom(float phase)
	{
		distance = Reference.Source.Size * (float)Reference.State.Scale * (1.35f + phase * 0.35f);
	}

	internal void FitScan()
	{
		if (Reference is not { Usable: true } scan) return;
		focus = scan.State.Position.ToVector3();
		distance = Math.Clamp(scan.Source.Size * (float)scan.State.Scale * 1.35f, 1, 100000);
	}

	internal void InitialPlacement(ReferenceMeshRenderer scan)
	{
		scan.State.Position = CadPoint3.FromVector3(focus);
		scan.State.Scale = distance / (1.35 * scan.Source.Size);
		scan.State.Rotation = CadQuaternion.Identity;
		scan.State.FlipX = scan.State.FlipY = scan.State.FlipZ = false;
		scan.State.Calibrated = false;
	}

	private void ManipulateScan()
	{
		if (ScanTool is not (ReferenceTool.Move or ReferenceTool.Rotate)) return;
		var state = Reference.State;
		var (pose, interaction) = im3dContext.ManipulatePose(0x52454631u,
			ScanTool == ReferenceTool.Rotate ? Im3dPoseOperation.Rotate : Im3dPoseOperation.Translate,
			new Im3dPose(state.Position.ToVector3(), state.GizmoRotation(state.Orientation())));
		if (!interaction.Changed) return;
		if (ScanTool == ReferenceTool.Move) state.Position = CadPoint3.FromVector3(pose.Position);
		else
		{
			var q = state.GizmoRotation(pose.Rotation);
			state.Rotation = new CadQuaternion(q.X, q.Y, q.Z, q.W).Normalized();
		}
		Reference.Motion();
	}

	internal bool PickScan(CadRect bounds, Vector2 mouse, out CadPoint3 point)
	{
		// Invert projection separately. Inverting the combined view-projection loses
		// several pixels of precision for scans translated far from the origin.
		Vector2 local = ToCameraPoint(bounds, mouse);
		Matrix4x4.Invert(camera.Projection, out var inverse);
		Vector4 near = Vector4.Transform(new Vector4(2*local.X/bounds.Width-1, 1-2*local.Y/bounds.Height, 0, 1), inverse);
		Vector3 eye = new Vector3(near.X, near.Y, near.Z) / near.W;
		var ray = new PickingRay(Vector3.Transform(eye, camera.World),
			Vector3.TransformNormal(orthographic ? -Vector3.UnitZ : eye, camera.World));
		bool hit = Reference.Source.Pick(ray, Reference.Model, out var source);
		point = CadPoint3.FromVector3(source - Reference.Source.Center);
		return hit;
	}

	private IEnumerable<CadPoint3> Anchors() =>
		mates.Select(m => m.Frame.Origin).Concat(mateCandidates.Select(c => c.Center));

	internal bool PickAnchor(CadRect bounds, Vector2 mouse, out CadPoint3 point)
	{
		var context = CreatePickContext(bounds, mouse);
		float best = 12 * 12, depth = float.PositiveInfinity;
		point = default;
		foreach (var anchor in Anchors())
		{
			var p = Project(anchor);
			if (!IsProjectedPointInClip(p)) continue;
			float d = Vector2.DistanceSquared(new(p.X, p.Y), ToCameraPoint(bounds, mouse));
			if (d < best || (d == best && p.Z < depth))
			{
				point = anchor;
				best = d;
				depth = p.Z;
			}
		}
		if (float.IsFinite(depth)) return true;
		if (context.NearestFace is not { } face) return false;
		point = CadPoint3.FromVector3(context.Ray.GetPoint(face.Distance));
		return true;
	}

	internal void DrawAnchors(RenderPass pass, CadRect bounds)
	{
		foreach (var anchor in Anchors())
		{
			var p = Project(anchor);
			if (!IsProjectedPointInClip(p)) continue;
			Vector2 pos = FromCameraPoint(bounds, new(p.X,p.Y));
			pass.FillRectangle(pos.X-4,pos.Y-4,8,8,new Color(94,235,219));
		}
	}
}
