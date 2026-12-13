using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;
using FishGfx.Graphics.Drawables;

namespace FishGfx.ManifoldCad;

internal sealed partial class CadViewport
{
	internal sealed record Port(NativeTopologyDescriptor Descriptor, CadPoint3 Center,
		CadPoint3 Axis, Vector3[] Lines, bool Small)
	{
		internal bool Occupied;
		internal PortOutline Outline { get; } = new(Lines);
	}

	private readonly List<Port> ports = new();
	private readonly List<RunnerPreviewMesh> tubes = new();
	private int tubeCount;
	private Mesh3D guides;
	private Vertex3[] guideVertices = new Vertex3[512];
	private int guideCount;
	internal ConstructionController Builder { get; set; }
	internal BezierDraftState Dragging => bezierDraft;
	internal float CameraScale => distance;
	internal bool PointerBusy => im3dInteraction.OwnsPointer || activeBezierHandle.HasValue;
	internal Vector3 Project(CadPoint3 p) => camera.WorldToScreen(p.ToVector3());
	internal PickingRay Ray(Vector2 local) => camera.CreatePickingRay(local);

	private void CachePorts(CadPart part, IReadOnlyList<NativeTopologyDescriptor> topology)
	{
		ports.RemoveAll(p => p.Descriptor.Topology.PartId == part.Id);
		var item = items.FirstOrDefault(i => i.PartId == part.Id);
		if (item == null) return;
		var profiles = topology.Where(t => t.Topology.Kind == CadTopologyKind.ClosedProfile).ToArray();
		double largest = profiles.Select(t => t.RadiusMillimetres).DefaultIfEmpty().Max();
		var wires = item.Tessellation.ProfileEdges.ToLookup(e => e.TopologyId);
		foreach (var profile in profiles)
		{
			var center = part.Transform.TransformPoint(profile.Center);
			var axis = part.Transform.TransformDirection(profile.Axis).Normalized();
			var lines = BuildEdgeLineVertices(wires[profile.Topology.TopologyId]);
			ports.Add(new(profile, center, axis, lines, profile.RadiusMillimetres < largest * 0.55));
		}
	}

	private bool FacesCamera(Port p) => Vector3.Dot(p.Axis.ToVector3(), orthographic
		? -camera.WorldForwardNormal : camera.Position - p.Center.ToVector3()) > 0;

	internal Port[] VisiblePorts(CadRect bounds)
	{
		ConfigureCamera((int)bounds.Width, (int)bounds.Height);
		return ports.Where(p => !p.Small && FacesCamera(p)).OrderByDescending(p => p.Descriptor.RadiusMillimetres).ToArray();
	}

	internal Port FindPort(CadRect bounds, Vector2 mouse)
	{
		var context = CreatePickContext(bounds, mouse);
		Port best = null;
		float closest = context.NearestFace?.Distance + 0.15f ?? float.PositiveInfinity;
		foreach (var p in ports)
		{
			if (p.Occupied || (p.Small && !Builder.AllPorts) || !FacesCamera(p)) continue;
			if (!TryIntersectPlane(context.Ray, p.Center.ToVector3(), p.Axis.ToVector3(), out var hit)) continue;
			float depth = Vector3.Distance(context.Ray.Origin, hit);
			if (depth > closest) continue;
			// Odd-even test on the tessellated wire works for slots and circular ports.
			var frame = new CadFrame(p.Center, p.Axis, new(1,0,0));
			var h = frame.InverseTransformPoint(CadPoint3.FromVector3(hit));
			bool inside = false;
			for (int i = 0; i < p.Lines.Length; i += 2)
			{
				var a = frame.InverseTransformPoint(CadPoint3.FromVector3(p.Lines[i]));
				var b = frame.InverseTransformPoint(CadPoint3.FromVector3(p.Lines[i+1]));
				if ((a.Y > h.Y) != (b.Y > h.Y) && h.Z < (b.Z-a.Z)*(h.Y-a.Y)/(b.Y-a.Y)+a.Z)
					inside = !inside;
			}
			if (!inside) continue;
			best = p;
			closest = depth;
		}
		return best;
	}

	internal void ExerciseHandle(CurveDisplayOverlay overlay, double offset)
	{
		bezierDraft ??= BezierDraftState.Create(overlay);
		var point = bezierDraft.Start + bezierDraft.EntryFrame.Tangent * (35 + offset);
		MoveHandle(RunnerPathPointKind.Control1, point);
		BezierDraftPreviewChanged?.Invoke(bezierDraft, RunnerPathPointKind.Control1);
	}

	internal void ResetTubes()
	{
		tubeCount = 0;
		compactVisible = false;
	}
	internal RunnerPreviewMesh NextTube()
	{
		if (tubeCount == tubes.Count) tubes.Add(new(graphics));
		var tube = tubes[tubeCount++];
		tube.Tint = null;
		tube.Opacity = 170;
		tube.Highlight = false;
		tube.Begin();
		return tube;
	}

	private void Line(Vector3 a, Vector3 b, Color color)
	{
		if (guideCount + 2 > guideVertices.Length) Array.Resize(ref guideVertices, guideVertices.Length * 2);
		guideVertices[guideCount++] = new(a, color);
		guideVertices[guideCount++] = new(b, color);
	}

	private void DrawConstruction(RenderPass pass)
	{
		guideCount = 0;
		using var curveState = Builder.Tool == BuildTool.CurveEdit
			? pass.PushState(pass.State with { DepthTestEnabled = false, DepthWriteEnabled = false }) : null;
		if (Builder.Tool == BuildTool.CurveEdit) DrawCurvePaths();
		var cyan = new Color(65,207,230);
		var amber = new Color(255,182,60);
		if (Builder.Tool == BuildTool.Runner || Builder.Routing is { Layout: null })
		{
			foreach (var p in ports)
			{
				if (p.Occupied || (p.Small && !Builder.AllPorts) || !FacesCamera(p)) continue;
				if (Builder.Draft?.Mate.Topology == p.Descriptor.Topology) continue;
				bool hot = Builder.Hover == p || Builder.Routing?.Drafts.Any(d => d.Mate.Topology == p.Descriptor.Topology) == true;
				var offset = p.Axis.ToVector3() * Math.Max(0.5f, distance * 0.002f);
				for (int i = 0; i < p.Lines.Length; i += 2)
					Line(p.Lines[i]+offset, p.Lines[i+1]+offset, hot ? amber : cyan);
				if (hot)
				{
					var a = p.Center.ToVector3();
					var d = p.Axis.ToVector3() * (float)p.Descriptor.RadiusMillimetres * 2;
					Line(a, a+d, amber);
					foreach (int sign in new[] { -1, 1 })
						Line(a+d, a+d*0.78f + camera.WorldRightNormal * (sign*d.Length()*0.1f), amber);
				}
			}
		}
		if (Builder.Draft is { } draft)
		{
			var center = draft.Anchor.ToVector3();
			var plane = new CadFrame(draft.Anchor, draft.PlaneNormal, new(1,0,0));
			var u = plane.Normal.ToVector3() * 10;
			var v = plane.Binormal.ToVector3() * 10;
			for (int i = -5; i <= 5; i++)
			{
				var color = new Color(64,109,125,155);
				Line(center+u*i-v*5, center+u*i+v*5, color);
				Line(center+v*i-u*5, center+v*i+u*5, color);
			}
			Line(draft.Frame.Origin.ToVector3(), draft.Start.ToVector3() + draft.Frame.Tangent.ToVector3()*40, amber);
			foreach (var point in draft.Points) pass.DrawPoint(new Vertex3(point.ToVector3(), amber), 9);
			if (draft.Cursor is { } cursor) pass.DrawPoint(new Vertex3(cursor.ToVector3(), cyan), 11);
		}
		if (Builder.Ends.Count > 0 && !compactVisible)
		{
			using var overlay = pass.PushState(pass.State with { DepthTestEnabled = false, DepthWriteEnabled = false });
			foreach (var end in Builder.Ends)
				pass.DrawPoint(new Vertex3(end.Value.ToVector3(), Builder.Selected.Contains(end.Key)
					? new Color(88,230,149) : cyan), 17);
		}
		if (Builder.Routing is { ShowGap:true, Answer: { } answer } && double.IsFinite(answer.Clearance.Gap))
		{
			var a = answer.Clearance.A.ToVector3();
			var b = answer.Clearance.B.ToVector3();
			using var gapState = pass.PushState(pass.State with { DepthTestEnabled = false, DepthWriteEnabled = false });
			pass.DrawPoint(new Vertex3(a,amber),9);
			pass.DrawPoint(new Vertex3(b,cyan),7);
			pass.DrawLine(new Vertex3(a,amber),new Vertex3(b,cyan),2);
		}
		if (guideCount > 0)
		{
			guides ??= graphics.CreateMesh3D(BufferUsage.Dynamic);
			guides.PrimitiveType = PrimitiveType.Lines;
			guides.SetVertices(guideVertices, guideCount, false, true);
			pass.DrawMesh(guides);
		}
		if (compactVisible)
		{
			if (compactPrefixes != null) pass.DrawMesh(compactPrefixes);
			using (pass.PushModel(compactPose)) pass.DrawMesh(compactMesh);
		}
		if (tubeCount == 0) return;
		using var state = pass.PushState(pass.State with { DepthWriteEnabled = compactVisible && Builder.Routing == null, BlendEnabled = !compactVisible || Builder.Routing != null });
		for (int i = 0; i < tubeCount; i++) tubes[i].Draw(pass);
	}
}
