using FishGfx.Cad;
using FishGfx.Graphics;
using System.Numerics;
using static FishGfx.ManifoldCad.RunnerClearanceService;

namespace FishGfx.ManifoldCad;

internal enum PipeDisplay { Transparent, Solid, Centerlines }

internal sealed partial class CadViewport
{
	private sealed record DisplayTube(RunnerPreviewMesh Mesh, RunnerFeature Source, CubicSpan Shape, PipeDisplay Mode, bool Selected);
	private readonly Dictionary<(Guid, Guid), DisplayTube> pipeCache = new();
	private readonly List<Surface> fixedSurfaces = new();
	internal Guid? HoverRunner;
	internal PipeDisplay Pipes;
	internal ClearanceHit Gap = ClearanceHit.None;
	internal double DesiredGap;
	private readonly Dictionary<Guid, Route> routes = new();
	private readonly Dictionary<Guid, (RunnerEvaluationResult Result, CadTriangleBvh Bvh)> tubeSurfaces = new();

	private float[] Opening(RunnerFeature feature)
	{
		var input = feature.InputProfile;
		if (input.MateId is not Guid id || input.MateTopologyKind != CadTopologyKind.ClosedProfile) return null;
		return FindPortOutline(id)?.OuterRadii(feature.EntryFrame, input.WallThicknessMillimetres);
	}
	private (Guid? Owner, CubicSpan[] Spans, Matrix4x4 Scan, bool Refined) measured;
	private long lastGap;

	internal Route[] Routes => routes.Values.ToArray();
	internal Surface[] Surfaces()
	{
		if (Reference is { Usable: true, State.Visible: true, Proximity: not null })
			return [.. fixedSurfaces, new("Scan", Reference.Proximity, null, null, Reference.Model)];
		return fixedSurfaces.ToArray();
	}

	private void PruneClearance()
	{
		fixedSurfaces.Clear();
		routes.Clear();
		measured = default;
		Gap = ClearanceHit.None;
		foreach (var id in tubeSurfaces.Keys.Where(id => !paths.ContainsKey(id)).ToArray()) tubeSurfaces.Remove(id);
		foreach (var pair in pipeCache.Keys.Where(k => !paths.TryGetValue(k.Item1, out var path) ||
			path.Sections.All(f => f.Feature.NodeId != k.Item2)).ToArray())
		{
			pipeCache[pair].Mesh.Dispose();
			pipeCache.Remove(pair);
		}
	}

	private void CacheClearance(ManifoldProject project)
	{
		PruneClearance();
		foreach (var item in items.Where(i => !i.IsRunner))
			fixedSurfaces.Add(new("Part", item.Bvh, item.PartId, null, Matrix4x4.Identity));
		foreach (var runner in project.Runners)
		{
			if (!paths.TryGetValue(runner.Id, out var path)) continue;
			var part = project.Mates.FirstOrDefault(m => m.Id == runner.StartMateId)?.PartId;
			routes[runner.Id] = Sample(runner.Id, part, project.GetEndpointConstraint(runner)?.CollectorSystemId,
				path.Result.EditFeatures, null, 24);
		}
		foreach (var system in project.CollectorSystems)
		{
			// The routing solver builds the moving collector wall from its own
			// snapshot and excludes this obsolete surface from its obstacles.
			if (Builder.Routing?.Layout?.Id == system.Id) continue;
			var results = system.Inlets.Select(i => paths.GetValueOrDefault(i.Binding.RunnerId)?.Result).ToArray();
			if (results.Any(r => r?.Success != true)) continue;
			var model = EvaluatedMesh(results, system);
			var walls = new CadTessellation
			{
				Vertices = model.Vertices,
				Indices = model.Indices,
				Faces = model.Faces.Where(face => face.Sources.Any(s => s.OwnerId == system.Id)).ToArray()
			};
			fixedSurfaces.Add(new("Collector", new(walls), null, system.Id, Matrix4x4.Identity));
		}
	}

	private void UpdateGap()
	{
		if (activeRunnerId is not Guid id || !routes.TryGetValue(id, out var baseRoute)) { Gap = ClearanceHit.None; measured = default; return; }
		var spans = LiveCurve?.Current;
		bool refine = spans == null;
		var key = (activeRunnerId, spans, Reference is { Usable: true, State.Visible: true, Proximity: not null } ? Reference.Model : default, refine);
		if (measured == key || !refine && Environment.TickCount64 - lastGap < 45) return;
		measured = key;
		lastGap = Environment.TickCount64;
		var route = refine ? baseRoute : Sample(id, baseRoute.Part, baseRoute.Collector, LiveCurve.Features, spans);
		Gap = Measure(route, routes.Values, Surfaces(), refine);
		// Near a different pipe, also test the swept route against its profiled
		// preview. Keep the more conservative result for the warning.
		if (!refine || Gap.Gap > DesiredGap + 10) return;
		foreach (var (other, path) in paths)
		{
			if (other == id || !path.Result.Success) continue;
			var near = Measure(route, [routes[other]], [], false);
			if (near.Object != "Runner" || near.Gap > DesiredGap + 10) continue;
			if (!tubeSurfaces.TryGetValue(other, out var cached) || cached.Result != path.Result)
				tubeSurfaces[other] = cached = (path.Result, new(PreviewMesh([path.Result])));
			var check = Measure(route, [], [new("Runner", cached.Bvh, null, null, Matrix4x4.Identity)], true);
			if (check.Gap < Gap.Gap) Gap = check;
		}
	}

	internal double MeshUpdateMs;
	private void DrawPipes(RenderPass pass)
	{
		MeshUpdateMs = 0;
		UpdateGap();
		if (Pipes == PipeDisplay.Centerlines) return;
		bool solid = Pipes == PipeDisplay.Solid;
		using var state = pass.PushState(pass.State with { BlendEnabled = !solid, DepthWriteEnabled = solid });
		foreach (var (id, path) in paths)
		{
			if (Isolated.HasValue && id != Isolated) continue;
			bool active = id == activeRunnerId || id==HoverRunner;
			foreach (var section in path.Sections)
			{
				var f = section.Feature;
				var key = (id, f.NodeId);
				var shape = LiveSpan(f);
				if (!pipeCache.TryGetValue(key, out var record) || record.Source != f || record.Shape != shape ||
					record.Mode != Pipes || record.Selected != active)
				{
					long start = System.Diagnostics.Stopwatch.GetTimestamp();
					var mesh = record?.Mesh ?? new RunnerPreviewMesh(graphics);
					mesh.Highlight = active;
					mesh.Opacity = (byte)(solid ? 255 : active ? 82 : 45);
					mesh.Begin();
					double r0 = f.InputProfile.ApproximateOuterRadiusMillimetres;
					double r1 = f.OutputProfile.ApproximateOuterRadiusMillimetres;
					if (f.Kind == RunnerFeatureKind.CubicBezier) mesh.Append(shape, r1, null, 20);
					else if (section.Samples.Length == 2 && Opening(f) is { } profile)
					{
						var a = f.EntryFrame.Origin;
						var b = f.ExitFrame.Origin;
						mesh.Append(new(a, CadPoint3.Lerp(a, b, 1d / 3), CadPoint3.Lerp(a, b, 2d / 3), b), r1, profile: profile, entry: f.EntryFrame);
					}
					else
					{
						var p = section.Samples;
						for (int i = 1; i < p.Length; i++)
						{
							mesh.StartRadius = r0 + (r1 - r0) * (i - 1) / (p.Length - 1);
							mesh.Append(new(p[i - 1], CadPoint3.Lerp(p[i - 1], p[i], 1d / 3), CadPoint3.Lerp(p[i - 1], p[i], 2d / 3), p[i]),
								r0 + (r1 - r0) * i / (p.Length - 1), null, 20);
						}
						mesh.StartRadius = null;
					}
					mesh.Upload();
					MeshUpdateMs += System.Diagnostics.Stopwatch.GetElapsedTime(start).TotalMilliseconds;
					pipeCache[key] = record = new(mesh, f, shape, Pipes, active);
				}
				record.Mesh.Draw(pass);
			}
		}
	}
}
