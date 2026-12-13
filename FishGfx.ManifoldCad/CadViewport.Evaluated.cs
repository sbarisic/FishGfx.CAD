using System.Numerics;
using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal sealed partial class CadViewport
{
	// A collector inlet can be reassigned. The flange outline always belongs
	// to the runner's start mate, including occupied and back-facing ports.
	internal PortOutline FindPortOutline(Guid mateId)
	{
		var mate = mates.Find(m => m.Id == mateId);
		return ports.Find(p => p.Descriptor.Topology.PartId == mate.PartId &&
			p.Descriptor.Topology.TopologyId == mate.TopologyId)?.Outline;
	}

	internal CadTessellation PreviewMesh(IEnumerable<RunnerEvaluationResult> runners, CadCollectorSystem system = null, CadCollectorSystem trim = null)
		=> EvaluatedMesh(runners, system, FindPortOutline, trim);

	// A committed preview needs face provenance and picking, unlike the transient
	// construction mesh. Build it once when the matching evaluation is published.
	internal static CadTessellation EvaluatedMesh(IEnumerable<RunnerEvaluationResult> runners,
		CadCollectorSystem system = null, Func<Guid, PortOutline> findOutline = null, CadCollectorSystem trim = null)
	{
		var vertices = new List<CadMeshVertex>();
		var indices = new List<uint>();
		var faces = new List<CadFaceRange>();
		Vector3 min = new(float.MaxValue), max = new(float.MinValue);
		Vector3 carried = default;
		void Add(CadPoint3[] path, double startRadius, double endRadius, CadGeometrySourceRef source,
			RunnerFeature feature = null, float[] opening = null)
		{
			if (path.Length < 2) return;
			int first = indices.Count;
			uint sides = (uint)(opening?.Length ?? 20);
			bool shapedStart = opening != null && feature.InputProfile.Kind == RunnerProfileKind.MateProfile;
			bool shapedEnd = shapedStart && feature.OutputProfile.Kind == RunnerProfileKind.MateProfile;
			if (feature == null) carried = default;
			for (int ring = 0; ring < path.Length; ring++)
			{
				// Match both sides of each section seam even on a sharp first bend.
				Vector3 tangent = feature != null && ring == 0 ? feature.EntryFrame.Tangent.ToVector3()
					: feature != null && ring == path.Length - 1 ? feature.ExitFrame.Tangent.ToVector3()
					: PreviewTangent(path, ring);
				carried = TransportPreviewNormal(tangent, carried);
				var binormal = Vector3.Cross(tangent, carried);
				float t = (float)ring / (path.Length - 1);
				uint offset = (uint)vertices.Count;
				for (uint side = 0; side < sides; side++)
				{
					var (sin, cos) = MathF.SinCos(side * MathF.Tau / sides);
					Vector3 n = carried * cos + binormal * sin;
					float start = shapedStart ? opening[side] : (float)startRadius;
					float end = shapedEnd ? opening[side] : (float)endRadius;
					Vector3 p = path[ring].ToVector3() + n * (start + (end - start) * t);
					if (shapedStart)
					{
						float difference = opening[(side+1) % sides] - opening[(side+sides-1) % sides];
						float slope = difference / (2 * start * MathF.Sin(MathF.Tau / sides));
						var outerNormal = n - (binormal * cos - carried * sin) * slope;
						if (!shapedEnd) outerNormal += tangent * ((start - end) / (float)feature.LengthMillimetres);
						n = Vector3.Normalize(Vector3.Lerp(outerNormal, n, shapedEnd ? 0 : t));
					}
					min = Vector3.Min(min, p);
					max = Vector3.Max(max, p);
					vertices.Add(new(p.X, p.Y, p.Z, n.X, n.Y, n.Z));
					if (ring == 0) continue;
					uint a = offset + side, b = offset + (side + 1) % sides;
					indices.Add(a-sides); indices.Add(b-sides); indices.Add(b);
					indices.Add(a-sides); indices.Add(b); indices.Add(a);
				}
			}
			faces.Add(new((ulong)faces.Count + 1,
				source.SourceKind == CadGeometrySourceKind.RunnerNode ? source.ElementGuid : null,
				first, indices.Count - first) { Sources = [source] });
		}
		var members = runners.ToArray();
		foreach (var result in members)
		{
			if (!result.Success) continue;
			var first = result.Chain.Features[0];
			var input = first.InputProfile;
			var opening = input.MateId is Guid id && input.MateTopologyKind == CadTopologyKind.ClosedProfile
				? findOutline?.Invoke(id)?.OuterRadii(first.EntryFrame, input.WallThicknessMillimetres)
				: null;
			carried = first.EntryFrame.Normal.ToVector3();
			var stop = trim?.Inlets.FirstOrDefault(i => i.Binding.RunnerId == result.RunnerId)?.Binding.TerminalBezierNodeId;
			foreach (var feature in result.Chain.Features)
			{
				if (feature.NodeId == stop) break;
				Add(SampleFeature(feature), feature.InputProfile.ApproximateOuterRadiusMillimetres,
					feature.OutputProfile.ApproximateOuterRadiusMillimetres,
					new(CadGeometrySourceKind.RunnerNode, result.RunnerId, feature.NodeId.ToString()), feature, opening);
			}
		}
		if (system?.CompactRadial == true)
		{
			var bores = system.Inlets.Select(i => Math.Sqrt(members.Single(m => m.RunnerId == i.Binding.RunnerId)
				.Chain.ActiveProfile.InnerAreaMillimetresSquared / Math.PI)).ToArray();
			int start = vertices.Count;
			CompactCollectorMesh.Append(system,system.OutletFrame,bores,vertices,indices,faces);
			for (int i = start; i < vertices.Count; ++i)
			{
				var v = vertices[i];
				var p = new Vector3(v.X,v.Y,v.Z);
				min = Vector3.Min(min,p);
				max = Vector3.Max(max,p);
			}
		}
		else if (system != null)
			foreach (var inlet in system.Inlets)
			{
				if (inlet.BranchPath?.IsFeasible != true) continue;
				Add(CadCollectorBranchSolver.Sample(inlet.BranchPath, system.OutletFrame,
					system.GetWorldInletFrame(inlet).Origin), inlet.BranchOuterRadiusMillimetres,
					system.OutletProfile.OuterRadiusMillimetres,
					new(CadGeometrySourceKind.CollectorInlet, system.Id, inlet.Id.ToString()));
			}
		return new CadTessellation
		{
			Vertices = vertices.ToArray(), Indices = indices.ToArray(), Faces = faces.ToArray(),
			Minimum = CadPoint3.FromVector3(min), Maximum = CadPoint3.FromVector3(max),
		};
	}
}
