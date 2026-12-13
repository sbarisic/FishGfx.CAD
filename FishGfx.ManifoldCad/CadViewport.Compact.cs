using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;
using FishGfx.Graphics.Drawables;

namespace FishGfx.ManifoldCad;

internal sealed partial class CadViewport
{
	private readonly HashSet<Guid> replacedRunners = new();
	private CadCollectorSystem cachedCompact;
	private RunnerEvaluationResult[] cachedMembers;
	private Mesh3D compactMesh, compactPrefixes;
	private Matrix4x4 compactPose;
	private bool compactVisible;
	private double minimumArea;

	internal double ShowCompact(CadCollectorSystem system, CadFrame frame,
		IReadOnlyDictionary<Guid, RunnerEvaluationResult> evaluations, double[] draftBores = null)
	{
		// During placement only the pose and final runner curves change.
		bool rebuild = cachedCompact != system || (draftBores != null) != (cachedMembers?.Length == 0);
		for (int i = 0; i < system.Inlets.Count && !rebuild && draftBores == null; i++)
			rebuild = !ReferenceEquals(cachedMembers[i], evaluations[system.Inlets[i].Binding.RunnerId]);
		if (rebuild)
		{
			var members = draftBores != null ? [] : system.Inlets.Select(i => evaluations[i.Binding.RunnerId]).ToArray();
			var bores = draftBores ?? members.Select(m => Math.Sqrt(m.Chain.ActiveProfile.InnerAreaMillimetresSquared / Math.PI)).ToArray();
			var vertices = new List<CadMeshVertex>();
			var indices = new List<uint>();
			minimumArea = CompactCollectorMesh.Append(system,new(CadPoint3.Zero,new(1,0,0),new(0,1,0)),
				bores,vertices,indices,new());
			var prefix = draftBores != null ? null : PreviewMesh(members,trim:system);
			compactMesh?.Dispose();
			compactPrefixes?.Dispose();
			compactMesh = Upload(vertices,indices.ToArray(),new Color(40,202,224));
			compactPrefixes = prefix == null || prefix.Indices.Length == 0 ? null : Upload(prefix.Vertices,prefix.Indices,new Color(142,102,72));
			replacedRunners.Clear();
			replacedRunners.Add(system.Id);
			if (draftBores != null)
				foreach (var inlet in system.Inlets)
					if (inlet.Binding != null) replacedRunners.Add(inlet.Binding.RunnerId);
			foreach (var member in members) replacedRunners.Add(member.RunnerId);
			cachedCompact = system;
			cachedMembers = members;
		}
		var x = frame.Tangent.ToVector3();
		var y = frame.Normal.ToVector3();
		var z = frame.Binormal.ToVector3();
		var p = frame.Origin.ToVector3();
		compactPose = new(x.X,x.Y,x.Z,0,y.X,y.Y,y.Z,0,z.X,z.Y,z.Z,0,p.X,p.Y,p.Z,1);
		compactVisible = true;
		return minimumArea;

		Mesh3D Upload(IEnumerable<CadMeshVertex> source, uint[] elements, Color color)
		{
			var mesh = graphics.CreateMesh3D(BufferUsage.Static);
			mesh.SetVertices(source.Select(v => new Vector3(v.X,v.Y,v.Z)).ToArray());
			mesh.SetColors(source.Select(v => Shade(color,new Vector3(v.NormalX,v.NormalY,v.NormalZ),soft:true)).ToArray());
			mesh.SetElements(elements);
			return mesh;
		}
	}
}
