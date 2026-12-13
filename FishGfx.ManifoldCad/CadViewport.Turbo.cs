using System.Numerics;
using System.Runtime.InteropServices;
using FishGfx.Cad;
using FishGfx.Graphics;
using FishGfx.Graphics.Drawables;

namespace FishGfx.ManifoldCad;

internal sealed class TurboModelDefinition
{
	internal static readonly string[] Names = ["Turbine","Bearing","Compressor","IWG","Rod"];
	internal static readonly Color[] Colors = [new(155,171,193),new(92,135,167),new(85,201,218),new(242,191,85),new(226,168,63)];
	internal static readonly Lazy<TurboModelDefinition[]> All = new(() => Names.Select(n=>new TurboModelDefinition(n)).ToArray());
	internal readonly Vector3[] Points, Normals;
	internal readonly uint[] Faces;
	private readonly int nx,ny,nz,ox,oy,oz;
	private readonly byte[] mask;
	internal readonly Lazy<CadTriangleBvh> Picking;

	private TurboModelDefinition(string name)
	{
		using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory,"TurboAssets",name+".mesh"));
		using var r = new BinaryReader(file);
		Points = new Vector3[r.ReadInt32()];
		Normals = new Vector3[Points.Length];
		Faces = new uint[r.ReadInt32()];
		file.ReadExactly(MemoryMarshal.AsBytes(Points.AsSpan()));
		file.ReadExactly(MemoryMarshal.AsBytes(Normals.AsSpan()));
		file.ReadExactly(MemoryMarshal.AsBytes(Faces.AsSpan()));
		nx=r.ReadInt32(); ny=r.ReadInt32(); nz=r.ReadInt32();
		ox=r.ReadInt32(); oy=r.ReadInt32(); oz=r.ReadInt32();
		mask=new byte[(nx*ny*nz+7)/8];
		file.ReadExactly(mask);
		Picking = new(()=>new CadTriangleBvh(new CadTessellation
		{
			Vertices=Points.Select(p=>new CadMeshVertex(p.X,p.Y,p.Z,0,0,1)).ToArray(),
			Indices=Faces, Faces=[new CadFaceRange(1,null,0,Faces.Length)]
		}));
	}
	internal bool Intersects(Vector3 p,float radius) =>
		p.X+radius>=(ox-.5f)*1.5f && p.X-radius<=(ox+nx-.5f)*1.5f &&
		p.Y+radius>=(oy-.5f)*1.5f && p.Y-radius<=(oy+ny-.5f)*1.5f &&
		p.Z+radius>=(oz-.5f)*1.5f && p.Z-radius<=(oz+nz-.5f)*1.5f;
	internal bool Contains(Vector3 p)
	{
		int x=(int)MathF.Round(p.X/1.5f)-ox, y=(int)MathF.Round(p.Y/1.5f)-oy, z=(int)MathF.Round(p.Z/1.5f)-oz;
		if ((uint)x>=nx || (uint)y>=ny || (uint)z>=nz) return false;
		int bit=(x*ny+y)*nz+z;
		return (mask[bit>>3] & (1<<(bit&7)))!=0;
	}
}

internal sealed partial class CadViewport
{
	internal TurboScanAnalysis.Hits[] TurboHits=[];
	internal void CenterHits(Vector3 center) { focus=center; distance=250; }
	internal TurboPlacement[] Turbos = [];
	private readonly Dictionary<(Guid,int), (Mesh3D Mesh,int Opacity)> turboMeshes = new();

	internal void FocusTurbo(TurboPlacement p,CadFrame? along=null)
	{
		if(along.HasValue) Align(along.Value);
		focus=TurboPlacement.Point(p.Inlet,new(-32,-32,78)).ToVector3();
		distance=orthographic?380:530;
	}

	internal Guid? PickTurbo(CadRect bounds,Vector2 mouse)
	{
		if(Turbos.Length==0) return null;
		var ctx=CreatePickContext(bounds,mouse);
		float depth=ctx.NearestFace?.Distance??float.MaxValue;
		Guid? selected=null;
		foreach(var p in Turbos)
			for(int i=0;i<5;i++)
			{
				if(!p.Shows(i) || !Matrix4x4.Invert(p.Matrix(i),out var inv)) continue;
				var dir=Vector3.TransformNormal(ctx.Ray.Direction,inv);
				var ray=new PickingRay(Vector3.Transform(ctx.Ray.Origin,inv),Vector3.Normalize(dir));
				if(TurboModelDefinition.All.Value[i].Picking.Value.TryIntersect(ray,out var hit) && hit.Distance/dir.Length()<depth)
				{
					selected=p.Id;
					depth=hit.Distance/dir.Length();
				}
			}
		return selected;
	}

	private void DrawTurbos(RenderPass pass)
	{
		foreach (var key in turboMeshes.Keys.ToArray())
			if (!Turbos.Any(p=>p.Id==key.Item1))
			{
				turboMeshes[key].Mesh.Dispose();
				turboMeshes.Remove(key);
			}
		foreach (var pose in Turbos)
		{
			int opacity=pose.Settings.Opacity;
			using var state=pass.PushState(pass.State with { BlendEnabled=opacity<100,DepthWriteEnabled=true });
			for(int i=0;i<5;i++)
			{
				if(!pose.Shows(i)) continue;
				var model=TurboModelDefinition.All.Value[i];
				var key=(pose.Id,i);
				var (mesh,alpha)=turboMeshes.GetValueOrDefault(key);
				if(mesh==null)
				{
					mesh=graphics.CreateMesh3D(BufferUsage.Static);
					mesh.SetVertices(model.Points);
					mesh.SetNormals(model.Normals);
					mesh.SetElements(model.Faces);
				}
				if(alpha!=opacity)
				{
					var c=TurboModelDefinition.Colors[i];
					var tint=new Color(c.R,c.G,c.B,(byte)(opacity*255/100));
					mesh.SetColors(model.Normals.Select(n=>Shade(tint,n,true)).ToArray());
					turboMeshes[key]=(mesh,opacity);
				}
				using(pass.PushModel(pose.Matrix(i))) pass.DrawMesh(mesh);
			}
		}
		using var overlay=pass.PushState(pass.State with {DepthTestEnabled=false,DepthWriteEnabled=false});
		foreach(var hits in TurboHits)
			if(hits.Points.Length>0 && Turbos.Any(t=>t.Id==hits.Id && t.Settings.Highlight))
				pass.DrawPoint(hits.Points,3.5f);
	}
}
