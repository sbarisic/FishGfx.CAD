using System.IO.MemoryMappedFiles;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Text;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal record ReferenceLevel(Vector3[] Positions, Vector3[] Normals, Color[] Colors, uint[] Indices);

// The original stays mapped for landmark picking. Only the three display levels go to the GPU.
internal sealed unsafe class PlyReferenceLoader : IDisposable
{
	private readonly MemoryMappedFile file;
	private readonly MemoryMappedViewAccessor view;
	private byte* data;
	private int vertexCount, stride, header, normalOffset = -1, colorOffset = -1;
	private long faceOffset;
	private Vector3 min = new(float.PositiveInfinity), max = new(float.NegativeInfinity);
	internal Vector3 Center => (min + max) * 0.5f;
	internal float Size => (max - min).Length();
	internal int FaceCount { get; private set; }

	// Each triangle belongs to one cell. Bounds include the full triangles, even across cell borders.
	private struct Cell
	{
		internal Vector3 Min, Max;
		internal int Head;
	}
	private const int Grid = 48;
	private readonly Cell[] cells = new Cell[Grid * Grid * Grid];
	private int[] next;

	internal PlyReferenceLoader(string path, CancellationToken token)
	{
		using FileStream stream = File.Open(path, FileMode.Open, FileAccess.Read, FileShare.Read);
		ReadHeader(stream);
		file = MemoryMappedFile.CreateFromFile(stream, null, 0, MemoryMappedFileAccess.Read, HandleInheritability.None, true);
		try
		{
			view = file.CreateViewAccessor(0, 0, MemoryMappedFileAccess.Read);
			byte* pointer = null;
			view.SafeMemoryMappedViewHandle.AcquirePointer(ref pointer);
			data = pointer + view.PointerOffset;
			for (int i = 0; i < vertexCount; i++)
			{
				if ((i & 65535) == 0) token.ThrowIfCancellationRequested();
				Vector3 p = Point(i);
				min = Vector3.Min(min, p);
				max = Vector3.Max(max, p);
				if (!float.IsFinite(p.LengthSquared())) throw new InvalidDataException("Non-finite PLY vertex.");
			}
			if (!float.IsFinite(Size) || Size <= 0) throw new InvalidDataException("Empty scan bounds.");
			BuildIndex(token);
		}
		catch { Dispose(); throw; }
	}

	private void ReadHeader(Stream stream)
	{
		string Line()
		{
			StringBuilder line = new();
			while (stream.Position < 65536 && stream.ReadByte() is int b && b >= 0)
			{
				if (b == '\n') return line.ToString().Trim();
				line.Append((char)b);
			}
			throw new InvalidDataException("Truncated or oversized PLY header.");
		}
		if (Line() != "ply" || Line() != "format binary_little_endian 1.0")
			throw new InvalidDataException("Choose a binary little-endian PLY triangle mesh.");
		List<(string Type, string Name)> properties = new();
		bool faces = false, indices = false;
		while (true)
		{
			string[] words = Line().Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
			if (words is ["end_header"]) break;
			if (words is [] or ["comment" or "obj_info", ..]) continue;
			if (words is ["element", "vertex", var vertices] && vertexCount == 0 && !faces && int.TryParse(vertices, out vertexCount)) continue;
			if (words is ["element", "face", var count] && !faces && int.TryParse(count, out int n))
			{
				faces = true;
				FaceCount = n;
				continue;
			}
			if (!faces && words is ["property", var type, var name])
			{
				properties.Add((type, name));
				continue;
			}
			if (faces && !indices && words is ["property","list","uchar" or "uint8","int" or "int32" or "uint" or "uint32","vertex_indices" or "vertex_index"])
			{
				indices = true;
				continue;
			}
			throw new InvalidDataException("Unsupported PLY element or face property.");
		}
		void Fields(string names, bool bytes = false)
		{
			foreach (string name in names.Split(' '))
			{
				if (properties.Count == 0 || properties[0].Name != name ||
					(bytes ? properties[0].Type is not ("uchar" or "uint8") : properties[0].Type is not ("float" or "float32")))
					throw new InvalidDataException("Expected float XYZ, optional float normals and byte RGB.");
				stride += bytes ? 1 : 4;
				properties.RemoveAt(0);
			}
		}
		Fields("x y z");
		if (properties.FirstOrDefault().Name == "nx") { normalOffset = stride; Fields("nx ny nz"); }
		if (properties.FirstOrDefault().Name == "red") { colorOffset = stride; Fields("red green blue", true); }
		if (properties.Count != 0 || !indices || vertexCount < 3 || FaceCount < 1)
			throw new InvalidDataException("Expected a PLY triangle mesh with XYZ, optional normals and RGB.");
		header = (int)stream.Position;
		faceOffset = header + (long)vertexCount * stride;
		if (faceOffset + 13L * FaceCount != stream.Length || FaceCount > Array.MaxLength / 3 || vertexCount > Array.MaxLength)
			throw new InvalidDataException("Invalid PLY size. Only triangular faces are supported.");
	}

	private byte* Vertex(int i) => data + header + (long)i * stride;
	private Vector3 Point(int i) => Unsafe.ReadUnaligned<Vector3>(Vertex(i));
	private byte* Face(int i) => data + faceOffset + 13L * i;
	private static int Index(byte* f, int corner) => Unsafe.ReadUnaligned<int>(f + 1 + 4 * corner);

	private void BuildIndex(CancellationToken token)
	{
		next = new int[FaceCount];
		float step = (Grid - 1) / Size;
		for (int i = 0; i < FaceCount; i++)
		{
			if ((i & 65535) == 0) token.ThrowIfCancellationRequested();
			byte* f = Face(i);
			int a = Index(f, 0), b = Index(f, 1), c = Index(f, 2);
			if (*f != 3 || (uint)a >= vertexCount || (uint)b >= vertexCount || (uint)c >= vertexCount)
				throw new InvalidDataException($"Invalid triangle {i + 1} in scan.");
			Vector3 p = Point(a), q = Point(b), r = Point(c);
			Vector3 xyz = (p - min) * step;
			ref Cell cell = ref cells[((int)xyz.X * Grid + (int)xyz.Y) * Grid + (int)xyz.Z];
			next[i] = cell.Head;
			if (cell.Head == 0) cell.Min = cell.Max = p;
			cell.Head = i + 1;
			cell.Min = Vector3.Min(cell.Min, Vector3.Min(p, Vector3.Min(q, r)));
			cell.Max = Vector3.Max(cell.Max, Vector3.Max(p, Vector3.Max(q, r)));
		}
	}

	internal bool Pick(PickingRay worldRay, Matrix4x4 model, out Vector3 source)
	{
		source = default;
		if (!Matrix4x4.Invert(model, out var inverse)) return false;
		Vector3 origin = Vector3.Transform(worldRay.Origin, inverse);
		Vector3 dir = Vector3.Normalize(Vector3.TransformNormal(worldRay.Direction, inverse));
		float nearest = float.PositiveInfinity;
		foreach (ref readonly Cell cell in cells.AsSpan())
		{
			if (cell.Head == 0) continue;
			float lo = 0, hi = nearest;
			for (int j = 0; j < 3; j++)
			{
				if (dir[j] == 0)
				{
					if (origin[j] < cell.Min[j] || origin[j] > cell.Max[j]) hi = -1;
					continue;
				}
				float a = (cell.Min[j] - origin[j]) / dir[j], b = (cell.Max[j] - origin[j]) / dir[j];
				lo = Math.Max(lo, Math.Min(a, b));
				hi = Math.Min(hi, Math.Max(a, b));
			}
			if (lo > hi) continue;
			for (int id = cell.Head; id != 0; id = next[id - 1])
			{
				byte* f = Face(id - 1);
				Vector3 p = Point(Index(f, 0)), e = Point(Index(f, 1)) - p, g = Point(Index(f, 2)) - p;
				Vector3 h = Vector3.Cross(dir, g), s = origin - p;
				float det = Vector3.Dot(e, h);
				if (det == 0) continue;
				float u = Vector3.Dot(s, h) / det;
				if (u < 0 || u > 1) continue;
				Vector3 q = Vector3.Cross(s, e);
				float v = Vector3.Dot(dir, q) / det;
				if (v < 0 || u + v > 1) continue;
				float t = Vector3.Dot(g, q) / det;
				if (t >= 0 && t < nearest) nearest = t;
			}
		}
		if (!float.IsFinite(nearest)) return false;
		source = origin + dir * nearest;
		return true;
	}

	private struct Cluster
	{
		internal Vector3 Position, Normal, Color;
		internal int Count, Id;
	}

	internal Vector3[] TurboSamples(float scale,CancellationToken token)
	{
		var occupied=new HashSet<(int,int,int)>();
		var result=new List<Vector3>();
		float factor=scale/1.6f;
		for(int i=0;i<vertexCount;i++)
		{
			if((i&4095)==0) token.ThrowIfCancellationRequested();
			var p=Point(i);
			var v=(p-Center)*factor;
			if(occupied.Add(((int)MathF.Floor(v.X),(int)MathF.Floor(v.Y),(int)MathF.Floor(v.Z)))) result.Add(p);
		}
		return result.ToArray();
	}

	internal ReferenceLevel Simplify(int level, CancellationToken token)
	{
		float extent = Math.Max(max.X - min.X, Math.Max(max.Y - min.Y, max.Z - min.Z));
		float factor = (level switch { 0 => 285, 1 => 427, _ => 570 }) / extent;
		var buckets = new Dictionary<int, Cluster>();
		int[] remap = new int[vertexCount];
		for (int i = 0; i < vertexCount; i++)
		{
			if ((i & 32767) == 0) token.ThrowIfCancellationRequested();
			Vector3 p = Point(i), grid = (p - min) * factor;
			int key = ((int)grid.X << 20) | ((int)grid.Y << 10) | (int)grid.Z;
			ref Cluster item = ref CollectionsMarshal.GetValueRefOrAddDefault(buckets, key, out bool exists);
			if (!exists) item.Id = buckets.Count - 1;
			item.Count++;
			item.Position += p;
			if (normalOffset >= 0)
			{
				var normal = Unsafe.ReadUnaligned<Vector3>(Vertex(i) + normalOffset);
				if (float.IsFinite(normal.LengthSquared())) item.Normal += normal;
			}
			if (colorOffset >= 0)
			{
				byte* rgb = Vertex(i) + colorOffset;
				item.Color += new Vector3(rgb[0], rgb[1], rgb[2]);
			}
			remap[i] = item.Id;
		}
		var positions = new Vector3[buckets.Count];
		var normals = new Vector3[buckets.Count];
		var colors = new Color[buckets.Count];
		foreach (var item in buckets.Values)
		{
			positions[item.Id] = item.Position / item.Count;
			normals[item.Id] = item.Normal;
			Vector3 rgb = item.Color / item.Count;
			colors[item.Id] = colorOffset < 0 ? new Color(166, 174, 182) : new Color((byte)rgb.X, (byte)rgb.Y, (byte)rgb.Z);
		}
		List<uint> triangles = new(Math.Min(FaceCount * 3, buckets.Count * 6));
		for (int i = 0; i < FaceCount; i++)
		{
			if ((i & 65535) == 0) token.ThrowIfCancellationRequested();
			byte* f = Face(i);
			int a = remap[Index(f, 0)], b = remap[Index(f, 1)], c = remap[Index(f, 2)];
			if (a == b || a == c || b == c) continue;
			Vector3 n = Vector3.Cross(positions[b] - positions[a], positions[c] - positions[a]);
			if (n == Vector3.Zero) continue;
			if (normalOffset < 0) { normals[a] += n; normals[b] += n; normals[c] += n; }
			triangles.Add((uint)a); triangles.Add((uint)b); triangles.Add((uint)c);
		}
		if (triangles.Count == 0) throw new InvalidDataException("No usable triangles in the simplified scan.");
		for (int i = 0; i < normals.Length; i++)
			normals[i] = normals[i].LengthSquared() > 0 ? Vector3.Normalize(normals[i]) : Vector3.UnitZ;
		return new(positions, normals, colors, triangles.ToArray());
	}

	public void Dispose()
	{
		if (data != null) { view.SafeMemoryMappedViewHandle.ReleasePointer(); data = null; }
		view?.Dispose();
		file.Dispose();
	}
}
