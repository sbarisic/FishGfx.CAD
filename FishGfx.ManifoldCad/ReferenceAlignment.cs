using System.Numerics;
using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal static class ReferenceAlignment
{
	internal static Quaternion Orientation(this ReferenceMeshState state)
	{
		var r = state.Rotation.Normalized();
		return new((float)r.X, (float)r.Y, (float)r.Z, (float)r.W);
	}

	private static CadPoint3 Reflect(this ReferenceMeshState state, CadPoint3 offset) =>
		new(state.FlipX ? -offset.X : offset.X, state.FlipY ? -offset.Y : offset.Y, state.FlipZ ? -offset.Z : offset.Z);

	internal static CadPoint3 ToWorld(this ReferenceMeshState state, CadPoint3 centeredPoint) =>
		state.Position + state.Reflect(state.Rotation.Rotate(centeredPoint))*state.Scale;

	// The rotation gizmo requires a proper rotation. Conjugate it by the
	// reflection so dragging a world ring still turns in the indicated direction.
	// This conversion is its own inverse.
	internal static Quaternion GizmoRotation(this ReferenceMeshState state, Quaternion rotation)
	{
		var axis = state.Reflect(new(rotation.X,rotation.Y,rotation.Z));
		if (state.FlipX ^ state.FlipY ^ state.FlipZ) axis = -axis;
		return new(axis.ToVector3(),rotation.W);
	}

	internal static Matrix4x4 Model(this ReferenceMeshState state, Vector3 center) =>
		Matrix4x4.CreateTranslation(-center) * Matrix4x4.CreateFromQuaternion(state.Orientation())
		* Matrix4x4.CreateScale(state.Reflect(new(state.Scale,state.Scale,state.Scale)).ToVector3())
		* Matrix4x4.CreateTranslation(state.Position.ToVector3());

	internal static ReferenceMeshState Calibrate(ReferenceMeshState state, CadPoint3 a, CadPoint3 b, double mm)
	{
		double length = (a - b).Length;
		if (length <= 1e-10 || !double.IsFinite(mm) || mm <= 0)
			throw new ArgumentException("Pick distinct points and enter a positive length in mm.");
		double scale = mm / length;
		return state with { Scale = scale, Position = state.Position + state.Reflect(state.Rotation.Rotate(a)) * (state.Scale - scale),
			Calibrated = true, Locked = true };
	}

	// Source coordinates are relative to the scan center. Horn's quaternion fit gives a proper rotation.
	internal static (ReferenceMeshState State, double Rms) Fit(ReferenceMeshState state,
		IReadOnlyList<CadPoint3> source, IReadOnlyList<CadPoint3> target)
	{
		if (source.Count != target.Count || source.Count < 3)
			throw new ArgumentException("Pick at least three complete landmark pairs.");
		static CadPoint3[] Center(IReadOnlyList<CadPoint3> points, out CadPoint3 mean)
		{
			var c = mean = points.Aggregate(CadPoint3.Zero, (a, b) => a + b) / points.Count;
			var p = points.Select(v => v - c).ToArray();
			var far = p.MaxBy(v => v.LengthSquared);
			if (far.Length <= 1e-10 || p.Max(v => CadPoint3.Cross(v, far).Length) < 0.001 * far.LengthSquared)
				throw new ArgumentException("Spread points farther apart and off the same line.");
			for (int i = 0; i < p.Length; i++)
				for (int j = 0; j < i; j++)
					if ((p[i] - p[j]).Length < far.Length * 1e-6) throw new ArgumentException("Remove the duplicate landmark.");
			return p;
		}
		var a = Center(source, out var from);
		var b = Center(target, out var to);
		// Undo the selected reflection on the centered targets before fitting.
		for (int i = 0; i < b.Length; i++) b[i] = state.Reflect(b[i]);
		double[,] n = new double[4,4];
		double energy = 0;
		for (int i = 0; i < a.Length; i++)
		{
			var (x,y,z) = a[i];
			var (u,v,w) = b[i];
			energy += a[i].LengthSquared;
			n[0,0] += x*u+y*v+z*w;
			n[1,1] += x*u-y*v-z*w;
			n[2,2] += y*v-x*u-z*w;
			n[3,3] += z*w-x*u-y*v;
			n[0,1] += y*w-z*v;
			n[0,2] += z*u-x*w;
			n[0,3] += x*v-y*u;
			n[1,2] += x*v+y*u;
			n[1,3] += x*w+z*u;
			n[2,3] += y*w+z*v;
		}
		// Jacobi diagonalization also handles planar point sets and 180 degree rotations.
		double[,] vectors = new double[4,4];
		for (int i = 0; i < 4; i++)
		{
			vectors[i,i] = 1;
			for (int j = 0; j < i; j++) n[i,j] = n[j,i];
		}
		for (int sweep = 0; sweep < 16; sweep++)
		for (int i = 0; i < 4; i++)
		for (int j = i + 1; j < 4; j++)
		{
			if (n[i,j] == 0) continue;
			double angle = 0.5 * Math.Atan2(2*n[i,j], n[i,i]-n[j,j]);
			double c = Math.Cos(angle), s = Math.Sin(angle);
			void Rotate(ref double x, ref double y) => (x,y) = (c*x+s*y, c*y-s*x);
			for (int k = 0; k < 4; k++)
			{
				Rotate(ref n[k,i], ref n[k,j]);
				Rotate(ref vectors[k,i], ref vectors[k,j]);
			}
			for (int k = 0; k < 4; k++) Rotate(ref n[i,k], ref n[j,k]);
			n[i,j] = n[j,i] = 0;
		}
		int best = Enumerable.Range(0,4).MaxBy(i => n[i,i]);
		var rotation = new CadQuaternion(vectors[1,best], vectors[2,best], vectors[3,best], vectors[0,best]).Normalized();
		double scale = n[best,best] / energy;
		if (!(scale > 0) || !double.IsFinite(scale)) throw new ArgumentException("Check landmark correspondence.");
		double residual = 0;
		for (int i = 0; i < a.Length; i++) residual += (rotation.Rotate(a[i]) * scale - b[i]).LengthSquared;
		return (state with { Rotation = rotation, Scale = scale, Position = to - state.Reflect(rotation.Rotate(from)) * scale,
			Calibrated = true, Locked = true }, Math.Sqrt(residual / a.Length));
	}
}
