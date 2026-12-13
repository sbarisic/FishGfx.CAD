using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

// Tessellate only the exposed parts of the inlet lobes. The bore and the
// outside merge independently, just as in the two native Boolean unions.
internal static class CompactCollectorMesh
{
	private readonly record struct Sample(CadPoint3 Point, CadPoint3 Normal, double Clearance);
	private const int Sides = 80, Steps = 32;

	internal static double Append(CadCollectorSystem system, CadFrame frame,
		IReadOnlyList<double> bores, List<CadMeshVertex> vertices, List<uint> indices, List<CadFaceRange> faces)
	{
		int count = system.Inlets.Count;
		double length = system.MergeLength, tail = system.OutletTransitionSetback;
		double ring = CompactCollector.JoinRing(system), bore = CompactCollector.JoinBore(system);
		double wall = system.OutletProfile.WallThicknessMillimetres;
		double outlet = system.OutletProfile.InnerRadiusMillimetres;
		var axis = new CadPoint3(1,0,0);
		var (centerHandle,radiusHandle) = CompactCollector.JoinHandle(count,ring);
		double handleScale = system.HasG25 ? (length-tail)/(tail-G25Flange.Back) : 0;
		var centers = system.Inlets.Select(i => i.LocalFrame.Origin with { X = 0 }).ToArray();
		var directions = centers.Select(c => c.Normalized()).ToArray();
		var areas = new double[Steps + 1];
		var layer = new CadPoint3[count];
		var radii = new double[count];
		var projectedScale = new double[count];
		var previous = new Sample[Sides];
		var current = new Sample[Sides];
		int first = indices.Count;
		void Face(CadGeometrySourceRef source)
		{
			faces.Add(new((ulong)faces.Count + 1, null, first, indices.Count - first) { Sources = [source] });
			first = indices.Count;
		}

		uint Vertex(CadPoint3 p, CadPoint3 n)
		{
			var v = frame.TransformLocalPoint(p).ToVector3();
			var normal = frame.TransformLocalDirection(n).ToVector3();
			vertices.Add(new(v.X,v.Y,v.Z,normal.X,normal.Y,normal.Z));
			return (uint)vertices.Count - 1;
		}

		void Patch(Sample a, Sample b, Sample c, Sample d, bool reverse)
		{
			// Clip a parametric quad at the boundary with the neighboring lobes.
			Span<Sample> quad = [a,b,c,d];
			Span<uint> polygon = stackalloc uint[8];
			int n = 0;
			var last = d;
			foreach (var p in quad)
			{
				if ((last.Clearance < 0) != (p.Clearance < 0))
				{
					double t = last.Clearance / (last.Clearance - p.Clearance);
					polygon[n++] = Vertex(last.Point + t*(p.Point-last.Point),
						(last.Normal + t*(p.Normal-last.Normal)).Normalized());
				}
				if (p.Clearance >= 0) polygon[n++] = Vertex(p.Point,p.Normal);
				last = p;
			}
			for (int k = 2; k < n; k++)
			{
				indices.Add(polygon[0]);
				indices.Add(polygon[reverse ? k : k-1]);
				indices.Add(polygon[reverse ? k-1 : k]);
			}
		}

		CadPoint3 Unit(double angle) => new(0, Math.Cos(angle), Math.Sin(angle));
		double angle = CompactCollector.EntryDegrees(system)*Math.PI/180;
		double runIn = length-tail;
		double offset = runIn*Math.Tan(angle);
		CadPoint3 Tilt(CadPoint3 u, CadPoint3 radial, double sin, double cos) =>
			u + (axis*sin + radial*(cos-1))*CadPoint3.Dot(u,radial);
		void Rim(CadPoint3 center, double inner, double outer, int slot = -1)
		{
			bool entrance = slot >= 0;
			var normal = entrance ? -system.Inlets[slot].LocalFrame.Tangent : axis;
			var (sin,cos) = Math.SinCos(angle);
			Sample At(int i, double r)
			{
				var u = Unit(Math.Tau*i/Sides);
				if (entrance) u = Tilt(u,directions[slot],sin,cos);
				return new(center + r*u,normal,1);
			}
			for (int i = 0; i < Sides; ++i)
				Patch(At(i,outer),At(i+1,outer),At(i+1,inner),At(i,inner),entrance);
		}

		for (int i = 0; i < count; ++i)
		{
			var inlet = system.Inlets[i];
			Rim(inlet.LocalFrame.Origin, bores[i], inlet.BranchOuterRadiusMillimetres, i);
			for (int skin = 0; skin < 2; ++skin)
			{
				bool inner = skin == 1;
				double endRadius = bore + (inner ? 0 : wall);
				double startRadius = inner ? bores[i] : inlet.BranchOuterRadiusMillimetres;
				for (int k = 0; k <= Steps; ++k)
				{
					double t = (double)k/Steps, blend = t*t*(3-2*t);
					double handle = -3*t*t*(1-t)*handleScale;
					double db = 6*t*(1-t), dh = 3*t*(3*t-2)*handleScale;
					var radial = directions[i];
					var motion = axis*runIn + (radial*ring-centers[i])*db
						+ radial*(centerHandle*dh-offset*(1-t)*(1-3*t));
					// Follow the native cubic interpolation of corresponding rim points.
					// The tilted circle contributes only its original radius as it fades.
					var rimDelta = (inlet.LocalFrame.Normal-radial)*startRadius;
					for (int j = 0; j < count; j++)
					{
						layer[j] = centers[j]*(1-blend) + directions[j]*(ring*blend + centerHandle*handle - offset*t*(1-t)*(1-t));
						double start = inner ? bores[j] : system.Inlets[j].BranchOuterRadiusMillimetres;
						radii[j] = start + (endRadius-start)*blend + radiusHandle*handle;
						double projected = radii[j] - start*(1-blend)*(1-system.Inlets[j].LocalFrame.Tangent.X);
						projectedScale[j] = radii[j]/projected;
					}
					for (int s = 0; s < Sides; ++s)
					{
						var u = Unit(Math.Tau*s/Sides);
						var du = CadPoint3.Cross(axis,u);
						var delta = rimDelta*CadPoint3.Dot(u,radial);
						var p = layer[i] + u*radii[i] + delta*(1-blend);
						double clearance = double.MaxValue;
						for (int j = 0; j < count; j++)
						{
							if (j == i) continue;
							// Clip against the projected ellipse of the adjacent lobe.
							var v = (p-layer[j]) with { X = 0 };
							v += directions[j]*(CadPoint3.Dot(v,directions[j])*(projectedScale[j]-1));
							clearance = Math.Min(clearance, v.Length - radii[j]);
						}
						var dt = motion + u*((endRadius-startRadius)*db + radiusHandle*dh) - delta*db;
						var around = du*radii[i] + rimDelta*(CadPoint3.Dot(du,radial)*(1-blend));
						var normal = CadPoint3.Cross(around,dt).Normalized();
						current[s] = new(p + axis*(t*(length-tail)-length), inner ? -normal : normal, clearance);
					}
					for (int s = 0; s < Sides; ++s)
					{
						int next = (s+1)%Sides;
						if (k > 0) Patch(previous[s],previous[next],current[next],current[s],inner);
						if (!inner) continue;
						// Signed area of the exposed arcs, including any central void.
						var a = current[s];
						var b = current[next];
						double fraction = a.Clearance >= 0 && b.Clearance >= 0 ? 1 :
							a.Clearance < 0 && b.Clearance < 0 ? 0 :
							Math.Max(a.Clearance,b.Clearance)/Math.Abs(a.Clearance-b.Clearance);
						double rise = rimDelta.X*(1-blend);
						double slope = rise*projectedScale[i]/radii[i];
						areas[k] += CadPoint3.Cross(a.Point,b.Point).X * fraction/2 * Math.Sqrt(1+slope*slope);
					}
					(previous,current) = (current,previous);
				}
			}
			Face(new(CadGeometrySourceKind.CollectorInlet,system.Id,inlet.Id.ToString()));
		}

		if (system.HasG25)
		{
			// Match the native rational half-arcs and four axial control rows.
			double alpha = Math.PI/count, run = tail-G25Flange.Back;
			double minimum = Math.Min(system.OutletArea, areas.Min()*(Math.Tau/Sides)/Math.Sin(Math.Tau/Sides));
			const int axialSteps = 16;
			int halfSides = Math.Max(12,Sides/(2*count));
			var sectionAreas = new double[axialSteps+1];
			foreach (var u in directions)
			{
				var v = CadPoint3.Cross(axis,u);
				for (int skin = 0; skin < 2; ++skin)
				{
					bool inner = skin == 1;
					double r = bore + (inner ? 0 : wall);
					double beta = alpha + Math.Asin(ring*Math.Sin(alpha)/r);
					double betaHandle = (centerHandle-ring*radiusHandle/r)*Math.Sin(alpha)
						/ Math.Sqrt(r*r-ring*ring*Math.Sin(alpha)*Math.Sin(alpha));
					double end = (inner ? G25Flange.Bore : G25Flange.Neck)/2;
					(CadPoint3 P, double W) Arc(double angle, double s)
					{
						double a = Math.Abs(s), b = 1-a;
						var side = s < 0 ? -v : v;
						double w = a*a + b*b + 2*a*b*Math.Cos(angle/2);
						return ((u*(b*b + 2*a*b*Math.Cos(angle/2) + a*a*Math.Cos(angle)) +
							side*(2*a*b*Math.Sin(angle/2) + a*a*Math.Sin(angle)))/w,w);
					}
					CadPoint3 Point(double s, double t)
					{
						var start = Arc(beta,s);
						var finish = Arc(alpha,s);
						double b = 1-t;
						double first = start.W*b*b*(1+2*t), last = finish.W*t*t*(1+2*b);
						// Homogeneous derivative of Arc(beta,s) at the moving join.
						double a = Math.Abs(s);
						var side = s < 0 ? -v : v;
						double dw = -a*(1-a)*Math.Sin(beta/2)*betaHandle;
						var dp = u*(dw-a*a*Math.Sin(beta)*betaHandle)
							+ side*((a*(1-a)*Math.Cos(beta/2)+a*a*Math.Cos(beta))*betaHandle);
						var derivative = u*(ring*dw+centerHandle*start.W) + start.P*(radiusHandle*start.W) + dp*r;
						double weight = first+last + 3*b*b*t*dw;
						double x = -tail + run*(start.W*b*b*t + finish.W*t*t*(1+b))/weight;
						return axis*x + ((u*ring+start.P*r)*first + finish.P*(end*last) + derivative*(3*b*b*t))/weight;
					}
					for (int k = 0; k <= axialSteps; ++k)
					{
						double t = (double)k/axialSteps;
						for (int j = 0; j <= 2*halfSides; ++j)
						{
							double s = (double)j/halfSides - 1;
							var du = Point(s+0.0001,t)-Point(s-0.0001,t);
							var dt = Point(s,t+0.0001)-Point(s,t-0.0001);
							var n = CadPoint3.Cross(du,dt).Normalized();
							current[j] = new(Point(s,t),inner ? -n : n,1);
							if (j == 0) continue;
							if (k > 0) Patch(previous[j-1],previous[j],current[j],current[j-1],inner);
							if (inner) sectionAreas[k] += CadPoint3.Cross(current[j-1].Point,current[j].Point).X/2;
						}
						(previous,current) = (current,previous);
					}
				}
			}
			// Revolve the profile from the upstream neck to the pilot and back along the bore.
			(double X,double D)[] contour = [
				(-G25Flange.Back,G25Flange.Neck), (-G25Flange.Shoulder,G25Flange.Neck),
				(-G25Flange.Apex,G25Flange.Diameter), (0,G25Flange.Diameter), (0,G25Flange.Pilot),
				(G25Flange.Projection,G25Flange.Pilot), (G25Flange.Projection,G25Flange.Bore),
				(-G25Flange.Back,G25Flange.Bore)
			];
			for (int i = 1; i < contour.Length; ++i)
			{
				var a = contour[i-1];
				var b = contour[i];
				Sample At(int j, (double X,double D) p)
				{
					var u = Unit(Math.Tau*j/Sides);
					return new(axis*p.X+u*(p.D/2),(u*(b.X-a.X)-axis*((b.D-a.D)/2)).Normalized(),1);
				}
				for (int j = 0; j < Sides; ++j)
					Patch(At(j,a),At(j+1,a),At(j+1,b),At(j,b),false);
			}
			Face(new(CadGeometrySourceKind.CollectorOutlet,system.Id,"outlet"));
			double step = alpha/halfSides;
			return Math.Min(minimum,sectionAreas.Min()*step/Math.Sin(step));
		}

		// At the join every lobe contains the axis. The farthest intersection
		// on each ray is the common outline. Loft that outline to the outlet.
		double JoinRadius(CadPoint3 u, double extra)
		{
			double dot = directions.Max(d => CadPoint3.Dot(d,u))*ring;
			return dot + Math.Sqrt(Math.Pow(bore+extra,2) - ring*ring + dot*dot);
		}
		for (int skin = 0; skin < 2; ++skin)
		{
			double extra = skin == 0 ? wall : 0;
			Sample At(int s, bool end)
			{
				var u = Unit(Math.Tau*s/Sides);
				double r = JoinRadius(u,extra);
				var normal = (u + axis*((r-outlet-extra)/tail)).Normalized();
				return new(end ? u*(outlet+extra) : u*r-axis*tail, skin == 0 ? normal : -normal,1);
			}
			for (int s = 0; s < Sides; ++s)
				Patch(At(s,false),At(s+1,false),At(s+1,true),At(s,true),skin == 1);
		}
		Rim(CadPoint3.Zero,outlet,outlet+wall);
		Face(new(CadGeometrySourceKind.CollectorOutlet,system.Id,"outlet"));
		// In the radial loft the area is quadratic in the axial fraction.
		// Both ends have equal area, so its minimum is at the midpoint.
		double midpointArea = 0;
		const int rays = 512;
		for (int i = 0; i < rays; ++i)
		{
			double r = (JoinRadius(Unit(Math.Tau*(i+0.5)/rays),0) + outlet)/2;
			midpointArea += Math.PI*r*r/rays;
		}
		return Math.Min(midpointArea, areas.Min() * (Math.Tau/Sides)/Math.Sin(Math.Tau/Sides));
	}
}
