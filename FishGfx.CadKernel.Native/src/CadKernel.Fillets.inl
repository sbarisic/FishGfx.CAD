// The print solid is derived from published metal only. Never put it in XCAF part history.
namespace flange_finish
{
constexpr double flat = 0.5;
constexpr double tolerance = 0.002;

std::vector<TopoDS_Shape> inputs(const fgcad_document& doc)
{
	if (doc.parts.size() != 1 || doc.runners.empty() ||
		!doc.staged_runner_id.empty() || !doc.staged_collector_id.empty())
		throw std::invalid_argument("Fillets require one flange and published runners.");
	std::vector<TopoDS_Shape> shapes{doc.parts.begin()->second.shape};
	std::vector<std::string> members;
	for (const auto& pair : doc.collectors)
	{
		const auto& c = pair.second;
		shapes.push_back(c.shape);
		members.insert(members.end(), c.runner_ids.begin(), c.runner_ids.end());
	}
	for (const auto& pair : doc.runners)
		if (std::find(members.begin(), members.end(), pair.first) == members.end())
			shapes.push_back(pair.second.shape);
	return shapes;
}

bool current(const fgcad_document& doc, const std::vector<TopoDS_Shape>& shapes)
{
	const auto& cache = doc.finish;
	return !cache.solid.IsNull() && cache.source_revision == doc.source_geometry_revision &&
		std::equal(shapes.begin(), shapes.end(), cache.inputs.begin(), cache.inputs.end(),
			[](const auto& a, const auto& b) { return a.IsEqual(b); });
}

TopoDS_Solid single(const TopoDS_Shape& shape)
{
	if (shape.IsNull()) throw std::runtime_error("Missing exact metal. Rebuild first.");
	TopExp_Explorer it(shape, TopAbs_SOLID);
	if (!it.More()) throw std::runtime_error("Missing solid in flange assembly.");
	auto solid = TopoDS::Solid(it.Current());
	it.Next();
	if (it.More() || TopExp_Explorer(shape, TopAbs_FACE, TopAbs_SOLID).More())
		throw std::runtime_error("Expected a single connected solid. Check flange contacts and extra bodies.");
	for (TopExp_Explorer shell(solid, TopAbs_SHELL); shell.More(); shell.Next())
		if (!BRep_Tool::IsClosed(shell.Current())) throw std::runtime_error("Open shell in flange assembly.");
	return solid;
}

// Integrate only the signed change. Shared faces would cancel exactly and
// integrating every unchanged runner spline dominates the cost of each trial.
double volume_delta(const TopoDS_Shape& after, const std::vector<TopoDS_Shape>& before)
{
	NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> old_faces, new_faces;
	for (const auto& shape : before) TopExp::MapShapes(shape, TopAbs_FACE, old_faces);
	TopExp::MapShapes(after, TopAbs_FACE, new_faces);
	BRep_Builder builder;
	TopoDS_Compound difference;
	builder.MakeCompound(difference);
	for (const auto& face : new_faces)
		if (!old_faces.Contains(face)) builder.Add(difference, face);
	for (const auto& face : old_faces)
		if (!new_faces.Contains(face)) builder.Add(difference, face.Reversed());
	GProp_GProps g;
	BRepGProp::VolumeProperties(difference, g);
	return g.Mass();
}

double gap(const TopoDS_Shape& a, const TopoDS_Shape& b, fgcad_point3* nearest = nullptr)
{
	BRepExtrema_DistShapeShape d(a, b);
	if (!d.IsDone() || !std::isfinite(d.Value())) throw std::runtime_error("Could not measure flange clearance.");
	if (nearest) *nearest = point(d.PointOnShape1(1));
	return d.Value();
}

struct loop
{
	TopoDS_Wire wire;
	gp_Pnt center;
	double area;
	double pad = 0;
	explicit loop(const TopoDS_Wire& w) : wire(w)
	{
		BRepBuilderAPI_MakeFace face(w, true);
		if (!face.IsDone() || !BRep_Tool::IsClosed(w)) throw std::runtime_error("Open flange contour.");
		GProp_GProps g;
		BRepGProp::SurfaceProperties(face.Face(), g);
		center = g.CentreOfMass();
		area = std::abs(g.Mass());
		// Reserve the full 20 mm bolt seat, including holes split into several arcs.
		for (TopExp_Explorer e(w, TopAbs_EDGE); e.More(); e.Next())
		{
			BRepAdaptor_Curve curve(TopoDS::Edge(e.Current()));
			if (curve.GetType() != GeomAbs_Circle || curve.Circle().Location().Distance(center) > tolerance)
				return;
		}
		pad = std::max(0., 10. - std::sqrt(area / pi));
	}
	bool matches(const loop& other) const
	{
		return center.Distance(other.center) < tolerance && std::abs(area - other.area) < 0.01;
	}
};

struct layout
{
	std::vector<loop> ports, borders;
	double face_area{};
};

// Track contours geometrically across Boolean splits and fillet-generated edge IDs.
layout read_face(const TopoDS_Shape& shape, const std::vector<gp_Pnt>& centers, double allowance)
{
	layout best;
	for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next())
	{
		auto face = TopoDS::Face(f.Current());
		BRepAdaptor_Surface s(face);
		if (s.GetType() != GeomAbs_Plane || s.Plane().Distance(centers.front()) > tolerance) continue;
		auto outer = BRepTools::OuterWire(face);
		std::vector<loop> holes;
		for (TopExp_Explorer w(face, TopAbs_WIRE); w.More(); w.Next())
			if (!w.Current().IsSame(outer)) holes.emplace_back(TopoDS::Wire(w.Current()));
		if (holes.size() < centers.size()) continue;
		layout result;
		for (const auto& center : centers)
		{
			auto it = std::find_if(holes.begin(), holes.end(),
				[&](const loop& l) { return l.center.Distance(center) <= allowance; });
			if (it == holes.end()) break;
			result.ports.push_back(*it);
			holes.erase(it);
		}
		if (result.ports.size() != centers.size()) continue;
		GProp_GProps g;
		BRepGProp::SurfaceProperties(face, g);
		result.face_area = g.Mass();
		if (result.face_area <= best.face_area) continue;
		result.borders.emplace_back(outer);
		result.borders.insert(result.borders.end(), holes.begin(), holes.end());
		best = std::move(result);
	}
	if (best.ports.empty()) throw std::runtime_error("Cannot locate all runner openings on the same flat flange face.");
	return best;
}

fgcad_flange_finish inspect(const layout& base, const layout& candidate)
{
	if (candidate.borders.size() != base.borders.size())
		throw std::runtime_error("A window or bolt hole was lost.");
	for (const auto& b : base.borders)
		if (std::none_of(candidate.borders.begin(), candidate.borders.end(),
			[&](const loop& test){return b.matches(test);}))
			throw std::runtime_error("A protected flange boundary changed.");

	fgcad_flange_finish m{};
	m.clearance = std::numeric_limits<double>::max();
	for (size_t i = 0; i < candidate.ports.size(); ++i)
	{
		auto& p = candidate.ports[i];
		if (p.area <= base.ports[i].area) throw std::runtime_error("Missing outside blend at port " + std::to_string(i + 1));
		auto record = [&](const loop& other, int kind, double reserve = 0.)
		{
			fgcad_point3 nearest{};
			double distance = gap(p.wire, other.wire, &nearest) - reserve;
			if (distance < m.clearance)
			{
				m.clearance = distance;
				m.limiting_port = static_cast<int>(i + 1);
				m.limiting_feature = kind;
				m.nearest = nearest;
			}
		};
		for (size_t j = 0; j < base.borders.size(); ++j)
		{
			auto& b = base.borders[j];
			record(b, j == 0 ? 0 : b.pad > 0 ? 2 : 1, b.pad);
		}
		for (size_t j = 0; j < i; ++j) record(candidate.ports[j], 3);
	}
	return m;
}

flange_finish_cache build(std::vector<TopoDS_Shape> shapes, std::vector<gp_Pnt> centers, const part_record& part)
{
	auto fused = single(placed(part));
	auto base = read_face(fused, centers, 0.05);
	std::vector<loop> contacts;
	for (size_t i = 1; i < shapes.size(); ++i)
	{
		auto body = single(shapes[i]);
		for (TopExp_Explorer f(body,TopAbs_FACE); f.More(); f.Next())
		{
			auto face = TopoDS::Face(f.Current());
			if (BRepAdaptor_Surface(face).GetType() != GeomAbs_Plane) continue;
			auto outer = BRepTools::OuterWire(face);
			for (TopExp_Explorer w(face,TopAbs_WIRE); w.More(); w.Next())
			{
				if (w.Current().IsSame(outer)) continue;
				loop bore(TopoDS::Wire(w.Current()));
				for (const auto& port : base.ports)
					if (bore.matches(port) && gap(bore.wire,port.wire) < tolerance)
						contacts.emplace_back(outer);
			}
		}
		auto previous = fused;
		BRepAlgoAPI_Fuse join;
		join.SetNonDestructive(true);
		NCollection_List<TopoDS_Shape> args, tools;
		args.Append(fused); tools.Append(body);
		join.SetArguments(args); join.SetTools(tools);
		join.Build();
		if (!join.IsDone()) throw std::runtime_error("Runner-to-flange fusion failed.");
		fused = single(join.Shape());
		if (std::abs(volume_delta(fused, {previous,body})) > 0.1)
			throw std::runtime_error("Unexpected flange overlap or material loss.");
	}
	// Do not let fillet tolerance changes propagate into the source solids.
	fused = TopoDS::Solid(BRepBuilderAPI_Copy(fused).Shape());
	auto roots = read_face(fused, centers, 0.2);
	for (size_t i = 0; i < centers.size(); ++i)
		if (std::count_if(contacts.begin(), contacts.end(), [&](const loop& ring)
			{ return ring.matches(roots.ports[i]); }) != 1)
			throw std::runtime_error("Unverified outer runner contact at port " + std::to_string(i + 1));
	auto initial = inspect(base, roots);
	if (initial.clearance <= flat) throw std::runtime_error("Insufficient flat material at port " + std::to_string(initial.limiting_port));
	if (!BRepCheck_Analyzer(fused).IsValid()) throw std::runtime_error("Invalid fused flange before rounding.");
	flange_finish_cache result;
	// Search the connected feasible interval in tenths of a millimetre. Check actual
	// tangent footprints: a tapered loft does not consume exactly R on the flange.
	auto trial = [&](int tenths)
	{
		try
		{
			double radius = tenths / 10.;
			BRepFilletAPI_MakeFillet tool(fused);
			for (const auto& p : roots.ports)
				for (TopExp_Explorer e(p.wire,TopAbs_EDGE); e.More(); e.Next())
				{
					auto edge = TopoDS::Edge(e.Current());
					if (!tool.Contour(edge)) tool.Add(radius, edge);
				}
			tool.Build();
			if (!tool.IsDone() || tool.NbFaultyContours()) return false;
			auto solid = single(tool.Shape());
			auto m = inspect(roots,read_face(solid,centers,0.5 + radius * 0.5));
			if (m.clearance < flat || !BRepCheck_Analyzer(solid).IsValid()) return false;
			m.added_volume = volume_delta(solid, {fused});
			if (!(m.added_volume > 0)) return false;
			m.radius = radius;
			result.solid = solid;
			result.metrics = m;
			return true;
		}
		catch (const Standard_Failure&) { return false; }
		catch (const std::runtime_error&) { return false; }
	};
	if (initial.clearance > 100000.) throw std::runtime_error("Flange dimensions exceed the supported range.");
	int low = 4, high = std::max(5, static_cast<int>(std::ceil((initial.clearance - flat) * 10)));
	int step = 1;
	while (trial(high))
	{
		low = high;
		if (high > 1000000) throw std::runtime_error("Flange dimensions exceed the supported range.");
		high += step;
		step *= 2;
	}
	while (low + 1 < high)
	{
		int mid = (low + high) / 2;
		if (trial(mid)) low = mid;
		else high = mid;
	}
	if (result.solid.IsNull())
		throw std::runtime_error("No valid common fillet of at least 0.5 mm. Check port " +
			std::to_string(initial.limiting_port) + " and its flange border.");
	result.inputs = std::move(shapes);
	result.centers = std::move(centers);
	return result;
}
}
