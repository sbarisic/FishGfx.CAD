// Versioned C ABI entry points for transactional collector generation and lifecycle operations.

fgcad_status fgcad_document_build_collector_system(
	fgcad_document* document,
	const fgcad_collector_system_spec* system,
	const fgcad_collector_inlet* inlets,
	size_t inlet_count
)
{
	return guarded([&]()
	{
		if (document == nullptr || system == nullptr || inlets == nullptr || inlet_count < 2)
		{
			throw std::invalid_argument(
				"A collector system requires a document, system specification, and at least two inlets.");
		}
		if (!(system->branch_end_handle_length > 0))
		{
			throw std::invalid_argument("The collector branch end handle must be positive.");
		}
		for (size_t index = 0; index < inlet_count; ++index)
		{
			if (inlets[index].branch_span_count > 2)
			{
				throw std::invalid_argument(
					"A collector inlet supports at most two solved cubic spans.");
			}
		}
		fgcad_build_metrics metrics{};
		metrics.revision = system->generation_revision;

		auto radii = [](const fgcad_runner_profile& profile)
		{
			double outer = profile.kind == FGCAD_PROFILE_CIRCULAR
				? profile.outer_diameter * 0.5
				: profile.equivalent_radius + profile.wall_thickness;
			double inner = profile.kind == FGCAD_PROFILE_CIRCULAR
				? outer - profile.wall_thickness
				: profile.equivalent_radius;
			if (!(outer > 0) || !(inner > 0) || !(profile.wall_thickness > 0))
			{
				throw std::invalid_argument("A collector circular profile is invalid.");
			}
			return std::pair<double, double>(outer, inner);
		};
		auto disk = [](const fgcad_frame& frame, double radius)
		{
			gp_Ax2 axes(point(frame.origin), unit(frame.tangent), unit(frame.normal));
			TopoDS_Wire wire = BRepBuilderAPI_MakeWire(
				BRepBuilderAPI_MakeEdge(gp_Circ(axes, radius))).Wire();
			BRepBuilderAPI_MakeFace face(wire, true);
			if (!face.IsDone()) throw std::runtime_error("A collector section disk could not be built.");
			return face.Face();
		};
		struct collector_profile_faces
		{
			TopoDS_Face outer;
			TopoDS_Face inner;
		};
		auto wire_area = [](const TopoDS_Wire& wire)
		{
			BRepBuilderAPI_MakeFace face(wire, true);
			if (!face.IsDone()) return 0.0;
			GProp_GProps properties;
			BRepGProp::SurfaceProperties(face.Face(), properties);
			return std::abs(properties.Mass());
		};
		auto outward_offset = [&](const TopoDS_Wire& inner, double wall)
		{
			double inner_area = wire_area(inner);
			TopoDS_Wire best;
			double best_area = inner_area;
			for (double sign : { 1.0, -1.0 })
			{
				BRepOffsetAPI_MakeOffset offset(inner, GeomAbs_Arc, false);
				offset.Perform(sign * wall);
				if (!offset.IsDone()) continue;
				std::vector<TopoDS_Wire> candidates;
				for (TopExp_Explorer explorer(offset.Shape(), TopAbs_WIRE);
					explorer.More(); explorer.Next())
				{
					candidates.push_back(TopoDS::Wire(explorer.Current()));
				}
				if (candidates.size() != 1) continue;
				double area = wire_area(candidates.front());
				if (area > best_area)
				{
					best_area = area;
					best = candidates.front();
				}
			}
			if (best.IsNull())
			{
				throw std::runtime_error(
					"An arbitrary collector inlet could not produce one enclosing wall offset.");
			}
			return best;
		};
		auto mate_wire_at = [&](const fgcad_runner_profile& profile,
			const fgcad_frame& reference,
			const fgcad_frame& target)
		{
			auto selector = document->selectors.find(std::string(profile.mate_id));
			if (selector == document->selectors.end())
			{
				throw std::out_of_range(
					"The arbitrary collector inlet profile selector was not found.");
			}
			part_record& part = find_part(*document, selector->second.part_id);
			auto topology = std::find_if(
				part.topology.begin(),
				part.topology.end(),
				[&](const topology_record& item)
				{
					return item.info.id == selector->second.topology_id;
				});
			if (topology == part.topology.end())
			{
				throw std::out_of_range(
					"The arbitrary collector inlet profile topology was not found.");
			}
			TopoDS_Wire wire;
			if (topology->shape.ShapeType() == TopAbs_WIRE)
			{
				wire = TopoDS::Wire(topology->shape);
			}
			else if (topology->shape.ShapeType() == TopAbs_EDGE)
			{
				wire = BRepBuilderAPI_MakeWire(TopoDS::Edge(topology->shape)).Wire();
			}
			else if (topology->shape.ShapeType() == TopAbs_FACE)
			{
				for (TopExp_Explorer explorer(topology->shape, TopAbs_WIRE);
					explorer.More(); explorer.Next())
				{
					TopoDS_Wire candidate = TopoDS::Wire(explorer.Current());
					if (wire.IsNull() || wire_area(candidate) > wire_area(wire))
					{
						wire = candidate;
					}
				}
			}
			if (wire.IsNull())
			{
				throw std::runtime_error(
					"The arbitrary collector inlet has no usable exact closed wire.");
			}
			wire = TopoDS::Wire(wire.Moved(TopLoc_Location(part.placement)));
			gp_Ax3 from(
				point(reference.origin),
				unit(reference.tangent),
				unit(reference.normal)
			);
			gp_Ax3 to(
				point(target.origin),
				unit(target.tangent),
				unit(target.normal)
			);
			gp_Trsf displacement;
			displacement.SetDisplacement(from, to);
			return TopoDS::Wire(wire.Moved(TopLoc_Location(displacement)));
		};
		auto profile_faces = [&](const fgcad_collector_inlet& inlet)
		{
			collector_profile_faces result;
			if (inlet.profile.kind == FGCAD_PROFILE_CIRCULAR)
			{
				auto profile_radii = radii(inlet.profile);
				result.outer = disk(inlet.frame, profile_radii.first);
				result.inner = disk(inlet.frame, profile_radii.second);
			}
			else
			{
				TopoDS_Wire inner = mate_wire_at(
					inlet.profile,
					inlet.profile_reference_frame,
					inlet.frame
				);
				TopoDS_Wire outer = outward_offset(inner, inlet.profile.wall_thickness);
				BRepBuilderAPI_MakeFace outer_face(outer, true);
				BRepBuilderAPI_MakeFace inner_face(inner, true);
				if (!outer_face.IsDone() || !inner_face.IsDone()
					|| wire_area(outer) <= wire_area(inner)
					|| !BRepCheck_Analyzer(outer_face.Face(), true).IsValid()
					|| !BRepCheck_Analyzer(inner_face.Face(), true).IsValid())
				{
					throw std::runtime_error(
						"The arbitrary collector inlet profile is invalid or collapsed.");
				}
				result.outer = outer_face.Face();
				result.inner = inner_face.Face();
			}
			return result;
		};
		const bool flanged = system->flange_bore > 0;
		// Match CompactCollector.JoinHandle. Both surfaces share a nonzero
		// cross-section derivative at the join, including at the lobe valleys.
		const double center_handle = flanged ? -0.4 * system->compact_ring_radius : 0;
		const double radius_handle = flanged ? std::max(0.0, 4.0 - inlet_count) * 0.16 * system->compact_ring_radius : 0;
		fgcad_frame gas_exit = system->outlet_frame;
		if (flanged)
		{
			if (!(system->compact_ring_radius > 0 && system->flange_bore < system->flange_pilot
				&& system->flange_pilot < system->flange_neck && system->flange_neck < system->flange_diameter
				&& system->flange_projection > 0 && system->flange_apex > 0 && system->flange_apex < system->flange_shoulder
				&& system->flange_shoulder < system->flange_back && system->flange_back < system->outlet_transition_setback
				&& system->outlet_transition_setback < system->merge_length))
				throw std::invalid_argument("Invalid flange profile or insufficient merge length.");
			gas_exit.origin = point(point(gas_exit.origin).Translated(
				gp_Vec(unit(gas_exit.tangent)) * system->flange_projection));
		}
		fgcad_collector_system_spec effective_system = *system;
		double combined_member_gas_area = 0;
		for (size_t index = 0; index < inlet_count; ++index)
		{
			collector_profile_faces inlet_faces = profile_faces(inlets[index]);
			GProp_GProps inner_properties;
			BRepGProp::SurfaceProperties(inlet_faces.inner, inner_properties);
			double inner_area = std::abs(inner_properties.Mass());
			if (!std::isfinite(inner_area) || !(inner_area > Precision::Confusion()))
			{
				throw std::invalid_argument(
					"A collector member has no finite positive gas profile area.");
			}
			combined_member_gas_area += inner_area;
		}
		double outlet_wall_thickness = system->outlet_profile.wall_thickness;
		if (!std::isfinite(combined_member_gas_area)
			|| !(combined_member_gas_area > Precision::Confusion())
			|| !std::isfinite(outlet_wall_thickness)
			|| !(outlet_wall_thickness > Precision::Confusion()))
		{
			throw std::invalid_argument(
				"The area-preserving collector outlet profile is invalid.");
		}
		double area_preserving_inner_radius = std::sqrt(
			combined_member_gas_area / pi);
		effective_system.outlet_profile.kind = FGCAD_PROFILE_CIRCULAR;
		effective_system.outlet_profile.mate_id[0] = '\0';
		effective_system.outlet_profile.outer_diameter = 2.0 * (
			(flanged ? system->flange_bore / 2 : area_preserving_inner_radius) + outlet_wall_thickness);
		effective_system.outlet_profile.wall_thickness = outlet_wall_thickness;
		effective_system.outlet_profile.equivalent_radius = 0;
		system = &effective_system;
		append_native_log(
			"collector",
			std::string(flanged ? "V-band outlet: memberGasArea=" : "Area-preserving outlet: memberGasArea=")
				+ std::to_string(combined_member_gas_area)
				+ "; innerDiameter="
				+ std::to_string(radii(system->outlet_profile).second * 2.0)
				+ "; outerDiameter="
				+ std::to_string(system->outlet_profile.outer_diameter)
				+ ".");
		auto boundary_profile_faces = [](const runner_boundary_record& boundary)
		{
			BRepBuilderAPI_MakeFace outer_face(boundary.outer, true);
			BRepBuilderAPI_MakeFace inner_face(boundary.inner, true);
			if (!outer_face.IsDone() || !inner_face.IsDone())
			{
				throw std::runtime_error(
					"A runner terminal boundary could not seed its collector branch.");
			}
			return collector_profile_faces{
				outer_face.Face(),
				inner_face.Face()
			};
		};
		auto annular_face = [&](const collector_profile_faces& profile)
		{
			TopoDS_Wire outer_wire;
			TopoDS_Wire inner_wire;
			TopExp_Explorer outer_explorer(profile.outer, TopAbs_WIRE);
			if (outer_explorer.More())
			{
				outer_wire = TopoDS::Wire(outer_explorer.Current());
			}
			TopExp_Explorer inner_explorer(profile.inner, TopAbs_WIRE);
			if (inner_explorer.More())
			{
				inner_wire = TopoDS::Wire(inner_explorer.Current());
			}
			if (outer_wire.IsNull() || inner_wire.IsNull())
			{
				throw std::runtime_error(
					"A collector profile did not contain complete inner and outer wires.");
			}
			for (bool reverse_inner : { false, true })
			{
				BRepBuilderAPI_MakeFace builder(outer_wire, true);
				builder.Add(reverse_inner
					? TopoDS::Wire(inner_wire.Reversed())
					: inner_wire);
				if (!builder.IsDone()
					|| !BRepCheck_Analyzer(builder.Face(), true).IsValid())
				{
					continue;
				}
				GProp_GProps properties;
				BRepGProp::SurfaceProperties(builder.Face(), properties);
				if (std::abs(properties.Mass()) > 1.0e-8)
				{
					return builder.Face();
				}
			}
			throw std::runtime_error(
				"A collector annular wall profile could not be built.");
		};
		struct collector_sweep_volume
		{
			TopoDS_Shape solid;
			TopoDS_Face first;
			TopoDS_Face last;
		};
		struct collector_branch_span
		{
			gp_Pnt start;
			gp_Pnt control1;
			gp_Pnt control2;
			gp_Pnt end;
		};
		auto make_span_curve = [](const collector_branch_span& span)
		{
			NCollection_Array1<gp_Pnt> poles(1, 4);
			poles.SetValue(1, span.start);
			poles.SetValue(2, span.control1);
			poles.SetValue(3, span.control2);
			poles.SetValue(4, span.end);
			return Handle(Geom_BezierCurve)(new Geom_BezierCurve(poles));
		};
		auto swept_volume = [&](const fgcad_frame& frame,
			const std::vector<collector_branch_span>& spans,
			const TopoDS_Face& section,
			double interface_overlap)
		{
			if (spans.empty())
			{
				throw std::invalid_argument(
					"A collector branch sweep requires at least one cubic span.");
			}
			gp_Vec lead = -gp_Vec(unit(frame.tangent)) * interface_overlap;
			gp_Pnt lead_start = point(frame.origin).Translated(lead);
			BRepBuilderAPI_MakeWire wire_builder;
			if (interface_overlap > Precision::Confusion())
			{
				wire_builder.Add(
					BRepBuilderAPI_MakeEdge(lead_start, point(frame.origin)).Edge());
			}
			for (const collector_branch_span& span : spans)
			{
				wire_builder.Add(
					BRepBuilderAPI_MakeEdge(make_span_curve(span)).Edge());
			}
			if (!wire_builder.IsDone())
			{
				throw std::runtime_error("A collector branch lead-in could not be built.");
			}
			TopoDS_Wire wire = wire_builder.Wire();
			gp_Trsf section_translation;
			section_translation.SetTranslation(lead);
			TopoDS_Face lead_section = TopoDS::Face(
				section.Moved(TopLoc_Location(section_translation)));
			BRepOffsetAPI_MakePipe pipe(
				wire,
				lead_section,
				GeomFill_IsCorrectedFrenet,
				true
			);
			if (!pipe.IsDone() || pipe.Shape().IsNull())
			{
				throw std::runtime_error("Open CASCADE could not sweep a collector branch volume.");
			}
			TopoDS_Solid solid;
			size_t count = 0;
			for (TopExp_Explorer explorer(pipe.Shape(), TopAbs_SOLID);
				explorer.More();
				explorer.Next())
			{
				solid = TopoDS::Solid(explorer.Current());
				++count;
			}
			if (count != 1 || solid.IsNull() || !BRepLib::OrientClosedSolid(solid))
			{
				throw std::runtime_error(
					"A collector branch sweep could not be oriented as one finite solid.");
			}
			TopoDS_Shape first = pipe.FirstShape();
			TopoDS_Shape last = pipe.LastShape();
			if (first.IsNull() || last.IsNull()
				|| first.ShapeType() != TopAbs_FACE
				|| last.ShapeType() != TopAbs_FACE)
			{
				throw std::runtime_error(
					"A collector branch sweep did not retain its exact section boundaries.");
			}
			return collector_sweep_volume{
				TopoDS_Shape(solid),
				TopoDS::Face(first),
				TopoDS::Face(last) };
		};
		auto hollow_wall = [&](const collector_sweep_volume& outer,
			const collector_sweep_volume& inner,
			double wall_thickness,
			const char* description)
		{
			TopoDS_Face first_cap = TopoDS::Face(annular_face({
				outer.first,
				inner.first }).Reversed());
			TopoDS_Face last_cap = annular_face({ outer.last, inner.last });
			double tolerance = std::max(
				Precision::Confusion() * 10.0,
				wall_thickness * 1.0e-4);
			auto sew_start = std::chrono::steady_clock::now();
			BRepBuilderAPI_Sewing sewing(tolerance, true, true, false, false);
			auto add_lateral_faces = [&](const collector_sweep_volume& sweep,
				bool reverse)
			{
				for (TopExp_Explorer explorer(sweep.solid, TopAbs_FACE);
					explorer.More();
					explorer.Next())
				{
					TopoDS_Face face = TopoDS::Face(explorer.Current());
					if (face.IsSame(sweep.first) || face.IsSame(sweep.last))
					{
						continue;
					}
					sewing.Add(reverse ? face.Reversed() : face);
				}
			};
			add_lateral_faces(outer, false);
			add_lateral_faces(inner, true);
			sewing.Add(first_cap);
			sewing.Add(last_cap);
			sewing.Perform();
			metrics.sewing_microseconds += static_cast<uint64_t>(
				std::chrono::duration_cast<std::chrono::microseconds>(
					std::chrono::steady_clock::now() - sew_start).count());
			++metrics.sew_count;
			if (sewing.NbFreeEdges() != 0 || sewing.NbMultipleEdges() != 0)
			{
				throw std::runtime_error(
					std::string(description)
						+ " could not sew exact outer/inner boundaries; freeEdges="
						+ std::to_string(sewing.NbFreeEdges())
						+ "; multipleEdges="
						+ std::to_string(sewing.NbMultipleEdges()) + ".");
			}
			BRepBuilderAPI_MakeSolid solid_builder;
			size_t shell_count = 0;
			for (TopExp_Explorer explorer(sewing.SewedShape(), TopAbs_SHELL);
				explorer.More();
				explorer.Next())
			{
				TopoDS_Shell shell = TopoDS::Shell(explorer.Current());
				if (!BRep_Tool::IsClosed(shell))
				{
					shell.Closed(true);
				}
				solid_builder.Add(shell);
				++shell_count;
			}
			TopoDS_Solid result = solid_builder.Solid();
			if (shell_count != 1 || result.IsNull()
				|| !BRepLib::OrientClosedSolid(result))
			{
				throw std::runtime_error(
					std::string(description) + " did not form exactly one finite closed shell.");
			}
			auto validation_start = std::chrono::steady_clock::now();
			if (!BRepCheck_Analyzer(result, true).IsValid())
			{
				throw std::runtime_error(
					std::string(description) + " is not a valid sewn wall solid.");
			}
			metrics.validation_microseconds += static_cast<uint64_t>(
				std::chrono::duration_cast<std::chrono::microseconds>(
					std::chrono::steady_clock::now() - validation_start).count());
			++metrics.validation_count;
			return TopoDS_Shape(result);
		};
		const bool sew_interfaces = system->assembly_mode == 1;
		const bool use_obb = system->assembly_mode == 2;
		// In the default Boolean path prune only the final, expensive multi-runner
		// intersection searches. Wall construction and overlap proofs stay unchanged.
		const bool prune_assembly = use_obb || system->assembly_mode == 0;
		if (system->assembly_mode == 3) ++metrics.fallback_count;
		auto fuse_all = [use_obb, prune_assembly](const std::vector<TopoDS_Shape>& values,
			bool glue,
			double fuzzy_value = 1.0e-3,
			bool run_parallel = true)
		{
			std::vector<TopoDS_Shape> unique_values;
			unique_values.reserve(values.size());
			for (const TopoDS_Shape& value : values)
			{
				if (value.IsNull())
				{
					throw std::invalid_argument("A collector fusion input cannot be null.");
				}
				if (std::none_of(
					unique_values.begin(),
					unique_values.end(),
					[&](const TopoDS_Shape& existing)
					{
						return existing.IsSame(value);
					}))
				{
					unique_values.push_back(value);
				}
			}
			if (unique_values.empty()) throw std::invalid_argument("A collector fusion cannot be empty.");
			if (unique_values.size() == 1) return unique_values.front();
			NCollection_List<TopoDS_Shape> arguments;
			NCollection_List<TopoDS_Shape> tools;
			arguments.Append(unique_values.front());
			for (size_t index = 1; index < unique_values.size(); ++index)
			{
				tools.Append(unique_values[index]);
			}
			BRepAlgoAPI_Fuse fuse;
			fuse.SetArguments(arguments);
			fuse.SetTools(tools);
			fuse.SetNonDestructive(true);
			fuse.SetRunParallel(run_parallel);
			fuse.SetUseOBB(use_obb || (glue && prune_assembly));
			fuse.SetToFillHistory(false);
			if (glue) fuse.SetGlue(BOPAlgo_GlueShift);
			fuse.SetFuzzyValue(fuzzy_value);
			fuse.Build();
			if (!fuse.IsDone() || fuse.Shape().IsNull())
			{
				throw std::runtime_error(
					"Collector multi-argument fusion failed for "
					+ std::to_string(unique_values.size())
					+ " inputs.");
			}
			return fuse.Shape();
		};
		auto solid_count = [](const TopoDS_Shape& shape)
		{
			size_t count = 0;
			for (TopExp_Explorer explorer(shape, TopAbs_SOLID); explorer.More(); explorer.Next()) ++count;
			return count;
		};
		auto same_point = [](const fgcad_point3& left, const fgcad_point3& right)
		{
			return left.x == right.x && left.y == right.y && left.z == right.z;
		};
		auto same_frame = [&](const fgcad_frame& left, const fgcad_frame& right)
		{
			return same_point(left.origin, right.origin)
				&& same_point(left.tangent, right.tangent)
				&& same_point(left.normal, right.normal);
		};
		auto same_profile = [](const fgcad_runner_profile& left,
			const fgcad_runner_profile& right)
		{
			return left.kind == right.kind
				&& std::strcmp(left.mate_id, right.mate_id) == 0
				&& left.outer_diameter == right.outer_diameter
				&& left.wall_thickness == right.wall_thickness
				&& left.equivalent_radius == right.equivalent_radius;
		};
		auto same_system_geometry = [&](const fgcad_collector_system_spec& left,
			const fgcad_collector_system_spec& right)
		{
			return same_frame(left.outlet_frame, right.outlet_frame)
				&& left.flange_bore == right.flange_bore && left.flange_neck == right.flange_neck
				&& left.flange_diameter == right.flange_diameter && left.flange_pilot == right.flange_pilot
				&& left.flange_projection == right.flange_projection && left.flange_back == right.flange_back
				&& left.flange_apex == right.flange_apex && left.flange_shoulder == right.flange_shoulder
				&& left.compact_ring_radius == right.compact_ring_radius
				&& left.compact_lobe_radius == right.compact_lobe_radius
				&& left.branch_end_handle_length == right.branch_end_handle_length
				&& left.overlap_length == right.overlap_length
				&& left.outlet_transition_setback == right.outlet_transition_setback
				&& same_profile(left.outlet_profile, right.outlet_profile);
		};
		auto same_inlet_geometry = [&](const fgcad_collector_inlet& left,
			const fgcad_collector_inlet& right)
		{
			if (std::strcmp(left.inlet_id, right.inlet_id) != 0
				|| !same_frame(left.frame, right.frame)
				|| !same_frame(left.profile_reference_frame, right.profile_reference_frame)
				|| !same_profile(left.profile, right.profile)
				|| left.merge_station != right.merge_station
				|| left.branch_start_handle_length != right.branch_start_handle_length
				|| left.branch_span_count != right.branch_span_count)
			{
				return false;
			}
			for (uint32_t index = 0; index < left.branch_span_count; ++index)
			{
				if (!same_point(
						left.branch_spans[index].control1,
						right.branch_spans[index].control1)
					|| !same_point(
						left.branch_spans[index].control2,
						right.branch_spans[index].control2)
					|| !same_point(
						left.branch_spans[index].end,
						right.branch_spans[index].end))
				{
					return false;
				}
			}
			return true;
		};

		std::string system_id = require_text(system->system_id, "system_id");
		if (document->staged_collector_id.empty())
		{
			throw std::invalid_argument(
				"A collector system must be built inside an active staged generation.");
		}
		if (document->staged_collector_id != system_id
			|| document->staged_generation_revision != system->generation_revision)
		{
			throw std::invalid_argument(
				"The collector build does not match the active native staging generation.");
		}
		collector_record replacement;
		replacement.id = system_id;
		replacement.name = require_text(system->name, "name");
		replacement.generation_revision = system->generation_revision;
		auto build_start = std::chrono::steady_clock::now();
		append_native_log(
			"collector",
			"Build started: id="
				+ system_id
				+ "; name="
				+ replacement.name
				+ "; revision="
				+ std::to_string(system->generation_revision)
				+ "; inlets="
				+ std::to_string(inlet_count));
		if (!std::isfinite(system->branch_end_handle_length)
			|| !(system->branch_end_handle_length > 0))
		{
			throw std::invalid_argument(
				"The collector branch end handle must be finite and positive.");
		}
		if (!std::isfinite(system->overlap_length)
			|| !(system->overlap_length > Precision::Confusion()))
		{
			throw std::invalid_argument(
				"The collector gas interface overlap must be finite and positive.");
		}
		if (!std::isfinite(system->outlet_transition_setback)
			|| !(system->outlet_transition_setback > Precision::Confusion()))
		{
			throw std::invalid_argument(
				"The collector outlet transition setback must be finite and positive.");
		}
		replacement.geometry_spec = *system;
		replacement.inlet_specs.assign(inlets, inlets + inlet_count);
		for (size_t index = 0; index < inlet_count; ++index)
		{
			replacement.runner_ids.push_back(require_text(inlets[index].runner_id, "runner_id"));
		}
		TopoDS_Shape collector_wall;
		TopoDS_Shape collector_branch_gas;
		std::vector<TopoDS_Shape> collector_branch_gas_interfaces;
		std::vector<TopoDS_Shape> collector_wall_components;
		std::vector<TopoDS_Shape> collector_couplers;
		auto previous = document->collectors.find(system_id);
		std::ostringstream assembly_key_stream;
		assembly_key_stream << std::setprecision(17)
			<< build_identity << "mode=" << system->assembly_mode << ';'
			<< system->outlet_frame.origin.x << ','
			<< system->outlet_frame.origin.y << ','
			<< system->outlet_frame.origin.z << ','
			<< system->outlet_frame.tangent.x << ','
			<< system->outlet_frame.tangent.y << ','
			<< system->outlet_frame.tangent.z << ','
			<< system->outlet_frame.normal.x << ','
			<< system->outlet_frame.normal.y << ','
			<< system->outlet_frame.normal.z << ';'
			<< system->flange_bore << ';' << system->flange_neck << ';' << system->flange_diameter << ';'
			<< system->flange_pilot << ';' << system->flange_projection << ';' << system->flange_back << ';'
			<< system->flange_apex << ';' << system->flange_shoulder << ';'
			<< system->compact_ring_radius << ';' << system->compact_lobe_radius << ';'
			<< system->branch_end_handle_length << ';'
			<< system->overlap_length << ';'
			<< system->outlet_transition_setback << ';'
			<< static_cast<int>(system->outlet_profile.kind) << ':'
			<< system->outlet_profile.outer_diameter << ':'
			<< system->outlet_profile.wall_thickness << ':'
			<< system->outlet_profile.equivalent_radius << ';';
		std::ostringstream branch_gas_key_stream;
		branch_gas_key_stream << std::setprecision(17)
			<< "collector-branch-gas-5;"
			<< system->outlet_frame.origin.x << ','
			<< system->outlet_frame.origin.y << ','
			<< system->outlet_frame.origin.z << ','
			<< system->outlet_frame.tangent.x << ','
			<< system->outlet_frame.tangent.y << ','
			<< system->outlet_frame.tangent.z << ','
			<< system->outlet_frame.normal.x << ','
			<< system->outlet_frame.normal.y << ','
			<< system->outlet_frame.normal.z << ';'
			<< system->flange_bore << ';' << system->flange_neck << ';' << system->flange_diameter << ';'
			<< system->flange_pilot << ';' << system->flange_projection << ';' << system->flange_back << ';'
			<< system->flange_apex << ';' << system->flange_shoulder << ';'
			<< system->compact_ring_radius << ';' << system->compact_lobe_radius << ';'
			<< system->branch_end_handle_length << ';'
			<< system->overlap_length << ';'
			<< system->outlet_transition_setback << ';'
			<< static_cast<int>(system->outlet_profile.kind) << ':'
			<< system->outlet_profile.outer_diameter << ':'
			<< system->outlet_profile.wall_thickness << ':'
			<< system->outlet_profile.equivalent_radius << ';';
		std::ostringstream complete_gas_key_stream;
		for (size_t index = 0; index < inlet_count; ++index)
		{
			const fgcad_collector_inlet& inlet = inlets[index];
			auto staged_runner = document->staged_runners.find(inlet.runner_id);
			auto published_runner = document->runners.find(inlet.runner_id);
			const runner_record* member = staged_runner != document->staged_runners.end()
				? &staged_runner->second
				: published_runner != document->runners.end()
					? &published_runner->second
					: nullptr;
			if (member == nullptr || member->shape.IsNull()
				|| member->gas_shape.IsNull()
				|| member->gas_key.empty())
			{
				throw std::out_of_range(
					"A collector member runner has no compatible staged or published gas shape.");
			}
			assembly_key_stream
				<< inlet.inlet_id << ',' << inlet.runner_id << ','
				<< inlet.frame.origin.x << ',' << inlet.frame.origin.y << ',' << inlet.frame.origin.z << ','
				<< inlet.frame.tangent.x << ',' << inlet.frame.tangent.y << ',' << inlet.frame.tangent.z << ','
				<< inlet.frame.normal.x << ',' << inlet.frame.normal.y << ',' << inlet.frame.normal.z << ','
				<< inlet.profile_reference_frame.origin.x << ','
				<< inlet.profile_reference_frame.origin.y << ','
				<< inlet.profile_reference_frame.origin.z << ','
				<< inlet.profile_reference_frame.tangent.x << ','
				<< inlet.profile_reference_frame.tangent.y << ','
				<< inlet.profile_reference_frame.tangent.z << ','
				<< inlet.profile_reference_frame.normal.x << ','
				<< inlet.profile_reference_frame.normal.y << ','
				<< inlet.profile_reference_frame.normal.z << ','
				<< static_cast<int>(inlet.profile.kind) << ','
				<< inlet.profile.mate_id << ','
				<< inlet.profile.outer_diameter << ',' << inlet.profile.wall_thickness << ','
				<< inlet.profile.equivalent_radius << ','
				<< inlet.merge_station << ',' << inlet.branch_start_handle_length << ','
				<< inlet.branch_span_count << ',';
			for (uint32_t span_index = 0;
				span_index < inlet.branch_span_count && span_index < 2;
				++span_index)
			{
				const auto& span = inlet.branch_spans[span_index];
				assembly_key_stream
					<< span.control1.x << ',' << span.control1.y << ',' << span.control1.z << ','
					<< span.control2.x << ',' << span.control2.y << ',' << span.control2.z << ','
					<< span.end.x << ',' << span.end.y << ',' << span.end.z << ',';
				branch_gas_key_stream
					<< span.control1.x << ',' << span.control1.y << ',' << span.control1.z << ','
					<< span.control2.x << ',' << span.control2.y << ',' << span.control2.z << ','
					<< span.end.x << ',' << span.end.y << ',' << span.end.z << ',';
			}
			branch_gas_key_stream
				<< inlet.inlet_id << ',' << inlet.runner_id << ','
				<< inlet.frame.origin.x << ',' << inlet.frame.origin.y << ',' << inlet.frame.origin.z << ','
				<< inlet.frame.tangent.x << ',' << inlet.frame.tangent.y << ',' << inlet.frame.tangent.z << ','
				<< inlet.frame.normal.x << ',' << inlet.frame.normal.y << ',' << inlet.frame.normal.z << ','
				<< inlet.profile.outer_diameter << ',' << inlet.profile.wall_thickness << ','
				<< inlet.merge_station << ',' << inlet.branch_start_handle_length << ','
				<< inlet.branch_span_count << ';';
			assembly_key_stream << member->geometry_key << ';' << member->gas_key << ';';
			complete_gas_key_stream << member->gas_key << ';';
		}
		replacement.assembly_key = assembly_key_stream.str();
		replacement.branch_gas_key = branch_gas_key_stream.str();
		replacement.gas_key = "collector-gas-5;" + replacement.branch_gas_key
			+ complete_gas_key_stream.str();
		auto publish_staged_runners = [&]()
		{
			document->staged_collector_published = true;
			for (const std::string& runner_id : replacement.runner_ids)
			{
				auto staged = document->staged_runners.find(runner_id);
				if (staged != document->staged_runners.end())
				{
					auto published = document->runners.find(runner_id);
					if (published != document->runners.end())
					{
						document->staged_previous_member_runners.emplace(
							runner_id,
							published->second);
					}
					else
					{
						document->staged_missing_member_runners.push_back(runner_id);
					}
					document->runners[runner_id] = std::move(staged->second);
				}
			}
			document->staged_runners.clear();
		};
		if (previous != document->collectors.end()
			&& previous->second.assembly_key == replacement.assembly_key
			&& previous->second.gas_key == replacement.gas_key
			&& !previous->second.shape.IsNull()
			&& !previous->second.gas_shape.IsNull())
		{
			replacement = previous->second;
			replacement.name = require_text(system->name, "name");
			replacement.generation_revision = system->generation_revision;
			replacement.geometry_spec = *system;
			replacement.inlet_specs.assign(inlets, inlets + inlet_count);
			metrics.cache_flags |= FGCAD_CACHE_SYSTEM_ASSEMBLY;
			metrics.total_microseconds = static_cast<uint64_t>(
				std::chrono::duration_cast<std::chrono::microseconds>(
					std::chrono::steady_clock::now() - build_start).count());
			capture_topology_metrics(replacement.shape, metrics);
			publish_staged_runners();
			document->build_metrics[system_id] = metrics;
			document->collectors[system_id] = std::move(replacement);
			append_native_log("collector", "System assembly cache hit; exact shape reused.");
			return FGCAD_STATUS_OK;
		}
		bool all_profiles_are_circular = std::all_of(
			inlets,
			inlets + inlet_count,
			[](const fgcad_collector_inlet& inlet)
			{
				return inlet.profile.kind == FGCAD_PROFILE_CIRCULAR;
			});
		bool reuse_collector_wall = all_profiles_are_circular
			&& previous != document->collectors.end()
			&& previous->second.geometry_spec.assembly_mode == system->assembly_mode
			&& previous->second.has_wall_cache
			&& !previous->second.wall_shape.IsNull()
			&& !previous->second.branch_gas_shape.IsNull()
			&& previous->second.branch_gas_interface_shapes.size() == inlet_count
			&& previous->second.branch_gas_key == replacement.branch_gas_key
			&& same_system_geometry(previous->second.geometry_spec, *system)
			&& previous->second.inlet_specs.size() == inlet_count
			&& std::equal(
				previous->second.inlet_specs.begin(),
				previous->second.inlet_specs.end(),
				inlets,
				same_inlet_geometry);
		if (reuse_collector_wall)
		{
			metrics.cache_flags |= FGCAD_CACHE_COLLECTOR_BODY;
			collector_wall = previous->second.wall_shape;
			collector_branch_gas = previous->second.branch_gas_shape;
			collector_branch_gas_interfaces =
				previous->second.branch_gas_interface_shapes;
			collector_wall_components = previous->second.wall_component_shapes;
			collector_couplers = previous->second.coupler_shapes;
			replacement.sources = previous->second.collector_sources;
			append_native_log(
				"collector",
				"Collector wall cache hit; branch sweeps and wall booleans reused.");
		}
		else
		{

		const bool compact = system->compact_ring_radius > 0;
		gp_Pnt outlet_origin = point(system->outlet_frame.origin);
		gp_Dir outlet_tangent = unit(system->outlet_frame.tangent);
		std::vector<size_t> branch_order(inlet_count);
		for (size_t index = 0; index < inlet_count; ++index)
		{
			branch_order[index] = index;
		}
		std::stable_sort(
			branch_order.begin(),
			branch_order.end(),
			[&](size_t left, size_t right)
			{
				auto radial_distance = [&](size_t index)
				{
					gp_Vec inlet_to_outlet(
						point(inlets[index].frame.origin),
						outlet_origin);
					double axial = inlet_to_outlet.Dot(gp_Vec(outlet_tangent));
					return (
						inlet_to_outlet
						- gp_Vec(outlet_tangent) * axial
					).SquareMagnitude();
				};
				return radial_distance(left) < radial_distance(right);
			});
		append_native_log(
			"collector",
			"Building a branch-only collector from outer-wall and inner-gas branch volumes with one shared Bezier endpoint.");
		std::vector<TopoDS_Shape> outer_volumes;
		std::vector<TopoDS_Shape> inner_volumes;
		std::vector<TopoDS_Shape> wall_volumes;
		collector_branch_gas_interfaces.resize(inlet_count);
		std::vector<TopoDS_Face> exact_inlet_caps(inlet_count);
		std::vector<TopoDS_Face> opening_source_faces;
		double construction_overlap = 5.0;
		for (size_t index = 0; index < inlet_count; ++index)
		{
			construction_overlap = std::max(
				construction_overlap,
				radii(inlets[index].profile).first * 0.75);
		}
		runner_source outlet_source;
		outlet_source.id = "outlet";
		outlet_source.kind = FGCAD_SOURCE_COLLECTOR_OUTLET;
		outlet_source.owner_id = system_id;
		outlet_source.feature.entry_frame = system->outlet_frame;
		outlet_source.feature.exit_frame = system->outlet_frame;
		std::vector<gp_Pnt> inlet_gas_samples(inlet_count);
		gp_Pnt outlet_gas_sample;
		bool has_outlet_gas_sample = false;
		for (size_t order_index = 0; order_index < inlet_count; ++order_index)
		{
			size_t index = branch_order[order_index];
			const fgcad_collector_inlet& inlet = inlets[index];
			if (!(inlet.merge_station > 0 && inlet.merge_station < 1)
				|| !(inlet.branch_start_handle_length > 0)
				|| !std::isfinite(inlet.merge_station)
				|| !std::isfinite(inlet.branch_start_handle_length))
			{
				throw std::invalid_argument(
					"Collector merge stations must lie in (0,1) and branch handles must be positive.");
			}
			auto inlet_radii = radii(inlet.profile);
			auto staged_runner = document->staged_runners.find(
				require_text(inlet.runner_id, "runner_id"));
			auto published_runner = document->runners.find(
				require_text(inlet.runner_id, "runner_id"));
			const runner_record* member = staged_runner != document->staged_runners.end()
				? &staged_runner->second
				: published_runner != document->runners.end()
					? &published_runner->second
					: nullptr;
			if (member == nullptr
				|| member->shape.IsNull()
				|| member->end_boundary.inner.IsNull()
				|| member->end_boundary.outer.IsNull())
			{
				throw std::out_of_range(
					"A collector member runner has no exact terminal boundary.");
			}
			collector_profile_faces inlet_faces = boundary_profile_faces(
				member->end_boundary);
			exact_inlet_caps[index] = TopoDS::Face(annular_face(inlet_faces).Reversed());
			double interface_overlap = system->overlap_length;
			gp_Pnt p0 = point(inlet.frame.origin);
			gp_Dir inlet_tangent = unit(inlet.frame.tangent);
			double outer_radius = inlet_radii.first;
			std::vector<collector_branch_span> design_spans;
			if (inlet.branch_span_count == 0)
			{
				// ABI compatibility for native fixtures created before solved branch
				// paths were introduced. Managed production builds always send one or
				// two authoritative spans.
				gp_Pnt p1 = p0.Translated(
					gp_Vec(inlet_tangent) * inlet.branch_start_handle_length);
				gp_Pnt p2 = outlet_origin.Translated(
					-gp_Vec(outlet_tangent) * system->branch_end_handle_length);
				design_spans.push_back({ p0, p1, p2, outlet_origin });
			}
			else
			{
				if (inlet.branch_span_count > 2)
				{
					throw std::invalid_argument(
						"A collector inlet supports at most two solved cubic spans.");
				}
				gp_Pnt start = p0;
				for (uint32_t span_index = 0;
					span_index < inlet.branch_span_count;
					++span_index)
				{
					const auto& source = inlet.branch_spans[span_index];
					collector_branch_span span{
						start,
						point(source.control1),
						point(source.control2),
						point(source.end)
					};
					if (span.start.Distance(span.control1) <= Precision::Confusion()
						|| span.control2.Distance(span.end) <= Precision::Confusion())
					{
						throw std::invalid_argument(
							"A solved collector branch contains a zero-length cubic handle.");
					}
					design_spans.push_back(span);
					start = span.end;
				}
				double endpoint_tolerance = std::max(
					Precision::Confusion() * 10.0,
					outer_radius * 1.0e-8);
				if (design_spans.back().end.Distance(outlet_origin) > endpoint_tolerance)
				{
					throw std::invalid_argument(
						"A solved collector branch does not terminate at the outlet frame.");
				}
				gp_Dir start_direction(gp_Vec(
					design_spans.front().start,
					design_spans.front().control1));
				gp_Dir end_direction(gp_Vec(
					design_spans.back().control2,
					design_spans.back().end));
				if (start_direction.Dot(inlet_tangent) < 1.0 - 1.0e-7
					|| end_direction.Dot(outlet_tangent) < 1.0 - 1.0e-7)
				{
					throw std::invalid_argument(
						"A solved collector branch does not preserve its inlet/outlet tangency.");
				}
				for (size_t span_index = 1;
					span_index < design_spans.size();
					++span_index)
				{
					const collector_branch_span& before = design_spans[span_index - 1];
					const collector_branch_span& after = design_spans[span_index];
					gp_Dir incoming(gp_Vec(before.control2, before.end));
					gp_Dir outgoing(gp_Vec(after.start, after.control1));
					if (incoming.Dot(outgoing) < 1.0 - 1.0e-7)
					{
						throw std::invalid_argument(
							"A two-span collector branch is not G1-continuous at its join.");
					}
				}
			}

			auto point_on_span = [](const collector_branch_span& span, double parameter)
			{
				double inverse = 1.0 - parameter;
				double p0_weight = inverse * inverse * inverse;
				double p1_weight = 3.0 * inverse * inverse * parameter;
				double p2_weight = 3.0 * inverse * parameter * parameter;
				double p3_weight = parameter * parameter * parameter;
				return gp_Pnt(
					span.start.X() * p0_weight + span.control1.X() * p1_weight
						+ span.control2.X() * p2_weight + span.end.X() * p3_weight,
					span.start.Y() * p0_weight + span.control1.Y() * p1_weight
						+ span.control2.Y() * p2_weight + span.end.Y() * p3_weight,
					span.start.Z() * p0_weight + span.control1.Z() * p1_weight
						+ span.control2.Z() * p2_weight + span.end.Z() * p3_weight);
			};
			// The committed path ends exactly on the outlet plane. Native fixtures
			// predating ABI v8 keep their original perturbed construction endpoint.
			// Production paths retain their solved P1/P2 controls and extend only
			// the construction P3 downstream. The resulting material and gas are
			// trimmed at the committed outlet plane before publication.
			gp_Vec endpoint_radial(outlet_origin, p0);
			endpoint_radial -= gp_Vec(outlet_tangent)
				* endpoint_radial.Dot(gp_Vec(outlet_tangent));
			if (endpoint_radial.SquareMagnitude() <= Precision::SquareConfusion())
			{
				endpoint_radial = gp_Vec(unit(system->outlet_frame.normal));
			}
			endpoint_radial.Normalize();
			gp_Pnt construction_end = outlet_origin.Translated(
				gp_Vec(outlet_tangent) * construction_overlap);
			construction_end.Translate(endpoint_radial * std::max(
				inlet.profile.wall_thickness * 0.5,
				outer_radius * 0.1));
			std::vector<collector_branch_span> sweep_spans = design_spans;
			sweep_spans.back().end = construction_end;
			if (inlet.branch_span_count == 0)
			{
				// Preserve the pre-v8 native-fixture construction curve exactly.
				design_spans.back().end = construction_end;
			}
			// Sample the actual cubic rather than its tangent-line approximation.
			// A strongly curved branch can leave that line quickly enough for an
			// otherwise valid gas channel to fail its connectivity probe.
			inlet_gas_samples[index] = point_on_span(design_spans.front(), 0.05);
			if (!has_outlet_gas_sample)
			{
				for (double parameter = 0.95; parameter >= 0.5; parameter -= 0.05)
				{
					gp_Pnt candidate = point_on_span(design_spans.back(), parameter);
					double outlet_projection = gp_Vec(
						outlet_origin,
						candidate).Dot(gp_Vec(outlet_tangent));
					if (outlet_projection < -Precision::Confusion() * 10.0)
					{
						outlet_gas_sample = candidate;
						has_outlet_gas_sample = true;
						break;
					}
				}
			}
			auto evaluation_start = std::chrono::steady_clock::now();
			fgcad_bezier_evaluation evaluation{};
			double entry_angle = 0;
			if (compact)
			{
				const double inward = -gp_Vec(inlet_tangent).Dot(endpoint_radial);
				const double forward = inlet_tangent.Dot(outlet_tangent);
				entry_angle = std::atan2(inward, forward);
				if (std::abs(entry_angle) < 1.0e-10) entry_angle = 0;
				if (entry_angle < 0 || entry_angle > 35.0 * std::acos(-1.0) / 180 + 1.0e-9
					|| std::abs(gp_Vec(inlet_tangent).Dot(gp_Vec(outlet_tangent).Crossed(endpoint_radial))) > 1.0e-7
					|| system->merge_length - system->outlet_transition_setback < 1.8 * outer_radius * inward
					|| std::abs(gp_Vec(p0, outlet_origin).Dot(gp_Vec(outlet_tangent))
						- system->merge_length) > 1.0e-5)
					throw std::invalid_argument("Compact inlets must point inward by 0 to 35 degrees and have enough merge length for their tilted rims.");
				evaluation.exit_frame = system->outlet_frame;
			}
			else try
			{
				fgcad_frame entry_frame = inlet.frame;
				for (const collector_branch_span& span : design_spans)
				{
					evaluation = evaluate_cubic_bezier_internal(
						entry_frame,
						point(span.control1),
						point(span.control2),
						point(span.end),
						outer_radius);
					entry_frame = evaluation.exit_frame;
				}
			}
			catch (const std::invalid_argument& exception)
			{
				throw std::invalid_argument(
					"Collector inlet " + require_text(inlet.inlet_id, "inlet_id")
					+ " cannot reach the current outlet direction without violating "
					+ "the tube bend radius. Move the outlet farther in its new direction "
					+ "or adjust the inlet and branch handles. " + exception.what());
			}
			metrics.evaluation_microseconds += static_cast<uint64_t>(
				std::chrono::duration_cast<std::chrono::microseconds>(
					std::chrono::steady_clock::now() - evaluation_start).count());

			auto sweep_start = std::chrono::steady_clock::now();
			// Terminate all lobes on one plane. Fusing the gas volumes before
			// cutting the wall removes the partitions as soon as the bores meet.
			auto build_branch = [&](const TopoDS_Face& section, bool gas)
			{
				if (!compact)
					return swept_volume(inlet.frame, sweep_spans, section, gas ? interface_overlap : 0);
				gp_Pnt join = outlet_origin.Translated(
					-gp_Vec(outlet_tangent) * system->outlet_transition_setback
					+ endpoint_radial * system->compact_ring_radius);
				const double start_radius = gas ? inlet_radii.second : inlet_radii.first;
				const double end_radius = system->compact_lobe_radius
					+ (gas ? 0 : system->outlet_profile.wall_thickness);
				const gp_Vec delta(p0, join);
				const gp_Vec axial = gp_Vec(outlet_tangent) * delta.Dot(gp_Vec(outlet_tangent));
				if (delta.Dot(gp_Vec(outlet_tangent)) <= Precision::Confusion()
					|| !(end_radius > system->compact_ring_radius))
					throw std::invalid_argument("Invalid compact collector blend dimensions.");
				BRepOffsetAPI_ThruSections branch(true, false, 1.0e-6);
				// For circular inclined sections, align all four seams with the
				// common binormal. The transported runner seam can have
				// arbitrary clocking, which otherwise twists the short loft.
				const bool aligned = entry_angle > 0 && inlet.profile.kind == FGCAD_PROFILE_CIRCULAR;
				branch.CheckCompatibility(!aligned);
				branch.SetParType(Approx_IsoParametric);
				const gp_Vec axis(outlet_tangent);
				fgcad_frame entry = inlet.frame;
				if (aligned) entry.normal = direction(gp_Dir(axis.Crossed(endpoint_radial)));
				branch.AddWire(BRepTools::OuterWire(aligned ? disk(entry, start_radius) : section));
				TopoDS_Face last;
				for (int station = 1; station <= 3; ++station)
				{
					double t = station / 3.0;
					double blend = t*t*(3 - 2*t);
					fgcad_frame frame = inlet.frame;
					double handle = flanged ? -3*t*t*(1-t)*axial.Magnitude() /
						(system->outlet_transition_setback - system->flange_back) : 0;
					frame.origin = point(p0.Translated(axial*t + (delta-axial)*blend + endpoint_radial*(center_handle*handle)));
					const double radius = start_radius + (end_radius-start_radius)*blend + radius_handle*handle;
					if (entry_angle > 0)
					{
						// Interpolate corresponding rim points, not angle and diameter
						// independently. The inclined rim then has cubic generators
						// tangent to the pipe at entry and to the transition at exit.
						const double weight = start_radius*(1-blend);
						const double rise = weight*std::sin(entry_angle);
						const double reach = radius - weight*(1-std::cos(entry_angle));
						frame.tangent = direction(gp_Dir(axis*reach - endpoint_radial*rise));
						frame.normal = direction(gp_Dir(axis.Crossed(endpoint_radial)));
						frame.origin = point(point(frame.origin).Translated(
							-endpoint_radial * (axial.Magnitude()*std::tan(entry_angle)*t*(1-t)*(1-t))));
						if (station < 3)
						{
							gp_Ax2 axes(point(frame.origin), unit(frame.tangent), unit(frame.normal));
							gp_Elips ellipse(axes, radius, std::min(radius, std::hypot(rise, reach)));
							branch.AddWire(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(ellipse)).Wire());
							continue;
						}
					}
					last = disk(frame, radius);
					branch.AddWire(BRepTools::OuterWire(last));
				}
				branch.Build();
				if (!branch.IsDone() || branch.Shape().IsNull())
					throw std::runtime_error("Compact inlet loft failed. Increase the merge length.");
				TopoDS_Shape solid = branch.Shape();
				if (gas && interface_overlap > Precision::Confusion())
				{
					// Extend only into the existing runner for the gas connectivity test.
					auto lead = BRepPrimAPI_MakePrism(disk(inlet.frame, start_radius * 0.7),
						-gp_Vec(inlet_tangent)*std::min(interface_overlap, 0.5)).Shape();
					auto extended = fuse_all({solid, lead}, false, 1.0e-6, true);
					TopExp_Explorer solids(extended, TopAbs_SOLID);
					if (solid_count(extended) != 1)
						throw std::runtime_error("Compact gas interface did not join the inlet.");
					solid = solids.Current();
					// Only the upstream lead projects into the runner. Retain the
					// actual solid used for the union for the overlap proof.
					collector_branch_gas_interfaces[index] = lead;
				}
				return collector_sweep_volume{ solid, section, last };
			};
			collector_sweep_volume branch_outer_sweep = build_branch(inlet_faces.outer, false);
			collector_sweep_volume branch_inner_sweep = build_branch(inlet_faces.inner, true);
			metrics.sweep_microseconds += static_cast<uint64_t>(
				std::chrono::duration_cast<std::chrono::microseconds>(
					std::chrono::steady_clock::now() - sweep_start).count());
			if (compact)
				metrics.loft_count += 2;
			else
				metrics.sweep_count += 2;
			TopoDS_Shape branch_outer = branch_outer_sweep.solid;
			TopoDS_Shape branch_inner = branch_inner_sweep.solid;
			if (collector_branch_gas_interfaces[index].IsNull())
				collector_branch_gas_interfaces[index] = branch_inner;
			opening_source_faces.push_back(branch_outer_sweep.first);
			opening_source_faces.push_back(branch_inner_sweep.first);
			opening_source_faces.push_back(branch_outer_sweep.last);
			opening_source_faces.push_back(branch_inner_sweep.last);
			outlet_source.faces.push_back(branch_outer_sweep.last);
			outlet_source.faces.push_back(branch_inner_sweep.last);
			auto branch_validation_start = std::chrono::steady_clock::now();
			if (solid_count(branch_outer) != 1
				|| solid_count(branch_inner) != 1)
			{
				throw std::runtime_error(
					"A collector branch did not produce one outer and inner solid.");
			}
			metrics.validation_microseconds += static_cast<uint64_t>(
				std::chrono::duration_cast<std::chrono::microseconds>(
					std::chrono::steady_clock::now() - branch_validation_start).count());
			++metrics.validation_count;
			append_native_log(
				"collector",
				"Branch swept: index="
					+ std::to_string(index + 1)
					+ "/"
					+ std::to_string(inlet_count)
					+ "; inlet="
					+ require_text(inlet.inlet_id, "inlet_id")
					+ "; runner="
					+ require_text(inlet.runner_id, "runner_id")
					+ "; topologyCheck=ok");
			outer_volumes.push_back(branch_outer);
			inner_volumes.push_back(branch_inner);
			wall_volumes.push_back(branch_outer);

			runner_source inlet_source;
			inlet_source.id = require_text(inlet.inlet_id, "inlet_id");
			inlet_source.feature.kind = FGCAD_FEATURE_CUBIC_BEZIER;
			inlet_source.feature.entry_frame = inlet.frame;
			inlet_source.feature.exit_frame = evaluation.exit_frame;
			inlet_source.feature.control1 = point(design_spans.front().control1);
			inlet_source.feature.control2 = point(design_spans.back().control2);
			inlet_source.faces = shape_faces(branch_outer);
			for (const TopoDS_Face& face : shape_faces(branch_inner))
			{
				inlet_source.faces.push_back(face);
			}
			inlet_source.faces.push_back(exact_inlet_caps[index]);
			inlet_source.kind = FGCAD_SOURCE_COLLECTOR_INLET;
			inlet_source.owner_id = system_id;
			replacement.sources.push_back(std::move(inlet_source));
		}
		replacement.sources.push_back(std::move(outlet_source));
		double minimum_wall_thickness = inlets[0].profile.wall_thickness;
		for (size_t index = 1; index < inlet_count; ++index)
		{
			minimum_wall_thickness = std::min(
				minimum_wall_thickness,
				inlets[index].profile.wall_thickness);
		}

		collector_wall_components = wall_volumes;
		double cell_fuzzy_tolerance = std::max(
			Precision::Confusion() * 10.0,
			minimum_wall_thickness * 1.0e-4);
		auto merge_start_time = std::chrono::steady_clock::now();
		TopoDS_Shape cell_result;
		{
			TopoDS_Shape untrimmed_outer_union = fuse_all(
				outer_volumes,
				false,
				cell_fuzzy_tolerance,
				true);
			++metrics.merge_boolean_count;
			TopoDS_Shape untrimmed_gas_union = fuse_all(
				inner_volumes,
				false,
				cell_fuzzy_tolerance,
				true);
			++metrics.merge_boolean_count;
			size_t untrimmed_outer_solid_count = solid_count(untrimmed_outer_union);
			size_t untrimmed_gas_solid_count = solid_count(untrimmed_gas_union);
			append_native_log(
				"collector",
				"Temporary branch unions: outerSolids="
					+ std::to_string(untrimmed_outer_solid_count)
					+ "; gasSolids="
					+ std::to_string(untrimmed_gas_solid_count) + ".");
			if (untrimmed_outer_solid_count != 1
				|| untrimmed_gas_solid_count != 1)
			{
				throw std::runtime_error(
					"The temporarily overlapped collector branches did not form one material and one gas union.");
			}
			gp_Pnt outlet_join_origin = outlet_origin.Translated(
				-gp_Vec(outlet_tangent) * system->outlet_transition_setback);
			TopoDS_Face outlet_join_plane = BRepBuilderAPI_MakeFace(
				gp_Pln(outlet_join_origin, outlet_tangent)).Face();
			TopoDS_Solid outlet_join_upstream = BRepPrimAPI_MakeHalfSpace(
				outlet_join_plane,
				outlet_join_origin.Translated(-gp_Vec(outlet_tangent))).Solid();
			auto trim_to_join = [&](const TopoDS_Shape& shape,
				const char* description)
			{
				NCollection_List<TopoDS_Shape> arguments;
				NCollection_List<TopoDS_Shape> tools;
				arguments.Append(shape);
				tools.Append(outlet_join_upstream);
				BRepAlgoAPI_Common trim;
				trim.SetArguments(arguments);
				trim.SetTools(tools);
				trim.SetNonDestructive(true);
				trim.SetRunParallel(true);
				trim.SetUseOBB(true);
				trim.SetToFillHistory(false);
				trim.SetFuzzyValue(cell_fuzzy_tolerance);
				trim.Build();
				++metrics.cut_count;
				if (!trim.IsDone() || trim.Shape().IsNull())
				{
					throw std::runtime_error(
						std::string(description)
							+ " could not be trimmed at the outlet-profile join plane.");
				}
				if (solid_count(trim.Shape()) != 1)
				{
					throw std::runtime_error(
						"The outlet transition setback lies upstream of the connected "
						"collector merge. Reduce the transition setback.");
				}
				return trim.Shape();
			};
			TopoDS_Shape trimmed_outer_union = compact ? untrimmed_outer_union : trim_to_join(
				untrimmed_outer_union,
				"The collector outer branch union");
			TopoDS_Shape trimmed_gas_union = compact ? untrimmed_gas_union : trim_to_join(
				untrimmed_gas_union,
				"The collector gas branch union");
			struct collector_cut_outline
			{
				TopoDS_Wire wire;
				TopoDS_Face face;
				double area{};
				double equivalent_diameter{};
				double minimum_radial_diameter{};
				double maximum_radial_diameter{};
			};
			auto extract_cut_outline = [&](const TopoDS_Shape& trimmed_union,
				const char* description)
			{
				struct edge_occurrence
				{
					TopoDS_Edge edge;
					size_t count = 0;
				};
				std::vector<edge_occurrence> cut_edges;
				size_t cut_face_count = 0;
				double plane_tolerance = std::max(
					Precision::Confusion() * 100.0,
					cell_fuzzy_tolerance);
				for (TopExp_Explorer face_explorer(trimmed_union, TopAbs_FACE);
					face_explorer.More();
					face_explorer.Next())
				{
					TopoDS_Face face = TopoDS::Face(face_explorer.Current());
					BRepAdaptor_Surface surface(face, true);
					if (surface.GetType() != GeomAbs_Plane)
					{
						continue;
					}
					gp_Pln plane = surface.Plane();
					if (std::abs(plane.Axis().Direction().Dot(outlet_tangent))
						< 1.0 - 1.0e-8
						|| plane.Distance(outlet_join_origin) > plane_tolerance)
					{
						continue;
					}
					++cut_face_count;
					for (TopExp_Explorer edge_explorer(face, TopAbs_EDGE);
						edge_explorer.More();
						edge_explorer.Next())
					{
						TopoDS_Edge edge = TopoDS::Edge(edge_explorer.Current());
						auto occurrence = std::find_if(
							cut_edges.begin(),
							cut_edges.end(),
							[&](const edge_occurrence& candidate)
							{
								return candidate.edge.IsSame(edge);
							});
						if (occurrence == cut_edges.end())
						{
							cut_edges.push_back({ edge, 1 });
						}
						else
						{
							++occurrence->count;
						}
					}
				}
				Handle(NCollection_HSequence<TopoDS_Shape>) boundary_edges =
					new NCollection_HSequence<TopoDS_Shape>();
				for (const edge_occurrence& occurrence : cut_edges)
				{
					if (occurrence.count != 1)
					{
						continue;
					}
					boundary_edges->Append(occurrence.edge);
				}
				if (cut_face_count == 0 || boundary_edges->IsEmpty())
				{
					throw std::runtime_error(
						std::string(description)
							+ " has no boundary edges on the outlet transition plane.");
				}
				Handle(NCollection_HSequence<TopoDS_Shape>) connected_wires =
					ShapeAnalysis_FreeBounds::ConnectEdgesToWires(
						boundary_edges,
						plane_tolerance,
						false);
				if (connected_wires.IsNull() || connected_wires->Length() != 1)
				{
					int wire_count = connected_wires.IsNull()
						? 0
						: connected_wires->Length();
					throw std::runtime_error(
						std::string(description) + " produced "
							+ std::to_string(wire_count)
							+ " connected cut-outline wires; expected exactly one.");
				}
				TopoDS_Wire cut_wire = TopoDS::Wire(connected_wires->Value(1));
				if (cut_wire.IsNull() || !BRep_Tool::IsClosed(cut_wire))
				{
					throw std::runtime_error(
						std::string(description)
							+ " did not produce one closed cut-outline wire.");
				}
				BRepBuilderAPI_MakeFace cut_face_builder(
					gp_Pln(outlet_join_origin, outlet_tangent),
					cut_wire,
					true);
				if (!cut_face_builder.IsDone() || cut_face_builder.Face().IsNull())
				{
					throw std::runtime_error(
						std::string(description)
							+ " could not form a planar cut-outline face.");
				}
				TopoDS_Face cut_face = cut_face_builder.Face();
				GProp_GProps cut_properties;
				BRepGProp::SurfaceProperties(cut_face, cut_properties);
				double cut_area = std::abs(cut_properties.Mass());
				if (!(cut_area > Precision::Confusion()))
				{
					throw std::runtime_error(
						std::string(description)
							+ " has no positive planar cut-outline area.");
				}
				double minimum_radius = std::numeric_limits<double>::infinity();
				double maximum_radius = 0;
				gp_Vec outlet_axis(outlet_tangent);
				for (TopExp_Explorer explorer(cut_wire, TopAbs_EDGE);
					explorer.More(); explorer.Next())
				{
					BRepAdaptor_Curve curve(TopoDS::Edge(explorer.Current()));
					double first = curve.FirstParameter();
					double last = curve.LastParameter();
					if (!std::isfinite(first) || !std::isfinite(last))
					{
						continue;
					}
					for (int sample = 0; sample <= 32; ++sample)
					{
						double parameter = first
							+ (last - first) * static_cast<double>(sample) / 32.0;
						gp_Pnt sample_point = curve.Value(parameter);
						gp_Vec offset(outlet_join_origin, sample_point);
						double axial = offset.Dot(outlet_axis);
						double radius = (offset - outlet_axis * axial).Magnitude();
						minimum_radius = std::min(minimum_radius, radius);
						maximum_radius = std::max(maximum_radius, radius);
					}
				}
				if (!std::isfinite(minimum_radius))
				{
					throw std::runtime_error(
						std::string(description)
							+ " could not sample its cut-outline radius.");
				}
				return collector_cut_outline{
					cut_wire,
					cut_face,
					cut_area,
					2.0 * std::sqrt(cut_area / pi),
					2.0 * minimum_radius,
					2.0 * maximum_radius
				};
			};
			collector_cut_outline outer_outline = extract_cut_outline(
				trimmed_outer_union,
				"The collector outer outlet transition");
			collector_cut_outline gas_outline = extract_cut_outline(
				trimmed_gas_union,
				"The collector gas outlet transition");
			double wall_area_tolerance = std::max(
				1.0e-6,
				outer_outline.area * 1.0e-8);
			if (!(outer_outline.area > gas_outline.area + wall_area_tolerance))
			{
				throw std::runtime_error(
					"The collector outlet cut outlines do not retain meaningful wall area.");
			}
			NCollection_List<TopoDS_Shape> containment_arguments;
			NCollection_List<TopoDS_Shape> containment_tools;
			containment_arguments.Append(outer_outline.face);
			containment_tools.Append(gas_outline.face);
			BRepAlgoAPI_Common containment;
			containment.SetArguments(containment_arguments);
			containment.SetTools(containment_tools);
			containment.SetNonDestructive(true);
			containment.SetRunParallel(true);
			containment.SetFuzzyValue(cell_fuzzy_tolerance);
			containment.Build();
			GProp_GProps contained_properties;
			if (containment.IsDone() && !containment.Shape().IsNull())
			{
				BRepGProp::SurfaceProperties(
					containment.Shape(),
					contained_properties);
			}
			double contained_area = std::abs(contained_properties.Mass());
			double containment_tolerance = std::max(
				1.0e-6,
				gas_outline.area * 1.0e-8);
			if (!containment.IsDone()
				|| std::abs(contained_area - gas_outline.area) > containment_tolerance)
			{
				throw std::runtime_error(
					"The collector gas outlet cut outline is not completely enclosed by "
					"the outer cut outline or their boundaries cross.");
			}
			append_native_log(
				"collector",
				"Outlet cut outline: equivalentDiameter="
					+ std::to_string(outer_outline.equivalent_diameter)
					+ "; minimumRadialDiameter="
					+ std::to_string(outer_outline.minimum_radial_diameter)
					+ "; maximumRadialDiameter="
					+ std::to_string(outer_outline.maximum_radial_diameter) + ".");
			auto loft_from_cut_outline = [&](const collector_cut_outline& cut_outline,
				const TopoDS_Face& outlet_section,
				const char* description)
			{
				TopoDS_Wire outlet_wire = BRepTools::OuterWire(outlet_section);
				if (outlet_wire.IsNull())
				{
					throw std::runtime_error(
						std::string(description) + " has no outlet-profile wire.");
				}
				BRepOffsetAPI_ThruSections loft(
					true,
					false,
					std::max(Precision::Confusion() * 10.0, cell_fuzzy_tolerance));
				loft.CheckCompatibility(true);
				loft.AddWire(cut_outline.wire);
				loft.AddWire(outlet_wire);
				loft.Build();
				if (!loft.IsDone()
					|| loft.Shape().IsNull()
					|| solid_count(loft.Shape()) != 1
					|| !BRepCheck_Analyzer(loft.Shape(), true).IsValid())
				{
					throw std::runtime_error(
						std::string(description)
							+ " could not loft the cut outline to the outlet profile.");
				}
				return loft.Shape();
			};
			// A circular arc per half-lobe at each end, joined by axial cubic
			// controls. The end tangents match both the lobe and the flange neck.
			auto flange_transition = [&](const collector_cut_outline& cut, bool gas) -> TopoDS_Shape
			{
				const gp_Vec axis(outlet_tangent);
				const double back = system->flange_back;
				const double run = system->outlet_transition_setback - back;
				const double d = system->compact_ring_radius;
				const double r = system->compact_lobe_radius + (gas ? 0 : outlet_wall_thickness);
				const double radius = (gas ? system->flange_bore : system->flange_neck) / 2;
				const double alpha = pi / inlet_count;
				const double beta = alpha + std::asin(d * std::sin(alpha) / r);
				// Differentiate the intersection angle so adjacent arcs share the
				// same edge while the lobe centers move toward the outlet axis.
				const double beta_handle = (center_handle - d*radius_handle/r) * std::sin(alpha)
					/ std::sqrt(r*r - d*d*std::sin(alpha)*std::sin(alpha));
				const gp_Pnt neck = outlet_origin.Translated(-axis * back);
				fgcad_frame neck_frame = system->outlet_frame;
				neck_frame.origin = point(neck);
				auto cap = disk(neck_frame, radius);
				BRepBuilderAPI_Sewing sewing(1.0e-5);
				sewing.Add(cut.face);
				sewing.Add(cap);
				for (size_t i = 0; i < inlet_count; ++i)
				{
					gp_Vec u(outlet_origin, point(inlets[i].frame.origin));
					u -= axis * u.Dot(axis);
					u.Normalize();
					gp_Vec v = axis.Crossed(u);
					for (int half : {-1, 1})
					{
						NCollection_Array2<gp_Pnt> poles(1, 3, 1, 4);
						NCollection_Array2<double> weights(1, 3, 1, 4);
						for (int j = 1; j <= 4; ++j)
						{
							const bool start = j <= 2;
							const double angle = start ? beta : alpha;
							const double offset = j == 2 ? run / 3 : j == 3 ? -run / 3 : 0;
							auto center = (start ? outlet_join_origin.Translated(u*d) : neck).Translated(axis*offset);
							for (int k = 1; k <= 3; ++k)
							{
								const double a = angle * (k-2+half) / 2;
								const double w = k == 2 ? std::cos(angle/2) : 1;
								const gp_Vec radial = u*std::cos(a) + v*std::sin(a);
								poles(k,j) = center.Translated(radial * ((start ? r : radius)/w));
								weights(k,j) = w;
								if (j == 2)
								{
									// Add one third of the homogeneous derivative to row one.
									double dw = k == 2 ? -std::sin(beta/2)*beta_handle/2 : 0;
									double da = beta_handle * (k-2+half) / 2;
									gp_Vec tangent = axis*(run/3) + u*center_handle
										+ radial*((radius_handle - r*dw/w)/w)
										+ (v*std::cos(a)-u*std::sin(a))*(r*da/w);
									weights(k,j) = w + dw;
									poles(k,j) = poles(k,1).Translated(tangent*(w/(w+dw)));
								}
							}
						}
						Handle(Geom_BezierSurface) patch = new Geom_BezierSurface(poles, weights);
						sewing.Add(BRepBuilderAPI_MakeFace(patch, Precision::Confusion()).Face());
					}
				}
				sewing.Perform();
				TopExp_Explorer shells(sewing.SewedShape(), TopAbs_SHELL);
				if (!shells.More() || sewing.NbFreeEdges() || sewing.NbMultipleEdges())
					throw std::runtime_error("The G25 transition did not close at its section boundaries.");
				auto shell = TopoDS::Shell(shells.Current());
				shell.Closed(true);
				auto blend = BRepBuilderAPI_MakeSolid(shell).Solid();
				if (!BRepLib::OrientClosedSolid(blend) || !BRepCheck_Analyzer(blend, true).IsValid())
					throw std::runtime_error("Invalid G25 transition solid.");

				TopoDS_Shape end;
				if (gas)
					end = BRepPrimAPI_MakePrism(cap, axis*(back + system->flange_projection)).Shape();
				else
				{
					const gp_Vec radial(unit(system->outlet_frame.normal));
					BRepBuilderAPI_MakePolygon profile;
					auto add = [&](double x, double diameter)
					{
						profile.Add(outlet_origin.Translated(axis*x + radial*(diameter/2)));
					};
					add(-back, 0);
					add(-back, system->flange_neck);
					add(-system->flange_shoulder, system->flange_neck);
					add(-system->flange_apex, system->flange_diameter);
					add(0, system->flange_diameter);
					add(0, system->flange_pilot);
					add(system->flange_projection, system->flange_pilot);
					add(system->flange_projection, 0);
					profile.Close();
					end = BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(profile.Wire()).Face(),
						gp_Ax1(outlet_origin, outlet_tangent)).Shape();
				}
				++metrics.merge_boolean_count;
				return fuse_all({blend, end}, false, cell_fuzzy_tolerance, true);
			};
			auto outlet_profile_radii = radii(system->outlet_profile);
			TopoDS_Shape outer_transition = flanged ? flange_transition(outer_outline, false) : loft_from_cut_outline(
				outer_outline,
				disk(system->outlet_frame, outlet_profile_radii.first),
				"The collector outer outlet transition");
			TopoDS_Shape gas_transition = flanged ? flange_transition(gas_outline, true) : loft_from_cut_outline(
				gas_outline,
				disk(system->outlet_frame, outlet_profile_radii.second),
				"The collector gas outlet transition");
			metrics.loft_count += 2;
			TopoDS_Shape outer_union = fuse_all(
				{ trimmed_outer_union, outer_transition },
				false,
				cell_fuzzy_tolerance,
				true);
			++metrics.merge_boolean_count;
			TopoDS_Shape gas_union = fuse_all(
				{ trimmed_gas_union, gas_transition },
				false,
				cell_fuzzy_tolerance,
				true);
			++metrics.merge_boolean_count;
			if (solid_count(outer_union) != 1)
			{
				throw std::runtime_error(
					"The collector outer branch Boolean did not produce one connected solid.");
			}
			TopoDS_Solid connected_gas;
			size_t gas_solid_count = 0;
			for (TopExp_Explorer gas_explorer(gas_union, TopAbs_SOLID);
				gas_explorer.More();
				gas_explorer.Next())
			{
				connected_gas = TopoDS::Solid(gas_explorer.Current());
				++gas_solid_count;
			}
			if (gas_solid_count != 1
				|| connected_gas.IsNull()
				|| !BRepLib::OrientClosedSolid(connected_gas))
			{
				throw std::runtime_error(
					"The collector gas-flow union is not one connected solid; solids="
						+ std::to_string(gas_solid_count) + ".");
			}
			collector_branch_gas = connected_gas;
			NCollection_List<TopoDS_Shape> cut_arguments;
			NCollection_List<TopoDS_Shape> cut_tools;
			cut_arguments.Append(outer_union);
			cut_tools.Append(gas_union);
			BRepAlgoAPI_Cut wall_cut;
			wall_cut.SetArguments(cut_arguments);
			wall_cut.SetTools(cut_tools);
			wall_cut.SetNonDestructive(true);
			wall_cut.SetRunParallel(true);
			wall_cut.SetUseOBB(true);
			wall_cut.SetToFillHistory(false);
			wall_cut.SetFuzzyValue(cell_fuzzy_tolerance);
			wall_cut.Build();
			++metrics.cut_count;
			if (!wall_cut.IsDone() || wall_cut.Shape().IsNull())
			{
				throw std::runtime_error(
					"The collector outer wall could not be cut by the connected gas volume.");
			}
			auto require_inside_connected_gas = [&](const gp_Pnt& sample,
				const std::string& opening)
			{
				BRepClass3d_SolidClassifier classifier(
					connected_gas,
					sample,
					cell_fuzzy_tolerance);
				++metrics.classification_count;
				if (classifier.State() != TopAbs_IN)
				{
					std::ostringstream detail;
					detail << " sample=" << sample.X() << '/'
						<< sample.Y() << '/' << sample.Z()
						<< "; unionState="
						<< static_cast<int>(classifier.State())
						<< "; branchStates=";
					for (const TopoDS_Shape& inner_volume : inner_volumes)
					{
						TopoDS_Solid inner_solid;
						TopExp_Explorer explorer(inner_volume, TopAbs_SOLID);
						if (explorer.More())
							inner_solid = TopoDS::Solid(explorer.Current());
						if (inner_solid.IsNull())
						{
							detail << "null,";
							continue;
						}
						BRepLib::OrientClosedSolid(inner_solid);
						BRepClass3d_SolidClassifier branch_classifier(
							inner_solid,
							sample,
							cell_fuzzy_tolerance);
						detail << static_cast<int>(branch_classifier.State()) << ',';
					}
					throw std::runtime_error(
						"The collector gas-flow union does not contain the "
							+ opening + " interior sample;" + detail.str());
				}
			};
			for (size_t index = 0; index < inlet_count; ++index)
			{
				require_inside_connected_gas(
					inlet_gas_samples[index],
					"inlet " + std::to_string(index + 1));
			}
			if (!has_outlet_gas_sample)
			{
				throw std::runtime_error(
					"The collector has no branch from which to validate its outlet gas path.");
			}
			require_inside_connected_gas(
				outlet_gas_sample,
				"outlet");
			cell_result = wall_cut.Shape();
		}
		metrics.merge_microseconds += static_cast<uint64_t>(
			std::chrono::duration_cast<std::chrono::microseconds>(
				std::chrono::steady_clock::now() - merge_start_time).count());
		TopoDS_Solid collector_solid;
		size_t collector_solid_count = 0;
		double collector_solid_volume = 0;
		double discarded_cell_volume = 0;
		for (TopExp_Explorer explorer(cell_result, TopAbs_SOLID);
			explorer.More();
			explorer.Next())
		{
			GProp_GProps properties;
			BRepGProp::VolumeProperties(explorer.Current(), properties);
			double volume = std::abs(properties.Mass());
			if (volume > collector_solid_volume)
			{
				discarded_cell_volume += collector_solid_volume;
				collector_solid_volume = volume;
				collector_solid = TopoDS::Solid(explorer.Current());
			}
			else
			{
				discarded_cell_volume += volume;
			}
			++collector_solid_count;
		}
		double discarded_cell_ceiling = std::max(
			Precision::Confusion(),
			collector_solid_volume * 0.005);
		bool collector_orientation_valid = !collector_solid.IsNull()
			&& BRepLib::OrientClosedSolid(collector_solid);
		if (collector_solid.IsNull()
			|| discarded_cell_volume > discarded_cell_ceiling
			|| !collector_orientation_valid)
		{
			std::ostringstream solid_diagnostics;
			size_t diagnostic_index = 0;
			for (TopExp_Explorer explorer(cell_result, TopAbs_SOLID);
				explorer.More();
				explorer.Next())
			{
				GProp_GProps properties;
				BRepGProp::VolumeProperties(explorer.Current(), properties);
				const gp_Pnt& center = properties.CentreOfMass();
				solid_diagnostics << " [" << diagnostic_index++
					<< ":volume=" << std::abs(properties.Mass())
					<< ";center=" << center.X() << '/' << center.Y() << '/'
					<< center.Z() << ']';
			}
			throw std::runtime_error(
				"The collector N-to-one general fuse did not produce one valid connected wall solid; solids="
					+ std::to_string(collector_solid_count)
					+ "; dominantVolume=" + std::to_string(collector_solid_volume)
					+ "; discardedVolume=" + std::to_string(discarded_cell_volume)
					+ "; discardedCeiling=" + std::to_string(discarded_cell_ceiling)
					+ "; oriented=" + std::to_string(collector_orientation_valid)
					+ "; components=" + solid_diagnostics.str() + ".");
		}
		if (collector_solid_count > 1)
		{
			append_native_log(
				"collector",
				"Discarded numerical general-fuse cells outside the unique dominant wall: cells="
					+ std::to_string(collector_solid_count - 1)
					+ "; volume=" + std::to_string(discarded_cell_volume)
					+ "; dominantVolume=" + std::to_string(collector_solid_volume) + ".");
		}
		++metrics.validation_count;
		const TopAbs_Orientation collector_cell_orientation = collector_solid.Orientation();
		collector_solid.Orientation(TopAbs_FORWARD);
		collector_wall = collector_solid;
		if (!BRepCheck_Analyzer(collector_wall, true, true).IsValid())
		{
			ShapeFix_Shape wall_repair(collector_wall);
			wall_repair.SetPrecision(cell_fuzzy_tolerance);
			wall_repair.Perform();
			TopoDS_Shape repaired_wall = wall_repair.Shape();
			if (repaired_wall.IsNull()
				|| solid_count(repaired_wall) != 1
				|| !BRepCheck_Analyzer(repaired_wall, true, true).IsValid())
			{
				throw std::runtime_error(
					"The branch-only collector wall is not a valid B-rep before runner assembly.");
			}
			collector_wall = repaired_wall;
		}
		std::array<size_t, 4> collector_wall_face_orientations{};
		std::array<size_t, 4> collector_shell_face_orientations{};
		for (TopExp_Explorer face_explorer(collector_wall, TopAbs_FACE);
			face_explorer.More();
			face_explorer.Next())
		{
			const int orientation = static_cast<int>(face_explorer.Current().Orientation());
			if (orientation >= 0
				&& orientation < static_cast<int>(collector_wall_face_orientations.size()))
			{
				++collector_wall_face_orientations[static_cast<size_t>(orientation)];
			}
		}
		for (TopExp_Explorer shell_explorer(collector_wall, TopAbs_SHELL);
			shell_explorer.More();
			shell_explorer.Next())
		{
			for (TopoDS_Iterator face_iterator(shell_explorer.Current());
				face_iterator.More();
				face_iterator.Next())
			{
				if (face_iterator.Value().ShapeType() != TopAbs_FACE)
				{
					continue;
				}
				const int orientation = static_cast<int>(face_iterator.Value().Orientation());
				if (orientation >= 0
					&& orientation < static_cast<int>(collector_shell_face_orientations.size()))
				{
					++collector_shell_face_orientations[static_cast<size_t>(orientation)];
				}
			}
		}
		remap_sources_to_result_surfaces(collector_wall, replacement.sources);
		append_native_log(
			"collector",
			"Collector wall published from branch-only Boolean construction: outerInputs="
				+ std::to_string(outer_volumes.size())
				+ "; innerInputs=" + std::to_string(inner_volumes.size())
				+ "; fuzzyTolerance=" + std::to_string(cell_fuzzy_tolerance)
				+ "; cellOrientation="
				+ std::to_string(static_cast<int>(collector_cell_orientation))
				+ "; faceOrientations="
				+ std::to_string(collector_wall_face_orientations[0]) + "/"
				+ std::to_string(collector_wall_face_orientations[1]) + "/"
				+ std::to_string(collector_wall_face_orientations[2]) + "/"
				+ std::to_string(collector_wall_face_orientations[3])
				+ "; shellFaceOrientations="
				+ std::to_string(collector_shell_face_orientations[0]) + "/"
				+ std::to_string(collector_shell_face_orientations[1]) + "/"
				+ std::to_string(collector_shell_face_orientations[2]) + "/"
				+ std::to_string(collector_shell_face_orientations[3])
				+ "; outerFuses=1; gasFuses=1; outletCutLofts=2; wallCuts=1; interfaceBooleans=0.");
		collector_couplers.clear();
		}
		replacement.wall_shape = collector_wall;
		replacement.branch_gas_shape = collector_branch_gas;
		replacement.branch_gas_interface_shapes =
			collector_branch_gas_interfaces;
		replacement.wall_component_shapes = collector_wall_components;
		replacement.coupler_shapes = collector_couplers;
		replacement.collector_sources = replacement.sources;
		replacement.has_wall_cache = true;
		if (collector_wall_components.size()
			!= replacement.runner_ids.size())
		{
			throw std::runtime_error(
				"The collector wall component cache is incomplete.");
		}
		std::vector<const runner_record*> members;
		members.reserve(replacement.runner_ids.size());
		for (size_t index = 0; index < replacement.runner_ids.size(); ++index)
		{
			const std::string& runner_id = replacement.runner_ids[index];
			auto staged_runner = document->staged_runners.find(runner_id);
			auto runner = document->runners.find(runner_id);
			const runner_record* member = staged_runner != document->staged_runners.end()
				? &staged_runner->second
				: runner != document->runners.end() ? &runner->second : nullptr;
			if (member == nullptr || member->shape.IsNull()
				|| member->gas_shape.IsNull()
				|| member->gas_start_cap.IsNull()
				|| member->gas_end_cap.IsNull())
			{
				throw std::out_of_range("A collector member runner has no valid exact solid.");
			}
			for (const runner_source& source : member->sources)
			{
				replacement.sources.push_back(source);
			}
			members.push_back(member);
		}
		if (collector_branch_gas.IsNull()
			|| collector_branch_gas_interfaces.size() != members.size()
			|| std::any_of(
				collector_branch_gas_interfaces.begin(),
				collector_branch_gas_interfaces.end(),
				[](const TopoDS_Shape& interface_shape)
				{
					return interface_shape.IsNull();
				}))
		{
			throw std::runtime_error(
				"The collector build has no compatible branch gas domain or interface volumes.");
		}

		auto overlap_start = std::chrono::steady_clock::now();
		double gas_fuzzy_tolerance = std::max(
			Precision::Confusion() * 10.0,
			1.0e-4);
		double gas_fusion_tolerance = std::max(
			gas_fuzzy_tolerance,
			1.0e-2);
		bool every_interface_has_boolean_common = true;
		auto shape_volume = [](const TopoDS_Shape& shape)
		{
			double volume = 0;
			size_t volume_solid_count = 0;
			for (TopExp_Explorer explorer(shape, TopAbs_SOLID);
				explorer.More();
				explorer.Next())
			{
				GProp_GProps properties;
				BRepGProp::VolumeProperties(explorer.Current(), properties);
				volume += std::abs(properties.Mass());
				++volume_solid_count;
			}
			if (volume_solid_count == 0)
			{
				GProp_GProps properties;
				BRepGProp::VolumeProperties(shape, properties);
				volume = std::abs(properties.Mass());
			}
			return volume;
		};
		for (size_t index = 0; index < members.size(); ++index)
		{
			if (reuse_collector_wall && index < previous->second.overlaps.size()
				&& previous->second.overlaps[index].first == members[index]->gas_key)
			{
				const auto& certificate = previous->second.overlaps[index];
				replacement.overlaps.push_back(certificate);
				every_interface_has_boolean_common &= certificate.second;
				metrics.cache_flags |= FGCAD_CACHE_GAS_OVERLAP;
				continue;
			}
			NCollection_List<TopoDS_Shape> overlap_arguments;
			overlap_arguments.Append(collector_branch_gas_interfaces[index]);
			overlap_arguments.Append(members[index]->gas_shape);
			BOPAlgo_CellsBuilder overlap_cells;
			overlap_cells.SetArguments(overlap_arguments);
			overlap_cells.SetNonDestructive(true);
			overlap_cells.SetRunParallel(true);
			overlap_cells.SetUseOBB(use_obb);
			overlap_cells.SetFuzzyValue(gas_fuzzy_tolerance);
			overlap_cells.Perform();
			NCollection_List<TopoDS_Shape> overlap_take;
			NCollection_List<TopoDS_Shape> overlap_avoid;
			overlap_take.Append(collector_branch_gas_interfaces[index]);
			overlap_take.Append(members[index]->gas_shape);
			if (!overlap_cells.HasErrors())
			{
				overlap_cells.AddToResult(
					overlap_take,
					overlap_avoid,
					1,
					false);
				overlap_cells.RemoveInternalBoundaries();
			}
			++metrics.gas_overlap_count;
			double expected_area = 0;
			if (!members[index]->gas_end_cap.IsNull())
			{
				GProp_GProps cap_properties;
				BRepGProp::SurfaceProperties(
					members[index]->gas_end_cap,
					cap_properties);
				expected_area = std::abs(cap_properties.Mass());
			}
			double minimum_overlap_volume = std::max(
				Precision::Confusion(),
				expected_area * std::max(system->overlap_length, 1.0) * 1.0e-6);
			double common_volume = !overlap_cells.HasErrors()
				&& !overlap_cells.Shape().IsNull()
				? shape_volume(overlap_cells.Shape())
				: 0;
			replacement.overlaps.emplace_back(members[index]->gas_key, common_volume > minimum_overlap_volume);
			TopAbs_State branch_probe_state = TopAbs_UNKNOWN;
			TopAbs_State runner_probe_state = TopAbs_UNKNOWN;
			auto boundary_clearance = [&](const TopoDS_Shape& shape,
				const gp_Pnt& probe)
			{
				TopoDS_Vertex probe_vertex = BRepBuilderAPI_MakeVertex(probe).Vertex();
				double clearance = std::numeric_limits<double>::infinity();
				for (TopExp_Explorer face_explorer(shape, TopAbs_FACE);
					face_explorer.More();
					face_explorer.Next())
				{
					BRepExtrema_DistShapeShape distance(probe_vertex, face_explorer.Current());
					if (distance.IsDone() && distance.NbSolution() > 0)
					{
						clearance = std::min(clearance, distance.Value());
					}
				}
				return clearance;
			};
			if (common_volume <= minimum_overlap_volume)
			{
				every_interface_has_boolean_common = false;
				for (double fraction : { 0.25, 0.5, 0.75 })
				{
					gp_Pnt interface_probe = point(inlets[index].frame.origin).Translated(
						-gp_Vec(unit(inlets[index].frame.tangent))
							* ((system->compact_ring_radius > 0 ? std::min(system->overlap_length, 0.5) : system->overlap_length) * fraction));
					BRepClass3d_SolidClassifier branch_probe(
						TopoDS::Solid(collector_branch_gas_interfaces[index]));
					branch_probe.Perform(interface_probe, gas_fuzzy_tolerance);
					BRepClass3d_SolidClassifier runner_probe(
						TopoDS::Solid(members[index]->gas_shape));
					runner_probe.Perform(interface_probe, gas_fuzzy_tolerance);
					branch_probe_state = branch_probe.State();
					runner_probe_state = runner_probe.State();
					if (branch_probe_state != TopAbs_IN
						|| runner_probe_state != TopAbs_IN)
					{
						continue;
					}
					double clearance = std::min(
						boundary_clearance(
							collector_branch_gas_interfaces[index],
							interface_probe),
						boundary_clearance(
							members[index]->gas_shape,
							interface_probe));
					double certified_radius = clearance
						- gas_fuzzy_tolerance * 10.0;
					if (std::isfinite(certified_radius) && certified_radius > 0)
					{
						common_volume = std::max(
							common_volume,
							4.0 * pi * certified_radius * certified_radius
								* certified_radius / 3.0);
					}
				}
			}
			if (common_volume <= minimum_overlap_volume)
			{
				throw std::runtime_error(
					"Collector gas interface " + std::to_string(index + 1)
						+ " has no positive volumetric overlap with its member runner; volume="
						+ std::to_string(common_volume)
						+ "; minimum=" + std::to_string(minimum_overlap_volume)
						+ "; branchProbe=" + std::to_string(branch_probe_state)
						+ "; runnerProbe=" + std::to_string(runner_probe_state) + ".");
			}
		}
		metrics.overlap_us = elapsed_us(overlap_start);
		auto gas_fusion_start = std::chrono::steady_clock::now();
		if (every_interface_has_boolean_common)
		{
			gas_fusion_tolerance = 1.0e-1;
		}

		std::vector<TopoDS_Shape> gas_inputs;
		gas_inputs.reserve(members.size() + 1);
		gas_inputs.push_back(collector_branch_gas);
		for (const runner_record* member : members)
		{
			gas_inputs.push_back(member->gas_shape);
		}
		NCollection_List<TopoDS_Shape> gas_arguments;
		for (const TopoDS_Shape& input : gas_inputs)
		{
			gas_arguments.Append(input);
		}
		std::unique_ptr<BOPAlgo_CellsBuilder> gas_fuse;
		TopoDS_Solid complete_gas_solid;
		TopoDS_Shell complete_gas_shell;
		size_t complete_gas_shell_count = 0;
		bool complete_gas_shell_closed = false;
		std::ostringstream gas_fusion_failures;
		std::array<double, 2> gas_fusion_tolerances{
			gas_fusion_tolerance,
			1.0e-1
		};
		for (size_t attempt = 0; attempt < gas_fusion_tolerances.size(); ++attempt)
		{
			if (attempt > 0
				&& std::abs(gas_fusion_tolerances[attempt]
					- gas_fusion_tolerances[attempt - 1]) <= Precision::Confusion())
			{
				continue;
			}
			auto candidate = std::make_unique<BOPAlgo_CellsBuilder>();
			candidate->SetArguments(gas_arguments);
			candidate->SetNonDestructive(true);
			candidate->SetRunParallel(true);
			candidate->SetUseOBB(prune_assembly);
			candidate->SetFuzzyValue(gas_fusion_tolerances[attempt]);
			candidate->Perform();
			if (!candidate->HasErrors())
			{
				candidate->AddAllToResult(1, false);
				candidate->RemoveInternalBoundaries();
			}
			if (candidate->HasErrors() || candidate->Shape().IsNull())
			{
				gas_fusion_failures << " attempt" << attempt + 1 << "[boolean]";
				continue;
			}
			size_t result_solid_count = 0;
			complete_gas_solid.Nullify();
			for (TopExp_Explorer explorer(candidate->Shape(), TopAbs_SOLID);
				explorer.More(); explorer.Next())
			{
				complete_gas_solid = TopoDS::Solid(explorer.Current());
				++result_solid_count;
			}
			complete_gas_shell.Nullify();
			complete_gas_shell_count = 0;
			for (TopExp_Explorer explorer(complete_gas_solid, TopAbs_SHELL);
				explorer.More(); explorer.Next())
			{
				complete_gas_shell = TopoDS::Shell(explorer.Current());
				++complete_gas_shell_count;
			}
			complete_gas_shell_closed = result_solid_count == 1
				&& complete_gas_shell_count == 1
				&& !complete_gas_shell.IsNull()
				&& BRep_Tool::IsClosed(complete_gas_shell);
			if (complete_gas_shell_closed)
			{
				gas_fuse = std::move(candidate);
				break;
			}
			struct gas_boundary_face_occurrence
			{
				TopoDS_Face face;
				size_t forward_count{};
				size_t reversed_count{};
			};
			std::vector<TopoDS_Solid> gas_cells;
			std::vector<gas_boundary_face_occurrence> gas_faces;
			NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> gas_indices;
			for (TopExp_Explorer explorer(candidate->GetAllParts(), TopAbs_SOLID);
				explorer.More(); explorer.Next())
			{
				TopoDS_Solid cell_candidate = TopoDS::Solid(explorer.Current());
				if (std::none_of(gas_cells.begin(), gas_cells.end(),
					[&](const TopoDS_Solid& cell)
					{
						return cell.IsSame(cell_candidate);
					}))
				{
					gas_cells.push_back(cell_candidate);
				}
			}
			for (TopoDS_Solid cell : gas_cells)
			{
				BRepLib::OrientClosedSolid(cell);
				for (TopExp_Explorer explorer(cell, TopAbs_FACE);
					explorer.More(); explorer.Next())
				{
					TopoDS_Face face = TopoDS::Face(explorer.Current());
					auto index = static_cast<size_t>(gas_indices.Add(face) - 1);
					if (index == gas_faces.size()) gas_faces.push_back({face, 0, 0});
					auto* occurrence = &gas_faces[index];
					if (face.Orientation() == TopAbs_FORWARD)
					{
						++occurrence->forward_count;
					}
					else if (face.Orientation() == TopAbs_REVERSED)
					{
						++occurrence->reversed_count;
					}
				}
			}
			auto gas_sewing_start = std::chrono::steady_clock::now();
			BRepBuilderAPI_Sewing gas_sewing(
				gas_fusion_tolerances[attempt],
				true,
				true,
				true,
				false);
			for (const gas_boundary_face_occurrence& occurrence : gas_faces)
			{
				if (occurrence.forward_count == occurrence.reversed_count)
				{
					continue;
				}
				TopoDS_Face face = occurrence.face;
				face.Orientation(
					occurrence.forward_count > occurrence.reversed_count
						? TopAbs_FORWARD
						: TopAbs_REVERSED);
				gas_sewing.Add(face);
			}
			gas_sewing.Perform();
			metrics.sewing_microseconds += static_cast<uint64_t>(
				std::chrono::duration_cast<std::chrono::microseconds>(
					std::chrono::steady_clock::now() - gas_sewing_start).count());
			++metrics.sew_count;
			complete_gas_shell.Nullify();
			complete_gas_shell_count = 0;
			for (TopExp_Explorer explorer(gas_sewing.SewedShape(), TopAbs_SHELL);
				explorer.More(); explorer.Next())
			{
				complete_gas_shell = TopoDS::Shell(explorer.Current());
				++complete_gas_shell_count;
			}
			complete_gas_shell_closed = complete_gas_shell_count == 1
				&& !complete_gas_shell.IsNull()
				&& BRep_Tool::IsClosed(complete_gas_shell);
			if (!complete_gas_shell_closed)
			{
				gas_fusion_failures << " attempt" << attempt + 1
					<< "[cells=" << gas_cells.size()
					<< ",shells=" << complete_gas_shell_count << "]";
				continue;
			}
			BRepBuilderAPI_MakeSolid complete_gas_builder(complete_gas_shell);
			if (!complete_gas_builder.IsDone())
			{
				throw std::runtime_error(
					"The healed collector gas shell could not be converted into a solid.");
			}
			complete_gas_solid = complete_gas_builder.Solid();
			gas_fuse = std::move(candidate);
			break;
		}
		++metrics.gas_fusion_count;
		if (!gas_fuse || !complete_gas_shell_closed)
		{
			throw std::runtime_error(
				"The collector and member gas domains could not produce one closed fused solid;"
					+ gas_fusion_failures.str() + ".");
		}
		metrics.gas_fusion_us = elapsed_us(gas_fusion_start);
		auto gas_validation_start = std::chrono::steady_clock::now();
		if (!BRepLib::OrientClosedSolid(complete_gas_solid))
		{
			throw std::runtime_error(
				"The complete collector gas path is not one orientable solid.");
		}
		BRepClass3d_SolidClassifier complete_gas_classifier(complete_gas_solid);
		complete_gas_classifier.PerformInfinitePoint(gas_fuzzy_tolerance);
		++metrics.classification_count;
		if (complete_gas_classifier.State() == TopAbs_IN)
		{
			complete_gas_solid.Reverse();
			complete_gas_classifier.Load(complete_gas_solid);
			complete_gas_classifier.PerformInfinitePoint(gas_fuzzy_tolerance);
			++metrics.classification_count;
		}
		double complete_gas_volume = shape_volume(complete_gas_solid);
		bool complete_gas_valid = BRepCheck_Analyzer(
			complete_gas_solid,
			true,
			true).IsValid();
		if (complete_gas_shell_count != 1
			|| !complete_gas_shell_closed
			|| complete_gas_classifier.State() != TopAbs_OUT
			|| !(complete_gas_volume > Precision::Confusion())
			|| !complete_gas_valid)
		{
			throw std::runtime_error(
				"The complete collector gas path failed closed-solid validation; shells="
					+ std::to_string(complete_gas_shell_count)
					+ "; closed=" + std::to_string(complete_gas_shell_closed)
					+ "; infinite=" + std::to_string(complete_gas_classifier.State())
					+ "; volume=" + std::to_string(complete_gas_volume)
					+ "; valid=" + std::to_string(complete_gas_valid) + ".");
		}

		NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> complete_faces;
		TopExp::MapShapes(complete_gas_solid, TopAbs_FACE, complete_faces);
		auto face_on_port_plane = [&](const TopoDS_Face& face,
			const fgcad_frame& frame)
		{
			gp_Pnt origin = point(frame.origin);
			gp_Vec normal(unit(frame.tangent));
			bool sampled = false;
			for (TopExp_Explorer explorer(face, TopAbs_VERTEX);
				explorer.More(); explorer.Next())
			{
				sampled = true;
				gp_Pnt vertex = BRep_Tool::Pnt(TopoDS::Vertex(explorer.Current()));
				if (std::abs(gp_Vec(origin, vertex).Dot(normal))
					> gas_fuzzy_tolerance * 10.0)
				{
					return false;
				}
			}
			return sampled;
		};
		auto append_unique_face = [](std::vector<TopoDS_Face>& values,
			const TopoDS_Face& face)
		{
			if (std::none_of(values.begin(), values.end(), [&](const TopoDS_Face& item)
				{
					return item.IsSame(face);
				}))
			{
				values.push_back(face);
			}
		};
		auto history_faces = [&](const std::vector<TopoDS_Face>& sources,
			const fgcad_frame& frame)
		{
			std::vector<TopoDS_Face> result;
			for (const TopoDS_Face& source : sources)
			{
				if (complete_faces.Contains(source)
					&& face_on_port_plane(source, frame))
				{
					append_unique_face(result, source);
				}
				for (const TopoDS_Shape& modified : gas_fuse->Modified(source))
				{
					for (TopExp_Explorer explorer(modified, TopAbs_FACE);
						explorer.More(); explorer.Next())
					{
						TopoDS_Face face = TopoDS::Face(explorer.Current());
						if (complete_faces.Contains(face)
							&& face_on_port_plane(face, frame))
						{
							append_unique_face(result, face);
						}
					}
				}
				for (const TopoDS_Shape& generated : gas_fuse->Generated(source))
				{
					for (TopExp_Explorer explorer(generated, TopAbs_FACE);
						explorer.More(); explorer.Next())
					{
						TopoDS_Face face = TopoDS::Face(explorer.Current());
						if (complete_faces.Contains(face)
							&& face_on_port_plane(face, frame))
						{
							append_unique_face(result, face);
						}
					}
				}
			}
			return result;
		};
		auto faces_share_edge = [](const TopoDS_Face& left, const TopoDS_Face& right)
		{
			NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> edges;
			TopExp::MapShapes(left, TopAbs_EDGE, edges);
			for (TopExp_Explorer other(right, TopAbs_EDGE); other.More(); other.Next())
				if (edges.Contains(other.Current())) return true;
			return false;
		};
		auto validate_opening = [&](const std::vector<TopoDS_Face>& sources,
			const fgcad_frame& frame,
			double expected_area,
			const std::string& description)
		{
			std::vector<TopoDS_Face> faces = history_faces(sources, frame);
			if (faces.empty())
			{
				throw std::runtime_error(description
					+ " has no surviving external gas-opening faces.");
			}
			std::vector<bool> visited(faces.size());
			size_t connected_regions = 0;
			for (size_t start = 0; start < faces.size(); ++start)
			{
				if (visited[start]) continue;
				++connected_regions;
				std::vector<size_t> pending{ start };
				visited[start] = true;
				while (!pending.empty())
				{
					size_t current = pending.back();
					pending.pop_back();
					for (size_t candidate = 0; candidate < faces.size(); ++candidate)
					{
						if (!visited[candidate]
							&& faces_share_edge(faces[current], faces[candidate]))
						{
							visited[candidate] = true;
							pending.push_back(candidate);
						}
					}
				}
			}
			double actual_area = 0;
			for (const TopoDS_Face& face : faces)
			{
				GProp_GProps properties;
				BRepGProp::SurfaceProperties(face, properties);
				actual_area += std::abs(properties.Mass());
			}
			double area_tolerance = std::max(
				Precision::Confusion(),
				expected_area * 1.0e-5);
			if (connected_regions != 1
				|| std::abs(actual_area - expected_area) > area_tolerance)
			{
				throw std::runtime_error(description
					+ " is not one connected region with the expected profile area; regions="
					+ std::to_string(connected_regions)
					+ "; expectedArea=" + std::to_string(expected_area)
					+ "; actualArea=" + std::to_string(actual_area) + ".");
			}
			return faces;
		};

		replacement.gas_entrance_faces.clear();
		replacement.gas_entrance_face_groups.clear();
		replacement.gas_entrance_group_runner_ids.clear();
		for (size_t index = 0; index < members.size(); ++index)
		{
			GProp_GProps source_properties;
			BRepGProp::SurfaceProperties(
				members[index]->gas_start_cap,
				source_properties);
			std::vector<TopoDS_Face> faces = validate_opening(
				{ members[index]->gas_start_cap },
				members[index]->gas_start_frame,
				std::abs(source_properties.Mass()),
				"Collector member gas entrance " + std::to_string(index + 1));
			replacement.gas_entrance_face_groups.push_back(faces);
			replacement.gas_entrance_group_runner_ids.push_back(replacement.runner_ids[index]);
			for (const TopoDS_Face& face : faces)
			{
				append_unique_face(replacement.gas_entrance_faces, face);
			}
			std::vector<TopoDS_Face> internal_faces = history_faces(
				{ members[index]->gas_end_cap },
				inlets[index].frame);
			if (!internal_faces.empty())
			{
				throw std::runtime_error(
					"A collector gas interface retained an internal runner cap.");
			}
		}
		std::vector<TopoDS_Face> outlet_sources;
		for (const TopoDS_Face& face : shape_faces(collector_branch_gas))
		{
			if (face_on_port_plane(face, gas_exit))
			{
				outlet_sources.push_back(face);
			}
		}
		double outlet_inner_radius = radii(system->outlet_profile).second;
		replacement.gas_outlet_faces = validate_opening(
			outlet_sources,
			gas_exit,
			pi * outlet_inner_radius * outlet_inner_radius,
			"Collector gas outlet");
		replacement.gas_shape = complete_gas_solid;
		++metrics.validation_count;

		metrics.gas_validation_us = elapsed_us(gas_validation_start);
		auto metal_start = std::chrono::steady_clock::now();
		std::vector<TopoDS_Shape> direct_system_components{ collector_wall };
		for (const runner_record* member : members)
		{
			direct_system_components.push_back(member->shape);
		}
		// The metal stops at each inlet plane. Only the gas domains intentionally
		// overlap. Sew only complete matching planar annuli, never gas faces.
		const double interface_tolerance = std::max(Precision::Confusion() * 10.0, 1.0e-4);
		auto sew_metal = [&]() -> TopoDS_Shape
		{
			if (!all_profiles_are_circular) return {};
			BRepBuilderAPI_Sewing sewing(interface_tolerance, true, true, true, false);
			std::vector<bool> matched(inlet_count);
			for (const auto& face : shape_faces(collector_wall))
			{
				bool cap = false;
				if (BRepAdaptor_Surface(face).GetType() == GeomAbs_Plane)
				{
					for (size_t i = 0; i < inlet_count; ++i)
					{
						if (!face_on_port_plane(face, inlets[i].frame)) continue;
						GProp_GProps properties;
						BRepGProp::SurfaceProperties(face, properties);
						if (properties.CentreOfMass().Distance(point(inlets[i].frame.origin)) > interface_tolerance)
							continue;
						GProp_GProps other;
						BRepGProp::SurfaceProperties(members[i]->end_cap, other);
						if (matched[i] || std::abs(properties.Mass() - other.Mass()) > interface_tolerance
							|| properties.CentreOfMass().Distance(other.CentreOfMass()) > interface_tolerance)
							return {};
						cap = matched[i] = true;
						break;
					}
				}
				if (!cap) sewing.Add(face);
			}
			for (size_t i = 0; i < members.size(); ++i)
			{
				if (!matched[i]) return {};
				bool removed = false;
				for (const auto& face : shape_faces(members[i]->shape))
				{
					if (face.IsSame(members[i]->end_cap)) removed = true;
					else sewing.Add(face);
				}
				if (!removed) return {};
			}
			sewing.Perform();
			const auto& shape = sewing.SewedShape();
			if (sewing.NbFreeEdges() || sewing.NbMultipleEdges() || shape.IsNull()
				|| shape.ShapeType() != TopAbs_SHELL || !BRep_Tool::IsClosed(shape)) return {};
			TopoDS_Solid solid = BRepBuilderAPI_MakeSolid(TopoDS::Shell(shape)).Solid();
			if (!BRepLib::OrientClosedSolid(solid)) return {};
			return solid;
		};
		TopoDS_Shape direct_system_fuse;
		if (sew_interfaces)
		{
			try { direct_system_fuse = sew_metal(); }
			catch (const Standard_Failure&) { direct_system_fuse.Nullify(); }
			if (direct_system_fuse.IsNull())
			{
				++metrics.fallback_count;
				append_native_log("assembly", "Interface mismatch. Retrying with Boolean fusion.");
			}
			else ++metrics.sew_count;
		}
		if (direct_system_fuse.IsNull())
		{
			direct_system_fuse = fuse_all(direct_system_components, true, interface_tolerance, true);
			++metrics.final_boolean_count;
		}
		metrics.metal_fusion_us = elapsed_us(metal_start);
		if (std::any_of(
			document->staged_runners.begin(),
			document->staged_runners.end(),
			[&](const auto& staged)
			{
				return std::find(
					replacement.runner_ids.begin(),
					replacement.runner_ids.end(),
					staged.first) == replacement.runner_ids.end();
			}))
		{
			throw std::runtime_error(
				"The staged generation contains runners outside this collector system.");
		}
		auto final_validation_start = std::chrono::steady_clock::now();
		TopoDS_Shape fused = direct_system_fuse;
		double measured_gap = 0;
		double selected_tolerance = std::max(
			Precision::Confusion() * 10.0,
			1.0e-4);
		metrics.measured_gap = measured_gap;
		metrics.selected_tolerance = selected_tolerance;
		size_t published_shell_count = 0;
		bool published_shell_closed = false;
		for (TopExp_Explorer shell_explorer(fused, TopAbs_SHELL);
			shell_explorer.More();
			shell_explorer.Next())
		{
			published_shell_closed = BRep_Tool::IsClosed(
				TopoDS::Shell(shell_explorer.Current()));
			++published_shell_count;
		}
		if (solid_count(fused) != 1
			|| published_shell_count != 1
			|| !published_shell_closed
			|| !BRepCheck_Analyzer(fused, true, true).IsValid())
		{
			throw std::runtime_error(
				"The Boolean-fused runner/collector system is not exactly one valid connected closed-shell solid.");
		}
		metrics.validation_microseconds += static_cast<uint64_t>(
			std::chrono::duration_cast<std::chrono::microseconds>(
				std::chrono::steady_clock::now() - final_validation_start).count());
		++metrics.validation_count;
		auto provenance_start = std::chrono::steady_clock::now();
		remap_sources_to_result_surfaces(fused, replacement.sources);
		std::vector<TopoDS_Face> published_faces = shape_faces(fused);
		std::vector<gp_Pnt> published_face_centers;
		published_face_centers.reserve(published_faces.size());
		for (const TopoDS_Face& face : published_faces)
		{
			published_face_centers.push_back(face_representative_point(face));
		}
		append_native_log(
			"collector",
			"Collector/member assembly: runners="
				+ std::to_string(members.size())
				+ "; finalBooleans=" + std::to_string(metrics.final_boolean_count));
		// The plane limits the collector itself. A return bend can legitimately
		// cross the same infinite plane well outside the outlet footprint.
		const gp_Pnt outlet_tip = point(gas_exit.origin);
		const gp_Vec outlet_axis(unit(gas_exit.tangent));
		const double outlet_radius = flanged ? system->flange_diameter / 2 : radii(system->outlet_profile).first;
		const double outlet_limit = outlet_radius + selected_tolerance;
		auto within_outlet = [&](const gp_Vec& offset)
		{
			return offset.Crossed(outlet_axis).SquareMagnitude() <= outlet_limit * outlet_limit;
		};
		auto check_outlet_extent = [&](const TopoDS_Shape& shape, bool include_remote_vertices)
		{
			double maximum = -std::numeric_limits<double>::infinity();
			for (TopExp_Explorer explorer(shape, TopAbs_VERTEX); explorer.More(); explorer.Next())
			{
				const gp_Vec offset(outlet_tip, BRep_Tool::Pnt(TopoDS::Vertex(explorer.Current())));
				if (include_remote_vertices || within_outlet(offset))
					maximum = std::max(maximum, offset.Dot(outlet_axis));
			}
			if (maximum > selected_tolerance)
				throw std::runtime_error(std::string(include_remote_vertices
					? "The collector extends beyond its outlet by "
					: "A runner obstructs the outlet. Move the runner clear of the outlet. Overrun: ")
					+ std::to_string(maximum) + " mm.");
		};
		auto clearance_start = std::chrono::steady_clock::now();
		check_outlet_extent(collector_wall, true);
		check_outlet_extent(fused, false);
		// A curved face can enter the outlet footprint without any vertex inside.
		// Reject disjoint bounding boxes before invoking an exact intersection.
		gp_Trsf to_outlet;
		to_outlet.SetTransformation(gp_Ax3(outlet_tip, unit(gas_exit.tangent)));
		for (const auto* member : members)
		{
			Bnd_Box box;
			auto local = member->shape.Moved(TopLoc_Location(to_outlet));
			BRepBndLib::Add(local, box, false);
			auto possible = [&]()
			{
				auto low = box.CornerMin(), high = box.CornerMax();
				return high.Z() > selected_tolerance && low.X() <= outlet_limit && high.X() >= -outlet_limit
					&& low.Y() <= outlet_limit && high.Y() >= -outlet_limit;
			};
			if (!possible()) continue;
			box.SetVoid();
			BRepBndLib::AddOptimal(local, box, false, false);
			if (!possible()) continue;
			auto obstruction = BRepPrimAPI_MakeCylinder(
				gp_Ax2(gp_Pnt(0, 0, selected_tolerance), gp_Dir(0, 0, 1)),
				outlet_radius, box.CornerMax().Z() + 1).Shape();
			BRepAlgoAPI_Common common;
			NCollection_List<TopoDS_Shape> objects, tools;
			objects.Append(local);
			tools.Append(obstruction);
			common.SetArguments(objects);
			common.SetTools(tools);
			common.SetNonDestructive(true);
			common.SetUseOBB(true);
			common.SetRunParallel(true);
			common.Build();
			if (!common.IsDone() || common.HasErrors())
				throw std::runtime_error("Unable to verify runner clearance at the collector outlet.");
			if (solid_count(common.Shape()) != 0)
				throw std::runtime_error("A runner obstructs the outlet. Move the runner clear of the outlet.");
		}
		metrics.clearance_us = elapsed_us(clearance_start);
		runner_source* published_outlet = nullptr;
		for (runner_source& source : replacement.sources)
		{
			if (source.kind == FGCAD_SOURCE_COLLECTOR_OUTLET
				&& source.owner_id == system_id)
			{
				published_outlet = &source;
				published_outlet->faces.clear();
				break;
			}
		}
		if (published_outlet == nullptr)
		{
			runner_source source;
			source.id = "outlet";
			source.kind = FGCAD_SOURCE_COLLECTOR_OUTLET;
			source.owner_id = system_id;
			source.feature.entry_frame = system->outlet_frame;
			source.feature.exit_frame = system->outlet_frame;
			replacement.sources.push_back(std::move(source));
			published_outlet = &replacement.sources.back();
		}
		gp_Pnt published_outlet_origin = point(system->outlet_frame.origin);
		gp_Dir published_outlet_tangent = unit(system->outlet_frame.tangent);
		double nearest_outlet_face_distance =
			std::numeric_limits<double>::infinity();
		for (size_t face_index = 0;
			face_index < published_faces.size();
			++face_index)
		{
			gp_Vec from_outlet(
				published_outlet_origin,
				published_face_centers[face_index]);
			double outlet_distance = std::abs(
				from_outlet.Dot(gp_Vec(published_outlet_tangent)));
			nearest_outlet_face_distance = std::min(
				nearest_outlet_face_distance,
				outlet_distance);
			if (within_outlet(from_outlet)
				&& (face_on_port_plane(published_faces[face_index], system->outlet_frame)
					|| (flanged && face_on_port_plane(published_faces[face_index], gas_exit))))
			{
				published_outlet->faces.push_back(published_faces[face_index]);
			}
		}
		if (published_outlet->faces.empty())
		{
			throw std::runtime_error(
				"The published collector has no identifiable shared outlet opening "
				"(nearest face center "
				+ std::to_string(nearest_outlet_face_distance)
				+ " mm from the outlet plane).");
		}
		for (runner_source& source : replacement.sources)
		{
			if (source.kind != FGCAD_SOURCE_COLLECTOR_INLET
				|| source.owner_id != system_id)
			{
				continue;
			}
			bool has_published_face = std::any_of(
				source.faces.begin(),
				source.faces.end(),
				[&](const TopoDS_Face& source_face)
				{
					return std::any_of(
						published_faces.begin(),
						published_faces.end(),
						[&](const TopoDS_Face& candidate)
						{
							return candidate.IsSame(source_face);
						});
				});
			if (has_published_face)
			{
				continue;
			}

			gp_Pnt p0 = point(source.feature.entry_frame.origin);
			gp_Pnt p1 = point(source.feature.control1);
			gp_Pnt p2 = point(source.feature.control2);
			gp_Pnt p3 = point(source.feature.exit_frame.origin);
			gp_Pnt branch_midpoint(
				(p0.X() + 3.0 * p1.X() + 3.0 * p2.X() + p3.X()) / 8.0,
				(p0.Y() + 3.0 * p1.Y() + 3.0 * p2.Y() + p3.Y()) / 8.0,
				(p0.Z() + 3.0 * p1.Z() + 3.0 * p2.Z() + p3.Z()) / 8.0);
			double nearest_distance = std::numeric_limits<double>::infinity();
			const TopoDS_Face* nearest_face = nullptr;
			for (size_t face_index = 0;
				face_index < published_faces.size();
				++face_index)
			{
				double distance = branch_midpoint.Distance(
					published_face_centers[face_index]);
				if (distance < nearest_distance)
				{
					nearest_distance = distance;
					nearest_face = &published_faces[face_index];
				}
			}
			if (nearest_face != nullptr)
			{
				source.faces.clear();
				source.faces.push_back(*nearest_face);
				append_native_log(
					"collector",
					"Recovered inlet provenance near its branch midpoint: inlet="
						+ source.id
						+ "; distance="
						+ std::to_string(nearest_distance));
			}
		}
		metrics.provenance_us = elapsed_us(provenance_start) - metrics.clearance_us;
		append_native_log("assembly-perf", "overlapUs=" + std::to_string(metrics.overlap_us)
			+ "; gasFusionUs=" + std::to_string(metrics.gas_fusion_us)
			+ "; gasValidationUs=" + std::to_string(metrics.gas_validation_us)
			+ "; metalFusionUs=" + std::to_string(metrics.metal_fusion_us)
			+ "; validationUs=" + std::to_string(metrics.validation_microseconds)
			+ "; clearanceUs=" + std::to_string(metrics.clearance_us)
			+ "; provenanceUs=" + std::to_string(metrics.provenance_us));
		replacement.shape = fused;
		metrics.total_microseconds = static_cast<uint64_t>(
			std::chrono::duration_cast<std::chrono::microseconds>(
				std::chrono::steady_clock::now() - build_start).count());
		capture_topology_metrics(replacement.shape, metrics);
		publish_staged_runners();
		document->build_metrics[system_id] = metrics;
		document->collectors[system_id] = std::move(replacement);
		append_native_log(
			"collector",
			"Build published successfully: id="
				+ system_id
				+ "; revision="
				+ std::to_string(system->generation_revision));
		return FGCAD_STATUS_OK;
	});
}

fgcad_status fgcad_document_begin_collector_system_build(
	fgcad_document* document,
	const char* system_id,
	uint64_t generation_revision
)
{
	return guarded([&]()
	{
		if (document == nullptr) throw std::invalid_argument("The document cannot be null.");
		std::string id = require_text(system_id, "system_id");
		if (!document->staged_collector_id.empty()
			|| !document->staged_runner_id.empty())
		{
			throw std::invalid_argument("Another collector-system build is already staged.");
		}
		document->staged_collector_id = std::move(id);
		document->staged_generation_revision = generation_revision;
		document->staged_runners.clear();
		document->staged_previous_collector = collector_record{};
		document->staged_previous_collector_exists = false;
		document->staged_collector_published = false;
		document->staged_previous_member_runners.clear();
		document->staged_missing_member_runners.clear();
		auto previous = document->collectors.find(document->staged_collector_id);
		if (previous != document->collectors.end())
		{
			document->staged_previous_collector = previous->second;
			document->staged_previous_collector_exists = true;
		}
		return FGCAD_STATUS_OK;
	});
}

fgcad_status fgcad_document_commit_collector_system_build(
	fgcad_document* document,
	const char* system_id,
	uint64_t generation_revision)
{
	return guarded([&]()
	{
		if (document == nullptr) throw std::invalid_argument("The document cannot be null.");
		std::string id = require_text(system_id, "system_id");
		if (document->staged_collector_id != id
			|| document->staged_generation_revision != generation_revision
			|| !document->staged_collector_published)
		{
			throw std::invalid_argument(
				"The collector publication commit does not match a completed active generation.");
		}
		for (const auto& runner_id : document->collectors.at(id).runner_ids)
			document->runner_build_cache[runner_id] = document->runners.at(runner_id);
		document->staged_runners.clear();
		document->staged_collector_id.clear();
		document->staged_generation_revision = 0;
		document->staged_previous_collector = collector_record{};
		document->staged_previous_collector_exists = false;
		document->staged_collector_published = false;
		document->staged_previous_member_runners.clear();
		document->staged_missing_member_runners.clear();
		return FGCAD_STATUS_OK;
	});
}

fgcad_status fgcad_document_abort_collector_system_build(
	fgcad_document* document,
	const char* system_id,
	uint64_t generation_revision
)
{
	return guarded([&]()
	{
		if (document == nullptr) throw std::invalid_argument("The document cannot be null.");
		std::string id = require_text(system_id, "system_id");
		if (!document->staged_collector_id.empty()
			&& (document->staged_collector_id != id
				|| document->staged_generation_revision != generation_revision))
		{
			throw std::invalid_argument(
				"The collector staging abort does not match the active generation.");
		}
		if (document->staged_collector_id == id
			&& document->staged_collector_published)
		{
			if (document->staged_previous_collector_exists)
			{
				document->collectors[id] = document->staged_previous_collector;
			}
			else
			{
				document->collectors.erase(id);
			}
			for (const auto& previous : document->staged_previous_member_runners)
			{
				document->runners[previous.first] = previous.second;
			}
			for (const std::string& missing : document->staged_missing_member_runners)
			{
				document->runners.erase(missing);
			}
		}
		document->staged_runners.clear();
		document->staged_collector_id.clear();
		document->staged_generation_revision = 0;
		document->staged_previous_collector = collector_record{};
		document->staged_previous_collector_exists = false;
		document->staged_collector_published = false;
		document->staged_previous_member_runners.clear();
		document->staged_missing_member_runners.clear();
		return FGCAD_STATUS_OK;
	});
}

fgcad_status fgcad_document_remove_collector_system(
	fgcad_document* document,
	const char* system_id
)
{
	return guarded([&]()
	{
		if (document == nullptr) throw std::invalid_argument("The document cannot be null.");
		std::string id = require_text(system_id, "system_id");
		if (document->staged_collector_id == id)
		{
			document->staged_runners.clear();
			document->staged_collector_id.clear();
			document->staged_generation_revision = 0;
			document->staged_previous_collector = collector_record{};
			document->staged_previous_collector_exists = false;
			document->staged_collector_published = false;
			document->staged_previous_member_runners.clear();
			document->staged_missing_member_runners.clear();
		}
		document->collectors.erase(id);
		return FGCAD_STATUS_OK;
	});
}

fgcad_status fgcad_document_rename_collector_system(
	fgcad_document* document,
	const char* system_id,
	const char* name
)
{
	return guarded([&]()
	{
		if (document == nullptr) throw std::invalid_argument("The document cannot be null.");
		auto found = document->collectors.find(require_text(system_id, "system_id"));
		if (found != document->collectors.end())
		{
			found->second.name = require_text(name, "name");
		}
		return FGCAD_STATUS_OK;
	});
}
