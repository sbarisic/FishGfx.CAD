// Versioned C ABI entry point for structured build diagnostics.

fgcad_status fgcad_document_get_build_metrics(
	fgcad_document* document,
	const char* owner_id,
	fgcad_build_metrics* metrics)
{
	return not_found_guarded([&]()
	{
		if (document == nullptr || metrics == nullptr)
		{
			throw std::invalid_argument("Build metrics arguments cannot be null.");
		}

		auto found = document->build_metrics.find(require_text(owner_id, "owner_id"));
		if (found == document->build_metrics.end())
		{
			throw std::out_of_range("No build metrics are available for the requested owner.");
		}
		*metrics = found->second;
		return FGCAD_STATUS_OK;
	});
}

fgcad_status fgcad_document_measure_geometry(
	fgcad_document* document, const char* owner_id, fgcad_geometry_measurement* result)
{
	return not_found_guarded([&]()
	{
		if (!document || !result) throw std::invalid_argument("Document and measurement are required.");
		const auto id = require_text(owner_id, "owner_id");
		auto measure = [&](const TopoDS_Shape& metal, const TopoDS_Shape& gas)
		{
			if (metal.IsNull() || gas.IsNull()) throw std::invalid_argument("Missing exact geometry.");
			GProp_GProps mv, ma, gv, ga;
			BRepGProp::VolumeProperties(metal, mv);
			BRepGProp::SurfaceProperties(metal, ma);
			BRepGProp::VolumeProperties(gas, gv);
			BRepGProp::SurfaceProperties(gas, ga);
			Bnd_Box box;
			BRepBndLib::AddOptimal(metal, box, false, false);
			*result = { mv.Mass(), ma.Mass(), gv.Mass(), ga.Mass(),
				point(box.CornerMin()), point(box.CornerMax()) };
		};
		if (auto it = document->collectors.find(id); it != document->collectors.end())
			measure(it->second.shape, it->second.gas_shape);
		else
		{
			const auto& runner = document->runners.at(id);
			measure(runner.shape, runner.gas_shape);
		}
		return FGCAD_STATUS_OK;
	});
}

// Positive common material volume excludes intended face-to-face contacts.
// A reloaded XCAF assembly may have no independent collector wall until rebuilt.
fgcad_status fgcad_document_common_volume(fgcad_document* document, const char* first,
	const char* second, double* volume)
{
	return guarded([&]()
	{
		if (!document || !volume || !document->staged_collector_id.empty() || !document->staged_runner_id.empty())
			throw std::invalid_argument("Check interference on committed solids.");
		auto shape = [&](const char* input) -> TopoDS_Shape
		{
			auto id = require_text(input, "shape id");
			if (auto part = document->parts.find(id); part != document->parts.end())
				return part->second.shape.Moved(TopLoc_Location(part->second.placement));
			if (auto runner = document->runners.find(id); runner != document->runners.end())
				return runner->second.shape;
			if (auto system = document->collectors.find(id); system != document->collectors.end()
				&& !system->second.wall_shape.IsNull()) return system->second.wall_shape;
			throw std::invalid_argument("Separate solid unavailable. Rebuild the project before checking.");
		};
		auto a = shape(first), b = shape(second);
		Bnd_Box left, right;
		BRepBndLib::Add(a, left, false);
		BRepBndLib::Add(b, right, false);
		*volume = 0;
		if (left.IsOut(right)) return FGCAD_STATUS_OK;
		NCollection_List<TopoDS_Shape> objects, tools;
		objects.Append(a);
		tools.Append(b);
		BRepAlgoAPI_Common common;
		common.SetArguments(objects);
		common.SetTools(tools);
		common.SetNonDestructive(true);
		common.SetRunParallel(true);
		common.SetUseOBB(true);
		common.Build();
		if (!common.IsDone() || common.HasErrors()) throw std::runtime_error("Interference check failed.");
		for (TopExp_Explorer solid(common.Shape(), TopAbs_SOLID); solid.More(); solid.Next())
		{
			GProp_GProps properties;
			BRepGProp::VolumeProperties(solid.Current(), properties);
			*volume += std::abs(properties.Mass());
		}
		return FGCAD_STATUS_OK;
	});
}
