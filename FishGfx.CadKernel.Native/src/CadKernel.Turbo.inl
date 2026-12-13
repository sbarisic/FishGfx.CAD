// Build the packaging assembly in a separate XCAF document. Never add proxy
// solids to the production part set or the native exact-geometry cache.
fgcad_status fgcad_document_export_turbo_fit(fgcad_document* document, uint64_t generation,
	const fgcad_turbo_placement* placements, int32_t count, const char* assets_utf8, const char* path_utf8)
{
	return guarded([&]()
	{
		if (!document || !placements || count < 1 || !document->staged_runner_id.empty()
			|| !document->staged_collector_id.empty() || document->collectors.empty())
			throw std::invalid_argument("Finish the G25 collector before exporting a fit study.");
		if (generation && (generation != document->finish.metrics.generation ||
			!flange_finish::current(*document, flange_finish::inputs(*document))))
			throw std::invalid_argument("Rebuild and review the filleted manifold.");
		std::lock_guard<std::recursive_mutex> lock(xcaf_mutex);
		auto owner = generation ? std::make_shared<xcaf_document_owner>() :
			make_xcaf_document(document->parts, document->runners, document->selectors, document->collectors, false);
		if (generation)
			XCAFApp_Application::GetApplication()->NewDocument("BinXCAF", owner->document);
		auto shapes = XCAFDoc_DocumentTool::ShapeTool(owner->document->Main());
		auto assembly = [&](const std::string& title)
		{
			TopoDS_Compound empty;
			BRep_Builder().MakeCompound(empty);
			auto label = shapes->AddShape(empty, true);
			TDataStd_Name::Set(label, extended(title));
			return label;
		};
		TDF_Label metal;
		if (generation)
			metal = shapes->AddShape(document->finish.solid, false);
		else
		{
			NCollection_Sequence<TDF_Label> roots;
			shapes->GetFreeShapes(roots);
			if (roots.Length() != 1) throw std::runtime_error("Expected one manifold assembly.");
			metal = roots.First();
		}
		TDataStd_Name::Set(metal, extended(generation ? "Filleted manifold" : "Manifold"));
		auto root = assembly("Manifold fit study");
		shapes->AddComponent(root, metal, TopLoc_Location());
		std::string directory = require_text(assets_utf8,"turbo assets");
		std::vector<TDF_Label> definitions;
		for (auto name : {"Turbine","Bearing","Compressor","IWG"})
		{
			part_record part;
			import_step(part, directory + "/" + name + ".step");
			auto label = shapes->AddShape(part.shape, false);
			TDataStd_Name::Set(label, extended(name));
			definitions.push_back(label);
		}
		auto location = [](const fgcad_frame& f)
		{
			gp_Trsf tr;
			tr.SetDisplacement(gp_Ax3(),gp_Ax3(point(f.origin), unit(f.tangent), unit(f.normal)));
			return TopLoc_Location(tr);
		};
		for (int i = 0; i < count; ++i)
		{
			const auto& pose = placements[i];
			auto turbo = assembly("PSR4849G approximate " + std::to_string(i + 1));
			for (int j = 0; j < 4; ++j)
				shapes->AddComponent(turbo, definitions[j], location(j < 2 ? pose.inlet : pose.compressor));
			auto start = point(pose.rod_start), end = point(pose.rod_end);
			auto rod = BRepPrimAPI_MakeCylinder(gp_Ax2(start, gp_Dir(gp_Vec(start,end))),4.,start.Distance(end)).Shape();
			auto label = shapes->AddShape(rod, false);
			TDataStd_Name::Set(label, extended("Estimated actuator rod"));
			shapes->AddComponent(turbo, label, TopLoc_Location());
			shapes->AddComponent(root, turbo, TopLoc_Location());
		}
		shapes->UpdateAssemblies();
		STEPCAFControl_Writer writer;
		Interface_Static::SetCVal("write.step.schema", "AP242DIS");
		if (!writer.Perform(owner->document, require_text(path_utf8,"path_utf8").c_str()))
		{
			last_error = "Failed to write the turbo fit study.";
			return FGCAD_STATUS_IO_FAILED;
		}
		return FGCAD_STATUS_OK;
	});
}
