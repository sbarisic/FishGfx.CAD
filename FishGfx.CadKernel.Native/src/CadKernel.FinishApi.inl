fgcad_status fgcad_document_finish_flange(fgcad_document* document, const fgcad_point3* centers,
	int32_t count, fgcad_flange_finish* result, fgcad_tessellation** mesh)
{
	return guarded([&]()
	{
		using namespace flange_finish;
		if (!document || !centers || !result || count < 1 || document->runners.size() != static_cast<size_t>(count))
			throw std::invalid_argument("Provide one flange port for every published runner.");
		auto shapes = inputs(*document);
		std::vector<gp_Pnt> points;
		for (int i = 0; i < count; ++i) points.push_back(point(centers[i]));
		auto& cache = document->finish;
		if (!current(*document, shapes) || !std::equal(points.begin(), points.end(),
			cache.centers.begin(), cache.centers.end(), [](const auto& a, const auto& b){return a.Distance(b) < 1.e-7;}))
		{
			auto next = flange_finish::build(std::move(shapes), std::move(points), document->parts.begin()->second);
			next.source_revision = document->source_geometry_revision;
			next.metrics.generation = cache.metrics.generation + 1;
			cache = std::move(next);
		}
		if (mesh) *mesh = tessellate(BRepBuilderAPI_Copy(cache.solid).Shape(), 0.1, 0.22).release();
		*result = cache.metrics;
		return FGCAD_STATUS_OK;
	});
}

fgcad_status fgcad_document_export_finished_step(fgcad_document* document, uint64_t generation, const char* path_utf8)
{
	return guarded([&]()
	{
		if (!document || generation != document->finish.metrics.generation ||
			!flange_finish::current(*document, flange_finish::inputs(*document)))
			throw std::invalid_argument("The filleted solid is stale. Rebuild before exporting.");
		std::lock_guard<std::recursive_mutex> lock(xcaf_mutex);
		auto owner = std::make_shared<xcaf_document_owner>();
		XCAFApp_Application::GetApplication()->NewDocument("BinXCAF", owner->document);
		auto shapes = XCAFDoc_DocumentTool::ShapeTool(owner->document->Main());
		auto label = shapes->AddShape(document->finish.solid, false);
		TDataStd_Name::Set(label, extended("Filleted manifold"));
		STEPCAFControl_Writer writer;
		Interface_Static::SetCVal("write.step.schema", "AP242DIS");
		if (!writer.Perform(owner->document, require_text(path_utf8, "path_utf8").c_str()))
		{
			last_error = "Failed to write the one-piece filleted manifold.";
			return FGCAD_STATUS_IO_FAILED;
		}
		return FGCAD_STATUS_OK;
	});
}
