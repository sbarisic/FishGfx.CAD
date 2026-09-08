#include "FishGfxCadKernel.h"
#include <XCAFApp_Application.hxx>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <stdexcept>

namespace
{
void require(bool condition, const char* message)
{
	if (!condition) throw std::runtime_error(std::string(message) + ": " + fgcad_last_error());
}
}

int main()
{
	const auto application = XCAFApp_Application::GetApplication();
	const int baseline = application->NbDocuments();
	auto root = std::filesystem::temp_directory_path() / ("fishgfx-ownership-"
		+ std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
	std::filesystem::create_directories(root);
	fgcad_document* document = nullptr;
	try
	{
		require(fgcad_document_create(&document) == FGCAD_STATUS_OK, "Create document");
		fgcad_runner_feature feature{};
		feature.kind = FGCAD_FEATURE_STRAIGHT;
		std::strcpy(feature.source_node_id, "node-1");
		feature.entry_frame = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 } };
		feature.exit_frame = { { 100, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 } };
		feature.input_profile.kind = FGCAD_PROFILE_CIRCULAR;
		feature.input_profile.outer_diameter = 42;
		feature.input_profile.wall_thickness = 2;
		feature.output_profile = feature.input_profile;
		require(fgcad_document_build_runner(document, "runner", "Runner", &feature, 1)
			== FGCAD_STATUS_OK, "Build runner");
		const std::string step = (root / "model.step").string();
		const std::string gas = (root / "gas.step").string();
		const std::string binary = (root / "model.xbf").string();
		const std::string missing = (root / "missing" / "output.step").string();
		for (int repeat = 0; repeat < 3; ++repeat)
		{
			require(fgcad_document_export_step_ap242(document, step.c_str()) == FGCAD_STATUS_OK, "STEP export");
			require(fgcad_document_export_gas_step_ap242(document, gas.c_str()) == FGCAD_STATUS_OK, "Gas export");
			require(fgcad_document_save_xcaf(document, binary.c_str()) == FGCAD_STATUS_OK, "XCAF save");
			require(application->NbDocuments() == baseline, "Temporary export document leaked");
		}
		require(fgcad_document_export_step_ap242(document, missing.c_str()) != FGCAD_STATUS_OK, "Export should fail");
		require(fgcad_document_export_gas_step_ap242(document, missing.c_str()) != FGCAD_STATUS_OK, "Gas export should fail");
		require(fgcad_document_save_xcaf(document, missing.c_str()) != FGCAD_STATUS_OK, "Save should fail");
		require(fgcad_document_import_step(document, "bad", missing.c_str(), "Bad") != FGCAD_STATUS_OK, "Import should fail");
		require(fgcad_document_load_xcaf(document, missing.c_str()) != FGCAD_STATUS_OK, "Load should fail");
		require(application->NbDocuments() == baseline, "Failed operation leaked a document");

		for (const char* id : { "part-a", "part-b" })
			require(fgcad_document_import_step(document, id, step.c_str(), id) == FGCAD_STATUS_OK, "Import part");
		require(application->NbDocuments() == baseline + 2, "Imported document count");
		require(fgcad_document_save_xcaf(document, binary.c_str()) == FGCAD_STATUS_OK, "Save shared archive");
		require(fgcad_document_load_xcaf(document, binary.c_str()) == FGCAD_STATUS_OK, "Load shared archive");
		require(application->NbDocuments() == baseline + 1, "Replacement should close old imports");
		require(fgcad_document_replace_step(document, "part-a", step.c_str(), "A") == FGCAD_STATUS_OK, "Replace first part");
		require(application->NbDocuments() == baseline + 2, "Shared source closed too early");
		fgcad_tessellation* mesh = nullptr;
		require(fgcad_document_tessellate_part(document, "part-b", 0.25, 0.2, &mesh) == FGCAD_STATUS_OK, "Shared part remains usable");
		fgcad_tessellation_destroy(mesh);
		require(fgcad_document_replace_step(document, "part-b", step.c_str(), "B") == FGCAD_STATUS_OK, "Replace last shared part");
		require(application->NbDocuments() == baseline + 2, "Last shared source was not closed");
		fgcad_document_destroy(document);
		document = nullptr;
		require(application->NbDocuments() == baseline, "Destroy leaked imported documents");

		for (int repeat = 0; repeat < 3; ++repeat)
		{
			fgcad_cfd_geometry* geometry = nullptr;
			require(fgcad_cfd_geometry_import_step(gas.c_str(), &geometry) == FGCAD_STATUS_OK, "CFD import");
			fgcad_cfd_geometry_destroy(geometry);
			require(application->NbDocuments() == baseline, "CFD import leaked its document");
			require(fgcad_cfd_geometry_import_step(missing.c_str(), &geometry) != FGCAD_STATUS_OK, "CFD import should fail");
			require(application->NbDocuments() == baseline, "Failed CFD import leaked a document");
		}
		std::filesystem::remove_all(root);
		std::cout << "Document ownership tests passed; registered document count returned to baseline\n";
		return 0;
	}
	catch (const std::exception& exception)
	{
		fgcad_document_destroy(document);
		std::filesystem::remove_all(root);
		std::cerr << exception.what() << '\n';
		return 1;
	}
}
