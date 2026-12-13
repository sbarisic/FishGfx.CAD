#pragma once

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32) && defined(FGCAD_NATIVE_EXPORTS)
#define FGCAD_API __declspec(dllexport)
#elif defined(_WIN32)
#define FGCAD_API __declspec(dllimport)
#else
#define FGCAD_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct fgcad_document fgcad_document;
typedef struct fgcad_tessellation fgcad_tessellation;
typedef struct fgcad_cfd_geometry fgcad_cfd_geometry;

typedef enum fgcad_status
{
	FGCAD_STATUS_OK = 0,
	FGCAD_STATUS_INVALID_ARGUMENT = 1,
	FGCAD_STATUS_NOT_FOUND = 2,
	FGCAD_STATUS_UNSUPPORTED_TOPOLOGY = 3,
	FGCAD_STATUS_IMPORT_FAILED = 4,
	FGCAD_STATUS_MODELING_FAILED = 5,
	FGCAD_STATUS_IO_FAILED = 6,
	FGCAD_STATUS_INTERNAL_ERROR = 7,
} fgcad_status;

typedef enum fgcad_topology_kind
{
	FGCAD_TOPOLOGY_UNKNOWN = 0,
	FGCAD_TOPOLOGY_FACE = 1,
	FGCAD_TOPOLOGY_EDGE = 2,
	FGCAD_TOPOLOGY_CYLINDRICAL_FACE = 3,
	FGCAD_TOPOLOGY_CIRCULAR_EDGE = 4,
	FGCAD_TOPOLOGY_CLOSED_PROFILE = 5,
} fgcad_topology_kind;

typedef enum fgcad_feature_kind
{
	FGCAD_FEATURE_STRAIGHT = 0,
	FGCAD_FEATURE_BEND = 1,
	FGCAD_FEATURE_LOFT_TRANSITION = 2,
	FGCAD_FEATURE_CUBIC_BEZIER = 3,
	FGCAD_FEATURE_CLOCKING_TRANSITION = 4,
} fgcad_feature_kind;

typedef enum fgcad_profile_kind
{
	FGCAD_PROFILE_MATE = 0,
	FGCAD_PROFILE_CIRCULAR = 1,
} fgcad_profile_kind;

typedef struct fgcad_point3
{
	double x;
	double y;
	double z;
} fgcad_point3;

typedef struct fgcad_quaternion
{
	double x;
	double y;
	double z;
	double w;
} fgcad_quaternion;

typedef struct fgcad_transform
{
	fgcad_point3 translation;
	fgcad_quaternion rotation;
} fgcad_transform;

typedef struct fgcad_frame
{
	fgcad_point3 origin;
	fgcad_point3 tangent;
	fgcad_point3 normal;
} fgcad_frame;

typedef struct fgcad_topology_info
{
	uint64_t id;
	fgcad_topology_kind kind;
	fgcad_point3 center;
	fgcad_point3 axis;
	double radius;
} fgcad_topology_info;

typedef struct fgcad_mesh_vertex
{
	float x;
	float y;
	float z;
	float normal_x;
	float normal_y;
	float normal_z;
} fgcad_mesh_vertex;

typedef struct fgcad_face_range
{
	uint64_t topology_id;
	uint32_t first_source;
	uint32_t source_count;
	uint32_t first_index;
	uint32_t index_count;
} fgcad_face_range;

typedef enum fgcad_geometry_source_kind
{
	FGCAD_SOURCE_RUNNER_NODE = 0,
	FGCAD_SOURCE_COLLECTOR_INLET = 1,
	FGCAD_SOURCE_COLLECTOR_TRUNK = 2,
	FGCAD_SOURCE_COLLECTOR_OUTLET = 3,
} fgcad_geometry_source_kind;

typedef struct fgcad_geometry_source_ref
{
	fgcad_geometry_source_kind kind;
	char owner_id[40];
	char element_id[40];
} fgcad_geometry_source_ref;

typedef struct fgcad_edge_range
{
	uint64_t topology_id;
	fgcad_topology_kind kind;
	uint32_t first_point;
	uint32_t point_count;
} fgcad_edge_range;

typedef struct fgcad_runner_profile
{
	fgcad_profile_kind kind;
	char mate_id[40];
	double outer_diameter;
	double wall_thickness;
	double equivalent_radius;
} fgcad_runner_profile;

typedef struct fgcad_runner_feature
{
	fgcad_feature_kind kind;
	char source_node_id[40];
	fgcad_frame entry_frame;
	fgcad_frame exit_frame;
	fgcad_runner_profile input_profile;
	fgcad_runner_profile output_profile;
	fgcad_point3 center;
	double length;
	double radius;
	double sweep_radians;
	double rotation_radians;
	fgcad_point3 control1;
	fgcad_point3 control2;
} fgcad_runner_feature;

typedef struct fgcad_bezier_evaluation
{
	fgcad_frame exit_frame;
	double length;
	double minimum_radius;
} fgcad_bezier_evaluation;

typedef struct fgcad_runner_feature_spec
{
	fgcad_feature_kind kind;
	char source_node_id[40];
	double length;
	double radius;
	double sweep_radians;
	double rotation_radians;
	double start_handle_length;
	fgcad_point3 control2_local;
	fgcad_point3 end_local;
	fgcad_runner_profile output_profile;
	int32_t has_constrained_end_frame;
	fgcad_frame constrained_end_frame;
	double end_handle_length;
} fgcad_runner_feature_spec;

typedef struct fgcad_collector_branch_span
{
	fgcad_point3 control1;
	fgcad_point3 control2;
	fgcad_point3 end;
} fgcad_collector_branch_span;

typedef struct fgcad_collector_inlet
{
	char inlet_id[40];
	char runner_id[40];
	fgcad_frame frame;
	fgcad_frame profile_reference_frame;
	fgcad_runner_profile profile;
	double merge_station;
	double branch_start_handle_length;
	uint32_t branch_span_count;
	fgcad_collector_branch_span branch_spans[2];
} fgcad_collector_inlet;

typedef struct fgcad_collector_system_spec
{
	char system_id[40];
	char name[128];
	uint64_t generation_revision;
	fgcad_frame outlet_frame;
	fgcad_runner_profile outlet_profile;
	double outlet_stub_length;
	double merge_length;
	double overlap_length;
	double outlet_transition_setback;
	double branch_end_handle_length;
	/* Zero for existing free-form collectors. Positive for the packed radial merge. */
	double compact_ring_radius;
	double compact_lobe_radius;
	/* Bore zero selects the plain area-preserving outlet. Dimensions are diameters and axial distances in mm. */
	double flange_bore, flange_neck, flange_diameter, flange_pilot;
	double flange_projection, flange_back, flange_apex, flange_shoulder;
	uint32_t assembly_mode; /* 0 boolean, 1 experimental sewing, 2 OBB, 3 serial retry, 4 original */
} fgcad_collector_system_spec;

typedef enum fgcad_build_cache_flags
{
	FGCAD_CACHE_NONE = 0,
	FGCAD_CACHE_RUNNER_SECTION = 1 << 0,
	FGCAD_CACHE_RUNNER_SOLID = 1 << 1,
	FGCAD_CACHE_COLLECTOR_BODY = 1 << 2,
	FGCAD_CACHE_SYSTEM_ASSEMBLY = 1 << 3,
	FGCAD_CACHE_TESSELLATION = 1 << 4,
	FGCAD_CACHE_GAS_OVERLAP = 1 << 5,
} fgcad_build_cache_flags;

typedef struct fgcad_build_metrics
{
	uint64_t revision;
	uint64_t total_microseconds;
	uint64_t evaluation_microseconds;
	uint64_t sweep_microseconds;
	uint64_t loft_microseconds;
	uint64_t sewing_microseconds;
	uint64_t merge_microseconds;
	uint64_t validation_microseconds;
	uint64_t tessellation_microseconds;
	uint32_t sweep_count;
	uint32_t loft_count;
	uint32_t sew_count;
	uint32_t merge_boolean_count;
	uint32_t interface_boolean_count;
	uint32_t final_boolean_count;
	uint32_t gas_fusion_count;
	uint32_t gas_overlap_count;
	uint32_t cut_count;
	uint32_t validation_count;
	uint32_t classification_count;
	uint32_t cache_flags;
	double measured_gap;
	double selected_tolerance;
	uint32_t solid_count;
	uint32_t shell_count;
	uint32_t face_count;
	uint32_t edge_count;
	uint32_t vertex_count;
	uint32_t fallback_count;
	uint64_t runner_gas_us, overlap_us, gas_fusion_us, gas_validation_us;
	uint64_t metal_fusion_us, provenance_us, clearance_us;
} fgcad_build_metrics;

typedef enum fgcad_cfd_path_kind
{
	FGCAD_CFD_PATH_RUNNER = 0,
	FGCAD_CFD_PATH_COLLECTOR = 1,
} fgcad_cfd_path_kind;

typedef enum fgcad_cfd_opening_role
{
	FGCAD_CFD_OPENING_INLET = 0,
	FGCAD_CFD_OPENING_OUTLET = 1,
} fgcad_cfd_opening_role;

typedef struct fgcad_cfd_path_info
{
	char id[40];
	char name[128];
	char component_name[256];
	fgcad_cfd_path_kind kind;
} fgcad_cfd_path_info;

typedef struct fgcad_cfd_matching_policy
{
	uint32_t version;
	double area_absolute_tolerance;
	double area_relative_tolerance;
	double centroid_tolerance_mm;
	double normal_angular_tolerance_degrees;
	double perimeter_relative_tolerance;
	double loop_sample_tolerance_mm;
	double unique_score_margin;
} fgcad_cfd_matching_policy;

typedef struct fgcad_cfd_opening_spec
{
	char id[128];
	char patch_name[128];
	fgcad_cfd_opening_role role;
	double area;
	fgcad_point3 centroid;
	fgcad_point3 normal;
	uint32_t loop_count;
	double perimeter;
	uint32_t edge_length_count;
	double edge_lengths[64];
	uint32_t loop_sample_count;
	fgcad_point3 loop_samples[64];
} fgcad_cfd_opening_spec;

typedef struct fgcad_cfd_match_result
{
	char opening_id[128];
	char selected_candidate[128];
	double best_score;
	double second_best_score;
	uint32_t failed_tolerance_mask;
} fgcad_cfd_match_result;

typedef struct fgcad_cfd_geometry_info
{
	fgcad_point3 minimum_mm;
	fgcad_point3 maximum_mm;
	fgcad_point3 interior_point_mm;
	double smallest_inlet_hydraulic_diameter_mm;
} fgcad_cfd_geometry_info;

FGCAD_API uint32_t fgcad_api_version(void);
FGCAD_API const char* fgcad_last_error(void);
FGCAD_API fgcad_status fgcad_evaluate_cubic_bezier(
	const fgcad_frame* entry_frame,
	const fgcad_point3* control1,
	const fgcad_point3* control2,
	const fgcad_point3* end,
	double outer_radius,
	fgcad_bezier_evaluation* evaluation
);
FGCAD_API fgcad_status fgcad_evaluate_runner_features(
	const fgcad_frame* start_frame,
	const fgcad_runner_profile* start_profile,
	const fgcad_runner_feature_spec* specifications,
	size_t specification_count,
	fgcad_runner_feature* evaluated_features,
	size_t evaluated_capacity,
	size_t* evaluated_count
);

FGCAD_API fgcad_status fgcad_document_create(fgcad_document** document);
FGCAD_API void fgcad_document_destroy(fgcad_document* document);
FGCAD_API fgcad_status fgcad_document_import_step(
	fgcad_document* document,
	const char* part_id,
	const char* path_utf8,
	const char* name_utf8
);
FGCAD_API fgcad_status fgcad_document_replace_step(
	fgcad_document* document,
	const char* part_id,
	const char* path_utf8,
	const char* name_utf8
);
FGCAD_API fgcad_status fgcad_document_set_part_transform(
	fgcad_document* document,
	const char* part_id,
	const fgcad_transform* transform
);
FGCAD_API fgcad_status fgcad_document_get_topology_count(
	fgcad_document* document,
	const char* part_id,
	size_t* count
);
FGCAD_API fgcad_status fgcad_document_copy_topology(
	fgcad_document* document,
	const char* part_id,
	fgcad_topology_info* items,
	size_t capacity
);
FGCAD_API fgcad_status fgcad_document_get_mate_frame(
	fgcad_document* document,
	const char* part_id,
	uint64_t topology_id,
	const fgcad_point3* local_hit,
	fgcad_frame* frame,
	double* radius
);
FGCAD_API fgcad_status fgcad_document_unbind_topology_selector(
	fgcad_document* document,
	const char* selector_id
);
FGCAD_API fgcad_status fgcad_document_bind_topology_selector(
	fgcad_document* document,
	const char* selector_id,
	const char* part_id,
	uint64_t topology_id
);
FGCAD_API fgcad_status fgcad_document_build_runner(
	fgcad_document* document,
	const char* runner_id,
	const char* runner_name,
	const fgcad_runner_feature* features,
	size_t feature_count
);
typedef struct fgcad_member_job
{
	const char* id;
	const char* name;
	size_t feature_count;
} fgcad_member_job;

/* Feature ranges are consecutive, in job order. No publication until the collector commits. */
FGCAD_API fgcad_status fgcad_document_build_members(
	fgcad_document* document, const fgcad_member_job* jobs, size_t count,
	const fgcad_runner_feature* features, size_t feature_count, uint32_t workers
);

/* Borrowed UTF-8 data valid until the next manifest request on this thread. */
FGCAD_API fgcad_status fgcad_document_gas_manifest(fgcad_document* document, const char** json);

FGCAD_API fgcad_status fgcad_document_begin_runner_build(
	fgcad_document* document,
	const char* runner_id
);
FGCAD_API fgcad_status fgcad_document_commit_runner_build(
	fgcad_document* document,
	const char* runner_id
);
FGCAD_API fgcad_status fgcad_document_abort_runner_build(
	fgcad_document* document,
	const char* runner_id
);
FGCAD_API fgcad_status fgcad_document_remove_runner(
	fgcad_document* document,
	const char* runner_id
);
FGCAD_API fgcad_status fgcad_document_rename_runner(
	fgcad_document* document,
	const char* runner_id,
	const char* runner_name
);
FGCAD_API fgcad_status fgcad_document_build_collector_system(
	fgcad_document* document,
	const fgcad_collector_system_spec* system,
	const fgcad_collector_inlet* inlets,
	size_t inlet_count
);
FGCAD_API fgcad_status fgcad_document_begin_collector_system_build(
	fgcad_document* document,
	const char* system_id,
	uint64_t generation_revision
);
FGCAD_API fgcad_status fgcad_document_commit_collector_system_build(
	fgcad_document* document,
	const char* system_id,
	uint64_t generation_revision
);
FGCAD_API fgcad_status fgcad_document_abort_collector_system_build(
	fgcad_document* document,
	const char* system_id,
	uint64_t generation_revision
);
FGCAD_API fgcad_status fgcad_document_remove_collector_system(
	fgcad_document* document,
	const char* system_id
);
FGCAD_API fgcad_status fgcad_document_rename_collector_system(
	fgcad_document* document,
	const char* system_id,
	const char* name
);
typedef struct fgcad_geometry_measurement
{
	double metal_volume, metal_area, gas_volume, gas_area;
	fgcad_point3 minimum, maximum;
} fgcad_geometry_measurement;

/* Expensive, explicit acceptance measurement. Excluded from build timings. */
FGCAD_API fgcad_status fgcad_document_common_volume(
	fgcad_document* document, const char* first, const char* second, double* volume);

FGCAD_API fgcad_status fgcad_document_measure_geometry(
	fgcad_document* document, const char* owner_id, fgcad_geometry_measurement* result);

FGCAD_API fgcad_status fgcad_document_get_build_metrics(
	fgcad_document* document,
	const char* owner_id,
	fgcad_build_metrics* metrics
);
FGCAD_API fgcad_status fgcad_document_tessellate_part(
	fgcad_document* document,
	const char* part_id,
	double linear_deflection,
	double angular_deflection,
	fgcad_tessellation** tessellation
);
FGCAD_API fgcad_status fgcad_document_tessellate_runner(
	fgcad_document* document,
	const char* runner_id,
	double linear_deflection,
	double angular_deflection,
	fgcad_tessellation** tessellation
);
FGCAD_API fgcad_status fgcad_document_tessellate_collector_system(
	fgcad_document* document,
	const char* system_id,
	double linear_deflection,
	double angular_deflection,
	fgcad_tessellation** tessellation
);
FGCAD_API void fgcad_tessellation_destroy(fgcad_tessellation* tessellation);
FGCAD_API size_t fgcad_tessellation_vertex_count(const fgcad_tessellation* tessellation);
FGCAD_API size_t fgcad_tessellation_index_count(const fgcad_tessellation* tessellation);
FGCAD_API size_t fgcad_tessellation_face_count(const fgcad_tessellation* tessellation);
FGCAD_API size_t fgcad_tessellation_source_count(const fgcad_tessellation* tessellation);
FGCAD_API size_t fgcad_tessellation_edge_count(const fgcad_tessellation* tessellation);
FGCAD_API size_t fgcad_tessellation_edge_point_count(const fgcad_tessellation* tessellation);
FGCAD_API fgcad_status fgcad_tessellation_copy(
	const fgcad_tessellation* tessellation,
	fgcad_mesh_vertex* vertices,
	size_t vertex_capacity,
	uint32_t* indices,
	size_t index_capacity,
	fgcad_face_range* faces,
	size_t face_capacity,
	fgcad_geometry_source_ref* sources,
	size_t source_capacity,
	fgcad_edge_range* edges,
	size_t edge_capacity,
	fgcad_point3* edge_points,
	size_t edge_point_capacity,
	fgcad_point3* minimum,
	fgcad_point3* maximum
);
FGCAD_API fgcad_status fgcad_document_save_xcaf(
	fgcad_document* document,
	const char* path_utf8
);
FGCAD_API fgcad_status fgcad_document_load_xcaf(
	fgcad_document* document,
	const char* path_utf8
);
typedef struct fgcad_flange_finish {
    double radius, clearance, added_volume;
    int32_t limiting_port, limiting_feature;
    uint64_t generation;
    fgcad_point3 nearest;
} fgcad_flange_finish;

FGCAD_API fgcad_status fgcad_document_finish_flange(
    fgcad_document* document, const fgcad_point3* centers, int32_t count,
    fgcad_flange_finish* result, fgcad_tessellation** mesh);
typedef struct fgcad_turbo_placement
{
	fgcad_frame inlet;
	fgcad_frame compressor;
	fgcad_point3 rod_start;
	fgcad_point3 rod_end;
} fgcad_turbo_placement;

FGCAD_API fgcad_status fgcad_document_export_turbo_fit(
	fgcad_document* document, uint64_t generation, const fgcad_turbo_placement* placements,
	int32_t count, const char* assets_utf8, const char* path_utf8);

FGCAD_API fgcad_status fgcad_document_export_finished_step(
    fgcad_document* document, uint64_t generation, const char* path_utf8);

FGCAD_API fgcad_status fgcad_document_export_step_ap242(
	fgcad_document* document,
	const char* path_utf8
);
FGCAD_API fgcad_status fgcad_document_export_gas_step_ap242(
	fgcad_document* document,
	const char* path_utf8
);
FGCAD_API fgcad_status fgcad_document_get_gas_manifest_json_size(
	fgcad_document* document,
	size_t* byte_count
);
FGCAD_API fgcad_status fgcad_document_copy_gas_manifest_json(
	fgcad_document* document,
	char* utf8_json,
	size_t byte_capacity
);
FGCAD_API fgcad_status fgcad_cfd_geometry_import_step(
	const char* path_utf8,
	fgcad_cfd_geometry** geometry
);
FGCAD_API void fgcad_cfd_geometry_destroy(fgcad_cfd_geometry* geometry);
FGCAD_API fgcad_status fgcad_cfd_geometry_get_path_count(
	fgcad_cfd_geometry* geometry,
	size_t* count
);
FGCAD_API fgcad_status fgcad_cfd_geometry_copy_paths(
	fgcad_cfd_geometry* geometry,
	fgcad_cfd_path_info* paths,
	size_t capacity
);
FGCAD_API fgcad_status fgcad_cfd_geometry_prepare_path(
	fgcad_cfd_geometry* geometry,
	const char* path_id,
	const fgcad_cfd_opening_spec* openings,
	size_t opening_count,
	const fgcad_cfd_matching_policy* policy,
	fgcad_cfd_match_result* results,
	size_t result_capacity,
	fgcad_cfd_geometry_info* info
);
FGCAD_API fgcad_status fgcad_cfd_geometry_tessellate(
	fgcad_cfd_geometry* geometry,
	double linear_deflection,
	double angular_deflection,
	fgcad_tessellation** tessellation
);
FGCAD_API fgcad_status fgcad_cfd_geometry_export_multi_region_stl(
	fgcad_cfd_geometry* geometry,
	const char* path_utf8
);

#ifdef __cplusplus
}
#endif
