pub mod assembly;
pub mod assembly_collision_checker;
pub mod assembly_connectivity;
pub mod assembly_coordinates;
pub mod assembly_id;
pub mod assembly_kinematics;
pub mod assembly_proto_utils;
pub mod collision_result;
pub mod composite_object;
pub mod compute_collisions;
pub mod debug_options;
pub mod distance_box_box;
pub mod distance_point_box;
pub mod distance_point_point;
pub mod distance_point_segment;
pub mod distance_segment_box;
pub mod distance_segment_segment;
pub mod eigenmath;
pub mod geometry;
pub mod geometry_shape_conversion;
pub mod geometry_shapes_runtime;
pub mod id_assigner;
pub mod logging;
pub mod model_options;
pub mod normalize_and_maybe_log;
pub mod object_id;
pub mod options;
pub mod proto_utils;
pub mod status;
pub mod test_utils;
pub mod typed_id_int;
pub mod vector;
pub mod voxel_code;
pub mod voxel_indexer;
pub mod voxel_map_object;

#[allow(clippy::all)]
pub mod proto {
    include!(concat!(env!("OUT_DIR"), "/collision_checking.proto.rs"));
}

#[allow(clippy::all)]
pub mod geometry_shapes {
    pub use crate::geometry_shapes_runtime::{
        to_string, Box, Capsule, CompositeShape, Shape, ShapeType, Sphere, Spheres,
    };

    pub mod proto {
        include!(concat!(
            env!("OUT_DIR"),
            "/collision_checking.geometry_shapes.proto.rs"
        ));
    }
}

#[allow(clippy::all)]
mod generated_collision_checking {
    use crate::proto;

    pub mod geometry_shapes {
        pub use crate::geometry_shapes::proto;
    }

    include!(concat!(env!("OUT_DIR"), "/collision_checking.rs"));
}

pub use assembly::{
    Assembly, AssemblyBoxShape, AssemblyCapsuleShape, AssemblyGeometryShape, AssemblyShape,
    AssemblyShapeType, AssemblySphereShape, Geometry, GeometryType, Joint, JointCalibration,
    JointDynamics, JointLimits, JointParameters, JointType, Link, LinkContact, LinkParameters,
};
pub use assembly_collision_checker::{
    AssemblyCollisionChecker, AssemblyCollisionCheckerScratch, ObjectType, K_VOXEL_MAP_OBJECT_NAME,
};
pub use assembly_connectivity::{AssemblyConnectivity, AssemblyConnectivityWithStrings};
pub use assembly_coordinates::{
    AssemblyCoordinateView, AssemblyCoordinateViewMut, AssemblyCoordinates,
    ASSEMBLY_COORDINATE_SCALARS_PER_POSE,
};
pub use assembly_id::AssemblyId;
pub use assembly_kinematics::{
    compute_poses, coordinates_view, AssemblyKinematics, AssemblyPoses, LinkKinematics,
};
pub use assembly_proto_utils::{
    from_proto as assembly_from_proto,
    from_proto_with_finalize as assembly_from_proto_with_finalize,
    make_shape_from_proto as assembly_make_shape_from_proto,
    shape_to_proto as assembly_shape_to_proto, to_proto as assembly_to_proto, AssemblyProto,
    ShapeInfoProto,
};
pub use collision_result::{CollisionResult, ContactPointInfo, MinimumObstacleInfo};
pub use composite_object::{
    composite_object_distance, update_aligned_box, update_aligned_boxes, CollisionObjects,
    CompositeObject, CompositeObjectDistanceResult, PrimitivesCount,
};
pub use compute_collisions::compute_collisions;
pub use debug_options::DebugOptions;
pub use distance_box_box::{distance_squared as distance_squared_box_box, ObjectObjectResult};
pub use distance_point_box::{distance_squared as distance_squared_point_box, PointBoxResult};
pub use distance_point_point::{
    distance_squared as distance_squared_point_point, PointPointResult,
};
pub use distance_point_segment::{
    distance_squared as distance_squared_point_segment,
    distance_squared_with_debug as distance_squared_point_segment_with_debug, PointSegmentResult,
};
pub use distance_segment_box::{
    distance_squared as distance_squared_segment_box, SegmentBoxResult,
};
pub use distance_segment_segment::{
    distance_squared as distance_squared_segment_segment,
    distance_squared_with_debug as distance_squared_segment_segment_with_debug,
    SegmentSegmentResult,
};
pub use eigenmath::{
    rotation_from_rpy, Matrix3x, Pose3, Quaternionx, Vector2x, Vector3x, Vector4x,
};
pub use generated_collision_checking::collision_state_proto;
pub use generated_collision_checking::{AxisAlignedBoundingBox3dProto, CollisionStateProto};
pub use geometry::{
    do_overlap_aligned_box, do_overlap_aligned_box_sphere, grow_aligned_box_around_aligned_box,
    grow_aligned_box_around_box, grow_aligned_box_around_capsule, grow_aligned_box_around_sphere,
    is_inside, set_empty_size, AlignedBox, Box, BoxFace, Capsule, Point, Segment, Sphere,
};
pub use geometry_shape_conversion::{
    add_geometry_shapes_to_composite_object, add_geometry_shapes_to_primitives_count,
    add_spheres_to_voxel_map_object, geometry_shapes_box_to_box,
    geometry_shapes_capsule_to_capsule, geometry_shapes_sphere_to_sphere,
};
pub use id_assigner::{AssemblyIdAssigner, IdAssigner, ObjectIdAssigner};
pub use logging::PanicParameters;
pub use model_options::{CollisionMaskingPolicy, ModelOptions};
pub use normalize_and_maybe_log::normalize_and_maybe_log;
pub use object_id::{
    get_object_id_from_set, should_check_pair, try_get_object_id_from_set, ObjectFlags, ObjectId,
    ObjectIdSet, K_DEFAULT_VOXEL_MAP_ID, K_INVALID_OBJECT_ID, K_MAX_OBJECT_COUNT,
    K_MAX_VALID_OBJECT_ID, K_MAX_VALID_OBJECT_ID_FOR_ASSIGNMENT, K_MAX_VOXEL_MAP_ID,
    K_MIN_VOXEL_MAP_ID, K_VOXEL_MAP_IDS, K_VOXEL_MAP_ID_COUNT, K_VOXEL_MAP_ID_SET,
};
pub use options::{to_string_query_options, QueryOptions, QueryType};
pub use proto_utils::{
    make_collision_state_proto, to_bounding_box_proto, to_marker_proto_box,
    to_marker_proto_capsule, to_marker_proto_sphere,
};
pub use status::{ok_status, ErrorMessage, Status, StatusCode};
pub use typed_id_int::TypedIdInt;
pub use vector::Vector;
pub use voxel_code::{
    code_to_voxel_index, voxel_index_to_code, VoxelCodeIntCoord, VoxelCodeTraits, VoxelCodeValue,
};
pub use voxel_indexer::VoxelIndexer;
pub use voxel_map_object::{
    InBoxVoxelRange, InBoxVoxelRangeIterator, VoxelMapNode, VoxelMapObject, VoxelMapOptions,
    VoxelRange,
};
