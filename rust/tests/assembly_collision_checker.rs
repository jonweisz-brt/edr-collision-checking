use std::f64::consts::PI;

use collision_checking::{
    geometry_shapes, Assembly, AssemblyBoxShape, AssemblyCapsuleShape, AssemblyCollisionChecker,
    AssemblyCoordinates, AssemblyShape, AssemblySphereShape, CollisionMaskingPolicy, GeometryType,
    JointParameters, JointType, LinkParameters, ModelOptions, ObjectFlags, ObjectId, ObjectIdSet,
    Pose3, Quaternionx, QueryOptions, QueryType, StatusCode, Vector3x, K_INVALID_OBJECT_ID,
    K_VOXEL_MAP_ID_SET,
};

fn pose(translation: [f64; 3], quaternion_wxyz: [f64; 4]) -> Pose3<f64> {
    Pose3::from_parts(
        Vector3x::new(translation[0], translation[1], translation[2]),
        Quaternionx::new(
            quaternion_wxyz[0],
            quaternion_wxyz[1],
            quaternion_wxyz[2],
            quaternion_wxyz[3],
        ),
    )
}

fn pose_xyzw(translation: [f64; 3], quaternion_xyzw: [f64; 4]) -> Pose3<f64> {
    pose(
        translation,
        [
            quaternion_xyzw[3],
            quaternion_xyzw[0],
            quaternion_xyzw[1],
            quaternion_xyzw[2],
        ],
    )
}

fn quat_x_90_xyzw() -> [f64; 4] {
    let half_sqrt = std::f64::consts::FRAC_1_SQRT_2;
    [half_sqrt, 0.0, 0.0, half_sqrt]
}

fn quat_y_90_xyzw() -> [f64; 4] {
    let half_sqrt = std::f64::consts::FRAC_1_SQRT_2;
    [0.0, half_sqrt, 0.0, half_sqrt]
}

fn sphere_shape_with_pose(
    radius: f64,
    translation: [f64; 3],
    quaternion_xyzw: [f64; 4],
) -> AssemblyShape {
    AssemblyShape::Sphere(AssemblySphereShape {
        radius,
        local_pose: pose_xyzw(translation, quaternion_xyzw),
    })
}

fn sphere_shape(radius: f64, translation: [f64; 3]) -> AssemblyShape {
    sphere_shape_with_pose(radius, translation, [0.0, 0.0, 0.0, 1.0])
}

fn capsule_shape_with_pose(
    length: f64,
    radius: f64,
    translation: [f64; 3],
    quaternion_xyzw: [f64; 4],
) -> AssemblyShape {
    AssemblyShape::Capsule(AssemblyCapsuleShape {
        length,
        radius,
        local_pose: pose_xyzw(translation, quaternion_xyzw),
    })
}

fn capsule_shape(length: f64, radius: f64, translation: [f64; 3]) -> AssemblyShape {
    capsule_shape_with_pose(length, radius, translation, [0.0, 0.0, 0.0, 1.0])
}

fn box_shape_with_pose(
    size: [f64; 3],
    translation: [f64; 3],
    quaternion_xyzw: [f64; 4],
) -> AssemblyShape {
    AssemblyShape::Box(AssemblyBoxShape {
        size: Vector3x::new(size[0], size[1], size[2]),
        local_pose: pose_xyzw(translation, quaternion_xyzw),
    })
}

fn box_shape(size: [f64; 3], translation: [f64; 3]) -> AssemblyShape {
    box_shape_with_pose(size, translation, [0.0, 0.0, 0.0, 1.0])
}

fn runtime_sphere(radius: f64, translation: [f64; 3]) -> geometry_shapes::Shape {
    let mut sphere = geometry_shapes::Sphere::new(radius);
    sphere.set_local_transform(pose(translation, [1.0, 0.0, 0.0, 0.0]));
    sphere.into()
}

fn revolute_joint(axis: [f64; 3], parent_translation: [f64; 3]) -> JointParameters {
    JointParameters {
        axis: Vector3x::new(axis[0], axis[1], axis[2]),
        parent_pose_joint: pose(parent_translation, [1.0, 0.0, 0.0, 0.0]),
        joint_type: JointType::Revolute,
        ..JointParameters::default()
    }
}

fn fixed_joint(parent_translation: [f64; 3]) -> JointParameters {
    JointParameters {
        axis: Vector3x::zeros(),
        parent_pose_joint: pose(parent_translation, [1.0, 0.0, 0.0, 0.0]),
        joint_type: JointType::Fixed,
        ..JointParameters::default()
    }
}

fn build_create_ok_assembly() -> Assembly {
    let mut assembly = Assembly::new("robot");
    let link_0 = assembly
        .create_link("link_0", LinkParameters::default())
        .unwrap();
    let link_1 = assembly
        .create_link("link_1", LinkParameters::default())
        .unwrap();
    assembly
        .create_link("empty_leaf", LinkParameters::default())
        .unwrap();

    assembly
        .create_geometry(
            "link_0_capsule",
            GeometryType::Collision,
            capsule_shape(0.2, 0.1, [0.1, 0.0, 0.0]),
            link_0,
        )
        .unwrap();
    assembly
        .create_geometry(
            "link_0_sphere",
            GeometryType::Collision,
            sphere_shape(0.2, [0.15, 0.0, 0.0]),
            link_0,
        )
        .unwrap();
    assembly
        .create_geometry(
            "link_1_capsule_0",
            GeometryType::Collision,
            capsule_shape(0.4, 0.01, [0.0, 0.1, 0.0]),
            link_1,
        )
        .unwrap();
    assembly
        .create_geometry(
            "link_1_capsule_1",
            GeometryType::Collision,
            capsule_shape(0.3, 0.01, [0.0, 0.1, 1.0]),
            link_1,
        )
        .unwrap();
    assembly
        .create_geometry(
            "link_1_sphere",
            GeometryType::Collision,
            sphere_shape(0.1, [-0.15, 0.0, 0.0]),
            link_1,
        )
        .unwrap();

    assembly
        .create_joint(
            "joint_0",
            revolute_joint([0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
            "link_0",
            "link_1",
        )
        .unwrap();
    assembly
        .create_joint(
            "fixed_joint",
            fixed_joint([1.0, 0.0, 0.0]),
            "link_1",
            "empty_leaf",
        )
        .unwrap();
    assert!(assembly.finalize().ok());
    assembly
}

fn build_three_link_capsule_chain() -> Assembly {
    let mut assembly = Assembly::new("chain");
    let link_0 = assembly
        .create_link("link_0", LinkParameters::default())
        .unwrap();
    let link_1 = assembly
        .create_link("link_1", LinkParameters::default())
        .unwrap();
    let link_2 = assembly
        .create_link("link_2", LinkParameters::default())
        .unwrap();
    for (name, link_index) in [
        ("link_0_capsule", link_0),
        ("link_1_capsule", link_1),
        ("link_2_capsule", link_2),
    ] {
        assembly
            .create_geometry(
                name,
                GeometryType::Collision,
                capsule_shape(1.0, 0.1, [0.0, 0.0, 0.5]),
                link_index,
            )
            .unwrap();
    }
    assembly
        .create_joint(
            "joint_0",
            revolute_joint([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            "link_0",
            "link_1",
        )
        .unwrap();
    assembly
        .create_joint(
            "joint_1",
            revolute_joint([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            "link_1",
            "link_2",
        )
        .unwrap();
    assert!(assembly.finalize().ok());
    assembly
}

fn build_box_capsule_fixture() -> Assembly {
    let mut assembly = Assembly::new("fixture");
    let link_0 = assembly
        .create_link("link_0", LinkParameters::default())
        .unwrap();
    let link_1 = assembly
        .create_link("link_1", LinkParameters::default())
        .unwrap();
    assembly
        .create_geometry(
            "link_0_box",
            GeometryType::Collision,
            box_shape([0.5, 0.5, 0.2], [0.0, 0.0, 0.1]),
            link_0,
        )
        .unwrap();
    assembly
        .create_geometry(
            "link_1_capsule",
            GeometryType::Collision,
            capsule_shape(0.4, 0.01, [0.0, 0.0, 0.2]),
            link_1,
        )
        .unwrap();
    assembly
        .create_joint(
            "joint_0",
            revolute_joint([1.0, 0.0, 0.0], [0.0, 0.0, 0.3]),
            "link_0",
            "link_1",
        )
        .unwrap();
    assert!(assembly.finalize().ok());
    assembly
}

fn attachment_shapes() -> Vec<AssemblyShape> {
    vec![
        capsule_shape(0.2, 0.1, [0.1, 0.0, 0.0]),
        sphere_shape(0.1, [0.5, 0.0, 0.0]),
    ]
}

fn static_box_shapes() -> Vec<AssemblyShape> {
    vec![box_shape([1.0, 1.0, 0.1], [0.0, 0.0, 0.0])]
}

fn coordinates_with_joints(joint_positions: &[f64]) -> AssemblyCoordinates<f64> {
    let mut coordinates = AssemblyCoordinates::with_joint_count(joint_positions.len());
    coordinates
        .view_mut()
        .set_joint_positions_from_slice(joint_positions);
    coordinates
}

fn coordinates_with_root_translation_and_joints(
    translation: [f64; 3],
    joint_positions: &[f64],
) -> AssemblyCoordinates<f64> {
    let mut coordinates = coordinates_with_joints(joint_positions);
    coordinates
        .view_mut()
        .set_odom_translation_root(Vector3x::new(
            translation[0],
            translation[1],
            translation[2],
        ));
    coordinates
}

fn distance_query_options() -> QueryOptions {
    let mut options = QueryOptions::new();
    options.set_type(QueryType::ComputeObjectDistances);
    options
}

fn approx_eq(actual: f64, expected: f64, epsilon: f64) {
    assert!(
        (actual - expected).abs() <= epsilon,
        "expected {expected}, got {actual}"
    );
}

#[test]
fn options_defaults_and_setters_match_source_behavior() {
    let default_options = AssemblyCollisionChecker::<f64>::default_options();
    approx_eq(default_options.get_aabb_padding(), 0.1, 1e-12);
    assert_eq!(
        default_options.get_masking_policy(),
        CollisionMaskingPolicy::Nothing
    );
    approx_eq(default_options.get_assembly_padding(), 0.0, 1e-12);

    let mut options = AssemblyCollisionChecker::<f64>::default_options();
    options
        .set_aabb_padding(0.2)
        .set_masking_policy(CollisionMaskingPolicy::ConnectedLinks)
        .set_assembly_padding(0.4);
    approx_eq(options.get_aabb_padding(), 0.2, 1e-12);
    approx_eq(options.get_assembly_padding(), 0.4, 1e-12);
    assert_eq!(
        options.get_masking_policy(),
        CollisionMaskingPolicy::ConnectedLinks
    );
}

#[test]
fn composite_runtime_geometry_flattens_into_multiple_collision_markers() {
    let mut assembly = Assembly::new("composite_runtime");
    let link = assembly
        .create_link("link_0", LinkParameters::default())
        .unwrap();
    let mut composite_shape = geometry_shapes::CompositeShape::new(vec![
        runtime_sphere(0.2, [0.1, 0.0, 0.0]),
        runtime_sphere(0.3, [-0.2, 0.0, 0.0]),
    ]);
    composite_shape.set_local_transform(pose([1.0, 2.0, 3.0], [1.0, 0.0, 0.0, 0.0]));
    assembly
        .create_geometry(
            "link_0_composite",
            GeometryType::Collision,
            composite_shape,
            link,
        )
        .unwrap();
    assert!(assembly.finalize().ok());

    let mut checker = AssemblyCollisionChecker::<f64>::new();
    checker
        .add_assembly(&assembly, &[] as &[&str], &ModelOptions::default())
        .expect("assembly should load");

    let obstacles = collision_checking::VoxelMapObject::<f64>::default();
    let query_options = distance_query_options();
    let coordinates = coordinates_with_joints(&[]);
    let mut scratch = checker.create_scratch();
    let mut result = checker.create_collision_result(distance_query_options());
    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates.view(),
                &query_options,
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );

    let state = checker
        .get_collision_state_proto(&obstacles, &scratch, &result)
        .expect("collision state proto should build");
    assert_eq!(state.collision_objects.len(), 1);
    let markers = &state.collision_objects[0]
        .marker
        .as_ref()
        .expect("composite marker should exist")
        .markers;
    assert_eq!(markers.len(), 2);
    assert_eq!(
        markers[0]
            .shape
            .as_ref()
            .and_then(|shape| shape.sphere.as_ref())
            .and_then(|sphere| sphere.radius),
        Some(0.2)
    );
    assert_eq!(
        markers[1]
            .shape
            .as_ref()
            .and_then(|shape| shape.sphere.as_ref())
            .and_then(|sphere| sphere.radius),
        Some(0.3)
    );
}

#[test]
fn add_assembly_checks_errors_match_source_behavior() {
    let assembly = build_create_ok_assembly();
    let mut checker = AssemblyCollisionChecker::<f64>::new();

    assert_eq!(
        checker
            .add_assembly(&assembly, &[] as &[&str], &ModelOptions::default())
            .expect_err("wrong joint count should fail")
            .code(),
        StatusCode::InvalidArgument
    );
    assert_eq!(
        checker
            .add_assembly(&assembly, &["no_such_joint"], &ModelOptions::default())
            .expect_err("unknown joint should fail")
            .code(),
        StatusCode::InvalidArgument
    );
    assert_eq!(
        checker
            .add_assembly(&assembly, &["fixed_joint"], &ModelOptions::default())
            .expect_err("fixed joint should fail")
            .code(),
        StatusCode::InvalidArgument
    );

    let mut large_assembly = Assembly::new("large");
    large_assembly
        .create_link("link_0", LinkParameters::default())
        .unwrap();
    let mut joint_names = Vec::new();
    for index in 1..=57 {
        large_assembly
            .create_link(format!("link_{index}"), LinkParameters::default())
            .unwrap();
        let joint_name = format!("joint_{index}");
        large_assembly
            .create_joint(
                &joint_name,
                JointParameters::default(),
                &format!("link_{}", index - 1),
                &format!("link_{index}"),
            )
            .unwrap();
        joint_names.push(joint_name);
    }
    assert!(large_assembly.finalize().ok());
    assert_eq!(
        checker
            .add_assembly(&large_assembly, &joint_names, &ModelOptions::default())
            .expect_err("too many links should fail")
            .code(),
        StatusCode::OutOfRange
    );

    let assembly_id = checker
        .add_assembly(&assembly, &["joint_0"], &ModelOptions::default())
        .expect("first assembly should load");
    assert_ne!(
        assembly_id,
        collision_checking::AssemblyIdAssigner::invalid_id()
    );
    assert_eq!(
        checker
            .add_assembly(&assembly, &["joint_0"], &ModelOptions::default())
            .expect_err("second assembly should fail")
            .code(),
        StatusCode::Unimplemented
    );
}

#[test]
fn create_ok_preserves_local_geometry_and_flags() {
    let assembly = build_create_ok_assembly();
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    checker
        .add_assembly(&assembly, &["joint_0"], &ModelOptions::default())
        .expect("assembly should load");

    let robot = checker.get_objects_at_zero_configuration();
    assert_eq!(robot.objects.size(), 3);

    let link_0 = checker.get_object_index_for_name("link_0") as usize;
    let link_1 = checker.get_object_index_for_name("link_1") as usize;
    let empty_leaf = checker.get_object_index_for_name("empty_leaf") as usize;

    assert_eq!(robot.objects[link_0].capsules.size(), 1);
    assert_eq!(robot.objects[link_0].spheres.size(), 1);
    assert_eq!(robot.objects[link_0].flags.id_set, ObjectIdSet::from(1_u64));
    assert_eq!(
        robot.objects[link_0].flags.inclusion_set,
        !ObjectIdSet::from(1_u64)
    );
    approx_eq(robot.objects[link_0].spheres[0].center[0], 0.15, 1e-12);
    approx_eq(robot.objects[link_0].spheres[0].radius, 0.2, 1e-12);
    approx_eq(robot.objects[link_0].capsules[0].center[0], 0.1, 1e-12);
    approx_eq(robot.objects[link_0].capsules[0].direction[2], 1.0, 1e-12);
    approx_eq(robot.objects[link_0].capsules[0].radius, 0.1, 1e-12);
    approx_eq(robot.objects[link_0].capsules[0].half_length, 0.1, 1e-12);

    assert_eq!(robot.objects[link_1].capsules.size(), 2);
    assert_eq!(robot.objects[link_1].spheres.size(), 1);
    assert_eq!(robot.objects[link_1].flags.id_set, ObjectIdSet::from(2_u64));
    assert_eq!(
        robot.objects[link_1].flags.inclusion_set,
        !ObjectIdSet::from(2_u64)
    );
    approx_eq(robot.objects[link_1].spheres[0].center[0], -0.15, 1e-12);
    approx_eq(robot.objects[link_1].spheres[0].radius, 0.1, 1e-12);
    approx_eq(robot.objects[link_1].capsules[0].center[1], 0.1, 1e-12);
    approx_eq(robot.objects[link_1].capsules[0].center[2], 0.0, 1e-12);
    approx_eq(robot.objects[link_1].capsules[0].radius, 0.01, 1e-12);
    approx_eq(robot.objects[link_1].capsules[1].center[2], 1.0, 1e-12);
    approx_eq(robot.objects[link_1].capsules[1].radius, 0.01, 1e-12);

    assert_eq!(
        robot.objects[empty_leaf].flags.inclusion_set,
        ObjectIdSet::empty()
    );
}

#[test]
fn index_id_name_utilities_match_source_behavior() {
    let assembly = build_three_link_capsule_chain();
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    let assembly_id = checker
        .add_assembly(&assembly, &["joint_0", "joint_1"], &ModelOptions::default())
        .expect("assembly should load");

    assert!(checker.is_valid_assembly(assembly_id));
    assert!(!checker.is_valid_assembly(assembly_id + collision_checking::AssemblyId::new(1)));
    assert_eq!(checker.get_assembly_name(assembly_id), "chain");
    assert_eq!(
        checker.get_assembly_name(assembly_id + collision_checking::AssemblyId::new(1)),
        ""
    );
    assert_eq!(
        checker.get_assembly_id("no_such_assembly"),
        collision_checking::AssemblyIdAssigner::invalid_id()
    );
    assert_eq!(checker.get_assembly_id("chain"), assembly_id);
    assert_eq!(checker.get_object_id("No_Such_Link"), K_INVALID_OBJECT_ID);

    for name in ["link_0", "link_1", "link_2"] {
        let object_id = checker.get_object_id(name);
        assert_ne!(object_id, K_INVALID_OBJECT_ID);
        assert_eq!(checker.get_object_name(object_id), name);
        assert_eq!(
            checker.get_object_id(checker.get_object_name(object_id)),
            object_id
        );
        assert!(checker.is_valid_object(object_id));
    }

    assert!(checker
        .get_object_names_from_set(ObjectIdSet::empty())
        .is_empty());
    assert_eq!(
        checker.get_object_names_from_set(ObjectIdSet::from(2_u64)),
        vec!["link_1"]
    );
    assert_eq!(
        checker.get_object_names_from_set(K_VOXEL_MAP_ID_SET | ObjectIdSet::from(1_u64)),
        vec!["link_0", collision_checking::K_VOXEL_MAP_OBJECT_NAME]
    );
    let names_with_unknown = checker.get_object_names_from_set(
        K_VOXEL_MAP_ID_SET | ObjectIdSet::from(1_u64) | ObjectIdSet::from(512_u64),
    );
    assert_eq!(names_with_unknown[0], "link_0");
    assert_eq!(
        names_with_unknown[1],
        collision_checking::K_VOXEL_MAP_OBJECT_NAME
    );
    assert!(names_with_unknown[2].contains("unknown"));

    assert_eq!(
        checker
            .get_object_set_from_object_names(&["link_1", "link_0"])
            .expect("valid names should resolve"),
        ObjectIdSet::from(3_u64)
    );
    assert_eq!(
        checker
            .get_object_set_from_object_names(&["link_1", "invalid_name"])
            .expect_err("invalid name should fail")
            .code(),
        StatusCode::InvalidArgument
    );
}

#[test]
fn assembly_padding_inflates_radii_but_not_capsule_length() {
    let assembly = build_create_ok_assembly();
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    let mut options = ModelOptions::default();
    options.set_assembly_padding(0.02);
    checker
        .add_assembly(&assembly, &["joint_0"], &options)
        .expect("assembly should load");

    let robot = checker.get_objects_at_zero_configuration();
    let link_0 = checker.get_object_index_for_name("link_0") as usize;
    let link_1 = checker.get_object_index_for_name("link_1") as usize;

    approx_eq(robot.objects[link_0].spheres[0].radius, 0.22, 1e-12);
    approx_eq(robot.objects[link_0].capsules[0].radius, 0.12, 1e-12);
    approx_eq(robot.objects[link_0].capsules[0].half_length, 0.1, 1e-12);
    approx_eq(robot.objects[link_1].spheres[0].radius, 0.12, 1e-12);
    approx_eq(robot.objects[link_1].capsules[0].radius, 0.03, 1e-12);
    approx_eq(robot.objects[link_1].capsules[1].radius, 0.03, 1e-12);
    approx_eq(robot.objects[link_1].capsules[1].half_length, 0.15, 1e-12);
}

#[test]
fn compute_collisions_errors_match_source_behavior() {
    let assembly = build_box_capsule_fixture();
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    checker
        .add_assembly(&assembly, &["joint_0"], &ModelOptions::default())
        .expect("assembly should load");

    let obstacles = collision_checking::VoxelMapObject::<f64>::default();
    let mut scratch = checker.create_scratch();
    let mut result = checker.create_collision_result(QueryOptions::new());

    let wrong_joint_coordinates = coordinates_with_joints(&[0.0; 10]);
    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                wrong_joint_coordinates.view(),
                &QueryOptions::new(),
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::InvalidArgument
    );

    scratch.resize(10);
    let one_joint_coordinates = coordinates_with_joints(&[0.0]);
    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                one_joint_coordinates.view(),
                &QueryOptions::new(),
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::InvalidArgument
    );

    scratch = checker.create_scratch();
    result.allocate(10);
    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                one_joint_coordinates.view(),
                &QueryOptions::new(),
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::InvalidArgument
    );
}

#[test]
fn disable_connected_links_masks_adjacent_collisions() {
    let assembly = build_three_link_capsule_chain();
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    checker
        .add_assembly(&assembly, &["joint_0", "joint_1"], &ModelOptions::default())
        .expect("assembly should load");

    let obstacles = collision_checking::VoxelMapObject::<f64>::default();
    let mut scratch = checker.create_scratch();
    let mut result = checker.create_collision_result(distance_query_options());
    let coordinates = coordinates_with_joints(&[0.0, 0.0]);
    let options = distance_query_options();

    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates.view(),
                &options,
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );
    let link_0 = checker.get_object_index_for_name("link_0") as usize;
    let link_1 = checker.get_object_index_for_name("link_1") as usize;
    let link_2 = checker.get_object_index_for_name("link_2") as usize;
    assert!(result.get_has_collisions());
    assert_eq!(
        result.get_object_hits(link_0),
        result.get_object_id_set(link_1)
    );
    assert_eq!(
        result.get_object_hits(link_1),
        result.get_object_id_set(link_0) | result.get_object_id_set(link_2)
    );
    assert_eq!(
        result.get_object_hits(link_2),
        result.get_object_id_set(link_1)
    );

    let mut masked_checker = AssemblyCollisionChecker::<f64>::new();
    let mut options_with_masking = ModelOptions::default();
    options_with_masking.set_masking_policy(CollisionMaskingPolicy::ConnectedLinks);
    masked_checker
        .add_assembly(&assembly, &["joint_0", "joint_1"], &options_with_masking)
        .expect("masked assembly should load");
    let mut masked_scratch = masked_checker.create_scratch();
    let mut masked_result = masked_checker.create_collision_result(distance_query_options());
    assert_eq!(
        masked_checker
            .compute_collisions(
                &obstacles,
                coordinates.view(),
                &options,
                &mut masked_scratch,
                &mut masked_result,
            )
            .code(),
        StatusCode::Ok
    );
    assert!(!masked_result.get_has_collisions());
    assert_eq!(masked_result.get_object_hits(link_0), ObjectIdSet::empty());
    assert_eq!(masked_result.get_object_hits(link_1), ObjectIdSet::empty());
    assert_eq!(masked_result.get_object_hits(link_2), ObjectIdSet::empty());
}

#[test]
fn attachments_require_resize_and_restore_original_geometry_when_removed() {
    let assembly = build_create_ok_assembly();
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    checker
        .add_assembly(&assembly, &["joint_0"], &ModelOptions::default())
        .expect("assembly should load");

    let original_objects = checker.get_objects_at_zero_configuration().clone();
    let obstacles = collision_checking::VoxelMapObject::<f64>::default();
    let mut scratch = checker.create_scratch();
    let mut result = checker.create_collision_result(QueryOptions::new());
    let coordinates = coordinates_with_joints(&[0.0]);

    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates.view(),
                &QueryOptions::new(),
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );

    let attachment_shapes = attachment_shapes();
    assert_eq!(
        checker
            .add_relative_object(
                "object_name",
                ObjectId::new_unchecked(0xdead_beaf),
                Pose3::identity(),
                &attachment_shapes,
                0.0,
            )
            .expect_err("invalid attachment id should fail")
            .code(),
        StatusCode::FailedPrecondition
    );

    let link_1_id = checker.get_object_id("link_1");
    assert_ne!(link_1_id, K_INVALID_OBJECT_ID);
    checker
        .add_relative_object(
            "link_1_attachment",
            link_1_id,
            Pose3::identity(),
            &attachment_shapes,
            0.0,
        )
        .expect("valid attachment should load");

    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates.view(),
                &QueryOptions::new(),
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::InvalidArgument
    );

    checker.resize_scratch(&mut scratch);
    checker.resize_collision_result(&mut result);
    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates.view(),
                &QueryOptions::new(),
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );

    checker.remove_all_attachments();
    assert_eq!(
        checker.get_objects_at_zero_configuration().objects.size(),
        original_objects.objects.size()
    );
    for index in 0..original_objects.objects.size() {
        assert_eq!(
            checker.get_objects_at_zero_configuration().objects[index].spheres,
            original_objects.objects[index].spheres
        );
        assert_eq!(
            checker.get_objects_at_zero_configuration().objects[index].capsules,
            original_objects.objects[index].capsules
        );
        assert_eq!(
            checker.get_objects_at_zero_configuration().objects[index].boxes,
            original_objects.objects[index].boxes
        );
    }
    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates.view(),
                &QueryOptions::new(),
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::InvalidArgument
    );
    checker.resize_scratch(&mut scratch);
    checker.resize_collision_result(&mut result);
    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates.view(),
                &QueryOptions::new(),
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );
}

#[test]
fn inclusion_mask_edits_suppress_and_restore_collisions() {
    let assembly = build_box_capsule_fixture();
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    let mut options = ModelOptions::default();
    options.set_aabb_padding(10.0);
    checker
        .add_assembly(&assembly, &["joint_0"], &options)
        .expect("assembly should load");

    let obstacles = collision_checking::VoxelMapObject::<f64>::default();
    let mut scratch = checker.create_scratch();
    let mut result = checker.create_collision_result(distance_query_options());
    let coordinates = coordinates_with_joints(&[PI]);
    let query_options = distance_query_options();

    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates.view(),
                &query_options,
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );
    let link_0 = checker.get_object_index_for_name("link_0") as usize;
    let link_1 = checker.get_object_index_for_name("link_1") as usize;
    let original_flags = checker.get_all_object_flags();
    let original_state = checker
        .get_collision_state_proto(&obstacles, &scratch, &result)
        .expect("original collision state proto should build");
    assert!(result.get_has_collisions());
    assert_eq!(
        result.get_object_hits(link_0),
        result.get_object_id_set(link_1)
    );
    assert_eq!(
        result.get_object_hits(link_1),
        result.get_object_id_set(link_0)
    );
    assert!(result.get_minimum_distance() < 0.0);

    let link_0_id = checker.get_object_id("link_0");
    let link_1_id = checker.get_object_id("link_1");
    assert_eq!(
        checker
            .remove_from_object_inclusion_set(link_0_id, ObjectIdSet::from(link_1_id))
            .code(),
        StatusCode::Ok
    );
    let modified_flags = checker.get_all_object_flags();
    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates.view(),
                &query_options,
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );
    assert!(!result.get_has_collisions());
    assert_eq!(result.get_object_hits(link_0), ObjectIdSet::empty());
    assert_eq!(result.get_object_hits(link_1), ObjectIdSet::empty());
    assert!(result.get_minimum_distance() > 0.0);

    assert_eq!(
        checker
            .add_to_object_inclusion_set(link_0_id, ObjectIdSet::from(link_1_id))
            .code(),
        StatusCode::Ok
    );
    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates.view(),
                &query_options,
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );
    assert!(result.get_has_collisions());
    assert_eq!(
        result.get_object_hits(link_0),
        result.get_object_id_set(link_1)
    );
    assert_eq!(
        result.get_object_hits(link_1),
        result.get_object_id_set(link_0)
    );
    assert!(result.get_minimum_distance() < 0.0);

    assert_eq!(
        checker.set_all_object_flags(&modified_flags).code(),
        StatusCode::Ok
    );
    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates.view(),
                &query_options,
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );
    assert!(!result.get_has_collisions());

    assert_eq!(
        checker.set_all_object_flags(&original_flags).code(),
        StatusCode::Ok
    );
    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates.view(),
                &query_options,
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );
    let restored_state = checker
        .get_collision_state_proto(&obstacles, &scratch, &result)
        .expect("restored collision state proto should build");
    assert!(result.get_has_collisions());
    assert_eq!(original_state, restored_state);
}

#[test]
fn static_objects_work_across_assembly_removal_and_pose_updates() {
    let assembly = build_box_capsule_fixture();
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    let mut model_options = ModelOptions::default();
    model_options.set_aabb_padding(10.0);
    let assembly_id = checker
        .add_assembly(&assembly, &["joint_0"], &model_options)
        .expect("assembly should load");
    let obstacles = collision_checking::VoxelMapObject::<f64>::default();
    let mut scratch = checker.create_scratch();
    let mut result = checker.create_collision_result(distance_query_options());
    let query_options = distance_query_options();

    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates_with_joints(&[0.0]).view(),
                &query_options,
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );
    let link_0_index = checker.get_object_index_for_name("link_0") as usize;
    let link_1_index = checker.get_object_index_for_name("link_1") as usize;
    assert!(!result.get_has_collisions());
    assert_eq!(result.get_object_hits(link_0_index), ObjectIdSet::empty());
    assert_eq!(result.get_object_hits(link_1_index), ObjectIdSet::empty());
    assert!(result.get_minimum_distance() > 0.0);

    let mut world_pose_object = pose([0.0, 0.0, -0.1], [1.0, 0.0, 0.0, 0.0]);
    let lower_box = checker
        .add_relative_object(
            "lower_box",
            K_INVALID_OBJECT_ID,
            world_pose_object,
            &static_box_shapes(),
            0.01,
        )
        .expect("lower box should load");
    checker.resize_scratch(&mut scratch);
    checker.resize_collision_result(&mut result);

    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates_with_joints(&[0.0]).view(),
                &query_options,
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );
    let lower_box_index = checker.get_object_index_for_name("lower_box") as usize;
    assert!(!result.get_has_collisions());
    assert_eq!(
        result.get_object_hits(lower_box_index),
        ObjectIdSet::empty()
    );
    approx_eq(
        result.get_minimum_distance_for(lower_box_index),
        0.04,
        1e-12,
    );

    assert_eq!(checker.remove_assembly(assembly_id).code(), StatusCode::Ok);
    checker.resize_scratch(&mut scratch);
    checker.resize_collision_result(&mut result);
    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates_with_joints(&[]).view(),
                &query_options,
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );
    let lower_box_index = checker.get_object_index_for_name("lower_box") as usize;
    assert!(!result.get_has_collisions());
    assert_eq!(
        result.get_object_hits(lower_box_index),
        ObjectIdSet::empty()
    );
    assert_eq!(
        result.get_minimum_distance_for(lower_box_index),
        f64::INFINITY
    );

    let assembly_id = checker
        .add_assembly(&assembly, &["joint_0"], &model_options)
        .expect("assembly should reload");
    assert_ne!(
        assembly_id,
        collision_checking::AssemblyIdAssigner::invalid_id()
    );
    world_pose_object.translation[2] = 0.5;
    let upper_box = checker
        .add_relative_object(
            "upper_box",
            K_INVALID_OBJECT_ID,
            world_pose_object,
            &static_box_shapes(),
            0.0,
        )
        .expect("upper box should load");
    checker.resize_scratch(&mut scratch);
    checker.resize_collision_result(&mut result);

    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates_with_joints(&[0.0]).view(),
                &query_options,
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );
    let link_0_index = checker.get_object_index_for_name("link_0") as usize;
    let link_1_index = checker.get_object_index_for_name("link_1") as usize;
    let lower_box_index = checker.get_object_index_for_name("lower_box") as usize;
    let upper_box_index = checker.get_object_index_for_name("upper_box") as usize;
    assert!(result.get_has_collisions());
    assert_eq!(result.get_object_hits(link_0_index), ObjectIdSet::empty());
    assert_eq!(
        result.get_object_hits(link_1_index),
        result.get_object_id_set(upper_box_index)
    );
    assert_eq!(
        result.get_object_hits(lower_box_index),
        ObjectIdSet::empty()
    );
    assert_eq!(
        result.get_object_hits(upper_box_index),
        result.get_object_id_set(link_1_index)
    );
    assert!(result.get_minimum_distance() <= 0.0);
    approx_eq(
        result.get_minimum_distance_for(lower_box_index),
        0.04,
        1e-12,
    );
    assert!(result.get_minimum_distance_for(upper_box_index) <= 0.0);

    assert_eq!(
        checker
            .set_relative_object_pose(lower_box, pose([0.0, 0.0, -0.09], [1.0, 0.0, 0.0, 0.0]))
            .code(),
        StatusCode::Ok
    );
    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates_with_joints(&[0.0]).view(),
                &query_options,
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );
    let lower_box_index = checker.get_object_index_for_name("lower_box") as usize;
    approx_eq(
        result.get_minimum_distance_for(lower_box_index),
        0.03,
        1e-12,
    );

    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates_with_root_translation_and_joints([0.0, 0.0, 0.01], &[0.0]).view(),
                &query_options,
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );
    approx_eq(
        result.get_minimum_distance_for(lower_box_index),
        0.04,
        1e-12,
    );

    assert_eq!(
        checker.remove_relative_object(upper_box).code(),
        StatusCode::Ok
    );
    assert_eq!(
        checker.remove_relative_object(upper_box).code(),
        StatusCode::FailedPrecondition
    );

    assert_ne!(checker.get_object_id("lower_box"), K_INVALID_OBJECT_ID);
    checker
        .add_relative_object(
            "lower_box",
            K_INVALID_OBJECT_ID,
            world_pose_object,
            &static_box_shapes(),
            0.01,
        )
        .expect("duplicate lower_box should load");
    checker.remove_all_static_objects();
    assert_eq!(checker.get_object_id("lower_box"), K_INVALID_OBJECT_ID);
    assert_eq!(checker.get_object_id("upper_box"), K_INVALID_OBJECT_ID);
}

fn checker_with_large_aabb_padding(
    assembly: &Assembly,
    joint_order: &[&str],
) -> AssemblyCollisionChecker<f64> {
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    let mut options = ModelOptions::default();
    options.set_aabb_padding(10.0);
    checker
        .add_assembly(assembly, joint_order, &options)
        .expect("assembly should load");
    checker
}

fn run_distance_query(
    checker: &AssemblyCollisionChecker<f64>,
    joint_positions: &[f64],
) -> collision_checking::CollisionResult<f64> {
    let obstacles = collision_checking::VoxelMapObject::<f64>::default();
    let options = distance_query_options();
    let coordinates = coordinates_with_joints(joint_positions);
    let mut scratch = checker.create_scratch();
    let mut result = checker.create_collision_result(options);
    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates.view(),
                &options,
                &mut scratch,
                &mut result,
            )
            .code(),
        StatusCode::Ok
    );
    result
}

fn build_sphere_sphere_wrapper_fixture() -> Assembly {
    let mut assembly = Assembly::new("sphere_sphere");
    let link_0 = assembly
        .create_link("link_0", LinkParameters::default())
        .unwrap();
    let link_1 = assembly
        .create_link("link_1", LinkParameters::default())
        .unwrap();
    assembly
        .create_geometry(
            "link_0_sphere",
            GeometryType::Collision,
            sphere_shape(0.1, [0.0, 0.0, 0.0]),
            link_0,
        )
        .unwrap();
    assembly
        .create_geometry(
            "link_1_sphere_far",
            GeometryType::Collision,
            sphere_shape(0.1, [0.0, 0.0, 0.0]),
            link_1,
        )
        .unwrap();
    assembly
        .create_geometry(
            "link_1_sphere_close",
            GeometryType::Collision,
            sphere_shape(0.1, [0.0, 0.85, 0.0]),
            link_1,
        )
        .unwrap();
    assembly
        .create_joint(
            "joint_0",
            revolute_joint([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            "link_0",
            "link_1",
        )
        .unwrap();
    assert!(assembly.finalize().ok());
    assembly
}

fn build_capsule_sphere_wrapper_fixture(sphere_translation: [f64; 3]) -> Assembly {
    let mut assembly = Assembly::new("capsule_sphere");
    let link_0 = assembly
        .create_link("link_0", LinkParameters::default())
        .unwrap();
    let link_1 = assembly
        .create_link("link_1", LinkParameters::default())
        .unwrap();
    assembly
        .create_geometry(
            "link_0_capsule",
            GeometryType::Collision,
            capsule_shape_with_pose(1.0, 0.1, [0.0, 0.0, 0.0], quat_x_90_xyzw()),
            link_0,
        )
        .unwrap();
    assembly
        .create_geometry(
            "link_1_sphere",
            GeometryType::Collision,
            sphere_shape(0.1, sphere_translation),
            link_1,
        )
        .unwrap();
    assembly
        .create_joint(
            "joint_0",
            revolute_joint([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            "link_0",
            "link_1",
        )
        .unwrap();
    assert!(assembly.finalize().ok());
    assembly
}

fn build_capsule_capsule_wrapper_fixture(
    link_1_length: f64,
    link_1_translation: [f64; 3],
    link_1_quaternion_xyzw: [f64; 4],
) -> Assembly {
    let mut assembly = Assembly::new("capsule_capsule");
    let link_0 = assembly
        .create_link("link_0", LinkParameters::default())
        .unwrap();
    let link_1 = assembly
        .create_link("link_1", LinkParameters::default())
        .unwrap();
    assembly
        .create_geometry(
            "link_0_capsule",
            GeometryType::Collision,
            capsule_shape_with_pose(1.0, 0.1, [0.0, 0.0, 0.0], quat_x_90_xyzw()),
            link_0,
        )
        .unwrap();
    assembly
        .create_geometry(
            "link_1_capsule",
            GeometryType::Collision,
            capsule_shape_with_pose(
                link_1_length,
                0.1,
                link_1_translation,
                link_1_quaternion_xyzw,
            ),
            link_1,
        )
        .unwrap();
    assembly
        .create_joint(
            "joint_0",
            revolute_joint([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            "link_0",
            "link_1",
        )
        .unwrap();
    assert!(assembly.finalize().ok());
    assembly
}

fn build_box_wrapper_fixture() -> Assembly {
    let mut assembly = Assembly::new("box_wrapper");
    let link_0 = assembly
        .create_link("link_0", LinkParameters::default())
        .unwrap();
    let link_1 = assembly
        .create_link("link_1", LinkParameters::default())
        .unwrap();
    assembly
        .create_geometry(
            "link_0_capsule",
            GeometryType::Collision,
            capsule_shape(1.0, 0.1, [0.0, 0.0, 0.0]),
            link_0,
        )
        .unwrap();
    assembly
        .create_geometry(
            "link_0_sphere",
            GeometryType::Collision,
            sphere_shape(0.2, [0.0, 0.0, 0.0]),
            link_0,
        )
        .unwrap();
    assembly
        .create_geometry(
            "link_0_box",
            GeometryType::Collision,
            box_shape([0.2, 0.2, 0.2], [0.0, 0.0, -1.0]),
            link_0,
        )
        .unwrap();
    assembly
        .create_geometry(
            "link_1_box",
            GeometryType::Collision,
            box_shape([0.2, 0.2, 0.2], [1.0, 0.0, 0.0]),
            link_1,
        )
        .unwrap();
    assembly
        .create_joint(
            "joint_0",
            revolute_joint([0.0, 1.0, 0.0], [1.0, 0.0, 0.0]),
            "link_0",
            "link_1",
        )
        .unwrap();
    assert!(assembly.finalize().ok());
    assembly
}

#[test]
fn compute_collisions_sphere_sphere_matches_source_behavior() {
    let assembly = build_sphere_sphere_wrapper_fixture();
    let checker = checker_with_large_aabb_padding(&assembly, &["joint_0"]);

    let result = run_distance_query(&checker, &[0.0]);
    let link_0 = checker.get_object_index_for_name("link_0") as usize;
    let link_1 = checker.get_object_index_for_name("link_1") as usize;
    assert!(!result.get_has_collisions());
    assert_eq!(result.get_object_hits(link_0), ObjectIdSet::empty());
    assert_eq!(result.get_object_hits(link_1), ObjectIdSet::empty());
    approx_eq(result.get_minimum_distance_for(link_0), 0.8, 1e-6);
    approx_eq(result.get_minimum_distance_for(link_1), 0.8, 1e-6);

    let result = run_distance_query(&checker, &[-PI / 2.0]);
    assert!(result.get_has_collisions());
    assert_eq!(
        result.get_object_hits(link_0),
        result.get_object_id_set(link_1)
    );
    assert_eq!(
        result.get_object_hits(link_1),
        result.get_object_id_set(link_0)
    );
    approx_eq(result.get_minimum_distance_for(link_0), -0.05, 1e-6);
    approx_eq(result.get_minimum_distance_for(link_1), -0.05, 1e-6);
}

#[test]
fn compute_collisions_capsule_sphere_matches_source_cases() {
    struct CapsuleSphereCase {
        name: &'static str,
        sphere_translation: [f64; 3],
        has_collisions: bool,
        expected_distance: f64,
    }

    let cases = [
        CapsuleSphereCase {
            name: "closest point on segment, no collision",
            sphere_translation: [0.0, 0.0, 0.0],
            has_collisions: false,
            expected_distance: 0.8,
        },
        CapsuleSphereCase {
            name: "closest point on segment, collision",
            sphere_translation: [0.0, 0.0, -0.9],
            has_collisions: true,
            expected_distance: -0.1,
        },
        CapsuleSphereCase {
            name: "closest point first endpoint, no collision",
            sphere_translation: [0.0, -1.0, 0.0],
            has_collisions: false,
            expected_distance: (0.5_f64 * 0.5 + 1.0).sqrt() - 0.2,
        },
        CapsuleSphereCase {
            name: "closest point first endpoint, collision",
            sphere_translation: [0.0, -0.6, -0.9],
            has_collisions: true,
            expected_distance: 0.02_f64.sqrt() - 0.2,
        },
        CapsuleSphereCase {
            name: "closest point second endpoint, no collision",
            sphere_translation: [0.0, 1.0, 0.0],
            has_collisions: false,
            expected_distance: (0.5_f64 * 0.5 + 1.0).sqrt() - 0.2,
        },
        CapsuleSphereCase {
            name: "closest point second endpoint, collision",
            sphere_translation: [0.0, 0.6, -0.9],
            has_collisions: true,
            expected_distance: 0.02_f64.sqrt() - 0.2,
        },
    ];

    for case in cases {
        let assembly = build_capsule_sphere_wrapper_fixture(case.sphere_translation);
        let checker = checker_with_large_aabb_padding(&assembly, &["joint_0"]);
        let result = run_distance_query(&checker, &[0.0]);
        let link_0 = checker.get_object_index_for_name("link_0") as usize;
        let link_1 = checker.get_object_index_for_name("link_1") as usize;
        assert_eq!(
            result.get_has_collisions(),
            case.has_collisions,
            "case {} collision state mismatch",
            case.name
        );
        assert_eq!(
            result.get_object_hits(link_0),
            if case.has_collisions {
                result.get_object_id_set(link_1)
            } else {
                ObjectIdSet::empty()
            },
            "case {} hit set mismatch",
            case.name
        );
        assert!(
            (result.get_minimum_distance_for(link_0) - case.expected_distance).abs() <= 1e-6,
            "case {} expected distance {}, got {}",
            case.name,
            case.expected_distance,
            result.get_minimum_distance_for(link_0)
        );
    }
}

#[allow(clippy::excessive_precision)]
#[test]
fn compute_collisions_capsule_capsule_matches_source_cases() {
    struct CapsuleCapsuleCase {
        name: &'static str,
        link_1_length: f64,
        link_1_translation: [f64; 3],
        link_1_quaternion_xyzw: [f64; 4],
        has_collisions: bool,
        expected_distance: f64,
    }

    let cases = [
        CapsuleCapsuleCase {
            name: "non parallel, no collision",
            link_1_length: 1.0,
            link_1_translation: [0.1, 0.3, 0.0],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: false,
            expected_distance: 0.8,
        },
        CapsuleCapsuleCase {
            name: "non parallel, collision",
            link_1_length: 1.0,
            link_1_translation: [-0.1, -0.1, -0.85],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: true,
            expected_distance: -0.05,
        },
        CapsuleCapsuleCase {
            name: "non parallel point0/in segment no collision",
            link_1_length: 1.0,
            link_1_translation: [0.0, -1.0, 0.0],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: false,
            expected_distance: 0.918033972422929,
        },
        CapsuleCapsuleCase {
            name: "non parallel point0/in segment collision",
            link_1_length: 1.0,
            link_1_translation: [0.1, -0.6, -0.85],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: true,
            expected_distance: -0.01972245905176942,
        },
        CapsuleCapsuleCase {
            name: "non parallel point1/in segment no collision",
            link_1_length: 1.0,
            link_1_translation: [-0.1, 1.0, 0.0],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: false,
            expected_distance: 0.9180340310615753,
        },
        CapsuleCapsuleCase {
            name: "non parallel point1/in segment collision",
            link_1_length: 1.0,
            link_1_translation: [0.1, 0.6, -0.85],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: true,
            expected_distance: -0.019722409461582963,
        },
        CapsuleCapsuleCase {
            name: "non parallel point0/point0 no collision",
            link_1_length: 1.0,
            link_1_translation: [1.0, -1.0, -1.85],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: false,
            expected_distance: 0.9056673074419832,
        },
        CapsuleCapsuleCase {
            name: "non parallel point0/point0 collision",
            link_1_length: 1.0,
            link_1_translation: [0.55, -0.55, -1.15],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: true,
            expected_distance: -0.03416870595386107,
        },
        CapsuleCapsuleCase {
            name: "non parallel point1/point0 no collision",
            link_1_length: 1.0,
            link_1_translation: [-1.0, -1.0, -1.85],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: false,
            expected_distance: 0.905667307441983,
        },
        CapsuleCapsuleCase {
            name: "non parallel point1/point0 collision",
            link_1_length: 1.0,
            link_1_translation: [-0.55, -0.55, -1.15],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: true,
            expected_distance: -0.03416870595386107,
        },
        CapsuleCapsuleCase {
            name: "non parallel point0/point1 no collision",
            link_1_length: 1.0,
            link_1_translation: [1.0, 1.0, -1.85],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: false,
            expected_distance: 0.905667307441983,
        },
        CapsuleCapsuleCase {
            name: "non parallel point0/point1 collision",
            link_1_length: 1.0,
            link_1_translation: [0.55, 0.55, -1.15],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: true,
            expected_distance: -0.03416870595386107,
        },
        CapsuleCapsuleCase {
            name: "non parallel point1/point1 no collision",
            link_1_length: 1.0,
            link_1_translation: [-1.0, 1.0, -1.85],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: false,
            expected_distance: 0.905667307441983,
        },
        CapsuleCapsuleCase {
            name: "non parallel point1/point1 collision",
            link_1_length: 1.0,
            link_1_translation: [-0.55, 0.55, -1.15],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: true,
            expected_distance: -0.03416870595386107,
        },
        CapsuleCapsuleCase {
            name: "non parallel disjoint no collision",
            link_1_length: 1.0,
            link_1_translation: [2.0, 0.3, -1.15],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: false,
            expected_distance: 1.3074813686381375,
        },
        CapsuleCapsuleCase {
            name: "non parallel opposite disjoint no collision",
            link_1_length: 1.0,
            link_1_translation: [-2.0, -0.3, -1.15],
            link_1_quaternion_xyzw: quat_y_90_xyzw(),
            has_collisions: false,
            expected_distance: 1.3074813686381375,
        },
        CapsuleCapsuleCase {
            name: "non parallel arbitrary orientation no collision",
            link_1_length: 1.0,
            link_1_translation: [0.3, 0.4, -1.0],
            link_1_quaternion_xyzw: [0.154, 0.19, -0.21, 0.946],
            has_collisions: false,
            expected_distance: 0.08443631208535382,
        },
        CapsuleCapsuleCase {
            name: "parallel with overlap positive x",
            link_1_length: 0.6,
            link_1_translation: [0.1, 0.4, 0.0],
            link_1_quaternion_xyzw: quat_x_90_xyzw(),
            has_collisions: false,
            expected_distance: 0.8049875355396545,
        },
        CapsuleCapsuleCase {
            name: "parallel with overlap negative x",
            link_1_length: 0.6,
            link_1_translation: [-0.1, -0.4, 0.0],
            link_1_quaternion_xyzw: quat_x_90_xyzw(),
            has_collisions: false,
            expected_distance: 0.8049875355396545,
        },
        CapsuleCapsuleCase {
            name: "parallel no overlap negative y",
            link_1_length: 0.6,
            link_1_translation: [-0.1, -2.0, -1.3],
            link_1_quaternion_xyzw: quat_x_90_xyzw(),
            has_collisions: false,
            expected_distance: 1.0409673732609603,
        },
        CapsuleCapsuleCase {
            name: "parallel no overlap positive y",
            link_1_length: 0.6,
            link_1_translation: [-0.1, 2.0, -1.3],
            link_1_quaternion_xyzw: quat_x_90_xyzw(),
            has_collisions: false,
            expected_distance: 1.0409673732609603,
        },
    ];

    for case in cases {
        let assembly = build_capsule_capsule_wrapper_fixture(
            case.link_1_length,
            case.link_1_translation,
            case.link_1_quaternion_xyzw,
        );
        let checker = checker_with_large_aabb_padding(&assembly, &["joint_0"]);
        let result = run_distance_query(&checker, &[0.0]);
        let link_0 = checker.get_object_index_for_name("link_0") as usize;
        let link_1 = checker.get_object_index_for_name("link_1") as usize;
        assert_eq!(
            result.get_has_collisions(),
            case.has_collisions,
            "case {} collision state mismatch",
            case.name
        );
        assert_eq!(
            result.get_object_hits(link_0),
            if case.has_collisions {
                result.get_object_id_set(link_1)
            } else {
                ObjectIdSet::empty()
            },
            "case {} hit set mismatch",
            case.name
        );
        assert!(
            (result.get_minimum_distance_for(link_0) - case.expected_distance).abs() <= 1e-6,
            "case {} expected distance {}, got {}",
            case.name,
            case.expected_distance,
            result.get_minimum_distance_for(link_0)
        );
    }
}

#[test]
fn compute_collisions_box_wrapper_matches_source_behavior() {
    let assembly = build_box_wrapper_fixture();
    let checker = checker_with_large_aabb_padding(&assembly, &["joint_0"]);
    let link_0 = checker.get_object_index_for_name("link_0") as usize;
    let link_1 = checker.get_object_index_for_name("link_1") as usize;

    let result = run_distance_query(&checker, &[0.0]);
    assert!(!result.get_has_collisions());
    assert_eq!(result.get_object_hits(link_0), ObjectIdSet::empty());
    assert_eq!(result.get_object_hits(link_1), ObjectIdSet::empty());
    approx_eq(result.get_minimum_distance(), 2.0 - 0.2 - 0.1, 1e-12);

    let result = run_distance_query(&checker, &[-PI / 2.0]);
    assert!(!result.get_has_collisions());
    assert_eq!(result.get_object_hits(link_0), ObjectIdSet::empty());
    assert_eq!(result.get_object_hits(link_1), ObjectIdSet::empty());
    let capsule_tip = Vector3x::new(0.0, 0.0, 0.5);
    let box_corner = Vector3x::new(0.9, 0.0, 0.9);
    let expected_distance_capsule_box = (capsule_tip - box_corner).norm() - 0.1;
    approx_eq(
        result.get_minimum_distance(),
        expected_distance_capsule_box,
        1e-12,
    );

    let result = run_distance_query(&checker, &[PI / 2.0]);
    assert!(!result.get_has_collisions());
    assert_eq!(result.get_object_hits(link_0), ObjectIdSet::empty());
    assert_eq!(result.get_object_hits(link_1), ObjectIdSet::empty());
    let link_0_box_face_center = Vector3x::new(0.1, 0.0, -1.0);
    let link_1_box_face_center = Vector3x::new(0.9, 0.0, -1.0);
    let expected_distance_box_box = (link_0_box_face_center - link_1_box_face_center).norm();
    approx_eq(
        result.get_minimum_distance(),
        expected_distance_box_box,
        1e-12,
    );
}

#[test]
fn set_object_flags_preserves_id_set_on_objects_zero() {
    // Build a three-link chain assembly.
    let assembly = build_three_link_capsule_chain();
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    checker
        .add_assembly(&assembly, &["joint_0", "joint_1"], &ModelOptions::default())
        .expect("assembly should load");

    // Grab the original flags for link_1.
    let object_id = checker.get_object_id("link_1");
    assert_ne!(object_id, K_INVALID_OBJECT_ID);

    let original_flags = checker
        .get_object_flags(object_id)
        .expect("should get flags");
    let original_id_set = original_flags.id_set;
    assert_ne!(original_id_set, ObjectIdSet::empty());

    // Build new flags with the same id_set (required for lookup) but a
    // DIFFERENT inclusion_set.  The old buggy code overwrote the entire
    // ObjectFlags struct, which is observably wrong when the inclusion_set
    // differs: after the call the stored inclusion_set must reflect the
    // new value while id_set stays at the original.
    let new_inclusion = ObjectIdSet::from(0xDEAD_u64);
    assert_ne!(new_inclusion, original_flags.inclusion_set);
    let new_flags = ObjectFlags {
        id_set: original_id_set,
        inclusion_set: new_inclusion,
    };

    let status = checker.set_object_flags(new_flags);
    assert!(status.ok());

    // Verify objects_zero preserves the original id_set while updating
    // only inclusion_set.
    let robot = checker.get_objects_at_zero_configuration();
    let link_1_idx = checker.get_object_index_for_name("link_1") as usize;
    assert_eq!(
        robot.objects[link_1_idx].flags.id_set, original_id_set,
        "objects_zero id_set must not be overwritten by set_object_flags"
    );
    assert_eq!(
        robot.objects[link_1_idx].flags.inclusion_set, new_inclusion,
        "objects_zero inclusion_set must be updated by set_object_flags"
    );

    // Also verify the object_info copy behaves the same way.
    let updated_flags = checker
        .get_object_flags(object_id)
        .expect("should get flags");
    assert_eq!(
        updated_flags.id_set, original_id_set,
        "object_info id_set must not be overwritten by set_object_flags"
    );
    assert_eq!(
        updated_flags.inclusion_set, new_inclusion,
        "object_info inclusion_set must be updated by set_object_flags"
    );
}
