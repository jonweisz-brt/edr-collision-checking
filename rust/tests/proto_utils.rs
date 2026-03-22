use collision_checking::{
    collision_state_proto, geometry_shapes, make_collision_state_proto, to_bounding_box_proto,
    to_marker_proto_capsule, to_marker_proto_sphere, Assembly, AssemblyCollisionChecker,
    AssemblyCoordinates, AssemblyShape, AssemblySphereShape, Capsule, CollisionStateProto,
    GeometryType, JointParameters, JointType, LinkParameters, ModelOptions, ObjectIdSet, Pose3,
    Quaternionx, QueryOptions, QueryType, Sphere, StatusCode, Vector3x, VoxelMapObject,
    K_VOXEL_MAP_IDS, K_VOXEL_MAP_OBJECT_NAME,
};

fn approx_eq(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "expected {expected}, got {actual}"
    );
}

fn vector_approx_eq(actual: Vector3x<f64>, expected: Vector3x<f64>, tolerance: f64) {
    approx_eq(actual[0], expected[0], tolerance);
    approx_eq(actual[1], expected[1], tolerance);
    approx_eq(actual[2], expected[2], tolerance);
}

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

fn sphere_shape(radius: f64, translation: [f64; 3]) -> AssemblyShape {
    AssemblyShape::Sphere(AssemblySphereShape {
        radius,
        local_pose: pose(translation, [1.0, 0.0, 0.0, 0.0]),
    })
}

fn revolute_joint(axis: [f64; 3], parent_translation: [f64; 3]) -> JointParameters {
    JointParameters {
        axis: Vector3x::new(axis[0], axis[1], axis[2]),
        parent_pose_joint: pose(parent_translation, [1.0, 0.0, 0.0, 0.0]),
        joint_type: JointType::Revolute,
        ..JointParameters::default()
    }
}

fn distance_query_options() -> QueryOptions {
    let mut options = QueryOptions::new();
    options.set_type(QueryType::ComputeObjectDistances);
    options
}

fn identity_pose_proto() -> collision_checking::proto::Pose3dProto {
    collision_checking::proto::Pose3dProto {
        tx: Some(0.0),
        ty: Some(0.0),
        tz: Some(0.0),
        rx: Some(0.0),
        ry: Some(0.0),
        rz: Some(0.0),
        rw: Some(1.0),
    }
}

fn vector_proto(values: [f64; 3]) -> collision_checking::proto::Vector3dProto {
    collision_checking::proto::Vector3dProto {
        vec: values.into_iter().collect(),
    }
}

fn pose_proto(
    translation: [f64; 3],
    quaternion_xyzw: [f64; 4],
) -> collision_checking::proto::Pose3dProto {
    collision_checking::proto::Pose3dProto {
        tx: Some(translation[0]),
        ty: Some(translation[1]),
        tz: Some(translation[2]),
        rx: Some(quaternion_xyzw[0]),
        ry: Some(quaternion_xyzw[1]),
        rz: Some(quaternion_xyzw[2]),
        rw: Some(quaternion_xyzw[3]),
    }
}

fn sphere_marker_proto(radius: f64, center: [f64; 3]) -> geometry_shapes::proto::Marker {
    geometry_shapes::proto::Marker {
        pose: Some(pose_proto(center, [0.0, 0.0, 0.0, 1.0])),
        color: None,
        shape: Some(geometry_shapes::proto::ShapePrimitive {
            r#box: None,
            sphere: Some(geometry_shapes::proto::Sphere {
                radius: Some(radius),
            }),
            capsule: None,
            sub_shapes: Vec::new(),
        }),
    }
}

fn build_collision_state_fixture() -> Assembly {
    let mut assembly = Assembly::new("fixture");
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
            "link_1_sphere_0",
            GeometryType::Collision,
            sphere_shape(0.1, [0.0, 0.0, 0.0]),
            link_1,
        )
        .unwrap();
    assembly
        .create_geometry(
            "link_1_sphere_1",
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

#[test]
fn sphere_to_marker_proto_matches_source_behavior() {
    let sphere = Sphere {
        center: Vector3x::new(-1.0, 2.0, -3.0),
        radius: 1.2,
    };

    let marker = to_marker_proto_sphere(&sphere);

    assert_eq!(marker, sphere_marker_proto(1.2, [-1.0, 2.0, -3.0]));
}

#[test]
fn capsule_to_marker_proto_matches_source_behavior() {
    let capsule = Capsule {
        center: Vector3x::new(-1.0, 2.0, -3.0),
        direction: Vector3x::new(1.0, 1.0, 0.0).normalize(),
        half_length: 2.0,
        radius: 1.2,
    };

    let marker = to_marker_proto_capsule(&capsule);
    let pose = marker
        .pose
        .as_ref()
        .expect("capsule marker should include pose");
    let quaternion = Quaternionx::new(
        pose.rw.expect("pose should include rw"),
        pose.rx.expect("pose should include rx"),
        pose.ry.expect("pose should include ry"),
        pose.rz.expect("pose should include rz"),
    );
    let direction_from_unit_z =
        Pose3::from_parts(Vector3x::zeros(), quaternion).rotation_matrix() * Vector3x::z();

    vector_approx_eq(direction_from_unit_z, capsule.direction, 1e-6);
    approx_eq(quaternion.norm(), 1.0, 1e-6);
    approx_eq(pose.tx.expect("pose should include tx"), -1.0, 1e-6);
    approx_eq(pose.ty.expect("pose should include ty"), 2.0, 1e-6);
    approx_eq(pose.tz.expect("pose should include tz"), -3.0, 1e-6);

    let shape = marker
        .shape
        .as_ref()
        .expect("capsule marker should include shape");
    let capsule_shape = shape
        .capsule
        .as_ref()
        .expect("marker shape should include capsule");
    assert_eq!(capsule_shape.length, Some(4.0));
    assert_eq!(capsule_shape.radius, Some(1.2));
}

#[test]
fn bounding_box_to_proto_matches_source_behavior() {
    let bounding_box = collision_checking::AlignedBox {
        low: Vector3x::new(-3.0, -4.0, 2.0),
        high: Vector3x::new(1.0, 2.0, 3.0),
    };

    let proto = to_bounding_box_proto(&bounding_box);

    assert_eq!(
        proto,
        collision_checking::AxisAlignedBoundingBox3dProto {
            min_corner: Some(vector_proto([-3.0, -4.0, 2.0])),
            max_corner: Some(vector_proto([1.0, 2.0, 3.0])),
        }
    );
}

#[test]
fn make_collision_state_proto_matches_source_valid_case() {
    let assembly = build_collision_state_fixture();
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    let mut model_options = ModelOptions::default();
    model_options.set_aabb_padding(10.0);
    checker
        .add_assembly(&assembly, &["joint_0"], &model_options)
        .expect("assembly should load");

    let mut obstacles = VoxelMapObject::<f64>::default();
    obstacles.resize_buffers(2);
    obstacles.add_sphere(
        Sphere {
            center: Vector3x::new(1.0, 2.0, 3.0),
            radius: 0.02,
        },
        0,
    );
    obstacles.add_sphere(
        Sphere {
            center: Vector3x::new(-2.0, -3.0, -4.0),
            radius: 0.1,
        },
        1,
    );

    assert_eq!(
        checker.disable_collision_pair("link_0", "link_1").code(),
        StatusCode::Ok
    );

    let mut scratch = checker.create_scratch();
    let options = distance_query_options();
    let coordinates = AssemblyCoordinates::with_joint_count(1);
    let mut result = checker.create_collision_result(options);
    assert_eq!(
        checker
            .compute_collisions(
                &obstacles,
                coordinates.view(),
                &options,
                &mut scratch,
                &mut result
            )
            .code(),
        StatusCode::Ok
    );

    let link_0_id = checker.get_object_id("link_0");
    let link_1_id = checker.get_object_id("link_1");
    let link_0_set = ObjectIdSet::from(link_0_id).as_set_type();
    let link_1_set = ObjectIdSet::from(link_1_id).as_set_type();
    let mut inclusion_set = ObjectIdSet::all();
    inclusion_set.remove_id(link_0_id).remove_id(link_1_id);

    let mut expected_object_names = K_VOXEL_MAP_IDS
        .iter()
        .enumerate()
        .map(|(index, id)| collision_state_proto::ObjectNameInfo {
            id_set: ObjectIdSet::from(*id).as_set_type(),
            name: format!("{}_{}", K_VOXEL_MAP_OBJECT_NAME, index),
        })
        .collect::<Vec<_>>();
    expected_object_names.extend([
        collision_state_proto::ObjectNameInfo {
            id_set: link_0_set,
            name: "link_0".to_owned(),
        },
        collision_state_proto::ObjectNameInfo {
            id_set: link_1_set,
            name: "link_1".to_owned(),
        },
    ]);

    let expected = CollisionStateProto {
        collision_objects: vec![
            collision_state_proto::CollisionObjectInfo {
                id_info: Some(collision_state_proto::ObjectIdInfo {
                    id_set: link_0_set,
                    inclusion_set: inclusion_set.as_set_type(),
                }),
                marker: Some(geometry_shapes::proto::CompositeMarker {
                    name: Some("link_0".to_owned()),
                    timeout: None,
                    pose: Some(identity_pose_proto()),
                    markers: vec![sphere_marker_proto(0.1, [0.0, 0.0, 0.0])],
                }),
                colliding: false,
                bounding_box: Some(collision_checking::AxisAlignedBoundingBox3dProto {
                    min_corner: Some(vector_proto([-10.1, -10.1, -10.1])),
                    max_corner: Some(vector_proto([10.1, 10.1, 10.1])),
                }),
            },
            collision_state_proto::CollisionObjectInfo {
                id_info: Some(collision_state_proto::ObjectIdInfo {
                    id_set: link_1_set,
                    inclusion_set: inclusion_set.as_set_type(),
                }),
                marker: Some(geometry_shapes::proto::CompositeMarker {
                    name: Some("link_1".to_owned()),
                    timeout: None,
                    pose: Some(identity_pose_proto()),
                    markers: vec![
                        sphere_marker_proto(0.1, [0.0, 0.0, 1.0]),
                        sphere_marker_proto(0.1, [0.0, 0.85, 1.0]),
                    ],
                }),
                colliding: false,
                bounding_box: Some(collision_checking::AxisAlignedBoundingBox3dProto {
                    min_corner: Some(vector_proto([-10.1, -10.1, -9.1])),
                    max_corner: Some(vector_proto([10.1, 10.95, 11.1])),
                }),
            },
        ],
        collision_objects_bounding_box: Some(collision_checking::AxisAlignedBoundingBox3dProto {
            min_corner: Some(vector_proto([-10.1, -10.1, -10.1])),
            max_corner: Some(vector_proto([10.1, 10.95, 11.1])),
        }),
        environment_map_object_info: Some(collision_state_proto::EnvironmentMapObjectInfo {
            id_info: Some(collision_state_proto::ObjectIdInfo {
                id_set: collision_checking::K_VOXEL_MAP_ID_SET.as_set_type(),
                inclusion_set: (!collision_checking::K_VOXEL_MAP_ID_SET).as_set_type(),
            }),
            spheres: Some(geometry_shapes::proto::CompositeMarker {
                name: Some(K_VOXEL_MAP_OBJECT_NAME.to_owned()),
                timeout: None,
                pose: Some(identity_pose_proto()),
                markers: vec![
                    sphere_marker_proto(0.02, [1.0, 2.0, 3.0]),
                    sphere_marker_proto(0.1, [-2.0, -3.0, -4.0]),
                ],
            }),
            sphere_ids: vec![
                ObjectIdSet::from(K_VOXEL_MAP_IDS[0]).as_set_type(),
                ObjectIdSet::from(K_VOXEL_MAP_IDS[0]).as_set_type(),
            ],
        }),
        object_names: expected_object_names,
    };

    let from_helper = make_collision_state_proto(
        |set| checker.get_object_name_from_id_set(set).to_owned(),
        &obstacles,
        &scratch.transformed_objects,
        &result,
    )
    .expect("helper proto generation should succeed");
    assert_eq!(from_helper, expected);

    let from_checker = checker
        .get_collision_state_proto(&obstacles, &scratch, &result)
        .expect("checker proto generation should succeed");
    assert_eq!(from_checker, expected);
}
