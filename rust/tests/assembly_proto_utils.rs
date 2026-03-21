use std::{
    any::Any,
    panic::{self, AssertUnwindSafe},
};

use collision_checking::{
    assembly_from_proto, assembly_make_shape_from_proto, assembly_shape_to_proto,
    assembly_to_proto, geometry_shapes, Assembly, AssemblyBoxShape, AssemblyCapsuleShape,
    AssemblyProto, AssemblyShape, GeometryType, JointCalibration, JointDynamics, JointLimits,
    JointParameters, JointType, LinkParameters, Matrix3x, Pose3, Quaternionx, ShapeInfoProto,
    StatusCode, Vector3x,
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

fn pose_proto(
    translation: [f64; 3],
    quaternion_wxyz: [f64; 4],
) -> collision_checking::proto::Pose3dProto {
    collision_checking::proto::Pose3dProto {
        tx: Some(translation[0]),
        ty: Some(translation[1]),
        tz: Some(translation[2]),
        rx: Some(quaternion_wxyz[1]),
        ry: Some(quaternion_wxyz[2]),
        rz: Some(quaternion_wxyz[3]),
        rw: Some(quaternion_wxyz[0]),
    }
}

fn identity_pose_proto() -> collision_checking::proto::Pose3dProto {
    pose_proto([0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0])
}

fn vector_proto(values: [f64; 3]) -> collision_checking::proto::Vector3dProto {
    collision_checking::proto::Vector3dProto {
        vec: values.into_iter().collect(),
    }
}

fn matrix_proto(values: [f64; 9]) -> collision_checking::proto::Matrix3dProto {
    collision_checking::proto::Matrix3dProto {
        mat: values.into_iter().collect(),
    }
}

fn box_primitive(size: [f64; 3]) -> geometry_shapes::proto::ShapePrimitive {
    geometry_shapes::proto::ShapePrimitive {
        r#box: Some(geometry_shapes::proto::Box {
            size: Some(vector_proto(size)),
        }),
        sphere: None,
        capsule: None,
        sub_shapes: Vec::new(),
    }
}

fn capsule_primitive(length: f64, radius: f64) -> geometry_shapes::proto::ShapePrimitive {
    geometry_shapes::proto::ShapePrimitive {
        r#box: None,
        sphere: None,
        capsule: Some(geometry_shapes::proto::Capsule {
            length: Some(length),
            radius: Some(radius),
        }),
        sub_shapes: Vec::new(),
    }
}

fn sphere_primitive(radius: f64) -> geometry_shapes::proto::ShapePrimitive {
    geometry_shapes::proto::ShapePrimitive {
        r#box: None,
        sphere: Some(geometry_shapes::proto::Sphere {
            radius: Some(radius),
        }),
        capsule: None,
        sub_shapes: Vec::new(),
    }
}

fn moved_shape(
    primitive: geometry_shapes::proto::ShapePrimitive,
    translation: [f64; 3],
) -> geometry_shapes::proto::MovedShape {
    geometry_shapes::proto::MovedShape {
        shape: Some(primitive),
        pose: Some(pose_proto(translation, [1.0, 0.0, 0.0, 0.0])),
    }
}

fn shape_info_with_primitive(
    primitive: geometry_shapes::proto::ShapePrimitive,
    translation: [f64; 3],
) -> ShapeInfoProto {
    ShapeInfoProto {
        shape: Some(collision_checking::proto::shape_info::Shape::Primitive(
            primitive,
        )),
        link_t_shape: Some(pose_proto(translation, [1.0, 0.0, 0.0, 0.0])),
    }
}

fn box_shape_info(size: [f64; 3]) -> ShapeInfoProto {
    shape_info_with_primitive(box_primitive(size), [0.0, 0.0, 0.0])
}

fn capsule_shape_info(length: f64, radius: f64, translation: [f64; 3]) -> ShapeInfoProto {
    shape_info_with_primitive(capsule_primitive(length, radius), translation)
}

fn all_ones_inertia() -> collision_checking::proto::Matrix3dProto {
    matrix_proto([1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
}

fn panic_message(payload: Box<dyn Any + Send>) -> String {
    if let Some(message) = payload.downcast_ref::<String>() {
        message.clone()
    } else if let Some(message) = payload.downcast_ref::<&str>() {
        (*message).to_owned()
    } else {
        String::new()
    }
}

fn assert_panics_with(substring: &str, f: impl FnOnce()) {
    let panic = panic::catch_unwind(AssertUnwindSafe(f)).expect_err("expected panic");
    assert!(
        panic_message(panic).contains(substring),
        "panic message did not contain {substring:?}"
    );
}

fn basic_joint_fixture_proto() -> AssemblyProto {
    AssemblyProto {
        name: String::new(),
        joints: vec![collision_checking::proto::Joint {
            name: "q0".to_owned(),
            parent_link_name: "l0".to_owned(),
            child_link_name: "l1".to_owned(),
            parent_t_joint: Some(identity_pose_proto()),
            axis: Some(vector_proto([1.0, 0.0, 0.0])),
            limits: Some(collision_checking::proto::joint::Limits {
                lower: -0.5,
                upper: 0.1,
                velocity: 0.3,
                acceleration: 0.4,
                jerk: 0.5,
                effort: 0.2,
            }),
            dynamics: Some(collision_checking::proto::joint::Dynamics {
                friction: 0.6,
                damping: 0.7,
            }),
            calibration: Some(collision_checking::proto::joint::Calibration {
                rising: 0.8,
                falling: 0.9,
                home: 1.0,
            }),
            r#type: collision_checking::proto::joint::Type::Revolute as i32,
        }],
        links: vec![
            collision_checking::proto::Link {
                name: "l0".to_owned(),
                collision_shapes: vec![box_shape_info([1.0, 1.0, 1.0])],
                visual_shapes: Vec::new(),
                inertial: Some(collision_checking::proto::Inertial {
                    link_t_inertial: Some(identity_pose_proto()),
                    inertia: Some(all_ones_inertia()),
                    mass: 65.47,
                }),
            },
            collision_checking::proto::Link {
                name: "l1".to_owned(),
                collision_shapes: Vec::new(),
                visual_shapes: vec![box_shape_info([1.0, 1.0, 1.0])],
                inertial: Some(collision_checking::proto::Inertial {
                    link_t_inertial: Some(identity_pose_proto()),
                    inertia: Some(all_ones_inertia()),
                    mass: 23.08,
                }),
            },
        ],
    }
}

fn round_trip_fixture_proto() -> AssemblyProto {
    AssemblyProto {
        name: String::new(),
        joints: vec![collision_checking::proto::Joint {
            name: "q0".to_owned(),
            parent_link_name: "l0".to_owned(),
            child_link_name: "l1".to_owned(),
            parent_t_joint: Some(identity_pose_proto()),
            axis: Some(vector_proto([1.0, 0.0, 0.0])),
            limits: Some(collision_checking::proto::joint::Limits {
                lower: -0.5,
                upper: 0.1,
                velocity: 0.3,
                acceleration: 0.4,
                jerk: 0.5,
                effort: 0.2,
            }),
            dynamics: Some(collision_checking::proto::joint::Dynamics {
                friction: 0.6,
                damping: 0.7,
            }),
            calibration: Some(collision_checking::proto::joint::Calibration {
                rising: 0.8,
                falling: 0.9,
                home: 1.0,
            }),
            r#type: collision_checking::proto::joint::Type::Revolute as i32,
        }],
        links: vec![
            collision_checking::proto::Link {
                name: "l0".to_owned(),
                collision_shapes: vec![box_shape_info([1.0, 1.0, 1.0])],
                visual_shapes: Vec::new(),
                inertial: Some(collision_checking::proto::Inertial {
                    link_t_inertial: Some(identity_pose_proto()),
                    inertia: Some(all_ones_inertia()),
                    mass: 65.47,
                }),
            },
            collision_checking::proto::Link {
                name: "l1".to_owned(),
                collision_shapes: vec![capsule_shape_info(1.0, 2.0, [1.0, 2.0, 3.0])],
                visual_shapes: vec![box_shape_info([1.0, 1.0, 1.0])],
                inertial: Some(collision_checking::proto::Inertial {
                    link_t_inertial: Some(identity_pose_proto()),
                    inertia: Some(all_ones_inertia()),
                    mass: 23.08,
                }),
            },
        ],
    }
}

#[test]
fn empty_assembly_proto_returns_internal() {
    let status =
        assembly_from_proto(&AssemblyProto::default()).expect_err("empty assembly should fail");
    assert_eq!(status.code(), StatusCode::Internal);
}

#[test]
fn missing_inertia_in_link_defaults_to_zero_matrix() {
    let assembly_proto = AssemblyProto {
        name: String::new(),
        joints: Vec::new(),
        links: vec![collision_checking::proto::Link {
            name: "link".to_owned(),
            collision_shapes: Vec::new(),
            visual_shapes: Vec::new(),
            inertial: Some(collision_checking::proto::Inertial {
                link_t_inertial: Some(identity_pose_proto()),
                inertia: None,
                mass: 2.0,
            }),
        }],
    };

    let assembly = assembly_from_proto(&assembly_proto).expect("assembly should parse");
    assert_eq!(assembly.get_link(0).parameters().inertia, Matrix3x::zeros());
}

#[test]
fn bad_inertia_in_link_panics() {
    let assembly_proto = AssemblyProto {
        name: String::new(),
        joints: Vec::new(),
        links: vec![collision_checking::proto::Link {
            name: "link".to_owned(),
            collision_shapes: Vec::new(),
            visual_shapes: Vec::new(),
            inertial: Some(collision_checking::proto::Inertial {
                link_t_inertial: Some(identity_pose_proto()),
                inertia: Some(matrix_proto([
                    -1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0,
                ])),
                mass: 2.0,
            }),
        }],
    };

    let panic = panic::catch_unwind(AssertUnwindSafe(|| {
        let _ = assembly_from_proto(&assembly_proto);
    }));
    assert!(panic.is_err(), "expected invalid inertia to panic");
}

#[test]
fn empty_visual_shape_in_link_returns_invalid_argument() {
    let assembly_proto = AssemblyProto {
        name: String::new(),
        joints: Vec::new(),
        links: vec![collision_checking::proto::Link {
            name: "link".to_owned(),
            collision_shapes: Vec::new(),
            visual_shapes: vec![ShapeInfoProto {
                shape: None,
                link_t_shape: Some(identity_pose_proto()),
            }],
            inertial: None,
        }],
    };

    let status = assembly_from_proto(&assembly_proto).expect_err("empty shape should fail");
    assert_eq!(status.code(), StatusCode::InvalidArgument);
}

#[test]
fn empty_collision_shape_in_link_returns_invalid_argument() {
    let assembly_proto = AssemblyProto {
        name: String::new(),
        joints: Vec::new(),
        links: vec![collision_checking::proto::Link {
            name: "link".to_owned(),
            collision_shapes: vec![ShapeInfoProto {
                shape: None,
                link_t_shape: Some(identity_pose_proto()),
            }],
            visual_shapes: Vec::new(),
            inertial: None,
        }],
    };

    let status = assembly_from_proto(&assembly_proto).expect_err("empty shape should fail");
    assert_eq!(status.code(), StatusCode::InvalidArgument);
}

#[test]
fn bad_joint_type_returns_out_of_range() {
    let assembly_proto = AssemblyProto {
        name: String::new(),
        joints: vec![collision_checking::proto::Joint {
            r#type: -1,
            ..collision_checking::proto::Joint::default()
        }],
        links: Vec::new(),
    };

    let status = assembly_from_proto(&assembly_proto).expect_err("bad joint type should fail");
    assert_eq!(status.code(), StatusCode::OutOfRange);
}

#[test]
fn duplicate_link_names_panic_with_uniqueness_message() {
    let assembly_proto = AssemblyProto {
        name: String::new(),
        joints: Vec::new(),
        links: vec![
            collision_checking::proto::Link {
                name: "link".to_owned(),
                ..collision_checking::proto::Link::default()
            },
            collision_checking::proto::Link {
                name: "link".to_owned(),
                ..collision_checking::proto::Link::default()
            },
        ],
    };

    assert_panics_with("is not unique", || {
        let _ = assembly_from_proto(&assembly_proto);
    });
}

#[test]
fn duplicate_joint_names_panic_with_uniqueness_message() {
    let assembly_proto = AssemblyProto {
        name: String::new(),
        joints: vec![
            collision_checking::proto::Joint {
                name: "q0".to_owned(),
                parent_link_name: "l0".to_owned(),
                child_link_name: "l1".to_owned(),
                parent_t_joint: Some(identity_pose_proto()),
                axis: Some(vector_proto([1.0, 0.0, 0.0])),
                r#type: collision_checking::proto::joint::Type::Fixed as i32,
                ..collision_checking::proto::Joint::default()
            },
            collision_checking::proto::Joint {
                name: "q0".to_owned(),
                parent_link_name: "l0".to_owned(),
                child_link_name: "l1".to_owned(),
                parent_t_joint: Some(identity_pose_proto()),
                axis: Some(vector_proto([1.0, 0.0, 0.0])),
                r#type: collision_checking::proto::joint::Type::Fixed as i32,
                ..collision_checking::proto::Joint::default()
            },
        ],
        links: vec![
            collision_checking::proto::Link {
                name: "l0".to_owned(),
                collision_shapes: vec![box_shape_info([1.0, 1.0, 1.0])],
                ..collision_checking::proto::Link::default()
            },
            collision_checking::proto::Link {
                name: "l1".to_owned(),
                collision_shapes: vec![box_shape_info([1.0, 1.0, 1.0])],
                ..collision_checking::proto::Link::default()
            },
        ],
    };

    assert_panics_with("is not unique", || {
        let _ = assembly_from_proto(&assembly_proto);
    });
}

#[test]
fn basic_assembly_joints_match_source_behavior() {
    let assembly =
        assembly_from_proto(&basic_joint_fixture_proto()).expect("assembly should parse");

    let l0 = assembly.find_link("l0").expect("l0 should exist");
    assert_eq!(l0.parameters().mass, 65.47);
    assert_eq!(l0.visual_geometry_storage_indices().len(), 0);
    assert_eq!(l0.collision_geometry_storage_indices().len(), 1);

    let l1 = assembly.find_link("l1").expect("l1 should exist");
    assert_eq!(l1.parameters().mass, 23.08);
    assert_eq!(l1.visual_geometry_storage_indices().len(), 1);
    assert_eq!(l1.collision_geometry_storage_indices().len(), 0);

    let joint = assembly.find_joint("q0").expect("q0 should exist");
    assert_eq!(
        assembly
            .get_link_by_storage_index(joint.parent_link_storage_index())
            .name(),
        "l0"
    );
    assert_eq!(
        assembly
            .get_link_by_storage_index(joint.child_link_storage_index())
            .name(),
        "l1"
    );
    assert_eq!(l0.child_joint_storage_indices(), &[0]);
    assert_eq!(l1.parent_joint_storage_index(), Some(0));

    let joint_params = joint.parameters();
    assert_eq!(joint_params.joint_type, JointType::Revolute);
    assert_eq!(joint_params.limits.lower, -0.5);
    assert_eq!(joint_params.limits.upper, 0.1);
    assert_eq!(joint_params.limits.effort, 0.2);
    assert_eq!(joint_params.limits.velocity, 0.3);
    assert_eq!(joint_params.limits.acceleration, 0.4);
    assert_eq!(joint_params.limits.jerk, 0.5);
    assert_eq!(joint_params.dynamics.friction, 0.6);
    assert_eq!(joint_params.dynamics.damping, 0.7);
    assert_eq!(joint_params.calibration.rising, 0.8);
    assert_eq!(joint_params.calibration.falling, 0.9);
    assert_eq!(joint_params.calibration.home, 1.0);
}

#[test]
fn from_proto_fixed_joints_have_zero_params() {
    let assembly_proto = AssemblyProto {
        name: String::new(),
        joints: vec![collision_checking::proto::Joint {
            name: "q0".to_owned(),
            parent_link_name: "l0".to_owned(),
            child_link_name: "l1".to_owned(),
            parent_t_joint: Some(identity_pose_proto()),
            axis: Some(vector_proto([1.0, 0.0, 0.0])),
            limits: Some(collision_checking::proto::joint::Limits {
                lower: -0.5,
                upper: 0.1,
                velocity: 0.3,
                acceleration: 0.4,
                jerk: 0.5,
                effort: 0.2,
            }),
            dynamics: Some(collision_checking::proto::joint::Dynamics {
                friction: 0.6,
                damping: 0.7,
            }),
            calibration: Some(collision_checking::proto::joint::Calibration {
                rising: 0.8,
                falling: 0.9,
                home: 1.0,
            }),
            r#type: collision_checking::proto::joint::Type::Fixed as i32,
        }],
        links: vec![
            collision_checking::proto::Link {
                name: "l0".to_owned(),
                collision_shapes: vec![box_shape_info([1.0, 1.0, 1.0])],
                ..collision_checking::proto::Link::default()
            },
            collision_checking::proto::Link {
                name: "l1".to_owned(),
                collision_shapes: vec![box_shape_info([1.0, 1.0, 1.0])],
                ..collision_checking::proto::Link::default()
            },
        ],
    };

    let assembly = assembly_from_proto(&assembly_proto).expect("assembly should parse");
    let joint_params = assembly
        .find_joint("q0")
        .expect("q0 should exist")
        .parameters();

    assert_eq!(joint_params.joint_type, JointType::Fixed);
    assert_eq!(joint_params.limits.lower, 0.0);
    assert_eq!(joint_params.limits.upper, 0.0);
    assert_eq!(joint_params.limits.effort, 0.0);
    assert_eq!(joint_params.limits.velocity, 0.0);
    assert_eq!(joint_params.limits.acceleration, 0.0);
    assert_eq!(joint_params.limits.jerk, 0.0);
    assert_eq!(joint_params.dynamics.friction, 0.0);
    assert_eq!(joint_params.dynamics.damping, 0.0);
    assert_eq!(joint_params.calibration.rising, 0.0);
    assert_eq!(joint_params.calibration.falling, 0.0);
    assert_eq!(joint_params.calibration.home, 0.0);
}

#[test]
fn to_proto_fixed_joints_have_zero_params() {
    let mut assembly = Assembly::new("");
    assembly.create_link("l0", LinkParameters::default());
    assembly.create_link("l1", LinkParameters::default());

    let params = JointParameters {
        joint_type: JointType::Fixed,
        limits: JointLimits {
            lower: 1.0,
            upper: 2.0,
            effort: 3.0,
            velocity: 4.0,
            acceleration: 5.0,
            jerk: 6.0,
        },
        dynamics: JointDynamics {
            friction: 7.0,
            damping: 8.0,
        },
        calibration: JointCalibration {
            rising: 9.0,
            falling: 10.0,
            home: 11.0,
        },
        ..JointParameters::default()
    };
    assembly.create_joint("q0", params, "l0", "l1");

    let assembly_proto = assembly_to_proto(&assembly).expect("proto conversion should succeed");
    assert_eq!(assembly_proto.joints.len(), 1);

    let joint = &assembly_proto.joints[0];
    let limits = joint
        .limits
        .as_ref()
        .expect("fixed joint should include limits");
    let dynamics = joint
        .dynamics
        .as_ref()
        .expect("fixed joint should include dynamics");
    let calibration = joint
        .calibration
        .as_ref()
        .expect("fixed joint should include calibration");

    assert_eq!(limits.lower, 0.0);
    assert_eq!(limits.upper, 0.0);
    assert_eq!(limits.effort, 0.0);
    assert_eq!(limits.velocity, 0.0);
    assert_eq!(limits.acceleration, 0.0);
    assert_eq!(limits.jerk, 0.0);
    assert_eq!(dynamics.friction, 0.0);
    assert_eq!(dynamics.damping, 0.0);
    assert_eq!(calibration.rising, 0.0);
    assert_eq!(calibration.falling, 0.0);
    assert_eq!(calibration.home, 0.0);
}

#[test]
fn to_proto_round_trip_matches_source_behavior() {
    let assembly_proto = round_trip_fixture_proto();
    let assembly = assembly_from_proto(&assembly_proto).expect("assembly should parse");
    let assembly_proto_result =
        assembly_to_proto(&assembly).expect("proto conversion should succeed");

    assert_eq!(assembly_proto_result, assembly_proto);
}

#[test]
fn shape_helpers_round_trip_nested_composite_sub_shapes() {
    let nested_primitive = geometry_shapes::proto::ShapePrimitive {
        r#box: None,
        sphere: None,
        capsule: None,
        sub_shapes: vec![
            moved_shape(sphere_primitive(0.25), [1.0, 0.0, 0.0]),
            moved_shape(box_primitive([0.5, 0.6, 0.7]), [0.0, 1.0, 0.0]),
        ],
    };
    let shape_proto = ShapeInfoProto {
        shape: Some(collision_checking::proto::shape_info::Shape::Primitive(
            geometry_shapes::proto::ShapePrimitive {
                r#box: None,
                sphere: None,
                capsule: None,
                sub_shapes: vec![
                    moved_shape(capsule_primitive(0.8, 0.1), [0.0, 0.0, 1.0]),
                    moved_shape(nested_primitive, [2.0, 3.0, 4.0]),
                ],
            },
        )),
        link_t_shape: Some(pose_proto([5.0, 6.0, 7.0], [1.0, 0.0, 0.0, 0.0])),
    };

    let shape = assembly_make_shape_from_proto(&shape_proto).expect("shape should parse");
    let geometry_shapes::Shape::CompositeShape(composite_shape) = &shape else {
        panic!("expected composite runtime shape");
    };
    assert_eq!(
        composite_shape.local_transform(),
        &pose([5.0, 6.0, 7.0], [1.0, 0.0, 0.0, 0.0])
    );
    assert_eq!(composite_shape.shapes().len(), 2);
    let geometry_shapes::Shape::CompositeShape(nested_shape) = &composite_shape.shapes()[1] else {
        panic!("expected nested composite shape");
    };
    assert_eq!(nested_shape.shapes().len(), 2);

    let round_trip = assembly_shape_to_proto(&shape).expect("shape should round trip");
    assert_eq!(round_trip, shape_proto);
}

#[test]
fn assembly_round_trip_preserves_composite_collision_shape() {
    let composite_shape = ShapeInfoProto {
        shape: Some(collision_checking::proto::shape_info::Shape::Primitive(
            geometry_shapes::proto::ShapePrimitive {
                r#box: None,
                sphere: None,
                capsule: None,
                sub_shapes: vec![
                    moved_shape(sphere_primitive(0.3), [0.1, 0.2, 0.3]),
                    moved_shape(box_primitive([0.4, 0.5, 0.6]), [0.7, 0.8, 0.9]),
                ],
            },
        )),
        link_t_shape: Some(pose_proto([1.0, 2.0, 3.0], [1.0, 0.0, 0.0, 0.0])),
    };
    let assembly_proto = AssemblyProto {
        name: "composite".to_owned(),
        joints: Vec::new(),
        links: vec![collision_checking::proto::Link {
            name: "link".to_owned(),
            collision_shapes: vec![composite_shape.clone()],
            visual_shapes: Vec::new(),
            inertial: Some(collision_checking::proto::Inertial {
                link_t_inertial: Some(identity_pose_proto()),
                inertia: Some(matrix_proto([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])),
                mass: 1.0,
            }),
        }],
    };

    let assembly = assembly_from_proto(&assembly_proto).expect("assembly should parse");
    let link = assembly.find_link("link").expect("link should exist");
    let geometry = assembly.get_geometry(link.collision_geometry_storage_indices()[0]);
    let runtime_shape = geometry
        .shape()
        .as_runtime()
        .expect("composite shapes should be stored as runtime shapes");
    let geometry_shapes::Shape::CompositeShape(composite_shape_runtime) = runtime_shape else {
        panic!("expected composite runtime shape");
    };
    assert_eq!(
        composite_shape_runtime.local_transform(),
        &pose([1.0, 2.0, 3.0], [1.0, 0.0, 0.0, 0.0])
    );
    assert_eq!(composite_shape_runtime.shapes().len(), 2);

    let round_trip = assembly_to_proto(&assembly).expect("assembly should round trip");
    assert_eq!(round_trip, assembly_proto);
}

#[test]
fn round_trip_preserves_programmatic_shape_pose_and_inertial_data() {
    let mut assembly = Assembly::new("fixture");
    let link = assembly.create_link(
        "l0",
        LinkParameters {
            link_pose_inertial: pose([0.1, 0.2, 0.3], [1.0, 0.0, 0.0, 0.0]),
            mass: 4.5,
            inertia: Matrix3x::new(1.0, 0.1, 0.2, 0.1, 2.0, 0.3, 0.2, 0.3, 3.0),
        },
    );
    assembly.create_geometry(
        "box",
        GeometryType::Collision,
        AssemblyShape::Box(AssemblyBoxShape {
            size: Vector3x::new(1.0, 2.0, 3.0),
            local_pose: pose([4.0, 5.0, 6.0], [1.0, 0.0, 0.0, 0.0]),
        }),
        link,
    );
    assembly.create_geometry(
        "capsule",
        GeometryType::Visual,
        AssemblyShape::Capsule(AssemblyCapsuleShape {
            length: 7.0,
            radius: 8.0,
            local_pose: pose([9.0, 10.0, 11.0], [1.0, 0.0, 0.0, 0.0]),
        }),
        link,
    );

    let proto = assembly_to_proto(&assembly).expect("proto conversion should succeed");
    let reparsed = assembly_from_proto(&proto).expect("reparse should succeed");
    let reparsed_link = reparsed.find_link("l0").expect("l0 should exist");

    assert_eq!(reparsed_link.parameters().mass, 4.5);
    assert_eq!(
        reparsed_link.parameters().link_pose_inertial,
        pose([0.1, 0.2, 0.3], [1.0, 0.0, 0.0, 0.0])
    );
    assert_eq!(
        reparsed_link.parameters().inertia,
        Matrix3x::new(1.0, 0.1, 0.2, 0.1, 2.0, 0.3, 0.2, 0.3, 3.0)
    );
    assert_eq!(reparsed_link.collision_geometry_storage_indices().len(), 1);
    assert_eq!(reparsed_link.visual_geometry_storage_indices().len(), 1);
}
