use std::collections::BTreeSet;

use collision_checking::{
    Assembly, AssemblyBoxShape, AssemblyCapsuleShape, AssemblyConnectivity,
    AssemblyConnectivityWithStrings, AssemblyShape, GeometryType, JointParameters, JointType,
    LinkContact, LinkParameters, Matrix3x, Pose3, Quaternionx, Vector3x,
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

fn box_shape(size: [f64; 3]) -> AssemblyShape {
    AssemblyShape::Box(AssemblyBoxShape {
        size: Vector3x::new(size[0], size[1], size[2]),
        local_pose: Pose3::identity(),
    })
}

fn capsule_shape(length: f64, radius: f64) -> AssemblyShape {
    AssemblyShape::Capsule(AssemblyCapsuleShape {
        length,
        radius,
        local_pose: Pose3::identity(),
    })
}

fn assert_unordered_eq<T>(
    actual: impl IntoIterator<Item = T>,
    expected: impl IntoIterator<Item = T>,
) where
    T: Ord + std::fmt::Debug,
{
    let actual = actual.into_iter().collect::<BTreeSet<_>>();
    let expected = expected.into_iter().collect::<BTreeSet<_>>();
    assert_eq!(actual, expected);
}

fn build_branching_assembly() -> Assembly {
    let mut assembly = Assembly::new("kinematics");
    let root_link = assembly
        .create_link("root_link", LinkParameters::default())
        .unwrap();
    assembly
        .create_geometry(
            "box",
            GeometryType::Visual,
            box_shape([1.0, 1.0, 1.0]),
            root_link,
        )
        .unwrap();

    let link1 = assembly
        .create_link("link1", LinkParameters::default())
        .unwrap();
    assembly
        .create_geometry(
            "box",
            GeometryType::Visual,
            box_shape([1.0, 1.0, 1.0]),
            link1,
        )
        .unwrap();

    let link2 = assembly
        .create_link("link2", LinkParameters::default())
        .unwrap();
    assembly
        .create_geometry(
            "box",
            GeometryType::Visual,
            box_shape([1.0, 1.0, 1.0]),
            link2,
        )
        .unwrap();

    let link3 = assembly
        .create_link("link3", LinkParameters::default())
        .unwrap();
    assembly
        .create_geometry(
            "box",
            GeometryType::Visual,
            box_shape([1.0, 1.0, 1.0]),
            link3,
        )
        .unwrap();

    let link4 = assembly
        .create_link("link4", LinkParameters::default())
        .unwrap();
    assembly
        .create_geometry(
            "box",
            GeometryType::Visual,
            box_shape([1.0, 1.0, 1.0]),
            link4,
        )
        .unwrap();

    let joint1 = JointParameters {
        parent_pose_joint: pose([0.0, 0.5, 0.0], [1.0, 0.0, 0.0, 0.0]),
        ..JointParameters::default()
    };
    assembly
        .create_joint("joint1", joint1, "root_link", "link1")
        .unwrap();

    let joint2 = JointParameters {
        parent_pose_joint: pose([0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 0.0]),
        ..JointParameters::default()
    };
    assembly
        .create_joint("joint2", joint2, "link1", "link2")
        .unwrap();

    let joint3 = JointParameters {
        parent_pose_joint: pose([0.0, -0.5, 0.0], [1.0, 0.0, 0.0, 0.0]),
        ..JointParameters::default()
    };
    assembly
        .create_joint("joint3", joint3, "root_link", "link3")
        .unwrap();

    let joint4 = JointParameters {
        parent_pose_joint: pose([0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 0.0]),
        ..JointParameters::default()
    };
    assembly
        .create_joint("joint4", joint4, "link3", "link4")
        .unwrap();

    assert!(assembly.finalize().ok());
    assembly
}

fn build_clone_fixture() -> Assembly {
    let mut assembly = Assembly::new("TwoLegs");

    let root_link = assembly
        .create_link("root_link", LinkParameters::default())
        .unwrap();
    assembly
        .create_geometry(
            "root_box",
            GeometryType::Visual,
            box_shape([1.0, 1.0, 1.0]),
            root_link,
        )
        .unwrap();

    let link1 = assembly
        .create_link(
            "link1",
            LinkParameters {
                link_pose_inertial: pose([0.25, 0.2, 0.1], [1.0, 0.0, 0.0, 0.0]),
                mass: 5.0,
                inertia: Matrix3x::new(1.0, 0.2, 0.0, 0.2, 0.8, 0.0, 0.0, 0.0, 0.3),
            },
        )
        .unwrap();
    assembly
        .create_geometry(
            "link1_box",
            GeometryType::Visual,
            box_shape([1.0, 1.0, 1.0]),
            link1,
        )
        .unwrap();

    let link2 = assembly
        .create_link("link2", LinkParameters::default())
        .unwrap();
    assembly
        .create_geometry(
            "link2_capsule",
            GeometryType::Visual,
            capsule_shape(2.0, 0.3),
            link2,
        )
        .unwrap();

    let _link3 = assembly
        .create_link("link3", LinkParameters::default())
        .unwrap();
    let _link4 = assembly
        .create_link("link4", LinkParameters::default())
        .unwrap();
    let end_effector = assembly
        .create_link("end_effector_link", LinkParameters::default())
        .unwrap();
    assembly
        .create_geometry(
            "ee_box",
            GeometryType::Visual,
            box_shape([1.0, 1.0, 1.0]),
            end_effector,
        )
        .unwrap();

    let joint1 = JointParameters {
        axis: Vector3x::new(0.0, 1.0, 0.0),
        parent_pose_joint: pose([0.0, 0.5, 0.0], [1.0, 0.0, 0.0, 0.0]),
        limits: collision_checking::JointLimits {
            velocity: 10.0,
            ..collision_checking::JointLimits::default()
        },
        ..JointParameters::default()
    };
    assembly
        .create_joint("joint1", joint1, "root_link", "link1")
        .unwrap();

    let joint2 = JointParameters {
        axis: Vector3x::new(1.0, 0.0, 0.0),
        parent_pose_joint: pose([0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 0.0]),
        limits: collision_checking::JointLimits {
            lower: -2.0,
            upper: 3.0,
            ..collision_checking::JointLimits::default()
        },
        dynamics: collision_checking::JointDynamics {
            damping: 0.1,
            friction: 0.2,
        },
        calibration: collision_checking::JointCalibration {
            rising: 0.3,
            falling: 0.4,
            home: 0.5,
        },
        ..JointParameters::default()
    };
    assembly
        .create_joint("joint2", joint2, "link1", "link2")
        .unwrap();

    let joint3 = JointParameters {
        axis: Vector3x::new(1.0, 0.0, 0.0),
        parent_pose_joint: pose([0.0, -0.5, 0.0], [1.0, 0.0, 0.0, 0.0]),
        ..JointParameters::default()
    };
    assembly
        .create_joint("joint3", joint3, "root_link", "link3")
        .unwrap();

    let joint4 = JointParameters {
        axis: Vector3x::new(1.0, 0.0, 0.0),
        parent_pose_joint: pose([0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 0.0]),
        ..JointParameters::default()
    };
    assembly
        .create_joint("joint4", joint4, "link3", "link4")
        .unwrap();

    let fixed_joint = JointParameters {
        joint_type: JointType::Fixed,
        axis: Vector3x::new(1.0, 0.0, 0.0),
        parent_pose_joint: pose([1.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]),
        ..JointParameters::default()
    };
    assembly
        .create_joint(
            "attachEndEffector",
            fixed_joint,
            "link4",
            "end_effector_link",
        )
        .unwrap();

    *assembly
        .find_link_mut("link1")
        .expect("link1 must exist")
        .contact_mut() = Some(LinkContact {
        friction_anchor: true,
        stiffness: Some(10.0),
        damping: Some(1.0),
        lateral_friction: Some(0.5),
        rolling_friction: Some(0.25),
        spinning_friction: Some(0.125),
    });

    assert!(assembly.finalize().ok());
    assembly
}

fn add_revolute_joint(assembly: &mut Assembly, name: &str, parent: &str, child: &str) {
    let params = JointParameters {
        axis: Vector3x::new(1.0, 0.0, 0.0),
        ..JointParameters::default()
    };
    assembly.create_joint(name, params, parent, child).unwrap();
}

fn add_fixed_joint(assembly: &mut Assembly, name: &str, parent: &str, child: &str) {
    let params = JointParameters {
        joint_type: JointType::Fixed,
        ..JointParameters::default()
    };
    assembly.create_joint(name, params, parent, child).unwrap();
}

fn build_connectivity_fixture() -> Assembly {
    let mut assembly = Assembly::new("test");
    for name in ["root", "A", "B", "C", "D", "E", "F", "G", "H"] {
        assembly
            .create_link(name, LinkParameters::default())
            .unwrap();
    }

    add_fixed_joint(&mut assembly, "root_A", "root", "A");
    add_revolute_joint(&mut assembly, "root_F", "root", "F");
    add_revolute_joint(&mut assembly, "F_H", "F", "H");
    add_revolute_joint(&mut assembly, "F_G", "F", "G");
    add_fixed_joint(&mut assembly, "A_B", "A", "B");
    add_fixed_joint(&mut assembly, "A_C", "A", "C");
    add_revolute_joint(&mut assembly, "C_D", "C", "D");
    add_revolute_joint(&mut assembly, "B_E", "B", "E");

    assert!(assembly.finalize().ok());
    assembly
}

#[test]
fn create_explicitly_matches_source_branching_counts_and_ordering() {
    let assembly = build_branching_assembly();

    assert!(assembly.has_branching());
    assert!(!assembly.is_serial_chain());
    assert_eq!(assembly.dof_count(), 4);

    let link_names = (0..assembly.link_count())
        .map(|index| assembly.get_link(index).name().to_owned())
        .collect::<Vec<_>>();
    assert_eq!(
        link_names,
        vec!["root_link", "link3", "link4", "link1", "link2"]
    );

    let joint_names = (0..assembly.joint_count())
        .map(|index| assembly.get_joint(index).name().to_owned())
        .collect::<Vec<_>>();
    assert_eq!(joint_names, vec!["joint3", "joint1", "joint4", "joint2"]);
    assert_eq!(assembly.get_joint(0).dof_index(0), 0);
    assert_eq!(assembly.get_joint(1).dof_index(0), 1);
    assert_eq!(assembly.get_joint(2).dof_index(0), 2);
    assert_eq!(assembly.get_joint(3).dof_index(0), 3);

    let last_box = assembly
        .find_geometry("box")
        .expect("box geometry must exist");
    assert_eq!(
        assembly
            .get_link_by_storage_index(last_box.link_storage_index())
            .name(),
        "link4"
    );
}

#[test]
fn clone_matches_source_behavior_and_does_not_copy_contact() {
    let assembly = build_clone_fixture();
    let non_finalized_clone = assembly.clone_with_auto_finalize(false);
    assert!(!non_finalized_clone.is_finalized());
    assert!(non_finalized_clone
        .find_link("link1")
        .unwrap()
        .contact()
        .is_none());

    let clone = assembly.clone();
    assert!(clone.is_finalized());
    assert_eq!(assembly.name(), clone.name());
    assert_eq!(assembly.has_branching(), clone.has_branching());
    assert_eq!(assembly.is_serial_chain(), clone.is_serial_chain());
    assert_eq!(assembly.dof_count(), clone.dof_count());
    assert_eq!(assembly.link_count(), clone.link_count());
    assert_eq!(assembly.joint_count(), clone.joint_count());
    assert_eq!(assembly.geometry_count(), clone.geometry_count());
    assert!(clone.find_link("link1").unwrap().contact().is_none());

    for index in 0..assembly.link_count() {
        let link_a = assembly.get_link(index);
        let link_b = clone.get_link(index);
        assert_eq!(link_a.index(), link_b.index());
        assert_eq!(link_a.name(), link_b.name());
        assert_eq!(
            link_a.child_joint_storage_indices().len(),
            link_b.child_joint_storage_indices().len()
        );
        assert_eq!(link_a.parameters().mass, link_b.parameters().mass);
        assert_eq!(
            link_a.parameters().link_pose_inertial,
            link_b.parameters().link_pose_inertial
        );
        assert_eq!(link_a.parameters().inertia, link_b.parameters().inertia);
    }

    for index in 0..assembly.joint_count() {
        let joint_a = assembly.get_joint(index);
        let joint_b = clone.get_joint(index);
        assert_eq!(joint_a.index(), joint_b.index());
        assert_eq!(joint_a.name(), joint_b.name());
        assert_eq!(joint_a.dof_count(), joint_b.dof_count());
        assert_eq!(joint_a.dof_index(0), joint_b.dof_index(0));
        assert_eq!(
            assembly
                .get_link_by_storage_index(joint_a.parent_link_storage_index())
                .name(),
            clone
                .get_link_by_storage_index(joint_b.parent_link_storage_index())
                .name()
        );
        assert_eq!(joint_a.parameters(), joint_b.parameters());
    }

    for index in 0..assembly.geometry_count() {
        let geometry_a = assembly.get_geometry(index);
        let geometry_b = clone.get_geometry(index);
        assert_eq!(geometry_a.name(), geometry_b.name());
        assert_eq!(geometry_a.geometry_type(), geometry_b.geometry_type());
        assert_eq!(
            assembly
                .get_link_by_storage_index(geometry_a.link_storage_index())
                .name(),
            clone
                .get_link_by_storage_index(geometry_b.link_storage_index())
                .name()
        );
        assert_eq!(geometry_a.shape(), geometry_b.shape());
    }
}

#[test]
fn joint_axes_are_normalized_and_zero_axis_panics_for_non_fixed() {
    let mut assembly = Assembly::new("assembly");
    assembly
        .create_link("root_link", LinkParameters::default())
        .unwrap();
    assembly
        .create_link("child_link", LinkParameters::default())
        .unwrap();
    assembly
        .create_link("grandchild_link", LinkParameters::default())
        .unwrap();

    let revolute = JointParameters {
        axis: Vector3x::new(-0.1, 0.0, 0.0),
        ..JointParameters::default()
    };
    assembly
        .create_joint("joint1", revolute, "root_link", "child_link")
        .unwrap();

    let fixed = JointParameters {
        joint_type: JointType::Fixed,
        axis: Vector3x::zeros(),
        ..JointParameters::default()
    };
    assembly
        .create_joint("joint2", fixed, "child_link", "grandchild_link")
        .unwrap();

    assert_eq!(
        assembly.find_joint("joint1").unwrap().parameters().axis,
        Vector3x::new(-1.0, 0.0, 0.0)
    );
    assert_eq!(
        assembly.find_joint("joint2").unwrap().parameters().axis,
        Vector3x::zeros()
    );

    let panic_message = std::panic::catch_unwind(|| {
        let mut bad_assembly = Assembly::new("assembly");
        bad_assembly
            .create_link("root_link", LinkParameters::default())
            .unwrap();
        bad_assembly
            .create_link("child_link", LinkParameters::default())
            .unwrap();
        let bad_joint = JointParameters {
            axis: Vector3x::zeros(),
            ..JointParameters::default()
        };
        bad_assembly
            .create_joint("joint", bad_joint, "root_link", "child_link")
            .unwrap();
    })
    .expect_err("zero-axis revolute joint should panic");
    let panic_text = if let Some(message) = panic_message.downcast_ref::<String>() {
        message.clone()
    } else if let Some(message) = panic_message.downcast_ref::<&str>() {
        (*message).to_owned()
    } else {
        String::new()
    };
    assert!(panic_text.contains("zero axis"));
}

#[test]
fn connectivity_matches_source_fixed_and_one_movable_joint_behavior() {
    let assembly = build_connectivity_fixture();
    let fixed_only = AssemblyConnectivity::new(&assembly, 0);
    let one_movable = AssemblyConnectivity::new(&assembly, 1);

    assert!(fixed_only.get_connected_link_indices(-1).is_empty());
    assert!(one_movable.get_connected_link_indices(-1).is_empty());

    let index = |name: &str| assembly.find_link(name).unwrap().index() as usize;

    assert_unordered_eq(
        fixed_only
            .get_connected_link_indices(index("root") as i32)
            .iter()
            .copied(),
        [index("root"), index("A"), index("B"), index("C")],
    );
    assert_unordered_eq(
        fixed_only
            .get_connected_link_indices(index("D") as i32)
            .iter()
            .copied(),
        [index("D")],
    );
    assert_unordered_eq(
        one_movable
            .get_connected_link_indices(index("root") as i32)
            .iter()
            .copied(),
        [
            index("root"),
            index("A"),
            index("B"),
            index("C"),
            index("D"),
            index("E"),
            index("F"),
        ],
    );
    assert_unordered_eq(
        one_movable
            .get_connected_link_indices(index("F") as i32)
            .iter()
            .copied(),
        [
            index("F"),
            index("G"),
            index("H"),
            index("root"),
            index("A"),
            index("B"),
            index("C"),
        ],
    );
}

#[test]
fn string_connectivity_matches_source_behavior() {
    let assembly = build_connectivity_fixture();
    let connectivity = AssemblyConnectivityWithStrings::new(&assembly, 1);

    assert!(connectivity
        .get_connected_link_names("no_such_link")
        .is_empty());
    assert_unordered_eq(
        connectivity
            .get_connected_link_names("root")
            .iter()
            .map(String::as_str),
        ["root", "A", "B", "C", "D", "E", "F"],
    );
    assert_unordered_eq(
        connectivity
            .get_connected_link_names("G")
            .iter()
            .map(String::as_str),
        ["G", "F"],
    );
}

#[test]
fn joint_mutable_parameters_only_allow_safe_mutations() {
    // This test verifies that the Joint API enforces immutability of
    // joint type and axis (matching the C++ API design), while allowing
    // mutation of limits, dynamics, and calibration.

    let mut assembly = Assembly::new("test");
    assembly
        .create_link("link1", LinkParameters::default())
        .unwrap();
    assembly
        .create_link("link2", LinkParameters::default())
        .unwrap();

    let joint_params = JointParameters {
        joint_type: JointType::Revolute,
        axis: Vector3x::new(0.0, 1.0, 0.0),
        ..Default::default()
    };

    assembly
        .create_joint("joint1", joint_params, "link1", "link2")
        .unwrap();

    // Read-only access to all parameters (including immutable ones)
    let joint = assembly.find_joint("joint1").unwrap();
    assert_eq!(joint.parameters().joint_type, JointType::Revolute);
    assert_eq!(joint.parameters().axis, Vector3x::new(0.0, 1.0, 0.0));

    // Mutable access to limits, dynamics, and calibration
    let joint_mut = assembly.find_joint_mut("joint1").unwrap();
    joint_mut.limits_mut().lower = -1.5;
    joint_mut.limits_mut().upper = 1.5;
    joint_mut.dynamics_mut().friction = 0.1;
    joint_mut.dynamics_mut().damping = 0.05;
    joint_mut.calibration_mut().home = 0.5;

    // Verify mutations took effect
    let joint = assembly.find_joint("joint1").unwrap();
    assert_eq!(joint.parameters().limits.lower, -1.5);
    assert_eq!(joint.parameters().limits.upper, 1.5);
    assert_eq!(joint.parameters().dynamics.friction, 0.1);
    assert_eq!(joint.parameters().dynamics.damping, 0.05);
    assert_eq!(joint.parameters().calibration.home, 0.5);

    // Immutable fields remain unchanged
    assert_eq!(joint.parameters().joint_type, JointType::Revolute);
    assert_eq!(joint.parameters().axis, Vector3x::new(0.0, 1.0, 0.0));

    // Note: There is no parameters_mut() method anymore, so it's impossible to
    // accidentally mutate joint_type or axis after construction.
}
