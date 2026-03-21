use collision_checking::{
    compute_poses, Assembly, AssemblyCoordinates, AssemblyKinematics, AssemblyPoses, AssemblyShape,
    AssemblySphereShape, GeometryType, JointParameters, JointType, LinkParameters, Matrix3x, Pose3,
    Quaternionx, Vector3x,
};
use num_traits::Float;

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

fn sphere_shape(radius: f64) -> AssemblyShape {
    AssemblyShape::Sphere(AssemblySphereShape {
        radius,
        local_pose: Pose3::identity(),
    })
}

fn build_kinematics_fixture() -> Assembly {
    let mut assembly = Assembly::new("kinematics");
    assembly.create_link("root", LinkParameters::default());
    assembly.create_link("empty_leaf", LinkParameters::default());
    let _link_1 = assembly.create_link("link_1", LinkParameters::default());
    let link_2 = assembly.create_link("link_2", LinkParameters::default());
    assembly.create_geometry(
        "leaf_sphere",
        GeometryType::Collision,
        sphere_shape(0.1),
        link_2,
    );

    let revolute = JointParameters {
        parent_pose_joint: pose([1.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]),
        axis: Vector3x::new(0.0, 0.0, 1.0),
        joint_type: JointType::Revolute,
        ..JointParameters::default()
    };
    assembly.create_joint("revolute_joint", revolute, "root", "link_1");

    let fixed = JointParameters {
        parent_pose_joint: pose([1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0]),
        joint_type: JointType::Fixed,
        ..JointParameters::default()
    };
    assembly.create_joint("fixed_joint", fixed, "link_1", "empty_leaf");

    let prismatic = JointParameters {
        parent_pose_joint: pose([1.0, 1.0, 0.0], [0.0, 1.0, 0.0, 0.0]),
        axis: Vector3x::new(0.0, 1.0, 0.0),
        joint_type: JointType::Prismatic,
        ..JointParameters::default()
    };
    assembly.create_joint("prismatic_joint", prismatic, "link_1", "link_2");

    assert!(assembly.finalize().ok());
    assembly
}

fn set_coordinates<Scalar>(coordinates: &mut AssemblyCoordinates<Scalar>, input: [Scalar; 9])
where
    Scalar: nalgebra::RealField + num_traits::Float + Default,
{
    let mut view = coordinates.view_mut();
    view.set_odom_quaternion_root(Quaternionx::new(input[0], input[1], input[2], input[3]));
    view.set_odom_translation_root(Vector3x::new(input[4], input[5], input[6]));
    view.set_joint_positions_from_slice(&input[7..]);
}

fn assert_pose_output_matches<Scalar>(
    poses: &AssemblyPoses<Scalar>,
    expected: [[Scalar; 12]; 4],
    epsilon: Scalar,
) where
    Scalar: nalgebra::RealField + num_traits::Float + Default + std::fmt::Debug,
{
    assert_eq!(poses.pose_count(), expected.len());
    for (pose_index, expected_pose) in expected.iter().enumerate() {
        for row in 0..3 {
            for col in 0..3 {
                let actual = poses.odom_rotation_link[pose_index][(row, col)];
                let target = expected_pose[3 * row + col];
                assert!(
                    Float::abs(actual - target) <= epsilon,
                    "rotation mismatch at pose {}, ({}, {}): {:?} vs {:?}",
                    pose_index,
                    row,
                    col,
                    actual,
                    target
                );
            }
        }
        for axis in 0..3 {
            let actual = poses.odom_translation_link[pose_index][axis];
            let target = expected_pose[9 + axis];
            assert!(
                Float::abs(actual - target) <= epsilon,
                "translation mismatch at pose {}, axis {}: {:?} vs {:?}",
                pose_index,
                axis,
                actual,
                target
            );
        }
    }
}

#[test]
fn create_for_assembly_rejects_unknown_and_fixed_joint_orders() {
    let assembly = build_kinematics_fixture();

    let status = AssemblyKinematics::<f64>::create_for_assembly(
        &assembly,
        &["revolute_joint", "no_such_joint"],
    )
    .expect_err("unknown joint should be rejected");
    assert_eq!(
        status.code(),
        collision_checking::StatusCode::InvalidArgument
    );

    let status = AssemblyKinematics::<f64>::create_for_assembly(
        &assembly,
        &["revolute_joint", "fixed_joint"],
    )
    .expect_err("fixed joint should be rejected from joint_order");
    assert_eq!(
        status.code(),
        collision_checking::StatusCode::InvalidArgument
    );
}

#[allow(clippy::excessive_precision)]
#[test]
fn compute_poses_matches_first_source_double_golden_case() {
    let assembly = build_kinematics_fixture();
    let kinematics = AssemblyKinematics::<f64>::create_for_assembly(
        &assembly,
        &["revolute_joint", "prismatic_joint"],
    )
    .unwrap();
    let mut poses = AssemblyPoses::new(kinematics.links.size());
    let mut coordinates = AssemblyCoordinates::with_joint_count(2);
    set_coordinates(
        &mut coordinates,
        [
            3.69974081261311039e-01,
            -8.43778746322839668e-01,
            3.40448033704709774e-01,
            1.87754474767721002e-01,
            -6.27741212255572556e-03,
            -7.94170475746939664e-01,
            -7.02454539885096763e-01,
            4.50528633468994452e-02,
            6.12132147080535538e-01,
        ],
    );

    compute_poses(&kinematics, coordinates.view(), &mut poses);

    assert_eq!(
        (0..assembly.link_count())
            .map(|index| assembly.get_link(index).name().to_owned())
            .collect::<Vec<_>>(),
        vec!["root", "link_1", "link_2", "empty_leaf"]
    );

    assert_pose_output_matches(
        &poses,
        [
            [
                6.97686787102588024e-01,
                -7.13454208744646934e-01,
                -6.49325736977819923e-02,
                -4.35597051525096646e-01,
                -4.94428631082891590e-01,
                7.52193816425089201e-01,
                -5.68760367646261367e-01,
                -4.96511249409364641e-01,
                -6.55734872799092594e-01,
                -6.27741212255572556e-03,
                -7.94170475746939664e-01,
                -7.02454539885096763e-01,
            ],
            [
                7.29111120579169159e-01,
                6.81308105573954270e-01,
                6.49325736977819923e-02,
                -4.12887156766682528e-01,
                5.13545186238742457e-01,
                -7.52193816425089201e-01,
                -5.45821554745608450e-01,
                5.21623050650798503e-01,
                6.55734872799092594e-01,
                6.91409374980032299e-01,
                -1.22976752727203631e+00,
                -1.27121490753135813e+00,
            ],
            [
                7.29111120579169159e-01,
                -6.81308105573954270e-01,
                -6.49325736977819923e-02,
                -4.12887156766682528e-01,
                -5.13545186238742457e-01,
                7.52193816425089201e-01,
                -5.45821554745608450e-01,
                -5.21623050650798503e-01,
                -6.55734872799092594e-01,
                1.68477800764479890e+00,
                -1.44346701527517141e+00,
                -1.61471564958774039e+00,
            ],
            [0.0; 12],
        ],
        4.0 * f64::EPSILON,
    );
}

#[allow(clippy::excessive_precision)]
#[test]
fn compute_poses_matches_first_source_float_golden_case_and_skips_empty_leaf() {
    let assembly = build_kinematics_fixture();
    let kinematics = AssemblyKinematics::<f32>::create_for_assembly(
        &assembly,
        &["revolute_joint", "prismatic_joint"],
    )
    .unwrap();
    let mut poses = AssemblyPoses::new(kinematics.links.size());
    let empty_leaf_index = assembly.find_link("empty_leaf").unwrap().index() as usize;
    poses.odom_rotation_link[empty_leaf_index] = Matrix3x::repeat(7.0);
    poses.odom_translation_link[empty_leaf_index] = Vector3x::repeat(9.0);

    let mut coordinates = AssemblyCoordinates::with_joint_count(2);
    set_coordinates(
        &mut coordinates,
        [
            1.90559163689613342e-01_f32,
            7.04096019268035889e-01_f32,
            6.33509397506713867e-01_f32,
            2.58073627948760986e-01_f32,
            -7.69890904426574707e-01_f32,
            -6.27744197845458984e-03_f32,
            2.18133091926574707e-01_f32,
            2.40589618682861328e-01_f32,
            1.72132566571235657e-01_f32,
        ],
    );

    compute_poses(&kinematics, coordinates.view(), &mut poses);

    assert_pose_output_matches(
        &poses,
        [
            [
                6.41276836395263672e-02_f32,
                7.93746292591094971e-01_f32,
                6.04859292507171631e-01_f32,
                9.90459501743316650e-01_f32,
                -1.24706387519836426e-01_f32,
                5.86402416229248047e-02_f32,
                1.21975198388099670e-01_f32,
                5.95328032970428467e-01_f32,
                -7.94170737266540527e-01_f32,
                -7.69890904426574707e-01_f32,
                -6.27744197845458984e-03_f32,
                2.18133091926574707e-01_f32,
            ],
            [
                -1.26849487423896790e-01_f32,
                -7.86164641380310059e-01_f32,
                -6.04859292507171631e-01_f32,
                9.91646409034729004e-01_f32,
                -1.14887490868568420e-01_f32,
                -5.86402416229248047e-02_f32,
                -2.33899354934692383e-02_f32,
                -6.07244908809661865e-01_f32,
                7.94170737266540527e-01_f32,
                -7.05763220787048340e-01_f32,
                9.84182059764862061e-01_f32,
                3.40108275413513184e-01_f32,
            ],
            [
                -1.26849487423896790e-01_f32,
                7.86164641380310059e-01_f32,
                6.04859292507171631e-01_f32,
                9.91646409034729004e-01_f32,
                1.14887490868568420e-01_f32,
                5.86402416229248047e-02_f32,
                -2.33899354934692383e-02_f32,
                6.07244908809661865e-01_f32,
                -7.94170737266540527e-01_f32,
                -1.48345279693603516e+00_f32,
                1.88071680068969727e+00_f32,
                -1.85999929904937744e-01_f32,
            ],
            [7.0, 7.0, 7.0, 7.0, 7.0, 7.0, 7.0, 7.0, 7.0, 9.0, 9.0, 9.0],
        ],
        4.0 * f32::EPSILON,
    );
    assert_eq!(
        poses.odom_translation_link[empty_leaf_index],
        Vector3x::repeat(9.0)
    );
}
