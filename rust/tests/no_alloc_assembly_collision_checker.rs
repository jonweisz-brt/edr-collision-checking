use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use std::f64::consts::PI;

use collision_checking::{
    Assembly, AssemblyCapsuleShape, AssemblyCollisionChecker, AssemblyCoordinates, AssemblyShape,
    AssemblySphereShape, GeometryType, JointParameters, JointType, LinkParameters, ModelOptions,
    Pose3, Quaternionx, QueryOptions, QueryType, StatusCode, Vector3x, K_INVALID_OBJECT_ID,
};

struct CountingAllocator;

static ALLOCATIONS: AtomicUsize = AtomicUsize::new(0);
static COUNTING_ENABLED: AtomicBool = AtomicBool::new(false);

#[global_allocator]
static GLOBAL_ALLOCATOR: CountingAllocator = CountingAllocator;

unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if COUNTING_ENABLED.load(Ordering::SeqCst) {
            ALLOCATIONS.fetch_add(1, Ordering::SeqCst);
        }
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        if COUNTING_ENABLED.load(Ordering::SeqCst) {
            ALLOCATIONS.fetch_add(1, Ordering::SeqCst);
        }
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

fn assert_no_allocations<F, R>(f: F) -> R
where
    F: FnOnce() -> R,
{
    ALLOCATIONS.store(0, Ordering::SeqCst);
    COUNTING_ENABLED.store(true, Ordering::SeqCst);
    let result = f();
    COUNTING_ENABLED.store(false, Ordering::SeqCst);
    assert_eq!(ALLOCATIONS.load(Ordering::SeqCst), 0);
    result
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

fn revolute_joint(axis: [f64; 3], parent_translation: [f64; 3]) -> JointParameters {
    JointParameters {
        axis: Vector3x::new(axis[0], axis[1], axis[2]),
        parent_pose_joint: pose(parent_translation, [1.0, 0.0, 0.0, 0.0]),
        joint_type: JointType::Revolute,
        ..JointParameters::default()
    }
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
            "link_1_sphere",
            GeometryType::Collision,
            sphere_shape(0.1, [0.0, 0.0, 0.0]),
            link_1,
        )
        .unwrap();
    assembly
        .create_geometry(
            "link_2_sphere",
            GeometryType::Collision,
            sphere_shape(0.1, [0.0, 0.0, 0.0]),
            link_2,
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

fn coordinates_with_joints(joint_positions: &[f64]) -> AssemblyCoordinates<f64> {
    let mut coordinates = AssemblyCoordinates::with_joint_count(joint_positions.len());
    coordinates
        .view_mut()
        .set_joint_positions_from_slice(joint_positions);
    coordinates
}

/// Test that index/ID/name utility functions do not allocate.
/// Corresponds to C++ test IndexIdNameUtilities (lines 604-649).
#[test]
fn index_id_name_utilities_no_alloc() {
    let assembly = build_three_link_capsule_chain();
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    let assembly_id = checker
        .add_assembly(&assembly, &["joint_0", "joint_1"], &ModelOptions::default())
        .expect("assembly should load");

    // Test 1: GetAssemblyName with valid ID (line ~607)
    let name = assert_no_allocations(|| checker.get_assembly_name(assembly_id));
    assert_eq!(name, "chain");

    // Test 2: GetAssemblyName with invalid ID (line ~615)
    let invalid_name = assert_no_allocations(|| {
        checker.get_assembly_name(assembly_id + collision_checking::AssemblyId::new(1))
    });
    assert_eq!(invalid_name, "");

    // Test 3: GetAssemblyId with invalid name (line ~622)
    let invalid_id = assert_no_allocations(|| checker.get_assembly_id("no_such_assembly"));
    assert_eq!(
        invalid_id,
        collision_checking::AssemblyIdAssigner::invalid_id()
    );

    // Test 4: GetAssemblyId with valid name (line ~629)
    let id = assert_no_allocations(|| checker.get_assembly_id("chain"));
    assert_eq!(id, assembly_id);

    // Test 5: GetObjectId with invalid name (line ~636)
    let invalid_object_id = assert_no_allocations(|| checker.get_object_id("No_Such_Link"));
    assert_eq!(invalid_object_id, K_INVALID_OBJECT_ID);

    // Test 6: GetObjectName/GetObjectId round-trip (line ~645)
    for name in ["link_0", "link_1", "link_2"] {
        let (object_id, object_name, object_id_roundtrip) = assert_no_allocations(|| {
            let id = checker.get_object_id(name);
            let name_from_id = checker.get_object_name(id);
            let id_roundtrip = checker.get_object_id(name_from_id);
            (id, name_from_id, id_roundtrip)
        });
        assert_ne!(object_id, K_INVALID_OBJECT_ID);
        assert_eq!(object_name, name);
        assert_eq!(object_id_roundtrip, object_id);
        assert!(checker.is_valid_object(object_id));
    }
}

/// Test that sphere-sphere collision computation does not allocate.
/// Corresponds to C++ test ComputeCollisionsSphereSphere (lines 960-1001).
#[test]
fn compute_collisions_sphere_sphere_no_alloc() {
    let assembly = build_sphere_sphere_wrapper_fixture();
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    let mut options = ModelOptions::default();
    options.set_aabb_padding(10.0);
    checker
        .add_assembly(&assembly, &["joint_0"], &options)
        .expect("assembly should load");

    let obstacles = collision_checking::VoxelMapObject::<f64>::default();
    let mut query_options = QueryOptions::new();
    query_options.set_type(QueryType::ComputeObjectDistances);

    // Test 1: No collisions at zero joint angle (line ~976)
    let mut scratch = checker.create_scratch();
    let mut result = checker.create_collision_result(query_options);
    let coordinates = coordinates_with_joints(&[0.0]);

    let status = assert_no_allocations(|| {
        checker.compute_collisions(
            &obstacles,
            coordinates.view(),
            &query_options,
            &mut scratch,
            &mut result,
        )
    });
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());

    // Test 2: Collision at -pi/2 joint angle (line ~992)
    let coordinates = coordinates_with_joints(&[-PI / 2.0]);
    let status = assert_no_allocations(|| {
        checker.compute_collisions(
            &obstacles,
            coordinates.view(),
            &query_options,
            &mut scratch,
            &mut result,
        )
    });
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result.get_has_collisions());
}

/// Test that capsule-sphere collision computation does not allocate.
/// Corresponds to C++ test ComputeCollisionsCapsuleSphere (line 1150).
#[test]
fn compute_collisions_capsule_sphere_no_alloc() {
    // Test one representative case: closest point on segment, no collision
    let assembly = build_capsule_sphere_wrapper_fixture([0.0, 0.0, 0.0]);
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    let mut options = ModelOptions::default();
    options.set_aabb_padding(10.0);
    checker
        .add_assembly(&assembly, &["joint_0"], &options)
        .expect("assembly should load");

    let obstacles = collision_checking::VoxelMapObject::<f64>::default();
    let mut query_options = QueryOptions::new();
    query_options.set_type(QueryType::ComputeObjectDistances);

    let mut scratch = checker.create_scratch();
    let mut result = checker.create_collision_result(query_options);
    let coordinates = coordinates_with_joints(&[0.0]);

    // Test ComputeCollisions does not allocate (line ~1150)
    let status = assert_no_allocations(|| {
        checker.compute_collisions(
            &obstacles,
            coordinates.view(),
            &query_options,
            &mut scratch,
            &mut result,
        )
    });
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());
}

/// Test that capsule-capsule collision computation does not allocate.
/// Corresponds to C++ test ComputeCollisionsCapsuleCapsule (line 1616).
#[test]
fn compute_collisions_capsule_capsule_no_alloc() {
    // Test one representative case: non-parallel, no collision
    let assembly = build_capsule_capsule_wrapper_fixture(1.0, [0.1, 0.3, 0.0], quat_y_90_xyzw());
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    let mut options = ModelOptions::default();
    options.set_aabb_padding(10.0);
    checker
        .add_assembly(&assembly, &["joint_0"], &options)
        .expect("assembly should load");

    let obstacles = collision_checking::VoxelMapObject::<f64>::default();
    let mut query_options = QueryOptions::new();
    query_options.set_type(QueryType::ComputeObjectDistances);

    let mut scratch = checker.create_scratch();
    let mut result = checker.create_collision_result(query_options);
    let coordinates = coordinates_with_joints(&[0.0]);

    // Test ComputeCollisions does not allocate (line ~1616)
    let status = assert_no_allocations(|| {
        checker.compute_collisions(
            &obstacles,
            coordinates.view(),
            &query_options,
            &mut scratch,
            &mut result,
        )
    });
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());
}
