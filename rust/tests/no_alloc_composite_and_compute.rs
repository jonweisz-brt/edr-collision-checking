use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use collision_checking::{
    composite_object_distance, compute_collisions, update_aligned_boxes, Assembly,
    AssemblyCollisionChecker, AssemblyCoordinates, AssemblyShape, AssemblySphereShape,
    CollisionObjects, CollisionResult, CompositeObject, GeometryType, JointParameters, JointType,
    LinkParameters, Matrix3x, ModelOptions, ObjectIdSet, Pose3, PrimitivesCount, Quaternionx,
    QueryOptions, QueryType, Sphere, StatusCode, Vector3x, VoxelMapObject, VoxelMapOptions,
};
use nalgebra::RealField;
use num_traits::Float;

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

fn scalar<S>(value: f64) -> S
where
    S: RealField + Float,
{
    S::from_f64(value).unwrap()
}

fn vec3<S>(x: f64, y: f64, z: f64) -> Vector3x<S>
where
    S: RealField + Float,
{
    Vector3x::new(scalar(x), scalar(y), scalar(z))
}

fn contact_point_options() -> QueryOptions {
    let mut options = QueryOptions::new();
    options.set_type(QueryType::ComputeContactPoints);
    options
}

fn object_distance_options() -> QueryOptions {
    let mut options = QueryOptions::new();
    options.set_type(QueryType::ComputeObjectDistances);
    options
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

fn coordinates_with_joints(joint_positions: &[f64]) -> AssemblyCoordinates<f64> {
    let mut coordinates = AssemblyCoordinates::with_joint_count(joint_positions.len());
    coordinates
        .view_mut()
        .set_joint_positions_from_slice(joint_positions);
    coordinates
}

fn make_assembly_checker() -> AssemblyCollisionChecker<f64> {
    let assembly = build_sphere_sphere_wrapper_fixture();
    let mut checker = AssemblyCollisionChecker::<f64>::new();
    let mut options = ModelOptions::default();
    options.set_aabb_padding(10.0);
    checker
        .add_assembly(&assembly, &["joint_0"], &options)
        .expect("assembly should load");
    checker
}

fn make_composite_pair<S>() -> (CompositeObject<S>, CompositeObject<S>)
where
    S: RealField + Float,
{
    let mut object_a = CompositeObject::default();
    object_a.resize_buffers(PrimitivesCount {
        num_spheres: 1,
        num_capsules: 1,
        num_boxes: 1,
    });
    object_a.spheres[0].center = vec3(0.0, 0.0, 0.0);
    object_a.spheres[0].radius = scalar(0.1);
    object_a.capsules[0].center = vec3(4.0, 0.0, -10.0);
    object_a.capsules[0].direction = vec3(0.0, 1.0, 0.0);
    object_a.capsules[0].radius = scalar(0.2);
    object_a.capsules[0].half_length = scalar(1.0);
    object_a.boxes[0].center = vec3(10.0, 0.0, 0.0);
    object_a.boxes[0].box_rotation_world = Matrix3x::identity();
    object_a.boxes[0].half_lengths = vec3(0.1, 0.1, 0.1);

    let mut object_b = object_a.clone();
    object_b.spheres[0].center = vec3(0.0, 0.0, 10.0);
    object_b.capsules[0].center = vec3(4.0, 0.0, 13.0);
    object_b.boxes[0].center = vec3(10.0, 0.0, 0.3);
    (object_a, object_b)
}

fn make_robot_and_environment<S>() -> (VoxelMapObject<S>, CollisionObjects<S>)
where
    S: RealField + Float,
{
    let mut robot = CollisionObjects::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.29, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);
    update_aligned_boxes(scalar(10.0), &mut robot);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.1),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    (environment, robot)
}

#[test]
fn composite_and_compute_hot_paths_do_not_allocate() {
    let (object_a, object_b) = make_composite_pair::<f64>();
    let contact_options = contact_point_options();
    let _ =
        assert_no_allocations(|| composite_object_distance(&object_a, &object_b, &contact_options));

    let (environment, robot) = make_robot_and_environment::<f64>();
    let mut collision_free_result = CollisionResult::new(robot.objects.size(), QueryOptions::new());
    let mut distance_result = CollisionResult::new(robot.objects.size(), QueryOptions::new());
    let mut contact_result = CollisionResult::new(robot.objects.size(), contact_point_options());
    let distance_options = object_distance_options();

    let status = assert_no_allocations(|| {
        compute_collisions(
            &environment,
            &robot,
            &QueryOptions::new(),
            &mut collision_free_result,
        )
    });
    assert!(status.ok());

    let status = assert_no_allocations(|| {
        compute_collisions(
            &environment,
            &robot,
            &distance_options,
            &mut distance_result,
        )
    });
    assert!(status.ok());

    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &contact_options, &mut contact_result)
    });
    assert!(status.ok());

    let checker = make_assembly_checker();
    let obstacles = VoxelMapObject::<f64>::default();
    let collision_free_coordinates = coordinates_with_joints(&[0.0]);
    let colliding_coordinates = coordinates_with_joints(&[-std::f64::consts::FRAC_PI_2]);
    let collision_free_options = QueryOptions::new();
    let checker_distance_options = object_distance_options();
    let checker_contact_options = contact_point_options();
    let mut checker_scratch = checker.create_scratch();
    let mut checker_collision_free_result = checker.create_collision_result(collision_free_options);
    let mut checker_distance_result = checker.create_collision_result(checker_distance_options);
    let mut checker_contact_result = checker.create_collision_result(checker_contact_options);

    let status = assert_no_allocations(|| {
        checker.compute_collisions(
            &obstacles,
            collision_free_coordinates.view(),
            &collision_free_options,
            &mut checker_scratch,
            &mut checker_collision_free_result,
        )
    });
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!checker_collision_free_result.get_has_collisions());

    let status = assert_no_allocations(|| {
        checker.compute_collisions(
            &obstacles,
            colliding_coordinates.view(),
            &checker_distance_options,
            &mut checker_scratch,
            &mut checker_distance_result,
        )
    });
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(checker_distance_result.get_has_collisions());

    let status = assert_no_allocations(|| {
        checker.compute_collisions(
            &obstacles,
            colliding_coordinates.view(),
            &checker_contact_options,
            &mut checker_scratch,
            &mut checker_contact_result,
        )
    });
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(checker_contact_result.get_has_collisions());

    let wrong_joint_coordinates = coordinates_with_joints(&[0.0; 10]);
    let one_joint_coordinates = coordinates_with_joints(&[0.0]);
    let mut checker_error_scratch = checker.create_scratch();
    let mut checker_error_result = checker.create_collision_result(QueryOptions::new());

    let status = assert_no_allocations(|| {
        checker.compute_collisions(
            &obstacles,
            wrong_joint_coordinates.view(),
            &collision_free_options,
            &mut checker_error_scratch,
            &mut checker_error_result,
        )
    });
    assert_eq!(status.code(), StatusCode::InvalidArgument);

    checker_error_scratch.resize(10);
    let status = assert_no_allocations(|| {
        checker.compute_collisions(
            &obstacles,
            one_joint_coordinates.view(),
            &collision_free_options,
            &mut checker_error_scratch,
            &mut checker_error_result,
        )
    });
    assert_eq!(status.code(), StatusCode::InvalidArgument);

    checker_error_scratch = checker.create_scratch();
    checker_error_result.allocate(10);
    let status = assert_no_allocations(|| {
        checker.compute_collisions(
            &obstacles,
            one_joint_coordinates.view(),
            &collision_free_options,
            &mut checker_error_scratch,
            &mut checker_error_result,
        )
    });
    assert_eq!(status.code(), StatusCode::InvalidArgument);
}

/// Case01: No Collisions - AABB padding with overlapping AABBs (C++ line ~196)
#[test]
fn case01_no_collision_aabb_padding_no_alloc() {
    // Setup matching C++ test Case01 at line ~142-196
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 10.0),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    // Set AABB padding so AABBs overlap
    update_aligned_boxes(scalar(10.0), &mut robot);

    let query_options = QueryOptions::new();
    let mut result = CollisionResult::new(robot.objects.size(), query_options);

    // Default query options
    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &query_options, &mut result)
    });

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

/// Case01: No Collisions - Min distance to environment (C++ line ~262)
#[test]
fn case01_no_collision_min_distance_no_alloc() {
    // Setup matching C++ test Case01 at line ~262
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 10.0),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    // Mask object/object collision to compute distance to environment
    let obj0_id_set = robot.objects[0].flags.id_set;
    let obj1_id_set = robot.objects[1].flags.id_set;
    robot.objects[0].flags.inclusion_set.remove_set(obj1_id_set);
    robot.objects[1].flags.inclusion_set.remove_set(obj0_id_set);
    update_aligned_boxes(scalar(10.0), &mut robot);

    let options = object_distance_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(!result.get_has_collisions());
    // Should compute distance to environment
    let min_dist_0 = result.get_minimum_distance_for(0);
    assert!(min_dist_0 > 9.8 && min_dist_0 < 9.9); // Approximately 9.88
}

/// Case02: Self Collision - with exclusion mask (C++ line ~410)
#[test]
fn case02_self_collision_with_exclusion_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.2, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 10.0),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    // Mask object/object collision and check environment distance
    update_aligned_boxes(scalar(10.0), &mut robot);
    let obj0_id_set = robot.objects[0].flags.id_set;
    let obj1_id_set = robot.objects[1].flags.id_set;
    robot.objects[0].flags.inclusion_set.remove_set(obj1_id_set);
    robot.objects[1].flags.inclusion_set.remove_set(obj0_id_set);

    let options = object_distance_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

/// Case02: Self Collision - with contact points (C++ line ~431)
#[test]
fn case02_self_collision_contact_points_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.2, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 10.0),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let obj0_id_set = robot.objects[0].flags.id_set;
    let obj1_id_set = robot.objects[1].flags.id_set;
    robot.objects[0].flags.inclusion_set.remove_set(obj1_id_set);
    robot.objects[1].flags.inclusion_set.remove_set(obj0_id_set);

    let options = contact_point_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

/// Case03: Environment Distance - Distance to voxel map (C++ line ~516)
#[test]
fn case03_environment_distance_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.5),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    // No AABB padding
    update_aligned_boxes(scalar(0.0), &mut robot);

    let options = object_distance_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(!result.get_has_collisions());
    // With no AABB padding, distances should be infinity
    assert_eq!(result.get_minimum_distance_for(0), f64::INFINITY);
    assert_eq!(result.get_minimum_distance_for(1), f64::INFINITY);
}

/// Case04: Environment Collision - Environment collision detected (C++ line ~688)
#[test]
fn case04_environment_collision_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.0),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    // No AABB padding
    update_aligned_boxes(scalar(0.0), &mut robot);

    let query_options = QueryOptions::new();
    let mut result = CollisionResult::new(robot.objects.size(), query_options);

    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &query_options, &mut result)
    });

    assert!(status.ok());
    assert!(result.get_has_collisions());
}

/// Case05: Both, Self Minimal - Self collision is minimal (C++ line ~875)
#[test]
fn case05_self_collision_minimal_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.1, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.1),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);

    let mut result = CollisionResult::new(robot.objects.size(), QueryOptions::new());

    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &QueryOptions::new(), &mut result)
    });

    assert!(status.ok());
    assert!(result.get_has_collisions());
}

/// Case06: Both, Environment Minimal - Environment collision is minimal (C++ line ~969)
#[test]
fn case06_environment_collision_minimal_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.29, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.1),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);

    let mut result = CollisionResult::new(robot.objects.size(), QueryOptions::new());

    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &QueryOptions::new(), &mut result)
    });

    assert!(status.ok());
    assert!(result.get_has_collisions());
}

//================================================================
// Additional No-Alloc Tests for Complete Coverage
//================================================================

/// Argument Checking: Empty robot with result buffer size mismatch (C++ line ~53)
#[test]
fn argument_checking_buffer_mismatch_no_alloc() {
    let environment = VoxelMapObject::<f64>::default();
    let robot = CollisionObjects::<f64>::default();
    let mut result = CollisionResult::new(0, QueryOptions::new());

    result.allocate(10);
    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &QueryOptions::new(), &mut result)
    });

    assert_eq!(status.code(), StatusCode::InvalidArgument);
}

/// Argument Checking: Empty robot with matching buffers (C++ line ~60)
#[test]
fn argument_checking_empty_robot_no_alloc() {
    let environment = VoxelMapObject::<f64>::default();
    let robot = CollisionObjects::<f64>::default();
    let mut result = CollisionResult::new(0, QueryOptions::new());

    result.allocate(0);
    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &QueryOptions::new(), &mut result)
    });

    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());
}

/// Argument Checking: Result allocation doesn't match query type (C++ line ~72)
#[test]
fn argument_checking_wrong_query_type_no_alloc() {
    let environment = VoxelMapObject::<f64>::default();
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[PrimitivesCount {
        num_spheres: 1,
        num_capsules: 2,
        num_boxes: 3,
    }]);
    let mut result = CollisionResult::new(10, QueryOptions::new());

    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &contact_point_options(), &mut result)
    });

    assert_eq!(status.code(), StatusCode::InvalidArgument);
}

/// Case01: No AABB padding, default options (C++ line ~159)
#[test]
fn case01_no_aabb_padding_default_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 10.0),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(0.0), &mut robot);
    let mut result = CollisionResult::new(robot.objects.size(), QueryOptions::new());

    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &QueryOptions::new(), &mut result)
    });

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

/// Case01: No AABB padding, compute distances (C++ line ~176)
#[test]
fn case01_no_aabb_padding_distances_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 10.0),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(0.0), &mut robot);
    let options = object_distance_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

/// Case01: AABB padding, compute distances (C++ line ~216)
#[test]
fn case01_aabb_padding_distances_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 10.0),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let options = object_distance_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(!result.get_has_collisions());
    assert!(result.get_minimum_distance_for(0) > 0.69 && result.get_minimum_distance_for(0) < 0.71);
}

/// Case01: AABB padding, contact points (C++ line ~236)
#[test]
fn case01_aabb_padding_contact_points_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 10.0),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let options = contact_point_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

/// Case01: Min distance with contact points (C++ line ~281)
#[test]
fn case01_min_distance_contact_points_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 10.0),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    let obj0_id_set = robot.objects[0].flags.id_set;
    let obj1_id_set = robot.objects[1].flags.id_set;
    robot.objects[0].flags.inclusion_set.remove_set(obj1_id_set);
    robot.objects[1].flags.inclusion_set.remove_set(obj0_id_set);
    update_aligned_boxes(scalar(10.0), &mut robot);

    let options = contact_point_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

//================================================================
// Case02: Self Collision - Additional No-Alloc Tests
//================================================================

/// Case02: Self collision detected (C++ line ~343)
#[test]
fn case02_self_collision_default_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.2, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 10.0),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(0.0), &mut robot);
    let mut result = CollisionResult::new(robot.objects.size(), QueryOptions::new());

    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &QueryOptions::new(), &mut result)
    });

    assert!(status.ok());
    assert!(result.get_has_collisions());
}

/// Case02: Self collision with distances (C++ line ~362)
#[test]
fn case02_self_collision_distances_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.2, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 10.0),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(0.0), &mut robot);
    let options = object_distance_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(result.get_has_collisions());
    assert!(result.get_minimum_distance_for(0) < -0.09);
}

/// Case02: Self collision with contact points (C++ line ~382)
#[test]
fn case02_self_collision_contact_points_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.2, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 10.0),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(0.0), &mut robot);
    let options = contact_point_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(result.get_has_collisions());
}

/// Case02: Self collision with exclusion mask, distances (C++ line ~410)
#[test]
fn case02_self_collision_exclusion_distances_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.2, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 10.0),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let obj0_id_set = robot.objects[0].flags.id_set;
    let obj1_id_set = robot.objects[1].flags.id_set;
    robot.objects[0].flags.inclusion_set.remove_set(obj1_id_set);
    robot.objects[1].flags.inclusion_set.remove_set(obj0_id_set);

    let options = object_distance_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

//================================================================
// Case03: Environment Distance - Additional No-Alloc Tests
//================================================================

/// Case03: No AABB padding, default options (C++ line ~497)
#[test]
fn case03_no_aabb_padding_default_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.5),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(0.0), &mut robot);
    let mut result = CollisionResult::new(robot.objects.size(), QueryOptions::new());

    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &QueryOptions::new(), &mut result)
    });

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

/// Case03: AABB padding, default options (C++ line ~535)
#[test]
fn case03_aabb_padding_default_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.5),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let mut result = CollisionResult::new(robot.objects.size(), QueryOptions::new());

    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &QueryOptions::new(), &mut result)
    });

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

/// Case03: AABB padding, compute distances (C++ line ~559)
#[test]
fn case03_aabb_padding_distances_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.5),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let options = object_distance_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

/// Case03: AABB padding, contact points (C++ line ~583)
#[test]
fn case03_aabb_padding_contact_points_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.5),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let options = contact_point_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

/// Case03: Mask obstacle collisions, distances (C++ line ~607)
#[test]
fn case03_mask_obstacle_distances_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.5),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    robot.objects[0]
        .flags
        .inclusion_set
        .remove_set(collision_checking::K_VOXEL_MAP_ID_SET);
    update_aligned_boxes(scalar(10.0), &mut robot);
    let options = object_distance_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

/// Case03: Mask obstacle collisions, contact points (C++ line ~626)
#[test]
fn case03_mask_obstacle_contact_points_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.5),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    robot.objects[0]
        .flags
        .inclusion_set
        .remove_set(collision_checking::K_VOXEL_MAP_ID_SET);
    update_aligned_boxes(scalar(10.0), &mut robot);
    let options = contact_point_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

//================================================================
// Case04: Environment Collision - Additional No-Alloc Tests (continued)
//================================================================

/// Case04: Environment collision, default options (C++ line ~688)
#[test]
fn case04_environment_collision_default_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.1),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(0.0), &mut robot);
    let mut result = CollisionResult::new(robot.objects.size(), QueryOptions::new());

    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &QueryOptions::new(), &mut result)
    });

    assert!(status.ok());
    assert!(result.get_has_collisions());
}

/// Case04: Environment collision with distances (C++ line ~708)
#[test]
fn case04_environment_collision_distances_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.1),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(0.0), &mut robot);
    let options = object_distance_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(result.get_has_collisions());
}

/// Case04: AABB padding, default options (C++ line ~727)
#[test]
fn case04_aabb_padding_default_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.1),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let mut result = CollisionResult::new(robot.objects.size(), QueryOptions::new());

    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &QueryOptions::new(), &mut result)
    });

    assert!(status.ok());
    assert!(result.get_has_collisions());
}

/// Case04: AABB padding, distances (C++ line ~747)
#[test]
fn case04_aabb_padding_distances_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.1),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let options = object_distance_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(result.get_has_collisions());
}

/// Case04: AABB padding, contact points (C++ line ~768)
#[test]
fn case04_aabb_padding_contact_points_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.1),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let options = contact_point_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(result.get_has_collisions());
}

/// Case04: Mask obstacle collisions, distances (C++ line ~793)
#[test]
fn case04_mask_obstacle_distances_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.1),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    robot.objects[0]
        .flags
        .inclusion_set
        .remove_set(collision_checking::K_VOXEL_MAP_ID_SET);
    update_aligned_boxes(scalar(10.0), &mut robot);
    let options = object_distance_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

/// Case04: Mask obstacle collisions, contact points (C++ line ~812)
#[test]
fn case04_mask_obstacle_contact_points_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.1),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    robot.objects[0]
        .flags
        .inclusion_set
        .remove_set(collision_checking::K_VOXEL_MAP_ID_SET);
    update_aligned_boxes(scalar(10.0), &mut robot);
    let options = contact_point_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(!result.get_has_collisions());
}

//================================================================
// Case05: Both Collisions, Self Minimal - Additional No-Alloc Tests
//================================================================

/// Case05: Self collision minimal, default options (C++ line ~875)
#[test]
fn case05_self_minimal_default_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.1, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.1),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let mut result = CollisionResult::new(robot.objects.size(), QueryOptions::new());

    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &QueryOptions::new(), &mut result)
    });

    assert!(status.ok());
    assert!(result.get_has_collisions());
}

/// Case05: Self collision minimal, distances (C++ line ~884)
#[test]
fn case05_self_minimal_distances_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.1, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.1),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let options = object_distance_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(result.get_has_collisions());
}

/// Case05: Self collision minimal, contact points (C++ line ~906)
#[test]
fn case05_self_minimal_contact_points_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.1, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.1),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let options = contact_point_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(result.get_has_collisions());
}

//================================================================
// Case06: Both Collisions, Environment Minimal - Additional No-Alloc Tests
//================================================================

/// Case06: Environment minimal, contact points (C++ line ~999)
#[test]
fn case06_environment_minimal_contact_points_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 0,
            num_capsules: 1,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.29, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(0.0, 0.0, 0.1),
            radius: scalar(0.02),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let options = contact_point_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
    assert!(result.get_has_collisions());
}

//================================================================
// Extra Exclusion Bitmask - No-Alloc Tests
//================================================================

/// Extra exclusion bitmask: Default options (C++ line ~1057)
#[test]
fn extra_exclusion_default_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.09);
    robot.objects[1].spheres[0].center = vec3(0.1, 0.0, 0.0);
    robot.objects[1].spheres[0].radius = scalar(0.09);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(-0.1, 0.0, 0.1),
            radius: scalar(0.09),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let mut result = CollisionResult::new(robot.objects.size(), QueryOptions::new());

    let status = assert_no_allocations(|| {
        compute_collisions(&environment, &robot, &QueryOptions::new(), &mut result)
    });

    assert!(status.ok());
    assert!(result.get_has_collisions());
}

/// Extra exclusion bitmask: With distances (C++ line ~1067)
#[test]
fn extra_exclusion_distances_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.09);
    robot.objects[1].spheres[0].center = vec3(0.1, 0.0, 0.0);
    robot.objects[1].spheres[0].radius = scalar(0.09);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(-0.1, 0.0, 0.1),
            radius: scalar(0.09),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let options = object_distance_options();
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
}

/// Extra exclusion bitmask: Exclude environment (C++ line ~1081)
#[test]
fn extra_exclusion_exclude_environment_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.09);
    robot.objects[1].spheres[0].center = vec3(0.1, 0.0, 0.0);
    robot.objects[1].spheres[0].radius = scalar(0.09);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(-0.1, 0.0, 0.1),
            radius: scalar(0.09),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let mut options = object_distance_options();
    options.set_exclusion_set(collision_checking::K_VOXEL_MAP_ID_SET);
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
}

/// Extra exclusion bitmask: Exclude specific object (C++ line ~1094)
#[test]
fn extra_exclusion_exclude_object_explicit_no_alloc() {
    let mut robot = CollisionObjects::<f64>::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
    ]);
    robot.objects[0].flags.id_set = ObjectIdSet::new(0b01);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();
    robot.objects[1].flags.id_set = ObjectIdSet::new(0b10);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.09);
    robot.objects[1].spheres[0].center = vec3(0.1, 0.0, 0.0);
    robot.objects[1].spheres[0].radius = scalar(0.09);

    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(
        Sphere {
            center: vec3(-0.1, 0.0, 0.1),
            radius: scalar(0.09),
        },
        42,
    );
    environment.update_query_structures(VoxelMapOptions::default());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let mut options = object_distance_options();
    options.set_exclusion_set(ObjectIdSet::new(0b01));
    let mut result = CollisionResult::new(robot.objects.size(), options);

    let status =
        assert_no_allocations(|| compute_collisions(&environment, &robot, &options, &mut result));

    assert!(status.ok());
}
