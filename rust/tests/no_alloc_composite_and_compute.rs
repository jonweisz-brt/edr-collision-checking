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
    let link_0 = assembly.create_link("link_0", LinkParameters::default());
    let link_1 = assembly.create_link("link_1", LinkParameters::default());
    assembly.create_geometry(
        "link_0_sphere",
        GeometryType::Collision,
        sphere_shape(0.1, [0.0, 0.0, 0.0]),
        link_0,
    );
    assembly.create_geometry(
        "link_1_sphere_far",
        GeometryType::Collision,
        sphere_shape(0.1, [0.0, 0.0, 0.0]),
        link_1,
    );
    assembly.create_geometry(
        "link_1_sphere_close",
        GeometryType::Collision,
        sphere_shape(0.1, [0.0, 0.85, 0.0]),
        link_1,
    );
    assembly.create_joint(
        "joint_0",
        revolute_joint([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
        "link_0",
        "link_1",
    );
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
