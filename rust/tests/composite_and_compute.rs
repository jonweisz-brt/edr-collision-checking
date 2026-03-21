use std::fmt::Debug;

use collision_checking::{
    composite_object_distance, compute_collisions, update_aligned_boxes, CollisionObjects,
    CollisionResult, CompositeObject, CompositeObjectDistanceResult, Matrix3x, ObjectIdSet,
    PrimitivesCount, QueryOptions, QueryType, Sphere, StatusCode, Vector3x, VoxelMapObject,
    VoxelMapOptions, K_DEFAULT_VOXEL_MAP_ID, K_VOXEL_MAP_ID_SET,
};
use nalgebra::RealField;
use num_traits::Float;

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

fn assert_scalar_approx<S>(actual: S, expected: S, tolerance: S)
where
    S: RealField + Float + Debug,
{
    assert!(
        <S as Float>::abs(actual - expected) <= tolerance,
        "actual={actual:?} expected={expected:?} tolerance={tolerance:?}"
    );
}

fn assert_vector_approx<S>(actual: Vector3x<S>, expected: Vector3x<S>, tolerance: S)
where
    S: RealField + Float + Debug,
{
    for axis in 0..3 {
        assert_scalar_approx(actual[axis], expected[axis], tolerance);
    }
}

fn collision_free_options() -> QueryOptions {
    QueryOptions::new()
}

fn object_distance_options() -> QueryOptions {
    let mut options = QueryOptions::new();
    options.set_type(QueryType::ComputeObjectDistances);
    options
}

fn contact_point_options() -> QueryOptions {
    let mut options = QueryOptions::new();
    options.set_type(QueryType::ComputeContactPoints);
    options
}

fn object_distance_options_with_exclusion(exclusion_set: ObjectIdSet) -> QueryOptions {
    let mut options = object_distance_options();
    options.set_exclusion_set(exclusion_set);
    options
}

fn make_single_shape_composite<S>() -> CompositeObject<S>
where
    S: RealField + Float,
{
    let mut object = CompositeObject::default();
    object.resize_buffers(PrimitivesCount {
        num_spheres: 1,
        num_capsules: 1,
        num_boxes: 1,
    });
    object.aabb.low.fill(scalar(-100.0));
    object.aabb.high.fill(scalar(100.0));
    object
}

fn make_two_object_robot<S>() -> CollisionObjects<S>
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
    robot
}

fn make_environment<S>(center: Vector3x<S>, radius: S, index: i32) -> VoxelMapObject<S>
where
    S: RealField + Float,
{
    let mut environment = VoxelMapObject::default();
    environment.resize_buffers(1);
    environment.add_sphere(Sphere { center, radius }, index);
    environment.update_query_structures(VoxelMapOptions::default());
    environment
}

fn assert_minimum_obstacle_info<S>(result: &CollisionResult<S>, center: Vector3x<S>, index: i32)
where
    S: RealField + Float + Debug + Default,
{
    let info = result.get_minimum_obstacle_info();
    assert!(info.has_minimum_distance);
    assert_eq!(info.index, index);
    assert_eq!(info.center, center);
}

fn expect_composite_contact_info_ok<S>(
    result: CompositeObjectDistanceResult<S>,
    options: &QueryOptions,
    tolerance: S,
) where
    S: RealField + Float + Debug,
{
    if !options.computes_contact_points() || result.distance.is_infinite() {
        return;
    }
    let delta = result.contact_b - result.contact_a;
    let signed_norm = <S as Float>::copysign(delta.norm(), result.distance);
    assert_scalar_approx(signed_norm, result.distance, tolerance);
    assert_vector_approx(delta, result.a_normal_b * result.distance, tolerance);
}

fn expect_collision_result_is_consistent<S>(
    result: &CollisionResult<S>,
    other_id_sets: &[ObjectIdSet],
) where
    S: RealField + Float + Debug + Default,
{
    let tolerance = scalar::<S>(100.0) * S::epsilon();
    assert_eq!(result.get_object_count(), other_id_sets.len());
    assert!(result.memory_is_allocated_for(&contact_point_options()));

    for (index, expected_other_id_set) in other_id_sets.iter().copied().enumerate() {
        let info = result.get_contact_point_info(index);
        let distance = result.get_minimum_distance_for(index);
        assert_eq!(info.other_id_set, expected_other_id_set);
        let delta = info.contact_point_other - info.contact_point_this;
        let signed_norm = <S as Float>::copysign(delta.norm(), distance);
        assert_scalar_approx(signed_norm, distance, tolerance);
        assert_vector_approx(info.normal_this_other * distance, delta, tolerance);
    }
}

fn test_composite_object_distance<S>()
where
    S: RealField + Float + Debug,
{
    let tolerance = scalar::<S>(10.0) * S::epsilon();
    let null_object = CompositeObject::<S>::default();
    let mut object_a = make_single_shape_composite::<S>();
    let mut object_b: CompositeObject<S>;
    let all_options = [
        collision_free_options(),
        object_distance_options(),
        contact_point_options(),
    ];

    for options in &all_options {
        let mut result = composite_object_distance(&null_object, &null_object, options);
        assert!(result.distance.is_infinite());
        expect_composite_contact_info_ok(result, options, tolerance);

        result = composite_object_distance(&null_object, &object_a, options);
        assert!(result.distance.is_infinite());
        expect_composite_contact_info_ok(result, options, tolerance);

        result = composite_object_distance(&object_a, &null_object, options);
        assert!(result.distance.is_infinite());
        expect_composite_contact_info_ok(result, options, tolerance);

        object_a.spheres[0].radius = scalar(0.1);
        object_a.spheres[0].center = vec3(0.0, 0.0, 0.0);
        object_a.capsules[0].radius = scalar(0.2);
        object_a.capsules[0].center = vec3(4.0, 0.0, 0.0);
        object_a.capsules[0].direction = vec3(0.0, 1.0, 0.0);
        object_a.capsules[0].half_length = scalar(1.0);
        object_a.boxes[0].center = vec3(10.0, 0.0, 0.0);
        object_a.boxes[0].box_rotation_world = Matrix3x::identity();
        object_a.boxes[0].half_lengths = vec3(0.1, 0.1, 0.1);

        object_b = object_a.clone();
        object_b.capsules[0].center[2] += scalar(10.0);
        object_b.spheres[0].center[2] += scalar(1.0);
        object_b.boxes[0].center = vec3(10.0, 0.0, 10.0);
        result = composite_object_distance(&object_a, &object_b, options);
        assert_scalar_approx(result.distance, scalar(0.8), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);
        result = composite_object_distance(&object_b, &object_a, options);
        assert_scalar_approx(result.distance, scalar(0.8), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);

        object_b.spheres[0].center[2] -= scalar(0.9);
        result = composite_object_distance(&object_a, &object_b, options);
        assert_scalar_approx(result.distance, scalar(-0.1), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);
        result = composite_object_distance(&object_b, &object_a, options);
        assert_scalar_approx(result.distance, scalar(-0.1), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);

        object_a.spheres[0].radius = scalar(0.1);
        object_a.spheres[0].center = vec3(0.0, 0.0, 0.0);
        object_a.capsules[0].radius = scalar(0.2);
        object_a.capsules[0].center = vec3(4.0, 0.0, -10.0);
        object_a.capsules[0].direction = vec3(0.0, 1.0, 0.0);
        object_a.capsules[0].half_length = scalar(1.0);
        object_b = object_a.clone();
        object_b.spheres[0].center = vec3(0.0, 0.0, 10.0);
        object_b.capsules[0].center = vec3(4.0, 0.0, 3.0);
        object_b.boxes[0].center = vec3(10.0, 0.0, 10.0);
        result = composite_object_distance(&object_a, &object_b, options);
        assert_scalar_approx(result.distance, scalar(4.7), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);
        result = composite_object_distance(&object_b, &object_a, options);
        assert_scalar_approx(result.distance, scalar(4.7), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);

        object_a.spheres[0].radius = scalar(0.1);
        object_a.spheres[0].center = vec3(0.0, 0.0, 0.0);
        object_a.capsules[0].radius = scalar(0.2);
        object_a.capsules[0].center = vec3(4.0, 0.0, 0.0);
        object_a.capsules[0].direction = vec3(0.0, 1.0, 0.0);
        object_a.capsules[0].half_length = scalar(1.0);
        object_a.boxes[0].center = vec3(10.0, 0.0, 0.0);
        object_b.capsules[0].center = vec3(0.0, 0.0, 0.1);
        object_b.boxes[0].center = vec3(10.0, 0.0, 10.0);
        result = composite_object_distance(&object_a, &object_b, options);
        assert_scalar_approx(result.distance, scalar(-0.2), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);
        result = composite_object_distance(&object_b, &object_a, options);
        assert_scalar_approx(result.distance, scalar(-0.2), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);

        object_a.spheres[0].radius = scalar(0.1);
        object_a.spheres[0].center = vec3(0.0, 0.0, -10.0);
        object_a.capsules[0].radius = scalar(0.2);
        object_a.capsules[0].center = vec3(4.0, 0.0, 0.0);
        object_a.capsules[0].direction = vec3(0.0, 1.0, 0.0);
        object_a.capsules[0].half_length = scalar(1.0);
        object_a.boxes[0].center = vec3(10.0, 0.0, 0.0);
        object_b = object_a.clone();
        object_b.spheres[0].center = vec3(0.0, 0.0, 10.0);
        object_b.capsules[0].center = vec3(4.0, 0.0, 1.0);
        object_b.boxes[0].center = vec3(10.0, 0.0, 10.0);
        result = composite_object_distance(&object_a, &object_b, options);
        assert_scalar_approx(result.distance, scalar(0.6), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);
        result = composite_object_distance(&object_b, &object_a, options);
        assert_scalar_approx(result.distance, scalar(0.6), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);

        object_b = object_a.clone();
        object_b.spheres[0].center = vec3(0.0, 0.0, 10.0);
        object_b.capsules[0].center = vec3(4.0, 0.0, 0.2);
        object_b.boxes[0].center = vec3(10.0, 0.0, 10.0);
        result = composite_object_distance(&object_a, &object_b, options);
        assert_scalar_approx(result.distance, scalar(-0.2), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);
        result = composite_object_distance(&object_b, &object_a, options);
        assert_scalar_approx(result.distance, scalar(-0.2), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);

        object_a.spheres[0].radius = scalar(0.1);
        object_a.spheres[0].center = vec3(0.0, 0.0, 0.0);
        object_a.capsules[0].radius = scalar(0.2);
        object_a.capsules[0].center = vec3(4.0, 0.0, 0.0);
        object_a.capsules[0].direction = vec3(0.0, 1.0, 0.0);
        object_a.capsules[0].half_length = scalar(1.0);
        object_a.boxes[0].center = vec3(10.0, 0.0, 0.0);
        object_a.boxes[0].box_rotation_world = Matrix3x::identity();
        object_a.boxes[0].half_lengths = vec3(0.1, 0.1, 0.1);
        object_b = object_a.clone();
        object_b.capsules[0].center[2] += scalar(10.0);
        object_b.spheres[0].center[2] += scalar(10.0);
        object_b.boxes[0].center = vec3(0.5, 0.0, 0.0);
        result = composite_object_distance(&object_a, &object_b, options);
        assert_scalar_approx(result.distance, scalar(0.3), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);
        result = composite_object_distance(&object_b, &object_a, options);
        assert_scalar_approx(result.distance, scalar(0.3), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);

        object_b = object_a.clone();
        object_b.capsules[0].center[2] += scalar(10.0);
        object_b.spheres[0].center[2] += scalar(10.0);
        object_b.boxes[0].center = vec3(0.15, 0.0, 0.0);
        result = composite_object_distance(&object_a, &object_b, options);
        assert_scalar_approx(result.distance, scalar(-0.05), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);
        result = composite_object_distance(&object_b, &object_a, options);
        assert_scalar_approx(result.distance, scalar(-0.05), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);

        object_a.spheres[0].radius = scalar(0.1);
        object_a.spheres[0].center = vec3(0.0, 0.0, 0.0);
        object_a.capsules[0].radius = scalar(0.2);
        object_a.capsules[0].center = vec3(4.0, 0.0, -10.0);
        object_a.capsules[0].direction = vec3(0.0, 1.0, 0.0);
        object_a.capsules[0].half_length = scalar(1.0);
        object_a.boxes[0].center = vec3(10.0, 0.0, 0.0);
        object_a.boxes[0].box_rotation_world = Matrix3x::identity();
        object_a.boxes[0].half_lengths = vec3(0.1, 0.1, 0.1);
        object_b = object_a.clone();
        object_b.spheres[0].center = vec3(0.0, 0.0, 10.0);
        object_b.capsules[0].center = vec3(4.0, 0.0, 13.0);
        object_b.boxes[0].center = vec3(4.0, 0.0, -10.6);
        result = composite_object_distance(&object_a, &object_b, options);
        assert_scalar_approx(result.distance, scalar(0.3), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);
        result = composite_object_distance(&object_b, &object_a, options);
        assert_scalar_approx(result.distance, scalar(0.3), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);

        object_b = object_a.clone();
        object_b.spheres[0].center = vec3(0.0, 0.0, 10.0);
        object_b.capsules[0].center = vec3(4.0, 0.0, 13.0);
        object_b.boxes[0].center = vec3(4.0, 0.0, -10.25);
        result = composite_object_distance(&object_a, &object_b, options);
        assert_scalar_approx(result.distance, scalar(-0.05), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);
        result = composite_object_distance(&object_b, &object_a, options);
        assert_scalar_approx(result.distance, scalar(-0.05), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);

        object_a.spheres[0].radius = scalar(0.1);
        object_a.spheres[0].center = vec3(0.0, 0.0, 0.0);
        object_a.capsules[0].radius = scalar(0.2);
        object_a.capsules[0].center = vec3(4.0, 0.0, -10.0);
        object_a.capsules[0].direction = vec3(0.0, 1.0, 0.0);
        object_a.capsules[0].half_length = scalar(1.0);
        object_a.boxes[0].center = vec3(10.0, 0.0, 0.0);
        object_a.boxes[0].box_rotation_world = Matrix3x::identity();
        object_a.boxes[0].half_lengths = vec3(0.1, 0.1, 0.1);
        object_b = object_a.clone();
        object_b.spheres[0].center = vec3(0.0, 0.0, 10.0);
        object_b.capsules[0].center = vec3(4.0, 0.0, 13.0);
        object_b.boxes[0].center = vec3(10.0, 0.0, 0.3);
        result = composite_object_distance(&object_a, &object_b, options);
        assert_scalar_approx(result.distance, scalar(0.1), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);
        result = composite_object_distance(&object_b, &object_a, options);
        assert_scalar_approx(result.distance, scalar(0.1), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);

        object_b = object_a.clone();
        object_b.spheres[0].center = vec3(0.0, 0.0, 10.0);
        object_b.capsules[0].center = vec3(4.0, 0.0, 13.0);
        object_b.boxes[0].center = vec3(10.0, 0.0, 0.2);
        result = composite_object_distance(&object_a, &object_b, options);
        assert_scalar_approx(result.distance, S::zero(), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);
        result = composite_object_distance(&object_b, &object_a, options);
        assert_scalar_approx(result.distance, S::zero(), tolerance);
        expect_composite_contact_info_ok(result, options, tolerance);
    }
}

#[test]
fn composite_object_distance_matches_source_cases() {
    test_composite_object_distance::<f32>();
    test_composite_object_distance::<f64>();
}

fn test_assign_transformed_shape<S>()
where
    S: RealField + Float + Debug,
{
    let mut source = make_single_shape_composite::<S>();
    source.spheres[0].center = vec3(1.0, 0.0, 0.0);
    source.spheres[0].radius = scalar(0.2);
    source.capsules[0].center = vec3(0.0, 2.0, 0.0);
    source.capsules[0].direction = vec3(1.0, 0.0, 0.0);
    source.capsules[0].half_length = scalar(0.4);
    source.capsules[0].radius = scalar(0.1);
    source.boxes[0].center = vec3(0.0, 0.0, 3.0);
    source.boxes[0].box_rotation_world = Matrix3x::identity();
    source.boxes[0].half_lengths = vec3(0.5, 0.6, 0.7);

    let mut destination = source.clone();
    let rotation = Matrix3x::new(
        S::zero(),
        -S::one(),
        S::zero(),
        S::one(),
        S::zero(),
        S::zero(),
        S::zero(),
        S::zero(),
        S::one(),
    );
    let translation = vec3::<S>(10.0, 20.0, 30.0);
    destination.assign_transformed_shape(translation, rotation, &source);

    assert_vector_approx(
        destination.spheres[0].center,
        vec3(10.0, 21.0, 30.0),
        scalar(1e-6),
    );
    assert_vector_approx(
        destination.capsules[0].center,
        vec3(8.0, 20.0, 30.0),
        scalar(1e-6),
    );
    assert_vector_approx(
        destination.capsules[0].direction,
        vec3(0.0, 1.0, 0.0),
        scalar(1e-6),
    );
    assert_vector_approx(
        destination.boxes[0].center,
        vec3(10.0, 20.0, 33.0),
        scalar(1e-6),
    );
    assert_eq!(destination.spheres[0].radius, source.spheres[0].radius);
    assert_eq!(
        destination.capsules[0].half_length,
        source.capsules[0].half_length
    );
    assert_eq!(destination.capsules[0].radius, source.capsules[0].radius);
    assert_eq!(
        destination.boxes[0].half_lengths,
        source.boxes[0].half_lengths
    );
    assert_eq!(
        destination.boxes[0].box_rotation_world,
        source.boxes[0].box_rotation_world * rotation.transpose()
    );
}

#[test]
fn assign_transformed_shape_preserves_pose_conventions() {
    test_assign_transformed_shape::<f32>();
    test_assign_transformed_shape::<f64>();
}

fn test_update_aligned_boxes<S>()
where
    S: RealField + Float + Debug,
{
    let tolerance = scalar::<S>(10.0) * S::epsilon();
    let mut robot = CollisionObjects::default();
    robot.resize_buffers(&[
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 1,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 1,
            num_boxes: 0,
        },
        PrimitivesCount {
            num_spheres: 1,
            num_capsules: 0,
            num_boxes: 0,
        },
    ]);

    robot.objects[0].spheres[0].center = vec3(1.0, 2.0, 3.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[0].capsules[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[0].capsules[0].radius = scalar(0.2);
    robot.objects[0].capsules[0].half_length = scalar(3.0);
    robot.objects[0].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[1].spheres[0].center = vec3(1.0, 2.0, 3.0);
    robot.objects[1].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(3.0);
    robot.objects[1].spheres[0].center -= vec3(3.0, 2.0, 1.0);
    robot.objects[1].capsules[0].center -= vec3(3.0, 2.0, 1.0);
    robot.objects[1].flags.inclusion_set = ObjectIdSet::all();

    robot.objects[2].flags.inclusion_set = ObjectIdSet::empty();
    robot.objects[2].spheres[0].center = Vector3x::zeros();
    robot.objects[2].spheres[0].radius = scalar(1000.0);
    robot.objects[2].aabb.low.fill(S::one());
    robot.objects[2].aabb.high.fill(-S::one());

    update_aligned_boxes(S::zero(), &mut robot);
    assert_scalar_approx(robot.objects[0].aabb.low[0], scalar(-0.2), tolerance);
    assert_scalar_approx(robot.objects[0].aabb.low[1], scalar(-3.2), tolerance);
    assert_scalar_approx(robot.objects[0].aabb.low[2], scalar(-0.2), tolerance);
    assert_scalar_approx(robot.objects[0].aabb.high[0], scalar(1.1), tolerance);
    assert_scalar_approx(robot.objects[0].aabb.high[1], scalar(3.2), tolerance);
    assert_scalar_approx(robot.objects[0].aabb.high[2], scalar(3.1), tolerance);

    assert_scalar_approx(robot.objects[1].aabb.low[0], scalar(-3.2), tolerance);
    assert_scalar_approx(robot.objects[1].aabb.low[1], scalar(-5.2), tolerance);
    assert_scalar_approx(robot.objects[1].aabb.low[2], scalar(-1.2), tolerance);
    assert_scalar_approx(robot.objects[1].aabb.high[0], scalar(-1.9), tolerance);
    assert_scalar_approx(robot.objects[1].aabb.high[1], scalar(1.2), tolerance);
    assert_scalar_approx(robot.objects[1].aabb.high[2], scalar(2.1), tolerance);

    assert_eq!(robot.objects[2].aabb.low, Vector3x::repeat(S::one()));
    assert_eq!(robot.objects[2].aabb.high, Vector3x::repeat(-S::one()));

    assert_scalar_approx(robot.aabb.low[0], scalar(-3.2), tolerance);
    assert_scalar_approx(robot.aabb.low[1], scalar(-5.2), tolerance);
    assert_scalar_approx(robot.aabb.low[2], scalar(-1.2), tolerance);
    assert_scalar_approx(robot.aabb.high[0], scalar(1.1), tolerance);
    assert_scalar_approx(robot.aabb.high[1], scalar(3.2), tolerance);
    assert_scalar_approx(robot.aabb.high[2], scalar(3.1), tolerance);

    update_aligned_boxes(scalar(0.1), &mut robot);
    assert_scalar_approx(robot.objects[0].aabb.low[0], scalar(-0.3), tolerance);
    assert_scalar_approx(robot.objects[0].aabb.low[1], scalar(-3.3), tolerance);
    assert_scalar_approx(robot.objects[0].aabb.low[2], scalar(-0.3), tolerance);
    assert_scalar_approx(robot.objects[0].aabb.high[0], scalar(1.2), tolerance);
    assert_scalar_approx(robot.objects[0].aabb.high[1], scalar(3.3), tolerance);
    assert_scalar_approx(robot.objects[0].aabb.high[2], scalar(3.2), tolerance);

    assert_scalar_approx(robot.objects[1].aabb.low[0], scalar(-3.3), tolerance);
    assert_scalar_approx(robot.objects[1].aabb.low[1], scalar(-5.3), tolerance);
    assert_scalar_approx(robot.objects[1].aabb.low[2], scalar(-1.3), tolerance);
    assert_scalar_approx(robot.objects[1].aabb.high[0], scalar(-1.8), tolerance);
    assert_scalar_approx(robot.objects[1].aabb.high[1], scalar(1.3), tolerance);
    assert_scalar_approx(robot.objects[1].aabb.high[2], scalar(2.2), tolerance);

    assert_eq!(robot.objects[2].aabb.low, Vector3x::repeat(S::one()));
    assert_eq!(robot.objects[2].aabb.high, Vector3x::repeat(-S::one()));

    assert_scalar_approx(robot.aabb.low[0], scalar(-3.3), tolerance);
    assert_scalar_approx(robot.aabb.low[1], scalar(-5.3), tolerance);
    assert_scalar_approx(robot.aabb.low[2], scalar(-1.3), tolerance);
    assert_scalar_approx(robot.aabb.high[0], scalar(1.2), tolerance);
    assert_scalar_approx(robot.aabb.high[1], scalar(3.3), tolerance);
    assert_scalar_approx(robot.aabb.high[2], scalar(3.2), tolerance);

    robot.objects[0].flags.inclusion_set = !K_VOXEL_MAP_ID_SET;
    update_aligned_boxes(scalar(0.1), &mut robot);
    assert_vector_approx(robot.aabb.low, robot.objects[1].aabb.low, tolerance);
    assert_vector_approx(robot.aabb.high, robot.objects[1].aabb.high, tolerance);
}

#[test]
fn collision_objects_update_aligned_boxes_matches_source_behavior() {
    test_update_aligned_boxes::<f32>();
    test_update_aligned_boxes::<f64>();
}

fn test_compute_collisions_argument_checking<S>()
where
    S: RealField + Float + Debug + Default,
{
    let environment = VoxelMapObject::<S>::default();
    let mut robot = CollisionObjects::<S>::default();
    let mut result = CollisionResult::<S>::new(0, collision_free_options());

    result.allocate(10);
    let status = compute_collisions(&environment, &robot, &collision_free_options(), &mut result);
    assert_eq!(status.code(), StatusCode::InvalidArgument);

    result.allocate(0);
    let status = compute_collisions(&environment, &robot, &collision_free_options(), &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());

    robot.resize_buffers(&[PrimitivesCount {
        num_spheres: 1,
        num_capsules: 2,
        num_boxes: 3,
    }]);
    let mut wrong_size_result = CollisionResult::<S>::new(10, collision_free_options());
    let status = compute_collisions(
        &environment,
        &robot,
        &contact_point_options(),
        &mut wrong_size_result,
    );
    assert_eq!(status.code(), StatusCode::InvalidArgument);

    let mut wrong_options_result =
        CollisionResult::<S>::new(robot.objects.size(), collision_free_options());
    let status = compute_collisions(
        &environment,
        &robot,
        &contact_point_options(),
        &mut wrong_options_result,
    );
    assert_eq!(status.code(), StatusCode::InvalidArgument);
}

#[test]
fn compute_collisions_argument_checking_matches_source_behavior() {
    test_compute_collisions_argument_checking::<f32>();
    test_compute_collisions_argument_checking::<f64>();
}

fn test_compute_collisions_case01<S>()
where
    S: RealField + Float + Debug + Default,
{
    let tolerance = scalar::<S>(10.0) * S::epsilon();
    let voxel_center = vec3::<S>(0.0, 0.0, 10.0);
    let mut robot = make_two_object_robot::<S>();
    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    update_aligned_boxes(S::zero(), &mut robot);
    let environment = make_environment(voxel_center, scalar(0.02), 42);
    let mut result = CollisionResult::<S>::new(robot.objects.size(), collision_free_options());

    let status = compute_collisions(&environment, &robot, &collision_free_options(), &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());
    assert!(result.get_minimum_distance_for(0).is_infinite());
    assert!(result.get_minimum_distance_for(1).is_infinite());
    assert_eq!(result.get_object_hits(0), ObjectIdSet::empty());
    assert_eq!(result.get_object_hits(1), ObjectIdSet::empty());
    assert!(!result.get_minimum_obstacle_info().has_minimum_distance);

    let distance_options = object_distance_options();
    let status = compute_collisions(&environment, &robot, &distance_options, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());
    assert!(result.get_minimum_distance_for(0).is_infinite());
    assert!(result.get_minimum_distance_for(1).is_infinite());
    assert!(result.get_minimum_distance().is_infinite());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let status = compute_collisions(&environment, &robot, &collision_free_options(), &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());
    assert!(result.get_minimum_distance_for(0).is_infinite());
    assert!(result.get_minimum_distance_for(1).is_infinite());

    let status = compute_collisions(&environment, &robot, &distance_options, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());
    assert_scalar_approx(result.get_minimum_distance_for(0), scalar(0.7), tolerance);
    assert_scalar_approx(result.get_minimum_distance_for(1), scalar(0.7), tolerance);
    assert_scalar_approx(result.get_minimum_distance(), scalar(0.7), tolerance);
    assert!(result.get_object_hits(0).is_empty());
    assert!(result.get_object_hits(1).is_empty());
    assert!(!result.get_minimum_obstacle_info().has_minimum_distance);

    let mut result_with_contacts =
        CollisionResult::<S>::new(robot.objects.size(), contact_point_options());
    let contact_options = contact_point_options();
    let status = compute_collisions(
        &environment,
        &robot,
        &contact_options,
        &mut result_with_contacts,
    );
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result_with_contacts.get_has_collisions());
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(0),
        scalar(0.7),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(1),
        scalar(0.7),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance(),
        scalar(0.7),
        tolerance,
    );
    expect_collision_result_is_consistent(
        &result_with_contacts,
        &[ObjectIdSet::new(0b10), ObjectIdSet::new(0b01)],
    );

    let id0 = robot.objects[0].flags.id_set;
    let id1 = robot.objects[1].flags.id_set;
    robot.objects[0].flags.inclusion_set.remove_set(id1);
    robot.objects[1].flags.inclusion_set.remove_set(id0);
    let status = compute_collisions(&environment, &robot, &distance_options, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());
    assert_scalar_approx(result.get_minimum_distance_for(0), scalar(9.88), tolerance);
    assert_scalar_approx(
        result.get_minimum_distance_for(1),
        scalar::<S>((10.0_f64 * 10.0 + 1.0 * 1.0).sqrt()) - scalar(0.2) - scalar(0.02),
        tolerance,
    );
    assert!(result.get_object_hits(0).is_empty());
    assert!(result.get_object_hits(1).is_empty());
    assert_minimum_obstacle_info(&result, voxel_center, 42);

    let status = compute_collisions(
        &environment,
        &robot,
        &contact_options,
        &mut result_with_contacts,
    );
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result_with_contacts.get_has_collisions());
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(0),
        scalar(9.88),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(1),
        scalar::<S>((10.0_f64 * 10.0 + 1.0 * 1.0).sqrt()) - scalar(0.2) - scalar(0.02),
        tolerance,
    );
    expect_collision_result_is_consistent(
        &result_with_contacts,
        &[
            ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID),
            ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID),
        ],
    );
    assert_minimum_obstacle_info(&result_with_contacts, voxel_center, 42);
}

#[test]
fn compute_collisions_case01_matches_source_behavior() {
    test_compute_collisions_case01::<f32>();
    test_compute_collisions_case01::<f64>();
}

fn test_compute_collisions_case02<S>()
where
    S: RealField + Float + Debug + Default,
{
    let tolerance = scalar::<S>(10.0) * S::epsilon();
    let voxel_center = vec3::<S>(0.0, 0.0, 10.0);
    let mut robot = make_two_object_robot::<S>();
    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.2, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    update_aligned_boxes(S::zero(), &mut robot);
    let environment = make_environment(voxel_center, scalar(0.02), 42);
    let mut result = CollisionResult::<S>::new(robot.objects.size(), collision_free_options());

    let status = compute_collisions(&environment, &robot, &collision_free_options(), &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result.get_has_collisions());
    assert!(result.get_minimum_distance_for(0).is_infinite());
    assert!(result.get_minimum_distance_for(1).is_infinite());
    assert_eq!(result.get_object_hits(0), ObjectIdSet::new(0b10));
    assert_eq!(result.get_object_hits(1), ObjectIdSet::new(0b01));
    assert!(!result.get_minimum_obstacle_info().has_minimum_distance);

    let distance_options = object_distance_options();
    let status = compute_collisions(&environment, &robot, &distance_options, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result.get_has_collisions());
    assert_scalar_approx(result.get_minimum_distance_for(0), scalar(-0.1), tolerance);
    assert_scalar_approx(result.get_minimum_distance_for(1), scalar(-0.1), tolerance);
    assert_scalar_approx(result.get_minimum_distance(), scalar(-0.1), tolerance);
    assert_eq!(result.get_object_hits(0), ObjectIdSet::new(0b10));
    assert_eq!(result.get_object_hits(1), ObjectIdSet::new(0b01));

    let mut result_with_contacts =
        CollisionResult::<S>::new(robot.objects.size(), contact_point_options());
    let contact_options = contact_point_options();
    let status = compute_collisions(
        &environment,
        &robot,
        &contact_options,
        &mut result_with_contacts,
    );
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result_with_contacts.get_has_collisions());
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(0),
        scalar(-0.1),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(1),
        scalar(-0.1),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance(),
        scalar(-0.1),
        tolerance,
    );
    assert_eq!(
        result_with_contacts.get_object_hits(0),
        ObjectIdSet::new(0b10)
    );
    assert_eq!(
        result_with_contacts.get_object_hits(1),
        ObjectIdSet::new(0b01)
    );
    expect_collision_result_is_consistent(
        &result_with_contacts,
        &[ObjectIdSet::new(0b10), ObjectIdSet::new(0b01)],
    );
    assert!(
        !result_with_contacts
            .get_minimum_obstacle_info()
            .has_minimum_distance
    );

    update_aligned_boxes(scalar(10.0), &mut robot);
    let id0 = robot.objects[0].flags.id_set;
    let id1 = robot.objects[1].flags.id_set;
    robot.objects[0].flags.inclusion_set.remove_set(id1);
    robot.objects[1].flags.inclusion_set.remove_set(id0);
    let status = compute_collisions(&environment, &robot, &distance_options, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());
    assert_scalar_approx(result.get_minimum_distance_for(0), scalar(9.88), tolerance);
    assert_scalar_approx(
        result.get_minimum_distance_for(1),
        scalar::<S>((10.0_f64 * 10.0 + 0.2 * 0.2).sqrt()) - scalar(0.2) - scalar(0.02),
        tolerance,
    );
    assert_scalar_approx(
        result.get_minimum_distance(),
        result.get_minimum_distance_for(1),
        tolerance,
    );
    assert!(result.get_object_hits(0).is_empty());
    assert!(result.get_object_hits(1).is_empty());
    assert_minimum_obstacle_info(&result, voxel_center, 42);

    let status = compute_collisions(
        &environment,
        &robot,
        &contact_options,
        &mut result_with_contacts,
    );
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result_with_contacts.get_has_collisions());
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(0),
        scalar(9.88),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(1),
        scalar::<S>((10.0_f64 * 10.0 + 0.2 * 0.2).sqrt()) - scalar(0.2) - scalar(0.02),
        tolerance,
    );
    expect_collision_result_is_consistent(
        &result_with_contacts,
        &[
            ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID),
            ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID),
        ],
    );
    assert_minimum_obstacle_info(&result_with_contacts, voxel_center, 42);
}

#[test]
fn compute_collisions_case02_matches_source_behavior() {
    test_compute_collisions_case02::<f32>();
    test_compute_collisions_case02::<f64>();
}

fn test_compute_collisions_case03<S>()
where
    S: RealField + Float + Debug + Default,
{
    let tolerance = scalar::<S>(10.0) * S::epsilon();
    let voxel_center = vec3::<S>(0.0, 0.0, 0.5);
    let mut robot = make_two_object_robot::<S>();
    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let environment = make_environment(voxel_center, scalar(0.02), 42);
    let mut result = CollisionResult::<S>::new(robot.objects.size(), collision_free_options());

    update_aligned_boxes(S::zero(), &mut robot);
    let status = compute_collisions(&environment, &robot, &collision_free_options(), &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());
    assert!(result.get_minimum_distance_for(0).is_infinite());
    assert!(result.get_minimum_distance_for(1).is_infinite());
    assert!(result.get_minimum_distance().is_infinite());
    assert!(result.get_object_hits(0).is_empty());
    assert!(result.get_object_hits(1).is_empty());
    assert!(!result.get_minimum_obstacle_info().has_minimum_distance);

    let distance_options = object_distance_options();
    let status = compute_collisions(&environment, &robot, &distance_options, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());
    assert!(result.get_minimum_distance_for(0).is_infinite());
    assert!(result.get_minimum_distance_for(1).is_infinite());
    assert!(result.get_minimum_distance().is_infinite());

    update_aligned_boxes(scalar(10.0), &mut robot);
    let status = compute_collisions(&environment, &robot, &collision_free_options(), &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());
    assert!(result.get_minimum_distance_for(0).is_infinite());
    assert!(result.get_minimum_distance_for(1).is_infinite());
    assert!(result.get_minimum_distance().is_infinite());

    let status = compute_collisions(&environment, &robot, &distance_options, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());
    assert_scalar_approx(result.get_minimum_distance_for(0), scalar(0.38), tolerance);
    assert_scalar_approx(result.get_minimum_distance_for(1), scalar(0.7), tolerance);
    assert_scalar_approx(result.get_minimum_distance(), scalar(0.38), tolerance);
    assert!(result.get_object_hits(0).is_empty());
    assert!(result.get_object_hits(1).is_empty());
    assert_minimum_obstacle_info(&result, voxel_center, 42);

    let mut result_with_contacts =
        CollisionResult::<S>::new(robot.objects.size(), contact_point_options());
    let contact_options = contact_point_options();
    let status = compute_collisions(
        &environment,
        &robot,
        &contact_options,
        &mut result_with_contacts,
    );
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result_with_contacts.get_has_collisions());
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(0),
        scalar(0.38),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(1),
        scalar(0.7),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance(),
        scalar(0.38),
        tolerance,
    );
    expect_collision_result_is_consistent(
        &result_with_contacts,
        &[
            ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID),
            ObjectIdSet::new(0b01),
        ],
    );
    assert_minimum_obstacle_info(&result_with_contacts, voxel_center, 42);

    robot.objects[0]
        .flags
        .inclusion_set
        .remove_set(K_VOXEL_MAP_ID_SET);
    let status = compute_collisions(&environment, &robot, &distance_options, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());
    assert_scalar_approx(result.get_minimum_distance_for(0), scalar(0.7), tolerance);
    assert_scalar_approx(result.get_minimum_distance_for(1), scalar(0.7), tolerance);
    assert_scalar_approx(result.get_minimum_distance(), scalar(0.7), tolerance);
    assert!(result.get_object_hits(0).is_empty());
    assert!(result.get_object_hits(1).is_empty());
    assert!(!result.get_minimum_obstacle_info().has_minimum_distance);

    let status = compute_collisions(
        &environment,
        &robot,
        &contact_options,
        &mut result_with_contacts,
    );
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result_with_contacts.get_has_collisions());
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(0),
        scalar(0.7),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(1),
        scalar(0.7),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance(),
        scalar(0.7),
        tolerance,
    );
    expect_collision_result_is_consistent(
        &result_with_contacts,
        &[ObjectIdSet::new(0b10), ObjectIdSet::new(0b01)],
    );
    assert!(
        !result_with_contacts
            .get_minimum_obstacle_info()
            .has_minimum_distance
    );
}

#[test]
fn compute_collisions_case03_matches_source_behavior() {
    test_compute_collisions_case03::<f32>();
    test_compute_collisions_case03::<f64>();
}

fn test_compute_collisions_case04<S>()
where
    S: RealField + Float + Debug + Default,
{
    let tolerance = scalar::<S>(10.0) * S::epsilon();
    let voxel_center = vec3::<S>(0.0, 0.0, 0.1);
    let mut robot = make_two_object_robot::<S>();
    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(1.0, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);

    let environment = make_environment(voxel_center, scalar(0.02), 42);
    let mut result = CollisionResult::<S>::new(robot.objects.size(), collision_free_options());

    update_aligned_boxes(S::zero(), &mut robot);
    let status = compute_collisions(&environment, &robot, &collision_free_options(), &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result.get_has_collisions());
    assert!(result.get_minimum_distance_for(0).is_infinite());
    assert!(result.get_minimum_distance_for(1).is_infinite());
    assert_eq!(
        result.get_object_hits(0),
        ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID)
    );
    assert!(result.get_object_hits(1).is_empty());
    assert!(!result.get_minimum_obstacle_info().has_minimum_distance);

    let distance_options = object_distance_options();
    let status = compute_collisions(&environment, &robot, &distance_options, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result.get_has_collisions());
    assert_scalar_approx(result.get_minimum_distance_for(0), scalar(-0.02), tolerance);
    assert!(result.get_minimum_distance_for(1).is_infinite());
    assert_scalar_approx(result.get_minimum_distance(), scalar(-0.02), tolerance);
    assert_eq!(
        result.get_object_hits(0),
        ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID)
    );
    assert!(result.get_object_hits(1).is_empty());
    assert_minimum_obstacle_info(&result, voxel_center, 42);

    update_aligned_boxes(scalar(10.0), &mut robot);
    let status = compute_collisions(&environment, &robot, &collision_free_options(), &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result.get_has_collisions());
    assert!(result.get_minimum_distance_for(0).is_infinite());
    assert!(result.get_minimum_distance_for(1).is_infinite());
    assert_eq!(
        result.get_object_hits(0),
        ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID)
    );
    assert!(result.get_object_hits(1).is_empty());

    let status = compute_collisions(&environment, &robot, &distance_options, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result.get_has_collisions());
    assert_scalar_approx(result.get_minimum_distance_for(0), scalar(-0.02), tolerance);
    assert_scalar_approx(result.get_minimum_distance_for(1), scalar(0.7), tolerance);
    assert_scalar_approx(result.get_minimum_distance(), scalar(-0.02), tolerance);
    assert_eq!(
        result.get_object_hits(0),
        ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID)
    );
    assert!(result.get_object_hits(1).is_empty());
    assert_minimum_obstacle_info(&result, voxel_center, 42);

    let mut result_with_contacts =
        CollisionResult::<S>::new(robot.objects.size(), contact_point_options());
    let contact_options = contact_point_options();
    let status = compute_collisions(
        &environment,
        &robot,
        &contact_options,
        &mut result_with_contacts,
    );
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result_with_contacts.get_has_collisions());
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(0),
        scalar(-0.02),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(1),
        scalar(0.7),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance(),
        scalar(-0.02),
        tolerance,
    );
    assert_eq!(
        result_with_contacts.get_object_hits(0),
        ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID)
    );
    assert!(result_with_contacts.get_object_hits(1).is_empty());
    expect_collision_result_is_consistent(
        &result_with_contacts,
        &[
            ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID),
            ObjectIdSet::new(0b01),
        ],
    );
    assert_minimum_obstacle_info(&result_with_contacts, voxel_center, 42);

    robot.objects[0]
        .flags
        .inclusion_set
        .remove_set(K_VOXEL_MAP_ID_SET);
    let status = compute_collisions(&environment, &robot, &distance_options, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result.get_has_collisions());
    assert_scalar_approx(result.get_minimum_distance_for(0), scalar(0.7), tolerance);
    assert_scalar_approx(result.get_minimum_distance_for(1), scalar(0.7), tolerance);
    assert_scalar_approx(result.get_minimum_distance(), scalar(0.7), tolerance);
    assert!(result.get_object_hits(0).is_empty());
    assert!(result.get_object_hits(1).is_empty());
    assert!(!result.get_minimum_obstacle_info().has_minimum_distance);

    let status = compute_collisions(
        &environment,
        &robot,
        &contact_options,
        &mut result_with_contacts,
    );
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(!result_with_contacts.get_has_collisions());
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(0),
        scalar(0.7),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(1),
        scalar(0.7),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance(),
        scalar(0.7),
        tolerance,
    );
    expect_collision_result_is_consistent(
        &result_with_contacts,
        &[ObjectIdSet::new(0b10), ObjectIdSet::new(0b01)],
    );
    assert!(
        !result_with_contacts
            .get_minimum_obstacle_info()
            .has_minimum_distance
    );
}

#[test]
fn compute_collisions_case04_matches_source_behavior() {
    test_compute_collisions_case04::<f32>();
    test_compute_collisions_case04::<f64>();
}

fn test_compute_collisions_case05<S>()
where
    S: RealField + Float + Debug + Default,
{
    let tolerance = scalar::<S>(10.0) * S::epsilon();
    let voxel_center = vec3::<S>(0.0, 0.0, 0.1);
    let mut robot = make_two_object_robot::<S>();
    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.1, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);
    let environment = make_environment(voxel_center, scalar(0.02), 42);
    update_aligned_boxes(scalar(10.0), &mut robot);

    let mut result = CollisionResult::<S>::new(robot.objects.size(), collision_free_options());
    let status = compute_collisions(&environment, &robot, &collision_free_options(), &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result.get_has_collisions());

    let distance_options = object_distance_options();
    let status = compute_collisions(&environment, &robot, &distance_options, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result.get_has_collisions());
    assert_scalar_approx(result.get_minimum_distance_for(0), scalar(-0.2), tolerance);
    assert_scalar_approx(result.get_minimum_distance_for(1), scalar(-0.2), tolerance);
    assert_scalar_approx(result.get_minimum_distance(), scalar(-0.2), tolerance);
    assert_eq!(
        result.get_object_hits(0),
        ObjectIdSet::new(0b10) | ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID)
    );
    assert_eq!(
        result.get_object_hits(1),
        ObjectIdSet::new(0b01) | ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID)
    );
    assert!(!result.get_minimum_obstacle_info().has_minimum_distance);

    let mut result_with_contacts =
        CollisionResult::<S>::new(robot.objects.size(), contact_point_options());
    let contact_options = contact_point_options();
    let status = compute_collisions(
        &environment,
        &robot,
        &contact_options,
        &mut result_with_contacts,
    );
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result_with_contacts.get_has_collisions());
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(0),
        scalar(-0.2),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(1),
        scalar(-0.2),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance(),
        scalar(-0.2),
        tolerance,
    );
    assert_eq!(
        result_with_contacts.get_object_hits(0),
        ObjectIdSet::new(0b10) | ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID)
    );
    assert_eq!(
        result_with_contacts.get_object_hits(1),
        ObjectIdSet::new(0b01) | ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID)
    );
    expect_collision_result_is_consistent(
        &result_with_contacts,
        &[ObjectIdSet::new(0b10), ObjectIdSet::new(0b01)],
    );
    assert!(
        !result_with_contacts
            .get_minimum_obstacle_info()
            .has_minimum_distance
    );
}

#[test]
fn compute_collisions_case05_matches_source_behavior() {
    test_compute_collisions_case05::<f32>();
    test_compute_collisions_case05::<f64>();
}

fn test_compute_collisions_case06<S>()
where
    S: RealField + Float + Debug + Default,
{
    let tolerance = scalar::<S>(10.0) * S::epsilon();
    let voxel_center = vec3::<S>(0.0, 0.0, 0.1);
    let mut robot = make_two_object_robot::<S>();
    robot.objects[0].spheres[0].center = vec3(0.0, 0.0, 0.0);
    robot.objects[0].spheres[0].radius = scalar(0.1);
    robot.objects[1].capsules[0].center = vec3(0.29, 0.0, 0.0);
    robot.objects[1].capsules[0].direction = vec3(0.0, 1.0, 0.0);
    robot.objects[1].capsules[0].radius = scalar(0.2);
    robot.objects[1].capsules[0].half_length = scalar(0.1);
    let environment = make_environment(voxel_center, scalar(0.02), 42);
    update_aligned_boxes(scalar(10.0), &mut robot);

    let mut result = CollisionResult::<S>::new(robot.objects.size(), collision_free_options());
    let status = compute_collisions(&environment, &robot, &collision_free_options(), &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result.get_has_collisions());

    let distance_options = object_distance_options();
    let status = compute_collisions(&environment, &robot, &distance_options, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result.get_has_collisions());
    assert_scalar_approx(result.get_minimum_distance_for(0), scalar(-0.02), tolerance);
    assert_scalar_approx(result.get_minimum_distance_for(1), scalar(-0.01), tolerance);
    assert_scalar_approx(result.get_minimum_distance(), scalar(-0.02), tolerance);
    assert_eq!(
        result.get_object_hits(0),
        ObjectIdSet::new(0b10) | ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID)
    );
    assert_eq!(result.get_object_hits(1), ObjectIdSet::new(0b01));
    assert_minimum_obstacle_info(&result, voxel_center, 42);

    let mut result_with_contacts =
        CollisionResult::<S>::new(robot.objects.size(), contact_point_options());
    let contact_options = contact_point_options();
    let status = compute_collisions(
        &environment,
        &robot,
        &contact_options,
        &mut result_with_contacts,
    );
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result_with_contacts.get_has_collisions());
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(0),
        scalar(-0.02),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance_for(1),
        scalar(-0.01),
        tolerance,
    );
    assert_scalar_approx(
        result_with_contacts.get_minimum_distance(),
        scalar(-0.02),
        tolerance,
    );
    assert_eq!(
        result_with_contacts.get_object_hits(0),
        ObjectIdSet::new(0b10) | ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID)
    );
    assert_eq!(
        result_with_contacts.get_object_hits(1),
        ObjectIdSet::new(0b01)
    );
    expect_collision_result_is_consistent(
        &result_with_contacts,
        &[
            ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID),
            ObjectIdSet::new(0b01),
        ],
    );
    assert_minimum_obstacle_info(&result_with_contacts, voxel_center, 42);
}

#[test]
fn compute_collisions_case06_matches_source_behavior() {
    test_compute_collisions_case06::<f32>();
    test_compute_collisions_case06::<f64>();
}

fn test_compute_collisions_extra_exclusion_bitmask<S>()
where
    S: RealField + Float + Debug + Default,
{
    let mut robot = CollisionObjects::default();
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

    let environment = make_environment(vec3(-0.1, 0.0, 0.1), scalar(0.09), 42);
    let mut result = CollisionResult::<S>::new(robot.objects.size(), collision_free_options());
    update_aligned_boxes(scalar(10.0), &mut robot);

    let status = compute_collisions(&environment, &robot, &collision_free_options(), &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result.get_has_collisions());

    let distance_options = object_distance_options();
    let status = compute_collisions(&environment, &robot, &distance_options, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert_eq!(
        result.get_object_hits(0),
        ObjectIdSet::new(0b10) | ObjectIdSet::from(K_DEFAULT_VOXEL_MAP_ID)
    );
    assert_eq!(result.get_object_hits(1), ObjectIdSet::new(0b01));

    let masked_environment = object_distance_options_with_exclusion(K_VOXEL_MAP_ID_SET);
    let status = compute_collisions(&environment, &robot, &masked_environment, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert_eq!(result.get_object_hits(0), ObjectIdSet::new(0b10));
    assert_eq!(result.get_object_hits(1), ObjectIdSet::new(0b01));

    let masked_middle = object_distance_options_with_exclusion(ObjectIdSet::new(0b01));
    let status = compute_collisions(&environment, &robot, &masked_middle, &mut result);
    assert_eq!(status.code(), StatusCode::Ok);
    assert!(result.get_object_hits(0).is_empty());
    assert!(result.get_object_hits(1).is_empty());
}

#[test]
fn compute_collisions_exclusion_bitmask_matches_source_behavior() {
    test_compute_collisions_extra_exclusion_bitmask::<f32>();
    test_compute_collisions_extra_exclusion_bitmask::<f64>();
}
