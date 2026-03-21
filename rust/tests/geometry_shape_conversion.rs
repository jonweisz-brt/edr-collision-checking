use std::{
    any::Any,
    fmt::Debug,
    panic::{self, AssertUnwindSafe},
};

use collision_checking::{
    add_geometry_shapes_to_composite_object, add_geometry_shapes_to_primitives_count,
    add_spheres_to_voxel_map_object, geometry_shapes, geometry_shapes_box_to_box,
    geometry_shapes_capsule_to_capsule, geometry_shapes_sphere_to_sphere, rotation_from_rpy,
    CompositeObject, Pose3, PrimitivesCount, Quaternionx, StatusCode, Vector3x, VoxelMapObject,
};
use nalgebra::{RealField, UnitQuaternion};
use num_traits::{Float, FromPrimitive};

fn scalar<S>(value: f64) -> S
where
    S: RealField + Float + FromPrimitive,
{
    S::from_f64(value).unwrap()
}

fn vec3<S>(x: f64, y: f64, z: f64) -> Vector3x<S>
where
    S: RealField + Float + FromPrimitive,
{
    Vector3x::new(scalar(x), scalar(y), scalar(z))
}

fn pose_f64(translation: [f64; 3], quaternion_wxyz: [f64; 4]) -> Pose3<f64> {
    Pose3::from_parts(
        vec3(translation[0], translation[1], translation[2]),
        Quaternionx::new(
            quaternion_wxyz[0],
            quaternion_wxyz[1],
            quaternion_wxyz[2],
            quaternion_wxyz[3],
        ),
    )
}

fn pose_from_rpy(translation: [f64; 3], rpy: [f64; 3]) -> Pose3<f64> {
    let rotation = rotation_from_rpy::<f64>(rpy[0], rpy[1], rpy[2]);
    let quaternion = UnitQuaternion::from_matrix(&rotation).into_inner();
    Pose3::from_parts(
        vec3(translation[0], translation[1], translation[2]),
        quaternion,
    )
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
    for index in 0..3 {
        assert_scalar_approx(actual[index], expected[index], tolerance);
    }
}

fn assert_matrix_approx<S>(
    actual: nalgebra::Matrix3<S>,
    expected: nalgebra::Matrix3<S>,
    tolerance: S,
) where
    S: RealField + Float + Debug,
{
    for row in 0..3 {
        for column in 0..3 {
            assert_scalar_approx(actual[(row, column)], expected[(row, column)], tolerance);
        }
    }
}

fn run_sphere_conversion_test<S>()
where
    S: RealField + Float + FromPrimitive + Debug,
{
    let tolerance = scalar::<S>(10.0) * S::epsilon();
    let shape: geometry_shapes::Shape = geometry_shapes::Sphere::new(1.0).into();

    let sphere = geometry_shapes_sphere_to_sphere::<S>(Pose3::identity(), &shape, scalar(0.2));
    assert_scalar_approx(sphere.radius, scalar(1.2), tolerance);

    let mut primitives_count = PrimitivesCount::default();
    assert_eq!(
        add_geometry_shapes_to_primitives_count(&shape, &mut primitives_count).code(),
        StatusCode::Ok
    );
    assert_eq!(primitives_count.num_spheres, 1);
    assert_eq!(primitives_count.num_capsules, 0);
    assert_eq!(primitives_count.num_boxes, 0);

    let mut indices = PrimitivesCount::default();
    let mut objects = CompositeObject::<S>::default();
    objects.resize_buffers(primitives_count);
    assert_eq!(
        add_geometry_shapes_to_composite_object(
            Pose3::identity(),
            &shape,
            scalar(0.1),
            &mut objects,
            &mut indices,
        )
        .code(),
        StatusCode::Ok
    );
    assert_eq!(indices.num_spheres, 1);
    assert_eq!(indices.num_capsules, 0);
    assert_eq!(indices.num_boxes, 0);
    assert_eq!(objects.spheres.size(), 1);
    assert_scalar_approx(objects.spheres[0].radius, scalar(1.1), tolerance);
}

fn run_capsule_conversion_test<S>()
where
    S: RealField + Float + FromPrimitive + Debug,
{
    let tolerance = scalar::<S>(10.0) * S::epsilon();
    let local_transform = pose_from_rpy([2.0, 4.0, 6.0], [-1.0, -2.0, -3.0]);
    let mut shape = geometry_shapes::Capsule::new(2.0, 1.0);
    shape.set_local_transform(local_transform);
    let shape: geometry_shapes::Shape = shape.into();

    let capsule = geometry_shapes_capsule_to_capsule::<S>(Pose3::identity(), &shape, scalar(0.2));
    assert_scalar_approx(capsule.radius, scalar(1.2), tolerance);
    assert_scalar_approx(capsule.half_length, scalar(1.0), tolerance);
    assert_vector_approx(capsule.center, vec3(2.0, 4.0, 6.0), tolerance);
    assert_vector_approx(
        capsule.direction,
        local_transform
            .rotation_matrix()
            .column(2)
            .into_owned()
            .cast(),
        tolerance,
    );

    let mut primitives_count = PrimitivesCount::default();
    assert_eq!(
        add_geometry_shapes_to_primitives_count(&shape, &mut primitives_count).code(),
        StatusCode::Ok
    );
    assert_eq!(primitives_count.num_spheres, 0);
    assert_eq!(primitives_count.num_capsules, 1);
    assert_eq!(primitives_count.num_boxes, 0);

    let mut indices = PrimitivesCount::default();
    let mut objects = CompositeObject::<S>::default();
    objects.resize_buffers(primitives_count);
    assert_eq!(
        add_geometry_shapes_to_composite_object(
            Pose3::identity(),
            &shape,
            scalar(0.1),
            &mut objects,
            &mut indices,
        )
        .code(),
        StatusCode::Ok
    );
    assert_eq!(indices.num_spheres, 0);
    assert_eq!(indices.num_capsules, 1);
    assert_eq!(indices.num_boxes, 0);
    assert_eq!(objects.capsules.size(), 1);
    assert_scalar_approx(objects.capsules[0].radius, scalar(1.1), tolerance);
    assert_scalar_approx(objects.capsules[0].half_length, scalar(1.0), tolerance);
    assert_vector_approx(objects.capsules[0].center, vec3(2.0, 4.0, 6.0), tolerance);
    assert_vector_approx(
        objects.capsules[0].direction,
        local_transform
            .rotation_matrix()
            .column(2)
            .into_owned()
            .cast(),
        tolerance,
    );
}

fn run_box_conversion_test<S>()
where
    S: RealField + Float + FromPrimitive + Debug,
{
    let tolerance = scalar::<S>(10.0) * S::epsilon();
    let local_transform = pose_from_rpy([2.0, 4.0, 6.0], [-1.0, -2.0, -3.0]);
    let mut shape = geometry_shapes::Box::new(vec3(1.0, 2.0, 3.0));
    shape.set_local_transform(local_transform);
    let shape: geometry_shapes::Shape = shape.into();

    let box_shape = geometry_shapes_box_to_box::<S>(Pose3::identity(), &shape, scalar(0.2));
    assert_vector_approx(box_shape.half_lengths, vec3(0.7, 1.2, 1.7), tolerance);
    assert_vector_approx(box_shape.center, vec3(2.0, 4.0, 6.0), tolerance);
    assert_matrix_approx(
        box_shape.box_rotation_world,
        local_transform.rotation_matrix().transpose().cast(),
        tolerance,
    );

    let mut primitives_count = PrimitivesCount::default();
    assert_eq!(
        add_geometry_shapes_to_primitives_count(&shape, &mut primitives_count).code(),
        StatusCode::Ok
    );
    assert_eq!(primitives_count.num_spheres, 0);
    assert_eq!(primitives_count.num_capsules, 0);
    assert_eq!(primitives_count.num_boxes, 1);

    let mut indices = PrimitivesCount::default();
    let mut objects = CompositeObject::<S>::default();
    objects.resize_buffers(primitives_count);
    assert_eq!(
        add_geometry_shapes_to_composite_object(
            Pose3::identity(),
            &shape,
            scalar(0.1),
            &mut objects,
            &mut indices,
        )
        .code(),
        StatusCode::Ok
    );
    assert_eq!(indices.num_spheres, 0);
    assert_eq!(indices.num_capsules, 0);
    assert_eq!(indices.num_boxes, 1);
    assert_eq!(objects.boxes.size(), 1);
    assert_vector_approx(
        objects.boxes[0].half_lengths,
        vec3(0.6, 1.1, 1.6),
        tolerance,
    );
    assert_vector_approx(objects.boxes[0].center, vec3(2.0, 4.0, 6.0), tolerance);
    assert_matrix_approx(
        objects.boxes[0].box_rotation_world,
        local_transform.rotation_matrix().transpose().cast(),
        tolerance,
    );
}

fn run_composite_shape_conversion_test<S>()
where
    S: RealField + Float + FromPrimitive + Debug,
{
    let tolerance = scalar::<S>(10.0) * S::epsilon();
    let sphere_shape = geometry_shapes::Sphere::new(1.0);

    let local_transform = pose_from_rpy([2.0, 4.0, 6.0], [-1.0, -2.0, -3.0]);
    let mut capsule_shape = geometry_shapes::Capsule::new(2.0, 1.0);
    capsule_shape.set_local_transform(local_transform);

    let mut box_shape = geometry_shapes::Box::new(vec3(1.0, 2.0, 3.0));
    box_shape.set_local_transform(local_transform);

    let composite_shape: geometry_shapes::Shape = geometry_shapes::CompositeShape::new(vec![
        sphere_shape.into(),
        capsule_shape.into(),
        box_shape.into(),
    ])
    .into();

    let mut primitives_count = PrimitivesCount::default();
    assert_eq!(
        add_geometry_shapes_to_primitives_count(&composite_shape, &mut primitives_count).code(),
        StatusCode::Ok
    );
    assert_eq!(primitives_count.num_spheres, 1);
    assert_eq!(primitives_count.num_capsules, 1);
    assert_eq!(primitives_count.num_boxes, 1);

    let mut indices = PrimitivesCount::default();
    let mut objects = CompositeObject::<S>::default();
    objects.resize_buffers(primitives_count);
    assert_eq!(
        add_geometry_shapes_to_composite_object(
            Pose3::identity(),
            &composite_shape,
            scalar(0.1),
            &mut objects,
            &mut indices,
        )
        .code(),
        StatusCode::Ok
    );
    assert_eq!(indices.num_spheres, 1);
    assert_eq!(indices.num_capsules, 1);
    assert_eq!(indices.num_boxes, 1);

    assert_eq!(objects.spheres.size(), 1);
    assert_scalar_approx(objects.spheres[0].radius, scalar(1.1), tolerance);

    assert_eq!(objects.capsules.size(), 1);
    assert_scalar_approx(objects.capsules[0].radius, scalar(1.1), tolerance);
    assert_scalar_approx(objects.capsules[0].half_length, scalar(1.0), tolerance);
    assert_vector_approx(objects.capsules[0].center, vec3(2.0, 4.0, 6.0), tolerance);
    assert_vector_approx(
        objects.capsules[0].direction,
        local_transform
            .rotation_matrix()
            .column(2)
            .into_owned()
            .cast(),
        tolerance,
    );

    assert_eq!(objects.boxes.size(), 1);
    assert_vector_approx(
        objects.boxes[0].half_lengths,
        vec3(0.6, 1.1, 1.6),
        tolerance,
    );
    assert_vector_approx(objects.boxes[0].center, vec3(2.0, 4.0, 6.0), tolerance);
    assert_matrix_approx(
        objects.boxes[0].box_rotation_world,
        local_transform.rotation_matrix().transpose().cast(),
        tolerance,
    );
}

fn run_nested_composite_shape_test<S>()
where
    S: RealField + Float + FromPrimitive + Debug,
{
    let tolerance = scalar::<S>(10.0) * S::epsilon();
    let local_transform = pose_f64([1.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]);
    let nested_local_transform = local_transform * local_transform;

    let mut sphere_shape = geometry_shapes::Sphere::new(1.0);
    sphere_shape.set_local_transform(local_transform);

    let mut capsule_shape = geometry_shapes::Capsule::new(2.0, 1.0);
    capsule_shape.set_local_transform(local_transform);

    let mut box_shape = geometry_shapes::Box::new(vec3(1.0, 2.0, 3.0));
    box_shape.set_local_transform(local_transform);

    let mut nested_composite_shape = geometry_shapes::CompositeShape::new(vec![
        sphere_shape.into(),
        capsule_shape.into(),
        box_shape.into(),
    ]);
    nested_composite_shape.set_local_transform(local_transform);

    let composite_shape: geometry_shapes::Shape = geometry_shapes::CompositeShape::new(vec![
        sphere_shape.into(),
        capsule_shape.into(),
        box_shape.into(),
        nested_composite_shape.into(),
    ])
    .into();

    let mut primitives_count = PrimitivesCount::default();
    assert_eq!(
        add_geometry_shapes_to_primitives_count(&composite_shape, &mut primitives_count).code(),
        StatusCode::Ok
    );
    assert_eq!(primitives_count.num_spheres, 2);
    assert_eq!(primitives_count.num_capsules, 2);
    assert_eq!(primitives_count.num_boxes, 2);

    let mut indices = PrimitivesCount::default();
    let mut objects = CompositeObject::<S>::default();
    objects.resize_buffers(primitives_count);
    assert_eq!(
        add_geometry_shapes_to_composite_object(
            Pose3::identity(),
            &composite_shape,
            scalar(0.1),
            &mut objects,
            &mut indices,
        )
        .code(),
        StatusCode::Ok
    );
    assert_eq!(indices.num_spheres, 2);
    assert_eq!(indices.num_capsules, 2);
    assert_eq!(indices.num_boxes, 2);

    assert_eq!(objects.spheres.size(), 2);
    for sphere in &objects.spheres {
        assert_scalar_approx(sphere.radius, scalar(1.1), tolerance);
    }
    assert_vector_approx(objects.spheres[0].center, vec3(1.0, 0.0, 0.0), tolerance);
    assert_vector_approx(objects.spheres[1].center, vec3(2.0, 0.0, 0.0), tolerance);

    assert_eq!(objects.capsules.size(), 2);
    for capsule in &objects.capsules {
        assert_scalar_approx(capsule.radius, scalar(1.1), tolerance);
        assert_scalar_approx(capsule.half_length, scalar(1.0), tolerance);
    }
    assert_vector_approx(objects.capsules[0].center, vec3(1.0, 0.0, 0.0), tolerance);
    assert_vector_approx(objects.capsules[1].center, vec3(2.0, 0.0, 0.0), tolerance);
    assert_vector_approx(
        objects.capsules[0].direction,
        local_transform
            .rotation_matrix()
            .column(2)
            .into_owned()
            .cast(),
        tolerance,
    );
    assert_vector_approx(
        objects.capsules[1].direction,
        nested_local_transform
            .rotation_matrix()
            .column(2)
            .into_owned()
            .cast(),
        tolerance,
    );

    assert_eq!(objects.boxes.size(), 2);
    for box_shape in &objects.boxes {
        assert_vector_approx(box_shape.half_lengths, vec3(0.6, 1.1, 1.6), tolerance);
    }
    assert_vector_approx(objects.boxes[0].center, vec3(1.0, 0.0, 0.0), tolerance);
    assert_vector_approx(objects.boxes[1].center, vec3(2.0, 0.0, 0.0), tolerance);
    assert_matrix_approx(
        objects.boxes[0].box_rotation_world,
        local_transform.rotation_matrix().transpose().cast(),
        tolerance,
    );
    assert_matrix_approx(
        objects.boxes[1].box_rotation_world,
        nested_local_transform.rotation_matrix().transpose().cast(),
        tolerance,
    );
}

#[test]
fn sphere_conversion_panics_on_wrong_shape_type() {
    let shape: geometry_shapes::Shape = geometry_shapes::Capsule::new(0.1, 0.2).into();
    assert_panics_with("ShapeType::SPHERE", || {
        let _ = geometry_shapes_sphere_to_sphere::<f64>(Pose3::identity(), &shape, 0.1);
    });
}

#[test]
fn capsule_conversion_panics_on_wrong_shape_type() {
    let shape: geometry_shapes::Shape = geometry_shapes::Sphere::new(0.1).into();
    assert_panics_with("ShapeType::CAPSULE", || {
        let _ = geometry_shapes_capsule_to_capsule::<f64>(Pose3::identity(), &shape, 0.1);
    });
}

#[test]
fn box_conversion_panics_on_wrong_shape_type() {
    let shape: geometry_shapes::Shape = geometry_shapes::Sphere::new(0.1).into();
    assert_panics_with("ShapeType::BOX", || {
        let _ = geometry_shapes_box_to_box::<f64>(Pose3::identity(), &shape, 0.1);
    });
}

#[test]
fn sphere_conversion_matches_source_behavior_for_f32_and_f64() {
    run_sphere_conversion_test::<f32>();
    run_sphere_conversion_test::<f64>();
}

#[test]
fn capsule_conversion_matches_source_behavior_for_f32_and_f64() {
    run_capsule_conversion_test::<f32>();
    run_capsule_conversion_test::<f64>();
}

#[test]
fn box_conversion_matches_source_behavior_for_f32_and_f64() {
    run_box_conversion_test::<f32>();
    run_box_conversion_test::<f64>();
}

#[test]
fn composite_shape_conversion_matches_source_behavior_for_f32_and_f64() {
    run_composite_shape_conversion_test::<f32>();
    run_composite_shape_conversion_test::<f64>();
}

#[test]
fn nested_composite_shape_propagates_local_transform_for_f32_and_f64() {
    run_nested_composite_shape_test::<f32>();
    run_nested_composite_shape_test::<f64>();
}

#[test]
fn spheres_container_is_supported_as_an_expanded_case() {
    let shape: geometry_shapes::Shape = geometry_shapes::Spheres::from_centers_and_radii(
        &[vec3(1.0, 0.0, 0.0), vec3(2.0, 0.0, 0.0)],
        &[1.0, 2.0],
    )
    .into();
    let mut primitives_count = PrimitivesCount::default();
    assert_eq!(
        add_geometry_shapes_to_primitives_count(&shape, &mut primitives_count).code(),
        StatusCode::Ok
    );
    assert_eq!(primitives_count.num_spheres, 2);
    assert_eq!(primitives_count.num_capsules, 0);
    assert_eq!(primitives_count.num_boxes, 0);

    let mut indices = PrimitivesCount::default();
    let mut objects = CompositeObject::<f64>::default();
    objects.resize_buffers(primitives_count);
    assert_eq!(
        add_geometry_shapes_to_composite_object(
            Pose3::identity(),
            &shape,
            0.1,
            &mut objects,
            &mut indices,
        )
        .code(),
        StatusCode::Ok
    );
    assert_eq!(indices.num_spheres, 2);
    assert_eq!(objects.spheres.size(), 2);
    assert_vector_approx(objects.spheres[0].center, vec3(1.0, 0.0, 0.0), 1e-12);
    assert_vector_approx(objects.spheres[1].center, vec3(2.0, 0.0, 0.0), 1e-12);
    assert_scalar_approx(objects.spheres[0].radius, 1.1, 1e-12);
    assert_scalar_approx(objects.spheres[1].radius, 2.1, 1e-12);
}

#[test]
fn voxel_map_sphere_addition_supports_spheres_and_rejects_boxes() {
    let shape: geometry_shapes::Shape = geometry_shapes::Spheres::from_centers_and_radii(
        &[vec3(1.0, 2.0, 3.0), vec3(-1.0, -2.0, -3.0)],
        &[0.4, 0.5],
    )
    .into();
    let mut voxel_map = VoxelMapObject::<f64>::default();
    voxel_map.resize_buffers(2);
    assert_eq!(
        add_spheres_to_voxel_map_object(&shape, 0.1, &mut voxel_map).code(),
        StatusCode::Ok
    );
    assert_eq!(voxel_map.size(), 2);
    let voxels: Vec<_> = voxel_map.get_voxel_range().into_iter().collect();
    assert_vector_approx(voxels[0].sphere.center, vec3(1.0, 2.0, 3.0), 1e-12);
    assert_vector_approx(voxels[1].sphere.center, vec3(-1.0, -2.0, -3.0), 1e-12);
    assert_scalar_approx(voxels[0].sphere.radius, 0.5, 1e-12);
    assert_scalar_approx(voxels[1].sphere.radius, 0.6, 1e-12);
    assert_eq!(voxels[0].index, -1);
    assert_eq!(voxels[1].index, -1);

    let unsupported_shape: geometry_shapes::Shape =
        geometry_shapes::Box::new(vec3(1.0, 2.0, 3.0)).into();
    let mut unsupported_voxel_map = VoxelMapObject::<f64>::default();
    unsupported_voxel_map.resize_buffers(1);
    assert_eq!(
        add_spheres_to_voxel_map_object(&unsupported_shape, 0.1, &mut unsupported_voxel_map).code(),
        StatusCode::Unimplemented
    );
}
