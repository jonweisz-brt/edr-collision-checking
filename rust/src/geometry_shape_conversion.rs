use nalgebra::RealField;
use num_traits::{Float, FromPrimitive};

use crate::{
    cc_check_eq, geometry_shapes, ok_status, CompositeObject, ErrorMessage, Pose3, PrimitivesCount,
    Status, StatusCode, Vector3x, VoxelMapObject,
};

fn scalar_from_f64<Scalar>(value: f64) -> Scalar
where
    Scalar: RealField + Float + FromPrimitive,
{
    Scalar::from_f64(value).expect("failed to convert f64 scalar")
}

fn unimplemented_status() -> Status {
    Status::new(StatusCode::Unimplemented, ErrorMessage::None)
}

fn check_shape_type(shape: &geometry_shapes::Shape, expected: geometry_shapes::ShapeType) {
    cc_check_eq!(
        shape.shape_type(),
        expected,
        "Requesting incompatible Geometry type: {} != {}",
        geometry_shapes::to_string(expected),
        geometry_shapes::to_string(shape.shape_type())
    );
}

fn sphere_shape_to_sphere<Scalar>(
    world_pose_shape: Pose3<Scalar>,
    shape: &geometry_shapes::Sphere,
    padding: Scalar,
) -> crate::Sphere<Scalar>
where
    Scalar: RealField + Float + FromPrimitive,
{
    let world_pose_local = world_pose_shape * shape.local_transform().cast();
    crate::Sphere {
        center: world_pose_local.translation,
        radius: scalar_from_f64::<Scalar>(shape.radius()) + padding,
    }
}

fn capsule_shape_to_capsule<Scalar>(
    world_pose_shape: Pose3<Scalar>,
    shape: &geometry_shapes::Capsule,
    padding: Scalar,
) -> crate::Capsule<Scalar>
where
    Scalar: RealField + Float + FromPrimitive,
{
    let world_pose_local = world_pose_shape * shape.local_transform().cast();
    crate::Capsule {
        center: world_pose_local.translation,
        direction: world_pose_local.rotation_matrix()
            * Vector3x::new(Scalar::zero(), Scalar::zero(), Scalar::one()),
        half_length: scalar_from_f64::<Scalar>(shape.length()) * scalar_from_f64(0.5),
        radius: scalar_from_f64::<Scalar>(shape.radius()) + padding,
    }
}

fn box_shape_to_box<Scalar>(
    world_pose_shape: Pose3<Scalar>,
    shape: &geometry_shapes::Box,
    padding: Scalar,
) -> crate::Box<Scalar>
where
    Scalar: RealField + Float + FromPrimitive,
{
    let world_pose_local = world_pose_shape * shape.local_transform().cast();
    crate::Box {
        center: world_pose_local.translation,
        box_rotation_world: world_pose_local.rotation_matrix().transpose(),
        half_lengths: shape.size().map(scalar_from_f64::<Scalar>) * scalar_from_f64::<Scalar>(0.5)
            + Vector3x::repeat(padding),
    }
}

pub fn geometry_shapes_sphere_to_sphere<Scalar>(
    world_pose_shape: Pose3<Scalar>,
    shape: &geometry_shapes::Shape,
    padding: Scalar,
) -> crate::Sphere<Scalar>
where
    Scalar: RealField + Float + FromPrimitive,
{
    check_shape_type(shape, geometry_shapes::ShapeType::Sphere);
    let geometry_shapes::Shape::Sphere(shape) = shape else {
        unreachable!();
    };
    sphere_shape_to_sphere(world_pose_shape, shape, padding)
}

pub fn geometry_shapes_capsule_to_capsule<Scalar>(
    world_pose_shape: Pose3<Scalar>,
    shape: &geometry_shapes::Shape,
    padding: Scalar,
) -> crate::Capsule<Scalar>
where
    Scalar: RealField + Float + FromPrimitive,
{
    check_shape_type(shape, geometry_shapes::ShapeType::Capsule);
    let geometry_shapes::Shape::Capsule(shape) = shape else {
        unreachable!();
    };
    capsule_shape_to_capsule(world_pose_shape, shape, padding)
}

pub fn geometry_shapes_box_to_box<Scalar>(
    world_pose_shape: Pose3<Scalar>,
    shape: &geometry_shapes::Shape,
    padding: Scalar,
) -> crate::Box<Scalar>
where
    Scalar: RealField + Float + FromPrimitive,
{
    check_shape_type(shape, geometry_shapes::ShapeType::Box);
    let geometry_shapes::Shape::Box(shape) = shape else {
        unreachable!();
    };
    box_shape_to_box(world_pose_shape, shape, padding)
}

pub fn add_geometry_shapes_to_primitives_count(
    shape: &geometry_shapes::Shape,
    primitives_count: &mut PrimitivesCount,
) -> Status {
    match shape {
        geometry_shapes::Shape::Sphere(_) => primitives_count.num_spheres += 1,
        geometry_shapes::Shape::Spheres(shape) => {
            primitives_count.num_spheres += shape.spheres().len()
        }
        geometry_shapes::Shape::CompositeShape(shape) => {
            for sub_shape in shape.shapes() {
                let status = add_geometry_shapes_to_primitives_count(sub_shape, primitives_count);
                if !status.ok() {
                    return status;
                }
            }
        }
        geometry_shapes::Shape::Capsule(_) => primitives_count.num_capsules += 1,
        geometry_shapes::Shape::Box(_) => primitives_count.num_boxes += 1,
    }
    ok_status()
}

pub fn add_geometry_shapes_to_composite_object<Scalar>(
    world_pose_shape: Pose3<Scalar>,
    shape: &geometry_shapes::Shape,
    margin: Scalar,
    object: &mut CompositeObject<Scalar>,
    indices: &mut PrimitivesCount,
) -> Status
where
    Scalar: RealField + Float + FromPrimitive,
{
    match shape {
        geometry_shapes::Shape::Sphere(shape) => {
            object.spheres[indices.num_spheres] =
                sphere_shape_to_sphere(world_pose_shape, shape, margin);
            indices.num_spheres += 1;
        }
        geometry_shapes::Shape::Spheres(shape) => {
            for sphere in shape.spheres() {
                object.spheres[indices.num_spheres] =
                    sphere_shape_to_sphere(world_pose_shape, sphere, margin);
                indices.num_spheres += 1;
            }
        }
        geometry_shapes::Shape::CompositeShape(shape) => {
            let world_pose_local = world_pose_shape * shape.local_transform().cast();
            for sub_shape in shape.shapes() {
                let status = add_geometry_shapes_to_composite_object(
                    world_pose_local,
                    sub_shape,
                    margin,
                    object,
                    indices,
                );
                if !status.ok() {
                    return status;
                }
            }
        }
        geometry_shapes::Shape::Capsule(shape) => {
            object.capsules[indices.num_capsules] =
                capsule_shape_to_capsule(world_pose_shape, shape, margin);
            indices.num_capsules += 1;
        }
        geometry_shapes::Shape::Box(shape) => {
            object.boxes[indices.num_boxes] = box_shape_to_box(world_pose_shape, shape, margin);
            indices.num_boxes += 1;
        }
    }
    ok_status()
}

pub fn add_spheres_to_voxel_map_object<Scalar>(
    shape: &geometry_shapes::Shape,
    margin: Scalar,
    object: &mut VoxelMapObject<Scalar>,
) -> Status
where
    Scalar: RealField + Float + FromPrimitive,
{
    match shape {
        geometry_shapes::Shape::Sphere(shape) => {
            object.add_sphere(sphere_shape_to_sphere(Pose3::identity(), shape, margin), -1);
        }
        geometry_shapes::Shape::Spheres(shape) => {
            for sphere in shape.spheres() {
                object.add_sphere(
                    sphere_shape_to_sphere(Pose3::identity(), sphere, margin),
                    -1,
                );
            }
        }
        geometry_shapes::Shape::CompositeShape(shape) => {
            for sub_shape in shape.shapes() {
                let status = add_spheres_to_voxel_map_object(sub_shape, margin, object);
                if !status.ok() {
                    return status;
                }
            }
        }
        geometry_shapes::Shape::Capsule(_) | geometry_shapes::Shape::Box(_) => {
            return unimplemented_status();
        }
    }
    ok_status()
}
