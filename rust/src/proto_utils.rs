use nalgebra::{Rotation3, UnitQuaternion, Vector3};
use num_traits::ToPrimitive;

use crate::{
    collision_state_proto, geometry_shapes, AxisAlignedBoundingBox3dProto, Box as GeometryBox,
    Capsule as GeometryCapsule, CollisionObjects, CollisionResult, CollisionStateProto,
    ObjectIdSet, Pose3, Quaternionx, Sphere as GeometrySphere, Status, StatusCode, Vector3x,
    VoxelMapObject, K_VOXEL_MAP_IDS, K_VOXEL_MAP_OBJECT_NAME,
};

fn scalar_to_f64<Scalar>(value: Scalar) -> f64
where
    Scalar: ToPrimitive,
{
    value.to_f64().expect("failed to convert scalar to f64")
}

fn vector3_to_proto<Scalar>(vector: Vector3x<Scalar>) -> crate::proto::Vector3dProto
where
    Scalar: ToPrimitive + Copy,
{
    crate::proto::Vector3dProto {
        vec: vec![
            scalar_to_f64(vector[0]),
            scalar_to_f64(vector[1]),
            scalar_to_f64(vector[2]),
        ],
    }
}

fn pose_to_proto<Scalar>(pose: Pose3<Scalar>) -> crate::proto::Pose3dProto
where
    Scalar: nalgebra::RealField + num_traits::Float + ToPrimitive + Copy,
{
    let vector = pose.quaternion.vector();
    crate::proto::Pose3dProto {
        tx: Some(scalar_to_f64(pose.translation[0])),
        ty: Some(scalar_to_f64(pose.translation[1])),
        tz: Some(scalar_to_f64(pose.translation[2])),
        rx: Some(scalar_to_f64(vector[0])),
        ry: Some(scalar_to_f64(vector[1])),
        rz: Some(scalar_to_f64(vector[2])),
        rw: Some(scalar_to_f64(pose.quaternion.scalar())),
    }
}

fn identity_pose_proto() -> crate::proto::Pose3dProto {
    crate::proto::Pose3dProto {
        tx: Some(0.0),
        ty: Some(0.0),
        tz: Some(0.0),
        rx: Some(0.0),
        ry: Some(0.0),
        rz: Some(0.0),
        rw: Some(1.0),
    }
}

fn capsule_pose_quaternion<Scalar>(capsule: &GeometryCapsule<Scalar>) -> Quaternionx<f64>
where
    Scalar: nalgebra::RealField + num_traits::Float + ToPrimitive + Copy,
{
    let mut direction = Vector3::new(
        scalar_to_f64(capsule.direction[0]),
        scalar_to_f64(capsule.direction[1]),
        scalar_to_f64(capsule.direction[2]),
    );
    if direction.norm_squared() == 0.0 {
        direction = Vector3::new(0.0, 0.0, 1.0);
    } else {
        direction = direction.normalize();
    }

    let helper = if direction[2].abs() > 0.9 {
        Vector3::new(0.0, 1.0, 0.0)
    } else {
        Vector3::new(0.0, 0.0, 1.0)
    };
    let x_axis = helper.cross(&direction).normalize();
    let y_axis = direction.cross(&x_axis).normalize();
    let rotation = Rotation3::from_matrix_unchecked(nalgebra::Matrix3::from_columns(&[
        x_axis, y_axis, direction,
    ]));
    UnitQuaternion::from_rotation_matrix(&rotation).into_inner()
}

pub fn to_marker_proto_sphere<Scalar>(
    sphere: &GeometrySphere<Scalar>,
) -> geometry_shapes::proto::Marker
where
    Scalar: nalgebra::RealField + num_traits::Float + ToPrimitive + Copy,
{
    geometry_shapes::proto::Marker {
        pose: Some(pose_to_proto(Pose3::from_parts(
            sphere.center,
            Quaternionx::new(
                Scalar::one(),
                Scalar::zero(),
                Scalar::zero(),
                Scalar::zero(),
            ),
        ))),
        color: None,
        shape: Some(geometry_shapes::proto::ShapePrimitive {
            r#box: None,
            sphere: Some(geometry_shapes::proto::Sphere {
                radius: Some(scalar_to_f64(sphere.radius)),
            }),
            capsule: None,
            sub_shapes: Vec::new(),
        }),
    }
}

pub fn to_marker_proto_capsule<Scalar>(
    capsule: &GeometryCapsule<Scalar>,
) -> geometry_shapes::proto::Marker
where
    Scalar: nalgebra::RealField + num_traits::Float + ToPrimitive + Copy,
{
    let quaternion = capsule_pose_quaternion(capsule);
    geometry_shapes::proto::Marker {
        pose: Some(crate::proto::Pose3dProto {
            tx: Some(scalar_to_f64(capsule.center[0])),
            ty: Some(scalar_to_f64(capsule.center[1])),
            tz: Some(scalar_to_f64(capsule.center[2])),
            rx: Some(quaternion.i),
            ry: Some(quaternion.j),
            rz: Some(quaternion.k),
            rw: Some(quaternion.w),
        }),
        color: None,
        shape: Some(geometry_shapes::proto::ShapePrimitive {
            r#box: None,
            sphere: None,
            capsule: Some(geometry_shapes::proto::Capsule {
                length: Some(2.0 * scalar_to_f64(capsule.half_length)),
                radius: Some(scalar_to_f64(capsule.radius)),
            }),
            sub_shapes: Vec::new(),
        }),
    }
}

pub fn to_marker_proto_box<Scalar>(
    oriented_box: &GeometryBox<Scalar>,
) -> geometry_shapes::proto::Marker
where
    Scalar: nalgebra::RealField + num_traits::Float + ToPrimitive + Copy,
{
    let world_rotation_box = oriented_box
        .box_rotation_world
        .transpose()
        .map(scalar_to_f64);
    let rotation = Rotation3::from_matrix_unchecked(world_rotation_box);
    let quaternion = UnitQuaternion::from_rotation_matrix(&rotation).into_inner();
    geometry_shapes::proto::Marker {
        pose: Some(crate::proto::Pose3dProto {
            tx: Some(scalar_to_f64(oriented_box.center[0])),
            ty: Some(scalar_to_f64(oriented_box.center[1])),
            tz: Some(scalar_to_f64(oriented_box.center[2])),
            rx: Some(quaternion.i),
            ry: Some(quaternion.j),
            rz: Some(quaternion.k),
            rw: Some(quaternion.w),
        }),
        color: None,
        shape: Some(geometry_shapes::proto::ShapePrimitive {
            r#box: Some(geometry_shapes::proto::Box {
                size: Some(crate::proto::Vector3dProto {
                    vec: vec![
                        2.0 * scalar_to_f64(oriented_box.half_lengths[0]),
                        2.0 * scalar_to_f64(oriented_box.half_lengths[1]),
                        2.0 * scalar_to_f64(oriented_box.half_lengths[2]),
                    ],
                }),
            }),
            sphere: None,
            capsule: None,
            sub_shapes: Vec::new(),
        }),
    }
}

pub fn to_bounding_box_proto<Scalar>(
    bounding_box: &crate::AlignedBox<Scalar>,
) -> AxisAlignedBoundingBox3dProto
where
    Scalar: nalgebra::RealField + num_traits::Float + ToPrimitive + Copy,
{
    AxisAlignedBoundingBox3dProto {
        min_corner: Some(vector3_to_proto(bounding_box.low)),
        max_corner: Some(vector3_to_proto(bounding_box.high)),
    }
}

pub fn make_collision_state_proto<Scalar, NameFn>(
    mut id_set_to_name: NameFn,
    obstacles: &VoxelMapObject<Scalar>,
    objects: &CollisionObjects<Scalar>,
    result: &CollisionResult<Scalar>,
) -> Result<CollisionStateProto, Status>
where
    Scalar: nalgebra::RealField + num_traits::Float + Default + ToPrimitive + Copy,
    NameFn: FnMut(ObjectIdSet) -> String,
{
    if result.get_object_count() != objects.objects.size() {
        return Err(Status::new(
            StatusCode::InvalidArgument,
            crate::ErrorMessage::ResultSizeWrong,
        ));
    }

    let mut proto = CollisionStateProto {
        collision_objects: Vec::with_capacity(result.get_object_count()),
        collision_objects_bounding_box: Some(to_bounding_box_proto(&objects.aabb)),
        environment_map_object_info: None,
        object_names: Vec::with_capacity(K_VOXEL_MAP_IDS.len() + result.get_object_count()),
    };

    for idx in 0..result.get_object_count() {
        let composite_object = &objects.objects[idx];
        let mut marker = geometry_shapes::proto::CompositeMarker {
            name: Some(id_set_to_name(composite_object.flags.id_set)),
            timeout: None,
            pose: Some(identity_pose_proto()),
            markers: Vec::with_capacity(
                composite_object.spheres.size()
                    + composite_object.capsules.size()
                    + composite_object.boxes.size(),
            ),
        };
        for sphere in &composite_object.spheres {
            marker.markers.push(to_marker_proto_sphere(sphere));
        }
        for capsule in &composite_object.capsules {
            marker.markers.push(to_marker_proto_capsule(capsule));
        }
        for oriented_box in &composite_object.boxes {
            marker.markers.push(to_marker_proto_box(oriented_box));
        }

        proto
            .collision_objects
            .push(collision_state_proto::CollisionObjectInfo {
                id_info: Some(collision_state_proto::ObjectIdInfo {
                    id_set: composite_object.flags.id_set.as_set_type(),
                    inclusion_set: composite_object.flags.inclusion_set.as_set_type(),
                }),
                marker: Some(marker),
                colliding: !result.get_object_hits(idx).is_empty(),
                bounding_box: Some(to_bounding_box_proto(&composite_object.aabb)),
            });
    }

    if obstacles.size() > 0 {
        let mut spheres = geometry_shapes::proto::CompositeMarker {
            name: Some(K_VOXEL_MAP_OBJECT_NAME.to_owned()),
            timeout: None,
            pose: Some(identity_pose_proto()),
            markers: Vec::with_capacity(obstacles.size()),
        };
        let mut sphere_ids = Vec::with_capacity(obstacles.size());
        for voxel in obstacles.get_voxel_range() {
            spheres.markers.push(to_marker_proto_sphere(&voxel.sphere));
            sphere_ids.push(ObjectIdSet::from(voxel.object_id).as_set_type());
        }
        proto.environment_map_object_info = Some(collision_state_proto::EnvironmentMapObjectInfo {
            id_info: Some(collision_state_proto::ObjectIdInfo {
                id_set: obstacles.flags().id_set.as_set_type(),
                inclusion_set: obstacles.flags().inclusion_set.as_set_type(),
            }),
            spheres: Some(spheres),
            sphere_ids,
        });
    }

    for (index, voxel_map_id) in K_VOXEL_MAP_IDS.iter().copied().enumerate() {
        proto
            .object_names
            .push(collision_state_proto::ObjectNameInfo {
                id_set: ObjectIdSet::from(voxel_map_id).as_set_type(),
                name: format!("{}_{}", K_VOXEL_MAP_OBJECT_NAME, index),
            });
    }
    for idx in 0..result.get_object_count() {
        let object = &objects.objects[idx];
        proto
            .object_names
            .push(collision_state_proto::ObjectNameInfo {
                id_set: object.flags.id_set.as_set_type(),
                name: id_set_to_name(object.flags.id_set),
            });
    }

    Ok(proto)
}
