use nalgebra::RealField;
use num_traits::Float;

use crate::collision_result::ContactPointInfo;
use crate::composite_object::{composite_object_distance, CollisionObjects};
use crate::distance_point_box::distance_squared as distance_squared_point_box;
use crate::distance_point_point::distance_squared as distance_squared_point_point;
use crate::distance_point_segment::distance_squared as distance_squared_point_segment;
use crate::geometry::{do_overlap_aligned_box, do_overlap_aligned_box_sphere};
use crate::normalize_and_maybe_log::normalize_and_maybe_log;
use crate::object_id::{should_check_pair, ObjectIdSet, K_VOXEL_MAP_ID_SET};
use crate::options::QueryOptions;
use crate::status::{ok_status, ErrorMessage, Status, StatusCode};
use crate::voxel_map_object::VoxelMapObject;
use crate::CollisionResult;

fn scalar_sqrt<Scalar>(value: Scalar) -> Scalar
where
    Scalar: RealField + Float,
{
    <Scalar as Float>::sqrt(value)
}

fn normalize_or_zero<Scalar>(input: crate::Vector3x<Scalar>) -> crate::Vector3x<Scalar>
where
    Scalar: RealField + Float,
{
    let norm = input.norm();
    if norm <= Scalar::zero() {
        crate::Vector3x::zeros()
    } else {
        input / norm
    }
}

pub fn compute_collisions<Scalar>(
    obstacles: &VoxelMapObject<Scalar>,
    moving: &CollisionObjects<Scalar>,
    options: &QueryOptions,
    result: &mut CollisionResult<Scalar>,
) -> Status
where
    Scalar: RealField + Float + Default,
{
    let num_moving = moving.objects.size();
    if result.get_object_count() != num_moving {
        return Status::new(StatusCode::InvalidArgument, ErrorMessage::ResultSizeWrong);
    }
    if !result.memory_is_allocated_for(options) {
        return Status::new(
            StatusCode::InvalidArgument,
            ErrorMessage::ResultOptionsWrong,
        );
    }

    result.reset();

    for first in 0..num_moving {
        let first_object = &moving.objects[first];
        *result.get_object_id_set_mut(first) = first_object.flags.id_set;
        if options
            .get_exclusion_set()
            .overlaps(first_object.flags.id_set)
        {
            continue;
        }
        for second in (first + 1)..num_moving {
            let second_object = &moving.objects[second];
            if options
                .get_exclusion_set()
                .overlaps(second_object.flags.id_set)
            {
                continue;
            }
            if !should_check_pair(first_object.flags, second_object.flags) {
                continue;
            }
            if !do_overlap_aligned_box(&first_object.aabb, &second_object.aabb) {
                continue;
            }

            let distance_result = composite_object_distance(first_object, second_object, options);
            let distance = distance_result.distance;
            if distance <= Scalar::zero() {
                result
                    .get_object_hits_mut(first)
                    .insert_set(second_object.flags.id_set);
                result
                    .get_object_hits_mut(second)
                    .insert_set(first_object.flags.id_set);
                result.set_has_collisions(true);
                if options.is_collision_free_query() {
                    return ok_status();
                }
            }
            if !options.computes_object_distances() {
                continue;
            }

            if distance < result.get_minimum_distance_for(first) {
                *result.get_minimum_distance_for_mut(first) = distance;
                if options.computes_contact_points() {
                    *result.get_contact_point_info_mut(first) = ContactPointInfo {
                        contact_point_this: distance_result.contact_a,
                        contact_point_other: distance_result.contact_b,
                        normal_this_other: distance_result.a_normal_b,
                        other_id_set: second_object.flags.id_set,
                    };
                }
            }
            if distance < result.get_minimum_distance_for(second) {
                *result.get_minimum_distance_for_mut(second) = distance;
                if options.computes_contact_points() {
                    *result.get_contact_point_info_mut(second) = ContactPointInfo {
                        contact_point_this: distance_result.contact_b,
                        contact_point_other: distance_result.contact_a,
                        normal_this_other: -distance_result.a_normal_b,
                        other_id_set: first_object.flags.id_set,
                    };
                }
            }
            if distance < result.get_minimum_distance() {
                result.set_minimum_distance(distance);
            }
        }
    }

    if options.get_exclusion_set().overlaps(K_VOXEL_MAP_ID_SET) {
        return ok_status();
    }

    for voxel in obstacles.get_in_box_voxel_range(moving.aabb) {
        for object_index in 0..num_moving {
            let object = &moving.objects[object_index];
            if options.get_exclusion_set().overlaps(object.flags.id_set) {
                continue;
            }
            if !should_check_pair(object.flags, *obstacles.flags())
                || !object.flags.inclusion_set.contains(voxel.object_id)
                || !do_overlap_aligned_box_sphere(&object.aabb, &voxel.sphere)
            {
                continue;
            }

            for sphere in &object.spheres {
                let center_distance_result =
                    distance_squared_point_point(&sphere.as_point(), &voxel.sphere.as_point());
                let distance = scalar_sqrt(center_distance_result.distance_squared)
                    - sphere.radius
                    - voxel.sphere.radius;
                if distance <= Scalar::zero() {
                    result.set_has_collisions(true);
                    result
                        .get_object_hits_mut(object_index)
                        .insert_id(voxel.object_id);
                    if options.is_collision_free_query() {
                        return ok_status();
                    }
                }
                if !options.computes_object_distances() {
                    continue;
                }
                if distance >= result.get_minimum_distance_for(object_index) {
                    continue;
                }
                *result.get_minimum_distance_for_mut(object_index) = distance;
                if distance < result.get_minimum_distance() {
                    result.set_minimum_distance(distance);
                }
                result.set_minimum_obstacle_info(voxel.sphere.center, voxel.index);
                if options.computes_contact_points() {
                    let a_normal_b = normalize_or_zero(voxel.sphere.center - sphere.center);
                    *result.get_contact_point_info_mut(object_index) = ContactPointInfo {
                        contact_point_this: sphere.center + a_normal_b * sphere.radius,
                        contact_point_other: voxel.sphere.center - a_normal_b * voxel.sphere.radius,
                        normal_this_other: a_normal_b,
                        other_id_set: ObjectIdSet::from(voxel.object_id),
                    };
                }
            }

            for capsule in &object.capsules {
                let center_distance_result =
                    distance_squared_point_segment(&voxel.sphere.as_point(), &capsule.as_segment());
                let distance = scalar_sqrt(center_distance_result.distance_squared)
                    - capsule.radius
                    - voxel.sphere.radius;
                if distance <= Scalar::zero() {
                    result.set_has_collisions(true);
                    result
                        .get_object_hits_mut(object_index)
                        .insert_id(voxel.object_id);
                    if options.is_collision_free_query() {
                        return ok_status();
                    }
                }
                if !options.computes_object_distances() {
                    continue;
                }
                if distance >= result.get_minimum_distance_for(object_index) {
                    continue;
                }
                *result.get_minimum_distance_for_mut(object_index) = distance;
                if distance < result.get_minimum_distance() {
                    result.set_minimum_distance(distance);
                }
                result.set_minimum_obstacle_info(voxel.sphere.center, voxel.index);
                if options.computes_contact_points() {
                    let contact = capsule.center
                        + capsule.direction * center_distance_result.segment_parameter;
                    let a_normal_b = normalize_or_zero(voxel.sphere.center - contact);
                    *result.get_contact_point_info_mut(object_index) = ContactPointInfo {
                        contact_point_this: capsule.center + a_normal_b * capsule.radius,
                        contact_point_other: voxel.sphere.center - a_normal_b * voxel.sphere.radius,
                        normal_this_other: a_normal_b,
                        other_id_set: ObjectIdSet::from(voxel.object_id),
                    };
                }
            }

            for oriented_box in &object.boxes {
                let center_distance_result =
                    distance_squared_point_box(&voxel.sphere.as_point(), oriented_box);
                let distance =
                    scalar_sqrt(center_distance_result.distance_squared) - voxel.sphere.radius;
                if distance <= Scalar::zero() {
                    result.set_has_collisions(true);
                    result
                        .get_object_hits_mut(object_index)
                        .insert_id(voxel.object_id);
                    if options.is_collision_free_query() {
                        return ok_status();
                    }
                }
                if !options.computes_object_distances() {
                    continue;
                }
                if distance >= result.get_minimum_distance_for(object_index) {
                    continue;
                }
                *result.get_minimum_distance_for_mut(object_index) = distance;
                if distance < result.get_minimum_distance() {
                    result.set_minimum_distance(distance);
                }
                result.set_minimum_obstacle_info(voxel.sphere.center, voxel.index);
                if options.computes_contact_points() {
                    let contact = oriented_box.box_rotation_world.transpose()
                        * center_distance_result.point_on_box
                        + oriented_box.center;
                    let normal = normalize_and_maybe_log(voxel.sphere.center - contact);
                    *result.get_contact_point_info_mut(object_index) = ContactPointInfo {
                        contact_point_this: contact,
                        contact_point_other: voxel.sphere.center - normal * voxel.sphere.radius,
                        normal_this_other: normal,
                        other_id_set: ObjectIdSet::from(voxel.object_id),
                    };
                }
            }
        }
    }

    ok_status()
}
