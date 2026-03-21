use nalgebra::RealField;
use num_traits::Float;

use crate::cc_check_eq;
use crate::distance_box_box::distance_squared as distance_squared_box_box;
use crate::distance_point_box::distance_squared as distance_squared_point_box;
use crate::distance_point_point::distance_squared as distance_squared_point_point;
use crate::distance_point_segment::distance_squared as distance_squared_point_segment;
use crate::distance_segment_box::distance_squared as distance_squared_segment_box;
use crate::distance_segment_segment::distance_squared as distance_squared_segment_segment;
use crate::eigenmath::{Matrix3x, Vector3x};
use crate::geometry::{
    grow_aligned_box_around_aligned_box, grow_aligned_box_around_box,
    grow_aligned_box_around_capsule, grow_aligned_box_around_sphere, set_empty_size, AlignedBox,
    Box, Capsule, Sphere,
};
use crate::normalize_and_maybe_log::normalize_and_maybe_log;
use crate::object_id::{ObjectFlags, K_VOXEL_MAP_ID_SET};
use crate::options::QueryOptions;
use crate::vector::Vector;

fn scalar_sqrt<Scalar>(value: Scalar) -> Scalar
where
    Scalar: RealField + Float,
{
    <Scalar as Float>::sqrt(value)
}

fn dummy_precision<Scalar>() -> Scalar
where
    Scalar: RealField + Float,
{
    if Scalar::epsilon() > Scalar::from(1e-8).unwrap() {
        Scalar::from(1e-5).unwrap()
    } else {
        Scalar::from(1e-12).unwrap()
    }
}

fn normalize_or_zero<Scalar>(input: Vector3x<Scalar>) -> Vector3x<Scalar>
where
    Scalar: RealField + Float,
{
    let norm = input.norm();
    if norm < dummy_precision::<Scalar>() {
        Vector3x::zeros()
    } else {
        input / norm
    }
}

fn box_local_to_world<Scalar>(
    oriented_box: &Box<Scalar>,
    point_box: Vector3x<Scalar>,
) -> Vector3x<Scalar>
where
    Scalar: RealField + Float,
{
    oriented_box.box_rotation_world.transpose() * point_box + oriented_box.center
}

fn distance_only_result<Scalar>(distance: Scalar) -> CompositeObjectDistanceResult<Scalar>
where
    Scalar: RealField + Float,
{
    CompositeObjectDistanceResult {
        distance,
        contact_a: Vector3x::zeros(),
        contact_b: Vector3x::zeros(),
        a_normal_b: Vector3x::zeros(),
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PrimitivesCount {
    pub num_spheres: usize,
    pub num_capsules: usize,
    pub num_boxes: usize,
}

#[derive(Clone, Debug, PartialEq)]
pub struct CompositeObject<Scalar>
where
    Scalar: RealField + Float,
{
    pub flags: ObjectFlags,
    pub aabb: AlignedBox<Scalar>,
    pub spheres: Vector<Sphere<Scalar>>,
    pub capsules: Vector<Capsule<Scalar>>,
    pub boxes: Vector<Box<Scalar>>,
}

impl<Scalar> Default for CompositeObject<Scalar>
where
    Scalar: RealField + Float,
{
    fn default() -> Self {
        Self {
            flags: ObjectFlags::default(),
            aabb: AlignedBox::default(),
            spheres: Vector::new(),
            capsules: Vector::new(),
            boxes: Vector::new(),
        }
    }
}

impl<Scalar> CompositeObject<Scalar>
where
    Scalar: RealField + Float,
{
    pub fn resize_buffers(&mut self, primitives: PrimitivesCount) {
        self.spheres.resize(primitives.num_spheres);
        self.capsules.resize(primitives.num_capsules);
        self.boxes.resize(primitives.num_boxes);
    }

    pub fn assign_transformed_shape(
        &mut self,
        world_translation_object: Vector3x<Scalar>,
        world_rotation_object: Matrix3x<Scalar>,
        other: &Self,
    ) {
        cc_check_eq!(self.spheres.size(), other.spheres.size());
        cc_check_eq!(self.capsules.size(), other.capsules.size());
        cc_check_eq!(self.boxes.size(), other.boxes.size());

        for sidx in 0..self.spheres.size() {
            self.spheres[sidx].center =
                world_translation_object + world_rotation_object * other.spheres[sidx].center;
        }
        for cidx in 0..self.capsules.size() {
            self.capsules[cidx].center =
                world_translation_object + world_rotation_object * other.capsules[cidx].center;
            self.capsules[cidx].direction = world_rotation_object * other.capsules[cidx].direction;
        }
        for bidx in 0..self.boxes.size() {
            self.boxes[bidx].center =
                world_translation_object + world_rotation_object * other.boxes[bidx].center;
            self.boxes[bidx].box_rotation_world =
                other.boxes[bidx].box_rotation_world * world_rotation_object.transpose();
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct CollisionObjects<Scalar>
where
    Scalar: RealField + Float,
{
    pub aabb: AlignedBox<Scalar>,
    pub objects: Vector<CompositeObject<Scalar>>,
}

impl<Scalar> Default for CollisionObjects<Scalar>
where
    Scalar: RealField + Float,
{
    fn default() -> Self {
        Self {
            aabb: AlignedBox::default(),
            objects: Vector::new(),
        }
    }
}

impl<Scalar> CollisionObjects<Scalar>
where
    Scalar: RealField + Float,
{
    pub fn resize_buffers(&mut self, primitives: &[PrimitivesCount]) {
        self.objects.resize(primitives.len());
        for (index, primitive_count) in primitives.iter().copied().enumerate() {
            self.objects[index].resize_buffers(primitive_count);
        }
    }
}

pub fn update_aligned_box<Scalar>(padding: Scalar, updated_object: &mut CompositeObject<Scalar>)
where
    Scalar: RealField + Float,
{
    set_empty_size(&mut updated_object.aabb);
    for sphere in &updated_object.spheres {
        grow_aligned_box_around_sphere(sphere, &mut updated_object.aabb);
    }
    for capsule in &updated_object.capsules {
        grow_aligned_box_around_capsule(capsule, &mut updated_object.aabb);
    }
    for oriented_box in &updated_object.boxes {
        grow_aligned_box_around_box(oriented_box, &mut updated_object.aabb);
    }
    updated_object.aabb.low -= Vector3x::repeat(padding);
    updated_object.aabb.high += Vector3x::repeat(padding);
}

pub fn update_aligned_boxes<Scalar>(
    padding: Scalar,
    updated_moving_objects: &mut CollisionObjects<Scalar>,
) where
    Scalar: RealField + Float,
{
    set_empty_size(&mut updated_moving_objects.aabb);
    for object in &mut updated_moving_objects.objects {
        if object.flags.inclusion_set.is_empty() {
            continue;
        }
        update_aligned_box(padding, object);
        if object.flags.inclusion_set.overlaps(K_VOXEL_MAP_ID_SET) {
            grow_aligned_box_around_aligned_box(&object.aabb, &mut updated_moving_objects.aabb);
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CompositeObjectDistanceResult<Scalar>
where
    Scalar: RealField + Float,
{
    pub distance: Scalar,
    pub contact_a: Vector3x<Scalar>,
    pub contact_b: Vector3x<Scalar>,
    pub a_normal_b: Vector3x<Scalar>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ContactCase {
    None,
    SphereSphere,
    SphereCapsule,
    SphereBox,
    CapsuleSphere,
    CapsuleCapsule,
    CapsuleBox,
    BoxSphere,
    BoxCapsule,
    BoxBox,
}

pub fn composite_object_distance<Scalar>(
    object_a: &CompositeObject<Scalar>,
    object_b: &CompositeObject<Scalar>,
    options: &QueryOptions,
) -> CompositeObjectDistanceResult<Scalar>
where
    Scalar: RealField + Float,
{
    let mut min_distance = Scalar::infinity();
    let mut min_contact_case = ContactCase::None;
    let mut min_sphere_a: Option<Sphere<Scalar>> = None;
    let mut min_sphere_b: Option<Sphere<Scalar>> = None;
    let mut min_capsule_a: Option<Capsule<Scalar>> = None;
    let mut min_capsule_b: Option<Capsule<Scalar>> = None;
    let mut min_box_a: Option<Box<Scalar>> = None;
    let mut min_box_b: Option<Box<Scalar>> = None;
    let mut min_param_a = Scalar::zero();
    let mut min_param_b = Scalar::zero();
    let mut min_point_a = Vector3x::zeros();
    let mut min_point_b = Vector3x::zeros();
    let compute_contact_points = options.computes_contact_points();

    for sphere_a in &object_a.spheres {
        for sphere_b in &object_b.spheres {
            let ra_plus_rb = sphere_a.radius + sphere_b.radius;
            let center_distance_result =
                distance_squared_point_point(&sphere_a.as_point(), &sphere_b.as_point());
            let distance = scalar_sqrt(center_distance_result.distance_squared) - ra_plus_rb;
            if options.is_collision_free_query() && distance <= Scalar::zero() {
                return distance_only_result(distance);
            }
            if distance < min_distance {
                min_distance = distance;
                if compute_contact_points {
                    min_sphere_a = Some(*sphere_a);
                    min_sphere_b = Some(*sphere_b);
                    min_contact_case = ContactCase::SphereSphere;
                }
            }
        }
    }

    for sphere_a in &object_a.spheres {
        for capsule_b in &object_b.capsules {
            let ra_plus_rb = capsule_b.radius + sphere_a.radius;
            let center_distance_result =
                distance_squared_point_segment(&sphere_a.as_point(), &capsule_b.as_segment());
            let distance = scalar_sqrt(center_distance_result.distance_squared) - ra_plus_rb;
            if options.is_collision_free_query() && distance <= Scalar::zero() {
                return distance_only_result(distance);
            }
            if distance < min_distance {
                min_distance = distance;
                if compute_contact_points {
                    min_param_b = center_distance_result.segment_parameter;
                    min_sphere_a = Some(*sphere_a);
                    min_capsule_b = Some(*capsule_b);
                    min_contact_case = ContactCase::SphereCapsule;
                }
            }
        }
    }

    for sphere_b in &object_b.spheres {
        for capsule_a in &object_a.capsules {
            let ra_plus_rb = capsule_a.radius + sphere_b.radius;
            let center_distance_result =
                distance_squared_point_segment(&sphere_b.as_point(), &capsule_a.as_segment());
            let distance = scalar_sqrt(center_distance_result.distance_squared) - ra_plus_rb;
            if options.is_collision_free_query() && distance <= Scalar::zero() {
                return distance_only_result(distance);
            }
            if distance < min_distance {
                min_distance = distance;
                if compute_contact_points {
                    min_param_a = center_distance_result.segment_parameter;
                    min_capsule_a = Some(*capsule_a);
                    min_sphere_b = Some(*sphere_b);
                    min_contact_case = ContactCase::CapsuleSphere;
                }
            }
        }
    }

    for capsule_a in &object_a.capsules {
        for capsule_b in &object_b.capsules {
            let ra_plus_rb = capsule_a.radius + capsule_b.radius;
            let center_distance_result =
                distance_squared_segment_segment(&capsule_a.as_segment(), &capsule_b.as_segment());
            let distance = scalar_sqrt(center_distance_result.distance_squared) - ra_plus_rb;
            if options.is_collision_free_query() && distance <= Scalar::zero() {
                return distance_only_result(distance);
            }
            if distance < min_distance {
                min_distance = distance;
                if compute_contact_points {
                    min_param_a = center_distance_result.segment_a_parameter;
                    min_param_b = center_distance_result.segment_b_parameter;
                    min_capsule_a = Some(*capsule_a);
                    min_capsule_b = Some(*capsule_b);
                    min_contact_case = ContactCase::CapsuleCapsule;
                }
            }
        }
    }

    for box_a in &object_a.boxes {
        for sphere_b in &object_b.spheres {
            let center_distance_result = distance_squared_point_box(&sphere_b.as_point(), box_a);
            let distance = scalar_sqrt(center_distance_result.distance_squared) - sphere_b.radius;
            if options.is_collision_free_query() && distance <= Scalar::zero() {
                return distance_only_result(distance);
            }
            if distance < min_distance {
                min_distance = distance;
                if compute_contact_points {
                    min_sphere_b = Some(*sphere_b);
                    min_box_a = Some(*box_a);
                    min_point_a = center_distance_result.point_on_box;
                    min_contact_case = ContactCase::BoxSphere;
                }
            }
        }

        for capsule_b in &object_b.capsules {
            let center_distance_result =
                distance_squared_segment_box(&capsule_b.as_segment(), box_a);
            let distance = scalar_sqrt(center_distance_result.distance_squared) - capsule_b.radius;
            if options.is_collision_free_query() && distance <= Scalar::zero() {
                return distance_only_result(distance);
            }
            if distance < min_distance {
                min_distance = distance;
                if compute_contact_points {
                    min_capsule_b = Some(*capsule_b);
                    min_box_a = Some(*box_a);
                    min_point_a = center_distance_result.point_on_box;
                    min_param_b = center_distance_result.segment_parameter;
                    min_contact_case = ContactCase::BoxCapsule;
                }
            }
        }

        for box_b in &object_b.boxes {
            let object_distance_result = distance_squared_box_box(box_a, box_b);
            let distance = scalar_sqrt(object_distance_result.distance_squared);
            if options.is_collision_free_query() && distance <= Scalar::zero() {
                return distance_only_result(distance);
            }
            if distance < min_distance {
                min_distance = distance;
                if compute_contact_points {
                    min_box_a = Some(*box_a);
                    min_box_b = Some(*box_b);
                    min_point_a = object_distance_result.point_on_object_a;
                    min_point_b = object_distance_result.point_on_object_b;
                    min_contact_case = ContactCase::BoxBox;
                }
            }
        }
    }

    for box_b in &object_b.boxes {
        for sphere_a in &object_a.spheres {
            let center_distance_result = distance_squared_point_box(&sphere_a.as_point(), box_b);
            let distance = scalar_sqrt(center_distance_result.distance_squared) - sphere_a.radius;
            if options.is_collision_free_query() && distance <= Scalar::zero() {
                return distance_only_result(distance);
            }
            if distance < min_distance {
                min_distance = distance;
                if compute_contact_points {
                    min_sphere_a = Some(*sphere_a);
                    min_box_b = Some(*box_b);
                    min_point_b = center_distance_result.point_on_box;
                    min_contact_case = ContactCase::SphereBox;
                }
            }
        }

        for capsule_a in &object_a.capsules {
            let center_distance_result =
                distance_squared_segment_box(&capsule_a.as_segment(), box_b);
            let distance = scalar_sqrt(center_distance_result.distance_squared) - capsule_a.radius;
            if options.is_collision_free_query() && distance <= Scalar::zero() {
                return distance_only_result(distance);
            }
            if distance < min_distance {
                min_distance = distance;
                if compute_contact_points {
                    min_capsule_a = Some(*capsule_a);
                    min_box_b = Some(*box_b);
                    min_point_b = center_distance_result.point_on_box;
                    min_param_a = center_distance_result.segment_parameter;
                    min_contact_case = ContactCase::CapsuleBox;
                }
            }
        }
    }

    if !compute_contact_points {
        return distance_only_result(min_distance);
    }

    match min_contact_case {
        ContactCase::None => distance_only_result(min_distance),
        ContactCase::SphereSphere => {
            let sphere_a = min_sphere_a.unwrap();
            let sphere_b = min_sphere_b.unwrap();
            let a_normal_b = normalize_or_zero(sphere_b.center - sphere_a.center);
            CompositeObjectDistanceResult {
                distance: min_distance,
                contact_a: sphere_a.center + a_normal_b * sphere_a.radius,
                contact_b: sphere_b.center - a_normal_b * sphere_b.radius,
                a_normal_b,
            }
        }
        ContactCase::SphereCapsule => {
            let sphere_a = min_sphere_a.unwrap();
            let capsule_b = min_capsule_b.unwrap();
            let contact_b = capsule_b.center + capsule_b.direction * min_param_b;
            let a_normal_b = normalize_or_zero(contact_b - sphere_a.center);
            CompositeObjectDistanceResult {
                distance: min_distance,
                contact_a: sphere_a.center + a_normal_b * sphere_a.radius,
                contact_b: contact_b - a_normal_b * capsule_b.radius,
                a_normal_b,
            }
        }
        ContactCase::SphereBox => {
            let sphere_a = min_sphere_a.unwrap();
            let box_b = min_box_b.unwrap();
            let contact_b = box_local_to_world(&box_b, min_point_b);
            let a_normal_b = normalize_and_maybe_log(contact_b - sphere_a.center);
            CompositeObjectDistanceResult {
                distance: min_distance,
                contact_a: sphere_a.center + a_normal_b * sphere_a.radius,
                contact_b,
                a_normal_b,
            }
        }
        ContactCase::CapsuleSphere => {
            let capsule_a = min_capsule_a.unwrap();
            let sphere_b = min_sphere_b.unwrap();
            let contact_a = capsule_a.center + capsule_a.direction * min_param_a;
            let a_normal_b = normalize_or_zero(sphere_b.center - contact_a);
            CompositeObjectDistanceResult {
                distance: min_distance,
                contact_a: contact_a + a_normal_b * capsule_a.radius,
                contact_b: sphere_b.center - a_normal_b * sphere_b.radius,
                a_normal_b,
            }
        }
        ContactCase::CapsuleCapsule => {
            let capsule_a = min_capsule_a.unwrap();
            let capsule_b = min_capsule_b.unwrap();
            let contact_a = capsule_a.center + capsule_a.direction * min_param_a;
            let contact_b = capsule_b.center + capsule_b.direction * min_param_b;
            let a_normal_b = normalize_or_zero(contact_b - contact_a);
            CompositeObjectDistanceResult {
                distance: min_distance,
                contact_a: contact_a + a_normal_b * capsule_a.radius,
                contact_b: contact_b - a_normal_b * capsule_b.radius,
                a_normal_b,
            }
        }
        ContactCase::CapsuleBox => {
            let capsule_a = min_capsule_a.unwrap();
            let box_b = min_box_b.unwrap();
            let contact_a = capsule_a.center + capsule_a.direction * min_param_a;
            let contact_b = box_local_to_world(&box_b, min_point_b);
            let a_normal_b = normalize_or_zero(contact_b - contact_a);
            CompositeObjectDistanceResult {
                distance: min_distance,
                contact_a: contact_a + a_normal_b * capsule_a.radius,
                contact_b,
                a_normal_b,
            }
        }
        ContactCase::BoxSphere => {
            let box_a = min_box_a.unwrap();
            let sphere_b = min_sphere_b.unwrap();
            let contact_a = box_local_to_world(&box_a, min_point_a);
            let a_normal_b = normalize_and_maybe_log(sphere_b.center - contact_a);
            CompositeObjectDistanceResult {
                distance: min_distance,
                contact_a,
                contact_b: sphere_b.center - a_normal_b * sphere_b.radius,
                a_normal_b,
            }
        }
        ContactCase::BoxCapsule => {
            let box_a = min_box_a.unwrap();
            let capsule_b = min_capsule_b.unwrap();
            let contact_a = box_local_to_world(&box_a, min_point_a);
            let contact_b = capsule_b.center + capsule_b.direction * min_param_b;
            let a_normal_b = normalize_or_zero(contact_b - contact_a);
            CompositeObjectDistanceResult {
                distance: min_distance,
                contact_a,
                contact_b: contact_b - a_normal_b * capsule_b.radius,
                a_normal_b,
            }
        }
        ContactCase::BoxBox => {
            let a_normal_b = normalize_or_zero(min_point_b - min_point_a);
            CompositeObjectDistanceResult {
                distance: min_distance,
                contact_a: min_point_a,
                contact_b: min_point_b,
                a_normal_b,
            }
        }
    }
}
