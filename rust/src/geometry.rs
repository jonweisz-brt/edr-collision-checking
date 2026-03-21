use nalgebra::RealField;
use num_traits::Float;

use crate::eigenmath::{Matrix3x, Vector3x};

fn scalar_max_value<Scalar>() -> Scalar
where
    Scalar: RealField + Float,
{
    <Scalar as Float>::max_value()
}

fn scalar_abs<Scalar>(value: Scalar) -> Scalar
where
    Scalar: RealField + Float,
{
    <Scalar as Float>::abs(value)
}

fn scalar_min<Scalar>(lhs: Scalar, rhs: Scalar) -> Scalar
where
    Scalar: RealField + Float,
{
    <Scalar as Float>::min(lhs, rhs)
}

fn scalar_max<Scalar>(lhs: Scalar, rhs: Scalar) -> Scalar
where
    Scalar: RealField + Float,
{
    <Scalar as Float>::max(lhs, rhs)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point<Scalar>
where
    Scalar: RealField + Float,
{
    pub center: Vector3x<Scalar>,
}

impl<Scalar> Default for Point<Scalar>
where
    Scalar: RealField + Float,
{
    fn default() -> Self {
        Self {
            center: Vector3x::zeros(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sphere<Scalar>
where
    Scalar: RealField + Float,
{
    pub center: Vector3x<Scalar>,
    pub radius: Scalar,
}

impl<Scalar> Default for Sphere<Scalar>
where
    Scalar: RealField + Float,
{
    fn default() -> Self {
        Self {
            center: Vector3x::zeros(),
            radius: Scalar::zero(),
        }
    }
}

impl<Scalar> Sphere<Scalar>
where
    Scalar: RealField + Float,
{
    pub fn as_point(&self) -> Point<Scalar> {
        Point {
            center: self.center,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Segment<Scalar>
where
    Scalar: RealField + Float,
{
    pub center: Vector3x<Scalar>,
    pub direction: Vector3x<Scalar>,
    pub half_length: Scalar,
}

impl<Scalar> Default for Segment<Scalar>
where
    Scalar: RealField + Float,
{
    fn default() -> Self {
        Self {
            center: Vector3x::zeros(),
            direction: Vector3x::zeros(),
            half_length: Scalar::zero(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Capsule<Scalar>
where
    Scalar: RealField + Float,
{
    pub center: Vector3x<Scalar>,
    pub direction: Vector3x<Scalar>,
    pub half_length: Scalar,
    pub radius: Scalar,
}

impl<Scalar> Default for Capsule<Scalar>
where
    Scalar: RealField + Float,
{
    fn default() -> Self {
        Self {
            center: Vector3x::zeros(),
            direction: Vector3x::zeros(),
            half_length: Scalar::zero(),
            radius: Scalar::zero(),
        }
    }
}

impl<Scalar> Capsule<Scalar>
where
    Scalar: RealField + Float,
{
    pub fn as_segment(&self) -> Segment<Scalar> {
        Segment {
            center: self.center,
            direction: self.direction,
            half_length: self.half_length,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AlignedBox<Scalar>
where
    Scalar: RealField + Float,
{
    pub low: Vector3x<Scalar>,
    pub high: Vector3x<Scalar>,
}

impl<Scalar> Default for AlignedBox<Scalar>
where
    Scalar: RealField + Float,
{
    fn default() -> Self {
        Self {
            low: Vector3x::repeat(scalar_max_value()),
            high: Vector3x::repeat(-scalar_max_value::<Scalar>()),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Box<Scalar>
where
    Scalar: RealField + Float,
{
    pub center: Vector3x<Scalar>,
    pub box_rotation_world: Matrix3x<Scalar>,
    pub half_lengths: Vector3x<Scalar>,
}

impl<Scalar> Default for Box<Scalar>
where
    Scalar: RealField + Float,
{
    fn default() -> Self {
        Self {
            center: Vector3x::zeros(),
            box_rotation_world: Matrix3x::identity(),
            half_lengths: Vector3x::zeros(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoxFace<Scalar>
where
    Scalar: RealField + Float,
{
    pub index: usize,
    pub offset: Scalar,
}

impl<Scalar> BoxFace<Scalar>
where
    Scalar: RealField + Float,
{
    pub const U_INDICES: [usize; 3] = [1, 2, 0];
    pub const V_INDICES: [usize; 3] = [2, 0, 1];
    pub const W_INDICES: [usize; 3] = [0, 1, 2];
}

pub fn do_overlap_aligned_box<Scalar>(a: &AlignedBox<Scalar>, b: &AlignedBox<Scalar>) -> bool
where
    Scalar: RealField + Float,
{
    !(a.high[0] < b.low[0]
        || a.low[0] > b.high[0]
        || a.high[1] < b.low[1]
        || a.low[1] > b.high[1]
        || a.high[2] < b.low[2]
        || a.low[2] > b.high[2])
}

pub fn do_overlap_aligned_box_sphere<Scalar>(
    aligned_box: &AlignedBox<Scalar>,
    sphere: &Sphere<Scalar>,
) -> bool
where
    Scalar: RealField + Float,
{
    !(aligned_box.high[0] < sphere.center[0] - sphere.radius
        || aligned_box.low[0] > sphere.center[0] + sphere.radius
        || aligned_box.high[1] < sphere.center[1] - sphere.radius
        || aligned_box.low[1] > sphere.center[1] + sphere.radius
        || aligned_box.high[2] < sphere.center[2] - sphere.radius
        || aligned_box.low[2] > sphere.center[2] + sphere.radius)
}

pub fn is_inside<Scalar>(aligned_box: &AlignedBox<Scalar>, point: &Vector3x<Scalar>) -> bool
where
    Scalar: RealField + Float,
{
    !(aligned_box.high[0] < point[0]
        || aligned_box.low[0] > point[0]
        || aligned_box.high[1] < point[1]
        || aligned_box.low[1] > point[1]
        || aligned_box.high[2] < point[2]
        || aligned_box.low[2] > point[2])
}

pub fn set_empty_size<Scalar>(aligned_box: &mut AlignedBox<Scalar>)
where
    Scalar: RealField + Float,
{
    aligned_box.low.fill(scalar_max_value());
    aligned_box.high.fill(-scalar_max_value::<Scalar>());
}

pub fn grow_aligned_box_around_aligned_box<Scalar>(
    other: &AlignedBox<Scalar>,
    aligned_box: &mut AlignedBox<Scalar>,
) where
    Scalar: RealField + Float,
{
    aligned_box.low = aligned_box
        .low
        .zip_map(&other.low, |lhs, rhs| scalar_min(lhs, rhs));
    aligned_box.high = aligned_box
        .high
        .zip_map(&other.high, |lhs, rhs| scalar_max(lhs, rhs));
}

pub fn grow_aligned_box_around_sphere<Scalar>(
    sphere: &Sphere<Scalar>,
    aligned_box: &mut AlignedBox<Scalar>,
) where
    Scalar: RealField + Float,
{
    let offset = Vector3x::repeat(sphere.radius);
    aligned_box.low = aligned_box
        .low
        .zip_map(&(sphere.center - offset), |lhs, rhs| scalar_min(lhs, rhs));
    aligned_box.high = aligned_box
        .high
        .zip_map(&(sphere.center + offset), |lhs, rhs| scalar_max(lhs, rhs));
}

pub fn grow_aligned_box_around_capsule<Scalar>(
    capsule: &Capsule<Scalar>,
    aligned_box: &mut AlignedBox<Scalar>,
) where
    Scalar: RealField + Float,
{
    let extent = capsule.direction.map(|value| scalar_abs(value)) * capsule.half_length
        + Vector3x::repeat(capsule.radius);
    aligned_box.low = aligned_box
        .low
        .zip_map(&(capsule.center - extent), |lhs, rhs| scalar_min(lhs, rhs));
    aligned_box.high = aligned_box
        .high
        .zip_map(&(capsule.center + extent), |lhs, rhs| scalar_max(lhs, rhs));
}

pub fn grow_aligned_box_around_box<Scalar>(
    oriented_box: &Box<Scalar>,
    aligned_box: &mut AlignedBox<Scalar>,
) where
    Scalar: RealField + Float,
{
    let extent = oriented_box
        .box_rotation_world
        .transpose()
        .map(|value| scalar_abs(value))
        * oriented_box.half_lengths;
    aligned_box.low = aligned_box
        .low
        .zip_map(&(oriented_box.center - extent), |lhs, rhs| {
            scalar_min(lhs, rhs)
        });
    aligned_box.high = aligned_box
        .high
        .zip_map(&(oriented_box.center + extent), |lhs, rhs| {
            scalar_max(lhs, rhs)
        });
}
