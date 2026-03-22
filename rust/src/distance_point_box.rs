use nalgebra::RealField;
use num_traits::Float;

use crate::cc_check;
use crate::debug_options::DebugOptions;
use crate::eigenmath::{saturate, Matrix3x, Vector3x};
use crate::geometry::{Box, Point};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointBoxResult<Scalar>
where
    Scalar: RealField + Float,
{
    pub distance_squared: Scalar,
    pub point_on_box: Vector3x<Scalar>,
}

#[inline]
pub fn point_box_distance_squared<Scalar>(
    point_box: &Vector3x<Scalar>,
    box_half_lengths: &Vector3x<Scalar>,
) -> PointBoxResult<Scalar>
where
    Scalar: RealField + Float,
{
    let point_box_proj = Vector3x::new(
        saturate(point_box[0], box_half_lengths[0]),
        saturate(point_box[1], box_half_lengths[1]),
        saturate(point_box[2], box_half_lengths[2]),
    );
    PointBoxResult {
        distance_squared: (point_box - point_box_proj).norm_squared(),
        point_on_box: point_box_proj,
    }
}

#[inline]
pub fn distance_squared<Scalar>(
    point: &Point<Scalar>,
    oriented_box: &Box<Scalar>,
) -> PointBoxResult<Scalar>
where
    Scalar: RealField + Float,
{
    distance_squared_with_debug(point, oriented_box, DebugOptions::NONE)
}

#[inline]
pub fn distance_squared_with_debug<Scalar>(
    point: &Point<Scalar>,
    oriented_box: &Box<Scalar>,
    debug_options: DebugOptions,
) -> PointBoxResult<Scalar>
where
    Scalar: RealField + Float,
{
    if debug_options.contains(DebugOptions::PERFORM_EXPENSIVE_INPUT_CHECKS) {
        cc_check!(
            oriented_box
                .half_lengths
                .iter()
                .all(|value| *value >= Scalar::zero()),
            "box.half_lengths must be positive."
        );
        cc_check!(
            (oriented_box.box_rotation_world * oriented_box.box_rotation_world.transpose()
                - Matrix3x::identity())
            .norm()
                < Scalar::epsilon() * Scalar::from(10.0).unwrap(),
            "box.box_rotation_world must be a valid rotation matrix."
        );
    }

    let point_box = oriented_box.box_rotation_world * (point.center - oriented_box.center);
    point_box_distance_squared(&point_box, &oriented_box.half_lengths)
}
