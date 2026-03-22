use nalgebra::RealField;
use num_traits::Float;

use crate::cc_check_ge;
use crate::cc_check_lt;
use crate::debug_options::DebugOptions;
use crate::eigenmath::saturate;
use crate::geometry::{Point, Segment};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointSegmentResult<Scalar>
where
    Scalar: RealField + Float,
{
    pub distance_squared: Scalar,
    pub segment_parameter: Scalar,
}

#[inline]
pub fn distance_squared<Scalar>(
    point: &Point<Scalar>,
    segment: &Segment<Scalar>,
) -> PointSegmentResult<Scalar>
where
    Scalar: RealField + Float,
{
    distance_squared_with_debug(point, segment, DebugOptions::NONE)
}

#[inline]
pub fn distance_squared_with_debug<Scalar>(
    point: &Point<Scalar>,
    segment: &Segment<Scalar>,
    debug_options: DebugOptions,
) -> PointSegmentResult<Scalar>
where
    Scalar: RealField + Float,
{
    if debug_options.contains(DebugOptions::PERFORM_EXPENSIVE_INPUT_CHECKS) {
        cc_check_lt!(
            <Scalar as Float>::abs(segment.direction.norm_squared() - Scalar::one()),
            Scalar::epsilon() * Scalar::from(10.0).unwrap(),
            "segment.direction.squaredNorm() must be close to 1"
        );
        cc_check_ge!(
            segment.half_length,
            Scalar::zero(),
            "segment.half_length must be non-negative"
        );
    }

    let mid_distance = point.center - segment.center;
    let projection = mid_distance.dot(&segment.direction);
    let u = saturate(projection, segment.half_length);
    PointSegmentResult {
        distance_squared: (mid_distance - segment.direction * u).norm_squared(),
        segment_parameter: u,
    }
}
