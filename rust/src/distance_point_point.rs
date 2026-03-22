use nalgebra::RealField;
use num_traits::Float;

use crate::geometry::Point;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointPointResult<Scalar>
where
    Scalar: RealField + Float,
{
    pub distance_squared: Scalar,
}

#[inline]
pub fn distance_squared<Scalar>(
    point_a: &Point<Scalar>,
    point_b: &Point<Scalar>,
) -> PointPointResult<Scalar>
where
    Scalar: RealField + Float,
{
    PointPointResult {
        distance_squared: (point_a.center - point_b.center).norm_squared(),
    }
}
