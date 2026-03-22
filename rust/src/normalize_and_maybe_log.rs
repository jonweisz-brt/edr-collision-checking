use nalgebra::RealField;
use num_traits::Float;

use crate::eigenmath::{dummy_precision, Vector3x};

pub fn normalize_and_maybe_log<Scalar>(input: Vector3x<Scalar>) -> Vector3x<Scalar>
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
