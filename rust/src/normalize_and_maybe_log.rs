use nalgebra::RealField;
use num_traits::Float;

use crate::eigenmath::Vector3x;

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
