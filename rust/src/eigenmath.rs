use core::ops::{Mul, Neg};

use nalgebra::{Matrix3, Quaternion, Rotation3, UnitQuaternion, Vector2, Vector3, Vector4};
use num_traits::{Float, FromPrimitive};

pub type Vector2x<Scalar> = Vector2<Scalar>;
pub type Vector3x<Scalar> = Vector3<Scalar>;
pub type Vector4x<Scalar> = Vector4<Scalar>;
pub type Matrix3x<Scalar> = Matrix3<Scalar>;
pub type Quaternionx<Scalar> = Quaternion<Scalar>;

#[derive(Clone, Copy, Debug)]
pub struct Pose3<Scalar>
where
    Scalar: nalgebra::RealField + Float,
{
    pub translation: Vector3x<Scalar>,
    pub quaternion: Quaternionx<Scalar>,
}

impl<Scalar> Default for Pose3<Scalar>
where
    Scalar: nalgebra::RealField + Float,
{
    fn default() -> Self {
        Self::identity()
    }
}

impl<Scalar> Pose3<Scalar>
where
    Scalar: nalgebra::RealField + Float,
{
    pub fn identity() -> Self {
        Self {
            translation: Vector3x::zeros(),
            quaternion: Quaternionx::new(
                Scalar::one(),
                Scalar::zero(),
                Scalar::zero(),
                Scalar::zero(),
            ),
        }
    }

    pub fn from_parts(translation: Vector3x<Scalar>, quaternion: Quaternionx<Scalar>) -> Self {
        let mut pose = Self {
            translation,
            quaternion,
        };
        pose.normalize_quaternion();
        pose
    }

    pub fn normalize_quaternion(&mut self) {
        let norm = self.quaternion.norm();
        if norm > Scalar::zero() {
            self.quaternion /= norm;
        } else {
            self.quaternion = Self::identity().quaternion;
        }
    }

    pub fn rotation_matrix(&self) -> Matrix3x<Scalar> {
        UnitQuaternion::new_normalize(self.quaternion)
            .to_rotation_matrix()
            .into_inner()
    }

    pub fn transform_point(&self, point: Vector3x<Scalar>) -> Vector3x<Scalar> {
        self.rotation_matrix() * point + self.translation
    }

    pub fn cast<Other>(&self) -> Pose3<Other>
    where
        Other: nalgebra::RealField + Float + FromPrimitive,
    {
        let convert = |value: Scalar| {
            Other::from_f64(value.to_f64().expect("failed to cast scalar to f64"))
                .expect("failed to cast scalar from f64")
        };
        let vector = self.quaternion.vector();
        Pose3 {
            translation: self.translation.map(convert),
            quaternion: Quaternionx::new(
                convert(self.quaternion.scalar()),
                convert(vector[0]),
                convert(vector[1]),
                convert(vector[2]),
            ),
        }
    }
}

impl<Scalar> PartialEq for Pose3<Scalar>
where
    Scalar: nalgebra::RealField + Float,
{
    fn eq(&self, other: &Self) -> bool {
        self.translation == other.translation && self.quaternion == other.quaternion
    }
}

impl<Scalar> Mul for Pose3<Scalar>
where
    Scalar: nalgebra::RealField + Float,
{
    type Output = Self;

    fn mul(self, rhs: Self) -> Self::Output {
        let lhs_rotation = UnitQuaternion::new_normalize(self.quaternion);
        let rhs_rotation = UnitQuaternion::new_normalize(rhs.quaternion);
        Self {
            translation: self.translation + lhs_rotation.transform_vector(&rhs.translation),
            quaternion: (lhs_rotation * rhs_rotation).into_inner(),
        }
    }
}

pub fn rotation_from_rpy<Scalar>(roll: Scalar, pitch: Scalar, yaw: Scalar) -> Matrix3x<Scalar>
where
    Scalar: nalgebra::RealField + Float,
{
    Rotation3::from_euler_angles(roll, pitch, yaw).into_inner()
}

pub fn saturate<T>(value: T, min_max: T) -> T
where
    T: Copy + PartialOrd + Neg<Output = T>,
{
    if value < -min_max {
        -min_max
    } else if value > min_max {
        min_max
    } else {
        value
    }
}

pub(crate) fn golden_section_search_minimize<Functor, Scalar>(
    mut left: Scalar,
    mut right: Scalar,
    mut f: Functor,
    mut x_tolerance: Scalar,
) -> (Scalar, Scalar)
where
    Functor: FnMut(Scalar) -> Scalar,
    Scalar: nalgebra::RealField + Float,
{
    let golden_ratio = Scalar::from(1.618_033_988).unwrap();

    if right < left {
        let tmp = left;
        left = right;
        right = tmp;
    }

    let mut mid_left = (right + golden_ratio * left) / (Scalar::one() + golden_ratio);
    let mut mid_right = (left + golden_ratio * right) / (Scalar::one() + golden_ratio);

    let mut mid_left_f = f(mid_left);
    let mut mid_right_f = f(mid_right);

    x_tolerance = <Scalar as Float>::abs(x_tolerance);
    while <Scalar as Float>::abs(right - left) >= x_tolerance {
        if mid_right_f < mid_left_f {
            left = mid_left;
            mid_left = mid_right;
            mid_left_f = mid_right_f;
            mid_right = (left + golden_ratio * right) / (Scalar::one() + golden_ratio);
            mid_right_f = f(mid_right);
        } else {
            right = mid_right;
            mid_right = mid_left;
            mid_right_f = mid_left_f;
            mid_left = (right + golden_ratio * left) / (Scalar::one() + golden_ratio);
            mid_left_f = f(mid_left);
        }
    }

    (
        (mid_right + mid_left) * Scalar::from(0.5).unwrap(),
        (mid_left_f + mid_right_f) * Scalar::from(0.5).unwrap(),
    )
}

/// Returns a threshold below which a floating-point norm is considered
/// effectively zero.  Mirrors Eigen's `dummy_precision`: ~1e-5 for f32,
/// ~1e-12 for f64.
#[inline]
pub(crate) fn dummy_precision<Scalar>() -> Scalar
where
    Scalar: nalgebra::RealField + Float,
{
    if Scalar::epsilon() > Scalar::from(1e-8).unwrap() {
        Scalar::from(1e-5).unwrap()
    } else {
        Scalar::from(1e-12).unwrap()
    }
}

#[inline]
pub(crate) fn scalar_abs<Scalar>(value: Scalar) -> Scalar
where
    Scalar: nalgebra::RealField + Copy,
{
    value.abs()
}

#[inline]
pub(crate) fn scalar_min<Scalar>(lhs: Scalar, rhs: Scalar) -> Scalar
where
    Scalar: nalgebra::RealField + Copy,
{
    lhs.min(rhs)
}

#[inline]
pub(crate) fn scalar_max<Scalar>(lhs: Scalar, rhs: Scalar) -> Scalar
where
    Scalar: nalgebra::RealField + Copy,
{
    lhs.max(rhs)
}

#[inline]
pub(crate) fn scalar_max_value<Scalar>() -> Scalar
where
    Scalar: nalgebra::RealField + Copy,
{
    Scalar::max_value().unwrap()
}

/// Normalizes `v` if its norm exceeds [`dummy_precision`]; otherwise returns
/// the zero vector.  This avoids producing garbage unit vectors from
/// near-degenerate inputs.
#[inline]
pub(crate) fn normalize_or_zero<Scalar>(v: Vector3x<Scalar>) -> Vector3x<Scalar>
where
    Scalar: nalgebra::RealField + Float,
{
    let norm = v.norm();
    if norm < dummy_precision::<Scalar>() {
        Vector3x::zeros()
    } else {
        v / norm
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Helper: run `normalize_or_zero` tests for a concrete scalar type.
    fn test_normalize_or_zero_for_type<S: nalgebra::RealField + Float + std::fmt::Debug>() {
        let eps = dummy_precision::<S>();

        // 1. A vector well above dummy_precision normalises to unit length.
        let v = Vector3x::new(S::from(3.0).unwrap(), S::from(4.0).unwrap(), S::zero());
        let n = normalize_or_zero(v);
        let expected = Vector3x::new(S::from(0.6).unwrap(), S::from(0.8).unwrap(), S::zero());
        for i in 0..3 {
            assert!(
                Float::abs(n[i] - expected[i]) < S::from(1e-6).unwrap(),
                "axis {i}: got {:?}, expected {:?}",
                n[i],
                expected[i]
            );
        }
        // Verify unit length.
        assert!(Float::abs(n.norm() - S::one()) < S::from(1e-6).unwrap());

        // 2. A near-zero vector (norm below dummy_precision but not exactly zero)
        //    must return the zero vector.
        let tiny = eps * S::from(0.1).unwrap(); // well below threshold
        let v_tiny = Vector3x::new(tiny, S::zero(), S::zero());
        assert!(
            v_tiny.norm() > S::zero(),
            "sanity: vector is not exactly zero"
        );
        let n_tiny = normalize_or_zero(v_tiny);
        assert_eq!(
            n_tiny,
            Vector3x::zeros(),
            "near-zero vector should map to zero"
        );

        // 3. The exact zero vector must return zero.
        let v_zero: Vector3x<S> = Vector3x::zeros();
        let n_zero = normalize_or_zero(v_zero);
        assert_eq!(n_zero, Vector3x::zeros(), "zero vector should map to zero");
    }

    #[test]
    fn normalize_or_zero_f32() {
        test_normalize_or_zero_for_type::<f32>();
    }

    #[test]
    fn normalize_or_zero_f64() {
        test_normalize_or_zero_for_type::<f64>();
    }

    #[test]
    fn golden_section_search_minimize_finds_quadratic_minimum_and_swaps_bounds() {
        let (best_x, best_f) =
            golden_section_search_minimize(5.0_f64, -1.0_f64, |x| (x - 2.0).powi(2) + 1.0, 1e-9);
        assert!((best_x - 2.0).abs() < 1e-6, "best_x={best_x}");
        assert!((best_f - 1.0).abs() < 1e-6, "best_f={best_f}");
    }
}
