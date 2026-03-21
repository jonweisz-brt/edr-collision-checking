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
