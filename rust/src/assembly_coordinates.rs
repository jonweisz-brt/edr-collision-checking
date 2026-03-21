use crate::{cc_check_eq, Quaternionx, Vector, Vector3x};

pub const ASSEMBLY_COORDINATE_SCALARS_PER_POSE: usize = 7;

#[derive(Clone, Copy, Debug)]
pub struct AssemblyCoordinateView<'a, Scalar> {
    data: &'a [Scalar],
}

impl<'a, Scalar> AssemblyCoordinateView<'a, Scalar>
where
    Scalar: Copy,
{
    pub fn odom_quaternion_root(&self) -> Quaternionx<Scalar> {
        Quaternionx::new(self.data[0], self.data[1], self.data[2], self.data[3])
    }

    pub fn odom_translation_root(&self) -> Vector3x<Scalar> {
        Vector3x::new(self.data[4], self.data[5], self.data[6])
    }

    pub fn joint_positions(&self) -> &[Scalar] {
        &self.data[ASSEMBLY_COORDINATE_SCALARS_PER_POSE..]
    }
}

#[derive(Debug)]
pub struct AssemblyCoordinateViewMut<'a, Scalar> {
    data: &'a mut [Scalar],
}

impl<'a, Scalar> AssemblyCoordinateViewMut<'a, Scalar>
where
    Scalar: Copy,
{
    pub fn odom_quaternion_root(&self) -> Quaternionx<Scalar> {
        Quaternionx::new(self.data[0], self.data[1], self.data[2], self.data[3])
    }

    pub fn set_odom_quaternion_root(&mut self, quaternion: Quaternionx<Scalar>) {
        self.data[0] = quaternion.coords[3];
        self.data[1] = quaternion.coords[0];
        self.data[2] = quaternion.coords[1];
        self.data[3] = quaternion.coords[2];
    }

    pub fn odom_translation_root(&self) -> Vector3x<Scalar> {
        Vector3x::new(self.data[4], self.data[5], self.data[6])
    }

    pub fn set_odom_translation_root(&mut self, translation: Vector3x<Scalar>) {
        self.data[4] = translation[0];
        self.data[5] = translation[1];
        self.data[6] = translation[2];
    }

    pub fn joint_positions(&self) -> &[Scalar] {
        &self.data[ASSEMBLY_COORDINATE_SCALARS_PER_POSE..]
    }

    pub fn joint_positions_mut(&mut self) -> &mut [Scalar] {
        &mut self.data[ASSEMBLY_COORDINATE_SCALARS_PER_POSE..]
    }

    pub fn set_joint_positions_from_slice(&mut self, joint_positions: &[Scalar]) {
        cc_check_eq!(
            joint_positions.len(),
            self.joint_positions().len(),
            "joint position count mismatch"
        );
        self.joint_positions_mut().copy_from_slice(joint_positions);
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct AssemblyCoordinates<Scalar> {
    coordinates: Vector<Scalar>,
    joint_count: usize,
}

impl<Scalar> AssemblyCoordinates<Scalar>
where
    Scalar: nalgebra::RealField + num_traits::Float + Default,
{
    pub fn new() -> Self {
        Self::with_joint_count(0)
    }

    pub fn with_joint_count(joint_count: usize) -> Self {
        let mut coordinates = Self::default();
        coordinates.resize(joint_count);
        coordinates
    }

    pub fn resize(&mut self, joint_count: usize) {
        self.joint_count = joint_count;
        self.coordinates
            .resize(joint_count + ASSEMBLY_COORDINATE_SCALARS_PER_POSE);
        for value in self.coordinates.as_mut_slice() {
            *value = Scalar::zero();
        }
        self.view_mut().set_odom_quaternion_root(Quaternionx::new(
            Scalar::one(),
            Scalar::zero(),
            Scalar::zero(),
            Scalar::zero(),
        ));
    }

    pub fn joint_count(&self) -> usize {
        self.joint_count
    }

    pub fn as_slice(&self) -> &[Scalar] {
        self.coordinates.as_slice()
    }

    pub fn as_mut_slice(&mut self) -> &mut [Scalar] {
        self.coordinates.as_mut_slice()
    }

    pub fn view(&self) -> AssemblyCoordinateView<'_, Scalar> {
        AssemblyCoordinateView {
            data: self.as_slice(),
        }
    }

    pub fn view_mut(&mut self) -> AssemblyCoordinateViewMut<'_, Scalar> {
        AssemblyCoordinateViewMut {
            data: self.as_mut_slice(),
        }
    }
}
