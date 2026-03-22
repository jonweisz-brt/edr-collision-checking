use nalgebra::{Rotation3, Unit};
use num_traits::{Float, FromPrimitive};

use crate::{
    cc_check, cc_check_eq, cc_check_ge, cc_check_lt, Assembly, AssemblyCoordinateView,
    AssemblyCoordinates, JointType, Matrix3x, Pose3, Status, StatusCode, Vector, Vector3x,
    K_MAX_OBJECT_COUNT,
};

#[derive(Clone, Debug, PartialEq)]
pub struct LinkKinematics<Scalar> {
    pub assembly_parent_link_index: i32,
    pub parent_joint_dof_index: i32,
    pub parent_joint_type: JointType,
    pub parent_translation_joint: Vector3x<Scalar>,
    pub parent_rotation_joint: Matrix3x<Scalar>,
    pub parent_joint_axis: Vector3x<Scalar>,
    pub is_empty_leaf: bool,
}

impl<Scalar> Default for LinkKinematics<Scalar>
where
    Scalar: nalgebra::RealField + Float,
{
    fn default() -> Self {
        Self {
            assembly_parent_link_index: -1,
            parent_joint_dof_index: 0,
            parent_joint_type: JointType::Fixed,
            parent_translation_joint: Vector3x::zeros(),
            parent_rotation_joint: Matrix3x::identity(),
            parent_joint_axis: Vector3x::zeros(),
            is_empty_leaf: false,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyKinematics<Scalar> {
    pub links: Vector<LinkKinematics<Scalar>>,
    pub joint_count: usize,
}

impl<Scalar> Default for AssemblyKinematics<Scalar>
where
    Scalar: nalgebra::RealField + Float,
{
    fn default() -> Self {
        Self {
            links: Vector::new(),
            joint_count: 0,
        }
    }
}

impl<Scalar> AssemblyKinematics<Scalar>
where
    Scalar: nalgebra::RealField + Float + Default + FromPrimitive,
{
    pub fn create_for_assembly<S>(assembly: &Assembly, joint_order: &[S]) -> Result<Self, Status>
    where
        S: AsRef<str>,
    {
        cc_check!(assembly.is_finalized(), "Assembly must be finalized.");
        if assembly.link_count() > K_MAX_OBJECT_COUNT {
            return Err(Status::new(
                StatusCode::OutOfRange,
                crate::ErrorMessage::None,
            ));
        }

        let mut result = Self::default();
        result.links.resize(assembly.link_count());
        result.joint_count = assembly.dof_count();

        let mut assembly_index_to_joint_index = vec![0usize; joint_order.len()];
        for (joint_index_in_order, joint_name) in joint_order.iter().enumerate() {
            let joint_name = joint_name.as_ref();
            let Some(joint) = assembly.find_joint(joint_name) else {
                return Err(Status::new(
                    StatusCode::InvalidArgument,
                    crate::ErrorMessage::None,
                ));
            };
            if joint.dof_count() != 1 {
                return Err(Status::new(
                    StatusCode::InvalidArgument,
                    crate::ErrorMessage::None,
                ));
            }
            cc_check_ge!(
                joint.dof_index(0),
                0,
                "joint dof index must be non-negative"
            );
            cc_check_lt!(
                joint.dof_index(0) as usize,
                assembly_index_to_joint_index.len(),
                "joint dof index out of range"
            );
            assembly_index_to_joint_index[joint.dof_index(0) as usize] = joint_index_in_order;
        }

        cc_check_eq!(
            assembly.get_link(0).parent_joint_storage_index(),
            None,
            "Assembly link 0 is not a the root link."
        );
        result.links[0].parent_rotation_joint = Matrix3x::identity();
        result.links[0].parent_translation_joint = Vector3x::zeros();
        result.links[0].parent_joint_axis = Vector3x::zeros();

        for link_order_index in 1..assembly.link_count() {
            let link = assembly.get_link(link_order_index);
            let parent_joint_index = link
                .parent_joint_storage_index()
                .expect("non-root links must have a parent joint");
            let parent_joint = &assembly.joints[parent_joint_index];
            cc_check_lt!(
                assembly.links[parent_joint.parent_link_storage_index()].index() as usize,
                link_order_index,
                "Parent links must appear before child links."
            );
            result.links[link_order_index].assembly_parent_link_index =
                assembly.links[parent_joint.parent_link_storage_index()].index();
            if parent_joint.dof_index(0) == -1 {
                result.links[link_order_index].parent_joint_dof_index = -1;
            } else {
                result.links[link_order_index].parent_joint_dof_index =
                    assembly_index_to_joint_index[parent_joint.dof_index(0) as usize] as i32;
            }
            result.links[link_order_index].parent_joint_type = parent_joint.parameters().joint_type;
            let parent_pose_joint: Pose3<Scalar> =
                parent_joint.parameters().parent_pose_joint.cast();
            result.links[link_order_index].parent_rotation_joint =
                parent_pose_joint.rotation_matrix();
            result.links[link_order_index].parent_translation_joint = parent_pose_joint.translation;
            result.links[link_order_index].parent_joint_axis = parent_joint
                .parameters()
                .axis
                .map(|value| Scalar::from_f64(value).expect("failed to cast joint axis component"));
            if link.collision_geometry_storage_indices().is_empty()
                && link.child_joint_storage_indices().is_empty()
            {
                result.links[link_order_index].is_empty_leaf = true;
            }
        }

        Ok(result)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyPoses<Scalar> {
    pub odom_translation_link: Vector<Vector3x<Scalar>>,
    pub odom_rotation_link: Vector<Matrix3x<Scalar>>,
}

impl<Scalar> Default for AssemblyPoses<Scalar> {
    fn default() -> Self {
        Self {
            odom_translation_link: Vector::new(),
            odom_rotation_link: Vector::new(),
        }
    }
}

impl<Scalar> AssemblyPoses<Scalar>
where
    Scalar: nalgebra::RealField + Float + Default,
{
    pub fn new(pose_count: usize) -> Self {
        let mut poses = Self::default();
        poses.resize(pose_count);
        poses
    }

    pub fn resize(&mut self, pose_count: usize) {
        self.odom_translation_link.resize(pose_count);
        self.odom_rotation_link.resize(pose_count);
    }

    pub fn pose_count(&self) -> usize {
        self.odom_translation_link.size()
    }
}

#[inline]
pub fn compute_poses_into_slices<Scalar>(
    assembly_kinematics: &AssemblyKinematics<Scalar>,
    coordinates: AssemblyCoordinateView<'_, Scalar>,
    odom_translation_link: &mut [Vector3x<Scalar>],
    odom_rotation_link: &mut [Matrix3x<Scalar>],
) where
    Scalar: nalgebra::RealField + Float + Default,
{
    let links = &assembly_kinematics.links;
    cc_check_eq!(links.size(), odom_rotation_link.len());
    cc_check_eq!(links.size(), odom_translation_link.len());
    cc_check_eq!(
        coordinates.joint_positions().len(),
        assembly_kinematics.joint_count
    );

    if links.is_empty() {
        return;
    }

    odom_rotation_link[0] =
        nalgebra::UnitQuaternion::new_normalize(coordinates.odom_quaternion_root())
            .to_rotation_matrix()
            .into_inner();
    odom_translation_link[0] = coordinates.odom_translation_root();

    let joint_positions = coordinates.joint_positions();
    for link_index in 1..links.size() {
        let link = &links[link_index];
        if link.is_empty_leaf {
            continue;
        }
        let parent_index = link.assembly_parent_link_index as usize;
        match link.parent_joint_type {
            JointType::Continuous | JointType::Revolute => {
                let joint_position = joint_positions[link.parent_joint_dof_index as usize];
                let rotation = Rotation3::from_axis_angle(
                    &Unit::new_normalize(link.parent_joint_axis),
                    joint_position,
                )
                .into_inner();
                odom_rotation_link[link_index] =
                    odom_rotation_link[parent_index] * link.parent_rotation_joint * rotation;
                odom_translation_link[link_index] = odom_translation_link[parent_index]
                    + odom_rotation_link[parent_index] * link.parent_translation_joint;
            }
            JointType::Prismatic => {
                let joint_position = joint_positions[link.parent_joint_dof_index as usize];
                let translation = link.parent_joint_axis * joint_position;
                odom_rotation_link[link_index] =
                    odom_rotation_link[parent_index] * link.parent_rotation_joint;
                odom_translation_link[link_index] = odom_translation_link[parent_index]
                    + odom_rotation_link[parent_index]
                        * (link.parent_translation_joint
                            + link.parent_rotation_joint * translation);
            }
            JointType::Fixed => {
                odom_rotation_link[link_index] =
                    odom_rotation_link[parent_index] * link.parent_rotation_joint;
                odom_translation_link[link_index] = odom_translation_link[parent_index]
                    + odom_rotation_link[parent_index] * link.parent_translation_joint;
            }
        }
    }
}

#[inline]
pub fn compute_poses<Scalar>(
    assembly_kinematics: &AssemblyKinematics<Scalar>,
    coordinates: AssemblyCoordinateView<'_, Scalar>,
    poses: &mut AssemblyPoses<Scalar>,
) where
    Scalar: nalgebra::RealField + Float + Default,
{
    compute_poses_into_slices(
        assembly_kinematics,
        coordinates,
        poses.odom_translation_link.as_mut_slice(),
        poses.odom_rotation_link.as_mut_slice(),
    );
}

pub fn coordinates_view<Scalar>(
    coordinates: &AssemblyCoordinates<Scalar>,
) -> AssemblyCoordinateView<'_, Scalar>
where
    Scalar: nalgebra::RealField + Float + Default,
{
    coordinates.view()
}
