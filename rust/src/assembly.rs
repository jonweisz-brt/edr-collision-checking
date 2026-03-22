use std::cmp::Ordering;
use std::collections::{HashMap, VecDeque};

use crate::{
    cc_check, cc_check_eq, cc_check_ge, cc_check_gt, cc_check_le, cc_check_lt, cc_check_ne,
    cc_panic, ok_status, Matrix3x, Pose3, Status, StatusCode, Vector3x,
};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkParameters {
    pub link_pose_inertial: Pose3<f64>,
    pub mass: f64,
    pub inertia: Matrix3x<f64>,
}

impl Default for LinkParameters {
    fn default() -> Self {
        Self {
            link_pose_inertial: Pose3::identity(),
            mass: 0.0,
            inertia: Matrix3x::zeros(),
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct LinkContact {
    pub friction_anchor: bool,
    pub stiffness: Option<f64>,
    pub damping: Option<f64>,
    pub lateral_friction: Option<f64>,
    pub rolling_friction: Option<f64>,
    pub spinning_friction: Option<f64>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum JointType {
    #[default]
    Revolute,
    Continuous,
    Prismatic,
    Fixed,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointLimits {
    pub lower: f64,
    pub upper: f64,
    pub effort: f64,
    pub velocity: f64,
    pub acceleration: f64,
    pub jerk: f64,
}

impl Default for JointLimits {
    fn default() -> Self {
        Self {
            lower: f64::NEG_INFINITY,
            upper: f64::INFINITY,
            effort: f64::INFINITY,
            velocity: f64::INFINITY,
            acceleration: f64::INFINITY,
            jerk: f64::INFINITY,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JointDynamics {
    pub friction: f64,
    pub damping: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JointCalibration {
    pub rising: f64,
    pub falling: f64,
    pub home: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointParameters {
    pub joint_type: JointType,
    pub parent_pose_joint: Pose3<f64>,
    pub axis: Vector3x<f64>,
    pub limits: JointLimits,
    pub dynamics: JointDynamics,
    pub calibration: JointCalibration,
}

impl Default for JointParameters {
    fn default() -> Self {
        Self {
            joint_type: JointType::Revolute,
            parent_pose_joint: Pose3::identity(),
            axis: Vector3x::new(1.0, 0.0, 0.0),
            limits: JointLimits::default(),
            dynamics: JointDynamics::default(),
            calibration: JointCalibration::default(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum GeometryType {
    Visual,
    Collision,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum AssemblyShapeType {
    Box,
    Capsule,
    Sphere,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AssemblyBoxShape {
    pub size: Vector3x<f64>,
    pub local_pose: Pose3<f64>,
}

impl Default for AssemblyBoxShape {
    fn default() -> Self {
        Self {
            size: Vector3x::zeros(),
            local_pose: Pose3::identity(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AssemblyCapsuleShape {
    pub length: f64,
    pub radius: f64,
    pub local_pose: Pose3<f64>,
}

impl Default for AssemblyCapsuleShape {
    fn default() -> Self {
        Self {
            length: 0.0,
            radius: 0.0,
            local_pose: Pose3::identity(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AssemblySphereShape {
    pub radius: f64,
    pub local_pose: Pose3<f64>,
}

impl Default for AssemblySphereShape {
    fn default() -> Self {
        Self {
            radius: 0.0,
            local_pose: Pose3::identity(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AssemblyShape {
    Box(AssemblyBoxShape),
    Capsule(AssemblyCapsuleShape),
    Sphere(AssemblySphereShape),
}

impl AssemblyShape {
    pub fn shape_type(&self) -> AssemblyShapeType {
        match self {
            Self::Box(_) => AssemblyShapeType::Box,
            Self::Capsule(_) => AssemblyShapeType::Capsule,
            Self::Sphere(_) => AssemblyShapeType::Sphere,
        }
    }

    pub fn local_pose(&self) -> &Pose3<f64> {
        match self {
            Self::Box(shape) => &shape.local_pose,
            Self::Capsule(shape) => &shape.local_pose,
            Self::Sphere(shape) => &shape.local_pose,
        }
    }

    pub fn local_pose_mut(&mut self) -> &mut Pose3<f64> {
        match self {
            Self::Box(shape) => &mut shape.local_pose,
            Self::Capsule(shape) => &mut shape.local_pose,
            Self::Sphere(shape) => &mut shape.local_pose,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum AssemblyGeometryShape {
    Primitive(AssemblyShape),
    Runtime(crate::geometry_shapes::Shape),
}

impl AssemblyGeometryShape {
    pub fn as_primitive(&self) -> Option<&AssemblyShape> {
        match self {
            Self::Primitive(shape) => Some(shape),
            Self::Runtime(_) => None,
        }
    }

    pub fn as_primitive_mut(&mut self) -> Option<&mut AssemblyShape> {
        match self {
            Self::Primitive(shape) => Some(shape),
            Self::Runtime(_) => None,
        }
    }

    pub fn as_runtime(&self) -> Option<&crate::geometry_shapes::Shape> {
        match self {
            Self::Primitive(_) => None,
            Self::Runtime(shape) => Some(shape),
        }
    }

    pub fn as_runtime_mut(&mut self) -> Option<&mut crate::geometry_shapes::Shape> {
        match self {
            Self::Primitive(_) => None,
            Self::Runtime(shape) => Some(shape),
        }
    }
}

impl From<AssemblyShape> for AssemblyGeometryShape {
    fn from(shape: AssemblyShape) -> Self {
        Self::Primitive(shape)
    }
}

impl From<crate::geometry_shapes::Shape> for AssemblyGeometryShape {
    fn from(shape: crate::geometry_shapes::Shape) -> Self {
        Self::Runtime(shape)
    }
}

impl From<crate::geometry_shapes::Box> for AssemblyGeometryShape {
    fn from(shape: crate::geometry_shapes::Box) -> Self {
        Self::Runtime(shape.into())
    }
}

impl From<crate::geometry_shapes::Capsule> for AssemblyGeometryShape {
    fn from(shape: crate::geometry_shapes::Capsule) -> Self {
        Self::Runtime(shape.into())
    }
}

impl From<crate::geometry_shapes::Sphere> for AssemblyGeometryShape {
    fn from(shape: crate::geometry_shapes::Sphere) -> Self {
        Self::Runtime(shape.into())
    }
}

impl From<crate::geometry_shapes::Spheres> for AssemblyGeometryShape {
    fn from(shape: crate::geometry_shapes::Spheres) -> Self {
        Self::Runtime(shape.into())
    }
}

impl From<crate::geometry_shapes::CompositeShape> for AssemblyGeometryShape {
    fn from(shape: crate::geometry_shapes::CompositeShape) -> Self {
        Self::Runtime(shape.into())
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Geometry {
    pub(crate) name: String,
    pub(crate) geometry_type: GeometryType,
    pub(crate) shape: AssemblyGeometryShape,
    pub(crate) link_index: usize,
}

impl Geometry {
    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn geometry_type(&self) -> GeometryType {
        self.geometry_type
    }

    pub fn shape(&self) -> &AssemblyGeometryShape {
        &self.shape
    }

    pub fn shape_mut(&mut self) -> &mut AssemblyGeometryShape {
        &mut self.shape
    }

    pub fn link_storage_index(&self) -> usize {
        self.link_index
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Link {
    pub(crate) name: String,
    pub(crate) parameters: LinkParameters,
    pub(crate) contact: Option<LinkContact>,
    pub(crate) parent_joint: Option<usize>,
    pub(crate) child_joints: Vec<usize>,
    pub(crate) visual_geometries: Vec<usize>,
    pub(crate) collision_geometries: Vec<usize>,
    pub(crate) index: i32,
}

impl Link {
    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn parameters(&self) -> &LinkParameters {
        &self.parameters
    }

    pub fn parameters_mut(&mut self) -> &mut LinkParameters {
        &mut self.parameters
    }

    pub fn contact(&self) -> Option<&LinkContact> {
        self.contact.as_ref()
    }

    pub fn contact_mut(&mut self) -> &mut Option<LinkContact> {
        &mut self.contact
    }

    pub fn parent_joint_storage_index(&self) -> Option<usize> {
        self.parent_joint
    }

    pub fn child_joint_storage_indices(&self) -> &[usize] {
        &self.child_joints
    }

    pub fn visual_geometry_storage_indices(&self) -> &[usize] {
        &self.visual_geometries
    }

    pub fn collision_geometry_storage_indices(&self) -> &[usize] {
        &self.collision_geometries
    }

    pub fn index(&self) -> i32 {
        self.index
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Joint {
    pub(crate) name: String,
    pub(crate) parameters: JointParameters,
    pub(crate) parent_link: usize,
    pub(crate) child_link: usize,
    pub(crate) index: i32,
    pub(crate) dof_index: i32,
}

impl Joint {
    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn parameters(&self) -> &JointParameters {
        &self.parameters
    }

    // Mutable access to individual mutable parameters only.
    // Joint type, axis, and parent_pose_joint are immutable after construction
    // to match the C++ API design.

    pub fn limits_mut(&mut self) -> &mut JointLimits {
        &mut self.parameters.limits
    }

    pub fn dynamics_mut(&mut self) -> &mut JointDynamics {
        &mut self.parameters.dynamics
    }

    pub fn calibration_mut(&mut self) -> &mut JointCalibration {
        &mut self.parameters.calibration
    }

    pub fn parent_link_storage_index(&self) -> usize {
        self.parent_link
    }

    pub fn child_link_storage_index(&self) -> usize {
        self.child_link
    }

    pub fn index(&self) -> i32 {
        self.index
    }

    pub fn dof_count(&self) -> usize {
        match self.parameters.joint_type {
            JointType::Revolute | JointType::Continuous | JointType::Prismatic => 1,
            JointType::Fixed => 0,
        }
    }

    pub fn dof_index(&self, dof: i32) -> i32 {
        self.dof_index + dof
    }
}

#[derive(Debug)]
pub struct Assembly {
    name: String,
    pub(crate) links: Vec<Link>,
    pub(crate) link_map: HashMap<String, usize>,
    pub(crate) root_link: Option<usize>,
    pub(crate) joints: Vec<Joint>,
    pub(crate) joint_map: HashMap<String, usize>,
    pub(crate) geometries: Vec<Geometry>,
    pub(crate) geometry_map: HashMap<String, usize>,
    pub(crate) finalized: bool,
    pub(crate) link_order: Vec<usize>,
    pub(crate) joint_order: Vec<usize>,
}

impl Clone for Assembly {
    fn clone(&self) -> Self {
        let mut twin = Assembly::new(self.name.clone());
        let link_indices = if self.finalized {
            self.link_order.clone()
        } else {
            (0..self.links.len()).collect()
        };
        for link_index in link_indices {
            let link = &self.links[link_index];
            twin.create_link(link.name.clone(), link.parameters)
                .expect("cloning link should never fail");
        }

        let joint_indices = if self.finalized {
            self.joint_order.clone()
        } else {
            (0..self.joints.len()).collect()
        };
        for joint_index in joint_indices {
            let joint = &self.joints[joint_index];
            let parent_name = self.links[joint.parent_link].name.clone();
            let child_name = self.links[joint.child_link].name.clone();
            twin.create_joint(
                joint.name.clone(),
                joint.parameters,
                &parent_name,
                &child_name,
            )
            .expect("cloning joint should never fail");
        }

        for geometry in &self.geometries {
            let link_name = self.links[geometry.link_index].name.clone();
            let twin_link_index = *twin
                .link_map
                .get(&link_name)
                .expect("cloned geometry parent link must exist");
            twin.create_geometry(
                geometry.name.clone(),
                geometry.geometry_type,
                geometry.shape.clone(),
                twin_link_index,
            )
            .expect("cloning geometry should never fail");
        }

        if self.finalized {
            let status = twin.finalize();
            cc_check!(status.ok(), "Finalize failed while cloning assembly.");
        }
        twin
    }
}

impl Assembly {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            links: Vec::new(),
            link_map: HashMap::new(),
            root_link: None,
            joints: Vec::new(),
            joint_map: HashMap::new(),
            geometries: Vec::new(),
            geometry_map: HashMap::new(),
            finalized: false,
            link_order: Vec::new(),
            joint_order: Vec::new(),
        }
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn create_link(
        &mut self,
        name: impl Into<String>,
        params: LinkParameters,
    ) -> Result<usize, Status> {
        cc_check!(!self.finalized, "The assembly is already finalized.");
        let name = name.into();
        if self.link_map.contains_key(&name) {
            return Err(Status::new(
                StatusCode::InvalidArgument,
                crate::ErrorMessage::None,
            ));
        }

        let mut normalized_params = params;
        normalized_params.link_pose_inertial.normalize_quaternion();
        check_valid_inertia_matrix(&name, &normalized_params.inertia);

        let index = self.links.len();
        self.links.push(Link {
            name: name.clone(),
            parameters: normalized_params,
            contact: None,
            parent_joint: None,
            child_joints: Vec::new(),
            visual_geometries: Vec::new(),
            collision_geometries: Vec::new(),
            index: -1,
        });
        self.link_map.insert(name, index);
        Ok(index)
    }

    pub fn find_link(&self, name: &str) -> Option<&Link> {
        self.link_map.get(name).map(|&index| &self.links[index])
    }

    pub fn find_link_mut(&mut self, name: &str) -> Option<&mut Link> {
        let index = *self.link_map.get(name)?;
        Some(&mut self.links[index])
    }

    pub fn get_link(&self, index: usize) -> &Link {
        let storage_index = self.ordered_link_storage_index(index);
        &self.links[storage_index]
    }

    pub fn get_link_by_storage_index(&self, index: usize) -> &Link {
        cc_check!(index < self.links.len(), "link storage index out of range");
        &self.links[index]
    }

    pub fn link_count(&self) -> usize {
        self.links.len()
    }

    pub fn root_link(&self) -> &Link {
        let root_index = self.root_link.expect("root link not set");
        &self.links[root_index]
    }

    pub fn create_joint(
        &mut self,
        name: impl Into<String>,
        params: JointParameters,
        parent_link_name: &str,
        child_link_name: &str,
    ) -> Result<usize, Status> {
        cc_check!(!self.finalized, "The assembly is already finalized.");
        let name = name.into();
        if self.joint_map.contains_key(&name) {
            return Err(Status::new(
                StatusCode::InvalidArgument,
                crate::ErrorMessage::None,
            ));
        }

        let parent_link = *self
            .link_map
            .get(parent_link_name)
            .ok_or_else(|| Status::new(StatusCode::InvalidArgument, crate::ErrorMessage::None))?;
        let child_link = *self
            .link_map
            .get(child_link_name)
            .ok_or_else(|| Status::new(StatusCode::InvalidArgument, crate::ErrorMessage::None))?;

        cc_check!(
            self.links[child_link].parent_joint.is_none(),
            "Child link '{}' already has a parent joint.",
            self.links[child_link].name
        );

        let mut normalized_params = params;
        normalized_params.parent_pose_joint.normalize_quaternion();
        if normalized_params.joint_type != JointType::Fixed {
            let axis_norm = infinity_norm(&normalized_params.axis);
            cc_check!(
                axis_norm > 0.0,
                "Joint '{}' is not fixed, but has zero axis.",
                name
            );
            normalized_params.axis /= normalized_params.axis.norm();
        }

        let joint_index = self.joints.len();
        self.joints.push(Joint {
            name: name.clone(),
            parameters: normalized_params,
            parent_link,
            child_link,
            index: -1,
            dof_index: -1,
        });
        self.joint_map.insert(name, joint_index);
        self.links[parent_link].child_joints.push(joint_index);
        self.links[child_link].parent_joint = Some(joint_index);
        Ok(joint_index)
    }

    pub fn find_joint(&self, name: &str) -> Option<&Joint> {
        self.joint_map.get(name).map(|&index| &self.joints[index])
    }

    pub fn find_joint_mut(&mut self, name: &str) -> Option<&mut Joint> {
        let index = *self.joint_map.get(name)?;
        Some(&mut self.joints[index])
    }

    pub fn get_joint(&self, index: usize) -> &Joint {
        let storage_index = self.ordered_joint_storage_index(index);
        &self.joints[storage_index]
    }

    pub fn joint_count(&self) -> usize {
        self.joints.len()
    }

    pub fn create_geometry(
        &mut self,
        name: impl Into<String>,
        geometry_type: GeometryType,
        shape: impl Into<AssemblyGeometryShape>,
        link_index: usize,
    ) -> Result<usize, Status> {
        if link_index >= self.links.len() {
            return Err(Status::new(
                StatusCode::InvalidArgument,
                crate::ErrorMessage::None,
            ));
        }
        cc_check!(!self.finalized, "The assembly is already finalized.");
        let name = name.into();
        let geometry_index = self.geometries.len();
        self.geometries.push(Geometry {
            name: name.clone(),
            geometry_type,
            shape: shape.into(),
            link_index,
        });
        self.geometry_map.insert(name, geometry_index);
        match geometry_type {
            GeometryType::Collision => self.links[link_index]
                .collision_geometries
                .push(geometry_index),
            GeometryType::Visual => self.links[link_index]
                .visual_geometries
                .push(geometry_index),
        }
        Ok(geometry_index)
    }

    pub fn find_geometry(&self, name: &str) -> Option<&Geometry> {
        self.geometry_map
            .get(name)
            .map(|&index| &self.geometries[index])
    }

    pub fn get_geometry(&self, index: usize) -> &Geometry {
        cc_check!(index < self.geometries.len(), "geometry index out of range");
        &self.geometries[index]
    }

    pub fn geometry_count(&self) -> usize {
        self.geometries.len()
    }

    pub fn finalize(&mut self) -> Status {
        if self.links.is_empty() {
            return Status::new(StatusCode::Internal, crate::ErrorMessage::None);
        }

        for link in &mut self.links {
            link.index = -1;
        }

        let mut lexicographic_links: Vec<usize> = (0..self.links.len()).collect();
        lexicographic_links.sort_by(|&a, &b| self.links[a].name.cmp(&self.links[b].name));

        let mut sorted_links = VecDeque::new();
        for link_index in lexicographic_links {
            self.visit_link(link_index, &mut sorted_links);
        }
        cc_check_eq!(
            sorted_links.len(),
            self.links.len(),
            "All links should have been visited and sorted."
        );

        self.link_order.clear();
        self.link_order.extend(sorted_links.iter().copied());
        for (index, &link_index) in self.link_order.iter().enumerate() {
            self.links[link_index].index = index as i32;
        }

        self.root_link = None;
        for &link_index in &self.link_order {
            if self.links[link_index].parent_joint.is_none() {
                if let Some(root_index) = self.root_link {
                    cc_panic!(
                        "Assembly is not a tree, parentless links: '{}' and '{}'.",
                        self.links[root_index].name,
                        self.links[link_index].name
                    );
                }
                self.root_link = Some(link_index);
            }
        }
        cc_check!(
            self.root_link.is_some(),
            "There must be at least one root link in an acyclic assembly."
        );

        for &link_index in &self.link_order {
            let link = &self.links[link_index];
            cc_check_ge!(link.index, 0, "All links should be indexed.");
            if let Some(parent_joint_index) = link.parent_joint {
                let parent_link_index = self.joints[parent_joint_index].parent_link;
                cc_check_gt!(
                    link.index,
                    self.links[parent_link_index].index,
                    "Parent links must have higher indices."
                );
            }
            for &child_joint_index in &link.child_joints {
                let child_link_index = self.joints[child_joint_index].child_link;
                cc_check_lt!(
                    link.index,
                    self.links[child_link_index].index,
                    "Child links must have lower indices."
                );
            }
        }

        self.joint_order = (0..self.joints.len()).collect();
        self.joint_order.sort_by(|&a, &b| {
            let joint_a = &self.joints[a];
            let joint_b = &self.joints[b];
            match self.links[joint_a.parent_link]
                .index
                .cmp(&self.links[joint_b.parent_link].index)
            {
                Ordering::Equal => self.links[joint_a.child_link]
                    .index
                    .cmp(&self.links[joint_b.child_link].index),
                ordering => ordering,
            }
        });

        let mut dof_index = 0;
        for (index, &joint_index) in self.joint_order.iter().enumerate() {
            let joint = &mut self.joints[joint_index];
            joint.index = index as i32;
            if joint.dof_count() > 0 {
                joint.dof_index = dof_index;
                dof_index += joint.dof_count() as i32;
            } else {
                joint.dof_index = -1;
            }
        }

        self.finalized = true;
        ok_status()
    }

    pub fn is_finalized(&self) -> bool {
        self.finalized
    }

    pub fn has_branching(&self) -> bool {
        self.links.iter().any(|link| link.child_joints.len() > 1)
    }

    pub fn is_serial_chain(&self) -> bool {
        self.links.iter().all(|link| link.child_joints.len() <= 1)
    }

    pub fn dof_count(&self) -> usize {
        self.joints.iter().map(Joint::dof_count).sum()
    }

    pub fn clone_with_auto_finalize(&self, auto_finalize: bool) -> Self {
        if auto_finalize || !self.finalized {
            self.clone()
        } else {
            let mut clone = self.clone();
            clone.finalized = false;
            clone.root_link = None;
            clone.link_order.clear();
            clone.joint_order.clear();
            for link in &mut clone.links {
                link.index = -1;
            }
            for joint in &mut clone.joints {
                joint.index = -1;
                joint.dof_index = -1;
            }
            clone
        }
    }

    fn ordered_link_storage_index(&self, index: usize) -> usize {
        if self.finalized {
            cc_check!(index < self.link_order.len(), "link index out of range");
            self.link_order[index]
        } else {
            cc_check!(index < self.links.len(), "link index out of range");
            index
        }
    }

    fn ordered_joint_storage_index(&self, index: usize) -> usize {
        if self.finalized {
            cc_check!(index < self.joint_order.len(), "joint index out of range");
            self.joint_order[index]
        } else {
            cc_check!(index < self.joints.len(), "joint index out of range");
            index
        }
    }

    fn visit_link(&mut self, link_index: usize, sorted_links: &mut VecDeque<usize>) {
        cc_check_ne!(
            self.links[link_index].index,
            -2,
            "Kinematic cycles are unsupported."
        );
        if self.links[link_index].index >= 0 {
            return;
        }

        self.links[link_index].index = -2;
        let mut child_joints = self.links[link_index].child_joints.clone();
        child_joints.sort_by(|&joint_a, &joint_b| {
            let child_a = self.joints[joint_a].child_link;
            let child_b = self.joints[joint_b].child_link;
            self.links[child_a].name.cmp(&self.links[child_b].name)
        });
        self.links[link_index].child_joints = child_joints;

        let child_joints = self.links[link_index].child_joints.clone();
        for child_joint_index in child_joints {
            let child_link_index = self.joints[child_joint_index].child_link;
            self.visit_link(child_link_index, sorted_links);
        }

        self.links[link_index].index = 0;
        sorted_links.push_front(link_index);
    }
}

fn infinity_norm(vector: &Vector3x<f64>) -> f64 {
    vector[0].abs().max(vector[1].abs()).max(vector[2].abs())
}

fn format_inertia_matrix(inertia: &Matrix3x<f64>) -> String {
    format!(
        "[{:.20e} {:.20e} {:.20e};\n{:.20e} {:.20e} {:.20e};\n{:.20e} {:.20e} {:.20e}]\n",
        inertia[(0, 0)],
        inertia[(0, 1)],
        inertia[(0, 2)],
        inertia[(1, 0)],
        inertia[(1, 1)],
        inertia[(1, 2)],
        inertia[(2, 0)],
        inertia[(2, 1)],
        inertia[(2, 2)],
    )
}

fn check_valid_inertia_matrix(link_name: &str, inertia: &Matrix3x<f64>) {
    let epsilon = 10.0 * f64::EPSILON;
    let inertia_as_string = format_inertia_matrix(inertia);

    for i in 0..3 {
        cc_check_ge!(
            inertia[(i, i)],
            -epsilon,
            "Invalid inertia tensor, I({},{}) = {} < -{}\n  I = \n{}",
            i,
            i,
            inertia[(i, i)],
            epsilon,
            inertia_as_string
        );

        let b1 = i % 2 + 1;
        let b2 = i & 0x2;
        let b3 = 2 - i;
        let symmetry_error = (inertia[(b1, b2)] - inertia[(b2, b1)]).abs();
        cc_check_le!(
            symmetry_error,
            epsilon,
            "{} has invalid inertia tensor, |I({},{}) - I({},{})| = {} > {}\n  I = \n{}",
            link_name,
            b1,
            b2,
            b2,
            b1,
            symmetry_error,
            epsilon,
            inertia_as_string
        );

        let triangle_value = inertia[(b1, b1)] + inertia[(b2, b2)] - inertia[(b3, b3)];
        cc_check_ge!(
            triangle_value,
            -epsilon,
            "{} has invalid inertia tensor, I({},{}) + I({},{}) - I({},{}) = {} < -{}\n  I = \n{}",
            link_name,
            b1,
            b1,
            b2,
            b2,
            b3,
            b3,
            triangle_value,
            epsilon,
            inertia_as_string
        );
    }

    let epsilon_2x2 = 64.0 * epsilon;
    let epsilon_3x3 = 128.0 * epsilon;
    let determinant_2x2 = inertia.fixed_view::<2, 2>(0, 0).into_owned().determinant();
    cc_check_ge!(
        determinant_2x2,
        -epsilon_2x2,
        "Invalid inertia tensor, |I(0:1,0:1)| = {} < -{}\n  I = \n{}",
        determinant_2x2,
        epsilon_2x2,
        inertia_as_string
    );
    let determinant_3x3 = inertia.determinant();
    cc_check_ge!(
        determinant_3x3,
        -epsilon_3x3,
        "Invalid inertia tensor, |I| = {} < -{}\n  I = \n{}",
        determinant_3x3,
        epsilon_3x3,
        inertia_as_string
    );
}
