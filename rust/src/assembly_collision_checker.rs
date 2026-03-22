use std::collections::BTreeMap;

use nalgebra::RealField;
use num_traits::{Float, FromPrimitive, ToPrimitive};

use crate::{
    add_geometry_shapes_to_composite_object, add_geometry_shapes_to_primitives_count,
    assembly_kinematics::compute_poses_into_slices, compute_collisions as compute_collisions_impl,
    make_collision_state_proto, ok_status, set_empty_size, update_aligned_box,
    update_aligned_boxes, Assembly, AssemblyConnectivity, AssemblyCoordinateView,
    AssemblyGeometryShape, AssemblyId, AssemblyIdAssigner, AssemblyKinematics, AssemblyPoses,
    AssemblyShape, CollisionMaskingPolicy, CollisionObjects, CollisionResult, CollisionStateProto,
    CompositeObject, ErrorMessage, ModelOptions, ObjectFlags, ObjectId, ObjectIdAssigner,
    ObjectIdSet, Pose3, PrimitivesCount, QueryOptions, Status, StatusCode, Vector, Vector3x,
    VoxelMapObject, K_INVALID_OBJECT_ID, K_MAX_VALID_OBJECT_ID, K_VOXEL_MAP_ID_SET,
};

pub const K_VOXEL_MAP_OBJECT_NAME: &str = "obstacles";

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ObjectType {
    #[default]
    Invalid,
    Assembly,
    Attachment,
    Static,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyCollisionCheckerScratch<Scalar>
where
    Scalar: RealField + Float + Default,
{
    pub poses: AssemblyPoses<Scalar>,
    pub transformed_objects: CollisionObjects<Scalar>,
}

impl<Scalar> Default for AssemblyCollisionCheckerScratch<Scalar>
where
    Scalar: RealField + Float + Default,
{
    fn default() -> Self {
        Self {
            poses: AssemblyPoses::default(),
            transformed_objects: CollisionObjects::default(),
        }
    }
}

impl<Scalar> AssemblyCollisionCheckerScratch<Scalar>
where
    Scalar: RealField + Float + Default,
{
    pub fn new(object_count: usize) -> Self {
        let mut scratch = Self::default();
        scratch.resize(object_count);
        scratch
    }

    pub fn resize(&mut self, object_count: usize) {
        self.poses.resize(object_count);
        self.transformed_objects.objects.resize(object_count);
    }

    pub fn get_object_count(&self) -> usize {
        self.transformed_objects.objects.size()
    }

    pub fn get_pose_count(&self) -> usize {
        self.poses.pose_count()
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct PosAndSize {
    pos: usize,
    size: usize,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct ResultIndexInfo {
    assembly_objects: PosAndSize,
    relative_objects: PosAndSize,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum ObjectKinematicsType {
    #[default]
    Invalid,
    Assembly,
    Relative,
}

#[derive(Clone, Debug)]
struct AssemblyInfo<Scalar>
where
    Scalar: RealField + Float,
{
    id: AssemblyId,
    name: String,
    assembly_kinematics: AssemblyKinematics<Scalar>,
    assembly_dof_count: usize,
    assembly_link_count: usize,
    link_connectivity: AssemblyConnectivity,
}

impl<Scalar> Default for AssemblyInfo<Scalar>
where
    Scalar: RealField + Float,
{
    fn default() -> Self {
        Self {
            id: AssemblyIdAssigner::invalid_id(),
            name: String::new(),
            assembly_kinematics: AssemblyKinematics::default(),
            assembly_dof_count: 0,
            assembly_link_count: 0,
            link_connectivity: AssemblyConnectivity::default(),
        }
    }
}

#[derive(Clone, Debug)]
struct ObjectInfo<Scalar>
where
    Scalar: RealField + Float,
{
    assembly_id: AssemblyId,
    name: String,
    object_id: ObjectId,
    kinematics_type: ObjectKinematicsType,
    reference_object_id: ObjectId,
    object: CompositeObject<Scalar>,
    object_index: i32,
    assembly_link_index: i32,
    reference_pose_object: Pose3<Scalar>,
    primitive_counts: PrimitivesCount,
}

#[derive(Clone, Debug)]
struct RelativeObjectPoseInfo<Scalar>
where
    Scalar: RealField + Float,
{
    reference_object_result_index: i32,
    reference_pose_object: Pose3<Scalar>,
}

impl<Scalar> Default for RelativeObjectPoseInfo<Scalar>
where
    Scalar: RealField + Float,
{
    fn default() -> Self {
        Self {
            reference_object_result_index: -1,
            reference_pose_object: Pose3::identity(),
        }
    }
}

fn scalar_from_f64<Scalar>(value: f64) -> Scalar
where
    Scalar: RealField + Float + FromPrimitive,
{
    Scalar::from_f64(value).expect("failed to convert f64 scalar")
}

fn count_primitive_shape_primitives(shape: &AssemblyShape, primitive_counts: &mut PrimitivesCount) {
    match shape {
        AssemblyShape::Sphere(_) => primitive_counts.num_spheres += 1,
        AssemblyShape::Capsule(_) => primitive_counts.num_capsules += 1,
        AssemblyShape::Box(_) => primitive_counts.num_boxes += 1,
    }
}

fn count_geometry_shape_primitives(
    shape: &AssemblyGeometryShape,
    primitive_counts: &mut PrimitivesCount,
) {
    match shape {
        AssemblyGeometryShape::Primitive(shape) => {
            count_primitive_shape_primitives(shape, primitive_counts)
        }
        AssemblyGeometryShape::Runtime(shape) => {
            let status = add_geometry_shapes_to_primitives_count(shape, primitive_counts);
            debug_assert!(status.ok(), "runtime geometry shape counting must succeed");
        }
    }
}

fn add_primitive_shape_to_composite_object<Scalar>(
    world_pose_shape: Pose3<Scalar>,
    shape: &AssemblyShape,
    margin: Scalar,
    object: &mut CompositeObject<Scalar>,
    indices: &mut PrimitivesCount,
) where
    Scalar: RealField + Float + FromPrimitive,
{
    let world_pose_local = world_pose_shape * shape.local_pose().cast();
    match shape {
        AssemblyShape::Sphere(sphere) => {
            object.spheres[indices.num_spheres] = crate::Sphere {
                center: world_pose_local.translation,
                radius: scalar_from_f64::<Scalar>(sphere.radius) + margin,
            };
            indices.num_spheres += 1;
        }
        AssemblyShape::Capsule(capsule) => {
            object.capsules[indices.num_capsules] = crate::Capsule {
                center: world_pose_local.translation,
                direction: world_pose_local.rotation_matrix()
                    * Vector3x::new(Scalar::zero(), Scalar::zero(), Scalar::one()),
                half_length: scalar_from_f64::<Scalar>(capsule.length) * scalar_from_f64(0.5),
                radius: scalar_from_f64::<Scalar>(capsule.radius) + margin,
            };
            indices.num_capsules += 1;
        }
        AssemblyShape::Box(assembly_box) => {
            object.boxes[indices.num_boxes] = crate::Box {
                center: world_pose_local.translation,
                box_rotation_world: world_pose_local.rotation_matrix().transpose(),
                half_lengths: assembly_box.size.map(scalar_from_f64::<Scalar>)
                    * scalar_from_f64::<Scalar>(0.5)
                    + Vector3x::repeat(margin),
            };
            indices.num_boxes += 1;
        }
    }
}

fn add_geometry_shape_to_composite_object<Scalar>(
    world_pose_shape: Pose3<Scalar>,
    shape: &AssemblyGeometryShape,
    margin: Scalar,
    object: &mut CompositeObject<Scalar>,
    indices: &mut PrimitivesCount,
) where
    Scalar: RealField + Float + FromPrimitive,
{
    match shape {
        AssemblyGeometryShape::Primitive(shape) => add_primitive_shape_to_composite_object(
            world_pose_shape,
            shape,
            margin,
            object,
            indices,
        ),
        AssemblyGeometryShape::Runtime(shape) => {
            let status = add_geometry_shapes_to_composite_object(
                world_pose_shape,
                shape,
                margin,
                object,
                indices,
            );
            debug_assert!(
                status.ok(),
                "runtime geometry shape conversion must succeed"
            );
        }
    }
}

#[derive(Clone, Debug)]
pub struct AssemblyCollisionChecker<Scalar>
where
    Scalar: RealField + Float + Default,
{
    aabb_padding: Scalar,
    object_info: BTreeMap<ObjectId, ObjectInfo<Scalar>>,
    object_index_info: ResultIndexInfo,
    relative_object_pose_info: Vector<RelativeObjectPoseInfo<Scalar>>,
    objects_zero: CollisionObjects<Scalar>,
    assembly_info: AssemblyInfo<Scalar>,
    object_ids_assigner: ObjectIdAssigner,
    assembly_id_assigner: AssemblyIdAssigner,
}

impl<Scalar> Default for AssemblyCollisionChecker<Scalar>
where
    Scalar: RealField + Float + Default,
{
    fn default() -> Self {
        Self {
            aabb_padding: Scalar::zero(),
            object_info: BTreeMap::new(),
            object_index_info: ResultIndexInfo::default(),
            relative_object_pose_info: Vector::new(),
            objects_zero: CollisionObjects::default(),
            assembly_info: AssemblyInfo::default(),
            object_ids_assigner: ObjectIdAssigner::new(),
            assembly_id_assigner: AssemblyIdAssigner::new(),
        }
    }
}

impl<Scalar> AssemblyCollisionChecker<Scalar>
where
    Scalar: RealField + Float + Default + FromPrimitive,
{
    pub fn new() -> Self {
        Self::default()
    }

    pub fn default_options() -> ModelOptions<Scalar> {
        ModelOptions::default()
    }

    pub fn create_scratch(&self) -> AssemblyCollisionCheckerScratch<Scalar> {
        let mut scratch = AssemblyCollisionCheckerScratch::new(self.object_info.len());
        scratch.transformed_objects = self.objects_zero.clone();
        scratch
    }

    pub fn resize_scratch(&self, scratch: &mut AssemblyCollisionCheckerScratch<Scalar>) {
        scratch.resize(self.object_info.len());
        scratch.transformed_objects = self.objects_zero.clone();
    }

    pub fn create_collision_result(&self, options: QueryOptions) -> CollisionResult<Scalar> {
        CollisionResult::new(self.objects_zero.objects.size(), options)
    }

    pub fn resize_collision_result(&self, result: &mut CollisionResult<Scalar>) {
        result.allocate(self.objects_zero.objects.size());
    }

    pub fn add_assembly<S>(
        &mut self,
        assembly: &Assembly,
        joint_order: &[S],
        options: &ModelOptions<Scalar>,
    ) -> Result<AssemblyId, Status>
    where
        S: AsRef<str>,
    {
        if self.assembly_info.id != AssemblyIdAssigner::invalid_id() {
            return Err(Status::new(StatusCode::Unimplemented, ErrorMessage::None));
        }
        if self.assembly_id_assigner.num_free_ids() == 0 {
            return Err(Status::new(
                StatusCode::FailedPrecondition,
                ErrorMessage::None,
            ));
        }
        if joint_order.len() != assembly.dof_count() {
            return Err(Status::new(StatusCode::InvalidArgument, ErrorMessage::None));
        }
        if assembly.link_count() > self.object_ids_assigner.num_free_ids() {
            return Err(Status::new(StatusCode::OutOfRange, ErrorMessage::None));
        }

        let assembly_kinematics = AssemblyKinematics::create_for_assembly(assembly, joint_order)?;
        let assembly_id = self.assembly_id_assigner.get_free_id();
        let assembly_info = AssemblyInfo {
            id: assembly_id,
            name: assembly.name().to_owned(),
            assembly_kinematics,
            assembly_dof_count: assembly.dof_count(),
            assembly_link_count: assembly.link_count(),
            link_connectivity: AssemblyConnectivity::new(assembly, 1),
        };

        self.aabb_padding = options.get_aabb_padding();

        let mut new_objects = Vec::with_capacity(assembly.link_count());
        for link_order_index in 0..assembly.link_count() {
            let link = assembly.get_link(link_order_index);
            let object_id = self.object_ids_assigner.get_free_id();
            let mut info = ObjectInfo {
                assembly_id,
                name: link.name().to_owned(),
                object_id,
                kinematics_type: ObjectKinematicsType::Assembly,
                reference_object_id: K_INVALID_OBJECT_ID,
                object: CompositeObject::default(),
                object_index: -1,
                assembly_link_index: link.index(),
                reference_pose_object: Pose3::identity(),
                primitive_counts: PrimitivesCount::default(),
            };
            info.object.flags.id_set = ObjectIdSet::from(object_id);
            for &geometry_index in link.collision_geometry_storage_indices() {
                let geometry = &assembly.geometries[geometry_index];
                count_geometry_shape_primitives(geometry.shape(), &mut info.primitive_counts);
            }
            if link.collision_geometry_storage_indices().is_empty() {
                if link.child_joint_storage_indices().is_empty() {
                    info.object.flags.inclusion_set.clear();
                }
            } else {
                info.object.flags.inclusion_set = !info.object.flags.id_set;
            }
            info.object.resize_buffers(info.primitive_counts);
            let mut primitive_indices = PrimitivesCount::default();
            for &geometry_index in link.collision_geometry_storage_indices() {
                let geometry = &assembly.geometries[geometry_index];
                add_geometry_shape_to_composite_object(
                    Pose3::identity(),
                    geometry.shape(),
                    options.get_assembly_padding(),
                    &mut info.object,
                    &mut primitive_indices,
                );
            }
            new_objects.push((object_id, info));
        }

        for (object_id, info) in new_objects {
            self.object_info.insert(object_id, info);
        }
        self.assembly_info = assembly_info;
        self.finalize_geometry_change();

        match options.get_masking_policy() {
            CollisionMaskingPolicy::Nothing => {}
            CollisionMaskingPolicy::Unknown | CollisionMaskingPolicy::ConnectedLinks => {
                let status = self.mask_connected_objects();
                if !status.ok() {
                    let _ = self.remove_assembly(assembly_id);
                    return Err(status);
                }
            }
        }

        Ok(assembly_id)
    }

    pub fn remove_assembly(&mut self, id: AssemblyId) -> Status {
        if id != self.assembly_info.id {
            return Status::new(StatusCode::FailedPrecondition, ErrorMessage::None);
        }
        self.assembly_id_assigner.release_id(id);
        let removed_ids = self
            .object_info
            .iter()
            .filter_map(|(&object_id, info)| (info.assembly_id == id).then_some(object_id))
            .collect::<Vec<_>>();
        for object_id in removed_ids {
            self.object_ids_assigner.release_id(object_id);
            self.object_info.remove(&object_id);
        }
        self.assembly_info = AssemblyInfo::default();
        self.finalize_geometry_change();
        Status::new(StatusCode::Ok, ErrorMessage::None)
    }

    pub fn add_static_object(
        &mut self,
        name: impl Into<String>,
        world_pose_object: Pose3<Scalar>,
        shapes: &[AssemblyShape],
        padding: Scalar,
    ) -> Result<ObjectId, Status> {
        self.add_relative_object(
            name,
            K_INVALID_OBJECT_ID,
            world_pose_object,
            shapes,
            padding,
        )
    }

    pub fn add_relative_object(
        &mut self,
        name: impl Into<String>,
        reference_object_id: ObjectId,
        reference_pose_object: Pose3<Scalar>,
        shapes: &[AssemblyShape],
        padding: Scalar,
    ) -> Result<ObjectId, Status> {
        if self.object_ids_assigner.num_free_ids() == 0 {
            return Err(Status::new(
                StatusCode::FailedPrecondition,
                ErrorMessage::None,
            ));
        }

        let object_id = self.object_ids_assigner.get_free_id();
        let mut info = ObjectInfo {
            assembly_id: AssemblyIdAssigner::invalid_id(),
            name: name.into(),
            object_id,
            kinematics_type: ObjectKinematicsType::Relative,
            reference_object_id,
            object: CompositeObject::default(),
            object_index: -1,
            assembly_link_index: -1,
            reference_pose_object,
            primitive_counts: PrimitivesCount::default(),
        };
        info.object.flags.id_set = ObjectIdSet::from(object_id);
        info.object.flags.inclusion_set = !info.object.flags.id_set;

        if reference_object_id != K_INVALID_OBJECT_ID {
            let Some(reference_info) = self.object_info.get(&reference_object_id) else {
                self.object_ids_assigner.release_id(object_id);
                return Err(Status::new(
                    StatusCode::FailedPrecondition,
                    ErrorMessage::None,
                ));
            };
            if reference_info.assembly_id == AssemblyIdAssigner::invalid_id() {
                self.object_ids_assigner.release_id(object_id);
                return Err(Status::new(
                    StatusCode::FailedPrecondition,
                    ErrorMessage::None,
                ));
            }
            let reachable_ids = self.connected_object_ids(reference_info.assembly_link_index);
            let reachable_set = reachable_ids.iter().copied().collect::<ObjectIdSet>();
            info.object.flags.inclusion_set.remove_set(reachable_set);
            for reachable_id in reachable_ids {
                if let Some(reachable_info) = self.object_info.get_mut(&reachable_id) {
                    reachable_info
                        .object
                        .flags
                        .inclusion_set
                        .remove_id(object_id);
                }
            }
        } else {
            let mut static_objects_set = ObjectIdSet::from(object_id);
            static_objects_set.insert_set(K_VOXEL_MAP_ID_SET);
            for existing_info in self.object_info.values() {
                if existing_info.kinematics_type == ObjectKinematicsType::Relative
                    && existing_info.reference_object_id == K_INVALID_OBJECT_ID
                {
                    static_objects_set.insert_id(existing_info.object_id);
                }
            }
            info.object
                .flags
                .inclusion_set
                .remove_set(static_objects_set);
            for existing_info in self.object_info.values_mut() {
                if existing_info.kinematics_type == ObjectKinematicsType::Relative
                    && existing_info.reference_object_id == K_INVALID_OBJECT_ID
                {
                    existing_info
                        .object
                        .flags
                        .inclusion_set
                        .remove_set(static_objects_set);
                }
            }
        }

        for shape in shapes {
            count_primitive_shape_primitives(shape, &mut info.primitive_counts);
        }
        info.object.resize_buffers(info.primitive_counts);
        let mut primitive_indices = PrimitivesCount::default();
        for shape in shapes {
            add_primitive_shape_to_composite_object(
                Pose3::identity(),
                shape,
                padding,
                &mut info.object,
                &mut primitive_indices,
            );
        }
        set_empty_size(&mut info.object.aabb);
        update_aligned_box(self.aabb_padding, &mut info.object);

        self.object_info.insert(object_id, info);
        self.finalize_geometry_change();
        Ok(object_id)
    }

    pub fn remove_relative_object(&mut self, id: ObjectId) -> Status {
        if !self.object_info.contains_key(&id) {
            return Status::new(StatusCode::FailedPrecondition, ErrorMessage::None);
        }
        self.object_ids_assigner.release_id(id);
        self.object_info.remove(&id);
        self.finalize_geometry_change();
        Status::new(StatusCode::Ok, ErrorMessage::None)
    }

    pub fn set_relative_object_pose(
        &mut self,
        id: ObjectId,
        reference_pose_object: Pose3<Scalar>,
    ) -> Status {
        let Some(info) = self.object_info.get_mut(&id) else {
            return Status::new(StatusCode::FailedPrecondition, ErrorMessage::None);
        };
        if info.assembly_id != AssemblyIdAssigner::invalid_id() {
            return Status::new(StatusCode::FailedPrecondition, ErrorMessage::None);
        }

        info.reference_pose_object = reference_pose_object;
        set_empty_size(&mut info.object.aabb);
        update_aligned_box(self.aabb_padding, &mut info.object);

        let relative_pose_index =
            info.object_index - self.object_index_info.relative_objects.pos as i32;
        if relative_pose_index < 0
            || relative_pose_index as usize >= self.relative_object_pose_info.size()
        {
            return Status::new(StatusCode::FailedPrecondition, ErrorMessage::None);
        }
        self.relative_object_pose_info[relative_pose_index as usize].reference_pose_object =
            reference_pose_object;
        Status::new(StatusCode::Ok, ErrorMessage::None)
    }

    pub fn set_aabb_padding(&mut self, padding: Scalar) {
        self.aabb_padding = padding;
    }

    pub fn get_aabb_padding(&self) -> Scalar {
        self.aabb_padding
    }

    pub fn is_valid_assembly(&self, id: AssemblyId) -> bool {
        self.assembly_info.id == id
    }

    pub fn is_valid_object(&self, id: ObjectId) -> bool {
        self.object_info.contains_key(&id)
    }

    pub fn get_object_name(&self, id: ObjectId) -> &str {
        self.object_info
            .get(&id)
            .map_or("", |info| info.name.as_str())
    }

    pub fn get_object_name_from_id_set(&self, set: ObjectIdSet) -> &str {
        if set.count() != 1 {
            return "";
        }
        for (&object_id, info) in &self.object_info {
            if ObjectIdSet::from(object_id) == set {
                return &info.name;
            }
        }
        if K_VOXEL_MAP_ID_SET.overlaps(set) {
            return K_VOXEL_MAP_OBJECT_NAME;
        }
        ""
    }

    pub fn get_object_type_by_name(&self, name: &str) -> ObjectType {
        self.object_info
            .values()
            .find(|info| info.name == name)
            .map_or(ObjectType::Invalid, Self::to_object_type)
    }

    pub fn get_object_type_by_id(&self, id: ObjectId) -> ObjectType {
        self.object_info
            .get(&id)
            .map_or(ObjectType::Invalid, Self::to_object_type)
    }

    pub fn get_object_type_by_set(&self, set: ObjectIdSet) -> ObjectType {
        self.object_info
            .iter()
            .find(|(object_id, _)| ObjectIdSet::from(**object_id) == set)
            .map_or(ObjectType::Invalid, |(_, info)| Self::to_object_type(info))
    }

    pub fn get_object_id(&self, name: &str) -> ObjectId {
        self.object_info
            .iter()
            .find(|(_, info)| info.name == name)
            .map_or(K_INVALID_OBJECT_ID, |(&object_id, _)| object_id)
    }

    pub fn get_object_index_for_name(&self, name: &str) -> i32 {
        self.object_info
            .values()
            .find(|info| info.name == name)
            .map_or(-1, |info| info.object_index)
    }

    pub fn get_object_index_for_id(&self, id: ObjectId) -> i32 {
        self.object_info
            .get(&id)
            .map_or(-1, |info| info.object_index)
    }

    pub fn get_assembly_name(&self, id: AssemblyId) -> &str {
        if id == self.assembly_info.id {
            &self.assembly_info.name
        } else {
            ""
        }
    }

    pub fn get_assembly_id(&self, name: &str) -> AssemblyId {
        if name == self.assembly_info.name {
            self.assembly_info.id
        } else {
            AssemblyIdAssigner::invalid_id()
        }
    }

    pub fn get_object_names_from_set(&self, set: ObjectIdSet) -> Vec<String> {
        let mut names = Vec::new();
        let mut remaining_ids = set;
        for (&object_id, info) in &self.object_info {
            if set.contains(object_id) {
                remaining_ids.remove_id(object_id);
                names.push(info.name.clone());
            }
        }
        if set.overlaps(K_VOXEL_MAP_ID_SET) {
            names.push(K_VOXEL_MAP_OBJECT_NAME.to_owned());
            remaining_ids.remove_set(K_VOXEL_MAP_ID_SET);
        }
        if !remaining_ids.is_empty() {
            names.push(format!(
                "_ObjectIdSet_{}_is_unknown",
                remaining_ids.debug_string()
            ));
        }
        names
    }

    pub fn get_object_set_from_object_names<S>(&self, names: &[S]) -> Result<ObjectIdSet, Status>
    where
        S: AsRef<str>,
    {
        let mut set = ObjectIdSet::empty();
        for name in names {
            let name = name.as_ref();
            let Some((&object_id, _)) = self.object_info.iter().find(|(_, info)| info.name == name)
            else {
                return Err(Status::new(
                    StatusCode::InvalidArgument,
                    ErrorMessage::InvalidObjectName,
                ));
            };
            set.insert_id(object_id);
        }
        Ok(set)
    }

    pub fn mask_connected_objects(&mut self) -> Status {
        let object_ids = self.object_info.keys().copied().collect::<Vec<_>>();
        for object_id in object_ids {
            let Some(object) = self.object_info.get(&object_id) else {
                continue;
            };
            let reachable_set = self
                .connected_object_ids(object.assembly_link_index)
                .into_iter()
                .collect::<ObjectIdSet>();
            let status = self.remove_from_object_inclusion_set(object_id, reachable_set);
            if !status.ok() {
                return status;
            }
        }
        Status::new(StatusCode::Ok, ErrorMessage::None)
    }

    pub fn disable_collision_pair(&mut self, object_a: &str, object_b: &str) -> Status {
        let Some((&object_a_id, object_a_info)) = self
            .object_info
            .iter()
            .find(|(_, info)| info.name == object_a)
        else {
            return Status::new(StatusCode::InvalidArgument, ErrorMessage::UnknownObject);
        };
        let Some((&object_b_id, object_b_info)) = self
            .object_info
            .iter()
            .find(|(_, info)| info.name == object_b)
        else {
            return Status::new(StatusCode::InvalidArgument, ErrorMessage::UnknownObject);
        };
        self.objects_zero.objects[object_a_info.object_index as usize]
            .flags
            .inclusion_set
            .remove_id(object_b_id);
        self.objects_zero.objects[object_b_info.object_index as usize]
            .flags
            .inclusion_set
            .remove_id(object_a_id);
        if let Some(info) = self.object_info.get_mut(&object_a_id) {
            info.object.flags.inclusion_set.remove_id(object_b_id);
        }
        if let Some(info) = self.object_info.get_mut(&object_b_id) {
            info.object.flags.inclusion_set.remove_id(object_a_id);
        }
        Status::new(StatusCode::Ok, ErrorMessage::None)
    }

    pub fn add_to_object_inclusion_set(&mut self, id: ObjectId, set_to_add: ObjectIdSet) -> Status {
        let Some(object_index) = self
            .object_info
            .get(&id)
            .map(|info| info.object_index as usize)
        else {
            return Status::new(StatusCode::InvalidArgument, ErrorMessage::UnknownObject);
        };
        self.objects_zero.objects[object_index]
            .flags
            .inclusion_set
            .insert_set(set_to_add);
        if let Some(info) = self.object_info.get_mut(&id) {
            info.object.flags.inclusion_set.insert_set(set_to_add);
        }
        for raw_id in 0..=K_MAX_VALID_OBJECT_ID.value() {
            let other_id = ObjectId::new(raw_id);
            if other_id == id || !set_to_add.contains(other_id) {
                continue;
            }
            if let Some(other_index) = self
                .object_info
                .get(&other_id)
                .map(|info| info.object_index as usize)
            {
                self.objects_zero.objects[other_index]
                    .flags
                    .inclusion_set
                    .insert_id(id);
            }
            if let Some(other_info) = self.object_info.get_mut(&other_id) {
                other_info.object.flags.inclusion_set.insert_id(id);
            }
        }
        Status::new(StatusCode::Ok, ErrorMessage::None)
    }

    pub fn remove_from_object_inclusion_set(
        &mut self,
        id: ObjectId,
        set_to_remove: ObjectIdSet,
    ) -> Status {
        let Some(object_index) = self
            .object_info
            .get(&id)
            .map(|info| info.object_index as usize)
        else {
            return Status::new(StatusCode::InvalidArgument, ErrorMessage::UnknownObject);
        };
        self.objects_zero.objects[object_index]
            .flags
            .inclusion_set
            .remove_set(set_to_remove);
        if let Some(info) = self.object_info.get_mut(&id) {
            info.object.flags.inclusion_set.remove_set(set_to_remove);
        }
        for raw_id in 0..=K_MAX_VALID_OBJECT_ID.value() {
            let other_id = ObjectId::new(raw_id);
            if other_id == id || !set_to_remove.contains(other_id) {
                continue;
            }
            if let Some(other_index) = self
                .object_info
                .get(&other_id)
                .map(|info| info.object_index as usize)
            {
                self.objects_zero.objects[other_index]
                    .flags
                    .inclusion_set
                    .remove_id(id);
            }
            if let Some(other_info) = self.object_info.get_mut(&other_id) {
                other_info.object.flags.inclusion_set.remove_id(id);
            }
        }
        Status::new(StatusCode::Ok, ErrorMessage::None)
    }

    pub fn get_object_flags(&self, object_id: ObjectId) -> Result<ObjectFlags, Status> {
        self.object_info
            .get(&object_id)
            .map(|info| info.object.flags)
            .ok_or(Status::new(
                StatusCode::InvalidArgument,
                ErrorMessage::UnknownObject,
            ))
    }

    pub fn get_all_object_flags(&self) -> Vec<ObjectFlags> {
        self.object_info
            .values()
            .map(|info| info.object.flags)
            .collect()
    }

    pub fn set_object_flags(&mut self, flags: ObjectFlags) -> Status {
        let Ok(object_id) = crate::get_object_id_from_set(flags.id_set) else {
            return Status::new(
                StatusCode::InvalidArgument,
                ErrorMessage::InvalidObjectIdSet,
            );
        };
        let Some(object_index) = self
            .object_info
            .get(&object_id)
            .map(|info| info.object_index as usize)
        else {
            return Status::new(StatusCode::InvalidArgument, ErrorMessage::UnknownObject);
        };
        if let Some(info) = self.object_info.get_mut(&object_id) {
            info.object.flags.inclusion_set = flags.inclusion_set;
        }
        self.objects_zero.objects[object_index].flags.inclusion_set = flags.inclusion_set;
        Status::new(StatusCode::Ok, ErrorMessage::None)
    }

    pub fn set_all_object_flags(&mut self, flags: &[ObjectFlags]) -> Status {
        for &flag in flags {
            let status = self.set_object_flags(flag);
            if !status.ok() {
                return status;
            }
        }
        Status::new(StatusCode::Ok, ErrorMessage::None)
    }

    pub fn get_filter_debug_string(&self) -> String {
        let mut debug_string = String::new();
        for (&object_id, info) in &self.object_info {
            debug_string.push_str(&format!(
                "name:      {}\nid:        {}\ninclusion: {}\n\n",
                info.name,
                ObjectIdSet::from(object_id).debug_string(),
                info.object.flags.inclusion_set.debug_string()
            ));
        }
        debug_string
    }

    pub fn remove_all_attachments(&mut self) {
        let removed_ids = self
            .object_info
            .iter()
            .filter_map(|(&object_id, info)| {
                (info.kinematics_type == ObjectKinematicsType::Relative
                    && info.reference_object_id != K_INVALID_OBJECT_ID)
                    .then_some(object_id)
            })
            .collect::<Vec<_>>();
        for object_id in removed_ids {
            self.object_ids_assigner.release_id(object_id);
            self.object_info.remove(&object_id);
        }
        self.finalize_geometry_change();
    }

    pub fn remove_all_static_objects(&mut self) {
        let removed_ids = self
            .object_info
            .iter()
            .filter_map(|(&object_id, info)| {
                (info.kinematics_type == ObjectKinematicsType::Relative
                    && info.reference_object_id == K_INVALID_OBJECT_ID)
                    .then_some(object_id)
            })
            .collect::<Vec<_>>();
        for object_id in removed_ids {
            self.object_ids_assigner.release_id(object_id);
            self.object_info.remove(&object_id);
        }
        self.finalize_geometry_change();
    }

    pub fn compute_collisions(
        &self,
        obstacles: &VoxelMapObject<Scalar>,
        coordinates: AssemblyCoordinateView<'_, Scalar>,
        options: &QueryOptions,
        scratch: &mut AssemblyCollisionCheckerScratch<Scalar>,
        result: &mut CollisionResult<Scalar>,
    ) -> Status {
        if coordinates.joint_positions().len() != self.assembly_info.assembly_dof_count {
            return Status::new(
                StatusCode::InvalidArgument,
                ErrorMessage::InputJointVectorSizeWrong,
            );
        }
        if scratch.transformed_objects.objects.size() != self.objects_zero.objects.size()
            || scratch.poses.odom_translation_link.size() != self.objects_zero.objects.size()
            || scratch.poses.odom_rotation_link.size() != self.objects_zero.objects.size()
        {
            return Status::new(StatusCode::InvalidArgument, ErrorMessage::ScratchSizeWrong);
        }
        for index in 0..scratch.transformed_objects.objects.size() {
            if scratch.transformed_objects.objects[index].spheres.size()
                != self.objects_zero.objects[index].spheres.size()
                || scratch.transformed_objects.objects[index].capsules.size()
                    != self.objects_zero.objects[index].capsules.size()
                || scratch.transformed_objects.objects[index].boxes.size()
                    != self.objects_zero.objects[index].boxes.size()
            {
                return Status::new(StatusCode::InvalidArgument, ErrorMessage::ScratchSizeWrong);
            }
        }
        if result.get_object_count() != self.objects_zero.objects.size() {
            return Status::new(StatusCode::InvalidArgument, ErrorMessage::ResultSizeWrong);
        }

        let status = self.compute_poses(coordinates, &mut scratch.poses);
        if !status.is_ok() {
            return status;
        }
        let status = self.transform_objects(scratch);
        if !status.is_ok() {
            return status;
        }
        compute_collisions_impl(obstacles, &scratch.transformed_objects, options, result)
    }

    pub fn compute_poses(
        &self,
        coordinates: AssemblyCoordinateView<'_, Scalar>,
        poses: &mut AssemblyPoses<Scalar>,
    ) -> Status {
        if poses.pose_count() != self.objects_zero.objects.size() {
            return Status::new(StatusCode::InvalidArgument, ErrorMessage::ScratchSizeWrong);
        }
        if self.assembly_info.assembly_link_count > 0 {
            let assembly_range = self.object_index_info.assembly_objects.pos
                ..self.object_index_info.assembly_objects.pos
                    + self.assembly_info.assembly_link_count;
            compute_poses_into_slices(
                &self.assembly_info.assembly_kinematics,
                coordinates,
                &mut poses.odom_translation_link.as_mut_slice()[assembly_range.clone()],
                &mut poses.odom_rotation_link.as_mut_slice()[assembly_range],
            );
        }

        for index in 0..self.relative_object_pose_info.size() {
            let pose_index = self.object_index_info.relative_objects.pos + index;
            let relative_pose = &self.relative_object_pose_info[index];
            if relative_pose.reference_object_result_index == -1 {
                poses.odom_translation_link[pose_index] =
                    relative_pose.reference_pose_object.translation;
                poses.odom_rotation_link[pose_index] =
                    relative_pose.reference_pose_object.rotation_matrix();
            } else {
                let reference_index = relative_pose.reference_object_result_index as usize;
                poses.odom_translation_link[pose_index] = poses.odom_translation_link
                    [reference_index]
                    + poses.odom_rotation_link[reference_index]
                        * relative_pose.reference_pose_object.translation;
                poses.odom_rotation_link[pose_index] = poses.odom_rotation_link[reference_index]
                    * relative_pose.reference_pose_object.rotation_matrix();
            }
        }
        ok_status()
    }

    pub fn transform_objects(
        &self,
        scratch: &mut AssemblyCollisionCheckerScratch<Scalar>,
    ) -> Status {
        if scratch.poses.pose_count() != self.objects_zero.objects.size()
            || scratch.transformed_objects.objects.size() != self.objects_zero.objects.size()
        {
            return Status::new(StatusCode::InvalidArgument, ErrorMessage::ScratchSizeWrong);
        }
        for object_index in 0..scratch.transformed_objects.objects.size() {
            let object_zero = &self.objects_zero.objects[object_index];
            let object = &mut scratch.transformed_objects.objects[object_index];
            object.flags = object_zero.flags;
            if object.flags.inclusion_set.is_empty() {
                continue;
            }
            object.assign_transformed_shape(
                scratch.poses.odom_translation_link[object_index],
                scratch.poses.odom_rotation_link[object_index],
                object_zero,
            );
            set_empty_size(&mut object.aabb);
        }
        update_aligned_boxes(self.aabb_padding, &mut scratch.transformed_objects);
        ok_status()
    }

    pub fn get_objects_at_zero_configuration(&self) -> &CollisionObjects<Scalar> {
        &self.objects_zero
    }

    pub fn get_collision_state_proto(
        &self,
        obstacles: &VoxelMapObject<Scalar>,
        scratch: &AssemblyCollisionCheckerScratch<Scalar>,
        result: &CollisionResult<Scalar>,
    ) -> Result<CollisionStateProto, Status>
    where
        Scalar: ToPrimitive,
    {
        make_collision_state_proto(
            |set| self.get_object_name_from_id_set(set).to_owned(),
            obstacles,
            &scratch.transformed_objects,
            result,
        )
    }

    fn finalize_geometry_change(&mut self) {
        self.objects_zero.objects.resize(self.object_info.len());
        self.object_index_info = ResultIndexInfo::default();
        for info in self.object_info.values() {
            match info.kinematics_type {
                ObjectKinematicsType::Assembly => {
                    self.object_index_info.assembly_objects.size += 1;
                }
                ObjectKinematicsType::Relative => {
                    self.object_index_info.relative_objects.size += 1;
                }
                ObjectKinematicsType::Invalid => panic!("Uninitialized kinematics_type."),
            }
        }
        self.object_index_info.relative_objects.pos = self.object_index_info.assembly_objects.size;
        self.relative_object_pose_info
            .resize(self.object_index_info.relative_objects.size);

        let mut object_index = 0usize;
        for info in self.object_info.values_mut() {
            if info.kinematics_type != ObjectKinematicsType::Assembly {
                continue;
            }
            info.object_index = object_index as i32;
            self.objects_zero.objects[object_index].resize_buffers(info.primitive_counts);
            self.objects_zero.objects[object_index] = info.object.clone();
            object_index += 1;
        }

        let reference_indices = self
            .object_info
            .iter()
            .map(|(&object_id, info)| (object_id, info.object_index))
            .collect::<BTreeMap<_, _>>();

        for info in self.object_info.values_mut() {
            if info.kinematics_type != ObjectKinematicsType::Relative {
                continue;
            }
            info.object_index = object_index as i32;
            self.objects_zero.objects[object_index].resize_buffers(info.primitive_counts);
            self.objects_zero.objects[object_index] = info.object.clone();

            let relative_pose_index = object_index - self.object_index_info.relative_objects.pos;
            self.relative_object_pose_info[relative_pose_index].reference_pose_object =
                info.reference_pose_object;
            self.relative_object_pose_info[relative_pose_index].reference_object_result_index = -1;
            if info.reference_object_id != K_INVALID_OBJECT_ID {
                let reference_index = *reference_indices
                    .get(&info.reference_object_id)
                    .expect("reference object must exist while finalizing geometry");
                self.relative_object_pose_info[relative_pose_index].reference_object_result_index =
                    reference_index;
            }
            object_index += 1;
        }
        set_empty_size(&mut self.objects_zero.aabb);
    }

    fn connected_object_ids(&self, assembly_link_index: i32) -> Vec<ObjectId> {
        let mut object_ids = Vec::new();
        for &connected_index in self
            .assembly_info
            .link_connectivity
            .get_connected_link_indices(assembly_link_index)
        {
            let connected_index = connected_index as i32;
            let Some((&object_id, _)) = self
                .object_info
                .iter()
                .find(|(_, info)| info.assembly_link_index == connected_index)
            else {
                panic!(
                    "Assembly index from connectivity ({}) not found in object_info.",
                    connected_index
                );
            };
            object_ids.push(object_id);
        }
        object_ids
    }

    fn to_object_type(info: &ObjectInfo<Scalar>) -> ObjectType {
        if info.kinematics_type == ObjectKinematicsType::Relative {
            if info.reference_object_id == K_INVALID_OBJECT_ID {
                ObjectType::Static
            } else {
                ObjectType::Attachment
            }
        } else {
            ObjectType::Assembly
        }
    }
}
