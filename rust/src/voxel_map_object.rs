use core::slice;

use nalgebra::RealField;
use num_traits::Float;

use crate::cc_check_lt;
use crate::eigenmath::{Matrix3x, Vector3x};
use crate::geometry::{
    grow_aligned_box_around_sphere, is_inside, set_empty_size, AlignedBox, Sphere,
};
use crate::object_id::{ObjectFlags, ObjectId, K_DEFAULT_VOXEL_MAP_ID, K_VOXEL_MAP_ID_SET};
use crate::voxel_code::{code_to_voxel_index, voxel_index_to_code, VoxelCodeValue};
use crate::voxel_indexer::VoxelIndexer;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VoxelMapNode<Scalar>
where
    Scalar: RealField + Float,
{
    pub code: VoxelCodeValue,
    pub sphere: Sphere<Scalar>,
    pub index: i32,
    pub object_id: ObjectId,
}

impl<Scalar> Default for VoxelMapNode<Scalar>
where
    Scalar: RealField + Float,
{
    fn default() -> Self {
        Self {
            code: 0,
            sphere: Sphere::default(),
            index: 0,
            object_id: K_DEFAULT_VOXEL_MAP_ID,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VoxelMapOptions<Scalar>
where
    Scalar: RealField + Float,
{
    pub cell_width: Scalar,
    pub use_voxel_code: bool,
    pub max_sphere_radius: Scalar,
}

impl<Scalar> Default for VoxelMapOptions<Scalar>
where
    Scalar: RealField + Float,
{
    fn default() -> Self {
        Self {
            cell_width: Scalar::from(0.02).unwrap(),
            use_voxel_code: true,
            max_sphere_radius: Scalar::from(0.2).unwrap(),
        }
    }
}

pub struct VoxelRange<'a, Scalar>
where
    Scalar: RealField + Float,
{
    slice: &'a [VoxelMapNode<Scalar>],
}

impl<'a, Scalar> VoxelRange<'a, Scalar>
where
    Scalar: RealField + Float,
{
    fn new(slice: &'a [VoxelMapNode<Scalar>]) -> Self {
        Self { slice }
    }
}

impl<'a, Scalar> IntoIterator for VoxelRange<'a, Scalar>
where
    Scalar: RealField + Float,
{
    type Item = &'a VoxelMapNode<Scalar>;
    type IntoIter = slice::Iter<'a, VoxelMapNode<Scalar>>;

    fn into_iter(self) -> Self::IntoIter {
        self.slice.iter()
    }
}

pub struct InBoxVoxelRange<'a, Scalar>
where
    Scalar: RealField + Float,
{
    box_: AlignedBox<Scalar>,
    slice: &'a [VoxelMapNode<Scalar>],
}

pub struct InBoxVoxelRangeIterator<'a, Scalar>
where
    Scalar: RealField + Float,
{
    box_: AlignedBox<Scalar>,
    slice: &'a [VoxelMapNode<Scalar>],
    index: usize,
}

impl<'a, Scalar> InBoxVoxelRange<'a, Scalar>
where
    Scalar: RealField + Float,
{
    fn new(box_: AlignedBox<Scalar>, slice: &'a [VoxelMapNode<Scalar>]) -> Self {
        Self { box_, slice }
    }
}

impl<'a, Scalar> Iterator for InBoxVoxelRangeIterator<'a, Scalar>
where
    Scalar: RealField + Float,
{
    type Item = &'a VoxelMapNode<Scalar>;

    fn next(&mut self) -> Option<Self::Item> {
        while self.index < self.slice.len() {
            let current = &self.slice[self.index];
            self.index += 1;
            if is_inside(&self.box_, &current.sphere.center) {
                return Some(current);
            }
        }
        None
    }
}

impl<'a, Scalar> IntoIterator for InBoxVoxelRange<'a, Scalar>
where
    Scalar: RealField + Float,
{
    type Item = &'a VoxelMapNode<Scalar>;
    type IntoIter = InBoxVoxelRangeIterator<'a, Scalar>;

    fn into_iter(self) -> Self::IntoIter {
        InBoxVoxelRangeIterator {
            box_: self.box_,
            slice: self.slice,
            index: 0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct VoxelMapObject<Scalar>
where
    Scalar: RealField + Float,
{
    query_structures_are_valid: bool,
    options: VoxelMapOptions<Scalar>,
    flags: ObjectFlags,
    capacity_limit: usize,
    nodes: Vec<VoxelMapNode<Scalar>>,
    bounding_box: AlignedBox<Scalar>,
    voxel_indexer: Option<VoxelIndexer<Scalar, u8>>,
}

impl<Scalar> Default for VoxelMapObject<Scalar>
where
    Scalar: RealField + Float,
{
    fn default() -> Self {
        Self {
            query_structures_are_valid: true,
            options: VoxelMapOptions::default(),
            flags: ObjectFlags {
                id_set: K_VOXEL_MAP_ID_SET,
                inclusion_set: !K_VOXEL_MAP_ID_SET,
            },
            capacity_limit: 0,
            nodes: Vec::new(),
            bounding_box: AlignedBox {
                low: Vector3x::zeros(),
                high: Vector3x::zeros(),
            },
            voxel_indexer: None,
        }
    }
}

impl<Scalar> VoxelMapObject<Scalar>
where
    Scalar: RealField + Float,
{
    pub fn resize_buffers(&mut self, size: usize) {
        self.capacity_limit = size;
        self.nodes = Vec::with_capacity(size);
        self.query_structures_are_valid = true;
        self.reset();
    }

    pub fn copy_from(&mut self, other: &Self) {
        self.query_structures_are_valid = other.query_structures_are_valid;
        self.options = other.options;
        self.flags = other.flags;
        self.capacity_limit = other.capacity_limit;
        self.nodes = other.nodes.clone();
        self.bounding_box = other.bounding_box;
        self.voxel_indexer = other.voxel_indexer;
    }

    pub fn update_query_structures(&mut self, options: VoxelMapOptions<Scalar>) {
        self.query_structures_are_valid = true;
        self.reset();
        self.options = options;
        if self.nodes.is_empty() {
            return;
        }

        if options.use_voxel_code {
            set_empty_size(&mut self.bounding_box);
            for node in &self.nodes {
                grow_aligned_box_around_sphere(&node.sphere, &mut self.bounding_box);
            }
            let min_voxel_size = VoxelIndexer::<Scalar, u8>::min_cell_width(
                self.bounding_box.high - self.bounding_box.low,
            );
            let cell_width = <Scalar as Float>::max(min_voxel_size, self.options.cell_width);
            let indexer = VoxelIndexer::new(self.bounding_box, cell_width);
            for node in &mut self.nodes {
                node.code = voxel_index_to_code(indexer.to_cell(node.sphere.center));
            }
            self.nodes.sort_by_key(|node| node.code);
            self.voxel_indexer = Some(indexer);
        } else {
            self.voxel_indexer = None;
        }
    }

    pub fn size(&self) -> usize {
        self.nodes.len()
    }

    pub fn capacity(&self) -> usize {
        self.capacity_limit
    }

    pub fn add_sphere(&mut self, sphere: Sphere<Scalar>, index: i32) {
        cc_check_lt!(self.nodes.len(), self.capacity_limit);
        self.nodes.push(VoxelMapNode {
            code: 0,
            sphere,
            index,
            object_id: K_DEFAULT_VOXEL_MAP_ID,
        });
        self.query_structures_are_valid = false;
    }

    pub fn add_sphere_with_id(
        &mut self,
        center: Vector3x<Scalar>,
        radius: Scalar,
        index: i32,
        id: ObjectId,
    ) {
        cc_check_lt!(self.nodes.len(), self.capacity_limit);
        self.nodes.push(VoxelMapNode {
            code: 0,
            sphere: Sphere { center, radius },
            index,
            object_id: id,
        });
        self.query_structures_are_valid = false;
    }

    pub fn add_sphere_from_slice(
        &mut self,
        center: &[Scalar],
        radius: Scalar,
        index: i32,
        id: ObjectId,
    ) {
        self.add_sphere_with_id(
            Vector3x::new(center[0], center[1], center[2]),
            radius,
            index,
            id,
        );
    }

    pub fn transform_spheres(&mut self, translation: Vector3x<Scalar>, rotation: Matrix3x<Scalar>) {
        for node in &mut self.nodes {
            node.sphere.center = translation + rotation * node.sphere.center;
        }
        self.query_structures_are_valid = false;
    }

    pub fn flags(&self) -> &ObjectFlags {
        &self.flags
    }

    pub fn flags_mut(&mut self) -> &mut ObjectFlags {
        &mut self.flags
    }

    pub fn get_in_box_voxel_range(&self, box_: AlignedBox<Scalar>) -> InBoxVoxelRange<'_, Scalar> {
        if self.nodes.is_empty() {
            return InBoxVoxelRange::new(box_, &[]);
        }

        if !self.options.use_voxel_code || !self.query_structures_are_valid {
            let enlarged_box = AlignedBox {
                low: box_.low - Vector3x::repeat(self.options.max_sphere_radius),
                high: box_.high + Vector3x::repeat(self.options.max_sphere_radius),
            };
            return InBoxVoxelRange::new(enlarged_box, &self.nodes);
        }

        let enlarged_box = AlignedBox {
            low: (box_.low - Vector3x::repeat(self.options.max_sphere_radius))
                .zip_map(&self.bounding_box.low, |value, bound| {
                    <Scalar as Float>::max(value, bound)
                }),
            high: (box_.high + Vector3x::repeat(self.options.max_sphere_radius))
                .zip_map(&self.bounding_box.high, |value, bound| {
                    <Scalar as Float>::min(value, bound)
                }),
        };
        let indexer = self.voxel_indexer.as_ref().unwrap();
        let low_cell = indexer.to_cell(enlarged_box.low);
        let high_cell = indexer.to_cell(enlarged_box.high);
        let code_low = voxel_index_to_code(low_cell);
        let code_high = voxel_index_to_code(high_cell);
        let index_low = self.nodes.partition_point(|node| node.code < code_low);
        let index_end = self.nodes.partition_point(|node| node.code <= code_high);
        InBoxVoxelRange::new(enlarged_box, &self.nodes[index_low..index_end])
    }

    pub fn get_voxel_range(&self) -> VoxelRange<'_, Scalar> {
        VoxelRange::new(&self.nodes)
    }

    fn reset(&mut self) {
        self.bounding_box.low.fill(Scalar::zero());
        self.bounding_box.high.fill(Scalar::zero());
        self.voxel_indexer = None;
    }

    pub fn decode(&self, code: VoxelCodeValue) -> Vector3x<Scalar> {
        self.voxel_indexer
            .as_ref()
            .unwrap()
            .to_point(code_to_voxel_index(code))
    }
}
