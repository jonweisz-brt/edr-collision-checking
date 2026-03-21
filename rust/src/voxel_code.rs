use crate::eigenmath::Vector3x;

pub type VoxelCodeIntCoord = u8;
pub type VoxelCodeValue = u32;

pub struct VoxelCodeTraits;

impl VoxelCodeTraits {
    pub const MIN_CODE: VoxelCodeValue = 0x0;
    pub const MAX_CODE: VoxelCodeValue = 0x00FF_FFFF;
    pub const MIN_COORD: VoxelCodeIntCoord = 0;
    pub const MAX_COORD: VoxelCodeIntCoord = u8::MAX;
}

pub fn voxel_index_to_code(coords: Vector3x<VoxelCodeIntCoord>) -> VoxelCodeValue {
    let mut result = 0_u32;
    for bit in 0..u8::BITS {
        for axis in 0..3 {
            result |= (((coords[axis] >> bit) & 1) as u32) << (bit * 3 + axis as u32);
        }
    }
    result
}

pub fn code_to_voxel_index(code: VoxelCodeValue) -> Vector3x<VoxelCodeIntCoord> {
    let mut coords = Vector3x::new(0_u8, 0_u8, 0_u8);
    for bit in 0..u8::BITS {
        for axis in 0..3 {
            coords[axis] |= (((code >> (bit * 3 + axis as u32)) & 1) as u8) << bit;
        }
    }
    coords
}
