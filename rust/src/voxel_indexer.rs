use nalgebra::RealField;
use num_traits::{Bounded, Float, NumCast, PrimInt};

use crate::cc_check_gt;
use crate::cc_check_le;
use crate::eigenmath::Vector3x;
use crate::geometry::AlignedBox;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VoxelIndexer<FloatType, IntType>
where
    FloatType: RealField + Float,
    IntType: nalgebra::Scalar + PrimInt + NumCast + Bounded,
{
    box_: AlignedBox<FloatType>,
    cell_width: FloatType,
    cell_width_inverse: FloatType,
    max_cell: Vector3x<FloatType>,
    _marker: core::marker::PhantomData<IntType>,
}

fn checked_inverse<FloatType>(value: FloatType) -> FloatType
where
    FloatType: RealField + Float,
{
    cc_check_gt!(value, FloatType::zero(), "cell_width must be positive.");
    FloatType::one() / value
}

fn scalar_floor<FloatType>(value: FloatType) -> FloatType
where
    FloatType: RealField + Float,
{
    <FloatType as Float>::floor(value)
}

fn scalar_max<FloatType>(lhs: FloatType, rhs: FloatType) -> FloatType
where
    FloatType: RealField + Float,
{
    <FloatType as Float>::max(lhs, rhs)
}

fn scalar_min<FloatType>(lhs: FloatType, rhs: FloatType) -> FloatType
where
    FloatType: RealField + Float,
{
    <FloatType as Float>::min(lhs, rhs)
}

impl<FloatType, IntType> VoxelIndexer<FloatType, IntType>
where
    FloatType: RealField + Float,
    IntType: nalgebra::Scalar + PrimInt + NumCast + Bounded,
{
    pub fn new(box_: AlignedBox<FloatType>, cell_width: FloatType) -> Self {
        let cell_width_inverse = checked_inverse(cell_width);
        let cell_float = |point: &Vector3x<FloatType>| {
            (point - box_.low) * cell_width_inverse
                + Vector3x::repeat(FloatType::from(0.5).unwrap())
        };
        let max_cell = (cell_float(&box_.high) - Vector3x::repeat(FloatType::from(0.5).unwrap()))
            .map(scalar_floor::<FloatType>);
        let k_max_index_as_float = scalar_max(max_cell[0], scalar_max(max_cell[1], max_cell[2]));
        let k_max_index_as_f64: f64 = NumCast::from(k_max_index_as_float).unwrap();
        cc_check_le!(
            k_max_index_as_float,
            NumCast::from(IntType::max_value()).unwrap(),
            "Too many cells for IntType (kMaxIndexAsFloat: {:.18e})",
            k_max_index_as_f64,
        );
        Self {
            box_,
            cell_width,
            cell_width_inverse,
            max_cell,
            _marker: core::marker::PhantomData,
        }
    }

    pub fn min_cell_width(box_width: Vector3x<FloatType>) -> FloatType {
        let max_index: FloatType = NumCast::from(IntType::max_value()).unwrap();
        let scaled = box_width / max_index;
        scalar_max(scaled[0], scalar_max(scaled[1], scaled[2]))
    }

    fn cell_float(&self, point: &Vector3x<FloatType>) -> Vector3x<FloatType> {
        (point - self.box_.low) * self.cell_width_inverse
            + Vector3x::repeat(FloatType::from(0.5).unwrap())
    }

    pub fn to_cell(&self, point: Vector3x<FloatType>) -> Vector3x<IntType> {
        let clamped = self
            .cell_float(&point)
            .zip_map(&self.max_cell, |value, max_value| {
                scalar_max(scalar_min(value, max_value), FloatType::zero())
            });
        Vector3x::new(
            NumCast::from(scalar_floor(clamped[0])).unwrap(),
            NumCast::from(scalar_floor(clamped[1])).unwrap(),
            NumCast::from(scalar_floor(clamped[2])).unwrap(),
        )
    }

    pub fn to_point(&self, cell: Vector3x<IntType>) -> Vector3x<FloatType> {
        self.box_.low
            + Vector3x::new(
                NumCast::from(cell[0]).unwrap(),
                NumCast::from(cell[1]).unwrap(),
                NumCast::from(cell[2]).unwrap(),
            ) * self.cell_width
    }
}
