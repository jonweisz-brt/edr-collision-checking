use core::fmt;
use core::iter::FromIterator;
use core::ops::{BitAnd, BitAndAssign, BitOr, BitOrAssign, BitXor, BitXorAssign, Not};

use crate::status::{ErrorMessage, Status, StatusCode};
use crate::typed_id_int::TypedIdInt;

pub type ObjectId = TypedIdInt<u32>;

#[derive(Clone, Copy, Default, PartialEq, Eq, Hash)]
pub struct ObjectIdSet {
    set: u64,
}

impl ObjectIdSet {
    pub const INVALID_ID: ObjectId = ObjectId::new(64);
    pub const MAX_VALID_ID: ObjectId = ObjectId::new(63);

    pub const fn empty() -> Self {
        Self { set: 0 }
    }

    pub const fn all() -> Self {
        Self { set: u64::MAX }
    }

    pub const fn new(set: u64) -> Self {
        Self { set }
    }

    pub fn from_id(id: ObjectId) -> Self {
        Self { set: id_mask(id) }
    }

    pub fn contains(self, id: ObjectId) -> bool {
        bit_for_id(id).is_some_and(|bit| (self.set & bit) != 0)
    }

    pub const fn overlaps(self, other: Self) -> bool {
        (self.set & other.set) != 0
    }

    pub const fn is_empty(self) -> bool {
        self.set == 0
    }

    pub const fn count(self) -> usize {
        self.set.count_ones() as usize
    }

    pub fn insert_id(&mut self, id: ObjectId) -> &mut Self {
        self.set |= id_mask(id);
        self
    }

    pub fn insert_set(&mut self, other: Self) -> &mut Self {
        self.set |= other.set;
        self
    }

    pub fn insert_ids<I>(&mut self, ids: I) -> &mut Self
    where
        I: IntoIterator<Item = ObjectId>,
    {
        for id in ids {
            self.insert_id(id);
        }
        self
    }

    pub fn remove_id(&mut self, id: ObjectId) -> &mut Self {
        self.set &= !id_mask(id);
        self
    }

    pub fn remove_set(&mut self, other: Self) -> &mut Self {
        self.set &= !other.set;
        self
    }

    pub fn clear(&mut self) -> &mut Self {
        self.set = 0;
        self
    }

    pub const fn as_set_type(self) -> u64 {
        self.set
    }

    pub fn debug_string(self) -> String {
        format!("{:064b}", self.set)
    }
}

impl fmt::Debug for ObjectIdSet {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.debug_string())
    }
}

impl fmt::Display for ObjectIdSet {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.debug_string())
    }
}

impl From<u64> for ObjectIdSet {
    fn from(set: u64) -> Self {
        Self::new(set)
    }
}

impl From<ObjectId> for ObjectIdSet {
    fn from(id: ObjectId) -> Self {
        Self::from_id(id)
    }
}

impl FromIterator<ObjectId> for ObjectIdSet {
    fn from_iter<T: IntoIterator<Item = ObjectId>>(iter: T) -> Self {
        let mut set = Self::empty();
        set.insert_ids(iter);
        set
    }
}

impl BitAndAssign for ObjectIdSet {
    fn bitand_assign(&mut self, rhs: Self) {
        self.set &= rhs.set;
    }
}

impl BitOrAssign for ObjectIdSet {
    fn bitor_assign(&mut self, rhs: Self) {
        self.set |= rhs.set;
    }
}

impl BitXorAssign for ObjectIdSet {
    fn bitxor_assign(&mut self, rhs: Self) {
        self.set ^= rhs.set;
    }
}

impl BitAnd for ObjectIdSet {
    type Output = Self;

    fn bitand(self, rhs: Self) -> Self::Output {
        Self::new(self.set & rhs.set)
    }
}

impl BitOr for ObjectIdSet {
    type Output = Self;

    fn bitor(self, rhs: Self) -> Self::Output {
        Self::new(self.set | rhs.set)
    }
}

impl BitXor for ObjectIdSet {
    type Output = Self;

    fn bitxor(self, rhs: Self) -> Self::Output {
        Self::new(self.set ^ rhs.set)
    }
}

impl Not for ObjectIdSet {
    type Output = Self;

    fn not(self) -> Self::Output {
        Self::new(!self.set)
    }
}

pub const K_INVALID_OBJECT_ID: ObjectId = ObjectIdSet::INVALID_ID;
pub const K_MAX_VALID_OBJECT_ID: ObjectId = ObjectIdSet::MAX_VALID_ID;
pub const K_VOXEL_MAP_ID_COUNT: usize = 8;
pub const K_VOXEL_MAP_IDS: [ObjectId; K_VOXEL_MAP_ID_COUNT] = [
    ObjectId::new(56),
    ObjectId::new(57),
    ObjectId::new(58),
    ObjectId::new(59),
    ObjectId::new(60),
    ObjectId::new(61),
    ObjectId::new(62),
    ObjectId::new(63),
];
pub const K_MIN_VOXEL_MAP_ID: ObjectId = K_VOXEL_MAP_IDS[0];
pub const K_MAX_VOXEL_MAP_ID: ObjectId = K_VOXEL_MAP_IDS[K_VOXEL_MAP_ID_COUNT - 1];
pub const K_DEFAULT_VOXEL_MAP_ID: ObjectId = K_MIN_VOXEL_MAP_ID;
pub const K_MAX_VALID_OBJECT_ID_FOR_ASSIGNMENT: ObjectId = ObjectId::new(55);
pub const K_VOXEL_MAP_ID_SET: ObjectIdSet = ObjectIdSet::new(0xFF00_0000_0000_0000);
pub const K_MAX_OBJECT_COUNT: usize = 56;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct ObjectFlags {
    pub id_set: ObjectIdSet,
    pub inclusion_set: ObjectIdSet,
}

pub const fn should_check_pair(object_a: ObjectFlags, object_b: ObjectFlags) -> bool {
    object_a.inclusion_set.overlaps(object_b.id_set)
        && object_b.inclusion_set.overlaps(object_a.id_set)
}

pub fn try_get_object_id_from_set(id_set: ObjectIdSet, id: &mut ObjectId) -> bool {
    if id_set.count() != 1 {
        return false;
    }
    *id = ObjectId::new(id_set.as_set_type().trailing_zeros());
    true
}

pub fn get_object_id_from_set(id_set: ObjectIdSet) -> Result<ObjectId, Status> {
    let mut id = ObjectId::default();
    if !try_get_object_id_from_set(id_set, &mut id) {
        return Err(Status::new(
            StatusCode::FailedPrecondition,
            ErrorMessage::InvalidObjectIdSet,
        ));
    }
    Ok(id)
}

fn bit_for_id(id: ObjectId) -> Option<u64> {
    (id.value() <= K_MAX_VALID_OBJECT_ID.value()).then(|| 1_u64 << id.value())
}

fn id_mask(id: ObjectId) -> u64 {
    bit_for_id(id).expect("ObjectId out of range")
}
