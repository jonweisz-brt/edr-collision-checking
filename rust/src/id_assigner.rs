use std::collections::HashSet;
use std::hash::Hash;

use crate::assembly_id::AssemblyId;
use crate::cc_check;
use crate::object_id::{ObjectId, K_INVALID_OBJECT_ID, K_MAX_VALID_OBJECT_ID_FOR_ASSIGNMENT};

pub trait IdAssignerTraits {
    type IdType: Copy + Eq + Hash;

    const INVALID_ID: Self::IdType;
    const MIN_VALID_ID: Self::IdType;
    const MAX_VALID_ID: Self::IdType;

    fn step(id: Self::IdType) -> Self::IdType;
    fn number_of_ids() -> usize;
}

#[derive(Clone, Debug)]
pub struct IdAssigner<T: IdAssignerTraits> {
    next_id: T::IdType,
    assigned_ids: HashSet<T::IdType>,
}

impl<T: IdAssignerTraits> Default for IdAssigner<T> {
    fn default() -> Self {
        Self {
            next_id: T::MIN_VALID_ID,
            assigned_ids: HashSet::new(),
        }
    }
}

impl<T: IdAssignerTraits> IdAssigner<T> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn invalid_id() -> T::IdType {
        T::INVALID_ID
    }

    pub fn max_valid_id() -> T::IdType {
        T::MAX_VALID_ID
    }

    pub fn number_of_ids() -> usize {
        T::number_of_ids()
    }

    pub fn get_free_id(&mut self) -> T::IdType {
        if self.num_free_ids() == 0 {
            return T::INVALID_ID;
        }

        let id = self.next_id;
        self.assigned_ids.insert(id);

        if self.num_free_ids() == 0 {
            return id;
        }

        while self.assigned_ids.contains(&self.next_id) {
            self.next_id = T::step(self.next_id);
        }

        id
    }

    pub fn release_id(&mut self, id: T::IdType) {
        let erased = self.assigned_ids.remove(&id);
        cc_check!(erased, "Trying to release id that hasn't been assigned.");
    }

    pub fn num_free_ids(&self) -> usize {
        T::number_of_ids() - self.assigned_ids.len()
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ObjectIdAssignerTraits;

impl IdAssignerTraits for ObjectIdAssignerTraits {
    type IdType = ObjectId;

    const INVALID_ID: Self::IdType = K_INVALID_OBJECT_ID;
    const MIN_VALID_ID: Self::IdType = ObjectId::new_unchecked(0);
    const MAX_VALID_ID: Self::IdType = K_MAX_VALID_OBJECT_ID_FOR_ASSIGNMENT;

    fn step(id: Self::IdType) -> Self::IdType {
        if id == Self::MAX_VALID_ID {
            Self::MIN_VALID_ID
        } else {
            id + ObjectId::new(1)
        }
    }

    fn number_of_ids() -> usize {
        (Self::MAX_VALID_ID.value() - Self::MIN_VALID_ID.value() + 1) as usize
    }
}

pub type ObjectIdAssigner = IdAssigner<ObjectIdAssignerTraits>;

#[derive(Clone, Copy, Debug, Default)]
pub struct AssemblyIdAssignerTraits;

impl IdAssignerTraits for AssemblyIdAssignerTraits {
    type IdType = AssemblyId;

    const INVALID_ID: Self::IdType = AssemblyId::new(u8::MAX);
    const MIN_VALID_ID: Self::IdType = AssemblyId::new(0);
    const MAX_VALID_ID: Self::IdType = AssemblyId::new(u8::MAX - 1);

    fn step(id: Self::IdType) -> Self::IdType {
        if id == Self::MAX_VALID_ID {
            Self::MIN_VALID_ID
        } else {
            id + AssemblyId::new(1)
        }
    }

    fn number_of_ids() -> usize {
        (Self::MAX_VALID_ID.value() - Self::MIN_VALID_ID.value() + 1) as usize
    }
}

pub type AssemblyIdAssigner = IdAssigner<AssemblyIdAssignerTraits>;
