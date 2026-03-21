use core::fmt;

use crate::object_id::ObjectIdSet;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum QueryType {
    Invalid,
    #[default]
    IsCollisionFree,
    ComputeObjectDistances,
    ComputeContactPoints,
}

impl QueryType {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Invalid => "kInvalid",
            Self::IsCollisionFree => "kIsCollisionFree",
            Self::ComputeObjectDistances => "kComputeObjectDistances",
            Self::ComputeContactPoints => "kComputeContactPoints",
        }
    }

    pub const fn is_collision_free(self) -> bool {
        matches!(self, Self::IsCollisionFree)
    }

    pub const fn computes_object_distances(self) -> bool {
        matches!(
            self,
            Self::ComputeObjectDistances | Self::ComputeContactPoints
        )
    }

    pub const fn computes_contact_points(self) -> bool {
        matches!(self, Self::ComputeContactPoints)
    }
}

impl fmt::Display for QueryType {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct QueryOptions {
    query_type: QueryType,
    exclusion_set: ObjectIdSet,
    batch_early_exit_ok: bool,
}

impl Default for QueryOptions {
    fn default() -> Self {
        Self {
            query_type: QueryType::IsCollisionFree,
            exclusion_set: ObjectIdSet::empty(),
            batch_early_exit_ok: false,
        }
    }
}

impl QueryOptions {
    pub fn new() -> Self {
        Self::default()
    }

    pub const fn get_type(&self) -> QueryType {
        self.query_type
    }

    pub const fn is_collision_free_query(&self) -> bool {
        self.query_type.is_collision_free()
    }

    pub const fn computes_object_distances(&self) -> bool {
        self.query_type.computes_object_distances()
    }

    pub const fn computes_contact_points(&self) -> bool {
        self.query_type.computes_contact_points()
    }

    pub fn set_type(&mut self, query_type: QueryType) -> &mut Self {
        self.query_type = query_type;
        self
    }

    pub const fn get_exclusion_set(&self) -> ObjectIdSet {
        self.exclusion_set
    }

    pub fn set_exclusion_set(&mut self, set: ObjectIdSet) -> &mut Self {
        self.exclusion_set = set;
        self
    }

    pub const fn get_batch_early_exit_ok(&self) -> bool {
        self.batch_early_exit_ok
    }

    pub fn set_batch_early_exit_ok(&mut self, ok: bool) -> &mut Self {
        self.batch_early_exit_ok = ok;
        self
    }

    pub fn debug_string(&self) -> String {
        to_string_query_options(self)
    }
}

impl fmt::Display for QueryOptions {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.debug_string())
    }
}

pub fn to_string_query_options(options: &QueryOptions) -> String {
    format!(
        "type: {}; exclusion_set: {}; batch_early_exit_ok: {}",
        options.get_type(),
        options.get_exclusion_set().debug_string(),
        if options.get_batch_early_exit_ok() {
            1
        } else {
            0
        }
    )
}
