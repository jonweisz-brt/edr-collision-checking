use nalgebra::RealField;
use num_traits::Float;

use crate::cc_check_lt;
use crate::eigenmath::Vector3x;
use crate::object_id::ObjectIdSet;
use crate::options::QueryOptions;
use crate::vector::Vector;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactPointInfo<Scalar>
where
    Scalar: RealField + Float,
{
    pub contact_point_this: Vector3x<Scalar>,
    pub contact_point_other: Vector3x<Scalar>,
    pub normal_this_other: Vector3x<Scalar>,
    pub other_id_set: ObjectIdSet,
}

impl<Scalar> Default for ContactPointInfo<Scalar>
where
    Scalar: RealField + Float,
{
    fn default() -> Self {
        default_contact_point_info()
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MinimumObstacleInfo<Scalar>
where
    Scalar: RealField + Float,
{
    pub center: Vector3x<Scalar>,
    pub has_minimum_distance: bool,
    pub index: i32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct CollisionResult<Scalar>
where
    Scalar: RealField + Float + Default,
{
    query_options: QueryOptions,
    object_count: usize,
    has_collisions: bool,
    object_hits: Vector<ObjectIdSet>,
    object_id_sets: Vector<ObjectIdSet>,
    min_distances: Vector<Scalar>,
    min_distance: Scalar,
    contact_point_info: Vector<ContactPointInfo<Scalar>>,
    min_obstacle_info: MinimumObstacleInfo<Scalar>,
}

fn default_contact_point_info<Scalar>() -> ContactPointInfo<Scalar>
where
    Scalar: RealField + Float,
{
    ContactPointInfo {
        contact_point_this: Vector3x::repeat(Scalar::infinity()),
        contact_point_other: Vector3x::repeat(Scalar::infinity()),
        normal_this_other: Vector3x::zeros(),
        other_id_set: ObjectIdSet::empty(),
    }
}

fn default_minimum_obstacle_info<Scalar>() -> MinimumObstacleInfo<Scalar>
where
    Scalar: RealField + Float,
{
    MinimumObstacleInfo {
        center: Vector3x::zeros(),
        has_minimum_distance: false,
        index: -1,
    }
}

impl<Scalar> Default for CollisionResult<Scalar>
where
    Scalar: RealField + Float + Default,
{
    fn default() -> Self {
        Self {
            query_options: QueryOptions::default(),
            object_count: 0,
            has_collisions: false,
            object_hits: Vector::new(),
            object_id_sets: Vector::new(),
            min_distances: Vector::new(),
            min_distance: Scalar::infinity(),
            contact_point_info: Vector::new(),
            min_obstacle_info: default_minimum_obstacle_info(),
        }
    }
}

impl<Scalar> CollisionResult<Scalar>
where
    Scalar: RealField + Float + Default,
{
    pub fn new(count: usize, options: QueryOptions) -> Self {
        let mut result = Self {
            query_options: options,
            ..Self::default()
        };
        result.allocate(count);
        result
    }

    pub fn allocate(&mut self, count: usize) {
        self.object_count = count;
        self.object_hits.resize(count);
        self.object_id_sets.resize(count);
        self.min_distances.resize(count);
        if self.query_options.computes_contact_points() {
            self.contact_point_info.resize(count);
        } else {
            self.contact_point_info.resize(0);
        }
        self.reset();
    }

    pub const fn memory_is_allocated_for(&self, options: &QueryOptions) -> bool {
        if options.computes_contact_points() {
            self.query_options.computes_contact_points()
        } else {
            true
        }
    }

    pub const fn get_object_count(&self) -> usize {
        self.object_count
    }

    pub fn reset(&mut self) {
        self.min_distance = Scalar::infinity();
        self.has_collisions = false;
        for hits in &mut self.object_hits {
            hits.clear();
        }
        for set in &mut self.object_id_sets {
            set.clear();
        }
        for distance in &mut self.min_distances {
            *distance = Scalar::infinity();
        }
        for info in &mut self.contact_point_info {
            *info = default_contact_point_info();
        }
        self.min_obstacle_info = default_minimum_obstacle_info();
    }

    pub const fn get_has_collisions(&self) -> bool {
        self.has_collisions
    }

    pub fn set_has_collisions(&mut self, value: bool) {
        self.has_collisions = value;
    }

    pub fn get_object_hits(&self, object_index: usize) -> ObjectIdSet {
        self.object_hits[object_index]
    }

    pub fn get_object_hits_mut(&mut self, object_index: usize) -> &mut ObjectIdSet {
        &mut self.object_hits[object_index]
    }

    pub fn get_object_id_set(&self, object_index: usize) -> ObjectIdSet {
        self.object_id_sets[object_index]
    }

    pub fn get_object_id_set_mut(&mut self, object_index: usize) -> &mut ObjectIdSet {
        &mut self.object_id_sets[object_index]
    }

    pub fn get_minimum_distance(&self) -> Scalar {
        self.min_distance
    }

    pub fn set_minimum_distance(&mut self, distance: Scalar) {
        self.min_distance = distance;
    }

    pub fn get_minimum_distance_for(&self, object_index: usize) -> Scalar {
        self.min_distances[object_index]
    }

    pub fn get_minimum_distance_for_mut(&mut self, object_index: usize) -> &mut Scalar {
        &mut self.min_distances[object_index]
    }

    pub fn get_contact_point_info(&self, object_index: usize) -> &ContactPointInfo<Scalar> {
        cc_check_lt!(object_index, self.contact_point_info.size());
        &self.contact_point_info[object_index]
    }

    pub fn get_contact_point_info_mut(
        &mut self,
        object_index: usize,
    ) -> &mut ContactPointInfo<Scalar> {
        cc_check_lt!(object_index, self.contact_point_info.size());
        &mut self.contact_point_info[object_index]
    }

    pub fn get_minimum_obstacle_info(&self) -> &MinimumObstacleInfo<Scalar> {
        &self.min_obstacle_info
    }

    pub fn set_minimum_obstacle_info(&mut self, center: Vector3x<Scalar>, index: i32) {
        self.min_obstacle_info.index = index;
        self.min_obstacle_info.center = center;
        self.min_obstacle_info.has_minimum_distance = true;
    }
}
