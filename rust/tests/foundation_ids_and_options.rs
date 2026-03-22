use std::collections::HashSet;
use std::fmt::Debug;
use std::hash::Hash;
use std::panic::{self, UnwindSafe};

use collision_checking::object_id::try_get_object_id_from_set;
use collision_checking::{
    get_object_id_from_set, should_check_pair, AssemblyId, AssemblyIdAssigner,
    CollisionMaskingPolicy, DebugOptions, ErrorMessage, ModelOptions, ObjectFlags, ObjectId,
    ObjectIdAssigner, ObjectIdSet, QueryOptions, QueryType, StatusCode, K_DEFAULT_VOXEL_MAP_ID,
    K_INVALID_OBJECT_ID, K_MAX_OBJECT_COUNT, K_MAX_VALID_OBJECT_ID_FOR_ASSIGNMENT,
    K_MAX_VOXEL_MAP_ID, K_MIN_VOXEL_MAP_ID, K_VOXEL_MAP_IDS, K_VOXEL_MAP_ID_COUNT,
    K_VOXEL_MAP_ID_SET,
};

fn panic_message<F>(f: F) -> String
where
    F: FnOnce() + UnwindSafe,
{
    match panic::catch_unwind(f) {
        Ok(()) => String::new(),
        Err(payload) => {
            if let Some(message) = payload.downcast_ref::<String>() {
                message.clone()
            } else if let Some(message) = payload.downcast_ref::<&str>() {
                (*message).to_owned()
            } else {
                "<non-string panic>".to_owned()
            }
        }
    }
}

trait AssignerCase: Sized {
    type Id: Copy + Eq + Hash + Debug;

    fn make() -> Self;
    fn get_free_id(&mut self) -> Self::Id;
    fn release_id(&mut self, id: Self::Id);
    fn num_free_ids(&self) -> usize;
    fn invalid_id() -> Self::Id;
    fn number_of_ids() -> usize;
    fn assert_valid_id(id: Self::Id);
}

impl AssignerCase for ObjectIdAssigner {
    type Id = ObjectId;

    fn make() -> Self {
        Self::new()
    }

    fn get_free_id(&mut self) -> Self::Id {
        Self::get_free_id(self)
    }

    fn release_id(&mut self, id: Self::Id) {
        Self::release_id(self, id)
    }

    fn num_free_ids(&self) -> usize {
        Self::num_free_ids(self)
    }

    fn invalid_id() -> Self::Id {
        K_INVALID_OBJECT_ID
    }

    fn number_of_ids() -> usize {
        Self::number_of_ids()
    }

    fn assert_valid_id(id: Self::Id) {
        for voxel_id in K_VOXEL_MAP_IDS {
            assert_ne!(id, voxel_id);
        }
    }
}

impl AssignerCase for AssemblyIdAssigner {
    type Id = AssemblyId;

    fn make() -> Self {
        Self::new()
    }

    fn get_free_id(&mut self) -> Self::Id {
        Self::get_free_id(self)
    }

    fn release_id(&mut self, id: Self::Id) {
        Self::release_id(self, id)
    }

    fn num_free_ids(&self) -> usize {
        Self::num_free_ids(self)
    }

    fn invalid_id() -> Self::Id {
        AssemblyId::new(u8::MAX)
    }

    fn number_of_ids() -> usize {
        Self::number_of_ids()
    }

    fn assert_valid_id(_id: Self::Id) {}
}

fn assert_all_assignments<T>()
where
    T: AssignerCase,
{
    let mut assigner = T::make();
    assert_eq!(assigner.num_free_ids(), T::number_of_ids());

    let mut ids = Vec::new();
    let mut id_set = HashSet::new();

    for index in 0..T::number_of_ids() {
        let id = assigner.get_free_id();
        assert_ne!(id, T::invalid_id());
        T::assert_valid_id(id);
        assert_eq!(assigner.num_free_ids(), T::number_of_ids() - index - 1);
        assert!(id_set.insert(id));
        ids.push(id);
    }

    assert_eq!(assigner.get_free_id(), T::invalid_id());
    assert_eq!(assigner.num_free_ids(), 0);

    for id in ids {
        assigner.release_id(id);
    }
    assert_eq!(assigner.num_free_ids(), T::number_of_ids());
}

fn assert_use_all_free_then_get_valid_id<T>()
where
    T: AssignerCase,
{
    let mut assigner = T::make();
    let mut ids = Vec::with_capacity(assigner.num_free_ids());

    while assigner.num_free_ids() > 0 {
        let id = assigner.get_free_id();
        assert_ne!(id, T::invalid_id());
        ids.push(id);
    }

    assert_eq!(assigner.get_free_id(), T::invalid_id());
    assert_eq!(assigner.num_free_ids(), 0);

    let released_id = *ids.last().unwrap();
    assigner.release_id(released_id);
    let id = assigner.get_free_id();
    assert_eq!(id, released_id);
}

#[test]
fn object_id_set_contains_and_constants_work() {
    let mut set = ObjectIdSet::empty();
    assert!(set.is_empty());
    assert!(!set.contains(ObjectId::new(5)));

    set.insert_id(ObjectId::new(5));
    assert!(set.contains(ObjectId::new(5)));
    assert!(!set.contains(ObjectId::new(3)));

    set.insert_set(ObjectIdSet::new(0b11));
    assert!(set.contains(ObjectId::new(0)));
    assert!(set.contains(ObjectId::new(1)));

    assert_eq!(K_VOXEL_MAP_IDS.len(), K_VOXEL_MAP_ID_COUNT);
    assert_eq!(K_DEFAULT_VOXEL_MAP_ID, K_MIN_VOXEL_MAP_ID);
    assert_eq!(
        K_MAX_VOXEL_MAP_ID,
        K_VOXEL_MAP_IDS[K_VOXEL_MAP_ID_COUNT - 1]
    );
    assert_eq!(K_MAX_OBJECT_COUNT, K_MIN_VOXEL_MAP_ID.value() as usize);
    assert_eq!(K_MAX_VALID_OBJECT_ID_FOR_ASSIGNMENT, ObjectId::new(55));
    assert_eq!(K_VOXEL_MAP_ID_SET.count(), K_VOXEL_MAP_ID_COUNT);
}

#[test]
fn object_id_set_clear_overlaps_remove_and_bit_ops_work() {
    let mut set = ObjectIdSet::new(0xF);
    assert!(!set.is_empty());
    set.clear();
    assert!(set.is_empty());

    assert!(!set.overlaps(ObjectIdSet::new(0b11)));
    assert!(!set.overlaps(ObjectIdSet::new(0b00)));

    set.insert_set(ObjectIdSet::new(0b11));
    assert!(set.overlaps(ObjectIdSet::new(0b11)));
    assert!(set.overlaps(ObjectIdSet::new(0b10)));
    assert!(set.overlaps(ObjectIdSet::new(0b01)));
    assert!(!set.overlaps(ObjectIdSet::new(0b100)));

    let mut set = ObjectIdSet::empty();
    set.remove_set(ObjectIdSet::new(0b11));
    assert!(set.is_empty());

    set.insert_set(ObjectIdSet::new(0b11));
    set.remove_set(ObjectIdSet::new(0b100));
    assert_eq!(set, ObjectIdSet::new(0b11));
    set.remove_set(ObjectIdSet::new(0b10));
    assert_eq!(set, ObjectIdSet::new(0b01));
    set.remove_set(ObjectIdSet::new(0b01));
    assert_eq!(set, ObjectIdSet::new(0b00));

    assert_eq!(
        ObjectIdSet::new(0b10) | ObjectIdSet::new(0b01),
        ObjectIdSet::new(0b11)
    );
    assert_eq!(
        ObjectIdSet::new(0b10) & ObjectIdSet::new(0b01),
        ObjectIdSet::new(0b00)
    );
    assert_eq!(
        ObjectIdSet::new(0b11) & ObjectIdSet::new(0b01),
        ObjectIdSet::new(0b01)
    );
    assert_eq!(
        ObjectIdSet::new(0b11) ^ ObjectIdSet::new(0b01),
        ObjectIdSet::new(0b10)
    );
    assert_eq!(
        ObjectIdSet::new(0b10) ^ ObjectIdSet::new(0b01),
        ObjectIdSet::new(0b11)
    );
}

#[test]
fn object_id_from_singleton_set_roundtrips() {
    for raw_id in 0..64 {
        let id = ObjectId::new(raw_id);
        let set = ObjectIdSet::from_id(id);
        assert_eq!(get_object_id_from_set(set).unwrap(), id);

        let mut roundtrip = ObjectId::new(0);
        assert!(try_get_object_id_from_set(set, &mut roundtrip));
        assert_eq!(roundtrip, id);
    }

    let error = get_object_id_from_set(ObjectIdSet::new(3)).unwrap_err();
    assert_eq!(error.code(), StatusCode::FailedPrecondition);
    assert_eq!(error.message_enum(), ErrorMessage::InvalidObjectIdSet);

    let mut id = ObjectId::new(0);
    assert!(!try_get_object_id_from_set(ObjectIdSet::new(3), &mut id));
}

#[test]
fn object_id_set_count_and_pair_filtering_work() {
    let mut set = ObjectIdSet::empty();
    assert_eq!(set.count(), 0);
    set.insert_id(ObjectId::new(1));
    assert_eq!(set.count(), 1);
    set.insert_id(ObjectId::new(1));
    assert_eq!(set.count(), 1);
    set.insert_id(ObjectId::new(5));
    assert_eq!(set.count(), 2);

    let mut flags_a = ObjectFlags::default();
    let mut flags_b = ObjectFlags::default();

    flags_a.id_set = ObjectIdSet::from_id(ObjectId::new(0));
    flags_a.inclusion_set = ObjectIdSet::new(0b1111);
    flags_b.id_set = ObjectIdSet::from_id(ObjectId::new(1));
    flags_b.inclusion_set = ObjectIdSet::new(0b1111);
    assert!(should_check_pair(flags_a, flags_b));

    flags_a.id_set = ObjectIdSet::from_id(ObjectId::new(0));
    flags_a.inclusion_set = ObjectIdSet::new(0b100);
    flags_b.id_set = ObjectIdSet::from_id(ObjectId::new(1));
    flags_b.inclusion_set = ObjectIdSet::new(0b1111);
    assert!(!should_check_pair(flags_a, flags_b));

    flags_b.id_set = ObjectIdSet::from_id(ObjectId::new(0));
    flags_b.inclusion_set = ObjectIdSet::new(0b100);
    flags_a.id_set = ObjectIdSet::from_id(ObjectId::new(1));
    flags_a.inclusion_set = ObjectIdSet::new(0b1111);
    assert!(!should_check_pair(flags_a, flags_b));

    flags_b.id_set = ObjectIdSet::from_id(ObjectId::new(0));
    flags_b.inclusion_set = ObjectIdSet::new(0b100);
    flags_a.id_set = ObjectIdSet::from_id(ObjectId::new(1));
    flags_a.inclusion_set = ObjectIdSet::new(0b1000);
    assert!(!should_check_pair(flags_a, flags_b));
}

#[test]
fn id_assigners_cover_all_assignments() {
    assert_all_assignments::<ObjectIdAssigner>();
    assert_all_assignments::<AssemblyIdAssigner>();
}

#[test]
fn id_assigners_reuse_released_ids_after_exhaustion() {
    assert_use_all_free_then_get_valid_id::<ObjectIdAssigner>();
    assert_use_all_free_then_get_valid_id::<AssemblyIdAssigner>();
}

#[test]
fn id_assigners_panic_on_double_release() {
    let message = panic_message(|| {
        let mut assigner = ObjectIdAssigner::new();
        assigner.release_id(ObjectId::new(1));
    });
    assert!(message.contains("hasn't been assigned"));

    let message = panic_message(|| {
        let mut assigner = AssemblyIdAssigner::new();
        assigner.release_id(AssemblyId::new(1));
    });
    assert!(message.contains("hasn't been assigned"));
}

#[test]
fn query_options_and_debug_string_match_source_behavior() {
    let defaults = QueryOptions::default();
    assert_eq!(defaults.get_type(), QueryType::IsCollisionFree);
    assert!(defaults.get_exclusion_set().is_empty());

    let mut options = QueryOptions::default();
    options
        .set_type(QueryType::ComputeObjectDistances)
        .set_exclusion_set(ObjectIdSet::new(0b1001001001));
    assert_eq!(options.get_type(), QueryType::ComputeObjectDistances);
    assert_eq!(options.get_exclusion_set(), ObjectIdSet::new(0b1001001001));

    let mut options = QueryOptions::default();
    assert_eq!(
        options.debug_string(),
        "type: kIsCollisionFree; exclusion_set: 0000000000000000000000000000000000000000000000000000000000000000; batch_early_exit_ok: 0"
    );

    options
        .set_type(QueryType::ComputeObjectDistances)
        .set_exclusion_set(ObjectIdSet::new(0b1001001001))
        .set_batch_early_exit_ok(true);
    assert_eq!(
        options.debug_string(),
        "type: kComputeObjectDistances; exclusion_set: 0000000000000000000000000000000000000000000000000000001001001001; batch_early_exit_ok: 1"
    );
}

#[test]
fn model_and_debug_options_defaults_work() {
    let mut options = ModelOptions::<f64>::default();
    assert_eq!(
        options.get_masking_policy(),
        CollisionMaskingPolicy::Nothing
    );
    assert_eq!(options.get_aabb_padding(), 0.1);
    assert_eq!(options.get_assembly_padding(), 0.0);

    options
        .set_aabb_padding(0.25)
        .set_assembly_padding(0.5)
        .set_masking_policy(CollisionMaskingPolicy::ConnectedLinks);
    assert_eq!(
        options.get_masking_policy(),
        CollisionMaskingPolicy::ConnectedLinks
    );
    assert_eq!(options.get_aabb_padding(), 0.25);
    assert_eq!(options.get_assembly_padding(), 0.5);

    let debug_options = DebugOptions::NONE | DebugOptions::PERFORM_EXPENSIVE_INPUT_CHECKS;
    assert!(debug_options.contains(DebugOptions::PERFORM_EXPENSIVE_INPUT_CHECKS));
}

#[test]
fn object_id_validation_accepts_valid_range() {
    // Test all valid IDs [0, 63]
    for value in 0..=63 {
        let id = ObjectId::new(value);
        assert_eq!(id.value(), value);

        // try_new should also work
        let id_try = ObjectId::try_new(value).unwrap();
        assert_eq!(id_try.value(), value);
    }
}

#[test]
fn object_id_new_panics_on_invalid_values() {
    // Test that values > 63 panic
    let msg = panic_message(|| {
        let _ = ObjectId::new(64);
    });
    assert!(msg.contains("ObjectId must be in range"));
    assert!(msg.contains("64"));

    let msg = panic_message(|| {
        let _ = ObjectId::new(100);
    });
    assert!(msg.contains("ObjectId must be in range"));
    assert!(msg.contains("100"));

    let msg = panic_message(|| {
        let _ = ObjectId::new(u32::MAX);
    });
    assert!(msg.contains("ObjectId must be in range"));
}

#[test]
fn object_id_try_new_returns_error_on_invalid_values() {
    // Test that values > 63 return errors
    let result = ObjectId::try_new(64);
    assert!(result.is_err());
    let err = result.unwrap_err();
    assert_eq!(err.code(), StatusCode::InvalidArgument);
    assert_eq!(err.message_enum(), ErrorMessage::InvalidObjectId);
    assert!(err.message_text().contains("must be in range 0-63"));

    let result = ObjectId::try_new(100);
    assert!(result.is_err());

    let result = ObjectId::try_new(u32::MAX);
    assert!(result.is_err());
}

#[test]
fn object_id_set_operations_work_with_validated_ids() {
    // Ensure ObjectIdSet operations work with validated IDs
    let id1 = ObjectId::new(5);
    let id2 = ObjectId::new(10);
    let id3 = ObjectId::new(63);

    let mut set = ObjectIdSet::empty();
    assert!(!set.contains(id1));

    set.insert_id(id1);
    assert!(set.contains(id1));
    assert!(!set.contains(id2));

    set.insert_id(id2);
    set.insert_id(id3);
    assert_eq!(set.count(), 3);

    set.remove_id(id1);
    assert!(!set.contains(id1));
    assert_eq!(set.count(), 2);
}
