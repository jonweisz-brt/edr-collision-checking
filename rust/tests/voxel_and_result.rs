use std::fmt::Debug;
use std::panic::{self, UnwindSafe};

use collision_checking::{
    code_to_voxel_index, normalize_and_maybe_log, rotation_from_rpy, voxel_index_to_code,
    AlignedBox, CollisionResult, ObjectId, ObjectIdSet, QueryOptions, QueryType, Sphere, Vector3x,
    VoxelCodeIntCoord, VoxelCodeTraits, VoxelCodeValue, VoxelIndexer, VoxelMapObject,
    VoxelMapOptions, K_VOXEL_MAP_ID_SET,
};
use nalgebra::RealField;
use num_traits::Float;

fn scalar<S>(value: f64) -> S
where
    S: RealField + Float,
{
    S::from_f64(value).unwrap()
}

fn vec3<S>(x: f64, y: f64, z: f64) -> Vector3x<S>
where
    S: RealField + Float,
{
    Vector3x::new(scalar(x), scalar(y), scalar(z))
}

fn assert_scalar_approx<S>(actual: S, expected: S, tolerance: S)
where
    S: RealField + Float + Debug,
{
    assert!(
        <S as Float>::abs(actual - expected) <= tolerance,
        "actual={actual:?} expected={expected:?} tolerance={tolerance:?}"
    );
}

fn assert_vector_approx<S>(actual: Vector3x<S>, expected: Vector3x<S>, tolerance: S)
where
    S: RealField + Float + Debug,
{
    for axis in 0..3 {
        assert_scalar_approx(actual[axis], expected[axis], tolerance);
    }
}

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

fn test_normalize_and_maybe_log<S>()
where
    S: RealField + Float + Debug,
{
    let normalized = normalize_and_maybe_log(vec3::<S>(3.0, 4.0, 0.0));
    assert_vector_approx(normalized, vec3::<S>(0.6, 0.8, 0.0), scalar(1e-6));

    let tiny_input = if S::epsilon() > scalar(1e-8) {
        vec3::<S>(1e-6, 0.0, 0.0)
    } else {
        vec3::<S>(1e-13, 0.0, 0.0)
    };
    assert_eq!(normalize_and_maybe_log(tiny_input), Vector3x::zeros());
}

#[test]
fn normalize_and_maybe_log_handles_regular_and_tiny_vectors() {
    test_normalize_and_maybe_log::<f32>();
    test_normalize_and_maybe_log::<f64>();
}

#[test]
fn voxel_code_examples_and_roundtrips_match_source_behavior() {
    assert_eq!(VoxelCodeTraits::MIN_CODE, 0);
    assert_eq!(VoxelCodeTraits::MAX_CODE, 0x00FF_FFFF);
    assert_eq!(VoxelCodeTraits::MIN_COORD, 0);
    assert_eq!(VoxelCodeTraits::MAX_COORD, u8::MAX);

    assert_eq!(voxel_index_to_code(Vector3x::new(0, 0, 0)), 0);
    assert_eq!(voxel_index_to_code(Vector3x::new(0b1, 0b1, 0b1)), 0b111);
    assert_eq!(
        voxel_index_to_code(Vector3x::new(0b1110, 0b0101, 0b0111)),
        0b001111101110,
    );
    assert_eq!(
        voxel_index_to_code(Vector3x::new(0xFF, 0xFF, 0xFF)),
        0x00FF_FFFF,
    );

    assert_eq!(code_to_voxel_index(0), Vector3x::new(0, 0, 0));
    assert_eq!(code_to_voxel_index(0b111), Vector3x::new(0b1, 0b1, 0b1));
    assert_eq!(
        code_to_voxel_index(0b001111101110),
        Vector3x::new(0b1110, 0b0101, 0b0111),
    );
    assert_eq!(
        code_to_voxel_index(0x00FF_FFFF),
        Vector3x::new(0xFF, 0xFF, 0xFF),
    );

    for i in (0..=u8::MAX).step_by(17) {
        for j in (0..=u8::MAX).step_by(17) {
            for k in (0..=u8::MAX).step_by(17) {
                let coords = Vector3x::new(i, j, k);
                let code = voxel_index_to_code(coords);
                assert_eq!(code_to_voxel_index(code), coords);
            }
        }
    }
}

#[test]
fn voxel_code_corner_codes_bracket_cells_inside_integer_boxes() {
    let boxes = [
        (
            Vector3x::new(10_u8, 20_u8, 5_u8),
            Vector3x::new(20_u8, 50_u8, 51_u8),
        ),
        (
            Vector3x::new(0_u8, 0_u8, 0_u8),
            Vector3x::new(20_u8, 50_u8, 51_u8),
        ),
        (
            Vector3x::new(0_u8, 0_u8, 0_u8),
            Vector3x::new(255_u8, 255_u8, 255_u8),
        ),
        (
            Vector3x::new(100_u8, 100_u8, 100_u8),
            Vector3x::new(110_u8, 101_u8, 118_u8),
        ),
        (
            Vector3x::new(250_u8, 253_u8, 200_u8),
            Vector3x::new(255_u8, 255_u8, 255_u8),
        ),
    ];

    for (low, high) in boxes {
        let low_code = voxel_index_to_code(low);
        let high_code = voxel_index_to_code(high);
        for i in low[0]..=high[0] {
            for j in low[1]..=high[1] {
                for k in low[2]..=high[2] {
                    let code = voxel_index_to_code(Vector3x::new(i, j, k));
                    assert!(code >= low_code, "{code} < {low_code}");
                    assert!(code <= high_code, "{code} > {high_code}");
                }
            }
        }
    }
}

fn test_voxel_indexer_panics<S>()
where
    S: RealField + Float + Debug,
{
    let negative_message = panic_message(|| {
        let _ = VoxelIndexer::<S, u8>::new(
            AlignedBox {
                low: vec3::<S>(0.0, 0.0, 0.0),
                high: vec3::<S>(1.0, 1.0, 1.0),
            },
            scalar(-1.0),
        );
    });
    assert!(negative_message.contains("cell_width must be positive"));

    let too_many_cells_message = panic_message(|| {
        let _ = VoxelIndexer::<S, u8>::new(
            AlignedBox {
                low: vec3::<S>(0.0, 0.0, 0.0),
                high: vec3::<S>(256.0, 10.0, 20.0),
            },
            scalar(1.0),
        );
    });
    assert!(too_many_cells_message.contains("Too many cells"));
}

#[test]
fn voxel_indexer_constructor_panics_for_invalid_inputs() {
    test_voxel_indexer_panics::<f32>();
    test_voxel_indexer_panics::<f64>();
}

fn test_voxel_indexer_interface<S>()
where
    S: RealField + Float + Debug,
{
    let unit_box = AlignedBox {
        low: vec3::<S>(0.1, 0.1, 0.1),
        high: vec3::<S>(255.1, 255.1, 255.1),
    };
    let unit_indexer = VoxelIndexer::<S, u8>::new(unit_box, scalar(1.0));
    for i in (0..=u8::MAX).step_by(17) {
        for j in (0..=u8::MAX).step_by(17) {
            for k in (0..=u8::MAX).step_by(17) {
                let cell = Vector3x::new(i, j, k);
                let point = unit_indexer.to_point(cell);
                assert_eq!(unit_indexer.to_cell(point), cell);
            }
        }
    }

    let box_ = AlignedBox {
        low: vec3::<S>(0.1, 0.2, 0.3),
        high: vec3::<S>(1.0, 1.0, 1.0),
    };
    let indexer = VoxelIndexer::<S, u8>::new(box_, scalar(0.1));

    assert_vector_approx(
        indexer.to_point(Vector3x::new(0, 0, 0)),
        box_.low,
        scalar(1e-6),
    );
    assert_vector_approx(
        indexer.to_point(Vector3x::new(2, 1, 5)),
        vec3::<S>(0.3, 0.3, 0.8),
        scalar(1e-6),
    );
    assert_vector_approx(
        indexer.to_point(Vector3x::new(9, 8, 7)),
        vec3::<S>(1.0, 1.0, 1.0),
        scalar(1e-6),
    );
    assert_vector_approx(
        indexer.to_point(Vector3x::new(10, 9, 8)),
        vec3::<S>(1.1, 1.1, 1.1),
        scalar(1e-6),
    );

    assert_eq!(indexer.to_cell(box_.low), Vector3x::new(0, 0, 0));
    assert_eq!(
        indexer.to_cell(vec3::<S>(0.31, 0.31, 0.81)),
        Vector3x::new(2, 1, 5),
    );
    assert_eq!(indexer.to_cell(box_.high), Vector3x::new(9, 8, 7));
    assert_eq!(
        indexer.to_cell(box_.low - Vector3x::repeat(scalar(0.1))),
        Vector3x::new(0, 0, 0),
    );

    assert_eq!(
        VoxelIndexer::<S, u8>::min_cell_width(vec3::<S>(255.0, 255.0, 255.0)),
        scalar(1.0),
    );
    assert_eq!(
        VoxelIndexer::<S, u8>::min_cell_width(vec3::<S>(128.0, 255.0, 128.0)),
        scalar(1.0),
    );
}

#[test]
fn voxel_indexer_to_point_to_cell_roundtrip_and_clamping_match_source_tests() {
    test_voxel_indexer_interface::<f32>();
    test_voxel_indexer_interface::<f64>();
}

fn make_contact_options() -> QueryOptions {
    let mut options = QueryOptions::new();
    options.set_type(QueryType::ComputeContactPoints);
    options
}

fn test_collision_result_interface<S>()
where
    S: RealField + Float + Debug + Default,
{
    let mut result = CollisionResult::<S>::new(0, QueryOptions::new());

    assert_eq!(result.get_object_count(), 0);
    assert!(!result.get_has_collisions());
    result.set_has_collisions(true);
    assert!(result.get_has_collisions());
    assert!(result.get_minimum_distance().is_infinite());
    assert!(!result.memory_is_allocated_for(&make_contact_options()));

    result.allocate(42);
    assert_eq!(result.get_object_count(), 42);
    assert!(!result.memory_is_allocated_for(&make_contact_options()));
    assert!(!result.get_has_collisions());
    assert!(result.get_minimum_distance().is_infinite());
    for object_index in 0..result.get_object_count() {
        assert_eq!(result.get_object_hits(object_index), ObjectIdSet::empty());
        assert!(result.get_minimum_distance_for(object_index).is_infinite());
    }

    *result.get_object_hits_mut(24) = ObjectIdSet::new(0xabcd);
    assert_eq!(result.get_object_hits(24), ObjectIdSet::new(0xabcd));

    result.set_has_collisions(true);
    assert!(result.get_has_collisions());

    result.set_minimum_distance(scalar(2.0));
    assert_eq!(result.get_minimum_distance(), scalar(2.0));

    result.set_minimum_obstacle_info(vec3::<S>(1.0, 2.0, 3.0), 42);
    let minimum_obstacle = result.get_minimum_obstacle_info();
    assert!(minimum_obstacle.has_minimum_distance);
    assert_eq!(minimum_obstacle.index, 42);
    assert_eq!(minimum_obstacle.center, vec3::<S>(1.0, 2.0, 3.0));

    result.reset();
    assert!(result.get_minimum_distance().is_infinite());
    for object_index in 0..result.get_object_count() {
        assert!(result.get_object_hits(object_index).is_empty());
        assert!(result.get_minimum_distance_for(object_index).is_infinite());
    }
    assert!(!result.get_minimum_obstacle_info().has_minimum_distance);

    let mut result_with_contacts = CollisionResult::<S>::new(0, make_contact_options());
    result_with_contacts.allocate(42);
    assert_eq!(result_with_contacts.get_object_count(), 42);
    assert!(result_with_contacts.memory_is_allocated_for(&make_contact_options()));
    for object_index in 0..result_with_contacts.get_object_count() {
        let info = result_with_contacts.get_contact_point_info(object_index);
        assert!(info.other_id_set.is_empty());
        for axis in 0..3 {
            assert!(info.contact_point_this[axis].is_infinite());
            assert!(info.contact_point_other[axis].is_infinite());
            assert_eq!(info.normal_this_other[axis], S::zero());
        }
    }
}

#[test]
fn collision_result_interface_matches_source_behavior() {
    test_collision_result_interface::<f32>();
    test_collision_result_interface::<f64>();
}

fn test_voxel_map_object_basic_operations<S>()
where
    S: RealField + Float + Debug,
{
    let mut object = VoxelMapObject::<S>::default();
    assert_eq!(object.size(), 0);
    assert_eq!(object.capacity(), 0);
    assert_eq!(object.flags().id_set, K_VOXEL_MAP_ID_SET);
    assert_eq!(object.flags().inclusion_set, !K_VOXEL_MAP_ID_SET);

    let spheres = [
        Sphere {
            center: vec3::<S>(0.0, 0.0, 0.0),
            radius: scalar(0.0),
        },
        Sphere {
            center: vec3::<S>(1.0, 1.0, 1.0),
            radius: scalar(1.0),
        },
    ];

    object.resize_buffers(spheres.len());
    assert_eq!(object.size(), 0);
    assert_eq!(object.capacity(), spheres.len());

    for (index, sphere) in spheres.iter().copied().enumerate() {
        object.add_sphere(sphere, index as i32);
    }

    let mut spheres_from_iterator: Vec<_> = object
        .get_voxel_range()
        .into_iter()
        .map(|node| node.sphere)
        .collect();
    spheres_from_iterator.sort_by(|left, right| left.radius.partial_cmp(&right.radius).unwrap());

    assert_eq!(spheres_from_iterator.len(), spheres.len());
    for (expected, actual) in spheres.iter().zip(spheres_from_iterator.iter()) {
        assert_eq!(actual.radius, expected.radius);
        assert_eq!(actual.center, expected.center);
    }
}

#[test]
fn voxel_map_object_basic_operations_match_source_behavior() {
    test_voxel_map_object_basic_operations::<f32>();
    test_voxel_map_object_basic_operations::<f64>();
}

fn test_voxel_map_object_in_box_range<S>()
where
    S: RealField + Float + Debug,
{
    for with_query_structure_update in [true, false] {
        let box_ = AlignedBox {
            low: vec3::<S>(0.0, -1.0, 2.0),
            high: vec3::<S>(1.0, 2.0, 3.0),
        };

        let mut spheres = [
            Sphere {
                center: box_.low - Vector3x::repeat(scalar(1.1)),
                radius: scalar(0.0),
            },
            Sphere {
                center: (box_.low + box_.high) / scalar::<S>(2.0),
                radius: scalar(0.01),
            },
            Sphere {
                center: box_.low,
                radius: scalar(0.02),
            },
            Sphere {
                center: box_.high + Vector3x::repeat(scalar(1.0)),
                radius: scalar(0.03),
            },
            Sphere {
                center: box_.low - Vector3x::repeat(scalar(1.0)),
                radius: scalar(0.04),
            },
        ];

        let mut object = VoxelMapObject::<S>::default();
        object.resize_buffers(spheres.len());
        for (index, sphere) in spheres.iter().copied().enumerate() {
            object.add_sphere(sphere, index as i32);
        }

        if with_query_structure_update {
            object.update_query_structures(VoxelMapOptions::default());
        }

        let mut spheres_from_iterator: Vec<_> = object
            .get_in_box_voxel_range(box_)
            .into_iter()
            .map(|node| node.sphere)
            .collect();
        spheres_from_iterator
            .sort_by(|left, right| left.radius.partial_cmp(&right.radius).unwrap());
        spheres.sort_by(|left, right| left.radius.partial_cmp(&right.radius).unwrap());

        assert_eq!(spheres_from_iterator.len(), 2);
        assert_eq!(spheres_from_iterator[0].center, spheres[1].center);
        assert_eq!(spheres_from_iterator[1].center, spheres[2].center);
    }
}

#[test]
fn voxel_map_object_in_box_range_works_with_and_without_query_structures() {
    test_voxel_map_object_in_box_range::<f32>();
    test_voxel_map_object_in_box_range::<f64>();
}

fn test_voxel_map_object_expanded_operations<S>()
where
    S: RealField + Float + Debug,
{
    let mut object = VoxelMapObject::<S>::default();
    object.resize_buffers(3);
    object.add_sphere_with_id(vec3::<S>(1.0, 0.0, 0.0), scalar(0.5), 7, ObjectId::new(3));
    let center = [scalar::<S>(0.0), scalar::<S>(1.0), scalar::<S>(0.0)];
    object.add_sphere_from_slice(&center, scalar(0.25), 9, ObjectId::new(4));
    object.add_sphere_with_id(
        vec3::<S>(-0.25, 0.0, 0.0),
        scalar(0.3),
        11,
        ObjectId::new(5),
    );

    let mut copy = VoxelMapObject::<S>::default();
    copy.copy_from(&object);
    assert_eq!(copy.size(), 3);
    assert_eq!(copy.capacity(), 3);

    let copied_nodes: Vec<_> = copy.get_voxel_range().into_iter().copied().collect();
    assert_eq!(copied_nodes[0].object_id, ObjectId::new(3));
    assert_eq!(copied_nodes[1].object_id, ObjectId::new(4));
    assert_eq!(copied_nodes[2].object_id, ObjectId::new(5));

    let rotation =
        rotation_from_rpy::<S>(S::zero(), S::zero(), scalar(std::f64::consts::FRAC_PI_2));
    let translation = vec3::<S>(10.0, 0.0, 0.0);
    copy.transform_spheres(translation, rotation);
    let transformed_nodes: Vec<_> = copy.get_voxel_range().into_iter().copied().collect();
    assert_vector_approx(
        transformed_nodes[0].sphere.center,
        vec3::<S>(10.0, 1.0, 0.0),
        scalar(1e-6),
    );
    assert_vector_approx(
        transformed_nodes[1].sphere.center,
        vec3::<S>(9.0, 0.0, 0.0),
        scalar(1e-6),
    );

    let options = VoxelMapOptions {
        max_sphere_radius: scalar(0.3),
        ..VoxelMapOptions::default()
    };
    copy.update_query_structures(options);

    let query_box = AlignedBox {
        low: vec3::<S>(9.2, -0.1, -0.1),
        high: vec3::<S>(9.4, 0.1, 0.1),
    };
    let nearby_nodes: Vec<_> = copy
        .get_in_box_voxel_range(query_box)
        .into_iter()
        .copied()
        .collect();
    assert_eq!(nearby_nodes.len(), 1);
    assert_eq!(nearby_nodes[0].object_id, ObjectId::new(4));
}

#[test]
fn voxel_map_object_copy_transform_and_radius_expansion_work() {
    test_voxel_map_object_expanded_operations::<f32>();
    test_voxel_map_object_expanded_operations::<f64>();
}

#[test]
fn voxel_code_types_are_wide_enough_for_expected_ranges() {
    let _: VoxelCodeIntCoord = 255;
    let max_code: VoxelCodeValue = 0x00FF_FFFF;
    assert_eq!(max_code, VoxelCodeTraits::MAX_CODE);
}
