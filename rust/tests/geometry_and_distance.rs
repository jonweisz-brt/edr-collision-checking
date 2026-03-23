use std::fmt::Debug;
use std::panic;

use collision_checking::{
    distance_squared_box_box, distance_squared_point_box, distance_squared_point_point,
    distance_squared_point_segment, distance_squared_point_segment_with_debug,
    distance_squared_segment_box, distance_squared_segment_segment,
    distance_squared_segment_segment_with_debug, do_overlap_aligned_box,
    do_overlap_aligned_box_sphere, grow_aligned_box_around_box, grow_aligned_box_around_capsule,
    grow_aligned_box_around_sphere, is_inside, rotation_from_rpy, set_empty_size, AlignedBox, Box,
    Capsule, DebugOptions, Point, Segment, Sphere, Vector3x,
};
use nalgebra::{DMatrix, DVector, Quaternion, RealField, UnitQuaternion};
use num_traits::Float;
use rand::{Rng, SeedableRng};
use rand_chacha::ChaCha8Rng;

fn scalar<S>(value: f64) -> S
where
    S: RealField + Float,
{
    S::from_f64(value).unwrap()
}

fn scalar_abs<S>(value: S) -> S
where
    S: RealField + Float,
{
    <S as Float>::abs(value)
}

fn scalar_max<S>(lhs: S, rhs: S) -> S
where
    S: RealField + Float,
{
    <S as Float>::max(lhs, rhs)
}

fn scalar_min<S>(lhs: S, rhs: S) -> S
where
    S: RealField + Float,
{
    <S as Float>::min(lhs, rhs)
}

fn scalar_max_value<S>() -> S
where
    S: RealField + Float,
{
    <S as Float>::max_value()
}

fn clamp_scalar<S>(value: S, low: S, high: S) -> S
where
    S: RealField + Float,
{
    scalar_max(low, scalar_min(value, high))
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
        scalar_abs(actual - expected) <= tolerance,
        "actual={actual:?} expected={expected:?} tolerance={tolerance:?}"
    );
}

fn assert_vector_approx<S>(actual: Vector3x<S>, expected: Vector3x<S>, tolerance: S)
where
    S: RealField + Float + Debug,
{
    for index in 0..3 {
        assert_scalar_approx(actual[index], expected[index], tolerance);
    }
}

fn random_scalar<S>(rng: &mut ChaCha8Rng, low: f64, high: f64) -> S
where
    S: RealField + Float,
{
    scalar(rng.gen_range(low..=high))
}

fn random_vector<S>(rng: &mut ChaCha8Rng, low: f64, high: f64) -> Vector3x<S>
where
    S: RealField + Float,
{
    vec3(
        rng.gen_range(low..=high),
        rng.gen_range(low..=high),
        rng.gen_range(low..=high),
    )
}

fn random_unit_vector<S>(rng: &mut ChaCha8Rng) -> Vector3x<S>
where
    S: RealField + Float,
{
    loop {
        let candidate = random_vector::<S>(rng, -1.0, 1.0);
        let norm = candidate.norm();
        if norm > scalar(1e-6) {
            return candidate / norm;
        }
    }
}

fn random_rotation<S>(rng: &mut ChaCha8Rng) -> nalgebra::Matrix3<S>
where
    S: RealField + Float,
{
    loop {
        let w = random_scalar::<S>(rng, -1.0, 1.0);
        let i = random_scalar::<S>(rng, -1.0, 1.0);
        let j = random_scalar::<S>(rng, -1.0, 1.0);
        let k = random_scalar::<S>(rng, -1.0, 1.0);
        let quaternion = Quaternion::new(w, i, j, k);
        let norm = quaternion.norm();
        if norm > scalar(1e-6) {
            let unit = UnitQuaternion::from_quaternion(quaternion / norm);
            return unit.to_rotation_matrix().into_inner();
        }
    }
}

#[derive(Debug)]
struct SolveQuadraticResult {
    minimum: f64,
    solution: DVector<f64>,
}

fn solve_box_qp_bruteforce(
    cost_matrix: &DMatrix<f64>,
    cost_vector: &DVector<f64>,
    lower_bound: &DVector<f64>,
    upper_bound: &DVector<f64>,
) -> SolveQuadraticResult {
    let size = lower_bound.len();
    let constraint_epsilon = 1e-8_f64;
    let cost = |x: &DVector<f64>| (0.5 * (cost_matrix * x) + cost_vector).dot(x);

    let mut result = SolveQuadraticResult {
        minimum: f64::INFINITY,
        solution: DVector::from_element(size, f64::NAN),
    };

    let num_constraint_states = 3_usize.pow(size as u32);
    for state in 0..num_constraint_states {
        let mut const_matrix = DMatrix::zeros(size, size);
        let mut const_vector = DVector::zeros(size);
        let mut state_digits = state;
        for index in 0..size {
            match state_digits % 3 {
                0 => {}
                1 => {
                    const_matrix[(index, index)] = -1.0;
                    const_vector[index] = lower_bound[index];
                }
                2 => {
                    const_matrix[(index, index)] = 1.0;
                    const_vector[index] = -upper_bound[index];
                }
                _ => unreachable!(),
            }
            state_digits /= 3;
        }

        let mut augmented_matrix = DMatrix::zeros(2 * size, 2 * size);
        let mut augmented_vector = DVector::zeros(2 * size);
        for row in 0..size {
            for col in 0..size {
                augmented_matrix[(row, col)] = cost_matrix[(row, col)];
                augmented_matrix[(row, size + col)] = const_matrix[(col, row)];
                augmented_matrix[(size + row, col)] = const_matrix[(row, col)];
            }
            augmented_vector[row] = cost_vector[row];
            augmented_vector[size + row] = const_vector[row];
        }

        let Ok(augmented_solution) = augmented_matrix
            .svd(true, true)
            .solve(&(-augmented_vector), 1e-12)
        else {
            continue;
        };
        let candidate = augmented_solution.rows(0, size).into_owned();
        let satisfies_constraints = (0..size).all(|index| {
            candidate[index] >= lower_bound[index] - constraint_epsilon
                && candidate[index] <= upper_bound[index] + constraint_epsilon
        });
        if !satisfies_constraints {
            continue;
        }

        let candidate_cost = cost(&candidate);
        if candidate_cost < result.minimum {
            result.minimum = candidate_cost;
            result.solution = candidate;
        }
    }

    result
}

fn vec3_f64<S>(value: &Vector3x<S>) -> Vector3x<f64>
where
    S: RealField + Float,
{
    Vector3x::new(
        value[0].to_f64().unwrap(),
        value[1].to_f64().unwrap(),
        value[2].to_f64().unwrap(),
    )
}

fn box_axis_in_world<S>(oriented_box: &Box<S>, axis: usize) -> Vector3x<S>
where
    S: RealField + Float,
{
    Vector3x::new(
        oriented_box.box_rotation_world[(axis, 0)],
        oriented_box.box_rotation_world[(axis, 1)],
        oriented_box.box_rotation_world[(axis, 2)],
    )
}

fn assert_world_point_on_box<S>(point_world: Vector3x<S>, oriented_box: &Box<S>, tolerance: S)
where
    S: RealField + Float + Debug,
{
    let point_box = oriented_box.box_rotation_world * (point_world - oriented_box.center);
    for index in 0..3 {
        assert!(
            point_box[index] >= -oriented_box.half_lengths[index] - tolerance
                && point_box[index] <= oriented_box.half_lengths[index] + tolerance,
            "point_box={point_box:?} half_lengths={:?} tolerance={tolerance:?}",
            oriented_box.half_lengths,
        );
    }
}

fn assert_geometry_suite<S>()
where
    S: RealField + Float + Debug,
{
    let box_a = AlignedBox {
        low: vec3::<S>(-1.0, -2.0, -3.0),
        high: vec3::<S>(1.0, 2.0, 3.0),
    };
    let relative_shift_values = [-2.0, -0.5, 0.0, 0.5, 2.0];

    for &x in &relative_shift_values {
        for &y in &relative_shift_values {
            for &z in &relative_shift_values {
                let shift = vec3::<S>(x, y, z);
                let expect_overlap = x.abs().max(y.abs()).max(z.abs()) <= 1.0;
                let box_b = AlignedBox {
                    low: box_a.low + shift.component_mul(&(box_a.high - box_a.low)),
                    high: box_a.high + shift.component_mul(&(box_a.high - box_a.low)),
                };
                assert_eq!(do_overlap_aligned_box(&box_a, &box_b), expect_overlap);
            }
        }
    }

    let box_single = AlignedBox {
        low: vec3::<S>(-1.0, -2.0, -3.0),
        high: vec3::<S>(1.0, 2.0, 3.0),
    };
    for &x in &relative_shift_values {
        for &y in &relative_shift_values {
            for &z in &relative_shift_values {
                let shift = vec3::<S>(x, y, z);
                let expect_inside = x.abs().max(y.abs()).max(z.abs()) <= 1.0;
                let point = (box_single.low + box_single.high) * scalar::<S>(0.5)
                    + shift.component_mul(&(box_single.high - box_single.low));
                assert_eq!(is_inside(&box_single, &point), expect_inside);
            }
        }
    }

    let mut box_empty = AlignedBox {
        low: vec3::<S>(-1.0, -2.0, -3.0),
        high: vec3::<S>(1.0, 2.0, 3.0),
    };
    let point = vec3::<S>(0.0, 0.0, 0.0);
    assert!(is_inside(&box_empty, &point));
    set_empty_size(&mut box_empty);
    assert!(!is_inside(&box_empty, &point));

    let mut sphere_box = AlignedBox::<S>::default();
    let sphere = Sphere {
        center: vec3::<S>(1.0, 2.0, 3.0),
        radius: scalar(3.0),
    };
    grow_aligned_box_around_sphere(&sphere, &mut sphere_box);
    assert_eq!(sphere_box.low, vec3::<S>(-2.0, -1.0, 0.0));
    assert_eq!(sphere_box.high, vec3::<S>(4.0, 5.0, 6.0));

    let mut capsule_box = AlignedBox::<S>::default();
    let mut capsule = Capsule {
        center: vec3::<S>(1.0, 2.0, 3.0),
        direction: vec3::<S>(1.0, 0.0, 0.0),
        half_length: scalar(1.0),
        radius: scalar(3.0),
    };
    grow_aligned_box_around_capsule(&capsule, &mut capsule_box);
    assert_eq!(capsule_box.low, vec3::<S>(-3.0, -1.0, 0.0));
    assert_eq!(capsule_box.high, vec3::<S>(5.0, 5.0, 6.0));

    set_empty_size(&mut capsule_box);
    capsule.direction = vec3::<S>(0.0, 1.0, 0.0);
    grow_aligned_box_around_capsule(&capsule, &mut capsule_box);
    assert_eq!(capsule_box.low, vec3::<S>(-2.0, -2.0, 0.0));
    assert_eq!(capsule_box.high, vec3::<S>(4.0, 6.0, 6.0));

    set_empty_size(&mut capsule_box);
    capsule.direction = vec3::<S>(0.0, 0.0, 1.0);
    grow_aligned_box_around_capsule(&capsule, &mut capsule_box);
    assert_eq!(capsule_box.low, vec3::<S>(-2.0, -1.0, -1.0));
    assert_eq!(capsule_box.high, vec3::<S>(4.0, 5.0, 7.0));

    let tolerance = S::epsilon() * scalar(1_000.0);
    let mut aabb = AlignedBox::<S>::default();
    let mut oriented_box = Box {
        center: vec3::<S>(1.0, 2.0, 3.0),
        box_rotation_world: nalgebra::Matrix3::identity(),
        half_lengths: vec3::<S>(0.3, 0.2, 0.1),
    };
    grow_aligned_box_around_box(&oriented_box, &mut aabb);
    assert_vector_approx(aabb.low, vec3::<S>(0.7, 1.8, 2.9), tolerance);
    assert_vector_approx(aabb.high, vec3::<S>(1.3, 2.2, 3.1), tolerance);

    set_empty_size(&mut aabb);
    oriented_box.box_rotation_world = nalgebra::Matrix3::from_columns(&[
        vec3::<S>(1.0, 0.0, 0.0),
        vec3::<S>(0.0, 0.0, 1.0),
        vec3::<S>(0.0, -1.0, 0.0),
    ]);
    grow_aligned_box_around_box(&oriented_box, &mut aabb);
    assert_vector_approx(aabb.low, vec3::<S>(0.7, 1.9, 2.8), tolerance);
    assert_vector_approx(aabb.high, vec3::<S>(1.3, 2.1, 3.2), tolerance);

    set_empty_size(&mut aabb);
    oriented_box.center = vec3::<S>(1.2, -1.4, 1.2345);
    oriented_box.box_rotation_world = rotation_from_rpy(scalar(-0.123), scalar(1.23), scalar(0.5));
    grow_aligned_box_around_box(&oriented_box, &mut aabb);

    let h = oriented_box.half_lengths;
    let box_corners = [
        Vector3x::new(h[0], -h[1], h[2]),
        Vector3x::new(h[0], h[1], h[2]),
        Vector3x::new(h[0], h[1], -h[2]),
        Vector3x::new(h[0], -h[1], -h[2]),
        Vector3x::new(-h[0], -h[1], h[2]),
        Vector3x::new(-h[0], h[1], h[2]),
        Vector3x::new(-h[0], h[1], -h[2]),
        Vector3x::new(-h[0], -h[1], -h[2]),
    ];
    let mut expected_low = Vector3x::repeat(scalar_max_value::<S>());
    let mut expected_high = Vector3x::repeat(-scalar_max_value::<S>());
    for corner in box_corners {
        let corner_in_world =
            oriented_box.box_rotation_world.transpose() * corner + oriented_box.center;
        expected_low = expected_low.zip_map(&corner_in_world, |lhs, rhs| scalar_min(lhs, rhs));
        expected_high = expected_high.zip_map(&corner_in_world, |lhs, rhs| scalar_max(lhs, rhs));
    }
    assert_vector_approx(aabb.low, expected_low, tolerance);
    assert_vector_approx(aabb.high, expected_high, tolerance);

    let overlap_box = AlignedBox {
        low: vec3::<S>(-1.0, -2.0, -3.0),
        high: vec3::<S>(1.0, 2.0, 3.0),
    };
    for &x in &relative_shift_values {
        for &y in &relative_shift_values {
            for &z in &relative_shift_values {
                let shift = vec3::<S>(x, y, z);
                let center = (overlap_box.low + overlap_box.high) * scalar::<S>(0.5)
                    + shift.component_mul(&(overlap_box.high - overlap_box.low));
                let sphere = Sphere {
                    center,
                    radius: S::zero(),
                };
                assert_eq!(
                    is_inside(&overlap_box, &sphere.center),
                    do_overlap_aligned_box_sphere(&overlap_box, &sphere)
                );

                let sphere = Sphere {
                    center,
                    radius: scalar(0.1),
                };
                let sphere_box = AlignedBox {
                    low: sphere.center - Vector3x::repeat(sphere.radius),
                    high: sphere.center + Vector3x::repeat(sphere.radius),
                };
                assert_eq!(
                    do_overlap_aligned_box(&overlap_box, &sphere_box),
                    do_overlap_aligned_box_sphere(&overlap_box, &sphere)
                );
            }
        }
    }
}

fn assert_distance_point_point<S>()
where
    S: RealField + Float + Debug,
{
    let epsilon = S::epsilon() * scalar(100.0);
    let point1 = Point {
        center: vec3::<S>(1.1, 1.2, 1.3),
    };
    let point2 = Point {
        center: vec3::<S>(5.1, 6.2, -7.3),
    };
    let result = distance_squared_point_point(&point1, &point2);
    assert_scalar_approx(result.distance_squared, scalar(114.96), epsilon);
}

fn assert_distance_point_segment<S>()
where
    S: RealField + Float + Debug,
{
    let qp_tolerance = S::epsilon() * scalar(100.0);
    let distance_tolerance = qp_tolerance * scalar(10.0);
    let mut rng = ChaCha8Rng::seed_from_u64(0x5eed_u64);

    for _ in 0..100 {
        let segment = Segment {
            center: random_vector::<S>(&mut rng, -1.0, 1.0),
            direction: random_unit_vector::<S>(&mut rng),
            half_length: random_scalar::<S>(&mut rng, 0.0, 0.5),
        };
        let point = Point {
            center: random_vector::<S>(&mut rng, -1.0, 1.0),
        };

        let result = distance_squared_point_segment(&point, &segment);
        let expected_u = clamp_scalar(
            (point.center - segment.center).dot(&segment.direction),
            -segment.half_length,
            segment.half_length,
        );
        let expected_distance_squared =
            (segment.center + segment.direction * expected_u - point.center).norm_squared();

        assert_scalar_approx(result.segment_parameter, expected_u, qp_tolerance);
        assert_scalar_approx(
            result.distance_squared,
            expected_distance_squared,
            distance_tolerance,
        );
    }

    let point = Point {
        center: vec3::<S>(0.0, 0.0, 0.0),
    };
    let valid_direction = vec3::<S>(1.0, 0.0, 0.0);
    let invalid_direction = vec3::<S>(10.0, 0.0, 0.0);

    let _ = distance_squared_point_segment(
        &point,
        &Segment {
            center: point.center,
            direction: invalid_direction,
            half_length: S::one(),
        },
    );

    let result = panic::catch_unwind(panic::AssertUnwindSafe(|| {
        let _ = distance_squared_point_segment_with_debug(
            &point,
            &Segment {
                center: point.center,
                direction: valid_direction,
                half_length: -S::one(),
            },
            DebugOptions::PERFORM_EXPENSIVE_INPUT_CHECKS,
        );
    }));
    assert!(result.is_err());

    let result = panic::catch_unwind(panic::AssertUnwindSafe(|| {
        let _ = distance_squared_point_segment_with_debug(
            &point,
            &Segment {
                center: point.center,
                direction: invalid_direction,
                half_length: S::one(),
            },
            DebugOptions::PERFORM_EXPENSIVE_INPUT_CHECKS,
        );
    }));
    assert!(result.is_err());
}

fn assert_distance_point_box<S>()
where
    S: RealField + Float + Debug,
{
    let qp_tolerance = S::epsilon() * scalar(100.0);
    let distance_tolerance = qp_tolerance * scalar(10.0);
    let mut rng = ChaCha8Rng::seed_from_u64(0x600d_f00d_u64);

    for _ in 0..100 {
        let point = Point {
            center: random_vector::<S>(&mut rng, -1.0, 1.0),
        };
        let oriented_box = Box {
            center: random_vector::<S>(&mut rng, -1.0, 1.0),
            box_rotation_world: random_rotation::<S>(&mut rng),
            half_lengths: random_vector::<S>(&mut rng, 0.0, 1.0),
        };

        let result = distance_squared_point_box(&point, &oriented_box);
        let point_box = oriented_box.box_rotation_world * (point.center - oriented_box.center);
        let expected_point = Vector3x::new(
            clamp_scalar(
                point_box[0],
                -oriented_box.half_lengths[0],
                oriented_box.half_lengths[0],
            ),
            clamp_scalar(
                point_box[1],
                -oriented_box.half_lengths[1],
                oriented_box.half_lengths[1],
            ),
            clamp_scalar(
                point_box[2],
                -oriented_box.half_lengths[2],
                oriented_box.half_lengths[2],
            ),
        );
        let expected_distance_squared = (point_box - expected_point).norm_squared();

        assert_vector_approx(result.point_on_box, expected_point, qp_tolerance);
        assert_scalar_approx(
            result.distance_squared,
            expected_distance_squared,
            distance_tolerance,
        );
    }
}

fn assert_distance_segment_segment<S>()
where
    S: RealField + Float + Debug,
{
    let distance_tolerance = scalar::<S>(5e-4);
    let self_tolerance = distance_tolerance * scalar(10.0);
    let small_direction_component = scalar::<S>(1e-4);
    let mut rng = ChaCha8Rng::seed_from_u64(0x51a7_5eed_u64);

    for iteration in 0..2000 {
        let segment_a = Segment {
            center: random_vector::<S>(&mut rng, -1.0, 1.0),
            direction: random_unit_vector::<S>(&mut rng),
            half_length: random_scalar::<S>(&mut rng, 0.0, 0.5),
        };
        let mut segment_b = Segment {
            center: random_vector::<S>(&mut rng, -1.0, 1.0),
            direction: random_unit_vector::<S>(&mut rng),
            half_length: random_scalar::<S>(&mut rng, 0.0, 0.5),
        };
        match iteration % 6 {
            0 => segment_b.direction = segment_a.direction,
            1 => segment_b.direction = -segment_a.direction,
            2 => {
                segment_b.direction = (segment_a.direction
                    + random_unit_vector::<S>(&mut rng) * small_direction_component)
                    .normalize();
            }
            3 => {
                segment_b.direction = (-segment_a.direction
                    + random_unit_vector::<S>(&mut rng) * small_direction_component)
                    .normalize();
            }
            _ => {}
        }

        let result = distance_squared_segment_segment(&segment_a, &segment_b);
        let dira_dot_dirb = segment_a.direction.dot(&segment_b.direction);
        let det = S::one() - dira_dot_dirb * dira_dot_dirb;
        let parallel_lines_epsilon = S::epsilon() * scalar::<S>(10.0);
        if !(det <= parallel_lines_epsilon && dira_dot_dirb < S::zero()) {
            let point_a = segment_a.center + segment_a.direction * result.segment_a_parameter;
            let point_b = segment_b.center + segment_b.direction * result.segment_b_parameter;
            assert_scalar_approx(
                result.distance_squared,
                (point_a - point_b).norm_squared(),
                self_tolerance,
            );
        }
        assert!(result.distance_squared >= -S::epsilon());

        let dir_a = vec3_f64(&segment_a.direction).normalize();
        let dir_b = vec3_f64(&segment_b.direction).normalize();
        let cen_a = vec3_f64(&segment_a.center);
        let cen_b = vec3_f64(&segment_b.center);
        let delta = cen_a - cen_b;

        let mut cost_matrix = DMatrix::zeros(2, 2);
        let off_diagonal = -2.0 * dir_a.dot(&dir_b);
        cost_matrix[(0, 0)] = 2.0;
        cost_matrix[(0, 1)] = off_diagonal;
        cost_matrix[(1, 0)] = off_diagonal;
        cost_matrix[(1, 1)] = 2.0;

        let mut cost_vector = DVector::zeros(2);
        cost_vector[0] = 2.0 * delta.dot(&dir_a);
        cost_vector[1] = -2.0 * delta.dot(&dir_b);

        let lower_bound = DVector::from_vec(vec![
            -segment_a.half_length.to_f64().unwrap(),
            -segment_b.half_length.to_f64().unwrap(),
        ]);
        let upper_bound = DVector::from_vec(vec![
            segment_a.half_length.to_f64().unwrap(),
            segment_b.half_length.to_f64().unwrap(),
        ]);
        let qp_solution =
            solve_box_qp_bruteforce(&cost_matrix, &cost_vector, &lower_bound, &upper_bound);
        let qp_distance_squared = qp_solution.minimum + delta.norm_squared();
        assert_scalar_approx(
            result.distance_squared,
            scalar(qp_distance_squared),
            distance_tolerance,
        );
    }

    let regression_segment_a = Segment {
        center: vec3::<S>(1.0, 2.0, 3.0),
        direction: vec3::<S>(4.0, 5.0, 6.0).normalize(),
        half_length: scalar(1.0),
    };
    let regression_segment_b = Segment {
        center: vec3::<S>(-1.1, 1.2, -1.3),
        direction: vec3::<S>(1.4, -5.1, 6.1).normalize(),
        half_length: scalar(1.23),
    };
    let regression_result =
        distance_squared_segment_segment(&regression_segment_a, &regression_segment_b);
    assert_scalar_approx(
        regression_result.distance_squared,
        scalar(10.281_187_506_245_159),
        scalar_max(S::epsilon() * scalar(1_000.0), scalar(1e-6)),
    );

    let origin = vec3::<S>(0.0, 0.0, 0.0);
    let valid_direction = vec3::<S>(1.0, 0.0, 0.0);
    let invalid_direction = vec3::<S>(10.0, 0.0, 0.0);

    let _ = distance_squared_segment_segment(
        &Segment {
            center: origin,
            direction: valid_direction,
            half_length: S::one(),
        },
        &Segment {
            center: origin,
            direction: invalid_direction,
            half_length: S::one(),
        },
    );
    let _ = distance_squared_segment_segment(
        &Segment {
            center: origin,
            direction: invalid_direction,
            half_length: S::one(),
        },
        &Segment {
            center: origin,
            direction: valid_direction,
            half_length: S::one(),
        },
    );

    let assert_debug_panics = |segment_a: Segment<S>, segment_b: Segment<S>| {
        let result = panic::catch_unwind(panic::AssertUnwindSafe(|| {
            let _ = distance_squared_segment_segment_with_debug(
                &segment_a,
                &segment_b,
                DebugOptions::PERFORM_EXPENSIVE_INPUT_CHECKS,
            );
        }));
        assert!(result.is_err());
    };

    assert_debug_panics(
        Segment {
            center: origin,
            direction: valid_direction,
            half_length: S::one(),
        },
        Segment {
            center: origin,
            direction: valid_direction,
            half_length: -S::one(),
        },
    );
    assert_debug_panics(
        Segment {
            center: origin,
            direction: valid_direction,
            half_length: S::one(),
        },
        Segment {
            center: origin,
            direction: invalid_direction,
            half_length: S::one(),
        },
    );
    assert_debug_panics(
        Segment {
            center: origin,
            direction: valid_direction,
            half_length: -S::one(),
        },
        Segment {
            center: origin,
            direction: valid_direction,
            half_length: S::one(),
        },
    );
    assert_debug_panics(
        Segment {
            center: origin,
            direction: invalid_direction,
            half_length: S::one(),
        },
        Segment {
            center: origin,
            direction: valid_direction,
            half_length: S::one(),
        },
    );
}

fn assert_distance_segment_box<S>()
where
    S: RealField + Float + Debug,
{
    let distance_tolerance = scalar_max(S::epsilon() * scalar(1_000.0), scalar(1e-9));
    let self_tolerance = distance_tolerance * scalar(10.0);
    let mut rng = ChaCha8Rng::seed_from_u64(0x05e9_b0a5_u64);
    let mut edge_parallel_case_no = 0usize;
    let mut face_parallel_case_no = 0usize;

    for iteration in 0..1000 {
        let mut segment = Segment {
            center: random_vector::<S>(&mut rng, -1.0, 1.0),
            direction: random_unit_vector::<S>(&mut rng),
            half_length: random_scalar::<S>(&mut rng, 0.0, 0.5),
        };
        let oriented_box = Box {
            center: random_vector::<S>(&mut rng, -1.0, 1.0),
            box_rotation_world: random_rotation::<S>(&mut rng),
            half_lengths: random_vector::<S>(&mut rng, 0.0, 1.0),
        };

        if iteration % 10 == 0 {
            segment.direction = box_axis_in_world(&oriented_box, edge_parallel_case_no % 3);
            if edge_parallel_case_no % 2 == 1 {
                segment.direction = -segment.direction;
            }
            edge_parallel_case_no += 1;
        } else if iteration % 5 == 0 {
            let ui = face_parallel_case_no % 3;
            let vi = [1usize, 2, 0];
            let wi = [2usize, 0, 1];
            segment.direction = (box_axis_in_world(&oriented_box, vi[ui])
                * random_scalar::<S>(&mut rng, 0.05, 0.5)
                + box_axis_in_world(&oriented_box, wi[ui])
                    * random_scalar::<S>(&mut rng, 0.05, 0.5))
            .normalize();
            if face_parallel_case_no % 2 == 1 {
                segment.direction = -segment.direction;
            }
            face_parallel_case_no += 1;
        }

        let result = distance_squared_segment_box(&segment, &oriented_box);
        let box_point =
            oriented_box.center + oriented_box.box_rotation_world.transpose() * result.point_on_box;
        let segment_point = segment.center + segment.direction * result.segment_parameter;
        assert_scalar_approx(
            result.distance_squared,
            (box_point - segment_point).norm_squared(),
            self_tolerance,
        );
        assert_world_point_on_box(box_point, &oriented_box, self_tolerance);
        for index in 0..3 {
            assert!(
                result.point_on_box[index] >= -oriented_box.half_lengths[index] - self_tolerance
                    && result.point_on_box[index]
                        <= oriented_box.half_lengths[index] + self_tolerance
            );
        }

        let mut cost_matrix = DMatrix::zeros(4, 4);
        for index in 0..4 {
            cost_matrix[(index, index)] = 2.0;
        }
        let rotation = oriented_box
            .box_rotation_world
            .map(|value| value.to_f64().unwrap());
        let direction = vec3_f64(&segment.direction);
        let off_diagonal = -2.0 * rotation * direction;
        for row in 0..3 {
            cost_matrix[(row, 3)] = off_diagonal[row];
            cost_matrix[(3, row)] = off_diagonal[row];
        }

        let delta = vec3_f64(&oriented_box.center) - vec3_f64(&segment.center);
        let mut cost_vector = DVector::zeros(4);
        let head = 2.0 * rotation * delta;
        for row in 0..3 {
            cost_vector[row] = head[row];
        }
        cost_vector[3] = -2.0 * delta.dot(&direction);

        let lower_bound = DVector::from_vec(vec![
            -oriented_box.half_lengths[0].to_f64().unwrap(),
            -oriented_box.half_lengths[1].to_f64().unwrap(),
            -oriented_box.half_lengths[2].to_f64().unwrap(),
            -segment.half_length.to_f64().unwrap(),
        ]);
        let upper_bound = DVector::from_vec(vec![
            oriented_box.half_lengths[0].to_f64().unwrap(),
            oriented_box.half_lengths[1].to_f64().unwrap(),
            oriented_box.half_lengths[2].to_f64().unwrap(),
            segment.half_length.to_f64().unwrap(),
        ]);
        let qp_solution =
            solve_box_qp_bruteforce(&cost_matrix, &cost_vector, &lower_bound, &upper_bound);
        let qp_distance_squared = qp_solution.minimum + delta.norm_squared();
        assert_scalar_approx(
            result.distance_squared,
            scalar(qp_distance_squared),
            distance_tolerance,
        );
    }
}

fn assert_distance_box_box<S>()
where
    S: RealField + Float + Debug,
{
    let distance_tolerance = scalar::<S>(1e-5);
    let point_tolerance = scalar_max(distance_tolerance, scalar(1e-9));
    let mut rng = ChaCha8Rng::seed_from_u64(0xb0b0_b0b0_u64);

    for _ in 0..68 {
        let box_a = Box {
            center: random_vector::<S>(&mut rng, -1.0, 1.0),
            box_rotation_world: random_rotation::<S>(&mut rng),
            half_lengths: random_vector::<S>(&mut rng, 0.0, 1.0),
        };
        let box_b = Box {
            center: random_vector::<S>(&mut rng, -1.0, 1.0),
            box_rotation_world: random_rotation::<S>(&mut rng),
            half_lengths: random_vector::<S>(&mut rng, 0.0, 1.0),
        };

        let result = distance_squared_box_box(&box_a, &box_b);
        assert_scalar_approx(
            result.distance_squared,
            (result.point_on_object_a - result.point_on_object_b).norm_squared(),
            point_tolerance,
        );
        assert_world_point_on_box(result.point_on_object_a, &box_a, point_tolerance);
        assert_world_point_on_box(result.point_on_object_b, &box_b, point_tolerance);

        let rotation_a = box_a
            .box_rotation_world
            .map(|value| value.to_f64().unwrap());
        let rotation_b = box_b
            .box_rotation_world
            .map(|value| value.to_f64().unwrap());
        let delta_position = vec3_f64(&box_a.center) - vec3_f64(&box_b.center);
        let rotation_a_b_t = rotation_a * rotation_b.transpose();
        let rotation_b_a_t = rotation_b * rotation_a.transpose();

        let mut cost_matrix = DMatrix::zeros(6, 6);
        for index in 0..3 {
            cost_matrix[(index, index)] = 2.0;
            cost_matrix[(3 + index, 3 + index)] = 2.0;
            for j in 0..3 {
                cost_matrix[(index, 3 + j)] = -2.0 * rotation_a_b_t[(index, j)];
                cost_matrix[(3 + index, j)] = -2.0 * rotation_b_a_t[(index, j)];
            }
        }

        let mut cost_vector = DVector::zeros(6);
        let head = 2.0 * rotation_a * delta_position;
        let tail = -2.0 * rotation_b * delta_position;
        for index in 0..3 {
            cost_vector[index] = head[index];
            cost_vector[3 + index] = tail[index];
        }

        let lower_bound = DVector::from_vec(vec![
            -box_a.half_lengths[0].to_f64().unwrap(),
            -box_a.half_lengths[1].to_f64().unwrap(),
            -box_a.half_lengths[2].to_f64().unwrap(),
            -box_b.half_lengths[0].to_f64().unwrap(),
            -box_b.half_lengths[1].to_f64().unwrap(),
            -box_b.half_lengths[2].to_f64().unwrap(),
        ]);
        let upper_bound = DVector::from_vec(vec![
            box_a.half_lengths[0].to_f64().unwrap(),
            box_a.half_lengths[1].to_f64().unwrap(),
            box_a.half_lengths[2].to_f64().unwrap(),
            box_b.half_lengths[0].to_f64().unwrap(),
            box_b.half_lengths[1].to_f64().unwrap(),
            box_b.half_lengths[2].to_f64().unwrap(),
        ]);
        let qp_solution =
            solve_box_qp_bruteforce(&cost_matrix, &cost_vector, &lower_bound, &upper_bound);
        let qp_distance_squared = qp_solution.minimum + delta_position.norm_squared();
        assert_scalar_approx(
            result.distance_squared,
            scalar(qp_distance_squared),
            distance_tolerance,
        );
    }

    let box_a = Box {
        center: vec3::<S>(0.0, 0.0, 0.0),
        half_lengths: vec3::<S>(3.75e-1, 3.75e-1, 1.25e-1),
        box_rotation_world: nalgebra::Matrix3::identity(),
    };
    let box_b = Box {
        center: vec3::<S>(-1.3406400765687365e-1, -1.4049287177042302e-1, 0.0),
        half_lengths: vec3::<S>(5e-2, 5e-2, 2.5e-1),
        box_rotation_world: nalgebra::Matrix3::new(
            scalar(-1.4112000805986713e-1),
            scalar(-9.899924966004454e-1),
            scalar(0.0),
            scalar(9.899924966004454e-1),
            scalar(-1.4112000805986713e-1),
            scalar(0.0),
            scalar(0.0),
            scalar(0.0),
            scalar(1.0),
        ),
    };
    let result = distance_squared_box_box(&box_a, &box_b);
    assert!(result.distance_squared <= S::zero());
}

#[test]
fn geometry_helpers_match_source_behavior_for_f32_and_f64() {
    assert_geometry_suite::<f32>();
    assert_geometry_suite::<f64>();
}

#[test]
fn point_point_distance_matches_source_case_for_f32_and_f64() {
    assert_distance_point_point::<f32>();
    assert_distance_point_point::<f64>();
}

#[test]
fn point_segment_distance_matches_qp_reference_and_debug_checks() {
    assert_distance_point_segment::<f32>();
    assert_distance_point_segment::<f64>();
}

#[test]
fn point_box_distance_matches_qp_reference_for_f32_and_f64() {
    assert_distance_point_box::<f32>();
    assert_distance_point_box::<f64>();
}

#[test]
fn segment_segment_distance_matches_qp_reference_and_debug_checks() {
    assert_distance_segment_segment::<f32>();
    assert_distance_segment_segment::<f64>();
}

fn assert_segment_segment_exact_anti_parallel_parameters<S>()
where
    S: RealField + Float + Debug,
{
    let segment_a = Segment {
        center: vec3::<S>(0.0, 0.0, 0.0),
        direction: vec3::<S>(1.0, 0.0, 0.0),
        half_length: scalar(1.0),
    };
    let segment_b = Segment {
        center: vec3::<S>(0.5, 0.0, 0.0),
        direction: vec3::<S>(-1.0, 0.0, 0.0),
        half_length: scalar(0.5),
    };

    let result = distance_squared_segment_segment(&segment_a, &segment_b);
    let tolerance = scalar_max(S::epsilon() * scalar(10.0), scalar(1e-6));
    assert_scalar_approx(result.distance_squared, S::zero(), tolerance);
    assert_scalar_approx(result.segment_a_parameter, scalar(0.75), tolerance);
    assert_scalar_approx(result.segment_b_parameter, scalar(0.25), tolerance);
}

#[test]
fn segment_segment_exact_anti_parallel_parameters_match_source_behavior() {
    assert_segment_segment_exact_anti_parallel_parameters::<f32>();
    assert_segment_segment_exact_anti_parallel_parameters::<f64>();
}

#[test]
fn segment_box_distance_matches_qp_reference_and_self_consistency() {
    assert_distance_segment_box::<f32>();
    assert_distance_segment_box::<f64>();
}

#[test]
fn box_box_distance_matches_qp_reference_and_robustness_regression() {
    assert_distance_box_box::<f32>();
    assert_distance_box_box::<f64>();
}
