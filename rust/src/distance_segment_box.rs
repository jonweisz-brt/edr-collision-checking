use nalgebra::RealField;
use num_traits::Float;

use crate::cc_check;
use crate::cc_check_ge;
use crate::cc_check_le;
use crate::debug_options::DebugOptions;
use crate::distance_point_box::point_box_distance_squared;
use crate::eigenmath::{saturate, Matrix3x, Vector3x};
use crate::geometry::{Box, BoxFace, Segment};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SegmentBoxResult<Scalar>
where
    Scalar: RealField + Float,
{
    pub distance_squared: Scalar,
    pub segment_parameter: Scalar,
    pub point_on_box: Vector3x<Scalar>,
}

fn scalar_abs<Scalar>(value: Scalar) -> Scalar
where
    Scalar: RealField + Float,
{
    <Scalar as Float>::abs(value)
}

fn axis_parallel_line_box_distance_squared<Scalar>(
    axis: usize,
    segment_center: &Vector3x<Scalar>,
    box_half_lengths: &Vector3x<Scalar>,
) -> SegmentBoxResult<Scalar>
where
    Scalar: RealField + Float,
{
    let segment_parameter = box_half_lengths[axis] - segment_center[axis];
    let mut projected_segment_center = *segment_center;
    projected_segment_center[axis] += segment_parameter;
    let closest_on_box = Vector3x::new(
        saturate(projected_segment_center[0], box_half_lengths[0]),
        saturate(projected_segment_center[1], box_half_lengths[1]),
        saturate(projected_segment_center[2], box_half_lengths[2]),
    );
    SegmentBoxResult {
        distance_squared: (projected_segment_center - closest_on_box).norm_squared(),
        segment_parameter,
        point_on_box: closest_on_box,
    }
}

fn face_parallel_line_box_distance_squared<Scalar>(
    plane_index: usize,
    direction: &Vector3x<Scalar>,
    segment_center: Vector3x<Scalar>,
    box_half_lengths: &Vector3x<Scalar>,
) -> SegmentBoxResult<Scalar>
where
    Scalar: RealField + Float,
{
    cc_check_ge!(plane_index, 0_usize);
    cc_check_le!(plane_index, 2_usize);

    let uindex = BoxFace::<Scalar>::U_INDICES[plane_index];
    let vindex = BoxFace::<Scalar>::V_INDICES[plane_index];
    let windex = BoxFace::<Scalar>::W_INDICES[plane_index];

    let cross_plus = direction[uindex] * segment_center[vindex];
    let cross_minus = direction[vindex] * segment_center[uindex];
    let (box_corner_u, box_corner_v) = if cross_plus > cross_minus {
        (-box_half_lengths[uindex], box_half_lengths[vindex])
    } else {
        (box_half_lengths[uindex], -box_half_lengths[vindex])
    };

    let mut line_parameter = direction[uindex] * (box_corner_u - segment_center[uindex])
        + direction[vindex] * (box_corner_v - segment_center[vindex]);
    let mut line_point = Vector3x::zeros();
    line_point[uindex] = segment_center[uindex] + line_parameter * direction[uindex];
    line_point[vindex] = segment_center[vindex] + line_parameter * direction[vindex];
    line_point[windex] = segment_center[windex];

    if ((box_corner_u > Scalar::zero()) && (line_point[uindex] < box_corner_u))
        || ((box_corner_u < Scalar::zero()) && (line_point[uindex] > box_corner_u))
    {
        line_point[uindex] = box_corner_u;
        line_parameter = (line_point[uindex] - segment_center[uindex]) / direction[uindex];
        line_point[vindex] = segment_center[vindex] + direction[vindex] * line_parameter;

        if line_point[vindex] > box_half_lengths[vindex] {
            line_point[vindex] = box_half_lengths[vindex];
            line_parameter = (line_point[vindex] - segment_center[vindex]) / direction[vindex];
            line_point[uindex] = segment_center[uindex] + direction[uindex] * line_parameter;
        } else if line_point[vindex] < -box_half_lengths[vindex] {
            line_point[vindex] = -box_half_lengths[vindex];
            line_parameter = (line_point[vindex] - segment_center[vindex]) / direction[vindex];
            line_point[uindex] = segment_center[uindex] + direction[uindex] * line_parameter;
        }
    }

    let closest_on_box = Vector3x::new(
        saturate(line_point[0], box_half_lengths[0]),
        saturate(line_point[1], box_half_lengths[1]),
        saturate(line_point[2], box_half_lengths[2]),
    );
    SegmentBoxResult {
        distance_squared: (line_point - closest_on_box).norm_squared(),
        segment_parameter: line_parameter,
        point_on_box: closest_on_box,
    }
}

fn line_face_distance_squared<Scalar>(
    plane_index: usize,
    direction: &Vector3x<Scalar>,
    segment_center: Vector3x<Scalar>,
    box_half_lengths: &Vector3x<Scalar>,
) -> SegmentBoxResult<Scalar>
where
    Scalar: RealField + Float,
{
    cc_check_ge!(plane_index, 0_usize);
    cc_check_le!(plane_index, 2_usize);

    let uindex = BoxFace::<Scalar>::U_INDICES[plane_index];
    let vindex = BoxFace::<Scalar>::V_INDICES[plane_index];
    let windex = BoxFace::<Scalar>::W_INDICES[plane_index];

    let sintersect = (box_half_lengths[windex] - segment_center[windex]) / direction[windex];
    let uintersect = segment_center[uindex] + sintersect * direction[uindex];
    let vintersect = segment_center[vindex] + sintersect * direction[vindex];
    if scalar_abs(uintersect) < box_half_lengths[uindex]
        && scalar_abs(vintersect) < box_half_lengths[vindex]
    {
        let mut intersect_point = Vector3x::zeros();
        intersect_point[windex] = box_half_lengths[windex];
        intersect_point[uindex] = uintersect;
        intersect_point[vindex] = vintersect;
        return SegmentBoxResult {
            distance_squared: Scalar::zero(),
            segment_parameter: sintersect,
            point_on_box: intersect_point,
        };
    }

    let direction_squared = direction.component_mul(direction);
    let w_pos_offset = box_half_lengths[windex] - segment_center[windex];
    let u_neg_offset = -box_half_lengths[uindex] - segment_center[uindex];
    let v_neg_offset = -box_half_lengths[vindex] - segment_center[vindex];

    let mut face_point_u = Vector3x::zeros();
    face_point_u[windex] = box_half_lengths[windex];
    face_point_u[uindex] = -box_half_lengths[uindex];
    let mut smin_u = (direction[uindex] * u_neg_offset + direction[windex] * w_pos_offset)
        / (direction_squared[uindex] + direction_squared[windex]);
    face_point_u[vindex] = saturate(
        segment_center[vindex] + direction[vindex] * smin_u,
        box_half_lengths[vindex],
    );
    smin_u = direction.dot(&(face_point_u - segment_center));
    let distance_squared_u = (segment_center + direction * smin_u - face_point_u).norm_squared();

    let mut face_point_v = Vector3x::zeros();
    face_point_v[windex] = box_half_lengths[windex];
    face_point_v[vindex] = -box_half_lengths[vindex];
    let mut smin_v = (direction[vindex] * v_neg_offset + direction[windex] * w_pos_offset)
        / (direction_squared[vindex] + direction_squared[windex]);
    face_point_v[uindex] = saturate(
        segment_center[uindex] + direction[uindex] * smin_v,
        box_half_lengths[uindex],
    );
    smin_v = direction.dot(&(face_point_v - segment_center));
    let distance_squared_v = (segment_center + direction * smin_v - face_point_v).norm_squared();

    if distance_squared_u < distance_squared_v {
        SegmentBoxResult {
            distance_squared: distance_squared_u,
            segment_parameter: smin_u,
            point_on_box: face_point_u,
        }
    } else {
        SegmentBoxResult {
            distance_squared: distance_squared_v,
            segment_parameter: smin_v,
            point_on_box: face_point_v,
        }
    }
}

fn line_box_distance_squared<Scalar>(
    direction: &Vector3x<Scalar>,
    segment_center: &Vector3x<Scalar>,
    box_half_lengths: &Vector3x<Scalar>,
) -> SegmentBoxResult<Scalar>
where
    Scalar: RealField + Float,
{
    let parallel_epsilon = Scalar::epsilon() * Scalar::from(100.0).unwrap();
    let abs_direction = direction.map(scalar_abs);

    if abs_direction[0] < parallel_epsilon {
        if abs_direction[1] < parallel_epsilon {
            return axis_parallel_line_box_distance_squared(2, segment_center, box_half_lengths);
        }
        if abs_direction[2] < parallel_epsilon {
            return axis_parallel_line_box_distance_squared(1, segment_center, box_half_lengths);
        }
        return face_parallel_line_box_distance_squared(
            0,
            direction,
            *segment_center,
            box_half_lengths,
        );
    }
    if abs_direction[1] < parallel_epsilon {
        if abs_direction[2] < parallel_epsilon {
            return axis_parallel_line_box_distance_squared(0, segment_center, box_half_lengths);
        }
        return face_parallel_line_box_distance_squared(
            1,
            direction,
            *segment_center,
            box_half_lengths,
        );
    }
    if abs_direction[2] < parallel_epsilon {
        return face_parallel_line_box_distance_squared(
            2,
            direction,
            *segment_center,
            box_half_lengths,
        );
    }

    let cross = direction.cross(&(segment_center - box_half_lengths));
    let face_index = if cross[2] < Scalar::zero() {
        if cross[1] > Scalar::zero() {
            0
        } else {
            2
        }
    } else if cross[0] < Scalar::zero() {
        1
    } else {
        2
    };

    line_face_distance_squared(face_index, direction, *segment_center, box_half_lengths)
}

pub fn distance_squared<Scalar>(
    segment: &Segment<Scalar>,
    oriented_box: &Box<Scalar>,
) -> SegmentBoxResult<Scalar>
where
    Scalar: RealField + Float,
{
    distance_squared_with_debug(segment, oriented_box, DebugOptions::NONE)
}

pub fn distance_squared_with_debug<Scalar>(
    segment: &Segment<Scalar>,
    oriented_box: &Box<Scalar>,
    debug_options: DebugOptions,
) -> SegmentBoxResult<Scalar>
where
    Scalar: RealField + Float,
{
    if debug_options.contains(DebugOptions::PERFORM_EXPENSIVE_INPUT_CHECKS) {
        cc_check!(
            scalar_abs(segment.direction.norm_squared() - Scalar::one())
                < Scalar::epsilon() * Scalar::from(10.0).unwrap(),
            "segment.direction.squaredNorm() must be close to 1"
        );
        cc_check!(
            segment.half_length >= Scalar::zero(),
            "segment.half_length must be non-negative"
        );
        cc_check!(
            oriented_box
                .half_lengths
                .iter()
                .all(|value| *value >= Scalar::zero()),
            "box.half_lengths must be positive."
        );
        cc_check!(
            (oriented_box.box_rotation_world * oriented_box.box_rotation_world.transpose()
                - Matrix3x::identity())
            .norm()
                < Scalar::epsilon() * Scalar::from(10.0).unwrap(),
            "box.box_rotation_world must be a valid rotation matrix."
        );
    }

    let segment_center = oriented_box.box_rotation_world * (segment.center - oriented_box.center);
    let direction = oriented_box.box_rotation_world * segment.direction;
    let signs = Vector3x::new(
        if direction[0] >= Scalar::zero() {
            Scalar::one()
        } else {
            -Scalar::one()
        },
        if direction[1] >= Scalar::zero() {
            Scalar::one()
        } else {
            -Scalar::one()
        },
        if direction[2] >= Scalar::zero() {
            Scalar::one()
        } else {
            -Scalar::one()
        },
    );
    let positive_direction = direction.map(scalar_abs);
    let positive_center = segment_center.component_mul(&signs);

    let mut line_result = line_box_distance_squared(
        &positive_direction,
        &positive_center,
        &oriented_box.half_lengths,
    );
    line_result.point_on_box = line_result.point_on_box.component_mul(&signs);

    if line_result.segment_parameter > segment.half_length {
        let segment_point = segment_center + direction * segment.half_length;
        let endpoint_result =
            point_box_distance_squared(&segment_point, &oriented_box.half_lengths);
        SegmentBoxResult {
            distance_squared: endpoint_result.distance_squared,
            segment_parameter: segment.half_length,
            point_on_box: endpoint_result.point_on_box,
        }
    } else if line_result.segment_parameter < -segment.half_length {
        let segment_point = segment_center - direction * segment.half_length;
        let endpoint_result =
            point_box_distance_squared(&segment_point, &oriented_box.half_lengths);
        SegmentBoxResult {
            distance_squared: endpoint_result.distance_squared,
            segment_parameter: -segment.half_length,
            point_on_box: endpoint_result.point_on_box,
        }
    } else {
        line_result
    }
}
