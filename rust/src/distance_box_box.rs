use nalgebra::RealField;
use num_traits::Float;

use crate::cc_check;
use crate::debug_options::DebugOptions;
use crate::distance_point_box::point_box_distance_squared;
use crate::eigenmath::{
    dummy_precision, golden_section_search_minimize, scalar_max_value, Matrix3x, Vector3x,
};
use crate::geometry::{Box, BoxFace};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ObjectObjectResult<Scalar>
where
    Scalar: RealField + Float,
{
    pub distance_squared: Scalar,
    pub point_on_object_a: Vector3x<Scalar>,
    pub point_on_object_b: Vector3x<Scalar>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct SegmentBoxFrameResult<Scalar>
where
    Scalar: RealField + Float,
{
    distance_squared: Scalar,
    point_on_box: Vector3x<Scalar>,
    point_on_segment: Vector3x<Scalar>,
}

fn scalar_copysign<Scalar>(magnitude: Scalar, sign: Scalar) -> Scalar
where
    Scalar: RealField + Float,
{
    <Scalar as Float>::copysign(magnitude, sign)
}

fn local_point_to_world<Scalar>(
    oriented_box: &Box<Scalar>,
    point_box: &Vector3x<Scalar>,
) -> Vector3x<Scalar>
where
    Scalar: RealField + Float,
{
    oriented_box.center + oriented_box.box_rotation_world.transpose() * point_box
}

fn segment_box_distance_squared_in_box_frame<Scalar>(
    seg_center: &Vector3x<Scalar>,
    seg_dir: &Vector3x<Scalar>,
    seg_half_length: Scalar,
    box_half_lengths: &Vector3x<Scalar>,
    tolerance: Scalar,
) -> SegmentBoxFrameResult<Scalar>
where
    Scalar: RealField + Float,
{
    let (segment_parameter, distance_squared) = golden_section_search_minimize(
        -seg_half_length,
        seg_half_length,
        |segment_parameter| {
            let segment_point = seg_center + seg_dir * segment_parameter;
            point_box_distance_squared(&segment_point, box_half_lengths).distance_squared
        },
        tolerance,
    );
    let point_on_segment = seg_center + seg_dir * segment_parameter;
    let point_on_box = point_box_distance_squared(&point_on_segment, box_half_lengths).point_on_box;
    SegmentBoxFrameResult {
        distance_squared,
        point_on_box,
        point_on_segment,
    }
}

fn update_min_with_segment_in_box_frame<Scalar>(
    frame_box: &Box<Scalar>,
    seg_center: &Vector3x<Scalar>,
    seg_dir: &Vector3x<Scalar>,
    seg_half_length: Scalar,
    box_half_lengths: &Vector3x<Scalar>,
    segment_is_box_a: bool,
    tolerance: Scalar,
    min_distance_squared: &mut Scalar,
    min_point_a: &mut Vector3x<Scalar>,
    min_point_b: &mut Vector3x<Scalar>,
) where
    Scalar: RealField + Float,
{
    let result = segment_box_distance_squared_in_box_frame(
        seg_center,
        seg_dir,
        seg_half_length,
        box_half_lengths,
        tolerance,
    );
    if result.distance_squared < *min_distance_squared {
        let point_on_box = local_point_to_world(frame_box, &result.point_on_box);
        let point_on_segment = local_point_to_world(frame_box, &result.point_on_segment);
        *min_distance_squared = result.distance_squared;
        if segment_is_box_a {
            *min_point_a = point_on_segment;
            *min_point_b = point_on_box;
        } else {
            *min_point_a = point_on_box;
            *min_point_b = point_on_segment;
        }
    }
}

fn box_face_box_face_distance_squared<Scalar>(
    box_a: &Box<Scalar>,
    box_b: &Box<Scalar>,
    face_a: usize,
    offset_a: Scalar,
    face_b: usize,
    offset_b: Scalar,
) -> ObjectObjectResult<Scalar>
where
    Scalar: RealField + Float,
{
    let mut min_distance_squared = scalar_max_value::<Scalar>();
    let mut min_point_a = Vector3x::zeros();
    let mut min_point_b = Vector3x::zeros();

    let face_a_u = BoxFace::<Scalar>::U_INDICES[face_a];
    let face_a_v = BoxFace::<Scalar>::V_INDICES[face_a];
    let face_a_w = BoxFace::<Scalar>::W_INDICES[face_a];
    let face_b_u = BoxFace::<Scalar>::U_INDICES[face_b];
    let face_b_v = BoxFace::<Scalar>::V_INDICES[face_b];
    let face_b_w = BoxFace::<Scalar>::W_INDICES[face_b];

    let a_rotation_b = box_a.box_rotation_world * box_b.box_rotation_world.transpose();
    let a_rotation_b_t = a_rotation_b.transpose();
    let a_translation_b = box_a.box_rotation_world * (box_b.center - box_a.center);
    let b_translation_a = box_b.box_rotation_world * (box_a.center - box_b.center);
    let tolerance = Scalar::epsilon() * Scalar::from(100.0).unwrap();

    let mut point_box = Vector3x::zeros();

    point_box[face_b_u] = box_b.half_lengths[face_b_u];
    point_box[face_b_v] = Scalar::zero();
    point_box[face_b_w] = offset_b;
    let mut seg_center = a_translation_b.clone() + a_rotation_b * point_box.clone();
    let mut seg_dir = a_rotation_b.column(face_b_v).into_owned();
    let mut seg_half_length = box_b.half_lengths[face_b_v];
    update_min_with_segment_in_box_frame(
        box_a,
        &seg_center,
        &seg_dir,
        seg_half_length,
        &box_a.half_lengths,
        false,
        tolerance,
        &mut min_distance_squared,
        &mut min_point_a,
        &mut min_point_b,
    );

    point_box[face_b_u] = -box_b.half_lengths[face_b_u];
    point_box[face_b_v] = Scalar::zero();
    point_box[face_b_w] = offset_b;
    seg_center = a_translation_b.clone() + a_rotation_b * point_box.clone();
    seg_dir = a_rotation_b.column(face_b_v).into_owned();
    seg_half_length = box_b.half_lengths[face_b_v];
    update_min_with_segment_in_box_frame(
        box_a,
        &seg_center,
        &seg_dir,
        seg_half_length,
        &box_a.half_lengths,
        false,
        tolerance,
        &mut min_distance_squared,
        &mut min_point_a,
        &mut min_point_b,
    );

    point_box[face_b_u] = Scalar::zero();
    point_box[face_b_v] = box_b.half_lengths[face_b_v];
    point_box[face_b_w] = offset_b;
    seg_center = a_translation_b.clone() + a_rotation_b * point_box.clone();
    seg_dir = a_rotation_b.column(face_b_u).into_owned();
    seg_half_length = box_b.half_lengths[face_b_u];
    update_min_with_segment_in_box_frame(
        box_a,
        &seg_center,
        &seg_dir,
        seg_half_length,
        &box_a.half_lengths,
        false,
        tolerance,
        &mut min_distance_squared,
        &mut min_point_a,
        &mut min_point_b,
    );

    point_box[face_b_u] = Scalar::zero();
    point_box[face_b_v] = -box_b.half_lengths[face_b_v];
    point_box[face_b_w] = offset_b;
    seg_center = a_translation_b.clone() + a_rotation_b * point_box.clone();
    seg_dir = a_rotation_b.column(face_b_u).into_owned();
    seg_half_length = box_b.half_lengths[face_b_u];
    update_min_with_segment_in_box_frame(
        box_a,
        &seg_center,
        &seg_dir,
        seg_half_length,
        &box_a.half_lengths,
        false,
        tolerance,
        &mut min_distance_squared,
        &mut min_point_a,
        &mut min_point_b,
    );

    point_box[face_a_u] = box_a.half_lengths[face_a_u];
    point_box[face_a_v] = Scalar::zero();
    point_box[face_a_w] = offset_a;
    seg_center = b_translation_a.clone() + a_rotation_b_t * point_box.clone();
    seg_dir = a_rotation_b_t.column(face_a_v).into_owned();
    seg_half_length = box_a.half_lengths[face_a_v];
    update_min_with_segment_in_box_frame(
        box_b,
        &seg_center,
        &seg_dir,
        seg_half_length,
        &box_b.half_lengths,
        true,
        tolerance,
        &mut min_distance_squared,
        &mut min_point_a,
        &mut min_point_b,
    );

    point_box[face_a_u] = -box_a.half_lengths[face_a_u];
    point_box[face_a_v] = Scalar::zero();
    point_box[face_a_w] = offset_a;
    seg_center = b_translation_a.clone() + a_rotation_b_t * point_box.clone();
    seg_dir = a_rotation_b_t.column(face_a_v).into_owned();
    seg_half_length = box_a.half_lengths[face_a_v];
    update_min_with_segment_in_box_frame(
        box_b,
        &seg_center,
        &seg_dir,
        seg_half_length,
        &box_b.half_lengths,
        true,
        tolerance,
        &mut min_distance_squared,
        &mut min_point_a,
        &mut min_point_b,
    );

    point_box[face_a_u] = Scalar::zero();
    point_box[face_a_v] = box_a.half_lengths[face_a_v];
    point_box[face_a_w] = offset_a;
    seg_center = b_translation_a.clone() + a_rotation_b_t * point_box.clone();
    seg_dir = a_rotation_b_t.column(face_a_u).into_owned();
    seg_half_length = box_a.half_lengths[face_a_u];
    update_min_with_segment_in_box_frame(
        box_b,
        &seg_center,
        &seg_dir,
        seg_half_length,
        &box_b.half_lengths,
        true,
        tolerance,
        &mut min_distance_squared,
        &mut min_point_a,
        &mut min_point_b,
    );

    point_box[face_a_u] = Scalar::zero();
    point_box[face_a_v] = -box_a.half_lengths[face_a_v];
    point_box[face_a_w] = offset_a;
    seg_center = b_translation_a + a_rotation_b_t * point_box.clone();
    seg_dir = a_rotation_b_t.column(face_a_u).into_owned();
    seg_half_length = box_a.half_lengths[face_a_u];
    update_min_with_segment_in_box_frame(
        box_b,
        &seg_center,
        &seg_dir,
        seg_half_length,
        &box_b.half_lengths,
        true,
        tolerance,
        &mut min_distance_squared,
        &mut min_point_a,
        &mut min_point_b,
    );

    ObjectObjectResult {
        distance_squared: min_distance_squared,
        point_on_object_a: min_point_a,
        point_on_object_b: min_point_b,
    }
}

#[inline]
pub fn distance_squared<Scalar>(
    box_a: &Box<Scalar>,
    box_b: &Box<Scalar>,
) -> ObjectObjectResult<Scalar>
where
    Scalar: RealField + Float,
{
    distance_squared_with_debug(box_a, box_b, DebugOptions::NONE)
}

#[inline]
pub fn distance_squared_with_debug<Scalar>(
    box_a: &Box<Scalar>,
    box_b: &Box<Scalar>,
    debug_options: DebugOptions,
) -> ObjectObjectResult<Scalar>
where
    Scalar: RealField + Float,
{
    if debug_options.contains(DebugOptions::PERFORM_EXPENSIVE_INPUT_CHECKS) {
        cc_check!(
            box_a
                .half_lengths
                .iter()
                .all(|value| *value >= Scalar::zero()),
            "box_a.half_lengths must be positive."
        );
        cc_check!(
            (box_a.box_rotation_world * box_a.box_rotation_world.transpose()
                - Matrix3x::identity())
            .norm()
                < Scalar::epsilon() * Scalar::from(10.0).unwrap(),
            "box_a.box_rotation_world must be a valid rotation matrix."
        );
        cc_check!(
            box_b
                .half_lengths
                .iter()
                .all(|value| *value >= Scalar::zero()),
            "box_b.half_lengths must be positive."
        );
        cc_check!(
            (box_b.box_rotation_world * box_b.box_rotation_world.transpose()
                - Matrix3x::identity())
            .norm()
                < Scalar::epsilon() * Scalar::from(10.0).unwrap(),
            "box_b.box_rotation_world must be a valid rotation matrix."
        );
    }

    let a_translation_b = box_a.box_rotation_world * (box_b.center - box_a.center);
    let b_translation_a = box_b.box_rotation_world * (box_a.center - box_b.center);

    let box_a_faces = [
        BoxFace {
            index: 0,
            offset: scalar_copysign(box_a.half_lengths[0], a_translation_b[0]),
        },
        BoxFace {
            index: 1,
            offset: scalar_copysign(box_a.half_lengths[1], a_translation_b[1]),
        },
        BoxFace {
            index: 2,
            offset: scalar_copysign(box_a.half_lengths[2], a_translation_b[2]),
        },
    ];
    let box_b_faces = [
        BoxFace {
            index: 0,
            offset: scalar_copysign(box_b.half_lengths[0], b_translation_a[0]),
        },
        BoxFace {
            index: 1,
            offset: scalar_copysign(box_b.half_lengths[1], b_translation_a[1]),
        },
        BoxFace {
            index: 2,
            offset: scalar_copysign(box_b.half_lengths[2], b_translation_a[2]),
        },
    ];

    let mut min_distance_squared = scalar_max_value::<Scalar>();
    let mut min_point_a = Vector3x::zeros();
    let mut min_point_b = Vector3x::zeros();

    for face_a in box_a_faces {
        for face_b in box_b_faces {
            let mut result = box_face_box_face_distance_squared(
                box_a,
                box_b,
                face_a.index,
                face_a.offset,
                face_b.index,
                face_b.offset,
            );
            if result.distance_squared < dummy_precision::<Scalar>() {
                result.distance_squared = Scalar::zero();
            }
            if result.distance_squared < min_distance_squared {
                min_distance_squared = result.distance_squared;
                min_point_a = result.point_on_object_a;
                min_point_b = result.point_on_object_b;
            }
        }
    }

    ObjectObjectResult {
        distance_squared: min_distance_squared,
        point_on_object_a: min_point_a,
        point_on_object_b: min_point_b,
    }
}
