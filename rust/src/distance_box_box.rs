use nalgebra::RealField;
use num_traits::Float;

use crate::cc_check;
use crate::debug_options::DebugOptions;
use crate::distance_segment_box::distance_squared as distance_squared_segment_box;
use crate::eigenmath::{Matrix3x, Vector3x};
use crate::geometry::{Box, BoxFace, Segment};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ObjectObjectResult<Scalar>
where
    Scalar: RealField + Float,
{
    pub distance_squared: Scalar,
    pub point_on_object_a: Vector3x<Scalar>,
    pub point_on_object_b: Vector3x<Scalar>,
}

fn scalar_max_value<Scalar>() -> Scalar
where
    Scalar: RealField + Float,
{
    <Scalar as Float>::max_value()
}

fn scalar_copysign<Scalar>(magnitude: Scalar, sign: Scalar) -> Scalar
where
    Scalar: RealField + Float,
{
    <Scalar as Float>::copysign(magnitude, sign)
}

fn dummy_precision<Scalar>() -> Scalar
where
    Scalar: RealField + Float,
{
    if Scalar::epsilon() > Scalar::from(1e-8).unwrap() {
        Scalar::from(1e-5).unwrap()
    } else {
        Scalar::from(1e-12).unwrap()
    }
}

fn local_to_world_point<Scalar>(
    oriented_box: &Box<Scalar>,
    point_box: &Vector3x<Scalar>,
) -> Vector3x<Scalar>
where
    Scalar: RealField + Float,
{
    oriented_box.center + oriented_box.box_rotation_world.transpose() * point_box
}

fn local_axis_in_world<Scalar>(oriented_box: &Box<Scalar>, axis: usize) -> Vector3x<Scalar>
where
    Scalar: RealField + Float,
{
    Vector3x::new(
        oriented_box.box_rotation_world[(axis, 0)],
        oriented_box.box_rotation_world[(axis, 1)],
        oriented_box.box_rotation_world[(axis, 2)],
    )
}

fn face_edges<Scalar>(oriented_box: &Box<Scalar>, face: BoxFace<Scalar>) -> [Segment<Scalar>; 4]
where
    Scalar: RealField + Float,
{
    let uindex = BoxFace::<Scalar>::U_INDICES[face.index];
    let vindex = BoxFace::<Scalar>::V_INDICES[face.index];
    let windex = BoxFace::<Scalar>::W_INDICES[face.index];

    let direction_u = local_axis_in_world(oriented_box, uindex);
    let direction_v = local_axis_in_world(oriented_box, vindex);

    let mut point_box = Vector3x::zeros();
    point_box[uindex] = oriented_box.half_lengths[uindex];
    point_box[vindex] = Scalar::zero();
    point_box[windex] = face.offset;
    let edge_u_pos = Segment {
        center: local_to_world_point(oriented_box, &point_box),
        direction: direction_v,
        half_length: oriented_box.half_lengths[vindex],
    };

    point_box[uindex] = -oriented_box.half_lengths[uindex];
    let edge_u_neg = Segment {
        center: local_to_world_point(oriented_box, &point_box),
        direction: direction_v,
        half_length: oriented_box.half_lengths[vindex],
    };

    point_box[uindex] = Scalar::zero();
    point_box[vindex] = oriented_box.half_lengths[vindex];
    let edge_v_pos = Segment {
        center: local_to_world_point(oriented_box, &point_box),
        direction: direction_u,
        half_length: oriented_box.half_lengths[uindex],
    };

    point_box[vindex] = -oriented_box.half_lengths[vindex];
    let edge_v_neg = Segment {
        center: local_to_world_point(oriented_box, &point_box),
        direction: direction_u,
        half_length: oriented_box.half_lengths[uindex],
    };

    [edge_u_pos, edge_u_neg, edge_v_pos, edge_v_neg]
}

fn consider_segment_against_box<Scalar>(
    segment: &Segment<Scalar>,
    oriented_box: &Box<Scalar>,
    segment_is_box_a: bool,
    min_distance_squared: &mut Scalar,
    min_point_a: &mut Vector3x<Scalar>,
    min_point_b: &mut Vector3x<Scalar>,
) where
    Scalar: RealField + Float,
{
    let mut result = distance_squared_segment_box(segment, oriented_box);
    if result.distance_squared < dummy_precision::<Scalar>() {
        result.distance_squared = Scalar::zero();
    }
    if result.distance_squared < *min_distance_squared {
        let segment_point = segment.center + segment.direction * result.segment_parameter;
        let point_on_box = local_to_world_point(oriented_box, &result.point_on_box);
        *min_distance_squared = result.distance_squared;
        if segment_is_box_a {
            *min_point_a = segment_point;
            *min_point_b = point_on_box;
        } else {
            *min_point_a = point_on_box;
            *min_point_b = segment_point;
        }
    }
}

pub fn distance_squared<Scalar>(
    box_a: &Box<Scalar>,
    box_b: &Box<Scalar>,
) -> ObjectObjectResult<Scalar>
where
    Scalar: RealField + Float,
{
    distance_squared_with_debug(box_a, box_b, DebugOptions::NONE)
}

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

    for face_b in box_b_faces {
        for edge in face_edges(box_b, face_b) {
            consider_segment_against_box(
                &edge,
                box_a,
                false,
                &mut min_distance_squared,
                &mut min_point_a,
                &mut min_point_b,
            );
        }
    }

    for face_a in box_a_faces {
        for edge in face_edges(box_a, face_a) {
            consider_segment_against_box(
                &edge,
                box_b,
                true,
                &mut min_distance_squared,
                &mut min_point_a,
                &mut min_point_b,
            );
        }
    }

    ObjectObjectResult {
        distance_squared: min_distance_squared,
        point_on_object_a: min_point_a,
        point_on_object_b: min_point_b,
    }
}
