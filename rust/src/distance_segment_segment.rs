use nalgebra::RealField;
use num_traits::Float;

use crate::cc_check_ge;
use crate::cc_check_lt;
use crate::debug_options::DebugOptions;
use crate::eigenmath::{saturate, Vector3x};
use crate::geometry::Segment;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SegmentSegmentResult<Scalar>
where
    Scalar: RealField + Float,
{
    pub distance_squared: Scalar,
    pub segment_a_parameter: Scalar,
    pub segment_b_parameter: Scalar,
}

fn scalar_abs<Scalar>(value: Scalar) -> Scalar
where
    Scalar: RealField + Float,
{
    <Scalar as Float>::abs(value)
}

fn scalar_max<Scalar>(lhs: Scalar, rhs: Scalar) -> Scalar
where
    Scalar: RealField + Float,
{
    <Scalar as Float>::max(lhs, rhs)
}

fn scalar_min<Scalar>(lhs: Scalar, rhs: Scalar) -> Scalar
where
    Scalar: RealField + Float,
{
    <Scalar as Float>::min(lhs, rhs)
}

fn make_result<Scalar>(
    diff: &Vector3x<Scalar>,
    segment_a: &Segment<Scalar>,
    segment_b: &Segment<Scalar>,
    u: Scalar,
    v: Scalar,
) -> SegmentSegmentResult<Scalar>
where
    Scalar: RealField + Float,
{
    SegmentSegmentResult {
        distance_squared: (diff + segment_a.direction * u - segment_b.direction * v).norm_squared(),
        segment_a_parameter: u,
        segment_b_parameter: v,
    }
}

pub fn distance_squared<Scalar>(
    segment_a: &Segment<Scalar>,
    segment_b: &Segment<Scalar>,
) -> SegmentSegmentResult<Scalar>
where
    Scalar: RealField + Float,
{
    distance_squared_with_debug(segment_a, segment_b, DebugOptions::NONE)
}

pub fn distance_squared_with_debug<Scalar>(
    segment_a: &Segment<Scalar>,
    segment_b: &Segment<Scalar>,
    debug_options: DebugOptions,
) -> SegmentSegmentResult<Scalar>
where
    Scalar: RealField + Float,
{
    if debug_options.contains(DebugOptions::PERFORM_EXPENSIVE_INPUT_CHECKS) {
        cc_check_lt!(
            scalar_abs(segment_a.direction.norm_squared() - Scalar::one()),
            Scalar::epsilon() * Scalar::from(10.0).unwrap(),
            "segment_a.direction.squaredNorm() must be close to 1"
        );
        cc_check_ge!(
            segment_a.half_length,
            Scalar::zero(),
            "segment_a.half_length must be non-negative"
        );
        cc_check_lt!(
            scalar_abs(segment_b.direction.norm_squared() - Scalar::one()),
            Scalar::epsilon() * Scalar::from(10.0).unwrap(),
            "segment_b.direction.squaredNorm() must be close to 1"
        );
        cc_check_ge!(
            segment_b.half_length,
            Scalar::zero(),
            "segment_b.half_length must be non-negative"
        );
    }

    let diff = segment_a.center - segment_b.center;
    let dira_dot_diff = segment_a.direction.dot(&diff);
    let dirb_dot_diff = segment_b.direction.dot(&diff);
    let dira_dot_dirb = segment_a.direction.dot(&segment_b.direction);
    let det = Scalar::one() - dira_dot_dirb * dira_dot_dirb;
    let half_length_det1 = segment_a.half_length * det;
    let half_length_det2 = segment_b.half_length * det;

    let parallel_lines_epsilon = Scalar::epsilon() * Scalar::from(10.0).unwrap();
    if det <= parallel_lines_epsilon {
        let same_direction = dira_dot_dirb > Scalar::zero();
        let dir = if same_direction {
            (segment_a.direction + segment_b.direction) * Scalar::from(0.5).unwrap()
        } else {
            (segment_a.direction - segment_b.direction) * Scalar::from(0.5).unwrap()
        };
        let w_max = segment_a.half_length + segment_b.half_length;
        let w = saturate(-dir.dot(&diff), w_max);
        let distance_squared = (diff + dir * w).norm_squared();
        let v_seed = saturate(Scalar::from(0.5).unwrap() * w, segment_b.half_length);
        let (u, v) = if same_direction {
            let u = saturate(w + v_seed, segment_a.half_length);
            (u, u - w)
        } else {
            let u = saturate(w - v_seed, segment_a.half_length);
            (u, w - u)
        };
        return SegmentSegmentResult {
            distance_squared,
            segment_a_parameter: u,
            segment_b_parameter: v,
        };
    }

    let u_det = -dira_dot_diff + dira_dot_dirb * dirb_dot_diff;
    let v_det = -dira_dot_dirb * dira_dot_diff + dirb_dot_diff;
    if u_det >= -half_length_det1 {
        if u_det <= half_length_det1 {
            if v_det >= -half_length_det2 {
                if v_det <= half_length_det2 {
                    return make_result(&diff, segment_a, segment_b, u_det / det, v_det / det);
                }
                let v = segment_b.half_length;
                let u = saturate(-dira_dot_diff + dira_dot_dirb * v, segment_a.half_length);
                return make_result(&diff, segment_a, segment_b, u, v);
            }
            let v = -segment_b.half_length;
            let u = saturate(-dira_dot_diff + dira_dot_dirb * v, segment_a.half_length);
            return make_result(&diff, segment_a, segment_b, u, v);
        }
        if v_det >= -half_length_det2 {
            if v_det <= half_length_det2 {
                let u = segment_a.half_length;
                let v = saturate(dirb_dot_diff + dira_dot_dirb * u, segment_b.half_length);
                return make_result(&diff, segment_a, segment_b, u, v);
            }
            let mut u = segment_a.half_length;
            let mut v = scalar_max(dirb_dot_diff + dira_dot_dirb * u, -segment_b.half_length);
            if v > segment_b.half_length {
                v = segment_b.half_length;
                u = saturate(-dira_dot_diff + dira_dot_dirb * v, segment_a.half_length);
            }
            return make_result(&diff, segment_a, segment_b, u, v);
        }
        let mut u = segment_a.half_length;
        let mut v = scalar_min(dirb_dot_diff + dira_dot_dirb * u, segment_b.half_length);
        if v < -segment_b.half_length {
            v = -segment_b.half_length;
            u = saturate(-dira_dot_diff + dira_dot_dirb * v, segment_a.half_length);
        }
        return make_result(&diff, segment_a, segment_b, u, v);
    }

    if v_det >= -half_length_det2 {
        if v_det <= half_length_det2 {
            let u = -segment_a.half_length;
            let v = saturate(dirb_dot_diff + dira_dot_dirb * u, segment_b.half_length);
            return make_result(&diff, segment_a, segment_b, u, v);
        }
        let mut u = -segment_a.half_length;
        let mut v = scalar_max(dirb_dot_diff + dira_dot_dirb * u, -segment_b.half_length);
        if v > segment_b.half_length {
            v = segment_b.half_length;
            u = saturate(-dira_dot_diff + dira_dot_dirb * v, segment_a.half_length);
        }
        return make_result(&diff, segment_a, segment_b, u, v);
    }

    let mut u = -segment_a.half_length;
    let mut v = scalar_min(dirb_dot_diff + dira_dot_dirb * u, segment_b.half_length);
    if v < -segment_b.half_length {
        v = -segment_b.half_length;
        u = saturate(-dira_dot_diff + dira_dot_dirb * v, segment_a.half_length);
    }
    make_result(&diff, segment_a, segment_b, u, v)
}

#[cfg(test)]
fn mathematica_code(segment_a: &Segment<f64>, segment_b: &Segment<f64>) -> String {
    let diff = segment_a.center - segment_b.center;
    format!(
        "Minimize[{{({:.10}+({:.10})*u-({:.10})*v)^2+({:.10}+({:.10})*u-({:.10})*v)^2+({:.10}+({:.10})*u-({:.10})*v)^2,u >= {:.10}, u <= {:.10}, v >= {:.10}, v<={:.10}}},{{u,v}}]// FullForm",
        diff[0],
        segment_a.direction[0],
        segment_b.direction[0],
        diff[1],
        segment_a.direction[1],
        segment_b.direction[1],
        diff[2],
        segment_a.direction[2],
        segment_b.direction[2],
        -segment_a.half_length,
        segment_a.half_length,
        -segment_b.half_length,
        segment_b.half_length,
    )
}

#[cfg(test)]
mod tests {
    use super::{distance_squared, mathematica_code};
    use crate::geometry::Segment;
    use crate::Vector3x;

    #[test]
    fn mathematica_code_matches_source_golden_string() {
        let segment_a = Segment {
            center: Vector3x::new(1.0_f64, 2.0, 3.0),
            direction: Vector3x::new(4.0_f64, 5.0, 6.0).normalize(),
            half_length: 1.0_f64,
        };
        let segment_b = Segment {
            center: Vector3x::new(-1.1_f64, 1.2, -1.3),
            direction: Vector3x::new(1.4_f64, -5.1, 6.1).normalize(),
            half_length: 1.23_f64,
        };

        let golden = concat!(
            "Minimize[{(2.1000000000+(0.4558423058)*u-(0.1734086901)*v)^2+",
            "(0.8000000000+(0.5698028823)*u-(-0.6317030853)*v)^2",
            "+(4.3000000000+(0.6837634588)*u-(0.7555664354)*v)^2,",
            "u >= -1.0000000000, u <= 1.0000000000, ",
            "v >= -1.2300000000, v<=1.2300000000},{u,v}]// FullForm"
        );
        assert_eq!(mathematica_code(&segment_a, &segment_b), golden);
    }

    #[test]
    fn source_numeric_regression_matches() {
        let segment_a = Segment {
            center: Vector3x::new(1.0_f64, 2.0, 3.0),
            direction: Vector3x::new(4.0_f64, 5.0, 6.0).normalize(),
            half_length: 1.0_f64,
        };
        let segment_b = Segment {
            center: Vector3x::new(-1.1_f64, 1.2, -1.3),
            direction: Vector3x::new(1.4_f64, -5.1, 6.1).normalize(),
            half_length: 1.23_f64,
        };
        let result = distance_squared(&segment_a, &segment_b);
        assert!((result.distance_squared - 10.281_187_506_245_159_f64).abs() <= 1e-6);
    }
}
