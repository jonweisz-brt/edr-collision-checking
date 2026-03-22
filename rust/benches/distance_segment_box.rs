// Copyright 2023 Google LLC
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

use collision_checking::{distance_squared_segment_box, rotation_from_rpy, Box, Segment, Vector3x};
use criterion::{black_box, criterion_group, criterion_main, Criterion};
use nalgebra::RealField;
use num_traits::{Float, FromPrimitive};

fn bench_distance_segment_box_scalar<Scalar>(c: &mut Criterion, type_name: &str)
where
    Scalar: RealField + Float + FromPrimitive,
{
    let mut group = c.benchmark_group(format!("distance_segment_box_{}", type_name));

    for case in 0..4 {
        group.bench_function(format!("case_{}", case), |b| {
            let box_ = Box::<Scalar> {
                center: Vector3x::new(
                    Scalar::from_f64(-1.0).unwrap(),
                    Scalar::from_f64(-2.0).unwrap(),
                    Scalar::from_f64(-3.0).unwrap(),
                ),
                box_rotation_world: rotation_from_rpy(
                    Scalar::from_f64(0.1).unwrap(),
                    Scalar::from_f64(0.2).unwrap(),
                    Scalar::from_f64(0.3).unwrap(),
                ),
                half_lengths: Vector3x::new(
                    Scalar::from_f64(2.0).unwrap(),
                    Scalar::from_f64(3.0).unwrap(),
                    Scalar::from_f64(4.0).unwrap(),
                ),
            };

            let mut segment = Segment::<Scalar> {
                center: box_.center,
                direction: Vector3x::new(
                    Scalar::from_f64(1.0).unwrap(),
                    Scalar::from_f64(1.0).unwrap(),
                    Scalar::from_f64(1.0).unwrap(),
                )
                .normalize(),
                half_length: Scalar::from_f64(0.4).unwrap(),
            };

            match case {
                0 => {
                    // Segment penetrates box, not parallel to edge.
                    segment.center += box_.half_lengths * Scalar::from_f64(0.5).unwrap();
                }
                1 => {
                    // Segment penetrates box, parallel to edge.
                    segment.center += box_.half_lengths * Scalar::from_f64(0.5).unwrap();
                    segment.direction = Vector3x::y();
                }
                2 => {
                    // Segment outside box, not parallel to box.
                    segment.center += box_.half_lengths * Scalar::from_f64(10.0).unwrap();
                }
                3 => {
                    // Segment outside box, parallel to box.
                    segment.center += box_.half_lengths * Scalar::from_f64(10.0).unwrap();
                    segment.direction = Vector3x::y();
                }
                _ => unreachable!(),
            }

            b.iter(|| {
                black_box(distance_squared_segment_box(
                    black_box(&segment),
                    black_box(&box_),
                ))
            });
        });
    }
    group.finish();
}

fn bench_distance_segment_box(c: &mut Criterion) {
    bench_distance_segment_box_scalar::<f64>(c, "f64");
    bench_distance_segment_box_scalar::<f32>(c, "f32");
}

criterion_group!(benches, bench_distance_segment_box);
criterion_main!(benches);
