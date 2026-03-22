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

use collision_checking::{distance_squared_box_box, rotation_from_rpy, Box, Vector3x};
use criterion::{black_box, criterion_group, criterion_main, Criterion};

fn bench_distance_box_box(c: &mut Criterion) {
    type Scalar = f64;
    let mut group = c.benchmark_group("distance_box_box");

    for case in 0..5 {
        group.bench_function(format!("case_{}", case), |b| {
            let mut box_a = Box::<Scalar>::default();
            let mut box_b = Box::<Scalar>::default();

            box_a.center = Vector3x::new(-1.0, -2.0, -3.0);
            box_a.box_rotation_world = rotation_from_rpy(0.1, 0.2, 0.3);
            box_a.half_lengths = Vector3x::new(2.0, 3.0, 4.0);

            box_b.center = box_a.center;
            box_b.half_lengths = Vector3x::new(0.5, 1.5, 0.4);
            box_b.box_rotation_world = box_a.box_rotation_world;

            match case {
                0 => {
                    // Box B in box A, not parallel.
                    box_b.box_rotation_world = rotation_from_rpy(-0.1, -0.2, 0.35);
                }
                1 => {
                    // Box B in Box A, parallel.
                    // Keep defaults from above
                }
                2 => {
                    // Box B outside box A, fully aligned.
                    box_b.center[0] += 10.0;
                    box_b.center[1] += 11.0;
                    box_b.center[2] += 12.0;
                }
                3 => {
                    // Box B outside box A, not aligned.
                    box_b.box_rotation_world = rotation_from_rpy(-0.1, -0.2, 0.35);
                    box_b.center[0] += 10.0;
                    box_b.center[1] += 11.0;
                    box_b.center[2] += 12.0;
                }
                4 => {
                    // Box B half inside box A.
                    box_b.box_rotation_world = rotation_from_rpy(-0.1, -0.2, 0.35);
                    box_b.center += box_a.half_lengths * 0.6;
                }
                _ => unreachable!(),
            }

            b.iter(|| {
                black_box(distance_squared_box_box(
                    black_box(&box_a),
                    black_box(&box_b),
                ))
            });
        });
    }
    group.finish();
}

criterion_group!(benches, bench_distance_box_box);
criterion_main!(benches);
