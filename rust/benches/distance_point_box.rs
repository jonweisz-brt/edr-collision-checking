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

use collision_checking::{distance_squared_point_box, rotation_from_rpy, Box, Point, Vector3x};
use criterion::{black_box, criterion_group, criterion_main, Criterion};

fn bench_distance_point_box(c: &mut Criterion) {
    type Scalar = f64;

    let box_ = Box::<Scalar> {
        center: Vector3x::new(-1.0, -2.0, -3.0),
        box_rotation_world: rotation_from_rpy(0.1, 0.2, 0.3),
        half_lengths: Vector3x::new(2.0, 3.0, 4.0),
    };

    // Point location relative to box has no influence on run times.
    let point = Point {
        center: box_.center + 1.5 * box_.half_lengths,
    };

    c.bench_function("distance_point_box", |b| {
        b.iter(|| {
            black_box(distance_squared_point_box(
                black_box(&point),
                black_box(&box_),
            ))
        })
    });
}

criterion_group!(benches, bench_distance_point_box);
criterion_main!(benches);
