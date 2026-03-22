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

use collision_checking::{
    do_overlap_aligned_box_sphere, AlignedBox, Sphere, Vector3x, VoxelMapObject, VoxelMapOptions,
};
use criterion::{criterion_group, criterion_main, Criterion};
use rand::{distributions::Uniform, Rng, SeedableRng};
use rand_chacha::ChaCha8Rng;

// A dummy function for benchmarking to run a computation over spheres in a query range.
fn accumulate_radii_in_box<Scalar>(
    object: &VoxelMapObject<Scalar>,
    box_: &AlignedBox<Scalar>,
) -> Scalar
where
    Scalar: nalgebra::RealField + num_traits::Float,
{
    let mut r = Scalar::zero();
    for node in object.get_in_box_voxel_range(*box_) {
        r += node.sphere.radius;
    }
    r
}

fn interpolate_linear_in_box<Scalar>(
    t: Vector3x<Scalar>,
    low: Vector3x<Scalar>,
    high: Vector3x<Scalar>,
) -> Vector3x<Scalar>
where
    Scalar: nalgebra::RealField + num_traits::Float,
{
    low + t.component_mul(&(high - low))
}

fn bench_in_box_voxel_range(c: &mut Criterion) {
    type Scalar = f64;

    let query_box = AlignedBox {
        low: Vector3x::new(0.0, -1.0, 2.0),
        high: Vector3x::new(1.0, 2.0, 3.0),
    };

    let map_box = AlignedBox {
        low: Vector3x::new(-5.0, -5.0, -5.0),
        high: Vector3x::new(5.0, 5.0, 5.0),
    };

    // Test cases matching the C++ benchmark
    let test_cases = vec![
        (0, 0),
        (0, 1000),
        (0, 10000),
        (0, 100000),
        (1000, 0),
        (1000, 1000),
        (1000, 10000),
        (1000, 100000),
        (10000, 0),
        (10000, 1000),
        (10000, 10000),
        (10000, 100000),
    ];

    let mut group = c.benchmark_group("voxel_map_object");

    for (inside_count, outside_count) in test_cases {
        group.bench_function(format!("{}/{}", inside_count, outside_count), |b| {
            // Generate the spheres
            let mut object = VoxelMapObject::<Scalar>::default();
            object.resize_buffers(outside_count + inside_count);

            // Seed the generator so runs are deterministic
            // Using seed 42 to match eigenmath::kGeneratorTestSeed behavior
            let mut rng = ChaCha8Rng::seed_from_u64(42);
            let dist = Uniform::new(0.0, 1.0);

            // Add elements inside the query box
            for i in 0..inside_count {
                let t = Vector3x::new(rng.sample(dist), rng.sample(dist), rng.sample(dist));
                let center = interpolate_linear_in_box(t, query_box.low, query_box.high);
                object.add_sphere(
                    Sphere {
                        center,
                        radius: 0.0,
                    },
                    i as i32,
                );
            }
            object.update_query_structures(VoxelMapOptions::default());

            // Add elements outside the query box
            let mut i = inside_count;
            while i < object.size() {
                let t = Vector3x::new(rng.sample(dist), rng.sample(dist), rng.sample(dist));
                let center = interpolate_linear_in_box(t, map_box.low, map_box.high);
                let sphere = Sphere {
                    center,
                    radius: 0.0,
                };

                // If the quasi-random sphere is outside the query box, keep it.
                if !do_overlap_aligned_box_sphere(&query_box, &sphere) {
                    object.add_sphere(sphere, i as i32);
                    i += 1;
                }
            }

            b.iter(|| accumulate_radii_in_box(&object, &query_box));
        });
    }

    group.finish();
}

criterion_group!(benches, bench_in_box_voxel_range);
criterion_main!(benches);
