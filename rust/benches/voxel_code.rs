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
    code_to_voxel_index, voxel_index_to_code, Vector3x, VoxelCodeIntCoord, VoxelCodeValue,
};
use criterion::{black_box, criterion_group, criterion_main, Criterion};

fn bench_voxel_index_to_code(c: &mut Criterion) {
    let coords = Vector3x::<VoxelCodeIntCoord>::zeros();

    c.bench_function("voxel_index_to_code", |b| {
        b.iter(|| {
            let code: VoxelCodeValue = black_box(voxel_index_to_code(black_box(coords)));
            black_box(code)
        })
    });
}

fn bench_code_to_voxel_index(c: &mut Criterion) {
    let code: VoxelCodeValue = 0;

    c.bench_function("code_to_voxel_index", |b| {
        b.iter(|| {
            let coords = black_box(code_to_voxel_index(black_box(code)));
            black_box(coords)
        })
    });
}

criterion_group!(
    benches,
    bench_voxel_index_to_code,
    bench_code_to_voxel_index
);
criterion_main!(benches);
