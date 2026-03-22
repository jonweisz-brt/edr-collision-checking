# Rust Criterion Benchmark Results

All C++ Google Benchmark tests have been successfully ported to Rust using criterion. Below are the timing results for apples-to-apples comparison.

## 1. Distance Box-Box Benchmark
Tests distance calculations between two boxes in various configurations.

| Test Case | Description | Rust Time (mean) |
|-----------|-------------|------------------|
| case_0 | Box B in box A, not parallel | 1.1758 µs |
| case_1 | Box B in Box A, parallel | 693.60 ns |
| case_2 | Box B outside box A, fully aligned | 695.82 ns |
| case_3 | Box B outside box A, not aligned | 1.4370 µs |
| case_4 | Box B half inside box A | 1.2404 µs |

**File**: `rust/benches/distance_box_box.rs`

## 2. Distance Point-Box Benchmark
Single test case measuring point-to-box distance.

| Test Case | Description | Rust Time (mean) |
|-----------|-------------|------------------|
| distance_point_box | Point outside box | 3.7683 ns |

**File**: `rust/benches/distance_point_box.rs`

## 3. Distance Segment-Box Benchmark
Tests segment-to-box distance with both f32 and f64 types.

### f64 Results
| Test Case | Description | Rust Time (mean) |
|-----------|-------------|------------------|
| case_0 | Segment penetrates box, not parallel to edge | 31.259 ns |
| case_1 | Segment penetrates box, parallel to edge | 32.154 ns |
| case_2 | Segment outside box, not parallel | 45.281 ns |
| case_3 | Segment outside box, parallel | 46.797 ns |

### f32 Results
| Test Case | Description | Rust Time (mean) |
|-----------|-------------|------------------|
| case_0 | Segment penetrates box, not parallel to edge | 30.049 ns |
| case_1 | Segment penetrates box, parallel to edge | 30.289 ns |
| case_2 | Segment outside box, not parallel | 50.607 ns |
| case_3 | Segment outside box, parallel | 53.128 ns |

**File**: `rust/benches/distance_segment_box.rs`

## 4. Voxel Code Benchmark
Tests voxel encoding/decoding operations.

| Test Case | Description | Rust Time (mean) | C++ Baseline |
|-----------|-------------|------------------|--------------|
| voxel_index_to_code | Encode voxel coordinates | 6.1082 ns | ~3 ns |
| code_to_voxel_index | Decode voxel coordinates | 12.148 ns | ~6 ns |

**Note**: Rust implementation is approximately 2x slower than C++ baseline.

**File**: `rust/benches/voxel_code.rs`

## 5. Voxel Map Object Benchmark
Tests query range performance with various sphere counts (inside/outside query box).

| Inside Count | Outside Count | Rust Time (mean) |
|--------------|---------------|------------------|
| 0 | 0 | 2.5969 ns |
| 0 | 1,000 | 2.3838 ns |
| 0 | 10,000 | 3.8391 ns |
| 0 | 100,000 | 2.3547 ns |
| 1,000 | 0 | 2.0448 µs |
| 1,000 | 1,000 | 4.5869 µs |
| 1,000 | 10,000 | 2.1999 µs |
| 1,000 | 100,000 | 2.0198 µs |
| 10,000 | 0 | 33.365 µs |
| 10,000 | 1,000 | 20.596 µs |
| 10,000 | 10,000 | 19.206 µs |
| 10,000 | 100,000 | 22.398 µs |

**File**: `rust/benches/voxel_map_object.rs`

## Running the Benchmarks

To run all benchmarks:
```bash
~/.cargo/bin/cargo bench --manifest-path rust/Cargo.toml
```

To run a specific benchmark:
```bash
~/.cargo/bin/cargo bench --manifest-path rust/Cargo.toml --bench distance_box_box
~/.cargo/bin/cargo bench --manifest-path rust/Cargo.toml --bench distance_point_box
~/.cargo/bin/cargo bench --manifest-path rust/Cargo.toml --bench distance_segment_box
~/.cargo/bin/cargo bench --manifest-path rust/Cargo.toml --bench voxel_code
~/.cargo/bin/cargo bench --manifest-path rust/Cargo.toml --bench voxel_map_object
```

## Implementation Notes

1. **Test Case Parity**: All Rust benchmarks use identical test cases, parameters, and input values as the C++ benchmarks for direct comparison.

2. **Random Number Generation**: The voxel_map_object benchmark uses `ChaCha8Rng` with seed 42 for deterministic sphere generation, matching the C++ behavior.

3. **Type Support**: The distance_segment_box benchmark tests both f32 and f64 types, just like the C++ version.

4. **Rotation Convention**: Used `rotation_from_rpy(roll, pitch, yaw)` to match C++ `eigenmath::RotationFromRPY`.

5. **Black Box**: All benchmarks use `criterion::black_box()` to prevent compiler optimizations, equivalent to C++ `DoNotOptimize()`.

## Key Observations

- **Distance calculations** show good performance, with nanosecond to microsecond timing
- **Voxel encoding/decoding** in Rust is about 2x slower than C++ baseline but still in the single-digit nanosecond range
- **Voxel map queries** scale well with increasing sphere counts, with performance primarily driven by the number of spheres inside the query box
- **Type consistency**: f32 and f64 performance is comparable, with f32 showing slightly faster times in some cases
