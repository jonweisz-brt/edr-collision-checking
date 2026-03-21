# Rust port test plan tracker

Legend:
- `not_started`
- `in_progress`
- `ported`
- `ported_plus_expanded`
- `blocked`

## Source-side oracle
- [ ] `bazel test //collision_checking/...` (environment may block due BCR TLS issue)

## Rust-side verification
- [x] `cargo fmt --all`
- [x] `cargo clippy --workspace --all-targets -- -D warnings`
- [x] `cargo test --workspace --all-targets`
- [ ] `cargo llvm-cov --workspace --all-features --lcov --output-path target/llvm-cov/lcov.info` (if available)
- [ ] `cargo bench --workspace --no-run` (if benches are ported)

## Test inventory mapping
| Source test file | Rust status | Rust target/file | Notes |
| --- | --- | --- | --- |
| collision_checking/assembly/assembly_connectivity_test.cc | ported_plus_expanded | `rust/tests/assembly_core.rs` | Covers fixed-only and one-movable-joint reachability plus the string-name wrapper behavior. |
| collision_checking/assembly/assembly_test.cc | ported_plus_expanded | `rust/tests/assembly_core.rs` | Covers branching/finalize ordering, duplicate geometry-name lookup semantics, fixed attachments, clone behavior, and joint-axis normalization/panics. |
| collision_checking/assembly/proto_utils_test.cc | ported_plus_expanded | `rust/tests/assembly_proto_utils.rs` | Covers empty/invalid assembly proto cases, missing inertia defaults, bad inertia and duplicate-name panics, basic joint/link decode behavior, fixed-joint zeroing on decode/encode, source round-trip parity, public shape-level helper round-trips including nested `ShapePrimitive.sub_shapes`, composite assembly-shape round-trips through runtime geometry storage, and an extra programmatic shape/inertial round-trip check. |
| collision_checking/assembly_collision_checker_test.cc | ported_plus_expanded | `rust/tests/assembly_collision_checker.rs` + `rust/tests/no_alloc_composite_and_compute.rs` | Covers options, assembly validation, zero-config local geometry/padding, id/name utilities, buffer-size errors, connected-link masking, attachments, inclusion-mask edits, static-object pose/update behavior, the exact source sphere/sphere, capsule/sphere, capsule/capsule, and box wrapper cases, the source-style collision-state proto save/restore behavior, checker-level `ComputeCollisions` no-allocation assertions, and an expanded regression proving composite runtime assembly geometry flattens into multiple collision markers. |
| collision_checking/assembly_kinematics_test.cc | ported_plus_expanded | `rust/tests/assembly_kinematics.rs` | Covers joint-order rejection, source-derived f32/f64 FK goldens, and empty-leaf pose skipping with preserved sentinels. |
| collision_checking/collision_result_test.cc | ported | `rust/tests/voxel_and_result.rs` | Interface/reset/contact-allocation behavior translated. |
| collision_checking/composite_object_test.cc | ported_plus_expanded | `rust/tests/composite_and_compute.rs` + `rust/tests/no_alloc_composite_and_compute.rs` | Covers transformed-shape pose conventions, aligned-box updates, source-style composite distance cases, and no-allocation on the composite-object distance hot path. |
| collision_checking/compute_collisions_test.cc | ported_plus_expanded | `rust/tests/composite_and_compute.rs` + `rust/tests/no_alloc_composite_and_compute.rs` | Covers argument checking, translated source cases 01–06, exclusion-bitmask behavior, and no-allocation on the compute-collisions hot paths. |
| collision_checking/distance_box_box_test.cc | ported_plus_expanded | `rust/tests/geometry_and_distance.rs` | Randomized 6-variable QP oracle translated; additionally checks returned world-space points lie on both boxes and preserves the floating-point robustness regression. |
| collision_checking/distance_point_box_test.cc | ported_plus_expanded | `rust/tests/geometry_and_distance.rs` | Randomized box-frame reference preserved; additionally asserts `point_on_box` local coordinates. |
| collision_checking/distance_point_point_test.cc | ported | `rust/tests/geometry_and_distance.rs` | Exact numeric case translated; no-allocation check lives in `rust/tests/no_alloc_first_kernels.rs`. |
| collision_checking/distance_point_segment_test.cc | ported_plus_expanded | `rust/tests/geometry_and_distance.rs` | Randomized reference preserved; additionally checks `segment_parameter` and panic-on-checked-invalid-input behavior. |
| collision_checking/distance_segment_box_test.cc | ported_plus_expanded | `rust/tests/geometry_and_distance.rs` | Randomized 4-variable QP oracle translated; additionally checks world/local point self-consistency and branch-forcing edge/face parallel cases. |
| collision_checking/distance_segment_segment_test.cc | ported_plus_expanded | `rust/tests/geometry_and_distance.rs` + unit tests in `rust/src/distance_segment_segment.rs` | Randomized 2-variable QP oracle translated; additionally checks returned parameter self-consistency, debug panics, source numeric regression, and the internal Mathematica string golden. |
| collision_checking/geometry_shape_conversion_test.cc | ported_plus_expanded | `rust/tests/geometry_shape_conversion.rs` | Covers wrong-type panics, sphere/capsule/box primitive conversion, primitive counting, composite and nested-composite local-transform propagation, and expanded `Spheres`/voxel-map helper behavior. |
| collision_checking/geometry_test.cc | ported | `rust/tests/geometry_and_distance.rs` | Includes AABB overlap/containment and rotated-box AABB behavior. |
| collision_checking/id_assigner_test.cc | ported | `rust/tests/foundation_ids_and_options.rs` | Includes full exhaustion, reuse-after-release, and double-release panic behavior. |
| collision_checking/object_id_test.cc | ported_plus_expanded | `rust/tests/foundation_ids_and_options.rs` | Includes set ops, singleton extraction, pair filtering, and reserved voxel-id invariants. |
| collision_checking/options_test.cc | ported | `rust/tests/foundation_ids_and_options.rs` | Query type, exclusion set, and debug-string behavior translated. |
| collision_checking/proto_utils_test.cc | ported_plus_expanded | `rust/tests/proto_utils.rs` | Covers sphere/capsule marker conversion, bounding-box proto conversion, the source collision-state proto valid case, and the checker wrapper path via `get_collision_state_proto`. |
| collision_checking/test_utils_test.cc | ported_plus_expanded | `rust/tests/test_utils.rs` | Covers the malloc-counter helper via Rust `Box` allocation/free and raw `std::alloc` allocation/deallocation in a dedicated counting-allocator test binary; this is the Rust-equivalent adaptation of the source new/delete and malloc/free checks. |
| collision_checking/typed_id_int_test.cc | ported | `rust/tests/foundation_core.rs` | Covers operators, min/max, and hashing across multiple integer types. |
| collision_checking/vector_test.cc | ported | `rust/tests/foundation_core.rs` | Covers basic functionality plus grow/shrink data preservation. |
| collision_checking/voxel_code_test.cc | ported_plus_expanded | `rust/tests/voxel_and_result.rs` | Source encode/decode and code-bracketing behavior translated; additionally checks the exposed Rust voxel-code type ranges. |
| collision_checking/voxel_indexer_test.cc | ported | `rust/tests/voxel_and_result.rs` | Constructor panics, cell/point roundtrips, clamp semantics, and minimum cell width translated. |
| collision_checking/voxel_map_object_test.cc | ported_plus_expanded | `rust/tests/voxel_and_result.rs` | Basic operations and in-box iteration translated; additionally checks copy/transform behavior and max-radius-expanded range queries. |

## Additional required expanded coverage
| Area | Status | Planned tests |
| --- | --- | --- |
| Degenerate normals / zero vectors | in_progress | Point/segment and segment/segment checked-input panic coverage is present, and `normalize_and_maybe_log` zero-vector behavior is now covered in `voxel_and_result.rs`; higher-level contact-normal edge cases still pending. |
| Near-touching box/box robustness | in_progress | Source floating-point robustness regression is ported in `geometry_and_distance.rs`; property-style near-touching cases still pending. |
| Voxel boundary/range behavior | in_progress | `voxel_and_result.rs` now covers Morton-code bracketing, voxel-index clamp semantics, and in-box/radius-expanded voxel-map queries; higher-level compute-path boundary cases still pending. |
| ObjectId/ObjectFlags invariants | in_progress | Reserved voxel-id layout and pair-filtering symmetry are now covered in `foundation_ids_and_options.rs`. |
| Proto round-trips and invalid cases | ported_plus_expanded | `proto_utils.rs` covers geometry-marker generation plus collision-state proto generation/wrapper behavior, and `assembly_proto_utils.rs` now covers assembly decode failures, fixed-joint zeroing, source round-trip parity, public shape-level helper round-trips, composite `ShapePrimitive.sub_shapes` assembly round-trips, and an extra programmatic shape/inertial round-trip check; the previously noted assembly composite-shape proto gap is now closed. |
| No-allocation hot paths | ported_plus_expanded | `no_alloc_first_kernels.rs` covers all ported primitive distance kernels, and `no_alloc_composite_and_compute.rs` now covers `composite_object_distance`, `compute_collisions`, and assembly-checker `ComputeCollisions` validation/success hot paths with preallocated scratch/result buffers. |
| Assembly edge cases | in_progress | `assembly_core.rs`, `assembly_kinematics.rs`, and `assembly_collision_checker.rs` now cover fixed joints, empty leaves, finalize ordering, duplicate geometry names, clone/contact behavior, connected-link masking, attachments, inclusion masks, static-object updates, the exact checker wrapper geometry cases, collision-state proto save/restore behavior, and expanded composite-runtime geometry marker flattening; broader removal corner cases remain pending. |
