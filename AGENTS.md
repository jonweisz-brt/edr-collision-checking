# AGENTS.md

## Rust workflow
- Rust crate manifest: `rust/Cargo.toml`
- If `cargo` is missing from `PATH` in this environment, use `~/.cargo/bin/cargo`
- Assembly link geometry is no longer primitive-only: `Geometry::shape()` returns `AssemblyGeometryShape`, so future code should branch through `as_primitive()` / `as_runtime()` instead of assuming every assembly geometry is an `AssemblyShape`.

## Verified commands
- Format: `~/.cargo/bin/cargo fmt --manifest-path rust/Cargo.toml --all`
- Lint: `~/.cargo/bin/cargo clippy --manifest-path rust/Cargo.toml --workspace --all-targets -- -D warnings`
- Tests: `~/.cargo/bin/cargo test --manifest-path rust/Cargo.toml --workspace --all-targets`
- Targeted voxel/result tests: `~/.cargo/bin/cargo test --manifest-path rust/Cargo.toml --test voxel_and_result`
- Targeted composite/compute behavior tests: `~/.cargo/bin/cargo test --manifest-path rust/Cargo.toml --test composite_and_compute`
- Targeted composite/compute + assembly checker no-allocation test: `~/.cargo/bin/cargo test --manifest-path rust/Cargo.toml --test no_alloc_composite_and_compute`
- Targeted assembly core tests: `~/.cargo/bin/cargo test --manifest-path rust/Cargo.toml --test assembly_core`
- Targeted assembly kinematics tests: `~/.cargo/bin/cargo test --manifest-path rust/Cargo.toml --test assembly_kinematics`
- Targeted assembly collision checker tests: `~/.cargo/bin/cargo test --manifest-path rust/Cargo.toml --test assembly_collision_checker`
- Targeted assembly proto utils tests: `~/.cargo/bin/cargo test --manifest-path rust/Cargo.toml --test assembly_proto_utils`
- Targeted geometry shape conversion tests: `~/.cargo/bin/cargo test --manifest-path rust/Cargo.toml --test geometry_shape_conversion`
- Targeted proto utils tests: `~/.cargo/bin/cargo test --manifest-path rust/Cargo.toml --test proto_utils`
- Targeted test utils tests: `~/.cargo/bin/cargo test --manifest-path rust/Cargo.toml --test test_utils`

## Port tracking
- Execution log: `.cognition/rust-port/execution_log.md`
- Test tracker: `.cognition/rust-port/test_plan.md`
- Review findings & action items: `.cognition/rust-port/review_findings.md`
