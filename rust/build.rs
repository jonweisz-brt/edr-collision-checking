use std::env;
use std::error::Error;
use std::path::PathBuf;

fn main() -> Result<(), Box<dyn Error>> {
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR")?);
    let repo_root = manifest_dir
        .parent()
        .ok_or("rust crate should live under the repository root")?;

    let proto_files = [
        repo_root.join("collision_checking/geometry_shapes/eigen.proto"),
        repo_root.join("collision_checking/geometry_shapes/geometry_shapes.proto"),
        repo_root.join("collision_checking/bounding_box.proto"),
        repo_root.join("collision_checking/collision_state.proto"),
        repo_root.join("collision_checking/assembly/assembly.proto"),
    ];

    for proto in &proto_files {
        println!("cargo:rerun-if-changed={}", proto.display());
    }

    env::set_var("PROTOC", protoc_bin_vendored::protoc_bin_path()?);

    prost_build::Config::new().compile_protos(&proto_files, &[repo_root])?;
    Ok(())
}
