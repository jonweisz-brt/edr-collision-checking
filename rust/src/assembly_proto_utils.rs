use crate::{
    geometry_shapes, Assembly, AssemblyBoxShape, AssemblyCapsuleShape, AssemblyGeometryShape,
    AssemblyShape, AssemblySphereShape, GeometryType, JointCalibration, JointDynamics, JointLimits,
    JointParameters, JointType, LinkParameters, Matrix3x, Pose3, Quaternionx, Status, StatusCode,
    Vector3x,
};

pub type AssemblyProto = crate::proto::Assembly;
pub type ShapeInfoProto = crate::proto::ShapeInfo;

fn pose_from_proto(proto: Option<&crate::proto::Pose3dProto>) -> Pose3<f64> {
    let Some(proto) = proto else {
        return Pose3::identity();
    };
    let quaternion = if proto.rx.unwrap_or(0.0) != 0.0
        || proto.ry.unwrap_or(0.0) != 0.0
        || proto.rz.unwrap_or(0.0) != 0.0
        || proto.rw.unwrap_or(0.0) != 0.0
    {
        Quaternionx::new(
            proto.rw.unwrap_or(0.0),
            proto.rx.unwrap_or(0.0),
            proto.ry.unwrap_or(0.0),
            proto.rz.unwrap_or(0.0),
        )
    } else {
        Quaternionx::new(1.0, 0.0, 0.0, 0.0)
    };
    Pose3::from_parts(
        Vector3x::new(
            proto.tx.unwrap_or(0.0),
            proto.ty.unwrap_or(0.0),
            proto.tz.unwrap_or(0.0),
        ),
        quaternion,
    )
}

fn pose_to_proto(pose: &Pose3<f64>) -> crate::proto::Pose3dProto {
    let vector = pose.quaternion.vector();
    crate::proto::Pose3dProto {
        tx: Some(pose.translation[0]),
        ty: Some(pose.translation[1]),
        tz: Some(pose.translation[2]),
        rx: Some(vector[0]),
        ry: Some(vector[1]),
        rz: Some(vector[2]),
        rw: Some(pose.quaternion.scalar()),
    }
}

fn vector_from_proto(proto: Option<&crate::proto::Vector3dProto>) -> Vector3x<f64> {
    let Some(proto) = proto else {
        return Vector3x::zeros();
    };
    if proto.vec.len() == 3 {
        Vector3x::new(proto.vec[0], proto.vec[1], proto.vec[2])
    } else {
        Vector3x::zeros()
    }
}

fn vector_to_proto(vector: Vector3x<f64>) -> crate::proto::Vector3dProto {
    crate::proto::Vector3dProto {
        vec: vec![vector[0], vector[1], vector[2]],
    }
}

fn matrix_from_proto(proto: Option<&crate::proto::Matrix3dProto>) -> Matrix3x<f64> {
    let Some(proto) = proto else {
        return Matrix3x::zeros();
    };
    if proto.mat.len() == 9 {
        Matrix3x::new(
            proto.mat[0],
            proto.mat[1],
            proto.mat[2],
            proto.mat[3],
            proto.mat[4],
            proto.mat[5],
            proto.mat[6],
            proto.mat[7],
            proto.mat[8],
        )
    } else {
        Matrix3x::zeros()
    }
}

fn matrix_to_proto(matrix: &Matrix3x<f64>) -> crate::proto::Matrix3dProto {
    crate::proto::Matrix3dProto {
        mat: vec![
            matrix[(0, 0)],
            matrix[(0, 1)],
            matrix[(0, 2)],
            matrix[(1, 0)],
            matrix[(1, 1)],
            matrix[(1, 2)],
            matrix[(2, 0)],
            matrix[(2, 1)],
            matrix[(2, 2)],
        ],
    }
}

fn invalid_argument() -> Status {
    Status::new(StatusCode::InvalidArgument, crate::ErrorMessage::None)
}

fn out_of_range() -> Status {
    Status::new(StatusCode::OutOfRange, crate::ErrorMessage::None)
}

fn primitive_shape_from_shape_info(
    shape_proto: &crate::proto::ShapeInfo,
) -> Result<AssemblyGeometryShape, Status> {
    let local_pose = pose_from_proto(shape_proto.link_t_shape.as_ref());
    let Some(shape) = &shape_proto.shape else {
        return Err(invalid_argument());
    };
    match shape {
        crate::proto::shape_info::Shape::Primitive(primitive) => {
            if let Some(box_proto) = &primitive.r#box {
                let size = vector_from_proto(box_proto.size.as_ref());
                if size.min() <= 0.0 {
                    return Err(invalid_argument());
                }
                Ok(AssemblyShape::Box(AssemblyBoxShape { size, local_pose }).into())
            } else if let Some(capsule_proto) = &primitive.capsule {
                let radius = capsule_proto.radius.unwrap_or(0.0);
                let length = capsule_proto.length.unwrap_or(0.0);
                if radius <= 0.0 || length <= 0.0 {
                    return Err(invalid_argument());
                }
                Ok(AssemblyShape::Capsule(AssemblyCapsuleShape {
                    length,
                    radius,
                    local_pose,
                })
                .into())
            } else if let Some(sphere_proto) = &primitive.sphere {
                let radius = sphere_proto.radius.unwrap_or(0.0);
                if radius <= 0.0 {
                    return Err(invalid_argument());
                }
                Ok(AssemblyShape::Sphere(AssemblySphereShape { radius, local_pose }).into())
            } else if !primitive.sub_shapes.is_empty() {
                Ok(AssemblyGeometryShape::Runtime(
                    make_shape_from_primitive_proto(primitive, local_pose)?,
                ))
            } else {
                Err(invalid_argument())
            }
        }
    }
}

fn make_shape_from_primitive_proto(
    primitive: &geometry_shapes::proto::ShapePrimitive,
    local_pose: Pose3<f64>,
) -> Result<geometry_shapes::Shape, Status> {
    if let Some(box_proto) = &primitive.r#box {
        let size = vector_from_proto(box_proto.size.as_ref());
        if size.min() <= 0.0 {
            return Err(invalid_argument());
        }
        let mut shape = geometry_shapes::Box::new(size);
        shape.set_local_transform(local_pose);
        Ok(shape.into())
    } else if let Some(capsule_proto) = &primitive.capsule {
        let radius = capsule_proto.radius.unwrap_or(0.0);
        let length = capsule_proto.length.unwrap_or(0.0);
        if radius <= 0.0 || length <= 0.0 {
            return Err(invalid_argument());
        }
        let mut shape = geometry_shapes::Capsule::new(length, radius);
        shape.set_local_transform(local_pose);
        Ok(shape.into())
    } else if let Some(sphere_proto) = &primitive.sphere {
        let radius = sphere_proto.radius.unwrap_or(0.0);
        if radius <= 0.0 {
            return Err(invalid_argument());
        }
        let mut shape = geometry_shapes::Sphere::new(radius);
        shape.set_local_transform(local_pose);
        Ok(shape.into())
    } else if !primitive.sub_shapes.is_empty() {
        let mut shapes = Vec::with_capacity(primitive.sub_shapes.len());
        for sub_shape in &primitive.sub_shapes {
            let Some(shape) = sub_shape.shape.as_ref() else {
                return Err(invalid_argument());
            };
            shapes.push(make_shape_from_primitive_proto(
                shape,
                pose_from_proto(sub_shape.pose.as_ref()),
            )?);
        }
        let mut composite = geometry_shapes::CompositeShape::new(shapes);
        composite.set_local_transform(local_pose);
        Ok(composite.into())
    } else {
        Err(invalid_argument())
    }
}

fn primitive_proto_from_runtime_shape(
    shape: &geometry_shapes::Shape,
) -> Result<geometry_shapes::proto::ShapePrimitive, Status> {
    match shape {
        geometry_shapes::Shape::Box(box_shape) => Ok(geometry_shapes::proto::ShapePrimitive {
            r#box: Some(geometry_shapes::proto::Box {
                size: Some(vector_to_proto(box_shape.size())),
            }),
            sphere: None,
            capsule: None,
            sub_shapes: Vec::new(),
        }),
        geometry_shapes::Shape::Capsule(capsule_shape) => {
            Ok(geometry_shapes::proto::ShapePrimitive {
                r#box: None,
                sphere: None,
                capsule: Some(geometry_shapes::proto::Capsule {
                    length: Some(capsule_shape.length()),
                    radius: Some(capsule_shape.radius()),
                }),
                sub_shapes: Vec::new(),
            })
        }
        geometry_shapes::Shape::Sphere(sphere_shape) => {
            Ok(geometry_shapes::proto::ShapePrimitive {
                r#box: None,
                sphere: Some(geometry_shapes::proto::Sphere {
                    radius: Some(sphere_shape.radius()),
                }),
                capsule: None,
                sub_shapes: Vec::new(),
            })
        }
        geometry_shapes::Shape::CompositeShape(composite_shape) => {
            let mut sub_shapes = Vec::with_capacity(composite_shape.shapes().len());
            for shape in composite_shape.shapes() {
                sub_shapes.push(geometry_shapes::proto::MovedShape {
                    shape: Some(primitive_proto_from_runtime_shape(shape)?),
                    pose: Some(pose_to_proto(shape.local_transform())),
                });
            }
            Ok(geometry_shapes::proto::ShapePrimitive {
                r#box: None,
                sphere: None,
                capsule: None,
                sub_shapes,
            })
        }
        geometry_shapes::Shape::Spheres(_) => Err(invalid_argument()),
    }
}

fn shape_info_from_primitive_shape(shape: &AssemblyShape) -> crate::proto::ShapeInfo {
    let primitive = match shape {
        AssemblyShape::Box(box_shape) => geometry_shapes::proto::ShapePrimitive {
            r#box: Some(geometry_shapes::proto::Box {
                size: Some(vector_to_proto(box_shape.size)),
            }),
            sphere: None,
            capsule: None,
            sub_shapes: Vec::new(),
        },
        AssemblyShape::Capsule(capsule_shape) => geometry_shapes::proto::ShapePrimitive {
            r#box: None,
            sphere: None,
            capsule: Some(geometry_shapes::proto::Capsule {
                length: Some(capsule_shape.length),
                radius: Some(capsule_shape.radius),
            }),
            sub_shapes: Vec::new(),
        },
        AssemblyShape::Sphere(sphere_shape) => geometry_shapes::proto::ShapePrimitive {
            r#box: None,
            sphere: Some(geometry_shapes::proto::Sphere {
                radius: Some(sphere_shape.radius),
            }),
            capsule: None,
            sub_shapes: Vec::new(),
        },
    };
    crate::proto::ShapeInfo {
        shape: Some(crate::proto::shape_info::Shape::Primitive(primitive)),
        link_t_shape: Some(pose_to_proto(shape.local_pose())),
    }
}

fn shape_info_from_geometry_shape(
    shape: &AssemblyGeometryShape,
) -> Result<crate::proto::ShapeInfo, Status> {
    match shape {
        AssemblyGeometryShape::Primitive(shape) => Ok(shape_info_from_primitive_shape(shape)),
        AssemblyGeometryShape::Runtime(shape) => shape_to_proto(shape),
    }
}

pub fn make_shape_from_proto(
    shape_proto: &crate::proto::ShapeInfo,
) -> Result<geometry_shapes::Shape, Status> {
    let local_pose = pose_from_proto(shape_proto.link_t_shape.as_ref());
    let Some(shape) = &shape_proto.shape else {
        return Err(invalid_argument());
    };
    match shape {
        crate::proto::shape_info::Shape::Primitive(primitive) => {
            make_shape_from_primitive_proto(primitive, local_pose)
        }
    }
}

pub fn shape_to_proto(shape: &geometry_shapes::Shape) -> Result<crate::proto::ShapeInfo, Status> {
    Ok(crate::proto::ShapeInfo {
        shape: Some(crate::proto::shape_info::Shape::Primitive(
            primitive_proto_from_runtime_shape(shape)?,
        )),
        link_t_shape: Some(pose_to_proto(shape.local_transform())),
    })
}

fn create_link(assembly: &mut Assembly, link_proto: &crate::proto::Link) -> Result<(), Status> {
    let mut link_params = LinkParameters {
        mass: 1.0,
        ..LinkParameters::default()
    };

    if let Some(inertial) = &link_proto.inertial {
        link_params.mass = inertial.mass;
        link_params.link_pose_inertial = pose_from_proto(inertial.link_t_inertial.as_ref());
        link_params.inertia = matrix_from_proto(inertial.inertia.as_ref());
    }

    let link_index = assembly.create_link(link_proto.name.clone(), link_params)?;

    for (geometry_index, visual_shape) in link_proto.visual_shapes.iter().enumerate() {
        let shape = primitive_shape_from_shape_info(visual_shape)?;
        assembly.create_geometry(
            format!("{}_viz_geometry_{}", link_proto.name, geometry_index),
            GeometryType::Visual,
            shape,
            link_index,
        )?;
    }

    for (geometry_index, collision_shape) in link_proto.collision_shapes.iter().enumerate() {
        let shape = primitive_shape_from_shape_info(collision_shape)?;
        assembly.create_geometry(
            format!("{}_collision_geometry_{}", link_proto.name, geometry_index),
            GeometryType::Collision,
            shape,
            link_index,
        )?;
    }

    Ok(())
}

fn create_joint(assembly: &mut Assembly, joint_proto: &crate::proto::Joint) -> Result<(), Status> {
    let joint_type = match crate::proto::joint::Type::try_from(joint_proto.r#type) {
        Ok(crate::proto::joint::Type::Revolute) => JointType::Revolute,
        Ok(crate::proto::joint::Type::Continuous) => JointType::Continuous,
        Ok(crate::proto::joint::Type::Prismatic) => JointType::Prismatic,
        Ok(crate::proto::joint::Type::Fixed) => JointType::Fixed,
        _ => return Err(out_of_range()),
    };

    let mut joint_params = JointParameters {
        joint_type,
        parent_pose_joint: pose_from_proto(joint_proto.parent_t_joint.as_ref()),
        axis: vector_from_proto(joint_proto.axis.as_ref()),
        ..JointParameters::default()
    };

    if joint_type == JointType::Fixed {
        joint_params.limits = JointLimits {
            lower: 0.0,
            upper: 0.0,
            effort: 0.0,
            velocity: 0.0,
            acceleration: 0.0,
            jerk: 0.0,
        };
        joint_params.dynamics = JointDynamics {
            friction: 0.0,
            damping: 0.0,
        };
        joint_params.calibration = JointCalibration {
            rising: 0.0,
            falling: 0.0,
            home: 0.0,
        };
    } else {
        let limits = joint_proto.limits.as_ref();
        joint_params.limits = JointLimits {
            lower: limits.map_or(0.0, |value| value.lower),
            upper: limits.map_or(0.0, |value| value.upper),
            effort: limits.map_or(0.0, |value| value.effort),
            velocity: limits.map_or(0.0, |value| value.velocity),
            acceleration: limits.map_or(0.0, |value| value.acceleration),
            jerk: limits.map_or(0.0, |value| value.jerk),
        };
        let dynamics = joint_proto.dynamics.as_ref();
        joint_params.dynamics = JointDynamics {
            friction: dynamics.map_or(0.0, |value| value.friction),
            damping: dynamics.map_or(0.0, |value| value.damping),
        };
        let calibration = joint_proto.calibration.as_ref();
        joint_params.calibration = JointCalibration {
            rising: calibration.map_or(0.0, |value| value.rising),
            falling: calibration.map_or(0.0, |value| value.falling),
            home: calibration.map_or(0.0, |value| value.home),
        };
    }

    assembly.create_joint(
        joint_proto.name.clone(),
        joint_params,
        &joint_proto.parent_link_name,
        &joint_proto.child_link_name,
    )?;
    Ok(())
}

pub fn from_proto_with_finalize(
    assembly_proto: &crate::proto::Assembly,
    finalize: bool,
) -> Result<Assembly, Status> {
    let mut assembly = Assembly::new(assembly_proto.name.clone());

    for link_proto in &assembly_proto.links {
        create_link(&mut assembly, link_proto)?;
    }
    for joint_proto in &assembly_proto.joints {
        create_joint(&mut assembly, joint_proto)?;
    }

    if finalize {
        let status = assembly.finalize();
        if !status.ok() {
            return Err(status);
        }
    }

    Ok(assembly)
}

pub fn from_proto(assembly_proto: &crate::proto::Assembly) -> Result<Assembly, Status> {
    from_proto_with_finalize(assembly_proto, true)
}

pub fn to_proto(assembly: &Assembly) -> Result<crate::proto::Assembly, Status> {
    let mut assembly_proto = crate::proto::Assembly {
        name: assembly.name().to_owned(),
        joints: Vec::with_capacity(assembly.joints.len()),
        links: Vec::with_capacity(assembly.links.len()),
    };

    for joint in &assembly.joints {
        let mut joint_proto = crate::proto::Joint {
            name: joint.name().to_owned(),
            parent_link_name: assembly.links[joint.parent_link_storage_index()]
                .name()
                .to_owned(),
            child_link_name: assembly.links[joint.child_link_storage_index()]
                .name()
                .to_owned(),
            parent_t_joint: Some(pose_to_proto(&joint.parameters().parent_pose_joint)),
            axis: Some(vector_to_proto(joint.parameters().axis)),
            limits: Some(crate::proto::joint::Limits::default()),
            dynamics: Some(crate::proto::joint::Dynamics::default()),
            calibration: Some(crate::proto::joint::Calibration::default()),
            r#type: match joint.parameters().joint_type {
                JointType::Revolute => crate::proto::joint::Type::Revolute as i32,
                JointType::Continuous => crate::proto::joint::Type::Continuous as i32,
                JointType::Prismatic => crate::proto::joint::Type::Prismatic as i32,
                JointType::Fixed => crate::proto::joint::Type::Fixed as i32,
            },
        };
        if joint.parameters().joint_type == JointType::Fixed {
            joint_proto.limits = Some(crate::proto::joint::Limits {
                lower: 0.0,
                upper: 0.0,
                velocity: 0.0,
                acceleration: 0.0,
                jerk: 0.0,
                effort: 0.0,
            });
            joint_proto.dynamics = Some(crate::proto::joint::Dynamics {
                friction: 0.0,
                damping: 0.0,
            });
            joint_proto.calibration = Some(crate::proto::joint::Calibration {
                rising: 0.0,
                falling: 0.0,
                home: 0.0,
            });
        } else {
            joint_proto.limits = Some(crate::proto::joint::Limits {
                lower: joint.parameters().limits.lower,
                upper: joint.parameters().limits.upper,
                velocity: joint.parameters().limits.velocity,
                acceleration: joint.parameters().limits.acceleration,
                jerk: joint.parameters().limits.jerk,
                effort: joint.parameters().limits.effort,
            });
            joint_proto.dynamics = Some(crate::proto::joint::Dynamics {
                friction: joint.parameters().dynamics.friction,
                damping: joint.parameters().dynamics.damping,
            });
            joint_proto.calibration = Some(crate::proto::joint::Calibration {
                rising: joint.parameters().calibration.rising,
                falling: joint.parameters().calibration.falling,
                home: joint.parameters().calibration.home,
            });
        }
        assembly_proto.joints.push(joint_proto);
    }

    for link in &assembly.links {
        let mut link_proto = crate::proto::Link {
            name: link.name().to_owned(),
            collision_shapes: Vec::with_capacity(link.collision_geometry_storage_indices().len()),
            visual_shapes: Vec::with_capacity(link.visual_geometry_storage_indices().len()),
            inertial: Some(crate::proto::Inertial {
                link_t_inertial: Some(pose_to_proto(&link.parameters().link_pose_inertial)),
                inertia: Some(matrix_to_proto(&link.parameters().inertia)),
                mass: link.parameters().mass,
            }),
        };

        for &geometry_index in link.collision_geometry_storage_indices() {
            let geometry = &assembly.geometries[geometry_index];
            link_proto
                .collision_shapes
                .push(shape_info_from_geometry_shape(geometry.shape())?);
        }
        for &geometry_index in link.visual_geometry_storage_indices() {
            let geometry = &assembly.geometries[geometry_index];
            link_proto
                .visual_shapes
                .push(shape_info_from_geometry_shape(geometry.shape())?);
        }

        assembly_proto.links.push(link_proto);
    }

    Ok(assembly_proto)
}
