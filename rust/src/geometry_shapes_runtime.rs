use crate::{cc_check_eq, cc_check_gt, Pose3, Vector3x};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ShapeType {
    Capsule,
    Sphere,
    Spheres,
    Box,
    CompositeShape,
}

pub const fn to_string(shape_type: ShapeType) -> &'static str {
    match shape_type {
        ShapeType::Capsule => "ShapeType::CAPSULE",
        ShapeType::Sphere => "ShapeType::SPHERE",
        ShapeType::Spheres => "ShapeType::SPHERES",
        ShapeType::Box => "ShapeType::BOX",
        ShapeType::CompositeShape => "ShapeType::COMPOSITE_SHAPE",
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sphere {
    radius: f64,
    local_transform: Pose3<f64>,
}

impl Sphere {
    pub fn new(radius: f64) -> Self {
        cc_check_gt!(radius, 0.0, "Sphere radius must be positive");
        Self {
            radius,
            local_transform: Pose3::identity(),
        }
    }

    pub fn radius(&self) -> f64 {
        self.radius
    }

    pub fn local_transform(&self) -> &Pose3<f64> {
        &self.local_transform
    }

    pub fn set_local_transform(&mut self, local_transform: Pose3<f64>) {
        self.local_transform = local_transform;
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Capsule {
    length: f64,
    radius: f64,
    local_transform: Pose3<f64>,
}

impl Capsule {
    pub fn new(length: f64, radius: f64) -> Self {
        cc_check_gt!(length, 0.0, "Capsule length must be positive");
        cc_check_gt!(radius, 0.0, "Capsule radius must be positive");
        Self {
            length,
            radius,
            local_transform: Pose3::identity(),
        }
    }

    pub fn length(&self) -> f64 {
        self.length
    }

    pub fn radius(&self) -> f64 {
        self.radius
    }

    pub fn local_transform(&self) -> &Pose3<f64> {
        &self.local_transform
    }

    pub fn set_local_transform(&mut self, local_transform: Pose3<f64>) {
        self.local_transform = local_transform;
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Box {
    size: Vector3x<f64>,
    local_transform: Pose3<f64>,
}

impl Box {
    pub fn new(size: Vector3x<f64>) -> Self {
        cc_check_gt!(size.min(), 0.0, "Box dimensions must be positive");
        Self {
            size,
            local_transform: Pose3::identity(),
        }
    }

    pub fn size(&self) -> Vector3x<f64> {
        self.size
    }

    pub fn local_transform(&self) -> &Pose3<f64> {
        &self.local_transform
    }

    pub fn set_local_transform(&mut self, local_transform: Pose3<f64>) {
        self.local_transform = local_transform;
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Spheres {
    spheres: Vec<Sphere>,
    local_transform: Pose3<f64>,
}

impl Spheres {
    pub fn new(spheres: Vec<Sphere>) -> Self {
        Self {
            spheres,
            local_transform: Pose3::identity(),
        }
    }

    pub fn from_centers_and_radii(centers: &[Vector3x<f64>], radii: &[f64]) -> Self {
        cc_check_eq!(
            centers.len(),
            radii.len(),
            "Number of centers ({}) and radii ({}) do not match!",
            centers.len(),
            radii.len()
        );
        let mut spheres = Vec::with_capacity(centers.len());
        for (&center, &radius) in centers.iter().zip(radii.iter()) {
            let mut sphere = Sphere::new(radius);
            let mut local_transform = Pose3::identity();
            local_transform.translation = center;
            sphere.set_local_transform(local_transform);
            spheres.push(sphere);
        }
        Self::new(spheres)
    }

    pub fn spheres(&self) -> &[Sphere] {
        &self.spheres
    }

    pub fn local_transform(&self) -> &Pose3<f64> {
        &self.local_transform
    }

    pub fn set_local_transform(&mut self, local_transform: Pose3<f64>) {
        self.local_transform = local_transform;
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct CompositeShape {
    shapes: Vec<Shape>,
    local_transform: Pose3<f64>,
}

impl CompositeShape {
    pub fn new(shapes: Vec<Shape>) -> Self {
        Self {
            shapes,
            local_transform: Pose3::identity(),
        }
    }

    pub fn shapes(&self) -> &[Shape] {
        &self.shapes
    }

    pub fn local_transform(&self) -> &Pose3<f64> {
        &self.local_transform
    }

    pub fn set_local_transform(&mut self, local_transform: Pose3<f64>) {
        self.local_transform = local_transform;
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    Capsule(Capsule),
    Sphere(Sphere),
    Spheres(Spheres),
    Box(Box),
    CompositeShape(CompositeShape),
}

impl Shape {
    pub fn shape_type(&self) -> ShapeType {
        match self {
            Self::Capsule(_) => ShapeType::Capsule,
            Self::Sphere(_) => ShapeType::Sphere,
            Self::Spheres(_) => ShapeType::Spheres,
            Self::Box(_) => ShapeType::Box,
            Self::CompositeShape(_) => ShapeType::CompositeShape,
        }
    }

    pub fn local_transform(&self) -> &Pose3<f64> {
        match self {
            Self::Capsule(shape) => shape.local_transform(),
            Self::Sphere(shape) => shape.local_transform(),
            Self::Spheres(shape) => shape.local_transform(),
            Self::Box(shape) => shape.local_transform(),
            Self::CompositeShape(shape) => shape.local_transform(),
        }
    }

    pub fn set_local_transform(&mut self, local_transform: Pose3<f64>) {
        match self {
            Self::Capsule(shape) => shape.set_local_transform(local_transform),
            Self::Sphere(shape) => shape.set_local_transform(local_transform),
            Self::Spheres(shape) => shape.set_local_transform(local_transform),
            Self::Box(shape) => shape.set_local_transform(local_transform),
            Self::CompositeShape(shape) => shape.set_local_transform(local_transform),
        }
    }
}

impl From<Capsule> for Shape {
    fn from(shape: Capsule) -> Self {
        Self::Capsule(shape)
    }
}

impl From<Sphere> for Shape {
    fn from(shape: Sphere) -> Self {
        Self::Sphere(shape)
    }
}

impl From<Spheres> for Shape {
    fn from(shape: Spheres) -> Self {
        Self::Spheres(shape)
    }
}

impl From<Box> for Shape {
    fn from(shape: Box) -> Self {
        Self::Box(shape)
    }
}

impl From<CompositeShape> for Shape {
    fn from(shape: CompositeShape) -> Self {
        Self::CompositeShape(shape)
    }
}
