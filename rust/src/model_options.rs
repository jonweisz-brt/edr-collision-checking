use num_traits::{Float, FromPrimitive};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum CollisionMaskingPolicy {
    Unknown,
    #[default]
    Nothing,
    ConnectedLinks,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ModelOptions<Scalar> {
    masking_policy: CollisionMaskingPolicy,
    aabb_padding: Scalar,
    assembly_padding: Scalar,
}

impl<Scalar> Default for ModelOptions<Scalar>
where
    Scalar: Float + FromPrimitive,
{
    fn default() -> Self {
        Self {
            masking_policy: CollisionMaskingPolicy::Nothing,
            aabb_padding: Scalar::from_f64(0.1).expect("failed to convert default AABB padding"),
            assembly_padding: Scalar::zero(),
        }
    }
}

impl<Scalar> ModelOptions<Scalar>
where
    Scalar: Copy,
{
    pub fn get_aabb_padding(&self) -> Scalar {
        self.aabb_padding
    }

    pub fn set_aabb_padding(&mut self, padding: Scalar) -> &mut Self {
        self.aabb_padding = padding;
        self
    }

    pub fn get_assembly_padding(&self) -> Scalar {
        self.assembly_padding
    }

    pub fn set_assembly_padding(&mut self, padding: Scalar) -> &mut Self {
        self.assembly_padding = padding;
        self
    }

    pub fn get_masking_policy(&self) -> CollisionMaskingPolicy {
        self.masking_policy
    }

    pub fn set_masking_policy(&mut self, policy: CollisionMaskingPolicy) -> &mut Self {
        self.masking_policy = policy;
        self
    }
}
