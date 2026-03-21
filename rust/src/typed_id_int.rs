use core::fmt;
use core::ops::{Add, AddAssign, Sub, SubAssign};

use num_traits::bounds::Bounded;

#[repr(transparent)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct TypedIdInt<T>(T);

impl<T> TypedIdInt<T> {
    pub const fn new(value: T) -> Self {
        Self(value)
    }
}

impl<T: Copy> TypedIdInt<T> {
    pub const fn value(self) -> T {
        self.0
    }
}

impl<T: Bounded> TypedIdInt<T> {
    pub fn max() -> Self {
        Self(T::max_value())
    }

    pub fn min() -> Self {
        Self(T::min_value())
    }
}

impl<T> From<T> for TypedIdInt<T> {
    fn from(value: T) -> Self {
        Self::new(value)
    }
}

impl<T: fmt::Display> fmt::Display for TypedIdInt<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.0.fmt(f)
    }
}

impl<T: PartialEq> PartialEq<T> for TypedIdInt<T> {
    fn eq(&self, other: &T) -> bool {
        self.0 == *other
    }
}

impl<T> Add for TypedIdInt<T>
where
    T: Add<Output = T>,
{
    type Output = Self;

    fn add(self, rhs: Self) -> Self::Output {
        Self(self.0 + rhs.0)
    }
}

impl<T> AddAssign for TypedIdInt<T>
where
    T: AddAssign,
{
    fn add_assign(&mut self, rhs: Self) {
        self.0 += rhs.0;
    }
}

impl<T> Sub for TypedIdInt<T>
where
    T: Sub<Output = T>,
{
    type Output = Self;

    fn sub(self, rhs: Self) -> Self::Output {
        Self(self.0 - rhs.0)
    }
}

impl<T> SubAssign for TypedIdInt<T>
where
    T: SubAssign,
{
    fn sub_assign(&mut self, rhs: Self) {
        self.0 -= rhs.0;
    }
}
