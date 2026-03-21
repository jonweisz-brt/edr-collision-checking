use core::ops::{Deref, DerefMut, Index, IndexMut};
use core::slice;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Vector<T> {
    inner: Vec<T>,
}

impl<T> Vector<T> {
    pub const fn new() -> Self {
        Self { inner: Vec::new() }
    }

    pub fn size(&self) -> usize {
        self.inner.len()
    }

    pub fn empty(&self) -> bool {
        self.inner.is_empty()
    }

    pub fn is_empty(&self) -> bool {
        self.inner.is_empty()
    }

    pub fn data(&self) -> *const T {
        if self.inner.is_empty() {
            core::ptr::null()
        } else {
            self.inner.as_ptr()
        }
    }

    pub fn data_mut(&mut self) -> *mut T {
        if self.inner.is_empty() {
            core::ptr::null_mut()
        } else {
            self.inner.as_mut_ptr()
        }
    }

    pub fn as_slice(&self) -> &[T] {
        &self.inner
    }

    pub fn as_mut_slice(&mut self) -> &mut [T] {
        &mut self.inner
    }
}

impl<T: Default + Clone> Vector<T> {
    pub fn with_size(size: usize) -> Self {
        Self {
            inner: vec![T::default(); size],
        }
    }

    pub fn resize(&mut self, size: usize) {
        self.inner.resize(size, T::default());
    }
}

impl<T> From<Vec<T>> for Vector<T> {
    fn from(inner: Vec<T>) -> Self {
        Self { inner }
    }
}

impl<T> Deref for Vector<T> {
    type Target = [T];

    fn deref(&self) -> &Self::Target {
        self.as_slice()
    }
}

impl<T> DerefMut for Vector<T> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        self.as_mut_slice()
    }
}

impl<T> Index<usize> for Vector<T> {
    type Output = T;

    fn index(&self, index: usize) -> &Self::Output {
        &self.inner[index]
    }
}

impl<T> IndexMut<usize> for Vector<T> {
    fn index_mut(&mut self, index: usize) -> &mut Self::Output {
        &mut self.inner[index]
    }
}

impl<'a, T> IntoIterator for &'a Vector<T> {
    type Item = &'a T;
    type IntoIter = slice::Iter<'a, T>;

    fn into_iter(self) -> Self::IntoIter {
        self.inner.iter()
    }
}

impl<'a, T> IntoIterator for &'a mut Vector<T> {
    type Item = &'a mut T;
    type IntoIter = slice::IterMut<'a, T>;

    fn into_iter(self) -> Self::IntoIter {
        self.inner.iter_mut()
    }
}

impl<T> IntoIterator for Vector<T> {
    type Item = T;
    type IntoIter = std::vec::IntoIter<T>;

    fn into_iter(self) -> Self::IntoIter {
        self.inner.into_iter()
    }
}
