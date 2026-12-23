//! Copy-on-write storage for a board's arenas.

use std::ops::{Deref, DerefMut};
use std::sync::Arc;

/// A value clones share until one of them changes it (that clone then takes a copy of its
/// own, exactly as an eager clone would have). Stages judge thousands of copies of one
/// board that differ in a few tracks: pads, nets, components, zones and the index trees of
/// the layers a change leaves alone are never copied.
#[derive(Clone, Debug, Default)]
pub(crate) struct Shared<T>(Arc<T>);

impl<T> Shared<T> {
    pub fn new(value: T) -> Self {
        Shared(Arc::new(value))
    }

    /// `true` while neither has changed since one was cloned from the other (or both from
    /// a third): they hold the very same value.
    pub fn same(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }
}

impl<T> Deref for Shared<T> {
    type Target = T;
    fn deref(&self) -> &T {
        &self.0
    }
}

impl<T: Clone> DerefMut for Shared<T> {
    fn deref_mut(&mut self) -> &mut T {
        Arc::make_mut(&mut self.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_change_to_one_clone_leaves_the_others() {
        let mut a = Shared::new(vec![1, 2]);
        let b = a.clone();
        assert!(std::ptr::eq(&*a, &*b), "shared until changed");
        a.push(3);
        assert_eq!((&*a, &*b), (&vec![1, 2, 3], &vec![1, 2]));
    }
}
