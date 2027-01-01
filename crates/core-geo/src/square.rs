// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The square of a number as one multiplication, the same bits in every build.
//!
//! `x.powi(2)` is not that. An optimised build folds it into `x * x`, but an unoptimised one on
//! Windows lowers it to a call of the C runtime's `pow`, which is off by one unit in the last
//! place for a few inputs in ten thousand: a distance compared against a threshold then falls on
//! the other side of it, and a debug build exports different track files from a release build of
//! the same code. [`Squared::squared`] is the multiplication the release build already does, so
//! it keeps the release output and gives it to every build.

/// One multiplication of a number by itself.
pub trait Squared {
    /// `self * self`.
    fn squared(self) -> Self;
}

impl Squared for f64 {
    #[inline(always)]
    fn squared(self) -> Self {
        self * self
    }
}

impl Squared for f32 {
    #[inline(always)]
    fn squared(self) -> Self {
        self * self
    }
}
