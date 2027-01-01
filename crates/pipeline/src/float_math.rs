// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The same bits from the C runtime's math on every processor.
//!
//! `f64::sin`, `cos`, `tan`, `exp`, `acos` and the rest of the transcendental functions are not
//! computed by Rust: on Windows they are calls into the Universal C Runtime, and the runtime
//! picks one of two implementations of several of them by what the processor can do. A processor
//! with FMA3 (most made since 2013) gets one, an older one — or a virtual machine that hides the
//! instruction — gets the other, and the two disagree in the last bit for about one input in a
//! hundred (`sin`, `cos`, `tan`, `acos`; `exp` about one in a thousand). A coordinate that lands on
//! the other side of a threshold is a different track: the same release build of the synthetic
//! scene wrote other files with the FMA3 path off. Players racing together need the same files
//! for the same request, so every generation asks the runtime for the implementation every x86-64
//! processor has. The setting is process-wide, so it holds on every worker thread.
//!
//! This pins the processor, not the runtime: a different version of the runtime, or another
//! operating system, may still round differently.

#[cfg(all(windows, target_env = "msvc", target_arch = "x86_64"))]
extern "C" {
    /// Universal C Runtime: whether the x64 math functions may use their FMA3 implementations.
    fn _set_FMA3_enable(flag: i32) -> i32;
    /// Universal C Runtime: the current value of that setting.
    #[cfg(test)]
    fn _get_FMA3_enable() -> i32;
}

/// Makes the C runtime's math functions take the implementation every x86-64 processor runs,
/// so their results do not depend on the processor. Process-wide; cheap to call again.
pub fn pin_runtime_math() {
    #[cfg(all(windows, target_env = "msvc", target_arch = "x86_64"))]
    // SAFETY: the call only stores a flag the runtime reads on each math call; it has no
    // preconditions and does not touch memory of the caller.
    unsafe {
        _set_FMA3_enable(0);
    }
}

#[cfg(all(test, windows, target_env = "msvc", target_arch = "x86_64"))]
mod tests {
    use super::{_get_FMA3_enable, pin_runtime_math};

    /// Inputs where the two implementations of the runtime disagree in the last bit, with the
    /// bits of the implementation every processor has. On a processor with FMA3 an unpinned
    /// runtime returns the neighbouring value for each of them.
    const PINNED: [(fn(f64) -> f64, f64, u64); 3] = [
        (f64::sin, 0.518_148_146_8, 4_602_593_650_934_409_600),
        (f64::cos, 0.690_987_651_4, 4_605_116_320_072_013_844),
        (f64::tan, 0.555_185_183_5, 4_603_762_045_797_006_792),
    ];

    #[test]
    fn pinned_runtime_math_gives_the_same_bits_on_every_processor() {
        pin_runtime_math();
        // SAFETY: reads a flag of the runtime; no preconditions.
        assert_eq!(unsafe { _get_FMA3_enable() }, 0, "el runtime sigue usando FMA3");
        for (f, x, bits) in PINNED {
            let got = f(std::hint::black_box(x)).to_bits();
            assert_eq!(got, bits, "{x}: {got} en vez de {bits}");
        }
    }

    #[test]
    fn pinned_runtime_math_holds_on_other_threads() {
        pin_runtime_math();
        let (f, x, bits) = PINNED[0];
        let got = std::thread::spawn(move || f(std::hint::black_box(x)).to_bits())
            .join()
            .expect("hilo");
        assert_eq!(got, bits);
    }
}
