//! Nothing but a dependency. `crates/stt` wants CUDA on by default and off
//! on a Mac, and a Cargo feature cannot see the target while a dependency
//! can: this crate is what the `cuda` feature there turns on, and it exists
//! only where `cfg(not(target_vendor = "apple"))`. A crate cannot name the
//! same package twice under two names, which is why the aliases live here
//! and not beside the plain ones.

use candle_core::cuda_backend::cudarc::driver::{CudaContext, sys};
use std::panic::{AssertUnwindSafe, catch_unwind};

pub fn driver_present() -> bool {
    static PRESENT: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *PRESENT.get_or_init(|| {
        let present = unsafe { sys::is_culib_present() };
        if !present {
            tracing::info!("no NVIDIA driver found, speech models run on the CPU");
        }
        present
    })
}

pub fn cards() -> usize {
    cards_with(driver_present, || CudaContext::device_count().ok().map(|n| n.max(0) as usize))
}

pub fn open(n: usize) -> candle_core::Result<candle_core::Device> {
    open_with(driver_present, || candle_core::Device::new_cuda(n))
}

fn cards_with(present: impl FnOnce() -> bool, count: impl FnOnce() -> Option<usize>) -> usize {
    if !present() {
        return 0;
    }
    catch_unwind(AssertUnwindSafe(count)).ok().flatten().unwrap_or(0)
}

fn open_with<T>(
    present: impl FnOnce() -> bool,
    open: impl FnOnce() -> candle_core::Result<T>,
) -> candle_core::Result<T> {
    if !present() {
        return Err(candle_core::Error::Msg("no NVIDIA driver on this machine".into()));
    }
    catch_unwind(AssertUnwindSafe(open)).unwrap_or_else(|_| {
        Err(candle_core::Error::Msg("the NVIDIA driver could not be loaded".into()))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn missing_driver<T>() -> T {
        panic!("Unable to dynamically load the \"cuda\" shared library")
    }

    #[test]
    fn no_driver_library_means_no_cards_without_asking_the_driver() {
        assert_eq!(cards_with(|| false, missing_driver), 0);
    }

    #[test]
    fn a_driver_call_that_panics_means_no_cards() {
        assert_eq!(cards_with(|| true, missing_driver), 0);
    }

    #[test]
    fn a_present_driver_is_counted() {
        assert_eq!(cards_with(|| true, || Some(2)), 2);
    }

    #[test]
    fn opening_a_card_with_no_driver_is_an_error_not_a_panic() {
        let e = open_with::<()>(|| false, missing_driver).unwrap_err();
        assert_eq!(e.to_string(), "no NVIDIA driver on this machine");
        let e = open_with::<()>(|| true, missing_driver).unwrap_err();
        assert_eq!(e.to_string(), "the NVIDIA driver could not be loaded");
        assert_eq!(open_with(|| true, || Ok(7)).unwrap(), 7);
    }
}
