//! Flash access for storage.
//!
//! With BLE on the nRF52, writes and erases go through MPSL's timeslots: the NVMC stalls the CPU
//! while it writes or erases, which would hold off MPSL's radio interrupts.

#[cfg(not(all(context = "nrf52", feature = "ble")))]
pub use nvmc::*;
#[cfg(all(context = "nrf52", feature = "ble"))]
pub(crate) use timeslot::set_flash;
#[cfg(all(context = "nrf52", feature = "ble"))]
pub use timeslot::{Flash, FlashError, init};

#[cfg(not(all(context = "nrf52", feature = "ble")))]
mod nvmc {
    use embassy_embedded_hal::adapter::BlockingAsync;
    use embassy_nrf::nvmc::Nvmc;

    pub type Flash = BlockingAsync<Nvmc<'static>>;
    pub type FlashError = embassy_nrf::nvmc::Error;

    /// Returns the flash.
    ///
    /// # Panics
    ///
    /// Panics if the NVMC was already taken.
    pub fn init(peripherals: &mut crate::OptionalPeripherals) -> Flash {
        let flash = Nvmc::new(peripherals.NVMC.take().unwrap());
        BlockingAsync::new(flash)
    }
}

#[cfg(all(context = "nrf52", feature = "ble"))]
mod timeslot {
    use core::cell::RefCell;

    use ariel_os_embassy_common::cell::SameExecutorCell;
    use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
    use embedded_storage_async::nor_flash::{
        ErrorType, MultiwriteNorFlash, NorFlash, ReadNorFlash,
    };
    use nrf_sdc::mpsl;

    pub type FlashError = mpsl::FlashError;

    /// The flash, written and erased in MPSL's timeslots.
    ///
    /// MPSL isn't `Sync`, and neither is its flash: it can only be used from the executor MPSL
    /// runs on, the system executor. This is checked at runtime.
    pub struct Flash(SameExecutorCell<mpsl::Flash<'static>>);

    static FLASH: Mutex<CriticalSectionRawMutex, RefCell<Option<Flash>>> =
        Mutex::new(RefCell::new(None));

    /// Hands the flash to [`init()`]; called by [`crate::ble::init_flash()`].
    pub(crate) fn set_flash(flash: SameExecutorCell<mpsl::Flash<'static>>) {
        FLASH.lock(|f| f.replace(Some(Flash(flash))));
    }

    /// Returns the flash.
    ///
    /// # Panics
    ///
    /// Panics if [`crate::ble::init_flash()`] hasn't been called first, or if called twice.
    pub fn init(_peripherals: &mut crate::OptionalPeripherals) -> Flash {
        FLASH
            .lock(RefCell::take)
            .expect("with BLE, the flash goes through MPSL: `ble::init_flash()` comes first")
    }

    impl Flash {
        /// Returns MPSL's flash.
        ///
        /// # Panics
        ///
        /// Panics when not called from the system executor.
        async fn inner(&mut self) -> &mut mpsl::Flash<'static> {
            self.0
                .get_mut_async()
                .await
                .expect("with BLE, storage can only be used from the system executor")
        }
    }

    impl ErrorType for Flash {
        type Error = FlashError;
    }

    impl ReadNorFlash for Flash {
        const READ_SIZE: usize = <mpsl::Flash<'static> as ReadNorFlash>::READ_SIZE;

        async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
            ReadNorFlash::read(self.inner().await, offset, bytes).await
        }

        fn capacity(&self) -> usize {
            embassy_nrf::nvmc::FLASH_SIZE
        }
    }

    impl NorFlash for Flash {
        const WRITE_SIZE: usize = <mpsl::Flash<'static> as NorFlash>::WRITE_SIZE;
        const ERASE_SIZE: usize = <mpsl::Flash<'static> as NorFlash>::ERASE_SIZE;

        async fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
            NorFlash::erase(self.inner().await, from, to).await
        }

        async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
            NorFlash::write(self.inner().await, offset, bytes).await
        }
    }

    impl MultiwriteNorFlash for Flash {}
}
