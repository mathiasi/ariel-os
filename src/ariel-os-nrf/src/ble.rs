use core::cell::RefCell;

use ariel_os_embassy_common::cell::SameExecutorCell;
use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};

use nrf_sdc::{
    self as sdc, SoftdeviceController,
    mpsl::{self, MultiprotocolServiceLayer},
};

use static_cell::StaticCell;

use ariel_os_embassy_common::ble::MTU;
use ariel_os_log::debug;

use crate::irqs::Irqs;

pub type BleController = SoftdeviceController<'static>;

static MPSL: StaticCell<MultiprotocolServiceLayer<'_>> = StaticCell::new();
// MPSL once started. It isn't `Sync`, so it stays on the executor that runs its task.
static MPSL_REF: Mutex<
    CriticalSectionRawMutex,
    RefCell<Option<SameExecutorCell<&'static MultiprotocolServiceLayer<'static>>>>,
> = Mutex::new(RefCell::new(None));
// One timeslot session, for the flash.
#[cfg(all(context = "nrf52", feature = "storage"))]
static TIMESLOT_MEM: StaticCell<mpsl::SessionMem<1>> = StaticCell::new();
static SDC_MEM: StaticCell<sdc::Mem<SDC_MEM_SIZE>> = StaticCell::new();
static RNG: StaticCell<ariel_os_random::CryptoRngSend> = StaticCell::new();

// Memory to allocate to the SoftDevice Controller (SDC).
//
// During testing central mode needed 2912 bytes, peripheral mode needed 1448 bytes.
// Multirole (central + peripheral) needed 6080 bytes. Allocate more here if using extended features.

#[cfg(all(
    context = "nrf52",
    feature = "ble-peripheral",
    not(feature = "ble-central")
))]
const SDC_MEM_SIZE: usize = 2880;
#[cfg(all(
    context = "nrf52",
    feature = "ble-central",
    not(feature = "ble-peripheral")
))]
const SDC_MEM_SIZE: usize = 2912;
#[cfg(all(context = "nrf52", feature = "ble-peripheral", feature = "ble-central"))]
const SDC_MEM_SIZE: usize = 6080;

#[cfg(all(
    context = "nrf53",
    feature = "ble-peripheral",
    not(feature = "ble-central")
))]
const SDC_MEM_SIZE: usize = 4768;
#[cfg(all(
    context = "nrf53",
    feature = "ble-central",
    not(feature = "ble-peripheral")
))]
const SDC_MEM_SIZE: usize = 4904;
#[cfg(all(context = "nrf53", feature = "ble-peripheral", feature = "ble-central"))]
const SDC_MEM_SIZE: usize = 6080;

// Size of the TX buffer (number of packets), minimum is 1, SoftDevice default is 3 (SDC_DEFAULT_TX_PACKET_COUNT).
const L2CAP_TXQ: u8 = 3;
// Size of the RX buffer (number of packets), minimum is 1, SoftDevice default is 2 (SDC_DEFAULT_RX_PACKET_COUNT).
const L2CAP_RXQ: u8 = 2;

/// Take MPSL's peripherals.
///
/// # Panics
///
/// When a peripheral was already taken.
#[cfg(context = "nrf52")]
fn take_mpsl_peripherals<'a>(
    peripherals: &mut crate::OptionalPeripherals,
) -> mpsl::Peripherals<'a> {
    mpsl::Peripherals::new(
        peripherals.RTC0.take().unwrap(),
        peripherals.TIMER0.take().unwrap(),
        peripherals.TEMP.take().unwrap(),
        peripherals.PPI_CH19.take().unwrap(),
        peripherals.PPI_CH30.take().unwrap(),
        peripherals.PPI_CH31.take().unwrap(),
    )
}

/// Take the SDC's peripherals.
///
/// # Panics
///
/// When a peripheral was already taken.
#[cfg(context = "nrf52")]
fn take_sdc_peripherals<'a>(peripherals: &mut crate::OptionalPeripherals) -> sdc::Peripherals<'a> {
    sdc::Peripherals::new(
        peripherals.PPI_CH17.take().unwrap(),
        peripherals.PPI_CH18.take().unwrap(),
        peripherals.PPI_CH20.take().unwrap(),
        peripherals.PPI_CH21.take().unwrap(),
        peripherals.PPI_CH22.take().unwrap(),
        peripherals.PPI_CH23.take().unwrap(),
        peripherals.PPI_CH24.take().unwrap(),
        peripherals.PPI_CH25.take().unwrap(),
        peripherals.PPI_CH26.take().unwrap(),
        peripherals.PPI_CH27.take().unwrap(),
        peripherals.PPI_CH28.take().unwrap(),
        peripherals.PPI_CH29.take().unwrap(),
    )
}

/// Take MPSL's peripherals.
///
/// # Panics
///
/// When a peripheral was already taken.
#[cfg(context = "nrf53")]
fn take_mpsl_peripherals<'a>(
    peripherals: &mut crate::OptionalPeripherals,
) -> mpsl::Peripherals<'a> {
    mpsl::Peripherals::new(
        peripherals.RTC0.take().unwrap(),
        peripherals.TIMER0.take().unwrap(),
        peripherals.TIMER1.take().unwrap(),
        peripherals.TEMP.take().unwrap(),
        peripherals.PPI_CH0.take().unwrap(),
        peripherals.PPI_CH1.take().unwrap(),
        peripherals.PPI_CH2.take().unwrap(),
    )
}

/// Take the SDC's peripherals.
///
/// # Panics
///
/// When a peripheral was already taken.
#[cfg(context = "nrf53")]
fn take_sdc_peripherals<'a>(peripherals: &mut crate::OptionalPeripherals) -> sdc::Peripherals<'a> {
    sdc::Peripherals::new(
        peripherals.PPI_CH3.take().unwrap(),
        peripherals.PPI_CH4.take().unwrap(),
        peripherals.PPI_CH5.take().unwrap(),
        peripherals.PPI_CH6.take().unwrap(),
        peripherals.PPI_CH7.take().unwrap(),
        peripherals.PPI_CH8.take().unwrap(),
        peripherals.PPI_CH9.take().unwrap(),
        peripherals.PPI_CH10.take().unwrap(),
        peripherals.PPI_CH11.take().unwrap(),
        peripherals.PPI_CH12.take().unwrap(),
    )
}

/// Configures and initializes the nRF BLE driver.
///
/// # Panics
/// Panics if initialization fails on one of the components, such as MPSL or SDC.
pub fn build_controller(
    peripherals: &mut crate::OptionalPeripherals,
    spawner: Spawner,
) -> BleController {
    debug!("Initializing nRF BLE driver");
    let mpsl = get_or_init_mpsl(peripherals, spawner);
    let sdc_p = take_sdc_peripherals(peripherals);

    let rng = RNG.init(ariel_os_random::crypto_rng_send());

    let sdc_mem = SDC_MEM.init(sdc::Mem::new());

    build_sdc(sdc_p, rng, mpsl, sdc_mem).expect("Failed to build SDC")
}

/// Initializes MPSL early, and the flash that storage writes through it.
///
/// With BLE, flash writes and erases go through MPSL's timeslots, so that they don't stall the
/// CPU while MPSL needs it for the radio. MPSL's task has to be able to run while storage uses the
/// flash.
///
/// # Panics
///
/// Panics if MPSL fails to initialize, or if the NVMC was already taken.
#[cfg(all(context = "nrf52", feature = "storage"))]
pub fn init_flash(peripherals: &mut crate::OptionalPeripherals, spawner: Spawner) {
    let mpsl = get_or_init_mpsl(peripherals, spawner);
    let flash = mpsl::Flash::take(mpsl, peripherals.NVMC.take().unwrap());
    crate::storage::set_flash(SameExecutorCell::new(flash, spawner));
}

/// Returns MPSL, starting it and its task on first use.
///
/// # Panics
///
/// Panics if MPSL fails to initialize, or when called from another executor than the one that
/// started it.
fn get_or_init_mpsl(
    peripherals: &mut crate::OptionalPeripherals,
    spawner: Spawner,
) -> &'static MultiprotocolServiceLayer<'static> {
    let started = MPSL_REF.lock(|mpsl| {
        mpsl.borrow().as_ref().map(|mpsl| {
            *mpsl
                .get(spawner)
                .expect("MPSL is only used from the executor that runs it")
        })
    });
    if let Some(mpsl) = started {
        return mpsl;
    }

    debug!("Initializing nRF MPSL");
    let mpsl_p = take_mpsl_peripherals(peripherals);

    #[allow(clippy::cast_possible_truncation)]
    let lfclk_cfg = mpsl::raw::mpsl_clock_lfclk_cfg_t {
        source: mpsl::raw::MPSL_CLOCK_LF_SRC_RC as u8,
        rc_ctiv: mpsl::raw::MPSL_RECOMMENDED_RC_CTIV as u8,
        rc_temp_ctiv: mpsl::raw::MPSL_RECOMMENDED_RC_TEMP_CTIV as u8,
        accuracy_ppm: mpsl::raw::MPSL_DEFAULT_CLOCK_ACCURACY_PPM as u16,
        skip_wait_lfclk_started: mpsl::raw::MPSL_DEFAULT_SKIP_WAIT_LFCLK_STARTED != 0,
    };
    #[cfg(all(context = "nrf52", feature = "storage"))]
    let instance = mpsl::MultiprotocolServiceLayer::with_timeslots(
        mpsl_p,
        Irqs,
        lfclk_cfg,
        TIMESLOT_MEM.init(mpsl::SessionMem::new()),
    );
    #[cfg(not(all(context = "nrf52", feature = "storage")))]
    let instance = mpsl::MultiprotocolServiceLayer::new(mpsl_p, Irqs, lfclk_cfg);
    let mpsl: &'static _ = MPSL.init(instance.expect("Failed to initialize MPSL"));
    spawner.spawn(mpsl_task(mpsl).unwrap());

    MPSL_REF.lock(|cell| cell.replace(Some(SameExecutorCell::new(mpsl, spawner))));
    mpsl
}

#[embassy_executor::task]
async fn mpsl_task(mpsl: &'static MultiprotocolServiceLayer<'static>) -> ! {
    debug!("Starting nRF MPSL task");
    mpsl.run().await
}

/// Builds the SoftDevice Controller (SDC) with the given peripherals and memory.
///
/// # Errors
///
/// An error is returned if the SDC cannot be built with the provided configuration.
/// The meaning of the errors code can be found in [nrfxlib](https://github.com/nrfconnect/sdk-nrfxlib/blob/3a14dbc326c385a0161fc122f72b6d9be308f7d6/softdevice_controller/include/sdc.h).
#[expect(
    clippy::doc_markdown,
    reason = "gets wrongly triggered for 'SoftDevice'"
)]
fn build_sdc<'d, const N: usize>(
    p: nrf_sdc::Peripherals<'d>,
    rng: &'d mut ariel_os_random::CryptoRngSend,
    mpsl: &'d MultiprotocolServiceLayer<'_>,
    mem: &'d mut sdc::Mem<N>,
) -> Result<nrf_sdc::SoftdeviceController<'d>, nrf_sdc::Error> {
    let builder = sdc::Builder::new()?;

    // Order matters here if we want multirole to work.

    #[cfg(feature = "ble-peripheral")]
    let builder = builder.support_adv();
    #[cfg(feature = "ble-central")]
    let builder = builder.support_scan();
    #[cfg(feature = "ble-peripheral")]
    let builder = builder.support_peripheral();
    #[cfg(feature = "ble-central")]
    let builder = builder.support_central();
    #[cfg(feature = "ble-peripheral")]
    let builder = builder.peripheral_count(1)?;
    #[cfg(feature = "ble-central")]
    let builder = builder.central_count(1)?;

    #[allow(clippy::cast_possible_truncation)]
    let builder = builder.buffer_cfg(MTU as u16, MTU as u16, L2CAP_TXQ, L2CAP_RXQ)?;

    builder.build(p, rng, mpsl, mem)
}
