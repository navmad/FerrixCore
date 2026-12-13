//! Common nRF52 boot sequence for SoftDevice-based boards.
//!
//! Every board using the S140 SoftDevice has to reserve interrupt priorities
//! and capture the reset reason before anything else runs. Keeping that here
//! means a new board only supplies pins and device configuration.

use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

use embassy_nrf::interrupt::{InterruptExt, Priority};
use nrf_pac as pac;

static DCDC_REG1_ENABLED: AtomicBool = AtomicBool::new(false);
static LFCLK_MODE: AtomicU8 = AtomicU8::new(0);
static SD_DCDC_RESULT: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(u32::MAX);

/// Sleep-clock accuracy for an external 32.768 kHz crystal (`LFXO`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LfclkAccuracy {
    Ppm20,
    #[default]
    Ppm50,
    Ppm100,
    Ppm250,
}

/// Low-frequency clock (`32.768 kHz`) source for both `RTC1` (`embassy-time`)
/// and the S140 SoftDevice.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Lfclk {
    /// Internal `32.768 kHz` RC oscillator (`500 ppm`, periodic calibration).
    /// Safe fallback for boards without an external `32.768 kHz` crystal.
    #[default]
    InternalRc,
    /// External `32.768 kHz` crystal oscillator (`LFXO`).
    /// Only enable when the board populates the crystal on `XL1`/`XL2`.
    ExternalXtal(LfclkAccuracy),
}

impl Lfclk {
    const fn to_u8(self) -> u8 {
        match self {
            Self::InternalRc => 0,
            Self::ExternalXtal(LfclkAccuracy::Ppm20) => 1,
            Self::ExternalXtal(LfclkAccuracy::Ppm50) => 2,
            Self::ExternalXtal(LfclkAccuracy::Ppm100) => 3,
            Self::ExternalXtal(LfclkAccuracy::Ppm250) => 4,
        }
    }

    const fn from_u8(raw: u8) -> Self {
        match raw {
            1 => Self::ExternalXtal(LfclkAccuracy::Ppm20),
            2 => Self::ExternalXtal(LfclkAccuracy::Ppm50),
            3 => Self::ExternalXtal(LfclkAccuracy::Ppm100),
            4 => Self::ExternalXtal(LfclkAccuracy::Ppm250),
            _ => Self::InternalRc,
        }
    }
}

/// Board-level nRF52 startup hardware options.
///
/// Defaults are conservative so boards without external inductors or crystals
/// boot safely; boards with those components opt in via [`init_with`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StartupConfig {
    /// Enable the internal stage-1 buck DC-DC regulator (`REG1`, VDD -> DEC4).
    /// Only enable when the board populates the external `DCC`/`DEC4` inductor.
    pub dcdc_reg1: bool,
    /// `32.768 kHz` low-frequency clock source.
    pub lfclk: Lfclk,
}

/// Live hardware status read from `CLOCK.LFCLKSTAT` and `POWER.DCDCEN*`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HardwarePowerClockStatus {
    pub configured_lfclk: Lfclk,
    pub lfclk_running: bool,
    pub lfclk_src: u8,
    pub lfclkstat_raw: u32,
    pub configured_dcdc_reg1: bool,
    pub dcdc_reg1_active: bool,
    pub dcdc_reg0_active: bool,
    /// Return code from `sd_power_dcdc_mode_set` (`u32::MAX` if not called).
    pub sd_dcdc_result: u32,
}

pub(crate) fn record_sd_dcdc_result(ret: u32) {
    SD_DCDC_RESULT.store(ret, Ordering::Relaxed);
}

/// Returns whether [`init_with`] enabled the `REG1` buck DC-DC regulator.
pub fn dcdc_reg1_enabled() -> bool {
    DCDC_REG1_ENABLED.load(Ordering::Relaxed)
}

/// Returns the `32.768 kHz` LFCLK configuration chosen at startup.
pub fn lfclk_config() -> Lfclk {
    Lfclk::from_u8(LFCLK_MODE.load(Ordering::Relaxed))
}

/// Read live LFCLK and DC-DC hardware registers for diagnostics.
pub fn hardware_power_clock_status() -> HardwarePowerClockStatus {
    let lfclkstat = pac::CLOCK.lfclkstat().read();
    let lfclkstat_raw = lfclkstat.0;
    let dcdc_reg1_active = pac::POWER.dcdcen().read().dcdcen();
    let dcdc_reg0_active = pac::POWER.dcdcen0().read().dcdcen();
    HardwarePowerClockStatus {
        configured_lfclk: lfclk_config(),
        lfclk_running: (lfclkstat_raw & (1 << 16)) != 0,
        lfclk_src: (lfclkstat_raw & 0x3) as u8,
        lfclkstat_raw,
        configured_dcdc_reg1: dcdc_reg1_enabled(),
        dcdc_reg1_active,
        dcdc_reg0_active,
        sd_dcdc_result: SD_DCDC_RESULT.load(Ordering::Relaxed),
    }
}

/// Initialise the nRF peripherals with SoftDevice-safe interrupt priorities
/// and default (`LDO` + `InternalRc`) hardware configuration.
pub fn init() -> embassy_nrf::Peripherals {
    init_with(StartupConfig::default())
}

/// Initialise the nRF peripherals with SoftDevice-safe interrupt priorities
/// and board-specific startup options.
///
/// The S140 stack reserves priorities 0, 1 and 4, so Embassy system and
/// peripheral interrupts are placed on 2 and 3.
pub fn init_with(opts: StartupConfig) -> embassy_nrf::Peripherals {
    crate::reset::clear_bootloader_magic();
    DCDC_REG1_ENABLED.store(opts.dcdc_reg1, Ordering::Relaxed);
    LFCLK_MODE.store(opts.lfclk.to_u8(), Ordering::Relaxed);

    let mut config = embassy_nrf::config::Config::default();
    config.gpiote_interrupt_priority = Priority::P2;
    config.time_interrupt_priority = Priority::P2;
    config.dcdc.reg1 = opts.dcdc_reg1;
    config.lfclk_source = match opts.lfclk {
        Lfclk::InternalRc => embassy_nrf::config::LfclkSource::InternalRC,
        Lfclk::ExternalXtal(_) => embassy_nrf::config::LfclkSource::ExternalXtal,
    };
    let peripherals = embassy_nrf::init(config);

    embassy_nrf::interrupt::USBD.set_priority(Priority::P3);
    embassy_nrf::interrupt::TWISPI0.set_priority(Priority::P3);
    embassy_nrf::interrupt::TWISPI1.set_priority(Priority::P3);
    embassy_nrf::interrupt::SAADC.set_priority(Priority::P3);
    embassy_nrf::interrupt::QSPI.set_priority(Priority::P3);
    embassy_nrf::interrupt::UARTE0.set_priority(Priority::P3);

    // POWER.RESETREAS is sticky; capture it before a later reset can change it.
    ferrix_core::state::RESET_REASON.store(
        reset_reason(),
        Ordering::Relaxed,
    );

    peripherals
}

/// Read `POWER.RESETREAS`.
pub fn reset_reason() -> u32 {
    pac::POWER.resetreas().read().0
}

/// Returns `true` when USB VBUS power is detected (`POWER.USBREGSTATUS.VBUSDETECT`).
///
/// Uses `sd_power_usbregstatus_get` when the S140 SoftDevice is active, or
/// reads `NRF_POWER->USBREGSTATUS` directly when the SoftDevice is disabled.
pub fn usb_vbus_present() -> bool {
    if crate::sd_ffi::softdevice_is_enabled() {
        crate::sd_ffi::power_usbregstatus_get().is_some_and(|status| (status & 1) != 0)
    } else {
        pac::POWER.usbregstatus().read().vbusdetect()
    }
}

/// Read the nRF52840 die temperature in `0.1 °C` units (`i16`) for Cayenne LPP
/// temperature telemetry (`LPP_TEMPERATURE = 0x67`).
///
/// Uses `sd_temp_get` (via [`crate::sd_ffi`]) when the S140 SoftDevice is
/// active (`NRF_TEMP` is a SoftDevice-restricted peripheral), or polls
/// `pac::TEMP` directly when the SoftDevice is disabled.
pub fn mcu_temperature_tenths_c() -> Option<i16> {
    let raw_quarters: i32 = if crate::sd_ffi::softdevice_is_enabled() {
        crate::sd_ffi::temp_get_quarters()?
    } else {
        let temp = pac::TEMP;
        temp.events_datardy().write_value(0);
        temp.tasks_start().write_value(1);
        let mut spins = 10_000u32;
        while temp.events_datardy().read() == 0 {
            spins -= 1;
            if spins == 0 {
                temp.tasks_stop().write_value(1);
                return None;
            }
        }
        let val = temp.temp().read() as i32;
        temp.tasks_stop().write_value(1);
        val
    };
    // raw_quarters is in 0.25 °C units; convert to 0.1 °C (tenths):
    // quarters * 0.25 * 10 = (quarters * 5) / 2.
    let tenths = (raw_quarters * 5) / 2;
    i16::try_from(tenths).ok()
}

