//! Reset and DFU entry points.

use defmt::info;
use nrf_pac as pac;

/// Reset the node through the ARM system control block.
pub fn system_reset() -> ! {
    cortex_m::peripheral::SCB::sys_reset()
}

/// Adafruit nRF52 bootloader mode selected via `NRF_POWER->GPREGRET`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum BootloaderMode {
    /// `0x57`: USB UF2 mass-storage + CDC serial DFU.
    UsbUf2 = 0x57,
    /// `0xA8`: BLE OTA DFU (OTAFIX advertises `TNM1_DFU`).
    BleOta = 0xA8,
}

/// Clear any stale DFU magic in `NRF_POWER->GPREGRET` on boot before the
/// SoftDevice takes ownership of `POWER`.
pub fn clear_bootloader_magic() {
    pac::POWER.gpregret().write(|w| w.set_gpregret(0));
}

/// Reboot into the Adafruit DFU bootloader in USB UF2/Serial mode (`0x57`).
pub fn reboot_to_bootloader() -> ! {
    reboot_to_bootloader_mode(BootloaderMode::UsbUf2)
}

/// Reboot into the Adafruit DFU bootloader with the requested [`BootloaderMode`].
///
/// Queries the SoftDevice Manager directly to pick between the SoftDevice
/// `GPREGRET` SVC and a direct `NRF_POWER->GPREGRET` register write.
pub fn reboot_to_bootloader_mode(mode: BootloaderMode) -> ! {
    let magic = mode as u8;
    info!(
        "Rebooting into Adafruit DFU Bootloader (GPREGRET={=u8:#x})...",
        magic
    );
    if crate::sd_ffi::softdevice_is_enabled() {
        crate::sd_ffi::power_gpregret_write(magic);
    } else {
        pac::POWER.gpregret().write(|w| w.set_gpregret(magic));
    }
    system_reset()
}

/// Put the nRF52840 into System OFF (deep power-down). Does not return.
pub fn system_power_off() -> ! {
    info!("Entering System OFF...");
    if crate::sd_ffi::softdevice_is_enabled() {
        let ret = crate::sd_ffi::power_system_off();
        defmt::warn!("sd_power_system_off returned {=u32:#x}", ret);
    }
    // Write SYSTEMOFF directly when the SoftDevice is disabled (or became
    // disabled before the SVC ran). When the SoftDevice is active, `POWER` is
    // SoftDevice-protected and a return from `sd_power_system_off` indicates
    // emulated System OFF under a debugger, so halt in WFE.
    if !crate::sd_ffi::softdevice_is_enabled() {
        pac::POWER.systemoff().write(|w| w.set_systemoff(true));
    }
    loop {
        cortex_m::asm::wfe();
    }
}
