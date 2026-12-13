//! Wio Tracker L1 Pro implementation of the runtime application board interface.

use defmt::info;
use embassy_nrf::gpio::Output;
use embassy_nrf::saadc;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::TrySendError;
use embassy_sync::signal::Signal;
use embassy_time::Instant;
use ferrix_core::companion::protocol::CompanionNode;
use ferrix_nrf52::buzzer::PassiveBuzzer;
use ferrix_runtime::app::{AppBoard, UiSound, UiState};
use ferrix_sh1106::Framebuffer;
use ferrix_wio_tracker_l1_pro_logic::power::DisplayPower;
use ferrix_wio_tracker_l1_pro_logic::sound::{pattern, Pattern};

use crate::display::{DisplayCmd, DISPLAY_CMD, DISPLAY_RETURN};
use crate::gps;

/// Sound requests played off the radio RX/TX loop by [`buzzer_task`].
pub static BUZZER_SIGNAL: Signal<CriticalSectionRawMutex, UiSound> = Signal::new();

/// Background task that drives the passive buzzer without stalling `app::run`.
#[embassy_executor::task]
pub async fn buzzer_task(mut buzzer: PassiveBuzzer<'static>) -> ! {
    loop {
        let sound = BUZZER_SIGNAL.wait().await;
        if !ferrix_core::state::buzzer_enabled() {
            continue;
        }
        match pattern(sound) {
            Pattern::Beep((hz, ms)) => buzzer.beep(hz, ms).await,
            Pattern::Melody { tones, gap_ms } => buzzer.melody(tones, gap_ms).await,
        }
    }
}

/// Board-side devices used by the application loop.
pub struct WioApp {
    led: Output<'static>,
    fb: Option<&'static mut Framebuffer>,
    vbat_en: Option<Output<'static>>,
    has_display: bool,
    battery_adc: saadc::Saadc<'static, 1>,
    battery_filter: ferrix_core::battery::BatteryMvFilter,
    power: DisplayPower,
}

impl WioApp {
    pub fn new(
        led: Output<'static>,
        fb: Option<&'static mut Framebuffer>,
        vbat_en: Option<Output<'static>>,
        battery_adc: saadc::Saadc<'static, 1>,
    ) -> Self {
        let now = Instant::now();
        let has_display = fb.is_some();
        let mut battery_filter = ferrix_core::battery::BatteryMvFilter::new();
        let initial_mv = crate::battery_millivolts();
        if initial_mv >= crate::MIN_PLAUSIBLE_BATTERY_MV {
            battery_filter.update(initial_mv);
        }
        Self {
            led,
            fb,
            vbat_en,
            has_display,
            battery_adc,
            battery_filter,
            power: DisplayPower::new(now),
        }
    }

    fn reclaim_fb(&mut self) {
        if self.fb.is_none() {
            if let Ok(fb) = DISPLAY_RETURN.try_receive() {
                self.fb = Some(fb);
            }
        }
    }
}

/// Drive the status LED unless the user disabled LEDs in the UI.
pub fn set_status_led(led: &mut Output<'static>, on: bool) {
    if on && !ferrix_core::state::leds_disabled() {
        led.set_high();
    } else {
        led.set_low();
    }
}

impl AppBoard for WioApp {
    fn page_count(&self) -> u8 {
        crate::display::ui::PAGE_COUNT
    }

    fn has_display(&self) -> bool {
        self.has_display
    }

    fn has_battery_adc(&self) -> bool {
        crate::HAS_BATTERY_ADC
    }

    fn gps_enabled(&self) -> bool {
        gps::gps_enabled()
    }

    fn set_gps_enabled(&mut self, on: bool) {
        gps::set_gps_enabled(on);
        info!("Input: GPS power {}", if on { "on" } else { "off" });
    }

    fn set_led(&mut self, on: bool) {
        set_status_led(&mut self.led, on);
    }

    fn advert_feedback(&mut self) {
        set_status_led(&mut self.led, true);
    }

    fn render(&mut self, node: &CompanionNode<'_>, ui: &UiState, _full: bool) -> bool {
        if !self.has_display {
            return true;
        }
        self.reclaim_fb();
        let Some(fb) = self.fb.take() else {
            return false;
        };
        // The OLED has no refresh cost and its RAM keeps updating while
        // the panel is off, so a wake always shows current content.
        crate::display::ui::render_dashboard(node, ui, gps::gps_enabled(), fb);
        match DISPLAY_CMD.try_send(DisplayCmd::Flush { fb }) {
            Ok(()) => {
                self.power.mark_refreshed(Instant::now());
                true
            }
            Err(TrySendError::Full(DisplayCmd::Flush { fb })) => {
                self.fb = Some(fb);
                false
            }
            Err(TrySendError::Full(DisplayCmd::SetOn(_) | DisplayCmd::PowerOff)) => unreachable!(),
        }
    }

    fn input_wake(&mut self) {
        if self.power.wake(Instant::now())
            && (!self.has_display || DISPLAY_CMD.try_send(DisplayCmd::SetOn(true)).is_ok())
        {
            self.power.commit(true);
        }
    }

    fn tick(&mut self, node: &CompanionNode<'_>, ui: &UiState, _tick: u32) {
        self.reclaim_fb();
        if self.power.idle_expired(Instant::now())
            && (!self.has_display || DISPLAY_CMD.try_send(DisplayCmd::SetOn(false)).is_ok())
        {
            self.power.commit(false);
        }

        let interval_secs = ferrix_core::state::display_refresh_interval_secs();
        if self.power.periodic_due(Instant::now(), interval_secs) {
            let _ = self.render(node, ui, false);
        }
    }

    async fn sample_battery(&mut self) -> Option<u16> {
        let raw_mv = crate::sample_battery_adc_mv(&mut self.battery_adc).await?;
        let mv = self.battery_filter.update(raw_mv);
        crate::set_battery_millivolts(mv);
        Some(mv)
    }

    fn usb_powered(&self) -> bool {
        ferrix_nrf52::startup::usb_vbus_present()
    }

    fn set_leds_disabled(&mut self, disabled: bool) {
        crate::host::set_leds_disabled(disabled);
    }

    fn beep(&mut self, sound: UiSound) {
        if ferrix_core::state::buzzer_enabled() {
            BUZZER_SIGNAL.signal(sound);
        }
    }

    async fn prepare_ota_dfu(&mut self, node: &CompanionNode<'_>, _ui: &UiState) {
        self.power.commit(true);
        if !self.has_display {
            return;
        }
        let fb = match self.fb.take() {
            Some(fb) => fb,
            None => DISPLAY_RETURN.receive().await,
        };
        crate::display::ui::render_ota_dfu(node, fb);
        DISPLAY_CMD.send(DisplayCmd::SetOn(true)).await;
        DISPLAY_CMD.send(DisplayCmd::Flush { fb }).await;
        // Wait for the OTA notice to finish painting before resetting.
        self.fb = Some(DISPLAY_RETURN.receive().await);
    }

    fn reboot_to_ota_dfu(&mut self) -> ! {
        ferrix_nrf52::reset::reboot_to_bootloader_mode(ferrix_nrf52::reset::BootloaderMode::BleOta)
    }

    async fn prepare_power_off(
        &mut self,
        _node: &CompanionNode<'_>,
        _reason: ferrix_core::command::PowerOffReason,
    ) {
        self.power.commit(false);
        if !self.has_display {
            return;
        }
        if self.fb.is_none() {
            if let Ok(fb) = embassy_time::with_timeout(
                embassy_time::Duration::from_secs(2),
                DISPLAY_RETURN.receive(),
            )
            .await
            {
                self.fb = Some(fb);
            }
        }
        if self.fb.is_some() {
            while DISPLAY_CMD.try_receive().is_ok() {}
        }
        crate::display::DISPLAY_SLEEP_ACK.reset();
        if embassy_time::with_timeout(
            embassy_time::Duration::from_millis(500),
            DISPLAY_CMD.send(DisplayCmd::PowerOff),
        )
        .await
        .is_ok()
        {
            let _ = embassy_time::with_timeout(
                embassy_time::Duration::from_secs(2),
                crate::display::DISPLAY_SLEEP_ACK.wait(),
            )
            .await;
        }
    }

    fn power_off(&mut self) -> ! {
        if let Some(pin) = self.vbat_en.as_mut() {
            pin.set_low();
        }
        ferrix_nrf52::reset::system_power_off()
    }
}
