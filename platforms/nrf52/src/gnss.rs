//! L76K GNSS task body shared by nRF52 boards.
//!
//! The module sits on UARTE0 at 9600 baud. Power/reset sequencing and UART
//! reads come from `ferrix-l76k`; NMEA parsing, periodic acquisition, clock
//! sync, diagnostics, and hardware switch logic live in `ferrix-core::gps`.
//! Boards wrap [`run`] in their own `#[embassy_executor::task]`.

use defmt::{info, warn};
use embassy_futures::select::{select, Either};
use embassy_nrf::gpio::{AnyPin, Input};
use embassy_nrf::peripherals;
use embassy_nrf::uarte::{self, Uarte, UarteRxWithIdle, UarteTx};
use embassy_time::{Delay, Instant, Timer};
use embedded_hal::digital::OutputPin;

use ferrix_core::gps::{self, GPS_WAKE};
use ferrix_l76k::{L76k, L76kConfig};

pub fn gps_enabled() -> bool {
    gps::gps_enabled()
}

pub fn set_gps_enabled(enabled: bool) {
    gps::set_gps_enabled(enabled);
}

embassy_nrf::bind_interrupts!(struct GpsIrqs {
    UARTE0 => embassy_nrf::uarte::InterruptHandler<peripherals::UARTE0>;
});

/// Wiring for the GNSS module. `reset` may be [`ferrix_l76k::NoPin`] on
/// boards that do not route the module's reset line.
pub struct GnssPins<Standby, Reset> {
    /// MCU receive pin (the module's TX).
    pub rx: AnyPin,
    /// MCU transmit pin (the module's RX).
    pub tx: AnyPin,
    pub standby: Standby,
    pub reset: Reset,
    /// Optional physical GPS slide switch (active HIGH, software-polled at 1 Hz).
    pub hw_switch: Option<Input<'static>>,
    pub timer1: peripherals::TIMER1,
    pub ppi_ch0: peripherals::PPI_CH0,
    pub ppi_ch1: peripherals::PPI_CH1,
}

/// Adapter that exposes the nRF idle-delimited UART receiver as an
/// `embedded-io-async` reader.
///
/// `embassy-nrf`'s `UarteRxWithIdle` uses `TIMER1` + PPI to complete
/// `read_until_idle` once the line goes quiet after an NMEA burst, avoiding
/// per-byte wakeups.
struct GpsUart {
    _tx: UarteTx<'static, peripherals::UARTE0>,
    rx: UarteRxWithIdle<'static, peripherals::UARTE0, peripherals::TIMER1>,
}

impl embedded_io_async::ErrorType for GpsUart {
    type Error = embedded_io_async::ErrorKind;
}

impl embedded_io_async::Read for GpsUart {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        self.rx
            .read_until_idle(buf)
            .await
            .map_err(|_| embedded_io_async::ErrorKind::Other)
    }
}

/// Read NMEA from the L76K and drive the `ferrix-core` GNSS controller.
pub async fn run<Standby, Reset>(
    uarte: peripherals::UARTE0,
    pins: GnssPins<Standby, Reset>,
    config: L76kConfig,
) -> !
where
    Standby: OutputPin,
    Reset: OutputPin,
{
    let mut uart_config = uarte::Config::default();
    uart_config.baudrate = uarte::Baudrate::BAUD9600;
    // Uarte::new takes (rxd, txd).
    let uart = Uarte::new(uarte, GpsIrqs, pins.rx, pins.tx, uart_config);
    let (tx, rx) = uart.split_with_idle(pins.timer1, pins.ppi_ch0, pins.ppi_ch1);

    // Start asleep and held in reset; the controller powers it on when requested.
    let mut l76k = L76k::new(GpsUart { _tx: tx, rx }, pins.standby, pins.reset, Delay, config)
        .expect("L76K control pins");

    let hw_switch = pins.hw_switch;
    let has_switch = hw_switch.is_some();
    gps::configure_hw_switch(has_switch);
    let mut last_switch_ms = Instant::now().as_millis();
    if let Some(sw) = hw_switch.as_ref() {
        gps::poll_hw_switch(sw.is_high(), last_switch_ms);
    }

    let mut hw_on = false;
    let mut line = [0u8; 128];
    let mut len = 0usize;
    let mut buf = [0u8; 128];

    loop {
        let now = Instant::now().as_millis();
        if let Some(sw) = hw_switch.as_ref() {
            if now.saturating_sub(last_switch_ms) >= 1_000 {
                last_switch_ms = now;
                if gps::poll_hw_switch(sw.is_high(), now) {
                    info!("GPS: hardware switch turned on");
                }
            }
        }

        gps::tick(now);

        let want = gps::want_hw_on();
        if want != hw_on {
            hw_on = want;
            if hw_on {
                if l76k.power_on().await.is_err() {
                    warn!("GPS: power-on pin error");
                }
                gps::on_hw_state(true);
                len = 0;
                info!("GPS: powered on");
            } else {
                if l76k.power_off().await.is_err() {
                    warn!("GPS: power-off pin error");
                }
                gps::on_hw_state(false);
                len = 0;
                info!("GPS: powered off");
            }
        }

        if !hw_on {
            gps::confirm_hw_off();
            if gps::is_powering_off() {
                core::future::pending::<()>().await;
            }
            let wake_in = gps::next_wake_delay_ms(now);
            let sleep_ms = if has_switch {
                Some(wake_in.map(|ms| ms.min(1_000)).unwrap_or(1_000))
            } else {
                wake_in
            };
            if let Some(ms) = sleep_ms {
                let _ = select(GPS_WAKE.wait(), Timer::after_millis(ms.max(1))).await;
            } else {
                GPS_WAKE.wait().await;
            }
            continue;
        }

        // Cancel UART read only on explicit GPS_WAKE or after 2.5 s of silence
        // (1 Hz NMEA bursts finish cleanly on UART idle without getting cut in half).
        match select(
            l76k.read(&mut buf),
            select(GPS_WAKE.wait(), Timer::after_millis(2_500)),
        )
        .await
        {
            Either::First(Ok(n)) => {
                if n > 0 {
                    let rx_now = Instant::now().as_millis();
                    gps::on_uart_bytes(n as u32, rx_now);
                    for &b in &buf[..n] {
                        if b == b'\n' {
                            if len > 0 {
                                gps::on_sentence(&line[..len], rx_now);
                                len = 0;
                            }
                        } else if b != b'\r' {
                            if len < line.len() {
                                line[len] = b;
                                len += 1;
                            } else {
                                // Drop an overlong sentence and resynchronise.
                                len = 0;
                            }
                        }
                    }
                }
            }
            Either::First(Err(_)) => {
                len = 0;
                warn!("GPS: UART read error");
                Timer::after_millis(100).await;
            }
            Either::Second(_) => {
                // Drop any half-received sentence discarded when read() was cancelled.
                len = 0;
            }
        }
    }
}
