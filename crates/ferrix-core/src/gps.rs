//! NMEA parsing and GNSS acquisition controller.
//!
//! Keeps all GNSS state, periodic acquisition, one-shot acquisition (`gps once`),
//! GSA 2D/3D mode preference, validated NMEA clock sync, TTFF statistics,
//! diagnostics, and physical hardware switch state in `ferrix-core` so every
//! behavior is host-testable and board-independent.

use core::cell::RefCell;
use core::fmt::Write;
use core::sync::atomic::{AtomicBool, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::signal::Signal;

use crate::state::{gps_state, update_gps_state, GpsState, GPS_BYTES, GPS_SENTENCES};

/// Periodic / one-shot acquisition timeout once a fix has been seen (5 min).
pub const PERIODIC_ACQUISITION_TIMEOUT_MS: u64 = 300_000;
/// Default first-fix timeout before any fix since boot (1 hour; `0` = no limit).
pub const DEFAULT_FIRST_FIX_TIMEOUT_SECS: u32 = 3_600;
/// Maximum configurable first-fix timeout via CLI (24 hours).
pub const MAX_FIRST_FIX_TIMEOUT_SECS: u32 = 86_400;
/// Satellite count that lets a periodic window finish immediately once settled.
pub const MIN_SATS_FOR_FIX: u8 = 5;
/// Settle time after first fix before periodic / one-shot sleep (10 s).
pub const FIX_SETTLE_MS: u64 = 10_000;
/// Window during which a recent 3D fix is kept over a less-precise 2D fix (5 min).
pub const FIX_3D_PREFERRED_MS: u64 = 300_000;
/// Periodic RTC re-sync interval from NMEA time (30 min).
pub const TIME_SYNC_INTERVAL_MS: u64 = 1_800_000;

/// Signal that wakes the board GNSS task when requested state or schedule changes.
pub static GPS_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// Latched during device power-off so GNSS cannot be re-enabled before System OFF.
static GPS_POWER_OFF: AtomicBool = AtomicBool::new(false);
/// Signalled once the board GNSS task confirms hardware power-off.
static GPS_POWERED_OFF: Signal<CriticalSectionRawMutex, ()> = Signal::new();

#[cfg(test)]
fn now_ms() -> u64 {
    1
}

#[cfg(not(test))]
fn now_ms() -> u64 {
    embassy_time::Instant::now().as_millis()
}

/// Snapshot of the last coherent valid fix.
#[derive(Clone, Copy, Debug, Default)]
pub struct LastFix {
    pub valid: bool,
    pub latitude: f32,
    pub longitude: f32,
    pub altitude_m: f32,
    pub satellites: u8,
    pub timestamp: u32,
    pub acquired_at_ms: u64,
    /// GSA fix mode: `0` = unknown, `2` = 2D, `3` = 3D.
    pub fix_mode: u8,
}

/// Acquisition TTFF and consecutive fix/miss counters.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FixStats {
    pub last_ttff_ms: u32,
    pub max_ttff_ms: u32,
    pub consecutive_fixes: u32,
    pub consecutive_misses: u32,
}

/// GNSS controller managing power state, acquisition windows, clock sync, and diagnostics.
pub struct GpsController {
    gps_on: bool,
    saved_gps_on: bool,
    period_secs: u32,
    first_fix_timeout_secs: u32,

    hw_active: bool,
    has_hw_switch: bool,
    hw_switch_known: bool,
    last_hw_switch: bool,
    hw_switch_enabled: bool,

    acquiring_periodically: bool,
    next_acquisition_ms: u64,
    acquisition_started_ms: u64,
    first_fix_in_window_ms: u64,
    good_fix_in_window: bool,
    once_deadline_ms: u64,

    time_sync_needed: bool,
    time_valid: u32,
    next_time_check_ms: u64,
    last_time_sync_ms: u64,

    live_valid: bool,
    live_lat: f32,
    live_lon: f32,
    live_alt: f32,
    live_has_alt: bool,
    live_sats: u8,
    live_hdop: f32,
    live_speed_knots: f32,
    live_course_deg: f32,
    live_year: u16,
    live_month: u8,
    live_day: u8,
    live_hour: u8,
    live_minute: u8,
    live_second: u8,

    last_fix: LastFix,
    fix_stats: FixStats,

    uart_bytes: u32,
    nmea_ok: u32,
    nmea_bad: u32,
    begin_calls: u32,
    stop_calls: u32,
    uart_seen: bool,
    last_uart_ms: u64,
    nmea_seen: bool,
    last_nmea_ms: u64,
    gsa_fix_mode: u8,
    gsa_ms: u64,
}

impl GpsController {
    pub const fn new() -> Self {
        Self {
            gps_on: false,
            saved_gps_on: false,
            period_secs: 0,
            first_fix_timeout_secs: DEFAULT_FIRST_FIX_TIMEOUT_SECS,

            hw_active: false,
            has_hw_switch: false,
            hw_switch_known: false,
            last_hw_switch: false,
            hw_switch_enabled: true,

            acquiring_periodically: false,
            next_acquisition_ms: 0,
            acquisition_started_ms: 0,
            first_fix_in_window_ms: 0,
            good_fix_in_window: false,
            once_deadline_ms: 0,

            time_sync_needed: true,
            time_valid: 0,
            next_time_check_ms: 0,
            last_time_sync_ms: 0,

            live_valid: false,
            live_lat: 0.0,
            live_lon: 0.0,
            live_alt: 0.0,
            live_has_alt: false,
            live_sats: 0,
            live_hdop: 0.0,
            live_speed_knots: 0.0,
            live_course_deg: 0.0,
            live_year: 0,
            live_month: 0,
            live_day: 0,
            live_hour: 0,
            live_minute: 0,
            live_second: 0,

            last_fix: LastFix {
                valid: false,
                latitude: 0.0,
                longitude: 0.0,
                altitude_m: 0.0,
                satellites: 0,
                timestamp: 0,
                acquired_at_ms: 0,
                fix_mode: 0,
            },
            fix_stats: FixStats {
                last_ttff_ms: 0,
                max_ttff_ms: 0,
                consecutive_fixes: 0,
                consecutive_misses: 0,
            },

            uart_bytes: 0,
            nmea_ok: 0,
            nmea_bad: 0,
            begin_calls: 0,
            stop_calls: 0,
            uart_seen: false,
            last_uart_ms: 0,
            nmea_seen: false,
            last_nmea_ms: 0,
            gsa_fix_mode: 0,
            gsa_ms: 0,
        }
    }

    fn clear_live(&mut self) {
        self.live_valid = false;
        self.live_lat = 0.0;
        self.live_lon = 0.0;
        self.live_alt = 0.0;
        self.live_has_alt = false;
        self.live_sats = 0;
        self.live_hdop = 0.0;
        self.live_speed_knots = 0.0;
        self.live_course_deg = 0.0;
        self.live_year = 0;
        self.live_month = 0;
        self.live_day = 0;
        self.live_hour = 0;
        self.live_minute = 0;
        self.live_second = 0;
        self.time_valid = 0;
    }

    /// GSA fix mode if seen within the last 2 seconds, else `0` (unknown).
    pub fn current_fix_mode(&self, now_ms: u64) -> u8 {
        if self.gsa_fix_mode != 0 && now_ms.saturating_sub(self.gsa_ms) <= 2_000 {
            self.gsa_fix_mode
        } else {
            0
        }
    }

    /// Valid UTC epoch from the live parser date/time, or `0` if invalid/incomplete.
    pub fn current_epoch(&self) -> u32 {
        epoch_from_fields(
            self.live_year,
            self.live_month,
            self.live_day,
            self.live_hour,
            self.live_minute,
            self.live_second,
        )
    }

    fn time_sync_settled(&self) -> bool {
        !self.time_sync_needed || self.time_valid > 3
    }

    pub fn want_hw_on(&self) -> bool {
        self.hw_switch_enabled
            && self.gps_on
            && (self.period_secs == 0 || self.acquiring_periodically)
    }

    pub fn has_valid_fix(&self) -> bool {
        self.last_fix.valid || self.live_valid
    }

    fn start_periodic_acquisition(&mut self, now_ms: u64) {
        self.clear_live();
        self.acquiring_periodically = true;
        self.acquisition_started_ms = now_ms;
        self.first_fix_in_window_ms = 0;
        self.good_fix_in_window = false;
    }

    fn finish_periodic_acquisition(&mut self, now_ms: u64) {
        if self.first_fix_in_window_ms == 0 {
            self.fix_stats.consecutive_misses = self.fix_stats.consecutive_misses.saturating_add(1);
            self.fix_stats.consecutive_fixes = 0;
        }
        self.clear_live();
        self.acquiring_periodically = false;
        self.next_acquisition_ms =
            now_ms.saturating_add((self.period_secs as u64).saturating_mul(1_000));
    }

    fn reset_acquisition_window(&mut self, now_ms: u64) {
        if !self.hw_active {
            self.acquisition_started_ms = now_ms;
            self.first_fix_in_window_ms = 0;
            self.good_fix_in_window = false;
        }
        if self.period_secs > 0 && self.hw_switch_enabled {
            self.start_periodic_acquisition(now_ms);
        }
    }

    pub fn set_gps_on(&mut self, on: bool, now_ms: u64) {
        if on {
            self.once_deadline_ms = 0;
            if self.gps_on {
                return;
            }
            self.gps_on = true;
            self.begin_calls = self.begin_calls.saturating_add(1);
            self.reset_acquisition_window(now_ms);
        } else {
            if !self.gps_on {
                return;
            }
            self.gps_on = false;
            self.stop_calls = self.stop_calls.saturating_add(1);
            self.once_deadline_ms = 0;
            self.acquiring_periodically = false;
            self.clear_live();
        }
    }

    pub fn set_gps_period(&mut self, secs: u32, now_ms: u64) {
        self.period_secs = secs;
        self.next_acquisition_ms = now_ms;
        self.acquiring_periodically = false;
        if self.gps_on && self.hw_switch_enabled {
            self.reset_acquisition_window(now_ms);
        }
    }

    pub fn set_first_fix_timeout(&mut self, secs: u32) {
        self.first_fix_timeout_secs = secs.min(MAX_FIRST_FIX_TIMEOUT_SECS);
    }

    pub fn sync_time(&mut self) {
        self.clear_live();
        self.time_sync_needed = true;
    }

    pub fn configure_hw_switch(&mut self, has_switch: bool) {
        self.has_hw_switch = has_switch;
        if !has_switch {
            self.hw_switch_known = false;
            self.last_hw_switch = true;
            self.hw_switch_enabled = true;
        }
    }

    /// Poll a software-polled physical GPS switch (e.g. ThinkNode M1 `P1.01`, active HIGH).
    ///
    /// A LOW -> HIGH transition after the initial reading automatically turns GPS on.
    pub fn poll_hw_switch(&mut self, pin_high: bool, now_ms: u64) -> bool {
        if !self.has_hw_switch {
            return false;
        }
        let enables_gps = self.hw_switch_known && !self.last_hw_switch && pin_high;
        self.hw_switch_known = true;
        self.last_hw_switch = pin_high;
        self.hw_switch_enabled = pin_high;
        if enables_gps {
            if self.gps_on {
                self.once_deadline_ms = 0;
                self.reset_acquisition_window(now_ms);
            } else {
                self.set_gps_on(true, now_ms);
            }
        }
        enables_gps
    }

    pub fn on_hw_state(&mut self, active: bool) {
        self.hw_active = active;
        if !active {
            self.clear_live();
        }
    }

    pub fn start_once(&mut self, sync: bool, now_ms: u64) -> Result<&'static str, &'static str> {
        if self.has_hw_switch && !self.hw_switch_enabled {
            return Err("Error, gps hw switch off");
        }
        if sync {
            self.sync_time();
        }
        let reply = if !self.gps_on {
            "OK - turning on and acquiring"
        } else if self.period_secs > 0 && !self.hw_active {
            "OK - waking gps"
        } else {
            "OK - gps already on"
        };
        if self.gps_on {
            self.next_acquisition_ms = now_ms;
        } else {
            self.set_gps_on(true, now_ms);
            self.once_deadline_ms = now_ms.saturating_add(PERIODIC_ACQUISITION_TIMEOUT_MS);
        }
        Ok(reply)
    }

    pub fn on_uart_bytes(&mut self, count: u32, now_ms: u64) {
        if count > 0 {
            self.uart_bytes = self.uart_bytes.saturating_add(count);
            self.last_uart_ms = now_ms;
            self.uart_seen = true;
        }
    }

    /// Save the live fix into `last_fix` when coherent (`sats > 0`), applying the
    /// 3D-over-2D preference window. Returns `true` when accepted (stored or held
    /// back by a recent 3D fix).
    fn save_fix(&mut self, now_ms: u64) -> bool {
        if self.live_sats == 0 {
            return false;
        }
        let mode = self.current_fix_mode(now_ms);
        if mode == 2
            && self.last_fix.valid
            && self.last_fix.fix_mode == 3
            && now_ms.saturating_sub(self.last_fix.acquired_at_ms) < FIX_3D_PREFERRED_MS
        {
            return true;
        }
        let alt = if self.live_has_alt {
            self.live_alt
        } else if self.last_fix.valid {
            self.last_fix.altitude_m
        } else {
            0.0
        };
        let epoch = self.current_epoch();
        self.last_fix = LastFix {
            valid: true,
            latitude: self.live_lat,
            longitude: self.live_lon,
            altitude_m: alt,
            satellites: self.live_sats,
            timestamp: if epoch != 0 {
                epoch
            } else {
                self.last_fix.timestamp
            },
            acquired_at_ms: now_ms,
            fix_mode: mode,
        };
        true
    }

    /// Process one complete NMEA sentence (without trailing CR/LF).
    /// Returns `Some(GpsState)` when the published `GPS_STATE` should be updated.
    pub fn on_sentence(&mut self, line: &[u8], now_ms: u64) -> Option<GpsState> {
        self.on_sentence_with_live(line, now_ms).map(|(st, _)| st)
    }

    fn on_sentence_with_live(&mut self, line: &[u8], now_ms: u64) -> Option<(GpsState, bool)> {
        if line.is_empty() {
            return None;
        }
        if line.first() != Some(&b'$') || !checksum_ok(line) {
            self.nmea_bad = self.nmea_bad.saturating_add(1);
            return None;
        }
        let Ok(text) = core::str::from_utf8(line) else {
            self.nmea_bad = self.nmea_bad.saturating_add(1);
            return None;
        };
        self.nmea_ok = self.nmea_ok.saturating_add(1);
        self.last_nmea_ms = now_ms;
        self.nmea_seen = true;

        // Strip `*CS` before splitting fields so the last field never carries the checksum.
        let body = match text.find('*') {
            Some(i) => &text[..i],
            None => text,
        };
        let mut fields = [""; 20];
        let mut n = 0;
        for field in body.split(',') {
            if n < fields.len() {
                fields[n] = field;
                n += 1;
            }
        }
        if n == 0 {
            return None;
        }

        let tag = fields[0];
        let mut parsed_fix_sentence = false;

        if tag.ends_with("GSA") && n >= 3 {
            if let Some(&b) = fields[2].as_bytes().first() {
                if (b'1'..=b'3').contains(&b) {
                    self.gsa_fix_mode = b - b'0';
                    self.gsa_ms = now_ms;
                }
            }
            return None;
        } else if tag.ends_with("GGA") && n >= 10 {
            if let Some((h, m, s)) = parse_hhmmss(fields[1]) {
                self.live_hour = h;
                self.live_minute = m;
                self.live_second = s;
            }
            let fix_quality: u8 = fields[6].parse().unwrap_or(0);
            let satellites: u8 = fields[7].parse().unwrap_or(0);
            let hdop: f32 = fields[8].parse().unwrap_or(0.0);

            self.live_valid = fix_quality > 0;
            self.live_sats = satellites;
            self.live_hdop = hdop;
            if let Ok(alt) = fields[9].parse::<f32>() {
                self.live_alt = alt;
                self.live_has_alt = true;
            }
            if self.live_valid {
                if let (Some(lat), Some(lon)) = (
                    parse_coordinate(fields[2], fields[3]),
                    parse_coordinate(fields[4], fields[5]),
                ) {
                    self.live_lat = lat;
                    self.live_lon = lon;
                }
            }
            parsed_fix_sentence = true;
        } else if tag.ends_with("RMC") && n >= 10 {
            if let Some((h, m, s)) = parse_hhmmss(fields[1]) {
                self.live_hour = h;
                self.live_minute = m;
                self.live_second = s;
            }
            if let Some((y, mo, d)) = parse_ddmmyy(fields[9]) {
                self.live_year = y;
                self.live_month = mo;
                self.live_day = d;
            }
            let valid = fields[2].starts_with('A');
            self.live_valid = valid;
            self.live_speed_knots = fields[7].parse().unwrap_or(0.0);
            self.live_course_deg = fields[8].parse().unwrap_or(0.0);
            if valid {
                if let (Some(lat), Some(lon)) = (
                    parse_coordinate(fields[3], fields[4]),
                    parse_coordinate(fields[5], fields[6]),
                ) {
                    self.live_lat = lat;
                    self.live_lon = lon;
                }
            }
            parsed_fix_sentence = true;
        }

        if !parsed_fix_sentence {
            return None;
        }

        if self.live_valid && self.save_fix(now_ms) {
            if self.first_fix_in_window_ms == 0 {
                self.first_fix_in_window_ms = now_ms.max(1);
                let ttff = now_ms
                    .saturating_sub(self.acquisition_started_ms)
                    .min(u32::MAX as u64) as u32;
                self.fix_stats.last_ttff_ms = ttff;
                if ttff > self.fix_stats.max_ttff_ms {
                    self.fix_stats.max_ttff_ms = ttff;
                }
                self.fix_stats.consecutive_fixes =
                    self.fix_stats.consecutive_fixes.saturating_add(1);
                self.fix_stats.consecutive_misses = 0;
            }
            let mode = self.current_fix_mode(now_ms);
            if mode == 0 || mode == 3 {
                self.good_fix_in_window = true;
            }
            let finish_periodic = self.acquiring_periodically
                && self.good_fix_in_window
                && self.time_sync_settled()
                && (self.live_sats >= MIN_SATS_FOR_FIX
                    || now_ms.saturating_sub(self.first_fix_in_window_ms) >= FIX_SETTLE_MS);
            let mut state = self.published_state(now_ms);
            if finish_periodic {
                self.finish_periodic_acquisition(now_ms);
                state.live = false;
            }
            return Some((state, true));
        }

        Some((
            self.published_state(now_ms),
            self.live_valid && !self.last_fix.valid,
        ))
    }

    fn published_state(&self, now_ms: u64) -> GpsState {
        let mut st = gps_state();
        st.fix = self.has_valid_fix();
        st.live = self.live_valid;
        st.hdop = self.live_hdop;
        st.speed_knots = self.live_speed_knots;
        st.course_deg = self.live_course_deg;
        if self.last_fix.valid {
            st.latitude = self.last_fix.latitude;
            st.longitude = self.last_fix.longitude;
            st.altitude_m = self.last_fix.altitude_m;
            st.satellites = self.last_fix.satellites;
            st.fix_mode = self.last_fix.fix_mode;
            st.fix_at_ms = self.last_fix.acquired_at_ms.max(1);
        } else {
            st.satellites = self.live_sats;
            if self.live_has_alt {
                st.altitude_m = self.live_alt;
            }
            if self.live_valid {
                st.latitude = self.live_lat;
                st.longitude = self.live_lon;
                st.fix_mode = self.current_fix_mode(now_ms);
                st.fix_at_ms = now_ms.max(1);
            } else {
                st.fix_mode = 0;
                st.fix_at_ms = 0;
            }
        }
        st.last_update_ms = now_ms;
        st
    }

    /// Periodic tick: enforces `gps once` settle/deadline, periodic wake/timeout,
    /// and 1 Hz NMEA RTC synchronization.
    ///
    /// Returns `Some(epoch)` when the device clock should be updated.
    pub fn tick(&mut self, now_ms: u64) -> Option<u32> {
        if self.once_deadline_ms != 0 {
            let settle_deadline = now_ms.saturating_add(FIX_SETTLE_MS);
            if self.good_fix_in_window && self.once_deadline_ms > settle_deadline {
                self.once_deadline_ms = settle_deadline;
            }
            if now_ms >= self.once_deadline_ms {
                if self.hw_active {
                    self.set_gps_on(false, now_ms);
                } else {
                    self.gps_on = false;
                    self.once_deadline_ms = 0;
                    self.acquiring_periodically = false;
                }
            }
        }

        if self.gps_on
            && self.period_secs > 0
            && !self.acquiring_periodically
            && self.hw_switch_enabled
            && now_ms >= self.next_acquisition_ms
        {
            self.start_periodic_acquisition(now_ms);
        }

        if self.acquiring_periodically {
            let limit_ms = if self.last_fix.valid {
                PERIODIC_ACQUISITION_TIMEOUT_MS
            } else {
                (self.first_fix_timeout_secs as u64).saturating_mul(1_000)
            };
            if limit_ms > 0 && now_ms.saturating_sub(self.acquisition_started_ms) >= limit_ms {
                self.finish_periodic_acquisition(now_ms);
            }
        }

        self.update_time(now_ms)
    }

    fn update_time(&mut self, now_ms: u64) -> Option<u32> {
        if !self.live_valid || !self.nmea_seen || now_ms.saturating_sub(self.last_nmea_ms) > 2_000 {
            self.time_valid = 0;
        }
        if now_ms < self.next_time_check_ms {
            return None;
        }
        self.next_time_check_ms = now_ms.saturating_add(1_000);

        if !self.time_sync_needed
            && now_ms.saturating_sub(self.last_time_sync_ms) > TIME_SYNC_INTERVAL_MS
        {
            self.time_sync_needed = true;
        }
        let mut synced_epoch = None;
        if self.time_sync_needed && self.time_valid > 2 {
            let epoch = self.current_epoch();
            if epoch != 0 {
                self.time_sync_needed = false;
                self.last_time_sync_ms = now_ms;
                synced_epoch = Some(epoch);
            }
        }
        if self.live_valid {
            self.time_valid = self.time_valid.saturating_add(1);
        }
        synced_epoch
    }

    /// Milliseconds until the next scheduled wake while hardware is off, or `None`
    /// if the task can sleep until signaled.
    pub fn next_wake_delay_ms(&self, now_ms: u64) -> Option<u64> {
        let mut delay: Option<u64> = None;
        if self.gps_on
            && self.period_secs > 0
            && !self.acquiring_periodically
            && self.hw_switch_enabled
        {
            delay = Some(self.next_acquisition_ms.saturating_sub(now_ms));
        }
        if self.once_deadline_ms != 0 {
            let d = self.once_deadline_ms.saturating_sub(now_ms);
            delay = Some(match delay {
                Some(cur) => cur.min(d),
                None => d,
            });
        }
        delay
    }

    pub fn format_status(&self, now_ms: u64, out: &mut impl Write) {
        if self.gps_on {
            let activity = if self.hw_active {
                "active"
            } else if self.has_hw_switch && !self.hw_switch_enabled {
                "off(hw)"
            } else if self.period_secs > 0 {
                "waiting"
            } else {
                "inactive"
            };
            let _ = write!(out, "> on, {}, ", activity);
            if self.has_valid_fix() {
                let sats = if self.last_fix.valid {
                    self.last_fix.satellites
                } else {
                    self.live_sats
                };
                let age_secs = if self.last_fix.valid {
                    (now_ms.saturating_sub(self.last_fix.acquired_at_ms) / 1_000) as u32
                } else {
                    0
                };
                let _ = write!(out, "{} sats ", sats);
                format_duration(age_secs, out);
                let _ = out.write_str(" ago, ");
            } else {
                let _ = out.write_str("no fix, ");
            }
        } else {
            let _ = out.write_str("> off, ");
        }
        if self.period_secs == 0 {
            let _ = out.write_str("continuous");
        } else {
            let _ = write!(out, "periodic ({}s)", self.period_secs);
        }
    }

    pub fn format_fix(&self, now_ms: u64, out: &mut impl Write) {
        let acq_secs = if self.hw_active {
            Some((now_ms.saturating_sub(self.acquisition_started_ms) / 1_000) as u32)
        } else {
            None
        };
        if !self.has_valid_fix() {
            let _ = out.write_str("> No fix");
            if let Some(secs) = acq_secs {
                let _ = out.write_str(", acq ");
                format_duration(secs, out);
            }
            return;
        }
        let (lat, lon, sats) = if self.last_fix.valid {
            (
                self.last_fix.latitude,
                self.last_fix.longitude,
                self.last_fix.satellites,
            )
        } else {
            (self.live_lat, self.live_lon, self.live_sats)
        };
        if self.live_valid {
            let _ = write!(out, "> Fix ({} sat): {:.6}, {:.6}", sats, lat, lon);
        } else {
            let age_secs = (now_ms.saturating_sub(self.last_fix.acquired_at_ms) / 1_000) as u32;
            let _ = out.write_str("> Fix ");
            format_duration(age_secs, out);
            let _ = write!(out, " ago ({} sat)", sats);
            if let Some(secs) = acq_secs {
                let _ = out.write_str(", acq ");
                format_duration(secs, out);
            }
            let _ = write!(out, ": {:.6}, {:.6}", lat, lon);
        }
    }

    pub fn format_fix_stats(&self, out: &mut impl Write) {
        let _ = out.write_str("> ttf:");
        if self.fix_stats.max_ttff_ms > 0 {
            format_duration((self.fix_stats.last_ttff_ms + 500) / 1_000, out);
            let _ = out.write_char('/');
            format_duration((self.fix_stats.max_ttff_ms + 500) / 1_000, out);
        } else {
            let _ = out.write_str("-/-");
        }
        let _ = write!(
            out,
            " ok:{} miss:{}",
            self.fix_stats.consecutive_fixes, self.fix_stats.consecutive_misses
        );
    }

    pub fn format_diag(&self, now_ms: u64, out: &mut impl Write) {
        let sats = if self.last_fix.valid {
            self.last_fix.satellites
        } else {
            self.live_sats
        };
        let _ = write!(
            out,
            "> req:{} en:{} ub:{} ua:",
            if self.gps_on { 1 } else { 0 },
            if self.hw_active { 1 } else { 0 },
            self.uart_bytes
        );
        format_age_ms(self.uart_seen, self.last_uart_ms, now_ms, out);
        let _ = write!(out, " ok:{} bad:{} na:", self.nmea_ok, self.nmea_bad);
        format_age_ms(self.nmea_seen, self.last_nmea_ms, now_ms, out);
        let _ = write!(
            out,
            " sat:{} fix:{} fa:",
            sats,
            if self.live_valid { 1 } else { 0 }
        );
        format_age_ms(self.last_fix.valid, self.last_fix.acquired_at_ms, now_ms, out);
        let _ = write!(
            out,
            " bc:{} sc:{} fm:{}",
            self.begin_calls,
            self.stop_calls,
            self.current_fix_mode(now_ms)
        );
    }
}

fn format_age_ms(seen: bool, ts: u64, now_ms: u64, out: &mut impl Write) {
    if seen {
        let _ = write!(out, "{}", now_ms.saturating_sub(ts));
    } else {
        let _ = out.write_str("never");
    }
}

static CONTROLLER: Mutex<CriticalSectionRawMutex, RefCell<GpsController>> =
    Mutex::new(RefCell::new(GpsController::new()));

/// Load persisted GPS settings at boot.
pub fn init_gps_config(enabled: bool, period_secs: u32, first_fix_timeout_secs: u32) {
    let now = now_ms();
    CONTROLLER.lock(|c| {
        let mut g = c.borrow_mut();
        g.set_first_fix_timeout(first_fix_timeout_secs);
        g.set_gps_period(period_secs, now);
        g.saved_gps_on = enabled;
        g.set_gps_on(enabled, now);
    });
    GPS_WAKE.signal(());
}

/// Runtime GPS on/off state (includes transient `gps once` and hardware-switch activations).
pub fn gps_enabled() -> bool {
    CONTROLLER.lock(|c| c.borrow().gps_on)
}

/// Persisted user GPS preference written to flash settings.
pub fn saved_gps_enabled() -> bool {
    CONTROLLER.lock(|c| c.borrow().saved_gps_on)
}

fn clear_live_gps_state(has_valid_fix: bool) {
    let mut st = gps_state();
    st.fix = has_valid_fix;
    st.live = false;
    if !has_valid_fix {
        st.satellites = 0;
        st.fix_mode = 0;
        st.fix_at_ms = 0;
    }
    update_gps_state(st);
}

pub fn set_gps_enabled(enabled: bool) {
    let now = now_ms();
    let has_valid_fix = CONTROLLER.lock(|c| {
        let mut g = c.borrow_mut();
        g.saved_gps_on = enabled;
        g.set_gps_on(enabled, now);
        g.has_valid_fix()
    });
    if !enabled {
        clear_live_gps_state(has_valid_fix);
    }
    GPS_WAKE.signal(());
}

/// Shut GNSS down for device power-off without overwriting the saved user preference.
pub fn power_off() {
    let now = now_ms();
    CONTROLLER.lock(|c| {
        GPS_POWER_OFF.store(true, Ordering::Release);
        c.borrow_mut().set_gps_on(false, now);
        GPS_POWERED_OFF.reset();
    });
    GPS_WAKE.signal(());
}

/// True once [`power_off`] has latched GNSS shutdown for device power-off.
pub fn is_powering_off() -> bool {
    GPS_POWER_OFF.load(Ordering::Acquire)
}

/// Signal that the board GNSS task has confirmed the hardware is powered off.
pub fn confirm_hw_off() {
    GPS_POWERED_OFF.signal(());
}

/// Wait until the board GNSS task confirms hardware power-off, or `timeout` elapses.
pub async fn wait_powered_off(timeout: embassy_time::Duration) -> bool {
    embassy_time::with_timeout(timeout, GPS_POWERED_OFF.wait())
        .await
        .is_ok()
}

pub fn gps_period_secs() -> u32 {
    CONTROLLER.lock(|c| c.borrow().period_secs)
}

pub fn set_gps_period_secs(secs: u32) {
    let now = now_ms();
    CONTROLLER.lock(|c| c.borrow_mut().set_gps_period(secs, now));
    GPS_WAKE.signal(());
}

pub fn gps_first_fix_timeout_secs() -> u32 {
    CONTROLLER.lock(|c| c.borrow().first_fix_timeout_secs)
}

pub fn set_gps_first_fix_timeout_secs(secs: u32) {
    CONTROLLER.lock(|c| c.borrow_mut().set_first_fix_timeout(secs));
}

pub fn start_once(sync: bool) -> Result<&'static str, &'static str> {
    let now = now_ms();
    let res = CONTROLLER.lock(|c| c.borrow_mut().start_once(sync, now));
    if res.is_ok() {
        GPS_WAKE.signal(());
    }
    res
}

pub fn request_time_sync() {
    CONTROLLER.lock(|c| c.borrow_mut().sync_time());
}

pub fn configure_hw_switch(has_switch: bool) {
    CONTROLLER.lock(|c| c.borrow_mut().configure_hw_switch(has_switch));
}

pub fn poll_hw_switch(pin_high: bool, now_ms: u64) -> bool {
    let turned_on = CONTROLLER.lock(|c| c.borrow_mut().poll_hw_switch(pin_high, now_ms));
    if turned_on {
        GPS_WAKE.signal(());
    }
    turned_on
}

pub fn want_hw_on() -> bool {
    if is_powering_off() {
        return false;
    }
    CONTROLLER.lock(|c| c.borrow().want_hw_on())
}

pub fn on_hw_state(active: bool) {
    let has_valid_fix = CONTROLLER.lock(|c| {
        let mut g = c.borrow_mut();
        g.on_hw_state(active);
        g.has_valid_fix()
    });
    if !active {
        clear_live_gps_state(has_valid_fix);
    }
}

pub fn on_uart_bytes(count: u32, now_ms: u64) {
    if count > 0 {
        GPS_BYTES.fetch_add(count, Ordering::Relaxed);
        CONTROLLER.lock(|c| c.borrow_mut().on_uart_bytes(count, now_ms));
    }
}

fn publish_sentence_result(st: GpsState, live_fix: bool) {
    update_gps_state(st);
    if live_fix
        && st.fix
        && st.latitude.is_finite()
        && st.longitude.is_finite()
        && (st.latitude != 0.0 || st.longitude != 0.0)
    {
        crate::state::set_advert_lat_lon_e6(
            crate::state::deg_to_e6(st.latitude),
            crate::state::deg_to_e6(st.longitude),
        );
    }
}

/// Process one complete NMEA sentence with an explicit timestamp.
pub fn on_sentence(line: &[u8], now_ms: u64) {
    GPS_SENTENCES.fetch_add(1, Ordering::Relaxed);
    let updated = CONTROLLER.lock(|c| c.borrow_mut().on_sentence_with_live(line, now_ms));
    if let Some((st, live_fix)) = updated {
        publish_sentence_result(st, live_fix);
    }
}

/// Parse one NMEA sentence and update the shared GPS state.
pub fn parse_line(line: &[u8]) {
    let now = now_ms();
    let updated = CONTROLLER.lock(|c| c.borrow_mut().on_sentence_with_live(line, now));
    if let Some((st, live_fix)) = updated {
        publish_sentence_result(st, live_fix);
    }
}

/// Advance acquisition timers and 1 Hz NMEA clock sync.
pub fn tick(now_ms: u64) {
    let synced_epoch = CONTROLLER.lock(|c| c.borrow_mut().tick(now_ms));
    if let Some(epoch) = synced_epoch {
        crate::state::set_device_time(epoch);
    }
}

pub fn next_wake_delay_ms(now_ms: u64) -> Option<u64> {
    CONTROLLER.lock(|c| c.borrow().next_wake_delay_ms(now_ms))
}

pub fn format_status(out: &mut impl Write) {
    let now = now_ms();
    CONTROLLER.lock(|c| c.borrow().format_status(now, out));
}

pub fn format_fix(out: &mut impl Write) {
    let now = now_ms();
    CONTROLLER.lock(|c| c.borrow().format_fix(now, out));
}

pub fn format_fix_stats(out: &mut impl Write) {
    CONTROLLER.lock(|c| c.borrow().format_fix_stats(out));
}

pub fn format_diag(out: &mut impl Write) {
    let now = now_ms();
    CONTROLLER.lock(|c| c.borrow().format_diag(now, out));
}

/// Reset global controller state (tests only).
#[cfg(test)]
pub(crate) fn reset_for_test() {
    CONTROLLER.lock(|c| {
        GPS_POWER_OFF.store(false, Ordering::Release);
        *c.borrow_mut() = GpsController::new();
        GPS_POWERED_OFF.reset();
    });
    crate::state::clear_gps_state();
    crate::state::set_advert_lat_lon_e6(0, 0);
}

/// Format a duration in seconds as a single rounded-down unit (`45s`, `12m`, `3h`).
pub fn format_duration(secs: u32, out: &mut impl Write) {
    if secs < 60 {
        let _ = write!(out, "{}s", secs);
    } else if secs < 3_600 {
        let _ = write!(out, "{}m", secs / 60);
    } else {
        let _ = write!(out, "{}h", secs / 3_600);
    }
}

/// Short human-readable GPS fix status label for on-device Position screens.
///
/// Uses `"ACQ"` when `compact` is true (narrow OLEDs) and `"ACQUIRING"` otherwise.
pub fn fix_status_label(gps: &GpsState, gps_on: bool, compact: bool) -> &'static str {
    if !gps.fix {
        if gps_on {
            if compact { "ACQ" } else { "ACQUIRING" }
        } else {
            "OFF"
        }
    } else if !gps.live || !gps_on {
        "CACHED"
    } else {
        match gps.fix_mode {
            3 => "3D FIX",
            2 => "2D FIX",
            _ => "FIX",
        }
    }
}

/// Parse `"<n>[s|m|h|d]"` (seconds by default) into seconds.
pub fn parse_duration(text: &str) -> Option<u32> {
    let s = text.trim();
    if s.is_empty() {
        return None;
    }
    let last = *s.as_bytes().last()?;
    let (num_str, mult): (&str, u32) = match last {
        b's' => (&s[..s.len() - 1], 1),
        b'm' => (&s[..s.len() - 1], 60),
        b'h' => (&s[..s.len() - 1], 3_600),
        b'd' => (&s[..s.len() - 1], 86_400),
        _ => (s, 1),
    };
    if num_str.is_empty() || !num_str.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let val: u32 = num_str.parse().ok()?;
    val.checked_mul(mult)
}

/// Convert validated UTC calendar fields into Unix epoch seconds,
/// returning `0` when any field is out of range.
pub fn epoch_from_fields(
    year: u16,
    month: u8,
    day: u8,
    hour: u8,
    minute: u8,
    second: u8,
) -> u32 {
    if !(2020..=2099).contains(&year)
        || !(1..=12).contains(&month)
        || hour > 23
        || minute > 59
        || second > 60
    {
        return 0;
    }
    const MDAYS: [u8; 12] = [31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];
    const CUM_DAYS: [u32; 12] = [0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334];
    let is_leap = year % 4 == 0;
    let max_day = if month == 2 && is_leap {
        29
    } else {
        MDAYS[(month - 1) as usize]
    };
    if day < 1 || day > max_day {
        return 0;
    }

    let y = (year - 1970) as u32;
    let leap_days = (year as u32 - 1969) / 4;
    let mut days = y * 365 + leap_days + CUM_DAYS[(month - 1) as usize] + (day as u32 - 1);
    if month > 2 && is_leap {
        days += 1;
    }
    days * 86_400 + (hour as u32) * 3_600 + (minute as u32) * 60 + (second as u32)
}

fn parse_two_digits(bytes: &[u8]) -> Option<u8> {
    if bytes.len() < 2 || !bytes[0].is_ascii_digit() || !bytes[1].is_ascii_digit() {
        return None;
    }
    Some((bytes[0] - b'0') * 10 + (bytes[1] - b'0'))
}

fn parse_hhmmss(field: &str) -> Option<(u8, u8, u8)> {
    let b = field.as_bytes();
    if b.len() < 6 {
        return None;
    }
    Some((
        parse_two_digits(&b[0..2])?,
        parse_two_digits(&b[2..4])?,
        parse_two_digits(&b[4..6])?,
    ))
}

fn parse_ddmmyy(field: &str) -> Option<(u16, u8, u8)> {
    let b = field.as_bytes();
    if b.len() != 6 {
        return None;
    }
    let day = parse_two_digits(&b[0..2])?;
    let month = parse_two_digits(&b[2..4])?;
    let yy = parse_two_digits(&b[4..6])? as u16;
    Some((2000 + yy, month, day))
}

fn checksum_ok(line: &[u8]) -> bool {
    let Some(star) = line.iter().position(|&b| b == b'*') else {
        return false;
    };
    if star + 3 > line.len() {
        return false;
    }
    let mut sum = 0u8;
    for &b in &line[1..star] {
        sum ^= b;
    }
    let Some(hi) = hex(line[star + 1]) else {
        return false;
    };
    let Some(lo) = hex(line[star + 2]) else {
        return false;
    };
    sum == (hi << 4) | lo
}

fn hex(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}

/// Parse `ddmm.mmmm` / `dddmm.mmmm` plus the N/S/E/W hemisphere.
fn parse_coordinate(value: &str, hemisphere: &str) -> Option<f32> {
    if value.is_empty() || hemisphere.is_empty() {
        return None;
    }
    let dot = value.find('.')?;
    if dot < 3 {
        return None;
    }
    let deg_len = dot - 2;
    let degrees: f32 = value[..deg_len].parse().ok()?;
    let minutes: f32 = value[deg_len..].parse().ok()?;
    if !(0.0..60.0).contains(&minutes) {
        return None;
    }
    let mut coord = degrees + minutes / 60.0;
    match hemisphere.as_bytes().first()? {
        b'S' | b'W' => coord = -coord,
        b'N' | b'E' => {}
        _ => return None,
    }
    Some(coord)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::TEST_LOCK;

    fn nmea(body: &str) -> std::string::String {
        let mut sum = 0u8;
        for b in body.bytes() {
            sum ^= b;
        }
        std::format!("${body}*{sum:02X}")
    }

    #[test]
    fn parses_fix_from_gga() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        reset_for_test();
        parse_line(b"$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47");
        let state = gps_state();
        assert!(state.fix);
        assert_eq!(state.satellites, 8);
        assert!((state.latitude - 48.1173).abs() < 0.0001);
        assert!((state.longitude - 11.516_667).abs() < 0.0001);
        assert!((state.altitude_m - 545.4).abs() < 0.1);
        assert!((state.hdop - 0.9).abs() < 0.01);
    }

    #[test]
    fn parses_no_fix_gga() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        reset_for_test();
        parse_line(b"$GPGGA,123519,,,,,0,00,25.5,,M,,M,,*6A");
        let state = gps_state();
        assert!(!state.fix);
        assert_eq!(state.satellites, 0);
    }

    #[test]
    fn parses_rmc_speed_and_position() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        reset_for_test();
        parse_line(b"$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A");
        let state = gps_state();
        assert!(state.fix);
        assert!((state.latitude - 48.1173).abs() < 0.0001);
        assert!((state.longitude - 11.516_667).abs() < 0.0001);
        assert!((state.speed_knots - 22.4).abs() < 0.1);
        assert!((state.course_deg - 84.4).abs() < 0.1);
    }

    #[test]
    fn rejects_bad_checksum() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        reset_for_test();
        parse_line(b"$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*00");
        assert!(!gps_state().fix);
        assert_eq!(gps_state().last_update_ms, 0);
    }

    #[test]
    fn epoch_from_fields_validates_calendar_and_bounds() {
        assert_eq!(epoch_from_fields(2020, 1, 1, 0, 0, 0), 1_577_836_800);
        assert_eq!(epoch_from_fields(2024, 2, 29, 0, 0, 0), 1_709_164_800);
        assert_eq!(epoch_from_fields(2024, 3, 1, 0, 0, 0), 1_709_251_200);
        assert_eq!(epoch_from_fields(2026, 12, 3, 12, 30, 45), 1_796_301_045);
        // Leap second allowed (`second == 60`)
        assert_eq!(epoch_from_fields(2024, 12, 31, 23, 59, 60), 1_735_689_600);
        // Out-of-range dates/times rejected
        assert_eq!(epoch_from_fields(2019, 12, 31, 23, 59, 59), 0);
        assert_eq!(epoch_from_fields(2100, 1, 1, 0, 0, 0), 0);
        assert_eq!(epoch_from_fields(2025, 2, 29, 0, 0, 0), 0); // non-leap year
        assert_eq!(epoch_from_fields(2025, 4, 31, 0, 0, 0), 0);
        assert_eq!(epoch_from_fields(2025, 0, 10, 0, 0, 0), 0);
        assert_eq!(epoch_from_fields(2025, 13, 10, 0, 0, 0), 0);
        assert_eq!(epoch_from_fields(2025, 5, 0, 0, 0, 0), 0);
        assert_eq!(epoch_from_fields(2025, 5, 1, 24, 0, 0), 0);
        assert_eq!(epoch_from_fields(2025, 5, 1, 0, 60, 0), 0);
        assert_eq!(epoch_from_fields(2025, 5, 1, 0, 0, 61), 0);
    }

    #[test]
    fn parse_and_format_duration() {
        assert_eq!(parse_duration("0"), Some(0));
        assert_eq!(parse_duration("45"), Some(45));
        assert_eq!(parse_duration("45s"), Some(45));
        assert_eq!(parse_duration("5m"), Some(300));
        assert_eq!(parse_duration("2h"), Some(7_200));
        assert_eq!(parse_duration("1d"), Some(86_400));
        assert_eq!(parse_duration(""), None);
        assert_eq!(parse_duration("m"), None);
        assert_eq!(parse_duration("-5s"), None);
        assert_eq!(parse_duration("10x"), None);
        assert_eq!(parse_duration("999999999d"), None);

        let fmt = |secs| {
            let mut s = heapless::String::<16>::new();
            format_duration(secs, &mut s);
            s
        };
        assert_eq!(fmt(0).as_str(), "0s");
        assert_eq!(fmt(59).as_str(), "59s");
        assert_eq!(fmt(60).as_str(), "1m");
        assert_eq!(fmt(3_599).as_str(), "59m");
        assert_eq!(fmt(3_600).as_str(), "1h");
        assert_eq!(fmt(7_300).as_str(), "2h");
    }

    #[test]
    fn gsa_prefers_recent_3d_fix_over_2d() {
        let mut g = GpsController::new();
        g.set_gps_on(true, 1_000);
        g.on_hw_state(true);

        // 3D fix at t=2s
        g.on_sentence(nmea("GNGSA,A,3,01,02,03,04,05,,,,,,,,1.5,1.0,1.1").as_bytes(), 2_000);
        assert_eq!(g.current_fix_mode(2_500), 3);
        g.on_sentence(
            nmea("GNGGA,120002,4807.038,N,01131.000,E,1,08,0.9,500.0,M,0.0,M,,").as_bytes(),
            2_000,
        );
        assert!(g.last_fix.valid);
        assert_eq!(g.last_fix.fix_mode, 3);
        assert!((g.last_fix.latitude - 48.1173).abs() < 0.001);

        // 2D fix 10s later (< 5 min): keep the 3D fix coordinates
        g.on_sentence(nmea("GNGSA,A,2,01,02,03,,,,,,,,,,2.5,2.0,1.5").as_bytes(), 12_000);
        assert_eq!(g.current_fix_mode(12_000), 2);
        g.on_sentence(
            nmea("GNGGA,120012,4900.000,N,01200.000,E,1,03,2.0,100.0,M,0.0,M,,").as_bytes(),
            12_000,
        );
        assert_eq!(g.last_fix.fix_mode, 3);
        assert!((g.last_fix.latitude - 48.1173).abs() < 0.001);

        // 2D fix after 3D preference expires (> 5 min): now accepted
        let later = 2_000 + FIX_3D_PREFERRED_MS + 1_000;
        g.on_sentence(nmea("GNGSA,A,2,01,02,03,,,,,,,,,,2.5,2.0,1.5").as_bytes(), later);
        g.on_sentence(
            nmea("GNGGA,120503,4900.000,N,01200.000,E,1,03,2.0,100.0,M,0.0,M,,").as_bytes(),
            later,
        );
        assert_eq!(g.last_fix.fix_mode, 2);
        assert!((g.last_fix.latitude - 49.0).abs() < 0.001);
    }

    #[test]
    fn periodic_acquisition_syncs_time_sleeps_and_tracks_ttff_and_misses() {
        let mut g = GpsController::new();
        g.set_first_fix_timeout(60);
        g.set_gps_period(300, 1_000);
        g.set_gps_on(true, 1_000);
        assert!(g.want_hw_on());
        g.on_hw_state(true);

        // First window times out after 60s with no fix -> miss counted, goes to sleep
        g.tick(61_000);
        assert!(!g.want_hw_on());
        assert_eq!(g.fix_stats.consecutive_misses, 1);
        assert_eq!(g.fix_stats.consecutive_fixes, 0);
        g.on_hw_state(false);

        // Wakes after 300s period
        let wake_t = 61_000 + 300_000;
        g.tick(wake_t);
        assert!(g.want_hw_on());
        g.on_hw_state(true);

        // Valid RMC + GGA with 7 sats arrives 5s into window; time sync needs 3 ticks
        let fix_t = wake_t + 5_000;
        let rmc = nmea("GNRMC,123045,A,4807.038,N,01131.000,E,0.0,0.0,031226,,,A");
        let gga = nmea("GNGGA,123045,4807.038,N,01131.000,E,1,07,0.9,500.0,M,0.0,M,,");
        g.on_sentence(rmc.as_bytes(), fix_t);
        g.on_sentence(gga.as_bytes(), fix_t);
        // Still waiting for time sync to settle before sleeping!
        assert!(g.want_hw_on());
        assert_eq!(g.fix_stats.last_ttff_ms, 5_000);
        assert_eq!(g.fix_stats.consecutive_fixes, 1);
        assert_eq!(g.fix_stats.consecutive_misses, 0);

        let mut synced = None;
        for step in 1..=5u64 {
            let t = fix_t + step * 1_000;
            g.on_sentence(gga.as_bytes(), t);
            if let Some(ep) = g.tick(t) {
                synced = Some(ep);
            }
        }
        assert_eq!(synced, Some(epoch_from_fields(2026, 12, 3, 12, 30, 45)));
        // Next sentence after time sync settled lets periodic mode sleep
        g.on_sentence(gga.as_bytes(), fix_t + 6_000);
        assert!(!g.want_hw_on());
    }

    #[test]
    fn gps_once_shortens_deadline_on_fix_and_turns_off() {
        let mut g = GpsController::new();
        assert_eq!(g.start_once(false, 10_000), Ok("OK - turning on and acquiring"));
        assert!(g.gps_on);
        assert!(g.want_hw_on());
        g.on_hw_state(true);

        // Fix arrives at t=20s -> deadline shortens to t=30s (settle before sleep)
        g.on_sentence(
            nmea("GNGGA,120020,4807.038,N,01131.000,E,1,06,1.0,400.0,M,0.0,M,,").as_bytes(),
            20_000,
        );
        g.tick(20_000);
        assert!(g.gps_on);
        assert_eq!(g.once_deadline_ms, 30_000);

        g.tick(29_000);
        assert!(g.gps_on);
        g.tick(30_000);
        assert!(!g.gps_on);
        assert!(!g.want_hw_on());
    }

    #[test]
    fn thinknode_hw_switch_controls_power_and_auto_enables_on_rising_edge() {
        let mut g = GpsController::new();
        g.configure_hw_switch(true);

        // Initial poll at boot with switch OFF: does not turn GPS on
        assert!(!g.poll_hw_switch(false, 1_000));
        assert!(!g.gps_on);
        assert_eq!(g.start_once(false, 1_000), Err("Error, gps hw switch off"));

        // Logical GPS on while switch is OFF -> hardware stays off and status reports off(hw)
        g.set_gps_on(true, 2_000);
        assert!(!g.want_hw_on());
        let mut status = heapless::String::<128>::new();
        g.format_status(2_000, &mut status);
        assert_eq!(status.as_str(), "> on, off(hw), no fix, continuous");

        // Switch flipped LOW -> HIGH: enables GPS and allows hardware power on
        g.set_gps_on(false, 3_000);
        assert!(g.poll_hw_switch(true, 4_000));
        assert!(g.gps_on);
        assert!(g.want_hw_on());
    }

    #[test]
    fn cached_fix_persists_across_sleep_once_and_off() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        reset_for_test();

        // Without any prior fix, sleeping/disabling keeps fix == false.
        on_hw_state(false);
        set_gps_enabled(false);
        assert!(!gps_state().fix);

        // Acquire a valid fix in periodic mode, let time sync settle, then sleep.
        set_gps_period_secs(300);
        set_gps_enabled(true);
        on_hw_state(true);
        let rmc = nmea("GNRMC,123045,A,4807.038,N,01131.000,E,0.0,0.0,031226,,,A");
        let gga = nmea("GNGGA,123045,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,");
        on_sentence(rmc.as_bytes(), 10_000);
        on_sentence(gga.as_bytes(), 10_000);
        for step in 1..=5u64 {
            let t = 10_000 + step * 1_000;
            on_sentence(gga.as_bytes(), t);
            tick(t);
        }
        on_sentence(gga.as_bytes(), 16_000);
        assert!(!want_hw_on());
        on_hw_state(false);

        let st = gps_state();
        assert!(st.fix);
        assert_eq!(st.satellites, 8);
        assert!((st.latitude - 48.1173).abs() < 0.0001);
        assert!((st.longitude - 11.516_667).abs() < 0.0001);
        assert!((st.altitude_m - 545.4).abs() < 0.1);

        // Disabling GPS (`gps off`) preserves the cached fix and altitude.
        set_gps_enabled(false);
        on_hw_state(false);
        let st = gps_state();
        assert!(st.fix);
        assert_eq!(st.satellites, 8);
        assert!((st.altitude_m - 545.4).abs() < 0.1);

        // A transient no-fix sentence after re-enabling keeps the cached fix.
        set_gps_enabled(true);
        on_hw_state(true);
        on_sentence(
            nmea("GNGGA,123500,,,,,0,00,25.5,,M,,M,,").as_bytes(),
            20_000,
        );
        let st = gps_state();
        assert!(st.fix);
        assert_eq!(st.satellites, 8);
        assert!((st.latitude - 48.1173).abs() < 0.0001);
        assert!((st.altitude_m - 545.4).abs() < 0.1);
    }

    #[test]
    fn repeated_set_gps_on_preserves_active_acquisition_and_promotes_once() {
        let mut g = GpsController::new();
        // Turning off when already off is a no-op.
        g.set_gps_on(false, 500);
        assert_eq!(g.stop_calls, 0);

        g.set_gps_period(300, 1_000);
        g.set_gps_on(true, 1_000);
        g.on_hw_state(true);

        // Acquire a live fix and advance time-sync validation partway.
        let rmc = nmea("GNRMC,123045,A,4807.038,N,01131.000,E,0.0,0.0,031226,,,A");
        let gga = nmea("GNGGA,123045,4807.038,N,01131.000,E,1,07,0.9,500.0,M,0.0,M,,");
        g.on_sentence(rmc.as_bytes(), 5_000);
        g.on_sentence(gga.as_bytes(), 5_000);
        g.tick(6_000);
        g.on_sentence(gga.as_bytes(), 6_500);
        g.tick(7_000);
        assert!(g.live_valid);
        assert!(g.time_valid >= 2);
        let started = g.acquisition_started_ms;
        let begins = g.begin_calls;

        // Re-sending `gps on` / `gps:1` while already on must not clear live fix or restart window.
        g.set_gps_on(true, 7_500);
        assert!(g.live_valid);
        assert!(g.time_valid >= 2);
        assert_eq!(g.acquisition_started_ms, started);
        assert_eq!(g.begin_calls, begins);

        // Two more 1 Hz ticks complete RTC sync (time_valid 2 -> 3 -> sync), proving it was not reset to 0.
        g.on_sentence(gga.as_bytes(), 7_800);
        assert_eq!(g.tick(8_000), None);
        assert_eq!(g.time_valid, 3);
        g.on_sentence(gga.as_bytes(), 8_800);
        assert!(g.tick(9_000).is_some());

        // `gps on` during an active `gps once` clears the auto-off deadline without restarting.
        g.set_gps_on(false, 9_500);
        assert_eq!(g.stop_calls, 1);
        g.on_hw_state(false);
        assert_eq!(g.start_once(false, 10_000), Ok("OK - turning on and acquiring"));
        assert_ne!(g.once_deadline_ms, 0);
        g.set_gps_on(true, 12_000);
        assert_eq!(g.once_deadline_ms, 0);
        assert!(g.gps_on);
        assert_eq!(g.acquisition_started_ms, 10_000);
    }

    #[test]
    fn hw_switch_and_period_change_reset_acquisition_when_already_on() {
        // 1. Hardware switch OFF -> ON while gps_on is already true (periodic mode).
        let mut g = GpsController::new();
        g.configure_hw_switch(true);
        g.set_first_fix_timeout(60);
        g.set_gps_period(300, 1_000);
        g.poll_hw_switch(true, 1_000);
        g.set_gps_on(true, 1_000);
        g.on_hw_state(true);

        // Switch turned OFF; periodic window expires and sleeps.
        assert!(!g.poll_hw_switch(false, 2_000));
        g.on_hw_state(false);
        g.tick(61_000);
        assert!(!g.want_hw_on());

        // Sliding switch back ON must wake periodic mode immediately instead of waiting 300s.
        assert!(g.poll_hw_switch(true, 70_000));
        assert!(g.want_hw_on());
        assert_eq!(g.acquisition_started_ms, 70_000);

        // 2. Hardware switch OFF -> ON while gps_on is already true (continuous mode).
        let mut c = GpsController::new();
        c.configure_hw_switch(true);
        c.poll_hw_switch(true, 1_000);
        c.set_gps_on(true, 1_000);
        c.on_hw_state(true);
        c.on_sentence(
            nmea("GNGGA,120005,4807.038,N,01131.000,E,1,07,0.9,500.0,M,0.0,M,,").as_bytes(),
            5_000,
        );
        assert_eq!(c.first_fix_in_window_ms, 5_000);
        c.poll_hw_switch(false, 10_000);
        c.on_hw_state(false);
        assert!(c.poll_hw_switch(true, 100_000));
        assert!(c.want_hw_on());
        assert_eq!(c.acquisition_started_ms, 100_000);
        assert_eq!(c.first_fix_in_window_ms, 0);
        assert!(!c.good_fix_in_window);

        // 3. `gps period 0` from periodic sleep resets stale acquisition window; `gps period <dur>` starts immediately.
        let mut p = GpsController::new();
        p.set_first_fix_timeout(60);
        p.set_gps_period(300, 1_000);
        p.set_gps_on(true, 1_000);
        p.on_hw_state(true);
        p.tick(61_000);
        p.on_hw_state(false);
        assert!(!p.want_hw_on());

        p.set_gps_period(0, 120_000);
        assert!(p.want_hw_on());
        assert_eq!(p.acquisition_started_ms, 120_000);
        assert_eq!(p.first_fix_in_window_ms, 0);

        p.set_gps_period(300, 130_000);
        assert!(p.want_hw_on());
        assert_eq!(p.acquisition_started_ms, 130_000);
    }

    #[test]
    fn periodic_fix_completion_updates_shared_node_position() {
        let _guard = crate::state::TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        reset_for_test();
        CONTROLLER.lock(|c| c.borrow_mut().time_sync_needed = false);
        set_gps_period_secs(300);
        set_gps_enabled(true);
        on_hw_state(true);
        crate::state::set_advert_lat_lon_e6(37_774_900, -122_419_400);

        // Complete a periodic acquisition on a single coherent GGA sentence (triggers
        // finish_periodic_acquisition, which clears live_valid before returning).
        let gga = nmea("GNGGA,120005,4807.038,N,01131.000,E,1,08,0.9,500.0,M,0.0,M,,");
        on_sentence(gga.as_bytes(), 5_000);

        assert!(!want_hw_on(), "periodic acquisition must have completed");
        assert!(
            !gps_state().live,
            "completed periodic fix must report live=false (CACHED)"
        );
        let (lat_e6, lon_e6) = crate::state::advert_lat_lon_e6();
        assert!((lat_e6 - 48_117_300).abs() <= 5, "got lat_e6={lat_e6}");
        assert!((lon_e6 - 11_516_667).abs() <= 5, "got lon_e6={lon_e6}");

        // While sleeping (live_sats cleared, last_fix cached), user sets manual coords.
        // On wake, RMC arrives before GGA (live_valid=true, live_sats=0 -> save_fix=false):
        // must NOT overwrite manual coords with stale last_fix.
        on_hw_state(false);
        crate::state::set_advert_lat_lon_e6(37_774_900, -122_419_400);
        on_hw_state(true);
        let rmc = nmea("GNRMC,120500,A,4900.000,N,01200.000,E,0.0,0.0,230394,,,A");
        on_sentence(rmc.as_bytes(), 305_000);
        assert_eq!(crate::state::advert_lat_lon_e6(), (37_774_900, -122_419_400));

        // Once GGA arrives with satellites, the new coherent fix updates shared position.
        let gga2 = nmea("GNGGA,120501,4900.000,N,01200.000,E,1,08,0.9,500.0,M,0.0,M,,");
        on_sentence(gga2.as_bytes(), 306_000);
        let (lat2, lon2) = crate::state::advert_lat_lon_e6();
        assert!((lat2 - 49_000_000).abs() <= 5, "got lat2={lat2}");
        assert!((lon2 - 12_000_000).abs() <= 5, "got lon2={lon2}");

        reset_for_test();
    }

    #[test]
    fn fix_status_label_and_gps_state_fields_track_live_mode_and_cached_state() {
        let _guard = crate::state::TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        reset_for_test();

        let empty = gps_state();
        assert_eq!(fix_status_label(&empty, false, false), "OFF");
        assert_eq!(fix_status_label(&empty, false, true), "OFF");
        assert_eq!(fix_status_label(&empty, true, false), "ACQUIRING");
        assert_eq!(fix_status_label(&empty, true, true), "ACQ");

        // Live fix without GSA mode reports generic "FIX".
        set_gps_enabled(true);
        on_hw_state(true);
        let gga = nmea("GNGGA,120005,4807.038,N,01131.000,E,1,08,0.9,500.0,M,0.0,M,,");
        on_sentence(gga.as_bytes(), 5_000);
        let st = gps_state();
        assert!(st.fix && st.live);
        assert_eq!(st.fix_mode, 0);
        assert_eq!(st.fix_at_ms, 5_000);
        assert_eq!(fix_status_label(&st, true, false), "FIX");

        // 3D GSA + GGA reports "3D FIX".
        let gsa3 = nmea("GNGSA,A,3,01,02,03,04,05,,,,,,,,1.5,1.0,1.1");
        on_sentence(gsa3.as_bytes(), 6_000);
        on_sentence(gga.as_bytes(), 6_000);
        let st3 = gps_state();
        assert_eq!(st3.fix_mode, 3);
        assert_eq!(fix_status_label(&st3, true, false), "3D FIX");

        // Turning GPS off preserves cached fix with live=false ("CACHED").
        set_gps_enabled(false);
        let cached = gps_state();
        assert!(cached.fix && !cached.live);
        assert_eq!(cached.fix_at_ms, 6_000);
        assert_eq!(fix_status_label(&cached, false, false), "CACHED");

        // 2D fix label check.
        let mut st2 = st3;
        st2.fix_mode = 2;
        assert_eq!(fix_status_label(&st2, true, true), "2D FIX");

        // Turning GPS off after a no-fix sentence with satellites must clear stale satellites.
        reset_for_test();
        set_gps_enabled(true);
        on_hw_state(true);
        let no_fix = nmea("GNGGA,120005,,,,,0,04,9.9,0.0,M,0.0,M,,");
        on_sentence(no_fix.as_bytes(), 2_000);
        assert!(!gps_state().fix);
        assert_eq!(gps_state().satellites, 4);
        set_gps_enabled(false);
        assert_eq!(gps_state().satellites, 0);
        assert_eq!(fix_status_label(&gps_state(), false, false), "OFF");

        reset_for_test();
    }
}
