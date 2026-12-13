//! Shared application state.
//!
//! Still global for now; the runtime will later own a single `State` value and
//! pass it explicitly. Keeping the types and statics here removes the
//! board/application coupling without changing behavior.

use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU8, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex;
use heapless::Vec;

use crate::types::{
    AutoAddSettings, ChannelData, DiscoveredContact, InboxItem, RadioSettings, RadioTelemetry,
    MAX_CHANNELS, MAX_CONTACTS, MAX_MESSAGES,
};

type SharedRawMutex = CriticalSectionRawMutex;

/// Maximum allowed SNR-scored flood RX delay base (`set rxdelay`, tuning params).
pub const RX_DELAY_BASE_MAX: f32 = 20.0;
/// Maximum allowed TX delay multiplier (`set txdelay` and `set direct.txdelay`).
pub const TX_DELAY_FACTOR_MAX: f32 = 2.0;
/// Default flood TX delay factor (`0.5` = 1x base slot width).
pub const DEFAULT_TX_DELAY_FACTOR: f32 = 0.5;
/// Default direct-hop forwarding delay factor.
pub const DEFAULT_DIRECT_TX_DELAY_FACTOR: f32 = 0.2;

pub static RADIO_SETTINGS: Mutex<SharedRawMutex, RefCell<RadioSettings>> =
    Mutex::new(RefCell::new(RadioSettings {
        frequency_hz: 910_525_000,
        tx_power_dbm: 22,
        sf: 7,
        bw_khz: 62,
        cr: 5,
        is_repeater: false,
        client_repeat: false,
        offgrid_home_freq: 0,
        path_hash_mode: 0,
        rx_duty_cycle: false,
        airtime_factor_tenths: 90,
        rx_boosted_gain: true,
        cad_enabled: true,
        interference_threshold: 0,
        agc_reset_interval_4s: 0,
        rx_delay_base: 0.0,
        tx_delay_factor: DEFAULT_TX_DELAY_FACTOR,
        direct_tx_delay_factor: DEFAULT_DIRECT_TX_DELAY_FACTOR,
    }));

/// Frequencies where off-grid client repeat is permitted.
pub const OFFGRID_FREQ_RANGES: [(u32, u32); 3] = [
    (433_000, 433_000),
    (869_495, 869_495),
    (918_000, 918_000),
];

pub fn is_offgrid_freq_khz(khz: u32) -> bool {
    OFFGRID_FREQ_RANGES
        .iter()
        .any(|&(lo, hi)| khz >= lo && khz <= hi)
}

pub fn is_offgrid_freq_hz(hz: u32) -> bool {
    is_offgrid_freq_khz(hz / 1000)
}

/// Off-grid active: client repeat set AND on an allowed frequency.
pub fn offgrid_active() -> bool {
    RADIO_SETTINGS.lock(|r| {
        let s = r.borrow();
        s.client_repeat && is_offgrid_freq_hz(s.frequency_hz)
    })
}

/// Forwarding policy for the companion role.
///
/// MeshCore companions only forward in off-grid/client-repeat mode, and only
/// on the reserved off-grid frequencies. The dedicated repeater role sets its
/// own forwarding policy; the companion must not reuse `is_repeater`.
pub fn forwarding_enabled() -> bool {
    offgrid_active()
}

/// Nearest allowed off-grid frequency to `freq_hz`, or None above 960 MHz.
pub fn nearest_offgrid_freq_hz(freq_hz: u32) -> Option<u32> {
    let khz = freq_hz / 1000;
    if khz > 960_000 {
        return None;
    }
    let mut best = None;
    let mut best_dist = u32::MAX;
    for (lo, hi) in OFFGRID_FREQ_RANGES {
        let c = khz.clamp(lo, hi);
        let dist = c.abs_diff(khz);
        if dist < best_dist {
            best_dist = dist;
            best = Some(c * 1000);
        }
    }
    best
}

pub struct OffgridChange {
    pub changed: bool,
    pub freq_changed: bool,
    pub no_band: bool,
}

/// Toggle client-repeat/off-grid mode. Turning it on retunes to the nearest
/// allowed band and remembers the previous frequency; turning it off restores
/// that frequency.
pub fn offgrid_set(on: bool) -> OffgridChange {
    RADIO_SETTINGS.lock(|r| {
        let mut s = r.borrow_mut();
        if on {
            if s.client_repeat && is_offgrid_freq_hz(s.frequency_hz) {
                return OffgridChange { changed: false, freq_changed: false, no_band: false };
            }
            if is_offgrid_freq_hz(s.frequency_hz) {
                s.client_repeat = true;
                s.offgrid_home_freq = 0;
                return OffgridChange { changed: true, freq_changed: false, no_band: false };
            }
            if let Some(hz) = nearest_offgrid_freq_hz(s.frequency_hz) {
                s.offgrid_home_freq = s.frequency_hz;
                s.frequency_hz = hz;
                s.client_repeat = true;
                return OffgridChange { changed: true, freq_changed: true, no_band: false };
            }
            OffgridChange { changed: false, freq_changed: false, no_band: true }
        } else {
            let was_set = s.client_repeat;
            let home = if s.client_repeat && is_offgrid_freq_hz(s.frequency_hz) {
                s.offgrid_home_freq
            } else {
                0
            };
            s.client_repeat = false;
            s.offgrid_home_freq = 0;
            if home != 0 {
                s.frequency_hz = home;
                OffgridChange { changed: true, freq_changed: true, no_band: false }
            } else {
                OffgridChange { changed: was_set, freq_changed: false, no_band: false }
            }
        }
    })
}

pub static AUTOADD_SETTINGS: Mutex<SharedRawMutex, RefCell<AutoAddSettings>> =
    Mutex::new(RefCell::new(AutoAddSettings {
        manual_add_contacts: 0,
        config: 0x00,
        max_hops: 0,
    }));

/// Current local identity, shared by every companion transport.
pub static NODE_PUBLIC_KEY: Mutex<SharedRawMutex, RefCell<[u8; 32]>> =
    Mutex::new(RefCell::new([0u8; 32]));
pub static NODE_PRIVATE_KEY: Mutex<SharedRawMutex, RefCell<[u8; 64]>> =
    Mutex::new(RefCell::new([0u8; 64]));

pub fn set_identity(public_key: [u8; 32], private_key: [u8; 64]) {
    NODE_PUBLIC_KEY.lock(|k| *k.borrow_mut() = public_key);
    let key_changed = NODE_PRIVATE_KEY.lock(|k| {
        let mut slot = k.borrow_mut();
        let changed = *slot != private_key;
        *slot = private_key;
        changed
    });
    if key_changed {
        crate::ecdh::invalidate();
    }
}

pub fn current_public_key() -> [u8; 32] {
    NODE_PUBLIC_KEY.lock(|k| *k.borrow())
}

pub fn current_private_key() -> [u8; 64] {
    NODE_PRIVATE_KEY.lock(|k| *k.borrow())
}

/// Wall-clock base for companion timestamps: the epoch at the moment the
/// instant counter was sampled.
#[derive(Clone, Copy, Debug)]
pub struct DeviceClock {
    pub base_epoch: u32,
    pub base_instant_secs: u64,
}

pub static DEVICE_CLOCK: Mutex<SharedRawMutex, RefCell<DeviceClock>> =
    Mutex::new(RefCell::new(DeviceClock {
        base_epoch: 0,
        base_instant_secs: 0,
    }));

/// Current device epoch, or `0` when the clock has never been set.
pub fn get_device_time() -> u32 {
    DEVICE_CLOCK.lock(|c| {
        let clock = c.borrow();
        if clock.base_epoch == 0 {
            0
        } else {
            let elapsed = embassy_time::Instant::now()
                .as_secs()
                .saturating_sub(clock.base_instant_secs);
            clock.base_epoch.saturating_add(elapsed as u32)
        }
    })
}

pub fn set_device_time(epoch: u32) {
    DEVICE_CLOCK.lock(|c| {
        *c.borrow_mut() = DeviceClock {
            base_epoch: epoch,
            base_instant_secs: embassy_time::Instant::now().as_secs(),
        };
    });
}

/// BLE companion transport status (0 = off, 1..=5 = init stages, high bit set
/// on SoftDevice init failure).
pub static BLE_STATUS: AtomicU32 = AtomicU32::new(0);
/// True while a companion app is connected over BLE (for the dashboard).
pub static BLE_CONNECTED: AtomicBool = AtomicBool::new(false);
/// Default BLE pairing PIN used when unset or reset with `0`.
pub const DEFAULT_BLE_PIN: u32 = 123_456;
/// Pairing PIN reported to the app and used by the security handler.
pub static BLE_PIN: AtomicU32 = AtomicU32::new(DEFAULT_BLE_PIN);

/// External QSPI flash status (0 = not initialized, 1 = ready, 2 = ID
/// mismatch, 3 = I/O error).
pub static QSPI_STATUS: AtomicU32 = AtomicU32::new(0);
/// JEDEC ID read from the external QSPI flash.
pub static QSPI_ID: AtomicU32 = AtomicU32::new(0);

/// Flood calendar slot width override. Zero means derive it from the modem.
pub static TX_SLOT_MS_OVERRIDE: AtomicU32 = AtomicU32::new(0);
/// Effective slot width and occupancy, for telemetry.
pub static TX_SLOT_MS_LAST: AtomicU32 = AtomicU32::new(0);
pub static TX_SLOT_USED: AtomicU32 = AtomicU32::new(0);

/// DM ACKs received that confirmed a pending send, ACKs with no pending send
/// (stale, foreign or a second copy), and pending sends evicted by a full table.
pub static ACK_RX_MATCHED: AtomicU32 = AtomicU32::new(0);
pub static ACK_RX_UNMATCHED: AtomicU32 = AtomicU32::new(0);
pub static PENDING_ACK_EVICTED: AtomicU32 = AtomicU32::new(0);

/// Packets dropped because the transmit queue was full: control, flood, background.
pub static TX_QUEUE_FULL: [AtomicU32; 3] =
    [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)];

/// Radio RX hardware/IRQ error, header stall, or stuck-busy recovery occurred.
pub const CORE_ERR_RADIO_RX: u16 = 1 << 0;
/// Radio TX attempt failed at the hardware/timeout layer.
pub const CORE_ERR_TX_FAILED: u16 = 1 << 1;
/// Outbound TX, inbound RX, or companion push queue dropped a frame.
pub const CORE_ERR_QUEUE_DROP: u16 = 1 << 2;
/// Persistent storage is unavailable or encountered a flash error.
pub const CORE_ERR_STORAGE: u16 = 1 << 3;
/// Automatic SX1262 stuck-AGC recovery was triggered.
pub const CORE_ERR_AGC_RECOVERY: u16 = 1 << 4;

static CORE_ERR_FLAGS: AtomicU16 = AtomicU16::new(0);
static TX_QUEUE_LEN: AtomicU8 = AtomicU8::new(0);

/// Latch one or more `CORE_ERR_*` bits into the core error bitmask.
pub fn note_core_err(flags: u16) {
    CORE_ERR_FLAGS.fetch_or(flags, Ordering::Relaxed);
}

/// Clear latched transient `CORE_ERR_*` bits (called by `clear stats`).
pub fn clear_core_err_flags() {
    CORE_ERR_FLAGS.store(0, Ordering::Relaxed);
}

/// Effective core error bitmask reported by `CMD_GET_STATS(0)` and `stats-core`.
#[inline(never)]
pub fn core_err_flags() -> u16 {
    let mut flags = CORE_ERR_FLAGS.load(Ordering::Relaxed);
    let (tx_dropped, rx_dropped) = RADIO_TELEMETRY.lock(|t| {
        let tel = t.borrow();
        (tel.tx_dropped, tel.rx_dropped)
    });
    let tx_q_full = TX_QUEUE_FULL[0].load(Ordering::Relaxed)
        | TX_QUEUE_FULL[1].load(Ordering::Relaxed)
        | TX_QUEUE_FULL[2].load(Ordering::Relaxed);
    if tx_dropped > 0 || rx_dropped > 0 || tx_q_full > 0 || crate::command::push_drops() > 0 {
        flags |= CORE_ERR_QUEUE_DROP;
    }
    if crate::storage::external_unavailable()
        || crate::storage::bonds::BOND_SAVE_ERRORS.load(Ordering::Relaxed) > 0
    {
        flags |= CORE_ERR_STORAGE;
    }
    flags
}

/// Update the live outbound radio TX queue depth.
pub fn set_tx_queue_len(len: u8) {
    TX_QUEUE_LEN.store(len, Ordering::Relaxed);
}

/// Live outbound radio TX queue depth reported by `CMD_GET_STATS(0)` and `stats-core`.
pub fn tx_queue_len() -> u8 {
    TX_QUEUE_LEN.load(Ordering::Relaxed)
}

/// Blue status LED disabled by the user (persisted in the config page).
pub static LEDS_DISABLED: AtomicBool = AtomicBool::new(false);

pub fn leds_disabled() -> bool {
    LEDS_DISABLED.load(Ordering::Relaxed)
}

pub fn init_leds_disabled(disabled: bool) {
    LEDS_DISABLED.store(disabled, Ordering::Relaxed);
}

/// Buzzer/sound output enabled by the user (persisted separately in config).
pub static BUZZER_ENABLED: AtomicBool = AtomicBool::new(true);

pub fn buzzer_enabled() -> bool {
    BUZZER_ENABLED.load(Ordering::Relaxed)
}

pub fn set_buzzer_enabled(enabled: bool) {
    BUZZER_ENABLED.store(enabled, Ordering::Relaxed);
}

pub fn init_buzzer_enabled(enabled: bool) {
    BUZZER_ENABLED.store(enabled, Ordering::Relaxed);
}

/// Minimum non-zero periodic display refresh interval in seconds.
pub const DISPLAY_REFRESH_INTERVAL_MIN_SECS: u16 = 300;
/// Maximum non-zero periodic display refresh interval in seconds.
pub const DISPLAY_REFRESH_INTERVAL_MAX_SECS: u16 = 3600;

/// Periodic display refresh interval in seconds (`0` = refresh on update;
/// otherwise `300..=3600` seconds).
pub static DISPLAY_REFRESH_INTERVAL_SECS: core::sync::atomic::AtomicU16 =
    core::sync::atomic::AtomicU16::new(0);

/// Whether `secs` is valid (`0` or within `300..=3600`).
pub fn is_valid_display_refresh_interval(secs: u16) -> bool {
    secs == 0
        || (DISPLAY_REFRESH_INTERVAL_MIN_SECS..=DISPLAY_REFRESH_INTERVAL_MAX_SECS).contains(&secs)
}

pub fn display_refresh_interval_secs() -> u16 {
    DISPLAY_REFRESH_INTERVAL_SECS.load(Ordering::Relaxed)
}

pub fn set_display_refresh_interval_secs(secs: u16) -> bool {
    if !is_valid_display_refresh_interval(secs) {
        return false;
    }
    DISPLAY_REFRESH_INTERVAL_SECS.store(secs, Ordering::Relaxed);
    true
}

pub fn init_display_refresh_interval_secs(secs: u16) {
    let valid = if is_valid_display_refresh_interval(secs) {
        secs
    } else {
        0
    };
    DISPLAY_REFRESH_INTERVAL_SECS.store(valid, Ordering::Relaxed);
}

/// Persist offline inbox messages to flash (default `false`: RAM-only).
pub static PERSIST_MESSAGES: AtomicBool = AtomicBool::new(false);

pub fn persist_messages() -> bool {
    PERSIST_MESSAGES.load(Ordering::Acquire)
}

pub fn init_persist_messages(enabled: bool) {
    PERSIST_MESSAGES.store(enabled, Ordering::Release);
}

/// Update the message persistence flag; returns `true` if the value changed.
pub fn set_persist_messages(enabled: bool) -> bool {
    PERSIST_MESSAGES.swap(enabled, Ordering::AcqRel) != enabled
}

/// Display-only timezone offset in decimal hours from UTC (`-12.0..=14.0`,
/// default `0.0` = UTC), stored as `f32::to_bits()`.
static TZ_OFFSET_BITS: AtomicU32 = AtomicU32::new(0);

pub fn is_valid_tz_offset(hours: f32) -> bool {
    hours.is_finite() && (-12.0..=14.0).contains(&hours)
}

fn sanitize_tz_offset(hours: f32) -> f32 {
    if !is_valid_tz_offset(hours) || hours == 0.0 {
        0.0
    } else {
        hours
    }
}

pub fn tz_offset_hours() -> f32 {
    sanitize_tz_offset(f32::from_bits(TZ_OFFSET_BITS.load(Ordering::Relaxed)))
}

pub fn set_tz_offset_hours(hours: f32) {
    TZ_OFFSET_BITS.store(sanitize_tz_offset(hours).to_bits(), Ordering::Relaxed);
}

/// Format a UTC Unix epoch as local `HH:MM` using the display timezone offset.
pub fn format_local_hhmm(epoch: u64) -> heapless::String<8> {
    use core::fmt::Write;
    const SECS_PER_DAY: i32 = 86_400;
    let utc_day_secs = (epoch % (SECS_PER_DAY as u64)) as i32;
    let s = tz_offset_hours() * 3600.0;
    let offset_secs = if s < 0.0 { s - 0.5 } else { s + 0.5 } as i32;
    let secs = (utc_day_secs + offset_secs).rem_euclid(SECS_PER_DAY) as u32;
    let mut out = heapless::String::new();
    let _ = write!(out, "{:02}:{:02}", secs / 3600, (secs % 3600) / 60);
    out
}

/// Maximum BLE advertising Complete Local Name payload (31-byte scan response minus 2-byte AD header).
pub const BLE_NAME_MAX: usize = 29;

/// Custom BLE advertising name (empty = default `MeshCore-<callsign>`).
pub static BLE_NAME: Mutex<SharedRawMutex, RefCell<heapless::String<32>>> =
    Mutex::new(RefCell::new(heapless::String::new()));

pub fn ble_name() -> heapless::String<32> {
    BLE_NAME.lock(|n| n.borrow().clone())
}

pub fn set_ble_name(name: &str) {
    BLE_NAME.lock(|n| {
        let mut s = n.borrow_mut();
        s.clear();
        let _ = s.push_str(&name[..name.floor_char_boundary(name.len().min(BLE_NAME_MAX))]);
    });
}

/// Maximum allowed battery ADC multiplier override (`0.0` = board default).
pub const ADC_MULTIPLIER_MAX: f32 = 10.0;

/// Battery ADC multiplier override (`0.0` = board default, `0.0..=ADC_MULTIPLIER_MAX`).
static ADC_MULTIPLIER_BITS: AtomicU32 = AtomicU32::new(0);

pub fn adc_multiplier() -> f32 {
    let v = f32::from_bits(ADC_MULTIPLIER_BITS.load(Ordering::Relaxed));
    if v.is_finite() && (0.0..=ADC_MULTIPLIER_MAX).contains(&v) {
        v
    } else {
        0.0
    }
}

pub fn set_adc_multiplier(mult: f32) {
    let clean = if mult.is_finite() && (0.0..=ADC_MULTIPLIER_MAX).contains(&mult) && mult != 0.0 {
        mult
    } else {
        0.0
    };
    ADC_MULTIPLIER_BITS.store(clean.to_bits(), Ordering::Relaxed);
}

pub const DEFAULT_PUBLIC_SECRET: [u8; 16] = [
    0x8b, 0x33, 0x87, 0xe9, 0xc5, 0xcd, 0xea, 0x6a, 0xc9, 0xe5, 0xed, 0xba, 0xa1, 0x15, 0xcd, 0x72,
];

pub const fn default_channels() -> [ChannelData; MAX_CHANNELS] {
    let mut channels = [ChannelData {
        name: [0u8; 32],
        secret: [0u8; 16],
    }; MAX_CHANNELS];
    channels[0].name[0] = b'P';
    channels[0].name[1] = b'u';
    channels[0].name[2] = b'b';
    channels[0].name[3] = b'l';
    channels[0].name[4] = b'i';
    channels[0].name[5] = b'c';
    channels[0].secret = DEFAULT_PUBLIC_SECRET;
    channels
}

pub static CHANNELS: Mutex<SharedRawMutex, RefCell<[ChannelData; MAX_CHANNELS]>> =
    Mutex::new(RefCell::new(default_channels()));

/// Maximum concurrent companion logins tracked by the node.
pub const MAX_CONNECTIONS: usize = 4;

/// One authenticated companion connection (identified by its public key).
#[derive(Clone, Copy, Debug)]
pub struct Connection {
    pub pub_key: [u8; 32],
    pub last_activity_ms: u64,
    pub next_keepalive_ms: u64,
    pub expected_ack: u32,
    pub keep_alive_secs: u16,
}

pub static CONNECTIONS: Mutex<SharedRawMutex, RefCell<Vec<Connection, MAX_CONNECTIONS>>> =
    Mutex::new(RefCell::new(Vec::new()));

/// Login currently awaiting its room/server response, with an expiry instant.
pub static PENDING_LOGIN: Mutex<SharedRawMutex, RefCell<Option<([u8; 32], u64)>>> =
    Mutex::new(RefCell::new(None));

/// Packet scoping for outgoing floods.
pub struct ScopeState {
    pub send_key: Option<[u8; 16]>,
    pub force_unscoped: bool,
}
pub static SCOPE: Mutex<SharedRawMutex, RefCell<ScopeState>> =
    Mutex::new(RefCell::new(ScopeState {
        send_key: None,
        force_unscoped: false,
    }));

/// Preferences managed by `SET_OTHER_PARAMS` / default flood scope and
/// persisted in the config page.
#[derive(Clone, Copy)]
pub struct CompanionPrefs {
    pub advert_loc_policy: u8,
    pub telemetry_mode_base: u8,
    pub telemetry_mode_loc: u8,
    pub telemetry_mode_env: u8,
    pub multi_acks: u8,
    pub scope_name: [u8; 31],
    pub scope_key: [u8; 16],
}

pub const DEFAULT_PREFS: CompanionPrefs = CompanionPrefs {
    advert_loc_policy: 0,
    telemetry_mode_base: 0,
    telemetry_mode_loc: 0,
    telemetry_mode_env: 0,
    multi_acks: 0,
    scope_name: [0; 31],
    scope_key: [0; 16],
};

static PREFS: Mutex<SharedRawMutex, RefCell<CompanionPrefs>> =
    Mutex::new(RefCell::new(DEFAULT_PREFS));

pub fn prefs() -> CompanionPrefs {
    PREFS.lock(|p| *p.borrow())
}

pub fn update_prefs(update: impl FnOnce(&mut CompanionPrefs)) {
    PREFS.lock(|p| update(&mut p.borrow_mut()));
}

fn non_zero_key(key: &[u8; 16]) -> Option<[u8; 16]> {
    if key.iter().any(|b| *b != 0) {
        Some(*key)
    } else {
        None
    }
}

/// Scope for ordinary outgoing floods: explicit override, else the default.
/// `force_unscoped` disables both.
pub fn flood_scope_send() -> Option<[u8; 16]> {
    SCOPE.lock(|s| {
        let scope = s.borrow();
        if scope.force_unscoped {
            None
        } else if let Some(key) = scope.send_key {
            non_zero_key(&key)
        } else {
            non_zero_key(&prefs().scope_key)
        }
    })
}

/// Scope used for self adverts: always the persisted default.
pub fn flood_scope_default() -> Option<[u8; 16]> {
    non_zero_key(&prefs().scope_key)
}

/// Advert position in `1e-6` degrees after applying the location policy.
pub fn advert_location_e6() -> (i32, i32) {
    if prefs().advert_loc_policy == 0 {
        (0, 0)
    } else {
        advert_lat_lon_e6()
    }
}

fn scope_packet(pkt: &mut meshcore_wire::Packet, key: [u8; 16]) {
    let code = meshcore_wire::crypto::transport_code(
        &key,
        pkt.payload_type(),
        &pkt.payload[..pkt.payload_len],
    );
    pkt.header = (pkt.header & !0x03) | meshcore_wire::packet::ROUTE_TYPE_TRANSPORT_FLOOD;
    pkt.transport_codes = [code, 0];
}

/// Attach the current send scope (override or default) to a flood packet.
pub fn apply_flood_scope(pkt: &mut meshcore_wire::Packet) {
    if pkt.route_type() == meshcore_wire::packet::ROUTE_TYPE_FLOOD {
        if let Some(key) = flood_scope_send() {
            scope_packet(pkt, key);
        }
    }
}

/// Attach the persisted default scope (used for self adverts).
pub fn apply_flood_scope_default(pkt: &mut meshcore_wire::Packet) {
    if pkt.route_type() == meshcore_wire::packet::ROUTE_TYPE_FLOOD {
        if let Some(key) = flood_scope_default() {
            scope_packet(pkt, key);
        }
    }
}

/// Active node callsign, mirrored from the persisted config.
pub static NODE_CALLSIGN: Mutex<SharedRawMutex, RefCell<heapless::String<32>>> =
    Mutex::new(RefCell::new(heapless::String::new()));

/// Imported 64-byte expanded private key, or `None` to derive from the seed.
pub static CUSTOM_PRIV_KEY: Mutex<SharedRawMutex, RefCell<Option<[u8; 64]>>> =
    Mutex::new(RefCell::new(None));

pub static DISCOVERED_CONTACTS: Mutex<
    SharedRawMutex,
    RefCell<Vec<DiscoveredContact, MAX_CONTACTS>>,
> = Mutex::new(RefCell::new(Vec::new()));

/// Refresh a known contact's `last_seen_epoch` (monotonically) and optional
/// signal metrics on inbound DM, PATH, or confirmed ACK activity so active
/// peers are not evicted when the contact table fills.
#[inline(never)]
pub fn touch_contact_activity(
    pub_key: &[u8; 32],
    now_epoch: u32,
    rssi_snr: Option<(i16, i8)>,
) {
    DISCOVERED_CONTACTS.lock(|c| {
        if let Some(ct) = c.borrow_mut().iter_mut().find(|ct| ct.pub_key == *pub_key) {
            if now_epoch > ct.last_seen_epoch {
                ct.last_seen_epoch = now_epoch;
            }
            if let Some((rssi, snr)) = rssi_snr {
                ct.rssi = rssi;
                ct.snr = snr;
            }
        }
    });
}

pub static MESSAGE_LOG: Mutex<SharedRawMutex, RefCell<Vec<InboxItem, MAX_MESSAGES>>> =
    Mutex::new(RefCell::new(Vec::new()));

pub static RADIO_TELEMETRY: Mutex<SharedRawMutex, RefCell<RadioTelemetry>> =
    Mutex::new(RefCell::new(RadioTelemetry {
        tx_beacons: 0,
        rx_packets: 0,
        last_rssi: 0,
        last_snr: 0,
        has_rx: false,
        tx_air_ms: 0,
        rx_air_ms: 0,
        tx_control: 0,
        tx_flood: 0,
        tx_background: 0,
        tx_flood_sent: 0,
        tx_direct: 0,
        rx_flood: 0,
        rx_direct: 0,
        rx_errors: 0,
        tx_stale: 0,
        tx_cancelled: 0,
        tx_retries: 0,
        tx_dropped: 0,
        rx_dropped: 0,
        noise_floor_dbm: 0,
        agc_frozen_streak: 0,
        agc_resets: 0,
    }));

/// Pending manual SX1262 AGC reset requested from the CLI.
pub static AGC_RESET_REQUESTED: AtomicBool = AtomicBool::new(false);

/// Schedule a manual SX1262 Warm Sleep + recalibration AGC reset.
pub fn request_agc_reset() {
    AGC_RESET_REQUESTED.store(true, Ordering::Release);
}

/// Consume a pending manual AGC reset request, returning `true` if one was set.
pub fn take_agc_reset_request() -> bool {
    AGC_RESET_REQUESTED.swap(false, Ordering::AcqRel)
}

/// Latest GNSS solution shared by the UART task, UI and adverts.
#[derive(Clone, Copy, Debug, Default)]
pub struct GpsState {
    pub fix: bool,
    /// True while the GNSS receiver is actively producing a live fix (false when cached during sleep/off).
    pub live: bool,
    /// GSA fix mode: `0` = unknown, `2` = 2D, `3` = 3D.
    pub fix_mode: u8,
    pub latitude: f32,
    pub longitude: f32,
    pub satellites: u8,
    pub hdop: f32,
    pub altitude_m: f32,
    pub speed_knots: f32,
    pub course_deg: f32,
    /// Milliseconds since boot when the current fix was acquired (`0` if none).
    pub fix_at_ms: u64,
    /// Milliseconds since boot when the last valid NMEA sentence was parsed.
    pub last_update_ms: u64,
}

pub static GPS_STATE: Mutex<SharedRawMutex, RefCell<GpsState>> =
    Mutex::new(RefCell::new(GpsState {
        fix: false,
        live: false,
        fix_mode: 0,
        latitude: 0.0,
        longitude: 0.0,
        satellites: 0,
        hdop: 0.0,
        altitude_m: 0.0,
        speed_knots: 0.0,
        course_deg: 0.0,
        fix_at_ms: 0,
        last_update_ms: 0,
    }));

pub fn gps_state() -> GpsState {
    GPS_STATE.lock(|g| *g.borrow())
}

pub fn update_gps_state(state: GpsState) {
    GPS_STATE.lock(|g| *g.borrow_mut() = state);
}

pub fn clear_gps_state() {
    update_gps_state(GpsState::default());
}

/// Convert decimal degrees to rounded `1e-6` degree units.
pub fn deg_to_e6(deg: f32) -> i32 {
    if !deg.is_finite() {
        return 0;
    }
    let scaled = deg * 1_000_000.0;
    if scaled >= 0.0 {
        (scaled + 0.5) as i32
    } else {
        (scaled - 0.5) as i32
    }
}

/// Shared node position in `1e-6` degrees (updated by live GPS fixes and manual set commands).
static NODE_ADVERT_LAT_LON_E6: Mutex<SharedRawMutex, RefCell<(i32, i32)>> =
    Mutex::new(RefCell::new((0, 0)));

pub fn set_advert_lat_lon_e6(lat: i32, lon: i32) {
    NODE_ADVERT_LAT_LON_E6.lock(|p| {
        *p.borrow_mut() = (
            lat.clamp(-90_000_000, 90_000_000),
            lon.clamp(-180_000_000, 180_000_000),
        );
    });
}

pub fn set_advert_lat_e6(lat: i32) {
    NODE_ADVERT_LAT_LON_E6.lock(|p| {
        p.borrow_mut().0 = lat.clamp(-90_000_000, 90_000_000);
    });
}

pub fn set_advert_lon_e6(lon: i32) {
    NODE_ADVERT_LAT_LON_E6.lock(|p| {
        p.borrow_mut().1 = lon.clamp(-180_000_000, 180_000_000);
    });
}

pub fn advert_lat_lon_e6() -> (i32, i32) {
    NODE_ADVERT_LAT_LON_E6.lock(|p| *p.borrow())
}

/// Shared node position in decimal degrees.
pub fn advert_lat_lon() -> (f32, f32) {
    let (lat_e6, lon_e6) = advert_lat_lon_e6();
    (lat_e6 as f32 / 1_000_000.0, lon_e6 as f32 / 1_000_000.0)
}

/// Main application loop heartbeat, checked by the watchdog supervisor.
pub static APP_HEARTBEAT: AtomicU32 = AtomicU32::new(0);
/// Storage loop heartbeat, checked by the watchdog supervisor.
pub static STORAGE_HEARTBEAT: AtomicU32 = AtomicU32::new(0);

pub fn bump_app_heartbeat() {
    APP_HEARTBEAT.fetch_add(1, Ordering::Relaxed);
}

pub fn bump_storage_heartbeat() {
    STORAGE_HEARTBEAT.fetch_add(1, Ordering::Relaxed);
}

/// Number of successful watchdog feeds since boot (diagnostic).
pub static WDT_PETS: AtomicU32 = AtomicU32::new(0);

/// Raw bytes received from the GNSS UART since the last power-on.
pub static GPS_BYTES: AtomicU32 = AtomicU32::new(0);
/// Complete GNSS sentences parsed since the last power-on.
pub static GPS_SENTENCES: AtomicU32 = AtomicU32::new(0);

/// POWER.RESETREAS captured at boot. Bit 1 is the watchdog (DOG) flag.
pub static RESET_REASON: AtomicU32 = AtomicU32::new(0);

/// Number of entries in the inbound advert-path RAM cache, matching upstream
/// `ADVERT_PATH_TABLE_SIZE` in `MyMesh.h`.
pub const ADVERT_PATH_TABLE_SIZE: usize = 16;
/// Number of leading public-key bytes stored per advert-path entry.
pub const ADVERT_PATH_PREFIX_LEN: usize = 7;

/// Cached inbound arrival path of a recently received advertisement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AdvertPath {
    pub pubkey_prefix: [u8; ADVERT_PATH_PREFIX_LEN],
    pub recv_timestamp: u32,
    pub path_len: u8,
    pub path: [u8; 64],
}

static ADVERT_PATHS: Mutex<SharedRawMutex, RefCell<[Option<AdvertPath>; ADVERT_PATH_TABLE_SIZE]>> =
    Mutex::new(RefCell::new([None; ADVERT_PATH_TABLE_SIZE]));

/// Record the inbound arrival path and local receive timestamp of a valid
/// advertisement, updating an existing entry in place or evicting the oldest.
pub fn record_advert_path(
    pub_key: &[u8; 32],
    recv_timestamp: u32,
    path_len: u8,
    path: &[u8; 64],
) {
    if !meshcore_wire::packet::Packet::is_valid_path_len(path_len) {
        return;
    }
    let byte_len = (path_len & 63) as usize * (((path_len >> 6) as usize) + 1);
    let mut clean_path = [0u8; 64];
    clean_path[..byte_len].copy_from_slice(&path[..byte_len]);

    let mut prefix = [0u8; ADVERT_PATH_PREFIX_LEN];
    prefix.copy_from_slice(&pub_key[..ADVERT_PATH_PREFIX_LEN]);

    let entry = AdvertPath {
        pubkey_prefix: prefix,
        recv_timestamp,
        path_len,
        path: clean_path,
    };

    ADVERT_PATHS.lock(|table| {
        let mut slots = table.borrow_mut();
        // 1. Update existing entry for this pubkey prefix in place.
        for slot in slots.iter_mut() {
            if let Some(existing) = slot {
                if existing.pubkey_prefix == prefix {
                    *slot = Some(entry);
                    return;
                }
            }
        }
        // 2. Otherwise use the first free slot.
        for slot in slots.iter_mut() {
            if slot.is_none() {
                *slot = Some(entry);
                return;
            }
        }
        // 3. Table full: evict the slot with the smallest recv_timestamp.
        let mut oldest_idx = 0;
        let mut oldest_ts = u32::MAX;
        for (i, slot) in slots.iter().enumerate() {
            if let Some(existing) = slot {
                if existing.recv_timestamp < oldest_ts {
                    oldest_ts = existing.recv_timestamp;
                    oldest_idx = i;
                }
            }
        }
        slots[oldest_idx] = Some(entry);
    });
}

/// Look up the cached inbound advert path for a 7-byte public-key prefix.
pub fn lookup_advert_path(prefix: &[u8; ADVERT_PATH_PREFIX_LEN]) -> Option<AdvertPath> {
    ADVERT_PATHS.lock(|table| {
        table
            .borrow()
            .iter()
            .flatten()
            .find(|e| e.pubkey_prefix == *prefix)
            .copied()
    })
}

/// Clear the inbound advert-path RAM cache (used by tests).
pub fn clear_advert_paths() {
    ADVERT_PATHS.lock(|table| {
        *table.borrow_mut() = [None; ADVERT_PATH_TABLE_SIZE];
    });
}

#[cfg(test)]
pub(crate) static TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_channel_zero_is_public() {
        let channels = default_channels();
        assert_eq!(&channels[0].name[..6], b"Public");
        assert_eq!(channels[0].secret, DEFAULT_PUBLIC_SECRET);
        assert!(channels[1..].iter().all(|ch| ch.name == [0u8; 32]));
        assert!(channels[1..].iter().all(|ch| ch.secret == [0u8; 16]));
    }

    #[test]
    fn companion_limits_match_protocol() {
        assert_eq!(MAX_MESSAGES, 256);
        assert_eq!(MAX_CHANNELS, 40);
        assert_eq!(MAX_CONTACTS, 350);
        assert_eq!(MAX_CONNECTIONS, 4);
    }

    #[test]
    fn display_refresh_interval_validation() {
        assert!(is_valid_display_refresh_interval(0));
        assert!(!is_valid_display_refresh_interval(1));
        assert!(!is_valid_display_refresh_interval(299));
        assert!(is_valid_display_refresh_interval(300));
        assert!(is_valid_display_refresh_interval(600));
        assert!(is_valid_display_refresh_interval(3600));
        assert!(!is_valid_display_refresh_interval(3601));

        init_display_refresh_interval_secs(42);
        assert_eq!(display_refresh_interval_secs(), 0);
        assert!(!set_display_refresh_interval_secs(120));
        assert_eq!(display_refresh_interval_secs(), 0);
        assert!(set_display_refresh_interval_secs(900));
        assert_eq!(display_refresh_interval_secs(), 900);
        init_display_refresh_interval_secs(0);
    }

    #[test]
    fn advert_path_cache_updates_in_place_and_evicts_oldest() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        clear_advert_paths();

        // Invalid path_len (0xFF or reserved hash size 4) is ignored.
        record_advert_path(&[0xEE; 32], 100, 0xFF, &[0u8; 64]);
        assert!(lookup_advert_path(&[0xEE; 7]).is_none());

        // Fill all 16 slots with increasing timestamps.
        for i in 0..ADVERT_PATH_TABLE_SIZE {
            let mut key = [0u8; 32];
            key[0] = (i as u8) + 1;
            let mut path = [0u8; 64];
            path[0] = 0xA0 + (i as u8);
            record_advert_path(&key, 1000 + i as u32, 1, &path);
        }

        // Update slot 0 (oldest so far, ts=1000) in place with a newer timestamp;
        // now slot 1 (ts=1001) becomes the oldest.
        let mut key0 = [0u8; 32];
        key0[0] = 1;
        let mut new_path = [0u8; 64];
        new_path[0] = 0x55;
        new_path[1] = 0x66;
        record_advert_path(&key0, 2000, 2, &new_path);
        let got0 = lookup_advert_path(&key0[..7].try_into().unwrap()).unwrap();
        assert_eq!(got0.recv_timestamp, 2000);
        assert_eq!(got0.path_len, 2);
        assert_eq!(&got0.path[..2], &[0x55, 0x66]);

        // Adding a 17th distinct key evicts key 2 (index 1, ts=1001).
        let mut key17 = [0u8; 32];
        key17[0] = 99;
        record_advert_path(&key17, 2001, 0, &[0u8; 64]);
        let mut evicted_prefix = [0u8; 7];
        evicted_prefix[0] = 2;
        assert!(lookup_advert_path(&evicted_prefix).is_none());
        let got17 = lookup_advert_path(&key17[..7].try_into().unwrap()).unwrap();
        assert_eq!(got17.recv_timestamp, 2001);
        assert_eq!(got17.path_len, 0);

        clear_advert_paths();
    }

    #[test]
    fn touch_contact_activity_updates_monotonically_and_preserves_optional_signal() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let saved = DISCOVERED_CONTACTS.lock(|c| c.borrow().clone());

        let key = [0x42u8; 32];
        let unknown = [0x99u8; 32];
        DISCOVERED_CONTACTS.lock(|c| {
            let mut list = c.borrow_mut();
            list.clear();
            let _ = list.push(DiscoveredContact {
                pub_key: key,
                callsign: heapless::String::new(),
                node_id: [0x42; 4],
                last_seen_epoch: 1000,
                rssi: -95,
                snr: 4,
                latitude: 0,
                longitude: 0,
                flags: 0,
                contact_type: 1,
                out_path: [0u8; 64],
                out_path_len: 0xFF,
                last_advert_ts: 1000,
                saved_hash: 0,
                sync_since: 0,
            });
        });

        // Newer timestamp with signal metrics updates all three fields.
        touch_contact_activity(&key, 1500, Some((-82, 9)));
        DISCOVERED_CONTACTS.lock(|c| {
            let ct = &c.borrow()[0];
            assert_eq!(ct.last_seen_epoch, 1500);
            assert_eq!(ct.rssi, -82);
            assert_eq!(ct.snr, 9);
        });

        // Older or zero timestamp does not regress last_seen_epoch, and None
        // preserves existing RSSI/SNR (e.g. relayed ACK).
        touch_contact_activity(&key, 0, None);
        touch_contact_activity(&key, 1200, None);
        DISCOVERED_CONTACTS.lock(|c| {
            let ct = &c.borrow()[0];
            assert_eq!(ct.last_seen_epoch, 1500);
            assert_eq!(ct.rssi, -82);
            assert_eq!(ct.snr, 9);
        });

        // Newer timestamp with None advances last_seen_epoch without touching RSSI/SNR.
        touch_contact_activity(&key, 2000, None);
        DISCOVERED_CONTACTS.lock(|c| {
            let ct = &c.borrow()[0];
            assert_eq!(ct.last_seen_epoch, 2000);
            assert_eq!(ct.rssi, -82);
            assert_eq!(ct.snr, 9);
        });

        // Unknown contact key is a no-op.
        touch_contact_activity(&unknown, 3000, Some((-50, 12)));
        DISCOVERED_CONTACTS.lock(|c| {
            let list = c.borrow();
            assert_eq!(list.len(), 1);
            assert_eq!(list[0].last_seen_epoch, 2000);
        });

        DISCOVERED_CONTACTS.lock(|c| {
            *c.borrow_mut() = saved;
        });
    }

    #[test]
    fn tz_offset_and_format_local_hhmm() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let midnight = (1_800_000_000u64 / 86_400) * 86_400;

        for bad in [f32::NAN, f32::INFINITY, -13.0, 15.0, -0.0] {
            set_tz_offset_hours(bad);
            assert_eq!(tz_offset_hours().to_bits(), 0.0f32.to_bits());
        }

        set_tz_offset_hours(-5.0);
        assert_eq!(format_local_hhmm(midnight + 3600).as_str(), "20:00");
        set_tz_offset_hours(5.75);
        assert_eq!(
            format_local_hhmm(midnight + 23 * 3600 + 30 * 60).as_str(),
            "05:15"
        );
        set_tz_offset_hours(14.0);
        assert_eq!(format_local_hhmm(u64::MAX).len(), 5);
        set_tz_offset_hours(-12.0);
        assert_eq!(format_local_hhmm(0).as_str(), "12:00");
        set_tz_offset_hours(0.0);
    }
}
