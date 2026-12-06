//! MeshCore persistent configuration.
//!
//! Settings and per-channel records live in a `sequential-storage` map in a
//! 64 KB internal-flash journal. Each save appends one settings record and any
//! dirty channel records, so frequent setting changes wear-level across the
//! whole journal instead of erasing a single page.

use core::ops::Range;

use defmt::{error, info};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::channel::Channel;
use embedded_storage_async::nor_flash::{MultiwriteNorFlash, NorFlash};
use heapless::String;
use sequential_storage::cache::{Cache, Uncached};
use sequential_storage::map::{MapConfig, MapStorage};

use super::counted_flash::CountedFlash;
use super::util::{self, fixed_str, str_from_fixed, AlignedBuf, MappedAsyncFlash};
use super::MappedFlash;
use crate::types::{ChannelData, MAX_CHANNELS};

type SharedRawMutex = CriticalSectionRawMutex;

pub const CONFIG_MAGIC: u32 = 0x4643_4647; // "FCFG"
pub const CONFIG_VERSION: u16 = 1;
const SETTINGS_KEY: u16 = 0x0001;
const CHANNEL_KEY_BASE: u16 = 0x0100;
const SCRATCH_SIZE: usize = 512;

use crate::state::{
    DEFAULT_BLE_PIN, DEFAULT_DIRECT_TX_DELAY_FACTOR, DEFAULT_TX_DELAY_FACTOR, RX_DELAY_BASE_MAX,
    TX_DELAY_FACTOR_MAX,
};

/// Completed config writes and page erases since boot.
pub static CONFIG_SAVES: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(0);
pub static CONFIG_ERASES: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(0);

const SETTINGS_RECORD_SIZE: usize = 260;
const LEGACY_SETTINGS_V1_SIZE: usize = 188;
const CHANNEL_RECORD_SIZE: usize = 52;

// Reserve 8 bytes for the sequential-storage u16 key and flash-word alignment.
const _: () = assert!(SETTINGS_RECORD_SIZE + 8 <= SCRATCH_SIZE);
const _: () = assert!(CHANNEL_RECORD_SIZE + 8 <= SCRATCH_SIZE);

/// Bit 0: RX boosted gain disabled (0 = enabled [default]).
const RADIO_FLAG_RX_BOOST_DISABLED: u8 = 1 << 0;
/// Bit 1: hardware CAD disabled (0 = enabled [default]).
const RADIO_FLAG_CAD_DISABLED: u8 = 1 << 1;
/// Bit 2: `tx_delay_factor` and `direct_tx_delay_factor` fields are populated
/// (0 on legacy records = use defaults `0.5` and `0.2`).
const RADIO_FLAG_TX_DELAYS_SET: u8 = 1 << 2;

/// Bit 0: GPS logically enabled.
const GPS_FLAG_ENABLED: u8 = 1 << 0;
/// Bit 1: `gps_first_fix_timeout_secs` is populated (0 on legacy records = default 3600s).
const GPS_FLAG_FIRST_FIX_SET: u8 = 1 << 1;

#[derive(Clone, Copy)]
struct SettingsRecord {
    magic: u32,
    version: u16,
    callsign: [u8; 32],
    custom_priv_key: [u8; 64],
    has_custom_key: u8,
    is_repeater: u8,
    client_repeat: u8,
    offgrid_home_freq: u32,
    radio_tx_power: i8,
    radio_sf: u8,
    radio_cr: u8,
    path_hash_mode: u8,
    autoadd_config: u8,
    autoadd_max_hops: u8,
    manual_add_contacts: u8,
    /// Bit 0: LEDs disabled. Bit 1: sound/buzzer disabled.
    ui_disabled_flags: u8,
    rx_duty_cycle: u8,
    airtime_factor_tenths: u8,
    flood_scope_name: [u8; 31],
    flood_scope_key: [u8; 16],
    advert_loc_policy: u8,
    telemetry_mode_base: u8,
    telemetry_mode_loc: u8,
    telemetry_mode_env: u8,
    multi_acks: u8,
    ble_pin: u32,
    radio_freq_hz: u32,
    radio_bw_khz: u32,
    display_refresh_interval_secs: u16,
    persist_messages: u8,
    /// Display timezone offset in decimal hours from UTC (`-12.0..=14.0`).
    tz_offset_hours: f32,
    /// Inverted/extended radio flags (`RADIO_FLAG_*`).
    radio_flags: u8,
    interference_threshold: u8,
    agc_reset_interval_4s: u8,
    rx_delay_base: f32,
    tx_delay_factor: f32,
    direct_tx_delay_factor: f32,
    adc_multiplier: f32,
    ble_name: [u8; 32],
    /// GPS persistence flags (`GPS_FLAG_*`).
    gps_flags: u8,
    gps_period_secs: u32,
    gps_first_fix_timeout_secs: u32,
}

impl SettingsRecord {
    fn encode(&self) -> [u8; SETTINGS_RECORD_SIZE] {
        let mut buf = [0u8; SETTINGS_RECORD_SIZE];
        buf[0..4].copy_from_slice(&self.magic.to_le_bytes());
        buf[4..6].copy_from_slice(&self.version.to_le_bytes());
        // 6..8: _pad = 0
        buf[8..40].copy_from_slice(&self.callsign);
        buf[40..104].copy_from_slice(&self.custom_priv_key);
        buf[104] = self.has_custom_key;
        buf[105] = self.is_repeater;
        buf[106] = self.client_repeat;
        // 107: _pad_before_offgrid = 0
        buf[108..112].copy_from_slice(&self.offgrid_home_freq.to_le_bytes());
        buf[112] = self.radio_tx_power as u8;
        buf[113] = self.radio_sf;
        buf[114] = self.radio_cr;
        buf[115] = self.path_hash_mode;
        buf[116] = self.autoadd_config;
        buf[117] = self.autoadd_max_hops;
        buf[118] = self.manual_add_contacts;
        buf[119] = self.ui_disabled_flags;
        buf[120] = self.rx_duty_cycle;
        buf[121] = self.airtime_factor_tenths;
        buf[122..153].copy_from_slice(&self.flood_scope_name);
        buf[153..169].copy_from_slice(&self.flood_scope_key);
        buf[169] = self.advert_loc_policy;
        buf[170] = self.telemetry_mode_base;
        buf[171] = self.telemetry_mode_loc;
        buf[172] = self.telemetry_mode_env;
        buf[173] = self.multi_acks;
        // 174..176: _pad_before_ble_pin = 0
        buf[176..180].copy_from_slice(&self.ble_pin.to_le_bytes());
        buf[180..184].copy_from_slice(&self.radio_freq_hz.to_le_bytes());
        buf[184..188].copy_from_slice(&self.radio_bw_khz.to_le_bytes());
        buf[188..190].copy_from_slice(&self.display_refresh_interval_secs.to_le_bytes());
        buf[190] = self.persist_messages;
        // 191: _pad = 0
        buf[192..196].copy_from_slice(&self.tz_offset_hours.to_le_bytes());
        buf[196] = self.radio_flags;
        buf[197] = self.interference_threshold;
        buf[198] = self.agc_reset_interval_4s;
        // 199: _pad = 0
        buf[200..204].copy_from_slice(&self.rx_delay_base.to_le_bytes());
        buf[204..208].copy_from_slice(&self.tx_delay_factor.to_le_bytes());
        buf[208..212].copy_from_slice(&self.direct_tx_delay_factor.to_le_bytes());
        buf[212..216].copy_from_slice(&self.adc_multiplier.to_le_bytes());
        buf[216..248].copy_from_slice(&self.ble_name);
        buf[248] = self.gps_flags;
        // 249..252: _pad = 0
        buf[252..256].copy_from_slice(&self.gps_period_secs.to_le_bytes());
        buf[256..260].copy_from_slice(&self.gps_first_fix_timeout_secs.to_le_bytes());
        buf
    }

    fn decode(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < LEGACY_SETTINGS_V1_SIZE {
            return None;
        }
        let mut raw = [0u8; SETTINGS_RECORD_SIZE];
        let copy_len = bytes.len().min(SETTINGS_RECORD_SIZE);
        raw[..copy_len].copy_from_slice(&bytes[..copy_len]);

        let magic = u32::from_le_bytes(raw[0..4].try_into().ok()?);
        let version = u16::from_le_bytes(raw[4..6].try_into().ok()?);
        if magic != CONFIG_MAGIC || version != CONFIG_VERSION {
            return None;
        }
        Some(Self {
            magic,
            version,
            callsign: raw[8..40].try_into().ok()?,
            custom_priv_key: raw[40..104].try_into().ok()?,
            has_custom_key: raw[104],
            is_repeater: raw[105],
            client_repeat: raw[106],
            offgrid_home_freq: u32::from_le_bytes(raw[108..112].try_into().ok()?),
            radio_tx_power: raw[112] as i8,
            radio_sf: raw[113],
            radio_cr: raw[114],
            path_hash_mode: raw[115],
            autoadd_config: raw[116],
            autoadd_max_hops: raw[117],
            manual_add_contacts: raw[118],
            ui_disabled_flags: raw[119],
            rx_duty_cycle: raw[120],
            airtime_factor_tenths: raw[121],
            flood_scope_name: raw[122..153].try_into().ok()?,
            flood_scope_key: raw[153..169].try_into().ok()?,
            advert_loc_policy: raw[169],
            telemetry_mode_base: raw[170],
            telemetry_mode_loc: raw[171],
            telemetry_mode_env: raw[172],
            multi_acks: raw[173],
            ble_pin: u32::from_le_bytes(raw[176..180].try_into().ok()?),
            radio_freq_hz: u32::from_le_bytes(raw[180..184].try_into().ok()?),
            radio_bw_khz: u32::from_le_bytes(raw[184..188].try_into().ok()?),
            display_refresh_interval_secs: u16::from_le_bytes(raw[188..190].try_into().ok()?),
            persist_messages: raw[190],
            tz_offset_hours: f32::from_le_bytes(raw[192..196].try_into().ok()?),
            radio_flags: raw[196],
            interference_threshold: raw[197],
            agc_reset_interval_4s: raw[198],
            rx_delay_base: f32::from_le_bytes(raw[200..204].try_into().ok()?),
            tx_delay_factor: f32::from_le_bytes(raw[204..208].try_into().ok()?),
            direct_tx_delay_factor: f32::from_le_bytes(raw[208..212].try_into().ok()?),
            adc_multiplier: f32::from_le_bytes(raw[212..216].try_into().ok()?),
            ble_name: raw[216..248].try_into().ok()?,
            gps_flags: raw[248],
            gps_period_secs: u32::from_le_bytes(raw[252..256].try_into().ok()?),
            gps_first_fix_timeout_secs: u32::from_le_bytes(raw[256..260].try_into().ok()?),
        })
    }
}

fn encode_channel_record(present: u8, ch: &ChannelData) -> [u8; CHANNEL_RECORD_SIZE] {
    let mut buf = [0u8; CHANNEL_RECORD_SIZE];
    buf[0] = present;
    buf[1..33].copy_from_slice(&ch.name);
    buf[33..49].copy_from_slice(&ch.secret);
    // 49..52: _pad = 0
    buf
}

fn decode_channel_record(bytes: &[u8]) -> Option<(bool, ChannelData)> {
    if bytes.len() < CHANNEL_RECORD_SIZE {
        return None;
    }
    let present = bytes[0] != 0;
    let name: [u8; 32] = bytes[1..33].try_into().ok()?;
    let secret: [u8; 16] = bytes[33..49].try_into().ok()?;
    Some((present, ChannelData { name, secret }))
}

pub use crate::state::{BLE_PIN, CUSTOM_PRIV_KEY, NODE_CALLSIGN};

static SAVE_REQUEST_CHANNEL: Channel<SharedRawMutex, u32, 2> = Channel::new();
/// Highest configuration-save sequence number that has reached flash.
static SAVE_ACKED_SEQ: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(0);
/// Next sequence number for a synchronous save request.
#[cfg(not(test))]
static NEXT_SAVE_SEQ: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(1);

/// Channels whose records must be written on the next save.
static DIRTY_CHANNELS: Mutex<SharedRawMutex, core::cell::RefCell<[bool; MAX_CHANNELS]>> =
    Mutex::new(core::cell::RefCell::new([false; MAX_CHANNELS]));

type ConfigCache = Cache<Uncached, Uncached, Uncached, u16>;
type ConfigMap<'a, F> = MapStorage<u16, CountedFlash<'a, F>, ConfigCache>;

fn open<'a, F>(flash: &'a mut F, region: &Range<u32>) -> ConfigMap<'a, F>
where
    F: NorFlash + MultiwriteNorFlash,
    F::Error: defmt::Format,
{
    MapStorage::new(
        CountedFlash::new(flash, &CONFIG_ERASES),
        MapConfig::new(region.clone()),
        Cache::new_uncached(),
    )
}

/// Retrieve the active node callsign
pub fn get_callsign() -> String<32> {
    NODE_CALLSIGN.lock(|c| c.borrow().clone())
}

/// Retrieve the active path hash mode (0: 1B, 1: 2B, 2: 3B)
pub fn get_path_hash_mode() -> u8 {
    crate::state::RADIO_SETTINGS.lock(|r| r.borrow().path_hash_mode)
}

/// Set a new path hash mode and queue a persistent flash save
pub fn set_path_hash_mode(mode: u8) {
    if mode <= 2 {
        let changed = crate::state::RADIO_SETTINGS.lock(|r| {
            let mut s = r.borrow_mut();
            let changed = s.path_hash_mode != mode;
            s.path_hash_mode = mode;
            changed
        });
        if changed {
            request_save_config();
        }
    }
}

/// Set a new node callsign and queue a persistent flash save
pub fn set_callsign(new_name: &str) {
    let mut changed = false;
    NODE_CALLSIGN.lock(|c| {
        let mut s = c.borrow_mut();
        if s.as_str() != new_name {
            s.clear();
            let _ = s.push_str(new_name);
            changed = true;
        }
    });
    if changed {
        request_save_config();
    }
}

/// Set the 64-byte expanded private key and queue a persistent flash save
pub fn set_custom_priv_key(key: [u8; 64]) {
    CUSTOM_PRIV_KEY.lock(|k| {
        *k.borrow_mut() = Some(key);
    });
    request_save_config();
}

/// Mark one channel slot dirty so its record is rewritten on the next save.
pub fn mark_channel_dirty(index: usize) {
    if index < MAX_CHANNELS {
        DIRTY_CHANNELS.lock(|d| d.borrow_mut()[index] = true);
    }
}

/// Wait for a coalesced configuration save request.
///
/// Returns the request's sequence number: zero for a fire-and-forget save, or
/// a non-zero value that must be acknowledged after the write completes.
pub async fn wait_save_request() -> u32 {
    SAVE_REQUEST_CHANNEL.receive().await
}

/// Drop queued save requests after a coalescing delay and return the highest
/// sequence number among them.
pub fn drain_save_requests() -> u32 {
    let mut highest = 0;
    while let Ok(seq) = SAVE_REQUEST_CHANNEL.try_receive() {
        highest = highest.max(seq);
    }
    highest
}

/// Signal the storage task to write the current settings to flash.
pub fn request_save_config() {
    let _ = SAVE_REQUEST_CHANNEL.try_send(0);
}

/// True when a config save request is queued.
pub fn has_pending_save() -> bool {
    !SAVE_REQUEST_CHANNEL.is_empty()
}

#[cfg(not(test))]
fn next_save_seq() -> u32 {
    loop {
        let seq = NEXT_SAVE_SEQ.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        if seq != 0 {
            return seq;
        }
    }
}

/// Request a configuration save and wait until it has reached flash.
///
/// Used when the caller cannot tolerate a later reboot losing the write, such
/// as a BLE PIN change that the app applies by restarting the node.
pub async fn request_save_config_and_wait() -> bool {
    #[cfg(test)]
    {
        true
    }
    #[cfg(not(test))]
    {
        use core::sync::atomic::Ordering;

        let seq = next_save_seq();
        let mut queued = false;
        for _ in 0..40 {
            if SAVE_REQUEST_CHANNEL.try_send(seq).is_ok() {
                queued = true;
                break;
            }
            embassy_time::Timer::after_millis(5).await;
        }
        if !queued {
            return false;
        }

        // Requests are FIFO and the storage loop acknowledges the highest
        // sequence it drained, so any acknowledgement at or above `seq`
        // proves this request has been written.
        for _ in 0..300 {
            if SAVE_ACKED_SEQ.load(Ordering::Acquire) >= seq {
                return true;
            }
            embassy_time::Timer::after_millis(5).await;
        }
        false
    }
}

/// Record that saves up to `seq` have completed.
pub fn notify_save_complete(seq: u32) {
    if seq != 0 {
        SAVE_ACKED_SEQ.fetch_max(seq, core::sync::atomic::Ordering::AcqRel);
    }
}

/// Initialize configuration from the journal, or defaults if it is empty.
pub fn init_config(
    reader: &dyn MappedFlash,
    region: Range<u32>,
    default_name: &str,
) -> (String<32>, Option<[u8; 64]>) {
    let mut flash = MappedAsyncFlash::new(reader, region.clone());
    let mut buf = AlignedBuf::<SCRATCH_SIZE>::new();

    let (settings, channels, found) = util::block_on(async {
        let mut map = open(&mut flash, &region);
        let settings = match map.fetch_item::<&[u8]>(&mut buf.0, &SETTINGS_KEY).await {
            Ok(Some(value)) => SettingsRecord::decode(value),
            _ => None,
        };

        let mut channels = [ChannelData {
            name: [0u8; 32],
            secret: [0u8; 16],
        }; MAX_CHANNELS];
        let mut found = [false; MAX_CHANNELS];
        for i in 0..MAX_CHANNELS {
            let key = CHANNEL_KEY_BASE + i as u16;
            if let Ok(Some(value)) = map.fetch_item::<&[u8]>(&mut buf.0, &key).await {
                if let Some((present, ch)) = decode_channel_record(value) {
                    channels[i] = ch;
                    found[i] = present;
                }
            }
        }
        (settings, channels, found)
    });

    if let Some(cfg) = settings {
        info!("Storage: Loaded persistent configuration");

        let mut name = String::<32>::new();
        let _ = name.push_str(str_from_fixed(&cfg.callsign));
        if name.is_empty() {
            let _ = name.push_str(default_name);
        }
        NODE_CALLSIGN.lock(|c| *c.borrow_mut() = name.clone());

        crate::state::CHANNELS.lock(|c| *c.borrow_mut() = channels);
        let missing = DIRTY_CHANNELS.lock(|d| {
            let mut dirty = d.borrow_mut();
            let mut missing = false;
            for i in 0..MAX_CHANNELS {
                dirty[i] = !found[i];
                missing |= !found[i];
            }
            missing
        });
        if missing {
            request_save_config();
        }

        crate::state::RADIO_SETTINGS.lock(|r| {
            let mut s = r.borrow_mut();
            s.frequency_hz = cfg.radio_freq_hz;
            s.tx_power_dbm = cfg.radio_tx_power;
            s.sf = cfg.radio_sf;
            s.bw_khz = cfg.radio_bw_khz;
            s.cr = cfg.radio_cr;
            s.is_repeater = cfg.is_repeater != 0;
            s.client_repeat = cfg.client_repeat != 0;
            s.offgrid_home_freq = cfg.offgrid_home_freq;
            s.path_hash_mode = if cfg.path_hash_mode <= 2 {
                cfg.path_hash_mode
            } else {
                0
            };
            s.rx_duty_cycle = cfg.rx_duty_cycle != 0;
            s.airtime_factor_tenths = cfg.airtime_factor_tenths.min(90);
            s.rx_boosted_gain = cfg.radio_flags & RADIO_FLAG_RX_BOOST_DISABLED == 0;
            s.cad_enabled = cfg.radio_flags & RADIO_FLAG_CAD_DISABLED == 0;
            s.interference_threshold = cfg.interference_threshold;
            s.agc_reset_interval_4s = cfg.agc_reset_interval_4s;
            s.rx_delay_base = if cfg.rx_delay_base.is_finite()
                && (0.0..=RX_DELAY_BASE_MAX).contains(&cfg.rx_delay_base)
            {
                cfg.rx_delay_base
            } else {
                0.0
            };
            if cfg.radio_flags & RADIO_FLAG_TX_DELAYS_SET != 0 {
                s.tx_delay_factor = if cfg.tx_delay_factor.is_finite()
                    && (0.0..=TX_DELAY_FACTOR_MAX).contains(&cfg.tx_delay_factor)
                {
                    cfg.tx_delay_factor
                } else {
                    DEFAULT_TX_DELAY_FACTOR
                };
                s.direct_tx_delay_factor = if cfg.direct_tx_delay_factor.is_finite()
                    && (0.0..=TX_DELAY_FACTOR_MAX).contains(&cfg.direct_tx_delay_factor)
                {
                    cfg.direct_tx_delay_factor
                } else {
                    DEFAULT_DIRECT_TX_DELAY_FACTOR
                };
            } else {
                s.tx_delay_factor = DEFAULT_TX_DELAY_FACTOR;
                s.direct_tx_delay_factor = DEFAULT_DIRECT_TX_DELAY_FACTOR;
            }
        });

        crate::state::AUTOADD_SETTINGS.lock(|a| {
            *a.borrow_mut() = crate::types::AutoAddSettings {
                manual_add_contacts: if cfg.manual_add_contacts != 0 { 1 } else { 0 },
                config: cfg.autoadd_config,
                max_hops: cfg.autoadd_max_hops.min(64),
            };
        });

        crate::state::init_leds_disabled(cfg.ui_disabled_flags & 1 != 0);
        crate::state::init_buzzer_enabled(cfg.ui_disabled_flags & 2 == 0);
        crate::state::init_display_refresh_interval_secs(cfg.display_refresh_interval_secs);
        crate::state::init_persist_messages(cfg.persist_messages != 0);
        crate::state::set_tz_offset_hours(cfg.tz_offset_hours);
        crate::state::set_adc_multiplier(cfg.adc_multiplier);
        crate::state::set_ble_name(str_from_fixed(&cfg.ble_name));

        let gps_enabled = cfg.gps_flags & GPS_FLAG_ENABLED != 0;
        let first_fix_secs = if cfg.gps_flags & GPS_FLAG_FIRST_FIX_SET != 0 {
            cfg.gps_first_fix_timeout_secs
                .min(crate::gps::MAX_FIRST_FIX_TIMEOUT_SECS)
        } else {
            crate::gps::DEFAULT_FIRST_FIX_TIMEOUT_SECS
        };
        crate::gps::init_gps_config(gps_enabled, cfg.gps_period_secs, first_fix_secs);

        crate::state::update_prefs(|p| {
            p.scope_name = cfg.flood_scope_name;
            p.scope_key = cfg.flood_scope_key;
            p.advert_loc_policy = if cfg.advert_loc_policy <= 2 {
                cfg.advert_loc_policy
            } else {
                0
            };
            p.telemetry_mode_base = cfg.telemetry_mode_base.min(2);
            p.telemetry_mode_loc = cfg.telemetry_mode_loc.min(2);
            p.telemetry_mode_env = cfg.telemetry_mode_env.min(2);
            p.multi_acks = cfg.multi_acks.min(1);
        });

        BLE_PIN.store(
            if (100_000..=999_999).contains(&cfg.ble_pin) {
                cfg.ble_pin
            } else {
                DEFAULT_BLE_PIN
            },
            core::sync::atomic::Ordering::Relaxed,
        );

        let priv_key = if cfg.has_custom_key != 0 {
            CUSTOM_PRIV_KEY.lock(|k| *k.borrow_mut() = Some(cfg.custom_priv_key));
            Some(cfg.custom_priv_key)
        } else {
            None
        };

        info!("Storage: callsign '{}', channels and radio restored", name.as_str());
        (name, priv_key)
    } else {
        info!("Storage: No persistent config found; initializing defaults");
        crate::state::init_display_refresh_interval_secs(0);
        crate::state::init_persist_messages(false);
        crate::state::set_tz_offset_hours(0.0);
        crate::state::set_adc_multiplier(0.0);
        crate::state::set_ble_name("");
        crate::gps::init_gps_config(false, 0, crate::gps::DEFAULT_FIRST_FIX_TIMEOUT_SECS);
        BLE_PIN.store(DEFAULT_BLE_PIN, core::sync::atomic::Ordering::Relaxed);
        let mut name = String::<32>::new();
        let _ = name.push_str(default_name);
        NODE_CALLSIGN.lock(|c| *c.borrow_mut() = name.clone());
        DIRTY_CHANNELS.lock(|d| d.borrow_mut().iter_mut().for_each(|x| *x = true));
        // Persist the defaults (including all channel slots) on first boot.
        request_save_config();
        (name, None)
    }
}

fn assemble_settings() -> SettingsRecord {
    let callsign = NODE_CALLSIGN.lock(|c| fixed_str::<32>(c.borrow().as_str()));
    let ble_name = crate::state::BLE_NAME.lock(|n| fixed_str::<32>(n.borrow().as_str()));

    let radio = crate::state::RADIO_SETTINGS.lock(|r| *r.borrow());
    let mut radio_flags = RADIO_FLAG_TX_DELAYS_SET;
    if !radio.rx_boosted_gain {
        radio_flags |= RADIO_FLAG_RX_BOOST_DISABLED;
    }
    if !radio.cad_enabled {
        radio_flags |= RADIO_FLAG_CAD_DISABLED;
    }
    let mut gps_flags = GPS_FLAG_FIRST_FIX_SET;
    if crate::gps::saved_gps_enabled() {
        gps_flags |= GPS_FLAG_ENABLED;
    }

    let (has_custom_key, custom_priv_key) = CUSTOM_PRIV_KEY.lock(|k| {
        if let Some(key) = *k.borrow() {
            (1u8, key)
        } else {
            (0u8, [0u8; 64])
        }
    });

    let auto = crate::state::AUTOADD_SETTINGS.lock(|a| *a.borrow());
    let prefs = crate::state::prefs();

    SettingsRecord {
        magic: CONFIG_MAGIC,
        version: CONFIG_VERSION,
        callsign,
        custom_priv_key,
        has_custom_key,
        is_repeater: if radio.is_repeater { 1 } else { 0 },
        client_repeat: if radio.client_repeat { 1 } else { 0 },
        offgrid_home_freq: radio.offgrid_home_freq,
        radio_tx_power: radio.tx_power_dbm,
        radio_sf: radio.sf,
        radio_cr: radio.cr,
        path_hash_mode: radio.path_hash_mode,
        autoadd_config: auto.config,
        autoadd_max_hops: auto.max_hops,
        manual_add_contacts: auto.manual_add_contacts,
        ui_disabled_flags: (if crate::state::leds_disabled() { 1 } else { 0 })
            | (if crate::state::buzzer_enabled() { 0 } else { 2 }),
        rx_duty_cycle: if radio.rx_duty_cycle { 1 } else { 0 },
        airtime_factor_tenths: radio.airtime_factor_tenths,
        flood_scope_name: prefs.scope_name,
        flood_scope_key: prefs.scope_key,
        advert_loc_policy: prefs.advert_loc_policy,
        telemetry_mode_base: prefs.telemetry_mode_base,
        telemetry_mode_loc: prefs.telemetry_mode_loc,
        telemetry_mode_env: prefs.telemetry_mode_env,
        multi_acks: prefs.multi_acks,
        ble_pin: BLE_PIN.load(core::sync::atomic::Ordering::Relaxed),
        radio_freq_hz: radio.frequency_hz,
        radio_bw_khz: radio.bw_khz,
        display_refresh_interval_secs: crate::state::display_refresh_interval_secs(),
        persist_messages: if crate::state::persist_messages() { 1 } else { 0 },
        tz_offset_hours: crate::state::tz_offset_hours(),
        radio_flags,
        interference_threshold: radio.interference_threshold,
        agc_reset_interval_4s: radio.agc_reset_interval_4s,
        rx_delay_base: radio.rx_delay_base,
        tx_delay_factor: radio.tx_delay_factor,
        direct_tx_delay_factor: radio.direct_tx_delay_factor,
        adc_multiplier: crate::state::adc_multiplier(),
        ble_name,
        gps_flags,
        gps_period_secs: crate::gps::gps_period_secs(),
        gps_first_fix_timeout_secs: crate::gps::gps_first_fix_timeout_secs(),
    }
}

/// Append the current settings and any dirty channel records to the journal.
pub async fn save_config<F>(flash: &mut F, region: &Range<u32>)
where
    F: NorFlash + MultiwriteNorFlash,
    F::Error: defmt::Format,
{
    let settings = assemble_settings().encode();
    let settings_bytes: &[u8] = &settings;

    let mut buf = AlignedBuf::<SCRATCH_SIZE>::new();
    let mut map = open(flash, region);

    if let Err(e) = map
        .store_item(&mut buf.0, &SETTINGS_KEY, &settings_bytes)
        .await
    {
        error!("Storage: config settings store failed: {:?}", e);
        return;
    }

    let dirty = {
        let d = DIRTY_CHANNELS.lock(|c| *c.borrow());
        d
    };

    if dirty.iter().any(|d| *d) {
        let channels = crate::state::CHANNELS.lock(|c| *c.borrow());
        for i in 0..MAX_CHANNELS {
            if !dirty[i] {
                continue;
            }
            let ch = channels[i];
            let present = if ch.name[0] != 0 || ch.secret != [0u8; 16] {
                1
            } else {
                0
            };
            let rec = encode_channel_record(present, &ch);
            let bytes: &[u8] = &rec;
            let key = CHANNEL_KEY_BASE + i as u16;
            if let Err(e) = map.store_item(&mut buf.0, &key, &bytes).await {
                error!("Storage: config channel store failed: {:?}", e);
                return;
            }
        }
    }

    DIRTY_CHANNELS.lock(|c| c.borrow_mut().iter_mut().for_each(|d| *d = false));
    CONFIG_SAVES.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    info!("Storage: Configuration saved");
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn record_sizes_match_layout() {
        assert_eq!(SETTINGS_RECORD_SIZE, 260);
        assert_eq!(CHANNEL_RECORD_SIZE, 52);
    }

    #[test]
    fn settings_record_roundtrip_and_legacy_v1_layout() {
        let rec = SettingsRecord {
            magic: CONFIG_MAGIC,
            version: CONFIG_VERSION,
            callsign: fixed_str::<32>("NavNode"),
            custom_priv_key: [0x5A; 64],
            has_custom_key: 1,
            is_repeater: 0,
            client_repeat: 1,
            offgrid_home_freq: 910_525_000,
            radio_tx_power: -5,
            radio_sf: 7,
            radio_cr: 5,
            path_hash_mode: 2,
            autoadd_config: 3,
            autoadd_max_hops: 12,
            manual_add_contacts: 1,
            ui_disabled_flags: 2,
            rx_duty_cycle: 1,
            airtime_factor_tenths: 45,
            flood_scope_name: [0x11; 31],
            flood_scope_key: [0x22; 16],
            advert_loc_policy: 1,
            telemetry_mode_base: 2,
            telemetry_mode_loc: 1,
            telemetry_mode_env: 0,
            multi_acks: 1,
            ble_pin: 654_321,
            radio_freq_hz: 910_525_000,
            radio_bw_khz: 62_500,
            display_refresh_interval_secs: 300,
            persist_messages: 1,
            tz_offset_hours: -3.5, // UTC-3:30
            radio_flags: RADIO_FLAG_RX_BOOST_DISABLED | RADIO_FLAG_TX_DELAYS_SET,
            interference_threshold: 14,
            agc_reset_interval_4s: 15,
            rx_delay_base: 1.5,
            tx_delay_factor: 0.75,
            direct_tx_delay_factor: 0.25,
            adc_multiplier: 2.05,
            ble_name: fixed_str::<32>("CustomBLE"),
            gps_flags: GPS_FLAG_ENABLED | GPS_FLAG_FIRST_FIX_SET,
            gps_period_secs: 900,
            gps_first_fix_timeout_secs: 1800,
        };
        let bytes = rec.encode();
        assert_eq!(&bytes[0..4], &CONFIG_MAGIC.to_le_bytes());
        assert_eq!(&bytes[108..112], &910_525_000u32.to_le_bytes());
        assert_eq!(&bytes[176..180], &654_321u32.to_le_bytes());
        assert_eq!(&bytes[188..190], &300u16.to_le_bytes());
        assert_eq!(bytes[190], 1);
        assert_eq!(bytes[191], 0);
        assert_eq!(&bytes[192..196], &(-3.5f32).to_le_bytes());
        assert_eq!(bytes[248], GPS_FLAG_ENABLED | GPS_FLAG_FIRST_FIX_SET);
        assert_eq!(&bytes[252..256], &900u32.to_le_bytes());
        assert_eq!(&bytes[256..260], &1800u32.to_le_bytes());

        let decoded = SettingsRecord::decode(&bytes).expect("decode current");
        assert_eq!(decoded.offgrid_home_freq, 910_525_000);
        assert_eq!(decoded.radio_tx_power, -5);
        assert_eq!(decoded.ble_pin, 654_321);
        assert_eq!(decoded.radio_bw_khz, 62_500);
        assert_eq!(decoded.display_refresh_interval_secs, 300);
        assert_eq!(decoded.persist_messages, 1);
        assert_eq!(decoded.tz_offset_hours, -3.5);
        assert_eq!(
            decoded.radio_flags,
            RADIO_FLAG_RX_BOOST_DISABLED | RADIO_FLAG_TX_DELAYS_SET
        );
        assert_eq!(decoded.interference_threshold, 14);
        assert_eq!(decoded.agc_reset_interval_4s, 15);
        assert_eq!(decoded.rx_delay_base, 1.5);
        assert_eq!(decoded.tx_delay_factor, 0.75);
        assert_eq!(decoded.direct_tx_delay_factor, 0.25);
        assert_eq!(decoded.adc_multiplier, 2.05);
        assert_eq!(str_from_fixed(&decoded.ble_name), "CustomBLE");
        assert_eq!(decoded.gps_flags, GPS_FLAG_ENABLED | GPS_FLAG_FIRST_FIX_SET);
        assert_eq!(decoded.gps_period_secs, 900);
        assert_eq!(decoded.gps_first_fix_timeout_secs, 1800);

        // Legacy 248-byte records keep ble_name and zero-default GPS fields.
        let legacy_248 = SettingsRecord::decode(&bytes[..248]).expect("decode 248B");
        assert_eq!(str_from_fixed(&legacy_248.ble_name), "CustomBLE");
        assert_eq!(legacy_248.gps_flags, 0);
        assert_eq!(legacy_248.gps_period_secs, 0);
        assert_eq!(legacy_248.gps_first_fix_timeout_secs, 0);

        // Legacy 196-byte records keep tz_offset_hours and zero-default radio, ADC, and BLE name fields.
        let legacy_196 = SettingsRecord::decode(&bytes[..196]).expect("decode 196B");
        assert_eq!(legacy_196.tz_offset_hours, -3.5);
        assert_eq!(legacy_196.radio_flags, 0);
        assert_eq!(legacy_196.adc_multiplier, 0.0);
        assert_eq!(str_from_fixed(&legacy_196.ble_name), "");
        assert_eq!(legacy_196.gps_flags, 0);

        // Legacy 192-byte v1 records keep persist_messages and default tz_offset_hours to 0.0.
        let legacy_192 = SettingsRecord::decode(&bytes[..192]).expect("decode 192B v1");
        assert_eq!(legacy_192.persist_messages, 1);
        assert_eq!(legacy_192.tz_offset_hours, 0.0);

        // Legacy 188-byte v1 records decode with display_refresh_interval_secs == 0,
        // persist_messages == 0 (RAM-only default), and tz_offset_hours == 0.0 (UTC).
        let legacy = SettingsRecord::decode(&bytes[..LEGACY_SETTINGS_V1_SIZE]).expect("decode v1");
        assert_eq!(legacy.ble_pin, 654_321);
        assert_eq!(legacy.radio_bw_khz, 62_500);
        assert_eq!(legacy.display_refresh_interval_secs, 0);
        assert_eq!(legacy.persist_messages, 0);
        assert_eq!(legacy.tz_offset_hours, 0.0);
        assert_eq!(legacy.radio_flags, 0);

        let ch = ChannelData {
            name: fixed_str::<32>("#mesh"),
            secret: [0xAB; 16],
        };
        let ch_bytes = encode_channel_record(1, &ch);
        let (present, ch_dec) = decode_channel_record(&ch_bytes).expect("decode channel");
        assert!(present);
        assert_eq!(ch_dec.name, ch.name);
        assert_eq!(ch_dec.secret, ch.secret);
    }

    #[test]
    fn assemble_settings_ignores_transient_gps_on() {
        let _guard = crate::state::TEST_LOCK
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        crate::gps::reset_for_test();

        // User left GPS disabled, then triggered a one-shot acquisition (`gps once`).
        crate::gps::init_gps_config(false, 0, crate::gps::DEFAULT_FIRST_FIX_TIMEOUT_SECS);
        assert!(crate::gps::start_once(false).is_ok());
        assert!(crate::gps::gps_enabled());
        assert_eq!(assemble_settings().gps_flags & GPS_FLAG_ENABLED, 0);

        // Hardware switch rising edge enables runtime GPS without changing saved preference.
        crate::gps::reset_for_test();
        crate::gps::init_gps_config(false, 0, crate::gps::DEFAULT_FIRST_FIX_TIMEOUT_SECS);
        crate::gps::configure_hw_switch(true);
        assert!(!crate::gps::poll_hw_switch(false, 1_000));
        assert!(crate::gps::poll_hw_switch(true, 2_000));
        assert!(crate::gps::gps_enabled());
        assert_eq!(assemble_settings().gps_flags & GPS_FLAG_ENABLED, 0);

        // Explicit enable persists GPS_FLAG_ENABLED, and power-off teardown preserves it
        // while latching hardware off against concurrent switch/CLI re-enables.
        crate::gps::set_gps_enabled(true);
        assert_ne!(assemble_settings().gps_flags & GPS_FLAG_ENABLED, 0);
        crate::gps::power_off();
        assert!(!crate::gps::gps_enabled());
        assert!(!crate::gps::want_hw_on());
        assert_ne!(assemble_settings().gps_flags & GPS_FLAG_ENABLED, 0);
        crate::gps::set_gps_enabled(true);
        assert!(!crate::gps::want_hw_on());

        crate::gps::reset_for_test();
    }
}
