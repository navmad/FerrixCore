//! Text CLI shared by the USB sideband and `CMD_RUN_CLI_COMMAND`.
//!
//! The command table is platform independent. Output goes through
//! [`TextSink`]; persistence, radio stats and platform actions go through
//! [`CliHost`].

use core::fmt::Write;

use defmt::info;

use heapless::String;

use crate::command::{UsbCommand, USB_COMMAND_CHANNEL};
use crate::companion::protocol::{CompanionHost, CompanionNode};
use crate::state::*;
use crate::types::*;

/// Output sink for one CLI line.
#[allow(async_fn_in_trait)]
pub trait TextSink {
    async fn send(&mut self, data: &[u8]) -> Result<(), ()>;
}

/// Reply budget for `stats-*` commands that also exist in MeshCore
/// (`stats-core`, `stats-radio`, `stats-packets`), in bytes as the app receives
/// them, including the echoed `"XX|"` tag. Keeps Ferrix-specific fields from
/// growing replies that stock MeshCore tooling parses.
pub const MESHCORE_STATS_REPLY_MAX: usize = 176;

/// Reply budget for Ferrix-only `stats-*` commands: the largest
/// `PACKET_CLI_REPLY` body that fits one companion frame.
pub const FERRIX_STATS_REPLY_MAX: usize = crate::companion::framing::MAX_FRAME_PAYLOAD_SIZE - 1;

/// Collect CLI output into a bounded string for `PACKET_CLI_REPLY`.
pub struct TextBuffer<'a>(pub &'a mut String<256>);

impl TextSink for TextBuffer<'_> {
    async fn send(&mut self, data: &[u8]) -> Result<(), ()> {
        let text = core::str::from_utf8(data).map_err(|_| ())?;
        let avail = self.0.capacity() - self.0.len();
        if text.len() <= avail {
            let _ = self.0.push_str(text);
        } else {
            let mut end = avail;
            while end > 0 && !text.is_char_boundary(end) {
                end -= 1;
            }
            let _ = self.0.push_str(&text[..end]);
        }
        Ok(())
    }
}

/// Flash-wear counters shown by `stats-flash`.
pub struct StorageStats {
    pub contact_saves: u32,
    pub contact_erases: u32,
    pub message_records: u32,
    pub message_page_erases: u32,
    pub message_queued: u32,
    pub advert_records: u32,
    pub advert_erases: u32,
    pub config_saves: u32,
    pub config_erases: u32,
    /// Board uses external QSPI for contacts/messages.
    pub external_profile: bool,
    /// External flash is missing or unusable this session.
    pub external_unavailable: bool,
    /// External-store operations skipped because of the outage.
    pub external_drops: u32,
}

/// Transmit scheduler counters shown by `stats-tx`.
pub struct RadioStats {
    pub override_ms: u32,
    pub slot_ms: u32,
    pub used: u32,
    /// Queue-full drops: control, flood, background.
    pub queue_full: [u32; 3],
    /// DM ACK accounting: matched, unmatched, pending sends evicted.
    pub ack_stats: [u32; 3],
}

/// Live power regulator and low-frequency clock telemetry.
pub struct PowerClockStats {
    pub lfclk_config: &'static str,
    pub lfclk_running: bool,
    pub lfclk_src: &'static str,
    pub lfclkstat_raw: u32,
    pub dcdc_reg1_configured: bool,
    pub dcdc_reg1_active: bool,
    pub dcdc_reg0_active: bool,
    pub sd_dcdc_result: u32,
}

/// Board services used by the text CLI.
pub trait CliHost: CompanionHost {
    fn leds_disabled(&self) -> bool;
    fn set_leds_disabled(&self, disabled: bool);
    fn storage_stats(&self) -> StorageStats;
    fn radio_stats(&self) -> RadioStats;
    fn power_clock_stats(&self) -> Option<PowerClockStats> {
        None
    }
    /// Optional SoftDevice vector words `(w0, w1)` for `stats-ble` diagnostics
    /// when SoftDevice initialization fails.
    fn softdevice_vectors(&self) -> Option<(u32, u32)> {
        None
    }
    fn set_tx_slot_override(&self, ms: u32);
    fn clear_radio_stats(&self);
    fn advert_slots(&self) -> usize;
    fn reboot_to_bootloader(&self) -> !;
    fn reboot_to_ota_dfu(&self) -> !;
    /// Default board battery ADC multiplier (`0.0` if unsupported).
    fn default_adc_multiplier(&self) -> f32 {
        0.0
    }
    /// One-line board description for the `board` command.
    fn board_line(&self) -> &'static str;
}

/// Split an optional 2-character companion CLI tag prefix (`"XX|<cmd>"`) from
/// the command body.
pub(crate) fn split_cli_tag_prefix(line: &str) -> (&str, &str) {
    let trimmed = line.trim_start_matches(' ');
    if trimmed.len() > 4 && trimmed.as_bytes().get(2) == Some(&b'|') {
        (&trimmed[..3], &trimmed[3..])
    } else {
        ("", trimmed)
    }
}

/// Normalize a `PACKET_CLI_REPLY` buffer in place so `reply` does not hold a
/// second buffer across `.await` inside the Embassy task arena.
///
/// `body_start` is the byte offset immediately after any echoed `"XX|"` tag
/// prefix. Strips trailing `\r`/`\n` bytes and a leading `"  -> "` USB prompt.
pub(crate) fn normalize_cli_reply_in_place<const N: usize>(
    out: &mut String<N>,
    body_start: usize,
) {
    while out.len() > body_start && matches!(out.as_bytes().last(), Some(b'\r' | b'\n')) {
        out.pop();
    }
    const PROMPT: &str = "  -> ";
    if out
        .get(body_start..)
        .is_some_and(|rest| rest.starts_with(PROMPT))
    {
        let mut normalized = String::<N>::new();
        let _ = normalized.push_str(&out[..body_start]);
        let _ = normalized.push_str(&out[body_start + PROMPT.len()..]);
        *out = normalized;
    }
}

/// Write a string slice escaped for embedding inside a JSON string literal.
pub(crate) fn write_json_escaped<W: Write>(out: &mut W, s: &str) {
    for ch in s.chars() {
        match ch {
            '"' => {
                let _ = out.write_str("\\\"");
            }
            '\\' => {
                let _ = out.write_str("\\\\");
            }
            c if (c as u32) < 0x20 => {}
            c => {
                let _ = out.write_char(c);
            }
        }
    }
}

/// Parse a finite signed coordinate in `[-max_abs, max_abs]`.
pub(crate) fn parse_signed_coord(val: &str, max_abs: f32) -> Option<f32> {
    let v = val.trim().parse::<f32>().ok()?;
    if v.is_finite() && v >= -max_abs && v <= max_abs {
        Some(v)
    } else {
        None
    }
}

/// Run one local CLI line and collect its reply for `PACKET_CLI_REPLY`.
///
/// Supports the optional 2-character tag prefix (`"XX|<cmd>"`) used by
/// companion apps and strips the USB serial `"  -> "` prompt and trailing
/// `\r\n` so binary protocol parsers receive clean JSON / `> <value>` strings.
pub async fn reply(
    line: &str,
    node: &mut CompanionNode<'_>,
    host: &dyn CliHost,
    out: &mut String<256>,
) {
    let (tag_prefix, cmd) = split_cli_tag_prefix(line);
    let _ = out.push_str(tag_prefix);
    let body_start = out.len();

    let mut sink = TextBuffer(out);
    handle_text_cli(&mut sink, cmd, node, host, false).await;

    normalize_cli_reply_in_place(out, body_start);
}

/// - `910.525` (MHz, decimal)
/// - `910525` (kHz, integer)
/// - `910525000` (Hz)
/// - `910` (MHz)
pub(crate) fn parse_freq_hz(val: &str) -> Option<u32> {
    if val.contains('.') {
        let (int_part, frac_part) = val.split_once('.')?;
        let mhz: u32 = int_part.parse().ok()?;
        let mut frac = heapless::String::<6>::new();
        for c in frac_part.chars() {
            if !c.is_ascii_digit() || frac.len() == 6 {
                return None;
            }
            let _ = frac.push(c);
        }
        while frac.len() < 6 {
            let _ = frac.push('0');
        }
        let frac_num: u32 = frac.parse().ok()?;
        mhz.checked_mul(1_000_000)?.checked_add(frac_num)
    } else {
        let n: u32 = val.parse().ok()?;
        if n >= 100_000_000 {
            Some(n) // Hz
        } else if n >= 100_000 {
            Some(n.checked_mul(1000)?) // kHz
        } else if n >= 100 {
            Some(n.checked_mul(1_000_000)?) // MHz
        } else {
            None
        }
    }
}

/// Parse a bandwidth from the USB CLI. Accepts `62.5`, `62`, or `62500`.
fn parse_bw_khz(val: &str) -> Option<u32> {
    let val = val.trim_end_matches("kHz").trim_end_matches("k").trim();
    let exact = match val {
        "7.8" => Some(7),
        "10.4" => Some(10),
        "15.6" => Some(15),
        "20.8" => Some(20),
        "31.25" => Some(31),
        "41.67" => Some(41),
        "62.5" => Some(62),
        _ => None,
    };
    if exact.is_some() {
        return exact;
    }
    let n: u32 = val.parse().ok()?;
    // >= 7000 is Hz (62500 -> 62); smaller values are already kHz.
    let bw = if n >= 7_000 { n / 1000 } else { n };
    matches!(bw, 7 | 10 | 15 | 20 | 31 | 41 | 62 | 125 | 250 | 500).then_some(bw)
}

/// Parse a coding rate denominator: `5`, `4/5`, `6`, `4/6`, ...
fn parse_cr(val: &str) -> Option<u8> {
    match val.trim() {
        "5" | "4/5" => Some(5),
        "6" | "4/6" => Some(6),
        "7" | "4/7" => Some(7),
        "8" | "4/8" => Some(8),
        _ => None,
    }
}

/// Parse a decimal value into tenths (`9`, `9.0`, `2.5` -> 90, 90, 25).
fn parse_decimal_tenths(val: &str) -> Option<u16> {
    let val = val.trim().trim_end_matches('%').trim();
    let (int_s, frac_s) = match val.split_once('.') {
        Some((i, f)) => (i, Some(f)),
        None => (val, None),
    };
    let int: u16 = int_s.parse().ok()?;
    let frac: u16 = match frac_s {
        Some(f) if f.is_empty() => 0,
        Some(f) => {
            let b = *f.as_bytes().first()?;
            if !b.is_ascii_digit() {
                return None;
            }
            (b - b'0') as u16
        }
        None => 0,
    };
    Some(int.saturating_mul(10).saturating_add(frac))
}

/// Render a bandwidth with trailing zeros stripped: 62.5, 125, 250, 500, 31.25...
fn format_bw(bw_khz: u32) -> heapless::String<16> {
    let hz = crate::airtime::bw_khz_to_hz(bw_khz);
    let mut s = heapless::String::<16>::new();
    if hz % 1000 == 0 {
        let _ = write!(s, "{}", hz / 1000);
    } else if hz % 100 == 0 {
        let _ = write!(s, "{}.{}", hz / 1000, (hz % 1000) / 100);
    } else if hz % 10 == 0 {
        let _ = write!(s, "{}.{:02}", hz / 1000, (hz % 1000) / 10);
    } else {
        let _ = write!(s, "{}.{:03}", hz / 1000, hz % 1000);
    }
    s
}


#[inline]
fn hex_to_nibble(b: u8) -> u8 {
    match b {
        b'0'..=b'9' => b - b'0',
        b'a'..=b'f' => b - b'a' + 10,
        b'A'..=b'F' => b - b'A' + 10,
        _ => 0,
    }
}

#[inline]
fn hex_to_nibble_opt(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}


pub async fn handle_text_cli<W: TextSink>(
    sender: &mut W,
    cmd_line: &str,
    node: &mut CompanionNode<'_>,
    host: &dyn CliHost,
    echo: bool,
) {
    let trimmed = cmd_line.trim();
    if trimmed.is_empty() {
        return;
    }

    // Echo the command line back to the host terminal (interactive CLI only).
    if echo {
        let _ = sender.send(cmd_line.as_bytes()).await;
        let _ = sender.send(b"\r\n").await;
    }

    match trimmed {
        "contacts" | "get contacts" => {
            let count = DISCOVERED_CONTACTS.lock(|c| c.borrow().len());
            if count == 0 {
                let _ = sender
                    .send(b"  -> No contacts discovered yet (listening for adverts...)\r\n")
                    .await;
            } else {
                let mut hdr = heapless::String::<64>::new();
                let _ = write!(hdr, "  -> Discovered Contacts ({}):\r\n", count);
                let _ = sender.send(hdr.as_bytes()).await;
                let _ = sender
                    .send(b"  -> ID        TYPE  CALLSIGN        RSSI     SNR   LAT        LON        SEEN\r\n")
                    .await;
                for idx in 0..count {
                    let Some(c) = DISCOVERED_CONTACTS.lock(|c| c.borrow().get(idx).cloned()) else {
                        continue;
                    };
                    let ty = match c.contact_type {
                        2 => "RPT",
                        3 => "ROOM",
                        4 => "SENS",
                        _ => "CHAT",
                    };
                    let mut s = heapless::String::<128>::new();
                    let _ = write!(
                        s,
                        "  -> {:02x}{:02x}{:02x}{:02x}  {:<4}  {:<14}  {:>4}dBm  {:>3}dB  {:>10} {:>10}  {}s\r\n",
                        c.node_id[0], c.node_id[1], c.node_id[2], c.node_id[3],
                        ty,
                        c.callsign.as_str(),
                        c.rssi, c.snr, c.latitude, c.longitude, c.last_seen_epoch
                    );
                    let _ = sender.send(s.as_bytes()).await;
                }
            }
        }
        "clear contacts" => {
            DISCOVERED_CONTACTS.lock(|c| {
                c.borrow_mut().clear();
            });
            crate::ecdh::invalidate();
            crate::storage::contacts::queue_clear().await;
            let _ = sender.send(b"  -> OK (Contacts cleared)\r\n").await;
        }
        "messages" | "inbox" | "get messages" => {
            let total = MESSAGE_LOG.lock(|m| m.borrow().len());
            if total == 0 {
                let _ = sender.send(b"  -> No messages received yet\r\n").await;
            } else {
                let _ = sender.send(b"  -> === Recent Messages ===\r\n").await;
                // Stream in small chunks: a 256-entry clone would overflow the
                // CLI task stack.
                let mut start = 0usize;
                while start < total {
                    let mut chunk: heapless::Vec<InboxItem, 16> = heapless::Vec::new();
                    MESSAGE_LOG.lock(|m| {
                        let list = m.borrow();
                        if start >= list.len() {
                            return;
                        }
                        let end = (start + 16).min(list.len());
                        for msg in &list[start..end] {
                            let _ = chunk.push(msg.clone());
                        }
                    });
                    if chunk.is_empty() {
                        break;
                    }
                    for item in chunk.iter() {
                        let mut s = heapless::String::<320>::new();
                        match item {
                            InboxItem::Text(msg) => {
                                let mode = if msg.is_direct { "[DM]" } else { "[GRP]" };
                                let _ = write!(
                                    s,
                                    "  -> {} <{}> {}: {} (RSSI: {}dBm, SNR: {}dB)\r\n",
                                    mode,
                                    msg.sender.as_str(),
                                    msg.timestamp,
                                    msg.text.as_str(),
                                    msg.rssi,
                                    msg.snr
                                );
                            }
                            InboxItem::ChannelData(data) => {
                                let _ = write!(
                                    s,
                                    "  -> [DATA] ch {} type {} ({} bytes, SNR: {}dB)\r\n",
                                    data.channel_idx,
                                    data.data_type,
                                    data.data.len(),
                                    data.snr
                                );
                            }
                        }
                        let _ = sender.send(s.as_bytes()).await;
                    }
                    start += chunk.len();
                }
            }
        }
        "start ota" | "dfu ota" => {
            let _ = crate::storage::flush_pending().await;
            let _ = sender.send(b"  -> OK - rebooting to BLE OTA DFU\r\n").await;
            if USB_COMMAND_CHANNEL.try_send(UsbCommand::RebootToOtaDfu).is_err() {
                embassy_time::Timer::after_millis(100).await;
                host.reboot_to_ota_dfu();
            }
        }
        "start dfu" | "dfu" | "bootloader" => {
            let _ = crate::storage::flush_pending().await;
            let _ = sender.send(b"  -> Entering DFU bootloader...\r\n").await;
            embassy_time::Timer::after_millis(50).await;
            host.reboot_to_bootloader();
        }
        "reboot" => {
            let _ = crate::storage::flush_pending().await;
            let _ = sender.send(b"  -> Rebooting device...\r\n").await;
            embassy_time::Timer::after_millis(50).await;
            host.reboot();
        }
        "poweroff" | "shutdown" => {
            let _ = crate::storage::flush_pending().await;
            let _ = sender.send(b"  -> Powering off...\r\n").await;
            crate::command::request_power_off();
        }
        "save" => {
            host.request_save_config();
            let _ = crate::storage::flush_pending().await;
            let _ = sender.send(b"  -> OK (Config saved to flash)\r\n").await;
        }
        "help" => {
            let _ = sender.send(b"  -> Commands:\r\n  ->   Identity: get/set name, get/set ble.name, set pin, get role, get/set lat/lon, get/set prv.key, get public.key\r\n  ->   Radio:    get radio, set radio <freq>,<bw>,<sf>,<cr>, get/set freq/tx/sf/bw/cr/radio.rxgain/cad/int.thresh/agc.reset.interval/rxdelay/txdelay/direct.txdelay, get/set repeat, get/set rxduty, get/set af, get/set dutycycle, get/set path.hash.mode, stats-radio, stats-agc, agc-reset, stats-tx\r\n  ->   Mesh:     send <text>, msg <hex_id> <text>, messages, contacts, get/set autoadd, get/set multiacks, advert, advert.zerohop, get/set advert.loc, get/set time, get/set tz.offset, channels\r\n  ->   GPS:      gps, gps on/off, gps fix, gps once [-s], gps period [<dur>], gps firstfix [<dur>], gps sync, gps fix_stats, gps diag, gps advert [none|share|prefs], stats-gps\r\n  ->   System:   save, ver, board, get/set adc.multiplier, get/set leds, get/set buzzer/sound, get/set refresh.interval, get/set msg.persist, stats-core, stats-packets, stats-flash, stats-ble, stats-power, stats-wdt, clear stats/contacts/messages, start dfu, start ota, reboot, poweroff\r\n").await;
        }
        _ => {
            let mut out = heapless::String::<264>::new();
            let save_now = dispatch_sync_cli(trimmed, node, host, &mut out);
            if save_now {
                let _ = crate::storage::config::request_save_config_and_wait().await;
            }
            let _ = sender.send(out.as_bytes()).await;
        }
    }
}

/// Non-generic, non-async handler for single-line CLI commands.
///
/// Kept out of generic [`handle_text_cli`] so the command table compiles once
/// in flash rather than once per [`TextSink`] implementation.
/// Returns `true` when the caller should await `request_save_config_and_wait`.
#[inline(never)]
fn dispatch_sync_cli(
    trimmed: &str,
    node: &mut CompanionNode<'_>,
    host: &dyn CliHost,
    out: &mut heapless::String<264>,
) -> bool {
    let mut save_and_wait = false;

    match trimmed {
        "get name" | "name" => {
            let callsign = crate::state::NODE_CALLSIGN.lock(|c| c.borrow().clone());
            let _ = write!(out, "  -> > {}\r\n", callsign.as_str());
        }
        "get role" | "role" => {
            let _ = out.push_str("  -> > companion\r\n");
        }
        "get public.key" | "get public_key" | "public.key" | "get pubkey" => {
            let _ = out.push_str("  -> > ");
            for b in &node.public_key {
                let _ = write!(out, "{:02x}", b);
            }
            let _ = out.push_str("\r\n");
        }
        "get prv.key" | "get private_key" | "prv.key" => {
            let _ = out.push_str("  -> > ");
            for b in &node.private_key {
                let _ = write!(out, "{:02x}", b);
            }
            let _ = out.push_str("\r\n");
        }
        s if s.starts_with("set prv.key ") => {
            let hex_str = s[12..].trim();
            let valid_hex = hex_str.bytes().all(|b| b.is_ascii_hexdigit());
            if valid_hex && hex_str.len() == 128 {
                let mut key = [0u8; 64];
                for i in 0..64 {
                    let hi = hex_to_nibble(hex_str.as_bytes()[i * 2]);
                    let lo = hex_to_nibble(hex_str.as_bytes()[i * 2 + 1]);
                    key[i] = (hi << 4) | lo;
                }
                match meshcore_wire::identity::LocalIdentity::from_private(
                    node.callsign.as_str(),
                    &key,
                ) {
                    Some(id) => {
                        node.private_key = key;
                        node.public_key = *id.pub_key();
                        set_identity(*id.pub_key(), key);
                        host.set_custom_priv_key(key);
                        info!("Node expanded private & public key updated via CLI");
                        let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::SetPrivateKey(key));
                        let _ = out.push_str("  -> OK\r\n");
                    }
                    None => {
                        let _ = out.push_str("  -> Error, reserved public key\r\n");
                    }
                }
            } else if valid_hex && hex_str.len() == 64 {
                let mut seed = [0u8; 32];
                for i in 0..32 {
                    let hi = hex_to_nibble(hex_str.as_bytes()[i * 2]);
                    let lo = hex_to_nibble(hex_str.as_bytes()[i * 2 + 1]);
                    seed[i] = (hi << 4) | lo;
                }
                let id = meshcore_wire::identity::LocalIdentity::from_seed(
                    node.callsign.as_str(),
                    &seed,
                );
                let key = id.private_key_bytes();
                node.private_key = key;
                node.public_key = *id.pub_key();
                set_identity(*id.pub_key(), key);
                host.set_custom_priv_key(key);
                info!("Node seed imported and expanded; public key updated via CLI");
                let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::SetPrivateKey(key));
                let _ = out.push_str("  -> OK\r\n");
            } else {
                let _ = out.push_str("  -> Error, expected 64 or 128 hex chars\r\n");
            }
        }
        "set name" => {
            let _ = out.push_str("  -> Error, bad chars\r\n");
        }
        s if s.starts_with("set name ") || s.starts_with("name ") => {
            let new_name = s
                .strip_prefix("set name ")
                .or_else(|| s.strip_prefix("name "))
                .unwrap_or("")
                .trim();

            if is_valid_name(new_name) {
                host.set_callsign(new_name);
                node.callsign.clear();
                let _ = node.callsign.push_str(new_name);
                info!("Node callsign updated to: {}", new_name);
                let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::SetName(node.callsign.clone()));
                let _ = out.push_str("  -> OK\r\n");
            } else {
                let _ = out.push_str("  -> Error, bad chars\r\n");
            }
        }
        "get ble.name" => {
            let custom = crate::state::ble_name();
            if !custom.is_empty() {
                let _ = write!(out, "> {}\r\n", custom.as_str());
            } else {
                let callsign = crate::state::NODE_CALLSIGN.lock(|c| c.borrow().clone());
                let _ = write!(out, "> MeshCore-{}\r\n", callsign.as_str());
            }
        }
        "set ble.name" => {
            crate::state::set_ble_name("");
            host.request_save_config();
            let callsign = crate::state::NODE_CALLSIGN.lock(|c| c.borrow().clone());
            let _ = write!(
                out,
                "> BLE name reset to MeshCore-{} (reboot to apply)\r\n",
                callsign.as_str()
            );
        }
        s if s.starts_with("set ble.name ") => {
            let new_name = s["set ble.name ".len()..].trim();
            if new_name.len() > crate::state::BLE_NAME_MAX {
                let _ = write!(
                    out,
                    "Error: max {} bytes\r\n",
                    crate::state::BLE_NAME_MAX
                );
            } else if is_valid_name(new_name) {
                crate::state::set_ble_name(new_name);
                host.request_save_config();
                let _ = write!(out, "> BLE name is now {} (reboot to apply)\r\n", new_name);
            } else {
                let _ = out.push_str("Error, bad chars\r\n");
            }
        }
        s if s.starts_with("set pin ") => {
            let arg = s["set pin ".len()..].trim();
            match arg.parse::<u32>() {
                Ok(raw) if raw == 0 || (100_000..=999_999).contains(&raw) => {
                    // Zero resets to the default static passkey rather than
                    // programming an unusable all-zero passkey.
                    let pin = if raw == 0 {
                        crate::state::DEFAULT_BLE_PIN
                    } else {
                        raw
                    };
                    save_and_wait = crate::state::BLE_PIN
                        .swap(pin, core::sync::atomic::Ordering::Relaxed)
                        != pin;
                    let _ = write!(out, "> pin is now {:06} (reboot to apply)\r\n", pin);
                }
                _ => {
                    let _ = out.push_str("Error: pin must be 0 or 100000-999999\r\n");
                }
            }
        }
        "get adc.multiplier" => {
            let override_mult = crate::state::adc_multiplier();
            let mult = if override_mult > 0.0 {
                override_mult
            } else {
                host.default_adc_multiplier()
            };
            if mult <= 0.0 {
                let _ = out.push_str("Error: unsupported\r\n");
            } else {
                let _ = write!(out, "> {:.3}\r\n", mult);
            }
        }
        s if s.starts_with("set adc.multiplier ") => {
            let arg = s["set adc.multiplier ".len()..].trim();
            if host.default_adc_multiplier() <= 0.0 {
                let _ = out.push_str("Error: unsupported\r\n");
            } else {
                match arg
                    .parse::<f32>()
                    .ok()
                    .filter(|v| v.is_finite() && (0.0..=crate::state::ADC_MULTIPLIER_MAX).contains(v))
                {
                    Some(mult) => {
                        crate::state::set_adc_multiplier(mult);
                        host.request_save_config();
                        if mult == 0.0 {
                            let _ = out.push_str("OK - using default board multiplier\r\n");
                        } else {
                            let _ = write!(out, "OK - multiplier set to {:.3}\r\n", mult);
                        }
                    }
                    None => {
                        let _ = out.push_str("Error, must be from 0 to 10\r\n");
                    }
                }
            }
        }
        "ver" => {
            let _ = write!(out, "  -> {}\r\n", crate::version::FIRMWARE_VERSION);
        }
        "board" => {
            let _ = write!(out, "  -> {}\r\n", host.board_line());
        }
        "get freq" => {
            let f = RADIO_SETTINGS.lock(|r| r.borrow().frequency_hz);
            let _ = write!(out, "> {:.3}\r\n", f as f32 / 1_000_000.0);
        }
        "get radio" | "radio" => {
            let (f, sf, bw, cr) = RADIO_SETTINGS.lock(|r| {
                let cfg = r.borrow();
                (cfg.frequency_hz, cfg.sf, cfg.bw_khz, cfg.cr)
            });
            let bw_str = format_bw(bw);
            let _ = write!(out, "> {:.3},{},{},{}\r\n", f as f32 / 1_000_000.0, bw_str.as_str(), sf, cr);
        }
        s if s == "set radio" || s.starts_with("set radio ") => {
            let arg = s["set radio".len()..].trim();
            let parsed = if arg.eq_ignore_ascii_case("default") {
                Some((910_525_000u32, 62u32, 7u8, 5u8))
            } else if arg.is_empty() {
                None
            } else {
                let mut parts = arg
                    .split(|c: char| c == ',' || c.is_whitespace())
                    .filter(|p| !p.is_empty());
                match (parts.next(), parts.next(), parts.next(), parts.next(), parts.next()) {
                    (Some(f), Some(b), Some(sf), Some(cr), None) => {
                        match (parse_freq_hz(f), parse_bw_khz(b), sf.parse::<u8>().ok(), parse_cr(cr)) {
                            (Some(freq), Some(bw), Some(sf), Some(cr))
                                if (5..=12).contains(&sf) =>
                            {
                                Some((freq, bw, sf, cr))
                            }
                            _ => None,
                        }
                    }
                    _ => None,
                }
            };

            match parsed {
                Some((freq, bw, sf, cr)) if (150_000_000..=960_000_000).contains(&freq) => {
                    RADIO_SETTINGS.lock(|r| {
                        let mut st = r.borrow_mut();
                        st.frequency_hz = freq;
                        st.bw_khz = bw;
                        st.sf = sf;
                        st.cr = cr;
                        st.offgrid_home_freq = 0;
                        if !is_offgrid_freq_hz(freq) {
                            st.client_repeat = false;
                        }
                    });
                    host.request_save_config();
                    let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::SetRadio {
                        frequency_hz: freq,
                        bw_khz: bw,
                        sf,
                        cr,
                    });
                    let bw_str = format_bw(bw);
                    let _ = write!(
                        out,
                        "OK - {:.3},{},{},{}\r\n",
                        freq as f32 / 1_000_000.0,
                        bw_str.as_str(),
                        sf,
                        cr
                    );
                }
                _ => {
                    let _ = out.push_str(
                        "Error: freq 150-960, bw 7-500, sf 5-12, cr 5-8, or default\r\n",
                    );
                }
            }
        }
        s if s.starts_with("set freq ") => {
            let val = s[9..].trim();
            if let Some(f) = parse_freq_hz(val) {
                if (150_000_000..=960_000_000).contains(&f) {
                    RADIO_SETTINGS.lock(|r| {
                        r.borrow_mut().frequency_hz = f;
                    });
                    host.request_save_config();
                    let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::SetFrequency(f));
                    let _ = write!(out, "OK - {:.3}\r\n", f as f32 / 1_000_000.0);
                } else {
                    let _ = out.push_str("Error: frequency out of range (150-960 MHz)\r\n");
                }
            } else {
                let _ = out.push_str("Error: invalid frequency format\r\n");
            }
        }
        "get tx" => {
            let tx = RADIO_SETTINGS.lock(|r| r.borrow().tx_power_dbm);
            let _ = write!(out, "> {}\r\n", tx);
        }
        s if s.starts_with("set tx ") => {
            if let Ok(tx) = s[7..].trim().parse::<i8>() {
                if (-9..=22).contains(&tx) {
                    RADIO_SETTINGS.lock(|r| {
                        r.borrow_mut().tx_power_dbm = tx;
                    });
                    host.request_save_config();
                    let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::SetTxPower(tx));
                    let _ = write!(out, "OK - tx power={} dBm\r\n", tx);
                } else {
                    let _ = out.push_str("Error: TX power must be between -9 and 22 dBm\r\n");
                }
            } else {
                let _ = out.push_str("Error: invalid TX power number\r\n");
            }
        }
        "get sf" => {
            let sf = RADIO_SETTINGS.lock(|r| r.borrow().sf);
            let _ = write!(out, "> {}\r\n", sf);
        }
        s if s.starts_with("set sf ") => {
            let val = s[7..].trim().trim_start_matches("sf").trim_start_matches("SF");
            if let Ok(sf) = val.parse::<u8>() {
                if (5..=12).contains(&sf) {
                    RADIO_SETTINGS.lock(|r| {
                        r.borrow_mut().sf = sf;
                    });
                    host.request_save_config();
                    let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::SetSpreadingFactor(sf));
                    let _ = write!(out, "OK - {}\r\n", sf);
                } else {
                    let _ = out.push_str("Error: SF must be between 5 and 12\r\n");
                }
            } else {
                let _ = out.push_str("Error: invalid SF\r\n");
            }
        }
        "get bw" => {
            let bw = RADIO_SETTINGS.lock(|r| r.borrow().bw_khz);
            let bw_str = format_bw(bw);
            let _ = write!(out, "> {}\r\n", bw_str.as_str());
        }
        s if s.starts_with("set bw ") => {
            let val = s[7..].trim();
            if let Some(bw) = parse_bw_khz(val) {
                RADIO_SETTINGS.lock(|r| {
                    r.borrow_mut().bw_khz = bw;
                });
                host.request_save_config();
                let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::SetBandwidth(bw));
                let bw_str = format_bw(bw);
                let _ = write!(out, "OK - {}\r\n", bw_str.as_str());
            } else {
                let _ = out.push_str("Error: supported BW are 7.8, 10.4, 15.6, 20.8, 31.25, 41.67, 62.5, 125, 250, 500 kHz (or Hz)\r\n");
            }
        }
        "get cr" => {
            let cr = RADIO_SETTINGS.lock(|r| r.borrow().cr);
            let _ = write!(out, "> {}\r\n", cr);
        }
        s if s.starts_with("set cr ") => {
            let val = s[7..].trim();
            if let Some(cr) = parse_cr(val) {
                RADIO_SETTINGS.lock(|r| {
                    r.borrow_mut().cr = cr;
                });
                host.request_save_config();
                let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::SetCodingRate(cr));
                let _ = write!(out, "OK - 4/{}\r\n", cr);
            } else {
                let _ = out.push_str("Error: supported CR values are 4/5, 4/6, 4/7, 4/8\r\n");
            }
        }
        "get path.hash.mode" | "get hash-mode" | "get hash-size" => {
            let mode = RADIO_SETTINGS.lock(|r| r.borrow().path_hash_mode);
            let _ = write!(out, "> {}\r\n", mode);
        }
        s if s.starts_with("set path.hash.mode ") || s.starts_with("set hash-mode ") => {
            let val_str = s.split_whitespace().last().unwrap_or("");
            if let Ok(mode) = val_str.parse::<u8>() {
                if mode <= 2 {
                    RADIO_SETTINGS.lock(|r| {
                        r.borrow_mut().path_hash_mode = mode;
                    });
                    host.request_save_config();
                    let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::SetPathHashMode(mode));
                    let _ = out.push_str("OK\r\n");
                } else {
                    let _ = out.push_str("Error: path.hash.mode must be 0, 1 or 2\r\n");
                }
            } else {
                let _ = out.push_str("  -> Error: invalid number\r\n");
            }
        }
        s if s.starts_with("set hash-size ") => {
            let val_str = s.split_whitespace().last().unwrap_or("");
            if let Ok(size) = val_str.parse::<u8>() {
                if (1..=3).contains(&size) {
                    let mode = size - 1;
                    RADIO_SETTINGS.lock(|r| {
                        r.borrow_mut().path_hash_mode = mode;
                    });
                    host.request_save_config();
                    let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::SetPathHashMode(mode));
                    let _ = out.push_str("OK\r\n");
                } else {
                    let _ = out.push_str("Error: hash-size must be 1, 2 or 3 bytes\r\n");
                }
            } else {
                let _ = out.push_str("  -> Error: invalid number\r\n");
            }
        }
        "get sound" | "get buzzer" => {
            let on = crate::state::buzzer_enabled();
            let _ = write!(out, "> {}\r\n", if on { "on" } else { "off" });
        }
        s if s.starts_with("set buzzer ") => {
            let val = s["set buzzer ".len()..].trim();
            let on = matches!(val, "on" | "1" | "true");
            let off = matches!(val, "off" | "0" | "false");
            if on || off {
                crate::state::set_buzzer_enabled(on);
                host.request_save_config();
                let _ = out.push_str("OK\r\n");
            } else {
                let _ = out.push_str("Error: state must be on or off\r\n");
            }
        }
        s if s.starts_with("set sound ") => {
            let val = s["set sound ".len()..].trim();
            let on = matches!(val, "on" | "1" | "true");
            let off = matches!(val, "off" | "0" | "false");
            if !on && !off {
                let _ = out.push_str("Error: must be on or off\r\n");
            } else {
                crate::state::set_buzzer_enabled(on);
                host.request_save_config();
                let _ = out.push_str(if on {
                    "OK - sound is now ON\r\n"
                } else {
                    "OK - sound is now OFF\r\n"
                });
            }
        }
        "get radio.rxgain" => {
            let on = RADIO_SETTINGS.lock(|r| r.borrow().rx_boosted_gain);
            let _ = write!(out, "> {}\r\n", if on { "on" } else { "off" });
        }
        s if s.starts_with("set radio.rxgain ") => {
            let val = s["set radio.rxgain ".len()..].trim();
            let enabled = val.starts_with("on");
            RADIO_SETTINGS.lock(|r| r.borrow_mut().rx_boosted_gain = enabled);
            host.request_save_config();
            host.request_radio_config();
            let _ = out.push_str("OK\r\n");
        }
        "get cad" => {
            let on = RADIO_SETTINGS.lock(|r| r.borrow().cad_enabled);
            let _ = write!(out, "> {}\r\n", if on { "on" } else { "off" });
        }
        s if s.starts_with("set cad ") => {
            let val = s["set cad ".len()..].trim();
            let enabled = val.starts_with("on");
            RADIO_SETTINGS.lock(|r| r.borrow_mut().cad_enabled = enabled);
            host.request_save_config();
            host.request_radio_config();
            let _ = out.push_str("OK\r\n");
        }
        "get int.thresh" => {
            let thresh = RADIO_SETTINGS.lock(|r| r.borrow().interference_threshold);
            let _ = write!(out, "> {}\r\n", thresh);
        }
        s if s.starts_with("set int.thresh ") => {
            let val = s["set int.thresh ".len()..].trim();
            let thresh = val.parse::<i32>().unwrap_or(0).clamp(0, 255) as u8;
            RADIO_SETTINGS.lock(|r| r.borrow_mut().interference_threshold = thresh);
            host.request_save_config();
            let _ = out.push_str("OK\r\n");
        }
        "get agc.reset.interval" => {
            let secs = RADIO_SETTINGS.lock(|r| (r.borrow().agc_reset_interval_4s as u16) * 4);
            let _ = write!(out, "> {}\r\n", secs);
        }
        s if s.starts_with("set agc.reset.interval ") => {
            let val = s["set agc.reset.interval ".len()..].trim();
            let secs = val.parse::<i32>().unwrap_or(0).clamp(0, 255 * 4) as u16;
            let units = (secs / 4) as u8;
            RADIO_SETTINGS.lock(|r| r.borrow_mut().agc_reset_interval_4s = units);
            host.request_radio_config();
            host.request_save_config();
            let _ = write!(out, "OK - interval rounded to {}\r\n", (units as u16) * 4);
        }
        "get rxdelay" => {
            let d = RADIO_SETTINGS.lock(|r| r.borrow().rx_delay_base);
            let _ = write!(out, "> {:.2}\r\n", d);
        }
        s if s.starts_with("set rxdelay ") => {
            let val = s["set rxdelay ".len()..].trim();
            match val
                .parse::<f32>()
                .ok()
                .filter(|v| v.is_finite() && (0.0..=crate::state::RX_DELAY_BASE_MAX).contains(v))
            {
                Some(d) => {
                    RADIO_SETTINGS.lock(|r| r.borrow_mut().rx_delay_base = d);
                    node.rx_delay_ms = (d * 1000.0 + 0.5) as u32;
                    host.request_save_config();
                    let _ = out.push_str("OK\r\n");
                }
                None => {
                    let _ = out.push_str("Error, must be 0-20\r\n");
                }
            }
        }
        "get txdelay" => {
            let d = RADIO_SETTINGS.lock(|r| r.borrow().tx_delay_factor);
            let _ = write!(out, "> {:.2}\r\n", d);
        }
        s if s.starts_with("set txdelay ") => {
            let val = s["set txdelay ".len()..].trim();
            match val
                .parse::<f32>()
                .ok()
                .filter(|v| v.is_finite() && (0.0..=crate::state::TX_DELAY_FACTOR_MAX).contains(v))
            {
                Some(d) => {
                    RADIO_SETTINGS.lock(|r| r.borrow_mut().tx_delay_factor = d);
                    host.request_radio_config();
                    host.request_save_config();
                    let _ = out.push_str("OK\r\n");
                }
                None => {
                    let _ = out.push_str("Error, must be 0-2\r\n");
                }
            }
        }
        "get direct.txdelay" => {
            let d = RADIO_SETTINGS.lock(|r| r.borrow().direct_tx_delay_factor);
            let _ = write!(out, "> {:.2}\r\n", d);
        }
        s if s.starts_with("set direct.txdelay ") => {
            let val = s["set direct.txdelay ".len()..].trim();
            match val
                .parse::<f32>()
                .ok()
                .filter(|v| v.is_finite() && (0.0..=crate::state::TX_DELAY_FACTOR_MAX).contains(v))
            {
                Some(d) => {
                    RADIO_SETTINGS.lock(|r| r.borrow_mut().direct_tx_delay_factor = d);
                    host.request_save_config();
                    let _ = out.push_str("OK\r\n");
                }
                None => {
                    let _ = out.push_str("Error, must be 0-2\r\n");
                }
            }
        }
        "get refresh.interval" | "get display.refresh" => {
            let secs = crate::state::display_refresh_interval_secs();
            if secs == 0 {
                let _ = out.push_str("  -> > 0 (on update)\r\n");
            } else {
                let _ = write!(out, "  -> > {} s\r\n", secs);
            }
        }
        s if s.starts_with("set refresh.interval ") || s.starts_with("set display.refresh ") => {
            let val = s.rsplit_once(' ').map(|(_, v)| v.trim()).unwrap_or("");
            match val.parse::<u16>() {
                Ok(secs) if crate::state::set_display_refresh_interval_secs(secs) => {
                    host.request_save_config();
                    if secs == 0 {
                        let _ = out.push_str("  -> OK (refresh on update)\r\n");
                    } else {
                        let _ = write!(out, "  -> OK (refresh every {} s)\r\n", secs);
                    }
                }
                _ => {
                    let _ = out.push_str("  -> Error: expected 0 (on update) or 300..=3600 seconds\r\n");
                }
            }
        }
        "get multiacks" | "get multi.acks" => {
            let val = crate::state::prefs().multi_acks.min(1);
            node.multi_acks = val;
            let _ = write!(out, "> {}\r\n", val);
        }
        s if s.starts_with("set multiacks ") || s.starts_with("set multi.acks ") => {
            let val = s.rsplit_once(' ').map(|(_, v)| v.trim()).unwrap_or("");
            let parsed = if matches!(val, "on" | "1" | "true") {
                Some(1u8)
            } else if matches!(val, "off" | "0" | "false") {
                Some(0u8)
            } else {
                None
            };
            match parsed {
                Some(v) => {
                    node.multi_acks = v;
                    crate::state::update_prefs(|p| p.multi_acks = v);
                    host.request_save_config();
                    let _ = out.push_str(if v != 0 {
                        "OK - multiacks is now ON\r\n"
                    } else {
                        "OK - multiacks is now OFF\r\n"
                    });
                }
                None => {
                    let _ = out.push_str("Error: must be 0/1 or on/off\r\n");
                }
            }
        }
        "get repeat" => {
            let on = crate::state::offgrid_active();
            let _ = write!(out, "> {}\r\n", if on { "on" } else { "off" });
        }
        s if s.starts_with("set repeat ") => {
            let val = s[11..].trim();
            let on = matches!(val, "on" | "1" | "true");
            let off = matches!(val, "off" | "0" | "false");
            if !on && !off {
                let _ = out.push_str("Error: must be on or off\r\n");
            } else {
                let change = crate::state::offgrid_set(on);
                if change.no_band {
                    let _ = out.push_str("Error: no off-grid frequency in this band\r\n");
                } else {
                    if change.changed {
                        host.request_save_config();
                    }
                    if change.freq_changed {
                        host.request_radio_config();
                    }
                    let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::SetRepeat(
                        crate::state::forwarding_enabled(),
                    ));
                    let _ = out.push_str(if on {
                        "OK - repeat is now ON\r\n"
                    } else {
                        "OK - repeat is now OFF\r\n"
                    });
                }
            }
        }
        s if s.starts_with("send ") => {
            let msg = s[5..].trim();
            if msg.is_empty() {
                let _ = out.push_str("  -> Error: message cannot be empty\r\n");
            } else {
                let mut s_msg = heapless::String::<160>::new();
                let _ = s_msg.push_str(msg);
                let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::SendGroupText {
                    channel_idx: 0,
                    timestamp: get_device_time(),
                    text: s_msg,
                });
                RADIO_TELEMETRY.lock(|t| {
                    let mut tel = t.borrow_mut();
                    tel.tx_beacons = tel.tx_beacons.saturating_add(1);
                });
                let _ = out.push_str("  -> OK (Group message broadcast queued)\r\n");
            }
        }
        s if s.starts_with("msg ") => {
            let rest = s[4..].trim();
            if let Some(space_idx) = rest.find(' ') {
                let hex_str = &rest[..space_idx];
                let msg = rest[space_idx + 1..].trim();
                if hex_str.len() == 8 {
                    let mut dest = [0u8; 4];
                    let mut valid = true;
                    for i in 0..4 {
                        if let (Some(hi), Some(lo)) = (
                            hex_to_nibble_opt(hex_str.as_bytes()[i * 2]),
                            hex_to_nibble_opt(hex_str.as_bytes()[i * 2 + 1]),
                        ) {
                            dest[i] = (hi << 4) | lo;
                        } else {
                            valid = false;
                            break;
                        }
                    }
                    if valid && !msg.is_empty() {
                        let prefix = DISCOVERED_CONTACTS.lock(|c| {
                            c.borrow()
                                .iter()
                                .find(|ct| &ct.pub_key[..4] == &dest[..])
                                .map(|ct| {
                                    let mut p = [0u8; 6];
                                    p.copy_from_slice(&ct.pub_key[..6]);
                                    p
                                })
                        });
                        match prefix {
                            Some(dest_prefix) => {
                                let mut s_msg = heapless::String::<160>::new();
                                if s_msg.push_str(msg).is_ok() {
                                    let _ = USB_COMMAND_CHANNEL.try_send(
                                        UsbCommand::SendDirectText {
                                            dest_prefix,
                                            timestamp: get_device_time(),
                                            txt_type: 0,
                                            attempt: 0,
                                            text: s_msg,
                                        },
                                    );
                                    RADIO_TELEMETRY.lock(|t| {
                                        let mut tel = t.borrow_mut();
                                        tel.tx_beacons = tel.tx_beacons.saturating_add(1);
                                    });
                                    let _ = write!(
                                        out,
                                        "  -> OK (Direct message queued to {})\r\n",
                                        hex_str
                                    );
                                } else {
                                    let _ = out.push_str("  -> Error: message exceeds 160 bytes\r\n");
                                }
                            }
                            None => {
                                let _ = out.push_str("  -> Error: no contact with that 4-byte hash\r\n");
                            }
                        }
                    } else {
                        let _ = out.push_str("  -> Error: invalid hex ID or empty text\r\n");
                    }
                } else {
                    let _ = out.push_str("  -> Error: target ID must be 8 hex characters (4 bytes)\r\n");
                }
            } else {
                let _ = out.push_str("  -> Usage: msg <8-hex-id> <message>\r\n");
            }
        }
        "get leds" => {
            let _ = write!(out, "  -> > {}\r\n", if host.leds_disabled() { "off" } else { "on" });
        }
        "set leds on" | "set leds off" => {
            let disabled = trimmed == "set leds off";
            host.set_leds_disabled(disabled);
            let _ = out.push_str(if disabled {
                "  -> OK (LEDs off)\r\n"
            } else {
                "  -> OK (LEDs on)\r\n"
            });
        }
        "get rxduty" | "get rx.duty" => {
            let on = RADIO_SETTINGS.lock(|r| r.borrow().rx_duty_cycle);
            let _ = write!(out, "  -> > {}\r\n", if on { "on" } else { "off" });
        }
        "set rxduty on" | "set rxduty off" => {
            let on = trimmed == "set rxduty on";
            RADIO_SETTINGS.lock(|r| r.borrow_mut().rx_duty_cycle = on);
            host.request_save_config();
            host.request_radio_config();
            let _ = out.push_str(if on {
                "  -> OK (RX duty cycle on)\r\n"
            } else {
                "  -> OK (RX duty cycle off)\r\n"
            });
        }
        "get msg.persist" | "get msgpersist" => {
            let on = crate::state::persist_messages();
            let _ = write!(out, "  -> > {}\r\n", if on { "on" } else { "off" });
        }
        s if s.starts_with("set msg.persist ") || s.starts_with("set msgpersist ") => {
            let val = s.rsplit_once(' ').map(|(_, v)| v.trim()).unwrap_or("");
            let on = val.eq_ignore_ascii_case("on")
                || val == "1"
                || val.eq_ignore_ascii_case("true");
            let off = val.eq_ignore_ascii_case("off")
                || val == "0"
                || val.eq_ignore_ascii_case("false");
            if !on && !off {
                let _ = out.push_str("  -> Error: must be on or off\r\n");
            } else {
                save_and_wait = crate::storage::messages::set_persist_messages(on);
                let _ = out.push_str(if on {
                    "  -> OK (message persistence on)\r\n"
                } else {
                    "  -> OK (message persistence off)\r\n"
                });
            }
        }
        "get af" => {
            let af = RADIO_SETTINGS.lock(|r| r.borrow().airtime_factor_tenths);
            let _ = write!(out, "  -> > {}.{:02}\r\n", af / 10, af % 10);
        }
        s if s.starts_with("set af ") => {
            if let Some(af) = parse_decimal_tenths(&s[7..]).map(|v| v.min(90) as u8) {
                RADIO_SETTINGS.lock(|r| r.borrow_mut().airtime_factor_tenths = af);
                host.request_save_config();
                let _ = write!(out, "  -> OK - af={}.{:02}\r\n", af / 10, af % 10);
            } else {
                let _ = out.push_str("Error: af must be between 0 and 9\r\n");
            }
        }
        "get dutycycle" | "get duty" => {
            let af = RADIO_SETTINGS.lock(|r| r.borrow().airtime_factor_tenths) as u32;
            let duty_x10 = 10_000 / (af + 10);
            let _ = write!(out, "  -> > {}.{}%\r\n", duty_x10 / 10, duty_x10 % 10);
        }
        s if s.starts_with("set dutycycle ") || s.starts_with("set duty ") => {
            let arg = s
                .strip_prefix("set dutycycle ")
                .or_else(|| s.strip_prefix("set duty "))
                .unwrap_or("")
                .trim();
            if let Some(dc_x10) = parse_decimal_tenths(arg) {
                let dc_x10 = dc_x10.clamp(100, 1000);
                let af = if dc_x10 <= 100 {
                    90u8
                } else {
                    ((10_000 / dc_x10 as u32) - 10).min(90) as u8
                };
                RADIO_SETTINGS.lock(|r| r.borrow_mut().airtime_factor_tenths = af);
                host.request_save_config();
                let duty_x10 = 10_000 / (af as u32 + 10);
                let _ = write!(
                    out,
                    "  -> OK - dutycycle={}.{}%\r\n",
                    duty_x10 / 10,
                    duty_x10 % 10
                );
            } else {
                let _ = out.push_str("Error: dutycycle must be 10-100%\r\n");
            }
        }
        "get autoadd" | "get auto-add" => {
            let a = AUTOADD_SETTINGS.lock(|x| *x.borrow());
            let enabled = (a.manual_add_contacts & 1) == 0 || a.config != 0;
            let mode = if (a.manual_add_contacts & 1) == 0 { "all" } else { "types" };
            let _ = write!(
                out,
                "  -> auto-add: {} (mode={}, config=0x{:02X}, max_hops={})\r\n",
                if enabled { "on" } else { "off" },
                mode,
                a.config,
                a.max_hops
            );
        }
        s if s == "set autoadd" || s.starts_with("set autoadd ") => {
            let arg = s["set autoadd".len()..].trim();
            let (manual, config, max_hops, label) = if arg.eq_ignore_ascii_case("on") {
                (0u8, 0x00u8, 0u8, 1u8)
            } else if arg.eq_ignore_ascii_case("off") {
                (1u8, 0x00u8, 0u8, 2u8)
            } else {
                let mut parts = arg
                    .split(|c: char| c == ',' || c.is_whitespace())
                    .filter(|p| !p.is_empty());
                match (parts.next(), parts.next(), parts.next()) {
                    (Some(cfg), Some(hops), None) => {
                        let cfg_val = cfg
                            .trim_start_matches("0x")
                            .trim_start_matches("0X");
                        let config = u8::from_str_radix(cfg_val, 16)
                            .ok()
                            .filter(|v| *v <= 0x1F);
                        let hops = hops.parse::<u8>().ok().filter(|v| *v <= 64);
                        match (config, hops) {
                            (Some(config), Some(max_hops)) => (1, config, max_hops, 3),
                            _ => (0, 0, 0, 0),
                        }
                    }
                    _ => (0, 0, 0, 0),
                }
            };

            if label != 0 {
                AUTOADD_SETTINGS.lock(|a| {
                    *a.borrow_mut() = AutoAddSettings {
                        manual_add_contacts: manual,
                        config,
                        max_hops,
                    };
                });
                node.manual_add_contacts = manual;
                node.autoadd_config = config;
                node.autoadd_max_hops = max_hops;
                host.request_save_config();

                if label == 1 {
                    let _ = out.push_str("  -> OK (auto-add on)\r\n");
                } else if label == 2 {
                    let _ = out.push_str("  -> OK (auto-add off)\r\n");
                } else {
                    let _ = write!(
                        out,
                        "  -> OK (config=0x{:02X}, max_hops={})\r\n",
                        config, max_hops
                    );
                }
            } else {
                let _ = out.push_str(
                    "Error: use set autoadd on|off or set autoadd <config>,<max_hops>\r\n",
                );
            }
        }
        "clear messages" => {
            crate::storage::messages::clear_inbox();
            let _ = out.push_str("  -> OK (Messages cleared)\r\n");
        }
        "get tx.slot" => {
            let radio = host.radio_stats();
            if radio.override_ms == 0 {
                let _ = write!(out, "  -> auto (last {} ms)\r\n", radio.slot_ms);
            } else {
                let _ = write!(out, "  -> {} ms (last {})\r\n", radio.override_ms, radio.slot_ms);
            }
        }
        s if s.starts_with("set tx.slot ") => {
            match s[12..].trim().parse::<u32>() {
                Ok(ms) if ms <= 5000 => {
                    host.set_tx_slot_override(ms);
                    let _ = out.push_str("  -> OK\r\n");
                }
                _ => {
                    let _ = out.push_str("  -> Error, expected: set tx.slot <ms> (0 = auto)\r\n");
                }
            }
        }
        "stats-tx" => {
            let radio = host.radio_stats();
            let (control, flood, background, stale, cancelled) =
                RADIO_TELEMETRY.lock(|t| {
                    let tel = t.borrow();
                    (
                        tel.tx_control,
                        tel.tx_flood,
                        tel.tx_background,
                        tel.tx_stale,
                        tel.tx_cancelled,
                    )
                });
            let _ = write!(
                out,
                "  -> {{\"slot_ms\":{},\"auto\":{},\"used\":{},\"ctrl\":{},\"flood\":{},\"bg\":{},\"stale\":{},\"cancel\":{},\"qfull\":[{},{},{}],\"ack\":[{},{},{}]}}\r\n",
                radio.slot_ms,
                radio.override_ms == 0,
                radio.used,
                control,
                flood,
                background,
                stale,
                cancelled,
                radio.queue_full[0], radio.queue_full[1], radio.queue_full[2],
                radio.ack_stats[0], radio.ack_stats[1], radio.ack_stats[2],
            );
        }
        "stats-radio" => {
            let (noise_floor, tx_ms, rx_ms, rssi, snr, retries, dropped, sent) =
                RADIO_TELEMETRY.lock(|t| {
                    let tel = t.borrow();
                    (
                        tel.effective_noise_floor_dbm(),
                        tel.tx_air_ms,
                        tel.rx_air_ms,
                        tel.last_rssi,
                        tel.last_snr,
                        tel.tx_retries,
                        tel.tx_dropped,
                        tel.tx_beacons,
                    )
                });
            let _ = write!(
                out,
                "  -> {{\"noise_floor\":{},\"last_rssi\":{},\"last_snr\":{:.2},\"tx_air_secs\":{},\"rx_air_secs\":{},\"tx_sent\":{},\"retries\":{},\"dropped\":{}}}\r\n",
                noise_floor,
                rssi,
                snr as f32,
                tx_ms / 1000,
                rx_ms / 1000,
                sent,
                retries,
                dropped
            );
        }
        "stats-agc" => {
            let s = format_stats_agc();
            let _ = out.push_str(s.as_str());
        }
        "agc-reset" => {
            request_agc_reset();
            host.request_radio_config();
            let _ = out.push_str("  -> OK (AGC reset scheduled)\r\n");
        }
        "stats-flash" => {
            use core::sync::atomic::Ordering;
            let storage = host.storage_stats();
            let external = if !storage.external_profile {
                "internal"
            } else if storage.external_unavailable {
                match crate::state::QSPI_STATUS.load(Ordering::Relaxed) {
                    2 => "id_mismatch",
                    3 => "io_error",
                    _ => "unavailable",
                }
            } else {
                "ready"
            };
            let qspi_id = crate::state::QSPI_ID.load(Ordering::Relaxed);
            let _ = write!(
                out,
                "  -> {{\"contacts\":{{\"s\":{},\"e\":{}}},\"messages\":{{\"r\":{},\"e\":{},\"q\":{}}},\"adverts\":{{\"r\":{},\"e\":{}}},\"config\":{{\"s\":{},\"e\":{}}},\"ext\":\"{}\",\"id\":\"{:06x}\",\"ext_drops\":{}}}\r\n",
                storage.contact_saves,
                storage.contact_erases,
                storage.message_records,
                storage.message_page_erases,
                storage.message_queued,
                storage.advert_records,
                storage.advert_erases,
                storage.config_saves,
                storage.config_erases,
                external,
                qspi_id,
                storage.external_drops
            );
        }
        "gps" => {
            let _ = out.push_str("  -> ");
            crate::gps::format_status(out);
            let _ = out.push_str("\r\n");
        }
        "gps fix" => {
            let _ = out.push_str("  -> ");
            crate::gps::format_fix(out);
            let _ = out.push_str("\r\n");
        }
        s if s == "gps once" || s.starts_with("gps once ") => {
            let sync = s.contains(" -s");
            let msg = match crate::gps::start_once(sync) {
                Ok(ok) => ok,
                Err(err) => err,
            };
            let _ = write!(out, "  -> {}\r\n", msg);
        }
        "gps on" => {
            host.set_gps_enabled(true);
            host.request_save_config();
            let _ = out.push_str("  -> OK\r\n");
        }
        "gps off" => {
            host.set_gps_enabled(false);
            host.request_save_config();
            let _ = out.push_str("  -> OK\r\n");
        }
        "gps period" => {
            let secs = crate::gps::gps_period_secs();
            if secs == 0 {
                let _ = out.push_str("  -> > 0 (continuous)\r\n");
            } else {
                let _ = write!(out, "  -> > {}\r\n", secs);
            }
        }
        s if s.starts_with("gps period ") => {
            if let Some(secs) = crate::gps::parse_duration(&s["gps period ".len()..]) {
                crate::gps::set_gps_period_secs(secs);
                host.set_gps_enabled(true);
                host.request_save_config();
                let _ = out.push_str("  -> OK\r\n");
            } else {
                let _ = out.push_str("  -> Error, invalid gps period\r\n");
            }
        }
        "gps firstfix" => {
            let secs = crate::gps::gps_first_fix_timeout_secs();
            if secs == 0 {
                let _ = out.push_str("  -> > 0 (no limit)\r\n");
            } else {
                let _ = write!(out, "  -> > {}\r\n", secs);
            }
        }
        s if s.starts_with("gps firstfix ") => {
            match crate::gps::parse_duration(&s["gps firstfix ".len()..]) {
                Some(secs) if secs <= crate::gps::MAX_FIRST_FIX_TIMEOUT_SECS => {
                    crate::gps::set_gps_first_fix_timeout_secs(secs);
                    host.request_save_config();
                    let _ = out.push_str("  -> OK\r\n");
                }
                _ => {
                    let _ = out.push_str("  -> Error, invalid first fix timeout\r\n");
                }
            }
        }
        "gps sync" => {
            crate::gps::request_time_sync();
            let _ = out.push_str("  -> OK\r\n");
        }
        "gps fix_stats" => {
            let _ = out.push_str("  -> ");
            crate::gps::format_fix_stats(out);
            let _ = out.push_str("\r\n");
        }
        "gps diag" => {
            let _ = out.push_str("  -> ");
            crate::gps::format_diag(out);
            let _ = out.push_str("\r\n");
        }
        "gps advert" | "get advert.loc" => {
            let mode = match crate::state::prefs().advert_loc_policy {
                1 => "share",
                2 => "prefs",
                _ => "none",
            };
            let _ = write!(out, "  -> > {}\r\n", mode);
        }
        s if s.starts_with("set advert.loc ") => {
            let arg = s["set advert.loc ".len()..].trim();
            let policy = if arg.eq_ignore_ascii_case("none") {
                Some(0u8)
            } else if arg.eq_ignore_ascii_case("share") {
                Some(1u8)
            } else if arg.eq_ignore_ascii_case("prefs") {
                Some(2u8)
            } else {
                None
            };
            if let Some(val) = policy {
                node.advert_loc_policy = val;
                crate::state::update_prefs(|p| p.advert_loc_policy = val);
                host.request_save_config();
                let _ = out.push_str("OK\r\n");
            } else {
                let _ = out.push_str("Error: must be none, share, or prefs\r\n");
            }
        }
        s if s.starts_with("gps advert ") => {
            let arg = s["gps advert ".len()..].trim();
            let policy = if arg.eq_ignore_ascii_case("none") {
                Some((0u8, "none"))
            } else if arg.eq_ignore_ascii_case("share") {
                Some((1u8, "share"))
            } else if arg.eq_ignore_ascii_case("prefs") {
                Some((2u8, "prefs"))
            } else {
                None
            };
            if let Some((val, label)) = policy {
                node.advert_loc_policy = val;
                crate::state::update_prefs(|p| p.advert_loc_policy = val);
                host.request_save_config();
                let _ = write!(out, "  -> OK - gps advert {}\r\n", label);
            } else {
                let _ = out.push_str("  -> Error: use gps advert none|share|prefs\r\n");
            }
        }
        "get lat" => {
            let (lat, _) = crate::state::advert_lat_lon();
            let _ = write!(out, "  -> > {:.6}\r\n", lat);
        }
        s if s.starts_with("set lat ") => {
            if let Some(lat) = parse_signed_coord(&s[8..], 90.0) {
                crate::state::set_advert_lat_e6(crate::state::deg_to_e6(lat));
                let _ = out.push_str("  -> OK\r\n");
            } else {
                let _ = out.push_str("  -> Error: lat must be between -90 and 90\r\n");
            }
        }
        "get lon" => {
            let (_, lon) = crate::state::advert_lat_lon();
            let _ = write!(out, "  -> > {:.6}\r\n", lon);
        }
        s if s.starts_with("set lon ") => {
            if let Some(lon) = parse_signed_coord(&s[8..], 180.0) {
                crate::state::set_advert_lon_e6(crate::state::deg_to_e6(lon));
                let _ = out.push_str("  -> OK\r\n");
            } else {
                let _ = out.push_str("  -> Error: lon must be between -180 and 180\r\n");
            }
        }
        "stats-wdt" | "watchdog" => {
            use core::sync::atomic::Ordering;
            let app = crate::state::APP_HEARTBEAT.load(Ordering::Relaxed);
            let storage = crate::state::STORAGE_HEARTBEAT.load(Ordering::Relaxed);
            let pets = crate::state::WDT_PETS.load(Ordering::Relaxed);
            let reason = crate::state::RESET_REASON.load(Ordering::Relaxed);
            let _ = write!(
                out,
                "  -> {{\"app\":{},\"storage\":{},\"pets\":{},\"reset\":\"0x{:08x}\",\"dog\":{}}}\r\n",
                app,
                storage,
                pets,
                reason,
                (reason & 0x2) != 0
            );
        }
        "stats-gps" => {
            let g = crate::state::gps_state();
            let now = embassy_time::Instant::now().as_millis() as u64;
            let age = now.saturating_sub(g.last_update_ms);
            let bytes = crate::state::GPS_BYTES.load(core::sync::atomic::Ordering::Relaxed);
            let sentences = crate::state::GPS_SENTENCES.load(core::sync::atomic::Ordering::Relaxed);
            let lat = if g.latitude.is_finite() { g.latitude } else { 0.0 };
            let lon = if g.longitude.is_finite() { g.longitude } else { 0.0 };
            let alt = if g.altitude_m.is_finite() { g.altitude_m } else { 0.0 };
            let hdop = if g.hdop.is_finite() { g.hdop } else { 0.0 };
            let _ = write!(
                out,
                "  -> {{\"power\":{},\"fix\":{},\"sats\":{},\"lat\":{:.6},\"lon\":{:.6},\"alt_m\":{:.1},\"hdop\":{:.1},\"age_ms\":{},\"bytes\":{},\"lines\":{}}}\r\n",
                host.gps_enabled(),
                g.fix,
                g.satellites,
                lat,
                lon,
                alt,
                hdop,
                age,
                bytes,
                sentences
            );
        }
        "stats-ble" | "get ble" => {
            use core::sync::atomic::Ordering;
            let st = crate::state::BLE_STATUS.load(Ordering::Relaxed);
            match st {
                0 => {
                    let _ = out.push_str("  -> {\"state\":\"stopped\"}\r\n");
                }
                1 => {
                    let _ = out.push_str("  -> {\"state\":\"probing\"}\r\n");
                }
                2 => {
                    let _ = out.push_str("  -> {\"state\":\"starting\"}\r\n");
                }
                3 => {
                    let connected = crate::state::BLE_CONNECTED.load(Ordering::Relaxed);
                    let custom = crate::state::ble_name();
                    if !custom.is_empty() {
                        let _ = out.push_str("  -> {\"state\":\"active\",\"name\":\"");
                        write_json_escaped(out, custom.as_str());
                    } else {
                        let callsign = crate::storage::get_callsign();
                        let _ = out.push_str("  -> {\"state\":\"active\",\"name\":\"MeshCore-");
                        write_json_escaped(out, callsign.as_str());
                    }
                    let _ = write!(
                        out,
                        "\",\"connected\":{},\"bonds\":{},\"loaded\":{},\"saved\":{},\"errors\":{},\"last_err\":{},\"recov\":{}}}\r\n",
                        connected,
                        crate::storage::bonds::count(),
                        crate::storage::bonds::BOND_LOADED.load(Ordering::Relaxed),
                        crate::storage::bonds::BOND_SAVES.load(Ordering::Relaxed),
                        crate::storage::bonds::BOND_SAVE_ERRORS.load(Ordering::Relaxed),
                        crate::storage::bonds::BOND_LAST_ERROR.load(Ordering::Relaxed),
                        crate::storage::bonds::BOND_RECOVERIES.load(Ordering::Relaxed)
                    );
                }
                code if code >= 0x1000 => {
                    if let Some((w0, w1)) = host.softdevice_vectors() {
                        let _ = write!(
                            out,
                            "  -> {{\"state\":\"sd_enable_err\",\"code\":\"0x{:04x}\",\"w0\":\"0x{:08x}\",\"w1\":\"0x{:08x}\"}}\r\n",
                            code & 0xFFF, w0, w1
                        );
                    } else {
                        let _ = write!(
                            out,
                            "  -> {{\"state\":\"sd_enable_err\",\"code\":\"0x{:04x}\"}}\r\n",
                            code & 0xFFF
                        );
                    }
                }
                code => {
                    let _ = write!(out, "  -> {{\"state\":\"error\",\"code\":{}}}\r\n", code);
                }
            }
        }
        "stats-power" => {
            if let Some(pw) = host.power_clock_stats() {
                let mut sd_ret = heapless::String::<16>::new();
                if pw.sd_dcdc_result == u32::MAX {
                    let _ = write!(sd_ret, "null");
                } else {
                    let _ = write!(sd_ret, "{}", pw.sd_dcdc_result);
                }
                let _ = write!(
                    out,
                    "  -> {{\"lfclk_cfg\":\"{}\",\"lfclk_running\":{},\"lfclk_src\":\"{}\",\"lfclkstat\":\"0x{:08x}\",\"dcdc_reg1_cfg\":{},\"dcdc_reg1\":{},\"dcdc_reg0\":{},\"sd_dcdc_ret\":{}}}\r\n",
                    pw.lfclk_config,
                    pw.lfclk_running,
                    pw.lfclk_src,
                    pw.lfclkstat_raw,
                    pw.dcdc_reg1_configured,
                    pw.dcdc_reg1_active,
                    pw.dcdc_reg0_active,
                    sd_ret.as_str()
                );
            } else {
                let _ = out.push_str("  -> {\"error\":\"unsupported\"}\r\n");
            }
        }
        "stats-core" => {
            let uptime = embassy_time::Instant::now().as_secs();
            let mv = host.battery_millivolts();
            let pct = crate::battery::millivolts_to_percentage(mv);
            let errors = crate::state::core_err_flags();
            let queue_len = crate::state::tx_queue_len();
            let _ = write!(
                out,
                "  -> {{\"battery_mv\":{},\"battery_pct\":{},\"uptime_secs\":{},\"errors\":{},\"queue_len\":{},\"push_drops\":{}}}\r\n",
                mv, pct, uptime, errors, queue_len, crate::command::push_drops()
            );
        }
        "battery" | "get battery" | "batt" | "get batt" => {
            let mv = host.battery_millivolts();
            let pct = crate::battery::millivolts_to_percentage(mv);
            let _ = write!(out, "  -> {} mV ({}%)\r\n", mv, pct);
        }
        "stats-packets" => {
            let (tx, rx, flood_tx, direct_tx, flood_rx, direct_rx, recv_errors) =
                RADIO_TELEMETRY.lock(|t| {
                    let tel = t.borrow();
                    (
                        tel.tx_beacons,
                        tel.rx_packets,
                        tel.tx_flood_sent,
                        tel.tx_direct,
                        tel.rx_flood,
                        tel.rx_direct,
                        tel.rx_errors,
                    )
                });
            let _ = write!(
                out,
                "  -> {{\"recv\":{},\"sent\":{},\"flood_tx\":{},\"direct_tx\":{},\"flood_rx\":{},\"direct_rx\":{},\"recv_errors\":{}}}\r\n",
                rx, tx, flood_tx, direct_tx, flood_rx, direct_rx, recv_errors
            );
        }
        "clear stats" => {
            RADIO_TELEMETRY.lock(|t| {
                let mut tel = t.borrow_mut();
                tel.tx_beacons = 0;
                tel.rx_packets = 0;
                tel.tx_air_ms = 0;
                tel.rx_air_ms = 0;
                tel.has_rx = false;
                tel.tx_control = 0;
                tel.tx_flood = 0;
                tel.tx_background = 0;
                tel.tx_flood_sent = 0;
                tel.tx_direct = 0;
                tel.rx_flood = 0;
                tel.rx_direct = 0;
                tel.rx_errors = 0;
                tel.tx_stale = 0;
                tel.tx_cancelled = 0;
                tel.tx_retries = 0;
                tel.tx_dropped = 0;
                tel.rx_dropped = 0;
                tel.agc_frozen_streak = 0;
                tel.agc_resets = 0;
            });
            crate::state::clear_core_err_flags();
            host.clear_radio_stats();
            let _ = out.push_str("  -> OK\r\n");
        }
        "advert" => {
            RADIO_TELEMETRY.lock(|t| {
                let mut tel = t.borrow_mut();
                tel.tx_beacons = tel.tx_beacons.saturating_add(1);
            });
            let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::TriggerAdvert { flood: true });
            let _ = out.push_str("  -> OK (MeshCore Advert broadcast queued)\r\n");
        }
        "advert.zerohop" => {
            RADIO_TELEMETRY.lock(|t| {
                let mut tel = t.borrow_mut();
                tel.tx_beacons = tel.tx_beacons.saturating_add(1);
            });
            let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::TriggerAdvert { flood: false });
            let _ = out.push_str("  -> OK - zerohop advert sent\r\n");
        }
        "time" | "get time" | "clock" => {
            let epoch = get_device_time();
            let _ = write!(out, "  -> {}\r\n", epoch);
        }
        s if s.starts_with("set time ") || s.starts_with("time ") => {
            let time_str = if s.starts_with("set time ") { &s[9..] } else { &s[5..] }.trim();
            let mut epoch = 0u64;
            for &b in time_str.as_bytes() {
                if (b'0'..=b'9').contains(&b) {
                    epoch = epoch.wrapping_mul(10).wrapping_add((b - b'0') as u64);
                }
            }
            node.epoch_time = epoch;
            set_device_time(epoch as u32);
            let _ = USB_COMMAND_CHANNEL.try_send(UsbCommand::SetTime(epoch));
            let _ = out.push_str("  -> OK (Clock synchronized)\r\n");
        }
        "get tz.offset" => {
            let tz = crate::state::tz_offset_hours();
            let q = tz * 4.0;
            let qi = q as i32;
            let mut hours: heapless::String<12> = heapless::String::new();
            if q == (qi as f32) && (qi & 1) != 0 {
                let _ = write!(hours, "{:.2}", tz);
            } else {
                let _ = write!(hours, "{:.1}", tz);
                if hours.as_str() == "-0.0" {
                    hours.clear();
                    let _ = hours.push_str("0.0");
                }
            }
            let _ = write!(out, "  -> > {}\r\n", hours.as_str());
        }
        s if s == "set tz.offset" || s.starts_with("set tz.offset ") => {
            let arg = s["set tz.offset".len()..].trim();
            match arg.parse::<f32>().ok().filter(|&v| is_valid_tz_offset(v)) {
                Some(hours) => {
                    crate::state::set_tz_offset_hours(hours);
                    host.request_save_config();
                    let _ = out.push_str("  -> OK\r\n");
                }
                None => {
                    let _ = out.push_str("  -> Error, must be from -12 to +14\r\n");
                }
            }
        }
        "channels" | "channel" => {
            let _ = out.push_str("Channels:\r\n");
            CHANNELS.lock(|c| {
                let list = c.borrow();
                for (i, ch) in list.iter().enumerate() {
                    let name_len = ch.name.iter().position(|&b| b == 0).unwrap_or(32);
                    if name_len > 0 {
                        let name_str = core::str::from_utf8(&ch.name[..name_len]).unwrap_or("<invalid>");
                        let _ = write!(out, "  [{}] {}\r\n", i, name_str);
                    }
                }
            });
        }
        "clock sync" | "sync_time" => {
            let _ = out.push_str("  -> OK\r\n");
        }
        _ => {
            let _ = out.push_str("  -> Unknown command\r\n");
        }
    }

    save_and_wait
}

fn is_valid_name(name: &str) -> bool {
    !name.is_empty()
        && name.len() <= 31
        && !name.bytes().any(|b| {
            b < 0x20
                || b > 0x7E
                || b == b'['
                || b == b']'
                || b == b'\\'
                || b == b':'
                || b == b','
                || b == b'?'
                || b == b'*'
        })
}

#[inline(never)]
fn format_stats_agc() -> heapless::String<96> {
    let (noise_floor, agc_resets, frozen) = RADIO_TELEMETRY.lock(|t| {
        let tel = t.borrow();
        (
            tel.effective_noise_floor_dbm(),
            tel.agc_resets,
            tel.agc_frozen_streak,
        )
    });
    let mut s: heapless::String<96> = heapless::String::new();
    let _ = write!(
        s,
        "  -> {{\"agc_resets\":{},\"noise_floor\":{},\"frozen\":{}}}\r\n",
        agc_resets, noise_floor, frozen
    );
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cli_reply_strips_usb_prompt_and_echoes_pipe_tag() {
        assert_eq!(split_cli_tag_prefix("stats-core"), ("", "stats-core"));
        assert_eq!(split_cli_tag_prefix("  01|stats-core"), ("01|", "stats-core"));
        assert_eq!(split_cli_tag_prefix("ab|get leds"), ("ab|", "get leds"));
        // Too short to have a command after `XX|`: treated as plain text.
        assert_eq!(split_cli_tag_prefix("ab|x"), ("", "ab|x"));

        let mut out = String::<256>::new();
        let _ = out.push_str("  -> {\"battery_mv\":4170,\"uptime_secs\":58}\r\n");
        normalize_cli_reply_in_place(&mut out, 0);
        assert_eq!(out.as_str(), "{\"battery_mv\":4170,\"uptime_secs\":58}");

        out.clear();
        let _ = out.push_str("01|");
        let start = out.len();
        let _ = out.push_str("  -> 1.18.1-ferrix\r\n");
        normalize_cli_reply_in_place(&mut out, start);
        assert_eq!(out.as_str(), "01|1.18.1-ferrix");

        out.clear();
        let _ = out.push_str("ab|");
        let start = out.len();
        let _ = out.push_str("  -> > on\r\n");
        normalize_cli_reply_in_place(&mut out, start);
        assert_eq!(out.as_str(), "ab|> on");

        out.clear();
        let _ = out.push_str("> 910.525,62.5,7,5\r\n");
        normalize_cli_reply_in_place(&mut out, 0);
        assert_eq!(out.as_str(), "> 910.525,62.5,7,5");
    }

    #[test]
    fn json_escaping_handles_quotes_backslashes_and_control_chars() {
        let mut out = String::<64>::new();
        write_json_escaped(&mut out, "a\"b\\c\n\rd");
        assert_eq!(out.as_str(), "a\\\"b\\\\cd");
    }

    #[test]
    fn signed_coord_parser_validates_bounds() {
        assert_eq!(parse_signed_coord("37.7749", 90.0), Some(37.7749));
        assert_eq!(parse_signed_coord(" -122.4194 ", 180.0), Some(-122.4194));
        assert_eq!(parse_signed_coord("90.0", 90.0), Some(90.0));
        assert_eq!(parse_signed_coord("-90.1", 90.0), None);
        assert_eq!(parse_signed_coord("180.1", 180.0), None);
        assert_eq!(parse_signed_coord("NaN", 90.0), None);
        assert_eq!(parse_signed_coord("abc", 90.0), None);
    }

    // ---- stats-* reply size guards --------------------------------------

    use crate::companion::protocol::CompanionHost;
    use core::sync::atomic::{AtomicU32, Ordering::Relaxed};

    /// `(command, budget, extra)`: `extra` is the number of bytes the test
    /// cannot saturate because the value comes from a clock or private static
    /// (e.g. uptime), so it is added to the measured length.
    const STATS_REPLY_BUDGETS: &[(&str, usize, usize)] = &[
        // Also in MeshCore: keep short.
        ("stats-core", MESHCORE_STATS_REPLY_MAX, 18),
        ("stats-radio", MESHCORE_STATS_REPLY_MAX, 0),
        ("stats-packets", MESHCORE_STATS_REPLY_MAX, 0),
        // Ferrix only.
        ("stats-agc", FERRIX_STATS_REPLY_MAX, 0),
        ("stats-tx", FERRIX_STATS_REPLY_MAX, 0),
        ("stats-flash", FERRIX_STATS_REPLY_MAX, 0),
        ("stats-wdt", FERRIX_STATS_REPLY_MAX, 0),
        ("stats-gps", FERRIX_STATS_REPLY_MAX, 9),
        ("stats-ble", FERRIX_STATS_REPLY_MAX, 0),
        ("stats-power", FERRIX_STATS_REPLY_MAX, 0),
    ];

    /// Host whose stats are all at their largest.
    struct MaxHost {
        vectors: bool,
    }

    impl CompanionHost for MaxHost {
        fn battery_millivolts(&self) -> u16 {
            u16::MAX
        }
        fn set_callsign(&self, _name: &str) {}
        fn set_custom_priv_key(&self, _key: [u8; 64]) {}
        fn set_path_hash_mode(&self, _mode: u8) {}
        fn request_save_config(&self) {}
        fn request_radio_config(&self) {}
        fn request_factory_reset(&self) {}
        fn queue_consume_now(&self) {}
        fn advert_remember(&self, _pub_key: &[u8; 32], _payload: &[u8]) {}
        fn reboot(&self) -> ! {
            panic!("reboot in test")
        }
    }

    impl CliHost for MaxHost {
        fn leds_disabled(&self) -> bool { false }
        fn set_leds_disabled(&self, _disabled: bool) {}
        fn storage_stats(&self) -> StorageStats {
            StorageStats {
                contact_saves: u32::MAX,
                contact_erases: u32::MAX,
                message_records: u32::MAX,
                message_page_erases: u32::MAX,
                message_queued: u32::MAX,
                advert_records: u32::MAX,
                advert_erases: u32::MAX,
                config_saves: u32::MAX,
                config_erases: u32::MAX,
                external_profile: true,
                external_unavailable: true,
                external_drops: u32::MAX,
            }
        }
        fn radio_stats(&self) -> RadioStats {
            RadioStats {
                override_ms: u32::MAX,
                slot_ms: u32::MAX,
                used: u32::MAX,
                queue_full: [u32::MAX; 3],
                ack_stats: [u32::MAX; 3],
            }
        }
        fn power_clock_stats(&self) -> Option<PowerClockStats> {
            Some(PowerClockStats {
                lfclk_config: "xtal(20ppm)",
                lfclk_running: false,
                lfclk_src: "LFSYNTH",
                lfclkstat_raw: u32::MAX,
                dcdc_reg1_configured: false,
                dcdc_reg1_active: false,
                dcdc_reg0_active: false,
                // `u32::MAX` prints as `null`, which is shorter.
                sd_dcdc_result: u32::MAX - 1,
            })
        }
        fn softdevice_vectors(&self) -> Option<(u32, u32)> {
            self.vectors.then_some((u32::MAX, u32::MAX))
        }
        fn set_tx_slot_override(&self, _ms: u32) {}
        fn clear_radio_stats(&self) {}
        fn advert_slots(&self) -> usize { 0 }
        fn default_adc_multiplier(&self) -> f32 { 1.70 }
        fn reboot_to_bootloader(&self) -> ! { panic!("bootloader") }
        fn reboot_to_ota_dfu(&self) -> ! { panic!("ota") }
        fn board_line(&self) -> &'static str { "test" }
    }

    /// Unbounded text sink, to compare against the bounded app reply.
    struct VecSink(std::string::String);

    impl TextSink for VecSink {
        async fn send(&mut self, data: &[u8]) -> Result<(), ()> {
            self.0.push_str(core::str::from_utf8(data).map_err(|_| ())?);
            Ok(())
        }
    }

    fn poll_now<F: core::future::Future>(fut: F) -> F::Output {
        use core::task::{Context, Poll, Waker};
        let mut cx = Context::from_waker(Waker::noop());
        let mut fut = core::pin::pin!(fut);
        match fut.as_mut().poll(&mut cx) {
            Poll::Ready(out) => out,
            Poll::Pending => panic!("unexpected Pending"),
        }
    }

    /// Set every counter a stats command reads to `v` (`u32::MAX` or 0).
    /// Booleans stay `false`, the longer spelling.
    fn set_stat_counters(v: u32) {
        let u32s: &[&AtomicU32] = &[
            &GPS_BYTES, &GPS_SENTENCES, &APP_HEARTBEAT, &STORAGE_HEARTBEAT,
            &WDT_PETS, &RESET_REASON, &QSPI_STATUS, &QSPI_ID,
            &crate::storage::bonds::BOND_LOADED, &crate::storage::bonds::BOND_SAVES,
            &crate::storage::bonds::BOND_SAVE_ERRORS, &crate::storage::bonds::BOND_LAST_ERROR,
            &crate::storage::bonds::BOND_RECOVERIES,
        ];
        for a in u32s {
            a.store(v, Relaxed);
        }
    }

    /// Run `cmd` the way the app does (`CMD_RUN_CLI_COMMAND` with an echoed tag)
    /// and as an unbounded sink. Returns `(app reply, full reply)`, both
    /// normalised.
    fn stats_reply(cmd: &str, host: &MaxHost) -> (std::string::String, std::string::String) {
        let mut node = CompanionNode::new("n", "b", 0, [1; 32], [2; 64], host);
        let mut out = String::<256>::new();
        poll_now(reply(&std::format!("XX|{cmd}"), &mut node, host, &mut out));

        let mut sink = VecSink(std::string::String::new());
        poll_now(handle_text_cli(&mut sink, cmd, &mut node, host, false));
        let full = sink.0.trim_end_matches(['\r', '\n']).trim_start_matches("  -> ");
        (out.as_str().to_string(), std::format!("XX|{full}"))
    }

    /// Every counter at its maximum, then every stats reply must fit its
    /// budget and must not have been cut short, either by an undersized
    /// `heapless::String` in the handler or by the 256-byte reply buffer.
    #[test]
    fn stats_replies_fit_their_budget_at_counter_max() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let saved_tel = RADIO_TELEMETRY.lock(|t| *t.borrow());
        let saved_name = crate::storage::get_callsign();
        let saved_qlen = crate::state::tx_queue_len();
        set_stat_counters(u32::MAX);
        crate::state::note_core_err(u16::MAX);
        crate::state::set_tx_queue_len(u8::MAX);
        RADIO_TELEMETRY.lock(|t| {
            let mut t = t.borrow_mut();
            t.tx_beacons = u32::MAX;
            t.rx_packets = u32::MAX;
            t.last_rssi = i16::MIN;
            t.last_snr = i8::MIN;
            t.tx_air_ms = u32::MAX;
            t.rx_air_ms = u32::MAX;
            t.tx_control = u32::MAX;
            t.tx_flood = u32::MAX;
            t.tx_background = u32::MAX;
            t.tx_flood_sent = u32::MAX;
            t.tx_direct = u32::MAX;
            t.rx_flood = u32::MAX;
            t.rx_direct = u32::MAX;
            t.rx_errors = u32::MAX;
            t.tx_stale = u32::MAX;
            t.tx_cancelled = u32::MAX;
            t.tx_retries = u32::MAX;
            t.tx_dropped = u32::MAX;
            t.rx_dropped = u32::MAX;
            t.noise_floor_dbm = i16::MIN;
            t.agc_frozen_streak = u8::MAX;
            t.agc_resets = u32::MAX;
        });
        // Quotes cost two bytes each once JSON-escaped.
        NODE_CALLSIGN.lock(|c| {
            let mut c = c.borrow_mut();
            c.clear();
            for _ in 0..32 {
                let _ = c.push('"');
            }
        });

        let mut failures = std::vec::Vec::new();
        for (cmd, budget, extra) in STATS_REPLY_BUDGETS {
            // `stats-ble` has one shape per state; the rest have one.
            let ble_states: &[(u32, bool)] = if *cmd == "stats-ble" {
                &[(0, false), (1, false), (2, false), (3, false), (0x1FFF, true), (0x1FFF, false), (0xFFF, false)]
            } else {
                &[(0, false)]
            };
            for (state, vectors) in ble_states {
                BLE_STATUS.store(*state, Relaxed);
                let (app, full) = stats_reply(cmd, &MaxHost { vectors: *vectors });
                if app != full {
                    failures.push(std::format!(
                        "{cmd} (ble {state:#x}): reply cut short at {} B of {} B",
                        app.len(), full.len()
                    ));
                }
                if !(full.starts_with("XX|{") && full.ends_with('}')) {
                    failures.push(std::format!("{cmd}: not a JSON object: {full}"));
                }
                if full.len() + extra > *budget {
                    failures.push(std::format!(
                        "{cmd} (ble {state:#x}): {} B + {extra} B unmeasured exceeds the {budget} B budget",
                        full.len()
                    ));
                }
            }
        }

        BLE_STATUS.store(0, Relaxed);
        set_stat_counters(0);
        crate::state::clear_core_err_flags();
        crate::state::set_tx_queue_len(saved_qlen);
        RADIO_TELEMETRY.lock(|t| *t.borrow_mut() = saved_tel);
        NODE_CALLSIGN.lock(|c| *c.borrow_mut() = saved_name);
        assert!(failures.is_empty(), "stats replies over budget:\n{}", failures.join("\n"));
    }

    /// A new `stats-*` command must be added to `STATS_REPLY_BUDGETS`, or the
    /// test above would silently skip it.
    #[test]
    fn every_stats_command_has_a_budget() {
        let src = include_str!("cli.rs");
        let mut missing = std::vec::Vec::new();
        for line in src.lines() {
            let t = line.trim_start();
            if !(t.starts_with('"') && t.ends_with("=> {")) {
                continue;
            }
            for part in t.split('"').skip(1).step_by(2) {
                if part.starts_with("stats-")
                    && !STATS_REPLY_BUDGETS.iter().any(|(c, _, _)| *c == part)
                {
                    missing.push(part);
                }
            }
        }
        assert!(missing.is_empty(), "add to STATS_REPLY_BUDGETS: {missing:?}");
        // The scan must see the commands it is guarding.
        assert!(src.contains("\"stats-tx\" => {"));
    }

    /// Replies must stay short by dropping Ferrix fields, never by renaming
    /// the keys MeshCore tooling reads (`StatsFormatHelper.h`).
    #[test]
    fn upstream_stats_keys_are_unchanged() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let expect: &[(&str, &[&str])] = &[
            ("stats-core", &["battery_mv", "uptime_secs", "errors", "queue_len"]),
            ("stats-radio", &["noise_floor", "last_rssi", "last_snr", "tx_air_secs", "rx_air_secs"]),
            (
                "stats-packets",
                &["recv", "sent", "flood_tx", "direct_tx", "flood_rx", "direct_rx", "recv_errors"],
            ),
        ];
        for (cmd, keys) in expect {
            let (_, full) = stats_reply(cmd, &MaxHost { vectors: false });
            for key in *keys {
                assert!(full.contains(&std::format!("\"{key}\":")), "{cmd} lost \"{key}\": {full}");
            }
        }
    }

    #[test]
    fn msg_persist_cli_toggle() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        crate::state::init_persist_messages(false);
        let host = MaxHost { vectors: false };

        let (_, got) = stats_reply("get msg.persist", &host);
        assert_eq!(got, "XX|> off");

        let (_, got) = stats_reply("set msg.persist on", &host);
        assert!(got.contains("OK"));
        assert!(crate::state::persist_messages());

        let (_, got) = stats_reply("get msgpersist", &host);
        assert_eq!(got, "XX|> on");

        let (_, got) = stats_reply("set msg.persist maybe", &host);
        assert!(got.contains("Error"));
        assert!(crate::state::persist_messages());

        let (_, got) = stats_reply("set msg.persist off", &host);
        assert!(got.contains("OK"));
        assert!(!crate::state::persist_messages());
    }

    #[test]
    fn stats_core_reports_errors_and_queue_len_and_clears() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let saved_tel = RADIO_TELEMETRY.lock(|t| *t.borrow());
        let saved_qlen = crate::state::tx_queue_len();
        let host = MaxHost { vectors: false };

        let _ = stats_reply("clear stats", &host);
        let base_err = crate::state::core_err_flags();
        let injected = crate::state::CORE_ERR_TX_FAILED | crate::state::CORE_ERR_AGC_RECOVERY;
        crate::state::note_core_err(injected);
        crate::state::set_tx_queue_len(7);

        let (_, core_reply) = stats_reply("stats-core", &host);
        assert!(
            core_reply.contains(&std::format!("\"errors\":{}", base_err | injected)),
            "unexpected errors in stats-core: {core_reply}"
        );
        assert!(
            core_reply.contains("\"queue_len\":7"),
            "unexpected queue_len in stats-core: {core_reply}"
        );

        let (_, clr) = stats_reply("clear stats", &host);
        assert!(clr.contains("OK"));

        let (_, cleared_reply) = stats_reply("stats-core", &host);
        assert!(
            cleared_reply.contains(&std::format!("\"errors\":{base_err}")),
            "expected latched errors cleared: {cleared_reply}"
        );

        RADIO_TELEMETRY.lock(|t| *t.borrow_mut() = saved_tel);
        crate::state::set_tx_queue_len(saved_qlen);
    }

    #[test]
    fn noise_floor_and_agc_cli_commands() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let saved_tel = RADIO_TELEMETRY.lock(|t| *t.borrow());
        let _ = crate::state::take_agc_reset_request();
        let host = MaxHost { vectors: false };

        RADIO_TELEMETRY.lock(|t| {
            let mut t = t.borrow_mut();
            t.noise_floor_dbm = 0;
            t.agc_resets = 0;
            t.agc_frozen_streak = 0;
        });

        let (_, radio_default) = stats_reply("stats-radio", &host);
        assert!(radio_default.contains("\"noise_floor\":-118"));

        RADIO_TELEMETRY.lock(|t| {
            let mut t = t.borrow_mut();
            t.noise_floor_dbm = -113;
            t.agc_resets = 2;
            t.agc_frozen_streak = 5;
        });

        let (_, radio_live) = stats_reply("stats-radio", &host);
        assert!(radio_live.contains("\"noise_floor\":-113"));

        let (_, agc) = stats_reply("stats-agc", &host);
        assert_eq!(agc, "XX|{\"agc_resets\":2,\"noise_floor\":-113,\"frozen\":5}");

        let (_, trig) = stats_reply("agc-reset", &host);
        assert!(trig.contains("OK"));
        assert!(crate::state::take_agc_reset_request());
        assert!(!crate::state::take_agc_reset_request());

        let (_, clr) = stats_reply("clear stats", &host);
        assert!(clr.contains("OK"));
        let (_, agc_cleared) = stats_reply("stats-agc", &host);
        assert_eq!(agc_cleared, "XX|{\"agc_resets\":0,\"noise_floor\":-113,\"frozen\":0}");

        RADIO_TELEMETRY.lock(|t| *t.borrow_mut() = saved_tel);
    }

    #[test]
    fn stats_flash_reports_qspi_id_and_failure_status() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        QSPI_ID.store(0x00C2_2815, Relaxed);
        QSPI_STATUS.store(2, Relaxed);
        let (_, full) = stats_reply("stats-flash", &MaxHost { vectors: false });
        assert!(full.contains("\"ext\":\"id_mismatch\""), "unexpected: {full}");
        assert!(full.contains("\"id\":\"c22815\""), "unexpected: {full}");
        QSPI_STATUS.store(3, Relaxed);
        let (_, full) = stats_reply("stats-flash", &MaxHost { vectors: false });
        assert!(full.contains("\"ext\":\"io_error\""), "unexpected: {full}");
        QSPI_ID.store(0, Relaxed);
        QSPI_STATUS.store(0, Relaxed);
    }

    #[test]
    fn tz_offset_cli_commands() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        crate::state::set_tz_offset_hours(0.0);
        crate::state::set_device_time(1_800_000_000);
        let host = MaxHost { vectors: false };

        let (_, got) = stats_reply("get tz.offset", &host);
        assert_eq!(got, "XX|> 0.0");

        let (_, got) = stats_reply("set tz.offset 5.75", &host);
        assert_eq!(got, "XX|OK");
        assert_eq!(crate::state::tz_offset_hours(), 5.75);

        let (_, got) = stats_reply("get tz.offset", &host);
        assert_eq!(got, "XX|> 5.75");

        let (_, got) = stats_reply("set tz.offset -3.5", &host);
        assert_eq!(got, "XX|OK");
        assert_eq!(crate::state::tz_offset_hours(), -3.5);

        let (_, got) = stats_reply("get tz.offset", &host);
        assert_eq!(got, "XX|> -3.5");

        // Arbitrary decimal offsets in -12..=14 are accepted (matching upstream MeshCore).
        let (_, got) = stats_reply("set tz.offset 5.3", &host);
        assert_eq!(got, "XX|OK");
        assert_eq!(crate::state::tz_offset_hours(), 5.3);
        let (_, got) = stats_reply("get tz.offset", &host);
        assert_eq!(got, "XX|> 5.3");

        // Device clock stays UTC regardless of display timezone offset.
        let (_, clk) = stats_reply("clock", &host);
        let epoch: u32 = clk.strip_prefix("XX|").unwrap().parse().unwrap();
        assert!(epoch >= 1_800_000_000 && epoch < 1_800_000_060);

        // Out-of-range and malformed inputs leave the stored value untouched.
        let (_, got) = stats_reply("set tz.offset 15", &host);
        assert_eq!(got, "XX|Error, must be from -12 to +14");
        assert_eq!(crate::state::tz_offset_hours(), 5.3);

        let (_, got) = stats_reply("set tz.offset -12.25", &host);
        assert_eq!(got, "XX|Error, must be from -12 to +14");

        let (_, got) = stats_reply("set tz.offset bogus", &host);
        assert_eq!(got, "XX|Error, must be from -12 to +14");

        let (_, got) = stats_reply("set tz.offset", &host);
        assert_eq!(got, "XX|Error, must be from -12 to +14");

        // Tiny negative offset rounds to 0.0 rather than -0.0.
        let (_, got) = stats_reply("set tz.offset -0.04", &host);
        assert_eq!(got, "XX|OK");
        let (_, got) = stats_reply("get tz.offset", &host);
        assert_eq!(got, "XX|> 0.0");

        // Reset to 0 (UTC).
        let (_, got) = stats_reply("set tz.offset 0", &host);
        assert_eq!(got, "XX|OK");
        assert_eq!(crate::state::tz_offset_hours(), 0.0);
        let (_, got) = stats_reply("get tz.offset", &host);
        assert_eq!(got, "XX|> 0.0");
    }

    #[test]
    fn radio_and_device_cli_commands() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let saved_radio = RADIO_SETTINGS.lock(|r| *r.borrow());
        let saved_ble = crate::state::ble_name();
        let saved_pin = BLE_PIN.load(Relaxed);
        let saved_adc = crate::state::adc_multiplier();
        let saved_buzzer = crate::state::buzzer_enabled();
        let host = MaxHost { vectors: false };

        // ble.name
        crate::state::set_ble_name("");
        let (_, got) = stats_reply("get ble.name", &host);
        assert!(got.starts_with("XX|> MeshCore-"), "unexpected default ble.name: {got}");
        let (_, got) = stats_reply("set ble.name MyNode", &host);
        assert_eq!(got, "XX|> BLE name is now MyNode (reboot to apply)");
        let (_, got) = stats_reply("get ble.name", &host);
        assert_eq!(got, "XX|> MyNode");
        let (_, got) = stats_reply("set ble.name bad:name", &host);
        assert!(got.contains("Error"));
        let name_29 = "12345678901234567890123456789";
        assert_eq!(name_29.len(), crate::state::BLE_NAME_MAX);
        let (_, got) = stats_reply(&std::format!("set ble.name {name_29}"), &host);
        assert_eq!(
            got,
            std::format!("XX|> BLE name is now {name_29} (reboot to apply)")
        );
        let (_, got) = stats_reply("set ble.name 123456789012345678901234567890", &host);
        assert!(got.contains("Error"));
        assert_eq!(crate::state::ble_name().as_str(), name_29);
        let (_, got) = stats_reply("set ble.name 1234567890123456789012345678901", &host);
        assert!(got.contains("Error"));
        assert_eq!(crate::state::ble_name().as_str(), name_29);
        let (_, got) = stats_reply("set ble.name", &host);
        assert!(got.starts_with("XX|> BLE name reset to MeshCore-"), "got: {got}");
        assert!(crate::state::ble_name().is_empty());

        // set pin
        let (_, got) = stats_reply("set pin 654321", &host);
        assert_eq!(got, "XX|> pin is now 654321 (reboot to apply)");
        assert_eq!(BLE_PIN.load(Relaxed), 654321);
        let (_, got) = stats_reply("set pin 0", &host);
        assert_eq!(got, "XX|> pin is now 123456 (reboot to apply)");
        assert_eq!(BLE_PIN.load(Relaxed), 123456);
        let (_, got) = stats_reply("set pin 12345", &host);
        assert!(got.contains("Error"));

        // adc.multiplier
        let (_, got) = stats_reply("set adc.multiplier 1.75", &host);
        assert!(got.contains("OK"));
        assert!((crate::state::adc_multiplier() - 1.75).abs() < 0.001);
        let (_, got) = stats_reply("get adc.multiplier", &host);
        assert_eq!(got, "XX|> 1.750");
        let (_, got) = stats_reply("set adc.multiplier 0", &host);
        assert!(got.contains("default"));
        assert_eq!(crate::state::adc_multiplier(), 0.0);
        let (_, got) = stats_reply("set adc.multiplier 99", &host);
        assert!(got.contains("Error"));

        // buzzer
        let (_, got) = stats_reply("set buzzer off", &host);
        assert_eq!(got, "XX|OK");
        assert!(!crate::state::buzzer_enabled());
        let (_, got) = stats_reply("set buzzer 1", &host);
        assert_eq!(got, "XX|OK");
        assert!(crate::state::buzzer_enabled());
        let (_, got) = stats_reply("set buzzer 0", &host);
        assert_eq!(got, "XX|OK");
        assert!(!crate::state::buzzer_enabled());
        let (_, got) = stats_reply("set buzzer true", &host);
        assert_eq!(got, "XX|OK");
        assert!(crate::state::buzzer_enabled());
        let (_, got) = stats_reply("set buzzer false", &host);
        assert_eq!(got, "XX|OK");
        assert!(!crate::state::buzzer_enabled());
        let (_, got) = stats_reply("set buzzer on", &host);
        assert_eq!(got, "XX|OK");
        assert!(crate::state::buzzer_enabled());
        let (_, got) = stats_reply("set buzzer maybe", &host);
        assert_eq!(got, "XX|Error: state must be on or off");

        // advert.loc
        let (_, got) = stats_reply("set advert.loc share", &host);
        assert_eq!(got, "XX|OK");
        let (_, got) = stats_reply("get advert.loc", &host);
        assert_eq!(got, "XX|> share");
        let (_, got) = stats_reply("set advert.loc none", &host);
        assert_eq!(got, "XX|OK");
        let (_, got) = stats_reply("get advert.loc", &host);
        assert_eq!(got, "XX|> none");

        // Radio preference commands
        let (_, got) = stats_reply("set radio.rxgain off", &host);
        assert_eq!(got, "XX|OK");
        let (_, got) = stats_reply("get radio.rxgain", &host);
        assert_eq!(got, "XX|> off");
        let (_, got) = stats_reply("set cad off", &host);
        assert_eq!(got, "XX|OK");
        let (_, got) = stats_reply("get cad", &host);
        assert_eq!(got, "XX|> off");
        let (_, got) = stats_reply("set int.thresh 14", &host);
        assert_eq!(got, "XX|OK");
        let (_, got) = stats_reply("get int.thresh", &host);
        assert_eq!(got, "XX|> 14");
        let (_, got) = stats_reply("set agc.reset.interval 20", &host);
        assert_eq!(got, "XX|OK - interval rounded to 20");
        let (_, got) = stats_reply("get agc.reset.interval", &host);
        assert_eq!(got, "XX|> 20");
        let (_, got) = stats_reply("set rxdelay 1.5", &host);
        assert_eq!(got, "XX|OK");
        let (_, got) = stats_reply("get rxdelay", &host);
        assert_eq!(got, "XX|> 1.50");
        let (_, got) = stats_reply("set txdelay 0.75", &host);
        assert_eq!(got, "XX|OK");
        let (_, got) = stats_reply("get txdelay", &host);
        assert_eq!(got, "XX|> 0.75");
        let (_, got) = stats_reply("set direct.txdelay 0.30", &host);
        assert_eq!(got, "XX|OK");
        let (_, got) = stats_reply("get direct.txdelay", &host);
        assert_eq!(got, "XX|> 0.30");

        // Restore global state.
        RADIO_SETTINGS.lock(|r| *r.borrow_mut() = saved_radio);
        crate::state::set_ble_name(saved_ble.as_str());
        BLE_PIN.store(saved_pin, Relaxed);
        crate::state::set_adc_multiplier(saved_adc);
        crate::state::set_buzzer_enabled(saved_buzzer);
    }

    #[test]
    fn gps_cli_commands() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        crate::gps::reset_for_test();
        let host = MaxHost { vectors: false };
        let run = |cmd: &str| {
            let mut node = CompanionNode::new("n", "b", 0, [1; 32], [2; 64], &host);
            let mut out = String::<256>::new();
            poll_now(reply(&std::format!("XX|{cmd}"), &mut node, &host, &mut out));
            out.as_str().to_string()
        };

        assert_eq!(run("gps"), "XX|> off, continuous");
        assert_eq!(run("gps fix"), "XX|> No fix");
        assert_eq!(run("gps period"), "XX|> 0 (continuous)");
        assert_eq!(run("gps firstfix"), "XX|> 3600");

        assert_eq!(run("gps firstfix 0"), "XX|OK");
        assert_eq!(run("gps firstfix"), "XX|> 0 (no limit)");
        assert_eq!(run("gps firstfix 2d"), "XX|Error, invalid first fix timeout");

        assert_eq!(run("gps period 5m"), "XX|OK");
        assert!(crate::gps::gps_enabled());
        assert_eq!(crate::gps::gps_period_secs(), 300);
        assert_eq!(run("gps period"), "XX|> 300");
        assert_eq!(run("gps period bogus"), "XX|Error, invalid gps period");

        assert_eq!(run("gps"), "XX|> on, waiting, no fix, periodic (300s)");
        assert_eq!(run("gps once"), "XX|OK - waking gps");

        assert_eq!(run("gps off"), "XX|OK");
        assert!(!crate::gps::gps_enabled());

        assert_eq!(run("gps once -s"), "XX|OK - turning on and acquiring");
        assert!(crate::gps::gps_enabled());

        // Hardware switch off blocks `gps once` and reports `off(hw)`.
        crate::gps::configure_hw_switch(true);
        crate::gps::poll_hw_switch(false, 1);
        assert_eq!(run("gps once"), "XX|Error, gps hw switch off");
        assert_eq!(run("gps"), "XX|> on, off(hw), no fix, periodic (300s)");
        crate::gps::configure_hw_switch(false);

        // Live fix shows up in `gps`, `gps fix`, `gps fix_stats`, `gps diag`, and `stats-gps`.
        crate::gps::on_hw_state(true);
        crate::gps::on_uart_bytes(64, 1);
        crate::gps::on_sentence(
            b"$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47",
            1,
        );
        assert_eq!(run("gps fix"), "XX|> Fix (8 sat): 48.117298, 11.516666");
        assert_eq!(run("gps sync"), "XX|OK");
        assert_eq!(run("gps fix_stats"), "XX|> ttf:-/- ok:1 miss:0");

        let diag = run("gps diag");
        assert!(
            diag.starts_with("XX|> req:1 en:1 ub:64 ua:0 ok:1 bad:0 na:0 sat:8 fix:0 fa:0 "),
            "got: {diag}"
        );

        let stats = run("stats-gps");
        assert!(stats.starts_with("XX|{\"power\":true,"), "got: {stats}");

        // `get lat`/`get lon` reflect the live GPS fix, and `set lat`/`set lon` update shared state.
        assert_eq!(run("get lat"), "XX|> 48.117298");
        assert_eq!(run("get lon"), "XX|> 11.516666");
        assert_eq!(run("set lat 37.7749"), "XX|OK");
        assert_eq!(run("set lon -122.4194"), "XX|OK");
        assert_eq!(crate::state::advert_lat_lon_e6(), (37_774_900, -122_419_400));

        crate::gps::reset_for_test();
    }
}
