//! Transmit scheduling: lanes, the flood slot calendar and duty-cycle budgets.
//!
//! The policy is platform independent. The radio task owns the hardware and
//! calls these helpers with a monotonic millisecond clock.

use heapless::Vec;
use meshcore_wire::tx::{flood_slot, TxLane};

use crate::airtime::estimate_airtime_ms;

/// Flood calendar slots.
pub const FLOOD_SLOTS: usize = 4;
/// Waiting list capacity for floods held back by `rxdelay` before entering the calendar.
pub const DELAYED_FLOODS: usize = 4;
/// Control-lane queue depth.
pub const CONTROL_QUEUE: usize = 8;
/// Guard added to the reference-frame airtime when deriving the slot width.
pub const SLOT_GUARD_MS: u64 = 50;
pub const SLOT_MIN_MS: u64 = 100;
pub const SLOT_MAX_MS: u64 = 1500;
/// Quiet gap after a successful transmit.
pub const TX_GAP_MS: u64 = 30;
/// Delay between consecutive direct multi-ACK copies and the trailing ACK.
pub const MULTI_ACK_SPACING_MS: u64 = 300;
pub const TX_MAX_ATTEMPTS: u8 = 4;
/// A flood older than this many slot widths is dropped.
pub const FLOOD_MAX_AGE_SLOTS: u64 = 8;
/// Maximum time to hold TX on an elevated instantaneous RSSI (`int.thresh`)
/// before transmitting anyway.
pub const RSSI_BUSY_MAX_WAIT_MS: u64 = 2_000;

/// Decide whether an elevated instantaneous RSSI (`int.thresh`) should defer TX.
///
/// Starts a deferral window in `busy_since` on the first elevated reading and
/// returns `false` once [`RSSI_BUSY_MAX_WAIT_MS`] has elapsed so steady noise
/// cannot starve transmissions indefinitely.
pub fn should_defer_rssi_busy(
    busy_since: &mut Option<u64>,
    now_ms: u64,
    rssi_above_threshold: bool,
) -> bool {
    if !rssi_above_threshold {
        *busy_since = None;
        return false;
    }
    let since = *busy_since.get_or_insert(now_ms);
    now_ms.saturating_sub(since) < RSSI_BUSY_MAX_WAIT_MS
}

/// One packet waiting in a transmit lane.
#[derive(Clone, Copy, Debug)]
pub struct TxPacket {
    pub len: usize,
    pub data: [u8; 256],
    pub lane: TxLane,
    pub queued_at_ms: u64,
    pub due_at_ms: u64,
    pub hash: [u8; 8],
    pub attempts: u8,
}

/// One occupied flood-calendar slot.
#[derive(Clone, Copy)]
pub struct FloodSlot {
    pub req: TxPacket,
    pub slot_id: u64,
}

/// LoRa preamble length for a given spreading factor: 32 symbols for `sf <= 8`, 16 otherwise.
pub fn preamble_for(sf: u8) -> u16 {
    if sf <= 8 {
        32
    } else {
        16
    }
}

/// Duty-cycle percentage implied by the airtime factor setting.
pub fn tx_duty_pct(af_tenths: u8) -> i64 {
    1000 / (af_tenths as i64 + 10)
}

/// Airtime budget for a one-hour duty-cycle window.
pub fn tx_budget_max(af_tenths: u8) -> i64 {
    3_600_000 * tx_duty_pct(af_tenths) / 100
}

/// Slot width for the flood calendar, derived from the modem. A reference
/// frame of 128 bytes plus a guard keeps consecutive flood transmissions from
/// overlapping without quantizing short packets too coarsely.
pub fn slot_width_ms(sf: u8, bw_khz: u32, cr: u8, preamble: u16) -> u64 {
    let airtime = estimate_airtime_ms(128, sf, bw_khz, cr, preamble) as u64;
    (airtime + SLOT_GUARD_MS).clamp(SLOT_MIN_MS, SLOT_MAX_MS)
}

/// Scale a flood calendar slot width by `txdelay` relative to [`crate::state::DEFAULT_TX_DELAY_FACTOR`].
pub fn scaled_slot_width_ms(base_slot_ms: u64, tx_delay_factor: f32) -> u64 {
    if !tx_delay_factor.is_finite() {
        return base_slot_ms.clamp(SLOT_MIN_MS, SLOT_MAX_MS);
    }
    let scale = tx_delay_factor.clamp(0.0, crate::state::TX_DELAY_FACTOR_MAX)
        / crate::state::DEFAULT_TX_DELAY_FACTOR;
    ((base_slot_ms as f32 * scale + 0.5) as u64).clamp(SLOT_MIN_MS, SLOT_MAX_MS)
}

/// Holdoff delay in ms before relaying a direct-routed hop or TRACE packet.
pub fn direct_forward_delay_ms(airtime_ms: u32, direct_tx_delay_factor: f32) -> u64 {
    if !direct_tx_delay_factor.is_finite() || direct_tx_delay_factor <= 0.0 {
        return 0;
    }
    let factor = direct_tx_delay_factor.clamp(0.0, crate::state::TX_DELAY_FACTOR_MAX);
    ((airtime_ms as f32 * factor + 0.5) as u64).min(2_000)
}

/// Natural log of a positive `f32` (`no_std`, accurate to < 1e-5).
fn ln_pos(x: f32) -> f32 {
    const LN_2: f32 = core::f32::consts::LN_2;
    let bits = x.to_bits();
    let exp = ((bits >> 23) & 0xFF) as i32 - 127;
    let mant = f32::from_bits((bits & 0x007F_FFFF) | 0x3F80_0000);
    let t = (mant - 1.0) / (mant + 1.0);
    let t2 = t * t;
    let ln_mant = 2.0 * t * (1.0 + t2 * (1.0 / 3.0 + t2 * (1.0 / 5.0 + t2 * (1.0 / 7.0))));
    (exp as f32) * LN_2 + ln_mant
}

/// Exponential `e^y` for bounded exponents (`no_std`, accurate to < 1e-5).
fn exp_approx(y: f32) -> f32 {
    const LN_2: f32 = core::f32::consts::LN_2;
    const INV_LN_2: f32 = core::f32::consts::LOG2_E;
    let y = y.clamp(-20.0, 20.0);
    let scaled = y * INV_LN_2;
    let k = if scaled >= 0.0 {
        (scaled + 0.5) as i32
    } else {
        (scaled - 0.5) as i32
    };
    let r = y - (k as f32) * LN_2;
    let exp_r = 1.0 + r * (1.0 + r * (0.5 + r * (1.0 / 6.0 + r * (1.0 / 24.0 + r * (1.0 / 120.0)))));
    let pow2 = f32::from_bits(((k + 127) as u32) << 23);
    exp_r * pow2
}

fn powf_pos(base: f32, exp: f32) -> f32 {
    if base <= 0.0 {
        0.0
    } else {
        exp_approx(exp * ln_pos(base))
    }
}

/// SNR-scored pre-forwarding delay in ms for flood repeats when `rxdelay > 0`.
pub fn rx_delay_ms(rx_delay_base: f32, snr_db: i8, sf: u8, airtime_ms: u32) -> u64 {
    if !rx_delay_base.is_finite() || rx_delay_base <= 0.0 {
        return 0;
    }
    let snr_floor = match sf {
        0..=7 => -7.5f32,
        8 => -10.0,
        9 => -12.5,
        10 => -15.0,
        11 => -17.5,
        _ => -20.0,
    };
    let score = ((snr_db as f32 - snr_floor) / 10.0).clamp(0.0, 1.0);
    let mult = powf_pos(
        rx_delay_base.clamp(0.0, crate::state::RX_DELAY_BASE_MAX),
        0.85 - score,
    ) - 1.0;
    if mult <= 0.0 {
        0
    } else {
        ((mult * airtime_ms as f32 + 0.5) as u64).min(10_000)
    }
}

/// Maximum time to wait for `HeaderValid` after a `PreambleDetected` IRQ before
/// treating it as a false noise preamble and re-arming RX.
pub fn preamble_wait_ms(sf: u8, bw_khz: u32, preamble: u16) -> u64 {
    let bw_hz = ferrix_hal::radio::bw_khz_to_hz(bw_khz) as u64;
    if bw_hz == 0 {
        return 200;
    }
    let sym_us = ((1u64 << sf.min(12)) * 1_000_000) / bw_hz;
    let wait_ms = (preamble as u64 + 24) * sym_us / 1_000;
    wait_ms.clamp(80, 2_500)
}

/// Maximum time to wait for `RxDone` after `HeaderValid` before recovering RX.
pub fn packet_wait_ms(sf: u8, bw_khz: u32, cr: u8, preamble: u16) -> u64 {
    (estimate_airtime_ms(255, sf, bw_khz, cr, preamble) as u64 + 150).clamp(250, 4_000)
}

/// Place a flood in the first free slot at or after its hash-derived slot,
/// respecting any minimum `req.due_at_ms` anchor (e.g. from `rxdelay`).
pub fn assign_flood(
    floods: &mut [Option<FloodSlot>; FLOOD_SLOTS],
    req: TxPacket,
    now: u64,
    base: u64,
    slot_ms: u64,
    node_key: &[u8; 32],
) -> Result<(), TxPacket> {
    let anchor = req.due_at_ms.max(now);
    let current = anchor.saturating_sub(base) / slot_ms.max(1);
    let first = current + flood_slot(&req.hash, &node_key[..4], FLOOD_SLOTS) as u64;
    for slot_id in first..=current + FLOOD_SLOTS as u64 {
        let index = (slot_id % FLOOD_SLOTS as u64) as usize;
        if floods[index].is_none() {
            floods[index] = Some(FloodSlot { req, slot_id });
            return Ok(());
        }
    }
    Err(req)
}

/// Remember a cancellation that arrived before the packet was scheduled.
pub fn remember_cancel(
    cancelled: &mut Vec<([u8; 8], u64), 16>,
    hash: [u8; 8],
    now: u64,
) {
    cancelled.retain(|(_, at)| now.saturating_sub(*at) < 8000);
    if cancelled.len() >= 16 {
        let _ = cancelled.remove(0);
    }
    let _ = cancelled.push((hash, now));
}

/// Consume a remembered cancellation for this hash, if any.
pub fn take_cancelled(cancelled: &mut Vec<([u8; 8], u64), 16>, hash: [u8; 8]) -> bool {
    if let Some(index) = cancelled.iter().position(|(h, _)| *h == hash) {
        cancelled.remove(index);
        true
    } else {
        false
    }
}

/// Enqueue a flood packet: packets with a future `due_at_ms` (from `rxdelay`)
/// wait in `delayed` so they do not occupy the 4-slot calendar until due;
/// immediately due packets enter the calendar directly.
pub fn enqueue_flood(
    floods: &mut [Option<FloodSlot>; FLOOD_SLOTS],
    delayed: &mut Vec<TxPacket, DELAYED_FLOODS>,
    req: TxPacket,
    now: u64,
    base: u64,
    slot_ms: u64,
    node_key: &[u8; 32],
) -> Result<(), TxPacket> {
    if req.due_at_ms > now {
        delayed.push(req)
    } else {
        assign_flood(floods, req, now, base, slot_ms, node_key)
    }
}

/// Promote delayed floods whose `due_at_ms <= now` into the flood calendar.
///
/// Evicts delayed floods that sat past `FLOOD_MAX_AGE_SLOTS * slot_ms` after
/// their due time and returns how many stale entries were evicted. If the
/// calendar is temporarily full, a due flood stays queued until a slot frees.
pub fn promote_delayed_floods(
    delayed: &mut Vec<TxPacket, DELAYED_FLOODS>,
    floods: &mut [Option<FloodSlot>; FLOOD_SLOTS],
    now: u64,
    base: u64,
    slot_ms: u64,
    node_key: &[u8; 32],
) -> u32 {
    let max_age = FLOOD_MAX_AGE_SLOTS.saturating_mul(slot_ms);
    let mut stale = 0u32;
    let mut idx = 0usize;
    while idx < delayed.len() {
        let due = delayed[idx].due_at_ms;
        if due > now {
            idx += 1;
            continue;
        }
        if now > due.saturating_add(max_age) {
            delayed.remove(idx);
            stale = stale.saturating_add(1);
            continue;
        }
        let req = delayed[idx];
        if assign_flood(floods, req, now, base, slot_ms, node_key).is_ok() {
            delayed.remove(idx);
        } else {
            idx += 1;
        }
    }
    stale
}

/// Drop a delayed flood by hash before it enters the calendar.
pub fn cancel_delayed_flood(delayed: &mut Vec<TxPacket, DELAYED_FLOODS>, hash: [u8; 8]) -> bool {
    if let Some(index) = delayed.iter().position(|req| req.hash == hash) {
        delayed.remove(index);
        true
    } else {
        false
    }
}

/// Earliest future `due_at_ms` among delayed floods strictly after `now`.
pub fn next_delayed_flood_due(delayed: &[TxPacket], now: u64) -> Option<u64> {
    delayed
        .iter()
        .filter(|req| req.due_at_ms > now)
        .map(|req| req.due_at_ms)
        .min()
}

/// Drop a scheduled flood by hash.
pub fn cancel_slot(floods: &mut [Option<FloodSlot>; FLOOD_SLOTS], hash: [u8; 8]) -> bool {
    for slot in floods.iter_mut() {
        if slot.as_ref().is_some_and(|s| s.req.hash == hash) {
            *slot = None;
            return true;
        }
    }
    false
}

/// Earliest due flood at or before `now`: `(index, due_ms)`.
pub fn due_flood(
    floods: &[Option<FloodSlot>; FLOOD_SLOTS],
    now: u64,
    base: u64,
    slot_ms: u64,
) -> Option<(usize, u64)> {
    floods
        .iter()
        .enumerate()
        .filter_map(|(index, slot)| {
            slot.as_ref().map(|s| {
                (
                    index,
                    base.saturating_add(s.slot_id.saturating_mul(slot_ms)),
                )
            })
        })
        .filter(|(_, due)| *due <= now)
        .min_by_key(|(_, due)| *due)
}

/// Earliest due flood regardless of `now`.
pub fn next_flood_due(
    floods: &[Option<FloodSlot>; FLOOD_SLOTS],
    base: u64,
    slot_ms: u64,
) -> Option<u64> {
    floods
        .iter()
        .filter_map(|slot| {
            slot.as_ref()
                .map(|s| base.saturating_add(s.slot_id.saturating_mul(slot_ms)))
        })
        .min()
}

/// Recompute pending flood `slot_id`s relative to a new `(now, new_slot_ms)`
/// clock anchor so changing `slot_ms` or resetting `base = now` preserves
/// scheduled due times. Evicts slots that are already older than
/// `FLOOD_MAX_AGE_SLOTS * old_slot_ms` and returns how many were evicted.
pub fn rebase_floods(
    floods: &mut [Option<FloodSlot>; FLOOD_SLOTS],
    now: u64,
    old_base: u64,
    old_slot_ms: u64,
    new_slot_ms: u64,
) -> u32 {
    let denom = new_slot_ms.max(1);
    let max_age = FLOOD_MAX_AGE_SLOTS.saturating_mul(old_slot_ms);
    let mut stale = 0u32;
    for slot in floods.iter_mut() {
        if let Some(s) = slot {
            let old_due = old_base.saturating_add(s.slot_id.saturating_mul(old_slot_ms));
            if now > old_due.saturating_add(max_age) {
                *slot = None;
                stale = stale.saturating_add(1);
            } else {
                let rem_ms = old_due.saturating_sub(now);
                s.slot_id = rem_ms.div_ceil(denom);
            }
        }
    }
    stale
}

/// Refill control (25%) and flood (75%) duty-cycle airtime budgets (control may borrow unused flood budget, see `control_can_send`) using
/// sub-millisecond remainders (`1 / 10_000` ms units) so frequent wakeups never
/// truncate accrued airtime to zero.
pub fn refill_budgets(
    elapsed_ms: i64,
    duty_pct: i64,
    control_max: i64,
    flood_max: i64,
    control_budget_ms: &mut i64,
    flood_budget_ms: &mut i64,
    control_rem: &mut i64,
    flood_rem: &mut i64,
) {
    if elapsed_ms > 0 && duty_pct > 0 {
        let c_num = *control_rem + elapsed_ms * duty_pct * 25;
        let c_add = c_num / 10_000;
        *control_rem = c_num % 10_000;
        *control_budget_ms = (*control_budget_ms + c_add).min(control_max);
        if *control_budget_ms >= control_max {
            *control_rem = 0;
        }

        let f_num = *flood_rem + elapsed_ms * duty_pct * 75;
        let f_add = f_num / 10_000;
        *flood_rem = f_num % 10_000;
        *flood_budget_ms = (*flood_budget_ms + f_add).min(flood_max);
        if *flood_budget_ms >= flood_max {
            *flood_rem = 0;
        }
    }
    *control_budget_ms = (*control_budget_ms).min(control_max);
    *flood_budget_ms = (*flood_budget_ms).min(flood_max);
}

/// Whether a control-lane packet needing `airtime_ms` fits the duty-cycle
/// budget. The control lane spends its own 25% share first and borrows the
/// unused remainder from the flood share, so an ACK is not held back while
/// flood budget sits idle. Floods never borrow from the control share, which
/// keeps ACK headroom reserved.
pub fn control_can_send(control_budget_ms: i64, flood_budget_ms: i64, airtime_ms: i64) -> bool {
    control_budget_ms.max(0) + flood_budget_ms.max(0) >= airtime_ms
}

/// Priority rank (`0..=3`, lower is higher priority) for a packet in [`TxLane::Control`]:
/// - `0`: direct `ACK`, `MULTIPART`, `TXT_MSG`, `REQ`, `RESPONSE`
/// - `1`: direct `PATH`, or flood `ACK`, `MULTIPART`, `TXT_MSG`, `REQ`, `RESPONSE`, `ANON_REQ`
/// - `2`: flood `PATH`, or `GRP_TXT`, `GRP_DATA`
/// - `3`: `TRACE`, `CONTROL`, `RAW_CUSTOM`, and any other payload types
pub fn control_priority(header: u8) -> u8 {
    use meshcore_wire::packet::{
        PAYLOAD_TYPE_ACK, PAYLOAD_TYPE_ANON_REQ, PAYLOAD_TYPE_GRP_DATA, PAYLOAD_TYPE_GRP_TXT,
        PAYLOAD_TYPE_MULTIPART, PAYLOAD_TYPE_PATH, PAYLOAD_TYPE_REQ, PAYLOAD_TYPE_RESPONSE,
        PAYLOAD_TYPE_TXT_MSG, ROUTE_TYPE_FLOOD, ROUTE_TYPE_TRANSPORT_FLOOD,
    };
    let route = header & 0x03;
    let is_flood = route == ROUTE_TYPE_FLOOD || route == ROUTE_TYPE_TRANSPORT_FLOOD;
    let payload_type = (header >> 2) & 0x0F;
    match (is_flood, payload_type) {
        (
            false,
            PAYLOAD_TYPE_ACK
            | PAYLOAD_TYPE_MULTIPART
            | PAYLOAD_TYPE_TXT_MSG
            | PAYLOAD_TYPE_REQ
            | PAYLOAD_TYPE_RESPONSE,
        ) => 0,
        (false, PAYLOAD_TYPE_PATH)
        | (
            true,
            PAYLOAD_TYPE_ACK
            | PAYLOAD_TYPE_MULTIPART
            | PAYLOAD_TYPE_TXT_MSG
            | PAYLOAD_TYPE_REQ
            | PAYLOAD_TYPE_RESPONSE
            | PAYLOAD_TYPE_ANON_REQ,
        ) => 1,
        (true, PAYLOAD_TYPE_PATH) | (_, PAYLOAD_TYPE_GRP_TXT | PAYLOAD_TYPE_GRP_DATA) => 2,
        _ => 3,
    }
}

/// Index of the highest-priority control-lane packet due at or before `now`.
/// Ties within the same priority class are broken by `(due_at_ms, queued_at_ms)` (FIFO).
pub fn due_control(control: &[TxPacket], now: u64) -> Option<usize> {
    control
        .iter()
        .enumerate()
        .filter(|(_, req)| req.due_at_ms <= now)
        .min_by_key(|(_, req)| {
            (
                control_priority(req.data[0]),
                req.due_at_ms,
                req.queued_at_ms,
            )
        })
        .map(|(idx, _)| idx)
}

/// Charge a sent control packet: own budget first, then the flood budget.
pub fn charge_control(control_budget_ms: &mut i64, flood_budget_ms: &mut i64, airtime_ms: i64) {
    let from_control = airtime_ms.min((*control_budget_ms).max(0));
    *control_budget_ms -= from_control;
    *flood_budget_ms = (*flood_budget_ms - (airtime_ms - from_control)).max(0);
}

#[cfg(test)]
mod tests {
    use super::*;
    use meshcore_wire::packet::{
        PAYLOAD_TYPE_ACK, PAYLOAD_TYPE_GRP_TXT, PAYLOAD_TYPE_PATH, PAYLOAD_TYPE_TXT_MSG,
        ROUTE_TYPE_DIRECT, ROUTE_TYPE_FLOOD,
    };

    #[test]
    fn control_borrows_idle_flood_budget() {
        // 25% share is exhausted but the flood share is full: the ACK may go.
        assert!(control_can_send(0, 300, 120));
        assert!(!control_can_send(0, 100, 120));
        assert!(control_can_send(40, 80, 120));
    }

    #[test]
    fn control_spends_its_own_budget_before_borrowing() {
        let (mut c, mut f) = (50, 300);
        charge_control(&mut c, &mut f, 120);
        assert_eq!((c, f), (0, 230));
        let (mut c, mut f) = (200, 300);
        charge_control(&mut c, &mut f, 120);
        assert_eq!((c, f), (80, 300));
    }

    #[test]
    fn charge_never_drives_budgets_negative() {
        let (mut c, mut f) = (0, 10);
        charge_control(&mut c, &mut f, 120);
        assert_eq!((c, f), (0, 0));
    }

    #[test]
    fn due_control_prioritizes_direct_dm_and_ack_over_group_and_path() {
        let make = |route: u8, payload: u8, queued_at_ms: u64, due_at_ms: u64| {
            let mut req = packet(queued_at_ms as u8);
            req.lane = TxLane::Control;
            req.data[0] = (payload << 2) | (route & 0x03);
            req.queued_at_ms = queued_at_ms;
            req.due_at_ms = due_at_ms;
            req
        };
        let queue = [
            make(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_GRP_TXT, 10, 10), // prio 2
            make(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_PATH, 20, 20),    // prio 2
            make(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_TXT_MSG, 30, 30), // prio 1
            make(ROUTE_TYPE_DIRECT, PAYLOAD_TYPE_ACK, 40, 40),    // prio 0
            make(ROUTE_TYPE_DIRECT, PAYLOAD_TYPE_TXT_MSG, 50, 50), // prio 0 (later)
        ];
        // At t=50, direct ACK (queued at 40) beats earlier flooded packets and later direct DM.
        assert_eq!(due_control(&queue, 50), Some(3));
        // At t=35, direct ACK is not yet due (due at 40), so flooded TXT_MSG (prio 1) wins.
        assert_eq!(due_control(&queue, 35), Some(2));
        // At t=25, both prio 2 packets are due; earlier due/queued (index 0) wins FIFO tie-break.
        assert_eq!(due_control(&queue, 25), Some(0));
    }

    fn packet(hash: u8) -> TxPacket {
        TxPacket {
            len: 16,
            data: [0u8; 256],
            lane: TxLane::Flood,
            queued_at_ms: 0,
            due_at_ms: 0,
            hash: [hash; 8],
            attempts: 0,
        }
    }

    #[test]
    fn budget_matches_the_airtime_factor() {
        assert_eq!(tx_duty_pct(90), 10);
        assert_eq!(tx_budget_max(90), 360_000);
        assert_eq!(tx_duty_pct(0), 100);
        assert_eq!(tx_budget_max(0), 3_600_000);
    }

    #[test]
    fn budget_refill_does_not_lose_sub_ms_ticks() {
        let control_max = 90_000;
        let flood_max = 270_000;
        let mut c = 0;
        let mut f = 0;
        let mut c_rem = 0;
        let mut f_rem = 0;
        // 1,000 ticks of 1 ms at 10% duty cycle must accrue 25 ms control and 75 ms flood.
        for _ in 0..1_000 {
            refill_budgets(1, 10, control_max, flood_max, &mut c, &mut f, &mut c_rem, &mut f_rem);
        }
        assert_eq!(c, 25);
        assert_eq!(f, 75);
        assert_eq!(c_rem, 0);
        assert_eq!(f_rem, 0);
    }

    #[test]
    fn slot_width_is_clamped() {
        assert!(slot_width_ms(7, 125, 5, 16) >= SLOT_MIN_MS);
        assert_eq!(slot_width_ms(12, 7, 5, 32), SLOT_MAX_MS);
    }

    #[test]
    fn flood_assignment_and_cancellation() {
        let mut floods = [None; FLOOD_SLOTS];
        let req = packet(1);
        assign_flood(&mut floods, req, 0, 0, 500, &[9u8; 32]).unwrap();
        let scheduled = floods.iter().flatten().next().copied().unwrap();
        assert_eq!(scheduled.req.hash, [1u8; 8]);
        assert!(cancel_slot(&mut floods, [1u8; 8]));
        assert!(floods.iter().all(Option::is_none));
        assert!(!cancel_slot(&mut floods, [1u8; 8]));
    }

    #[test]
    fn rebase_preserves_due_time_and_evicts_stale() {
        let mut floods = [None; FLOOD_SLOTS];
        floods[0] = Some(FloodSlot {
            req: packet(1),
            slot_id: 5, // due at 0 + 5*500 = 2500
        });
        floods[1] = Some(FloodSlot {
            req: packet(2),
            slot_id: 1, // due at 500 -> stale if now > 500 + 8*500 = 4500
        });
        let stale = rebase_floods(&mut floods, 1_500, 0, 500, 250);
        assert_eq!(stale, 0);
        // slot 0: rem = 2500 - 1500 = 1000 -> 1000 / 250 = 4 -> new due = 1500 + 4*250 = 2500
        assert_eq!(floods[0].unwrap().slot_id, 4);
        // slot 1: already past due (500 <= 1500), not yet stale -> clamped to slot 0 (immediately due)
        assert_eq!(floods[1].unwrap().slot_id, 0);

        // Now advance past stale threshold for slot 1 (due 1500, max_age = 8*250 = 2000),
        // while slot 0 (due 2500, 2500 + 2000 = 4500 >= 4000) remains valid.
        let stale2 = rebase_floods(&mut floods, 4_000, 1_500, 250, 250);
        assert_eq!(stale2, 1);
        assert!(floods[1].is_none());
        assert!(floods[0].is_some());
    }

    #[test]
    fn calendar_is_full_after_four_floods() {
        let mut floods = [None; FLOOD_SLOTS];
        for hash in 0..FLOOD_SLOTS as u8 {
            assign_flood(&mut floods, packet(hash), 0, 0, 500, &[9u8; 32]).unwrap();
        }
        assert!(assign_flood(&mut floods, packet(99), 0, 0, 500, &[9u8; 32]).is_err());
    }

    #[test]
    fn due_and_next_use_the_slot_clock() {
        let mut floods = [None; FLOOD_SLOTS];
        assign_flood(&mut floods, packet(3), 0, 0, 500, &[9u8; 32]).unwrap();
        let due = next_flood_due(&floods, 0, 500).unwrap();
        assert!(due > 0);
        assert!(due_flood(&floods, due - 1, 0, 500).is_none());
        let (index, at) = due_flood(&floods, due, 0, 500).unwrap();
        assert_eq!(at, due);
        assert!(floods[index].is_some());
    }

    #[test]
    fn remembered_cancellations_expire() {
        let mut cancelled = Vec::new();
        remember_cancel(&mut cancelled, [4u8; 8], 1_000);
        assert!(take_cancelled(&mut cancelled, [4u8; 8]));
        assert!(!take_cancelled(&mut cancelled, [4u8; 8]));
        remember_cancel(&mut cancelled, [5u8; 8], 1_000);
        remember_cancel(&mut cancelled, [6u8; 8], 10_000);
        assert_eq!(cancelled.len(), 1);
        assert_eq!(cancelled[0].0, [6u8; 8]);
    }

    #[test]
    fn rx_wait_bounds_scale_with_modem_and_stay_bounded() {
        let sf7_preamble = preamble_wait_ms(7, 62, 32);
        let sf7_pkt = packet_wait_ms(7, 62, 5, 32);
        assert!(sf7_preamble >= 80 && sf7_preamble <= 150);
        assert!(sf7_pkt > sf7_preamble && sf7_pkt < 1_500);

        let sf12_preamble = preamble_wait_ms(12, 62, 16);
        let sf12_pkt = packet_wait_ms(12, 62, 5, 16);
        assert!(sf12_preamble <= 2_500);
        assert!(sf12_pkt <= 4_000);
    }

    #[test]
    fn txdelay_scales_slot_width_around_default() {
        assert_eq!(scaled_slot_width_ms(300, 0.5), 300);
        assert_eq!(scaled_slot_width_ms(300, 1.0), 600);
        assert_eq!(scaled_slot_width_ms(300, 0.25), 150);
        assert_eq!(scaled_slot_width_ms(300, 0.0), SLOT_MIN_MS);
        assert_eq!(scaled_slot_width_ms(900, 2.0), SLOT_MAX_MS);
    }

    #[test]
    fn direct_forward_delay_scales_with_airtime() {
        assert_eq!(direct_forward_delay_ms(200, 0.0), 0);
        assert_eq!(direct_forward_delay_ms(200, 0.2), 40);
        assert_eq!(direct_forward_delay_ms(200, 1.0), 200);
        assert_eq!(direct_forward_delay_ms(2_000, 2.0), 2_000);
    }

    #[test]
    fn rx_delay_scores_snr_and_anchors_flood_slot() {
        assert_eq!(rx_delay_ms(0.0, -5, 10, 200), 0);
        // Strong signal (score = 1.0) yields 0 delay; weak signal yields longer delay.
        assert_eq!(rx_delay_ms(10.0, 5, 10, 200), 0);
        let weak = rx_delay_ms(10.0, -15, 10, 200);
        let expected = ((10.0f32.powf(0.85) - 1.0) * 200.0 + 0.5) as u64;
        assert!((weak as i64 - expected as i64).abs() <= 1, "got {weak}, expected {expected}");

        let mut floods = [None; FLOOD_SLOTS];
        let mut pkt = packet(7);
        pkt.due_at_ms = 2_000;
        assign_flood(&mut floods, pkt, 0, 0, 500, &[9u8; 32]).unwrap();
        let due = next_flood_due(&floods, 0, 500).unwrap();
        assert!(due >= 2_000);
    }

    #[test]
    fn delayed_floods_do_not_block_calendar_and_enforce_capacity() {
        let mut floods = [None; FLOOD_SLOTS];
        let mut delayed: Vec<TxPacket, DELAYED_FLOODS> = Vec::new();
        let key = [9u8; 32];

        // Fill the 4-entry delayed waiting list with future-due floods.
        for i in 0..DELAYED_FLOODS as u8 {
            let mut pkt = packet(10 + i);
            pkt.due_at_ms = 5_000 + (i as u64) * 500;
            enqueue_flood(&mut floods, &mut delayed, pkt, 0, 0, 500, &key).unwrap();
        }
        assert_eq!(delayed.len(), DELAYED_FLOODS);
        assert!(floods.iter().all(|s| s.is_none()));

        // A 5th delayed flood (capacity + 1) is dropped rather than evicting.
        let mut overflow = packet(99);
        overflow.due_at_ms = 9_000;
        assert!(enqueue_flood(&mut floods, &mut delayed, overflow, 0, 0, 500, &key).is_err());

        // An immediate flood still enters the 4-slot calendar freely.
        let immediate = packet(1);
        enqueue_flood(&mut floods, &mut delayed, immediate, 0, 0, 500, &key).unwrap();
        assert_eq!(floods.iter().filter(|s| s.is_some()).count(), 1);
        assert_eq!(next_delayed_flood_due(&delayed, 0), Some(5_000));

        // Overhear-and-cancel removes a delayed flood before promotion.
        assert!(cancel_delayed_flood(&mut delayed, [11u8; 8]));
        assert_eq!(delayed.len(), DELAYED_FLOODS - 1);

        // At t=5000 only the first delayed flood promotes into the calendar.
        assert_eq!(promote_delayed_floods(&mut delayed, &mut floods, 5_000, 0, 500, &key), 0);
        assert_eq!(delayed.len(), DELAYED_FLOODS - 2);
        assert_eq!(floods.iter().filter(|s| s.is_some()).count(), 2);

        // Fill the remaining 2 calendar slots so the calendar is full.
        enqueue_flood(&mut floods, &mut delayed, packet(2), 5_000, 0, 500, &key).unwrap();
        enqueue_flood(&mut floods, &mut delayed, packet(3), 5_000, 0, 500, &key).unwrap();
        assert_eq!(floods.iter().filter(|s| s.is_some()).count(), FLOOD_SLOTS);

        // When due while the calendar is full, delayed floods stay queued (not dropped).
        assert_eq!(promote_delayed_floods(&mut delayed, &mut floods, 6_500, 0, 500, &key), 0);
        assert_eq!(delayed.len(), DELAYED_FLOODS - 2);

        // Once a due delayed flood ages past FLOOD_MAX_AGE_SLOTS * slot_ms, it is evicted as stale.
        let stale_t = 6_000 + FLOOD_MAX_AGE_SLOTS * 500 + 1;
        assert_eq!(promote_delayed_floods(&mut delayed, &mut floods, stale_t, 0, 500, &key), 1);
        assert_eq!(delayed.len(), 1);
    }

    #[test]
    fn control_queue_capacity_and_direct_delay_ordering() {
        let mut control: Vec<TxPacket, CONTROL_QUEUE> = Vec::new();
        let make = |id: u8, due_at_ms: u64, queued_at_ms: u64| {
            let mut req = packet(id);
            req.lane = TxLane::Control;
            req.data[0] = (PAYLOAD_TYPE_TXT_MSG << 2) | ROUTE_TYPE_DIRECT;
            req.due_at_ms = due_at_ms;
            req.queued_at_ms = queued_at_ms;
            req
        };

        // Fill all CONTROL_QUEUE entries with direct-relay packets held by direct.txdelay.
        for i in 0..CONTROL_QUEUE as u8 {
            let due = 1_000 + ((CONTROL_QUEUE as u64 - i as u64) * 100);
            control.push(make(i + 1, due, i as u64)).unwrap();
        }
        assert_eq!(control.len(), CONTROL_QUEUE);

        // Capacity + 1 push is rejected cleanly rather than panicking or evicting.
        assert!(control.push(make(99, 1_050, 99)).is_err());

        // Nothing is due before the earliest direct.txdelay holdoff expires.
        assert_eq!(due_control(&control, 1_099), None);

        // Entries dequeue in ascending due_at_ms order as time advances.
        let mut drained = Vec::<u8, CONTROL_QUEUE>::new();
        for step in 1..=CONTROL_QUEUE as u64 {
            let now = 1_000 + step * 100;
            let idx = due_control(&control, now).expect("delayed direct packet should be due");
            let req = control.remove(idx);
            drained.push(req.hash[0]).unwrap();
        }
        assert!(control.is_empty());
        assert_eq!(drained.as_slice(), &[8, 7, 6, 5, 4, 3, 2, 1]);
    }

    #[test]
    fn rssi_busy_defers_until_max_wait_and_resets_when_clear() {
        let mut busy_since = None;

        // First elevated reading starts the deferral window.
        assert!(should_defer_rssi_busy(&mut busy_since, 10_000, true));
        assert_eq!(busy_since, Some(10_000));
        assert!(should_defer_rssi_busy(
            &mut busy_since,
            10_000 + RSSI_BUSY_MAX_WAIT_MS - 1,
            true
        ));

        // Once the max wait elapses, stop deferring so steady noise cannot starve TX.
        assert!(!should_defer_rssi_busy(
            &mut busy_since,
            10_000 + RSSI_BUSY_MAX_WAIT_MS,
            true
        ));

        // A clear reading resets the window for the next burst of interference.
        assert!(!should_defer_rssi_busy(&mut busy_since, 15_000, false));
        assert_eq!(busy_since, None);
        assert!(should_defer_rssi_busy(&mut busy_since, 16_000, true));
        assert_eq!(busy_since, Some(16_000));
    }
}
