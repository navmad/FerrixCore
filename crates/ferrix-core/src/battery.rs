//! Battery percentage, OCV curve, and smoothing helpers.

/// A single Li-ion cell is protection-cut well above 2 V. Lower readings are
/// ADC noise, a failed sample, or a board without a battery.
pub const MIN_PLAUSIBLE_BATTERY_MV: u16 = 2000;

/// Number of SAADC counts at full scale (12-bit).
pub const ADC_FULL_SCALE_COUNTS: u32 = 4096;

/// Convert a 12-bit SAADC reading to battery millivolts.
///
/// `scale_num` is `divider_ratio * full_scale_mv` rounded for any gain trim:
/// the result is `raw * scale_num / 4096`. With the internal 0.6 V reference
/// and gain 1/6 the full scale is 3600 mV, so a 2:1 divider gives 7200.
pub fn adc_raw_to_millivolts(raw: u16, scale_num: u32) -> u16 {
    let mv = (raw as u32 * scale_num) / ADC_FULL_SCALE_COUNTS;
    mv.min(u16::MAX as u32) as u16
}

/// Filtered battery voltage threshold at or below which automatic low-battery
/// shutdown triggers (safely above a single-cell LiPo hardware BMS cutoff).
pub const LOW_BATTERY_SHUTDOWN_MV: u16 = 3150;

/// Consecutive battery samples (sampled every 10 s -> 60 s sustained) below
/// [`LOW_BATTERY_SHUTDOWN_MV`] required before entering System OFF.
pub const LOW_BATTERY_SHUTDOWN_SAMPLES: u8 = 6;

/// Single-cell LiPo open-circuit voltage table in 5% steps from 100% down to
/// 0% (21-point 3.7 V LiPo discharge curve, 4200..3270 mV).
const OCV_TABLE_MV: [u16; 21] = [
    4200, // 100%
    4150, //  95%
    4110, //  90%
    4080, //  85%
    4020, //  80%
    3980, //  75%
    3950, //  70%
    3910, //  65%
    3870, //  60%
    3850, //  55%
    3840, //  50%
    3820, //  45%
    3800, //  40%
    3790, //  35%
    3770, //  30%
    3750, //  25%
    3730, //  20%
    3710, //  15%
    3690, //  10%
    3610, //   5%
    3270, //   0%
];

/// Convert millivolts to an estimated state-of-charge percentage using the
/// 21-point LiPo OCV discharge curve.
pub fn millivolts_to_percentage(mv: u16) -> u8 {
    if mv == 0 || mv <= OCV_TABLE_MV[OCV_TABLE_MV.len() - 1] {
        return 0;
    }
    if mv >= OCV_TABLE_MV[0] {
        return 100;
    }

    let seg_pct = 5u32;
    for i in 1..OCV_TABLE_MV.len() {
        if mv >= OCV_TABLE_MV[i] {
            let pct_low = 100u32 - (i as u32) * seg_pct;
            let num = (mv - OCV_TABLE_MV[i]) as u32 * seg_pct;
            let den = (OCV_TABLE_MV[i - 1] - OCV_TABLE_MV[i]) as u32;
            return (pct_low + num / den) as u8;
        }
    }

    0
}

/// Apply `>= 2%` hysteresis to displayed battery percentage while allowing
/// exact `0%` / `100%` endpoints to latch.
pub fn apply_percentage_hysteresis(current_pct: u8, new_pct: u8) -> u8 {
    if new_pct == 0 || new_pct == 100 || new_pct.abs_diff(current_pct) >= 2 {
        new_pct
    } else {
        current_pct
    }
}

/// Exponential moving average (`alpha = 1/4`) over battery millivolt samples
/// to damp transient load sags and charger ripple.
#[derive(Clone, Copy, Debug, Default)]
pub struct BatteryMvFilter {
    filtered_mv: Option<u16>,
}

impl BatteryMvFilter {
    pub const fn new() -> Self {
        Self { filtered_mv: None }
    }

    pub fn update(&mut self, sample_mv: u16) -> u16 {
        let next = match self.filtered_mv {
            None => sample_mv,
            Some(prev) => ((prev as u32 * 3 + sample_mv as u32 + 2) / 4) as u16,
        };
        self.filtered_mv = Some(next);
        next
    }
}

/// Tracks consecutive low-battery samples to trigger automatic System OFF only
/// on a sustained drop while running on battery power.
#[derive(Clone, Copy, Debug, Default)]
pub struct LowBatteryMonitor {
    consecutive_low: u8,
}

impl LowBatteryMonitor {
    pub const fn new() -> Self {
        Self { consecutive_low: 0 }
    }

    /// Record one filtered battery reading (`mv`) and whether USB VBUS power
    /// is present. Returns `true` once `mv <= LOW_BATTERY_SHUTDOWN_MV` holds
    /// for [`LOW_BATTERY_SHUTDOWN_SAMPLES`] consecutive readings off USB power.
    pub fn update(&mut self, mv: u16, usb_powered: bool) -> bool {
        if usb_powered || mv < MIN_PLAUSIBLE_BATTERY_MV || mv > LOW_BATTERY_SHUTDOWN_MV {
            self.consecutive_low = 0;
            return false;
        }
        self.consecutive_low = self.consecutive_low.saturating_add(1);
        self.consecutive_low >= LOW_BATTERY_SHUTDOWN_SAMPLES
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn adc_raw_to_millivolts_thinknode_scale() {
        // ThinkNode M1: 2:1 divider, 3.6 V full scale, +0.5% gain trim.
        assert_eq!(adc_raw_to_millivolts(4095, 7236), 7234);
        assert_eq!(adc_raw_to_millivolts(0, 7236), 0);
        assert_eq!(adc_raw_to_millivolts(2377, 7236), 4199);
        assert_eq!(adc_raw_to_millivolts(2094, 7236), 3699);
    }

    #[test]
    fn adc_raw_to_millivolts_wio_scale() {
        // Wio Tracker L1 Pro: 2:1 divider, 3.6 V full scale, no trim.
        assert_eq!(adc_raw_to_millivolts(2389, 7200), 4199);
        assert_eq!(adc_raw_to_millivolts(u16::MAX, 7200), u16::MAX);
    }

    #[test]
    fn percentage_curve() {
        assert_eq!(millivolts_to_percentage(0), 0);
        assert_eq!(millivolts_to_percentage(4250), 100);
        assert_eq!(millivolts_to_percentage(4200), 100);
        assert_eq!(millivolts_to_percentage(4150), 95);
        assert_eq!(millivolts_to_percentage(4000), 77);
        assert_eq!(millivolts_to_percentage(3840), 50);
        assert_eq!(millivolts_to_percentage(3770), 30);
        assert_eq!(millivolts_to_percentage(3690), 10);
        assert_eq!(millivolts_to_percentage(3610), 5);
        assert_eq!(millivolts_to_percentage(3270), 0);
        assert_eq!(millivolts_to_percentage(3200), 0);

        // Verify strictly decreasing knots and monotonic percentage across the full range.
        for pair in OCV_TABLE_MV.windows(2) {
            assert!(pair[0] > pair[1], "OCV table must be strictly decreasing");
        }
        for (idx, &mv) in OCV_TABLE_MV.iter().enumerate() {
            let expected = (100 - idx * 5) as u8;
            assert_eq!(millivolts_to_percentage(mv), expected, "knot {mv} mV");
        }
        let mut prev = 0u8;
        for mv in 3200..=4250 {
            let pct = millivolts_to_percentage(mv);
            assert!(pct >= prev, "non-monotonic at {mv} mV: {pct} < {prev}");
            prev = pct;
        }
    }

    #[test]
    fn low_battery_monitor_requires_sustained_drop_off_usb() {
        let mut mon = LowBatteryMonitor::new();

        // Five consecutive low readings are not enough yet.
        for _ in 0..(LOW_BATTERY_SHUTDOWN_SAMPLES - 1) {
            assert!(!mon.update(LOW_BATTERY_SHUTDOWN_MV, false));
        }
        // A single recovery above threshold resets the debounce window.
        assert!(!mon.update(LOW_BATTERY_SHUTDOWN_MV + 1, false));
        for _ in 0..(LOW_BATTERY_SHUTDOWN_SAMPLES - 1) {
            assert!(!mon.update(3050, false));
        }
        // Plugging in USB suppresses shutdown and resets the counter.
        assert!(!mon.update(2950, true));
        assert!(!mon.update(3050, false));

        // Implausible / no-battery readings never trigger shutdown and reset the counter.
        assert!(!mon.update(0, false));
        assert!(!mon.update(MIN_PLAUSIBLE_BATTERY_MV - 1, false));

        // Six consecutive low readings on battery trigger shutdown.
        for _ in 0..(LOW_BATTERY_SHUTDOWN_SAMPLES - 1) {
            assert!(!mon.update(LOW_BATTERY_SHUTDOWN_MV, false));
        }
        assert!(mon.update(LOW_BATTERY_SHUTDOWN_MV, false));
    }

    #[test]
    fn smoother_damps_ripple_without_bouncing() {
        let mut filter = BatteryMvFilter::new();
        let mv0 = filter.update(4169);
        let mut pct = millivolts_to_percentage(mv0);
        assert_eq!(pct, 96);

        // Observed 18 mV ripple on USB charger must not oscillate percentage.
        for sample in [4151, 4158, 4169, 4151, 4153, 4169] {
            let mv = filter.update(sample);
            pct = apply_percentage_hysteresis(pct, millivolts_to_percentage(mv));
            assert_eq!(pct, 96);
        }

        // Sustained discharge updates cleanly once it clears hysteresis.
        for _ in 0..10 {
            let mv = filter.update(3950);
            pct = apply_percentage_hysteresis(pct, millivolts_to_percentage(mv));
        }
        assert!(pct <= 73);
    }
}
