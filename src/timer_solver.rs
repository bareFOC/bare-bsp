//! Build-time MCU pin-AF timer auto-assignment solver.
//!
//! Resolves PWM timer peripherals and channels from bare pin names (e.g. `"PA8"`, `"PB5"`)
//! using per-MCU alternate-function tables, eliminating manual `pwm_timer` and `timer`
//! fields from `barefoc.cfg`.

use crate::schema::PinSpec;
use crate::schema::board::MotorDriverConfig;
use std::collections::{BTreeMap, BTreeSet};

/// A single hardware timer channel capability for a pin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimerCap {
    pub timer: &'static str,
    pub channel: u8,
    pub complementary: bool,
}

/// Assignment result for a single gate-driver input pin.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PinAssignment {
    Pwm {
        timer: String,
        timer_idx: usize,
        channel: u8,
    },
    GpioDir,
}

/// Solved 3-PWM half-bridge assignment (single timer, 3 channels).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Solved3Pwm {
    pub timer: String,
    pub channels: [u8; 3],
}

/// Solved 6-PWM complementary half-bridge assignment (single timer, 3 complementary pairs).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Solved6Pwm {
    pub timer: String,
    pub channels: [u8; 3],
}

/// Solved assignment for one H-bridge.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SolvedBridge {
    pub index: usize,
    pub in1: PinAssignment,
    pub in2: PinAssignment,
}

/// Solved multi-bridge H-bridge assignment.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SolvedHBridges {
    pub timers: Vec<String>,
    pub bridges: Vec<SolvedBridge>,
}

const fn tc(timer: &'static str, channel: u8, complementary: bool) -> TimerCap {
    TimerCap {
        timer,
        channel,
        complementary,
    }
}

const RP_SLICES: [&str; 12] = [
    "PWM_SLICE0",
    "PWM_SLICE1",
    "PWM_SLICE2",
    "PWM_SLICE3",
    "PWM_SLICE4",
    "PWM_SLICE5",
    "PWM_SLICE6",
    "PWM_SLICE7",
    "PWM_SLICE8",
    "PWM_SLICE9",
    "PWM_SLICE10",
    "PWM_SLICE11",
];

fn parse_rp_gpio(pin: &str) -> Option<usize> {
    let s = pin.trim().to_ascii_uppercase();
    let num = s.strip_prefix("GP").or_else(|| s.strip_prefix("PIN_"))?;
    num.parse::<usize>().ok()
}

/// Returns candidate `(timer, channel, complementary)` capabilities for `pin` on `mcu`.
/// `TIM2` is excluded because Embassy reserves it as the monotonic system time-driver.
pub fn pin_timer_caps(mcu: &str, pin: &str) -> Vec<TimerCap> {
    let mcu_l = mcu.to_ascii_lowercase();
    let p = pin.trim().to_ascii_uppercase();

    if mcu_l.starts_with("rp2350") || mcu_l.starts_with("rp2040") {
        if let Some(gpio) = parse_rp_gpio(&p) {
            let num_slices = if mcu_l.starts_with("rp2350") { 12 } else { 8 };
            let slice_idx = (gpio >> 1) % num_slices;
            let channel = ((gpio & 1) + 1) as u8;
            let complementary = (gpio & 1) == 1;
            return vec![tc(RP_SLICES[slice_idx], channel, complementary)];
        }
        return vec![];
    }

    if mcu_l.starts_with("nrf52840") {
        // EasyDMA PWM: any GPIO can drive any channel via PSEL, so caps are
        // algorithmic — channel = (global pin index % 4) + 1 on PWM0. There
        // is no complementary/dead-time hardware (smart gate drivers only).
        if let Some((port, pin)) = crate::schema::parse_nrf_pin(&p) {
            let global = port as u32 * 32 + pin as u32;
            let channel = ((global % 4) + 1) as u8;
            return vec![tc("PWM0", channel, false)];
        }
        return vec![];
    }

    if mcu_l.starts_with("py32f072") || mcu_l.starts_with("py32f403") {
        return match p.as_str() {
            "PA6" => vec![tc("TIM3", 1, false)],
            "PA7" => vec![tc("TIM3", 2, false), tc("TIM1", 1, true)],
            "PA8" => vec![tc("TIM1", 1, false)],
            "PA9" => vec![tc("TIM1", 2, false)],
            "PA10" => vec![tc("TIM1", 3, false)],
            "PA11" => vec![tc("TIM1", 4, false)],
            "PB0" => vec![tc("TIM3", 3, false), tc("TIM1", 2, true)],
            "PB1" => vec![tc("TIM3", 4, false), tc("TIM1", 3, true)],
            "PB4" => vec![tc("TIM3", 1, false)],
            "PB5" => vec![tc("TIM3", 2, false)],
            "PB13" => vec![tc("TIM1", 1, true)],
            "PB14" => vec![tc("TIM1", 2, true)],
            "PB15" => vec![tc("TIM1", 3, true)],
            _ => vec![],
        };
    }

    if mcu_l.starts_with("stm32h503") || mcu_l.starts_with("stm32h5") {
        match p.as_str() {
            "PA6" => vec![tc("TIM3", 1, false)],
            "PA7" => vec![tc("TIM3", 2, false), tc("TIM1", 1, true)],
            "PA8" => vec![tc("TIM1", 1, false)],
            "PA9" => vec![tc("TIM1", 2, false)],
            "PA10" => vec![tc("TIM1", 3, false)],
            "PA11" => vec![tc("TIM1", 4, false)],
            "PB0" => vec![tc("TIM3", 3, false), tc("TIM1", 2, true)],
            "PB1" => vec![tc("TIM3", 4, false), tc("TIM1", 3, true)],
            "PB4" => vec![tc("TIM3", 1, false)],
            "PB5" => vec![tc("TIM1", 3, false), tc("TIM3", 2, false)],
            "PB13" => vec![tc("TIM1", 1, true)],
            "PB14" => vec![tc("TIM1", 2, true)],
            "PB15" => vec![tc("TIM3", 4, false), tc("TIM1", 3, true)],
            "PC6" => vec![tc("TIM3", 1, false)],
            "PC7" => vec![tc("TIM3", 2, false)],
            "PC8" => vec![tc("TIM3", 3, false)],
            "PC9" => vec![tc("TIM3", 4, false)],
            _ => vec![],
        }
    } else if mcu_l.starts_with("stm32g4") || mcu_l.starts_with("stm32f4") {
        match p.as_str() {
            "PA6" => vec![tc("TIM3", 1, false)],
            "PA7" => vec![tc("TIM3", 2, false), tc("TIM1", 1, true)],
            "PA8" => vec![tc("TIM1", 1, false)],
            "PA9" => vec![tc("TIM1", 2, false)],
            "PA10" => vec![tc("TIM1", 3, false)],
            "PA11" => vec![tc("TIM1", 4, false)],
            "PB0" => vec![tc("TIM3", 3, false), tc("TIM1", 2, true)],
            "PB1" => vec![tc("TIM3", 4, false), tc("TIM1", 3, true)],
            "PB4" => vec![tc("TIM3", 1, false)],
            "PB5" => vec![tc("TIM3", 2, false)],
            "PB6" => vec![tc("TIM4", 1, false)],
            "PB7" => vec![tc("TIM4", 2, false)],
            "PB8" => vec![tc("TIM4", 3, false)],
            "PB9" => vec![tc("TIM4", 4, false)],
            "PB13" => vec![tc("TIM1", 1, true)],
            "PB14" => vec![tc("TIM1", 2, true)],
            "PB15" => vec![tc("TIM1", 3, true)],
            "PC6" => vec![tc("TIM8", 1, false), tc("TIM3", 1, false)],
            "PC7" => vec![tc("TIM8", 2, false), tc("TIM3", 2, false)],
            "PC8" => vec![tc("TIM8", 3, false), tc("TIM3", 3, false)],
            "PC9" => vec![tc("TIM8", 4, false), tc("TIM3", 4, false)],
            _ => vec![],
        }
    } else {
        // Generic STM32 fallback
        match p.as_str() {
            "PA0" => vec![tc("TIM2", 1, false)],
            "PA1" => vec![tc("TIM2", 2, false)],
            "PA2" => vec![tc("TIM2", 3, false)],
            "PA3" => vec![tc("TIM2", 4, false)],
            "PA6" => vec![tc("TIM3", 1, false)],
            "PA7" => vec![tc("TIM3", 2, false), tc("TIM1", 1, true)],
            "PA8" => vec![tc("TIM1", 1, false)],
            "PA9" => vec![tc("TIM1", 2, false)],
            "PA10" => vec![tc("TIM1", 3, false)],
            "PA11" => vec![tc("TIM1", 4, false)],
            "PB0" => vec![tc("TIM3", 3, false), tc("TIM1", 2, true)],
            "PB1" => vec![tc("TIM3", 4, false), tc("TIM1", 3, true)],
            "PB4" => vec![tc("TIM3", 1, false)],
            "PB5" => vec![tc("TIM1", 3, false), tc("TIM3", 2, false)],
            "PB13" => vec![tc("TIM1", 1, true)],
            "PB14" => vec![tc("TIM1", 2, true)],
            "PB15" => vec![tc("TIM3", 4, false), tc("TIM1", 3, true)],
            _ => vec![],
        }
    }
}

/// Solves a 3-PWM half-bridge timer assignment on a single timer with 3 distinct channels.
/// For RP2040/RP2350, each pin maps to its hardware PWM slice and channel (A=1, B=2).
pub fn solve_half_bridge_3pwm(mcu: &str, pwm_pins: &[PinSpec]) -> Result<Solved3Pwm, String> {
    if pwm_pins.len() != 3 {
        return Err(format!(
            "3-PWM half_bridge requires 3 pwm_pin entries, found {}",
            pwm_pins.len()
        ));
    }

    let mcu_l = mcu.to_ascii_lowercase();
    if mcu_l.starts_with("rp2350") || mcu_l.starts_with("rp2040") {
        let caps: Vec<Vec<TimerCap>> = pwm_pins
            .iter()
            .map(|p| pin_timer_caps(mcu, &p.pin))
            .collect();
        let mut chs = [0u8; 3];
        let mut used = BTreeSet::new();
        for i in 0..3 {
            let cap = caps[i]
                .first()
                .ok_or_else(|| format!("Pin '{}' is not a valid RP PWM GPIO", pwm_pins[i].pin))?;
            if !used.insert((cap.timer, cap.channel)) {
                return Err(format!(
                    "Duplicate RP PWM slice/channel ({}, {}) for pin '{}'",
                    cap.timer, cap.channel, pwm_pins[i].pin
                ));
            }
            chs[i] = cap.channel;
        }
        return Ok(Solved3Pwm {
            timer: "PWM".to_string(),
            channels: chs,
        });
    }

    let caps: Vec<Vec<TimerCap>> = pwm_pins
        .iter()
        .map(|p| pin_timer_caps(mcu, &p.pin))
        .collect();

    let mut candidate_timers: BTreeSet<&'static str> = BTreeSet::new();
    for c in &caps[0] {
        if !c.complementary {
            candidate_timers.insert(c.timer);
        }
    }

    for timer in candidate_timers {
        let mut chs = [0u8; 3];
        let mut ok = true;
        for (i, pin_caps) in caps.iter().enumerate() {
            if let Some(found) = pin_caps
                .iter()
                .find(|c| c.timer == timer && !c.complementary)
            {
                chs[i] = found.channel;
            } else {
                ok = false;
                break;
            }
        }
        if ok && chs[0] != chs[1] && chs[1] != chs[2] && chs[0] != chs[2] {
            return Ok(Solved3Pwm {
                timer: timer.to_string(),
                channels: chs,
            });
        }
    }

    Err(format!(
        "No common PWM timer found for 3-PWM pins [{}, {}, {}] on MCU '{mcu}'",
        pwm_pins[0].pin, pwm_pins[1].pin, pwm_pins[2].pin
    ))
}

/// Solves a 6-PWM complementary half-bridge timer assignment on a single timer.
pub fn solve_half_bridge_6pwm(
    mcu: &str,
    high_pins: &[PinSpec],
    low_pins: &[PinSpec],
) -> Result<Solved6Pwm, String> {
    if high_pins.len() != 3 || low_pins.len() != 3 {
        return Err(format!(
            "6-PWM half_bridge requires 3 high_pwm_pin and 3 low_pwm_pin entries (got {}, {})",
            high_pins.len(),
            low_pins.len()
        ));
    }

    let mcu_l = mcu.to_ascii_lowercase();
    if mcu_l.starts_with("rp2350") || mcu_l.starts_with("rp2040") {
        let hi_caps: Vec<Vec<TimerCap>> = high_pins
            .iter()
            .map(|p| pin_timer_caps(mcu, &p.pin))
            .collect();
        let lo_caps: Vec<Vec<TimerCap>> = low_pins
            .iter()
            .map(|p| pin_timer_caps(mcu, &p.pin))
            .collect();
        let mut used_slices = BTreeSet::new();
        let mut chs = [0u8; 3];
        for i in 0..3 {
            let hc = hi_caps[i].first().ok_or_else(|| {
                format!("Pin '{}' is not a valid RP PWM GPIO", high_pins[i].pin)
            })?;
            let lc = lo_caps[i].first().ok_or_else(|| {
                format!("Pin '{}' is not a valid RP PWM GPIO", low_pins[i].pin)
            })?;
            if hc.timer != lc.timer || hc.channel == lc.channel {
                return Err(format!(
                    "RP 6-PWM pair ({}, {}) must be A/B channels on the same PWM slice",
                    high_pins[i].pin, low_pins[i].pin
                ));
            }
            if !used_slices.insert(hc.timer) {
                return Err(format!(
                    "Duplicate RP PWM slice '{}' across phases",
                    hc.timer
                ));
            }
            chs[i] = hc.channel;
        }
        return Ok(Solved6Pwm {
            timer: "PWM".to_string(),
            channels: chs,
        });
    }

    let hi_caps: Vec<Vec<TimerCap>> = high_pins
        .iter()
        .map(|p| pin_timer_caps(mcu, &p.pin))
        .collect();
    let lo_caps: Vec<Vec<TimerCap>> = low_pins
        .iter()
        .map(|p| pin_timer_caps(mcu, &p.pin))
        .collect();

    let mut candidate_timers: BTreeSet<&'static str> = BTreeSet::new();
    for c in &hi_caps[0] {
        if !c.complementary {
            candidate_timers.insert(c.timer);
        }
    }

    for timer in candidate_timers {
        let mut chs = [0u8; 3];
        let mut ok = true;
        for i in 0..3 {
            let matched = hi_caps[i].iter().find(|hc| {
                !hc.complementary
                    && hc.timer == timer
                    && lo_caps[i]
                        .iter()
                        .any(|lc| lc.timer == timer && lc.channel == hc.channel && lc.complementary)
            });
            if let Some(hc) = matched {
                chs[i] = hc.channel;
            } else {
                ok = false;
                break;
            }
        }
        if ok && chs[0] != chs[1] && chs[1] != chs[2] && chs[0] != chs[2] {
            return Ok(Solved6Pwm {
                timer: timer.to_string(),
                channels: chs,
            });
        }
    }

    Err(format!(
        "No common complementary 6-PWM timer found for high [{}, {}, {}] / low [{}, {}, {}] on MCU '{mcu}'",
        high_pins[0].pin,
        high_pins[1].pin,
        high_pins[2].pin,
        low_pins[0].pin,
        low_pins[1].pin,
        low_pins[2].pin
    ))
}

/// Solves multi-bridge H-bridge PWM timer/channel assignments, auto-detecting GPIO DIR pins.
pub fn solve_h_bridges(
    mcu: &str,
    in1_pins: &[PinSpec],
    in2_pins: &[PinSpec],
    explicit_dir: bool,
) -> Result<SolvedHBridges, String> {
    if in1_pins.is_empty() || in1_pins.len() != in2_pins.len() {
        return Err(format!(
            "H-bridge pin arrays must be non-empty and equal length (got {}, {})",
            in1_pins.len(),
            in2_pins.len()
        ));
    }

    let n = in1_pins.len();
    let mut flat_pins: Vec<(usize, bool, &PinSpec)> = Vec::with_capacity(n * 2);
    for i in 0..n {
        flat_pins.push((i, false, &in1_pins[i]));
        if !explicit_dir {
            flat_pins.push((i, true, &in2_pins[i]));
        }
    }

    let mut choices: Vec<Vec<Option<(&'static str, u8)>>> = Vec::with_capacity(flat_pins.len());
    for (_, _, p) in &flat_pins {
        let caps: Vec<Option<(&'static str, u8)>> = pin_timer_caps(mcu, &p.pin)
            .iter()
            .filter(|c| !c.complementary)
            .map(|c| Some((c.timer, c.channel)))
            .collect();
        if caps.is_empty() {
            if explicit_dir {
                return Err(format!(
                    "PWM pin '{}' has no hardware PWM timer channel on MCU '{mcu}'",
                    p.pin
                ));
            }
            choices.push(vec![None]);
        } else {
            choices.push(caps);
        }
    }

    let mut current: Vec<Option<(&'static str, u8)>> = vec![None; flat_pins.len()];
    let mut best: Option<(usize, Vec<Option<(&'static str, u8)>>)> = None;

    fn backtrack(
        idx: usize,
        choices: &[Vec<Option<(&'static str, u8)>>],
        current: &mut Vec<Option<(&'static str, u8)>>,
        best: &mut Option<(usize, Vec<Option<(&'static str, u8)>>)>,
    ) {
        if idx == choices.len() {
            let mut timers: BTreeSet<&'static str> = BTreeSet::new();
            for item in current.iter().flatten() {
                timers.insert(item.0);
            }
            let count = timers.len();
            if best.as_ref().is_none_or(|(b, _)| count < *b) {
                *best = Some((count, current.clone()));
            }
            return;
        }

        for &cand in &choices[idx] {
            if let Some((t, ch)) = cand {
                let conflict = current[..idx]
                    .iter()
                    .flatten()
                    .any(|&(pt, pch)| pt == t && pch == ch);
                if conflict {
                    continue;
                }
            }
            current[idx] = cand;
            backtrack(idx + 1, choices, current, best);
        }
        current[idx] = None;
    }

    backtrack(0, &choices, &mut current, &mut best);

    let (_, solution) = best.ok_or_else(|| {
        format!("Could not assign collision-free PWM timer channels on MCU '{mcu}'")
    })?;

    let mut timer_set: BTreeSet<String> = BTreeSet::new();
    for item in solution.iter().flatten() {
        timer_set.insert(item.0.to_string());
    }
    let timers: Vec<String> = timer_set.into_iter().collect();

    let mut bridges: Vec<SolvedBridge> = (0..n)
        .map(|i| SolvedBridge {
            index: i,
            in1: PinAssignment::GpioDir,
            in2: PinAssignment::GpioDir,
        })
        .collect();

    for (pos, &(bridge_idx, is_in2, _)) in flat_pins.iter().enumerate() {
        let assign = match solution[pos] {
            Some((t, ch)) => {
                let tidx = timers.iter().position(|x| x == t).unwrap_or(0);
                PinAssignment::Pwm {
                    timer: t.to_string(),
                    timer_idx: tidx,
                    channel: ch,
                }
            }
            None => PinAssignment::GpioDir,
        };
        if is_in2 {
            bridges[bridge_idx].in2 = assign;
        } else {
            bridges[bridge_idx].in1 = assign;
        }
    }

    for b in &bridges {
        if b.in1 == PinAssignment::GpioDir && b.in2 == PinAssignment::GpioDir {
            return Err(format!(
                "H-bridge {} has neither pin on a valid PWM timer for MCU '{mcu}'",
                b.index
            ));
        }
    }

    Ok(SolvedHBridges { timers, bridges })
}

/// Solved stepper PWM assignment (2-PWM or 4-PWM across 1 or more timers).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SolvedStepper {
    pub timers: Vec<String>,
    pub pins: Vec<PinAssignment>,
}

/// Board-wide registry of claimed `(timer_name, channel)` pairs across ALL
/// `[motor_driver]` blocks (REQ-3).
///
/// Threaded through `solve_driver_timers` while solving every driver block
/// sequentially; a duplicate claim or an incompatible frequency /
/// complementary configuration on the same timer is rejected.
#[derive(Debug, Clone, Default)]
pub struct ClaimedTimers {
    /// Claimed `(timer_name, channel)` pairs, board-wide.
    pub claims: BTreeSet<(String, u8)>,
    /// Per-timer metadata (`pwm_frequency_hz`, complementary usage, claiming drivers).
    pub timers: BTreeMap<String, TimerClaim>,
}

/// Metadata for one hardware timer claimed by one or more `[motor_driver]` blocks.
#[derive(Debug, Clone)]
pub struct TimerClaim {
    /// Configured PWM carrier frequency in Hz; must match across sharing drivers.
    pub frequency_hz: u32,
    /// Whether the timer is used in complementary (6-PWM) mode.
    pub complementary: bool,
    /// Driver-slot names that claim channels on this timer.
    pub drivers: Vec<String>,
}

impl ClaimedTimers {
    /// Creates an empty board-wide claim set.
    pub fn new() -> Self {
        Self::default()
    }

    /// Attempts to claim one `(timer, channel)` pair for driver `name`.
    fn claim(&mut self, name: &str, timer: &str, channel: u8) -> Result<(), String> {
        if !self.claims.insert((timer.to_string(), channel)) {
            let prev = self
                .timers
                .get(timer)
                .and_then(|t| t.drivers.first().cloned())
                .unwrap_or_default();
            return Err(format!(
                "Timer-channel conflict: ({timer}, CH{channel}) is claimed by both [motor_driver.{prev}] and [motor_driver.{name}]; each (timer, channel) pair may be used by only one [motor_driver] block"
            ));
        }
        Ok(())
    }

    /// Registers per-timer metadata for driver `name`, rejecting mismatched
    /// PWM frequency or complementary/non-complementary mixing on one timer.
    fn register(
        &mut self,
        name: &str,
        timer: &str,
        frequency_hz: u32,
        complementary: bool,
    ) -> Result<(), String> {
        match self.timers.get_mut(timer) {
            Some(meta) => {
                if meta.frequency_hz != frequency_hz {
                    return Err(format!(
                        "Timer conflict: [motor_driver.{name}] configures {timer} at {frequency_hz} Hz but [motor_driver.{}] already configures it at {} Hz; drivers sharing a timer must use the same pwm_frequency_hz",
                        meta.drivers.first().cloned().unwrap_or_default(),
                        meta.frequency_hz
                    ));
                }
                if meta.complementary != complementary {
                    return Err(format!(
                        "Timer conflict: [motor_driver.{name}] uses {timer} in {} mode but [motor_driver.{}] already uses it in {} mode; complementary and non-complementary drivers cannot share a timer",
                        if complementary { "complementary (6-PWM)" } else { "non-complementary" },
                        meta.drivers.first().cloned().unwrap_or_default(),
                        if meta.complementary { "complementary (6-PWM)" } else { "non-complementary" },
                    ));
                }
                meta.drivers.push(name.to_string());
            }
            None => {
                self.timers.insert(
                    timer.to_string(),
                    TimerClaim {
                        frequency_hz,
                        complementary,
                        drivers: vec![name.to_string()],
                    },
                );
            }
        }
        Ok(())
    }
}

/// Solved board-wide timer assignment for one `[motor_driver]` block.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct SolvedDriverTimers {
    /// Distinct timer names claimed by this driver block.
    pub timers: BTreeSet<String>,
}

/// Solves one `[motor_driver]` block and registers its `(timer, channel)` claims in the
/// board-wide `claimed` set, returning the per-driver solved timer assignment.
///
/// `mcu` must be an STM32 family id; other MCUs return an empty assignment (timer
/// solving is only performed for STM32 targets).
pub fn solve_driver_timers(
    mcu: &str,
    name: &str,
    md: &MotorDriverConfig,
    claimed: &mut ClaimedTimers,
) -> Result<SolvedDriverTimers, String> {
    let mut solved = SolvedDriverTimers::default();
    if !mcu.to_ascii_lowercase().starts_with("stm32") {
        return Ok(solved);
    }
    let topo = md.topology.to_ascii_lowercase();
    let has_hi_lo = !md.high_pwm_pin.is_empty();
    let complementary = topo == "half_bridge" && has_hi_lo;

    let claims: Vec<(String, u8)> = if topo == "half_bridge" {
        if has_hi_lo {
            let s = solve_half_bridge_6pwm(mcu, &md.high_pwm_pin, &md.low_pwm_pin)?;
            s.channels.iter().map(|&ch| (s.timer.clone(), ch)).collect()
        } else {
            let s = solve_half_bridge_3pwm(mcu, &md.pwm_pin)?;
            s.channels.iter().map(|&ch| (s.timer.clone(), ch)).collect()
        }
    } else if topo == "stepper" {
        let s = solve_stepper_pwm(mcu, &md.pwm_pin)?;
        s.pins
            .iter()
            .filter_map(|pa| match pa {
                PinAssignment::Pwm { timer, channel, .. } => Some((timer.clone(), *channel)),
                PinAssignment::GpioDir => None,
            })
            .collect()
    } else if has_hi_lo {
        let s = solve_h_bridges(mcu, &md.high_pwm_pin, &md.low_pwm_pin, false)?;
        bridge_claims(&s)
    } else if !md.dir_pin.is_empty() {
        let s = solve_h_bridges(mcu, &md.pwm_pin, &md.dir_pin, true)?;
        bridge_claims(&s)
    } else {
        Vec::new()
    };

    for (timer, channel) in claims {
        claimed.claim(name, &timer, channel)?;
        claimed.register(name, &timer, md.pwm_frequency_hz, complementary)?;
        solved.timers.insert(timer);
    }
    Ok(solved)
}

fn bridge_claims(s: &SolvedHBridges) -> Vec<(String, u8)> {
    s.bridges
        .iter()
        .flat_map(|b| [b.in1.clone(), b.in2.clone()])
        .filter_map(|pa| match pa {
            PinAssignment::Pwm { timer, channel, .. } => Some((timer, channel)),
            PinAssignment::GpioDir => None,
        })
        .collect()
}

/// Solves timer assignments for every `[motor_driver]` block sequentially against one
/// board-wide `ClaimedTimers` set (REQ-3).
///
/// Returns `(driver_name -> SolvedDriverTimers)` in declaration order. Non-STM32 MCUs
/// yield an empty plan (timer solving is STM32-only, matching `MotorDriverConfig::validate`).
pub fn solve_board_timers(
    mcu: &str,
    drivers: &[(String, MotorDriverConfig)],
) -> Result<BTreeMap<String, SolvedDriverTimers>, String> {
    let mut plan = BTreeMap::new();
    let mut claimed = ClaimedTimers::new();
    for (name, md) in drivers {
        let solved = solve_driver_timers(mcu, name, md, &mut claimed)?;
        plan.insert(name.clone(), solved);
    }
    Ok(plan)
}

/// Solves collision-free PWM timer/channel assignments for a stepper driver (2-PWM or 4-PWM).
pub fn solve_stepper_pwm(mcu: &str, pwm_pins: &[PinSpec]) -> Result<SolvedStepper, String> {
    if pwm_pins.len() != 2 && pwm_pins.len() != 4 {
        return Err(format!(
            "Stepper driver requires 2 or 4 pwm_pin entries (got {})",
            pwm_pins.len()
        ));
    }

    let mut choices: Vec<Vec<(&'static str, u8)>> = Vec::with_capacity(pwm_pins.len());
    for p in pwm_pins {
        let caps: Vec<(&'static str, u8)> = pin_timer_caps(mcu, &p.pin)
            .iter()
            .filter(|c| !c.complementary)
            .map(|c| (c.timer, c.channel))
            .collect();
        if caps.is_empty() {
            return Err(format!(
                "Stepper PWM pin '{}' has no hardware PWM timer channel on MCU '{mcu}'",
                p.pin
            ));
        }
        choices.push(caps);
    }

    let mut current: Vec<(&'static str, u8)> = Vec::with_capacity(pwm_pins.len());
    let mut best: Option<(usize, Vec<(&'static str, u8)>)> = None;

    fn backtrack(
        idx: usize,
        choices: &[Vec<(&'static str, u8)>],
        current: &mut Vec<(&'static str, u8)>,
        best: &mut Option<(usize, Vec<(&'static str, u8)>)>,
    ) {
        if idx == choices.len() {
            let mut timers: BTreeSet<&'static str> = BTreeSet::new();
            for &(t, _) in current.iter() {
                timers.insert(t);
            }
            let count = timers.len();
            if best.as_ref().is_none_or(|(b, _)| count < *b) {
                *best = Some((count, current.clone()));
            }
            return;
        }
        for &cand in &choices[idx] {
            if current.iter().any(|&(pt, pch)| pt == cand.0 && pch == cand.1) {
                continue;
            }
            current.push(cand);
            backtrack(idx + 1, choices, current, best);
            current.pop();
        }
    }

    backtrack(0, &choices, &mut current, &mut best);
    let (_, solution) = best.ok_or_else(|| {
        format!("Could not assign collision-free stepper PWM channels on MCU '{mcu}'")
    })?;

    let mut timer_set: BTreeSet<String> = BTreeSet::new();
    for &(t, _) in &solution {
        timer_set.insert(t.to_string());
    }
    let timers: Vec<String> = timer_set.into_iter().collect();
    let pins = solution
        .into_iter()
        .map(|(t, ch)| {
            let tidx = timers.iter().position(|x| x == t).unwrap_or(0);
            PinAssignment::Pwm {
                timer: t.to_string(),
                timer_idx: tidx,
                channel: ch,
            }
        })
        .collect();

    Ok(SolvedStepper { timers, pins })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solve_fishyservo_h_bridges() {
        let in1 = vec![
            PinSpec::parse("PA9"),
            PinSpec::parse("PA8"),
            PinSpec::parse("PA6"),
            PinSpec::parse("PA15"),
        ];
        let in2 = vec![
            PinSpec::parse("PB0"),
            PinSpec::parse("PB15"),
            PinSpec::parse("PA7"),
            PinSpec::parse("PB5"),
        ];
        let solved = solve_h_bridges("stm32h503kbu6", &in1, &in2, false).unwrap();
        assert_eq!(solved.timers, vec!["TIM1", "TIM3"]);
        assert_eq!(solved.bridges[3].in1, PinAssignment::GpioDir);
        assert_eq!(
            solved.bridges[3].in2,
            PinAssignment::Pwm {
                timer: "TIM1".to_string(),
                timer_idx: 0,
                channel: 3,
            }
        );
    }

    #[test]
    fn solve_miniata_3pwm() {
        let pwm = vec![
            PinSpec::parse("PB5"),
            PinSpec::parse("PA9"),
            PinSpec::parse("PA8"),
        ];
        let solved = solve_half_bridge_3pwm("stm32h503kbu6", &pwm).unwrap();
        assert_eq!(solved.timer, "TIM1");
        assert_eq!(solved.channels, [3, 2, 1]);
    }

    #[test]
    fn solve_microspora_6pwm() {
        let hi = vec![
            PinSpec::parse("PA10"),
            PinSpec::parse("PA9"),
            PinSpec::parse("PA8"),
        ];
        let lo = vec![
            PinSpec::parse("PB15"),
            PinSpec::parse("PB14"),
            PinSpec::parse("PB13"),
        ];
        let solved = solve_half_bridge_6pwm("stm32g431cbu6", &hi, &lo).unwrap();
        assert_eq!(solved.timer, "TIM1");
        assert_eq!(solved.channels, [3, 2, 1]);
    }

    fn test_driver(topo: &str, hi: &[&str], lo: &[&str]) -> MotorDriverConfig {
        let parse = |raw: &str| PinSpec::parse(raw);
        MotorDriverConfig {
            driver_type: "generic".to_string(),
            topology: topo.to_string(),
            pwm_frequency_hz: 24_000,
            high_pwm_pin: hi.iter().map(|p| parse(p)).collect(),
            low_pwm_pin: lo.iter().map(|p| parse(p)).collect(),
            pwm_pin: Vec::new(),
            en_pin: Vec::new(),
            dir_pin: Vec::new(),
            sleep_pin: None,
            fault_pin: None,
            cs_pin: None,
            spi_bus: None,
            spi_sck_pin: None,
            spi_mosi_pin: None,
            spi_miso_pin: None,
            current_sense: None,
            current_adc_pin: Vec::new(),
            csa_gain: None,
            ripropi_ohms: None,
            shunt_ohms: None,
        }
    }

    #[test]
    fn claimed_timers_reject_frequency_and_complementary_mismatch() {
        let mut claimed = ClaimedTimers::new();
        assert!(claimed.register("a", "TIM1", 24_000, false).is_ok());
        // Frequency mismatch on a shared timer must be rejected.
        assert!(claimed.register("b", "TIM1", 32_000, false).is_err());
        // Complementary / non-complementary mixing on one timer must be rejected.
        assert!(claimed.register("b", "TIM1", 24_000, true).is_err());
        // Identical configuration is accepted.
        assert!(claimed.register("b", "TIM1", 24_000, false).is_ok());
    }

    #[test]
    fn solve_board_timers_detects_cross_driver_conflicts() {
        let drivers = vec![
            ("a".to_string(), test_driver("h_bridge", &["PA6"], &["PA7"])),
            ("b".to_string(), test_driver("h_bridge", &["PB4"], &["PB5"])),
        ];
        // PA6 -> (TIM3, CH1) and PB4 -> (TIM3, CH1) collide board-wide.
        let err = solve_board_timers("stm32h503kbu6", &drivers).unwrap_err();
        assert!(err.contains("Timer-channel conflict"), "got: {err}");
        assert!(err.contains("TIM3"), "got: {err}");

        // Disjoint assignments succeed and report each driver's timers.
        let drivers = vec![
            ("a".to_string(), test_driver("h_bridge", &["PA6"], &["PA7"])),
            ("b".to_string(), test_driver("h_bridge", &["PA8"], &["PB15"])),
        ];
        let plan = solve_board_timers("stm32h503kbu6", &drivers).unwrap();
        assert_eq!(plan["a"].timers, BTreeSet::from(["TIM3".to_string()]));
        assert_eq!(
            plan["b"].timers,
            BTreeSet::from(["TIM1".to_string(), "TIM3".to_string()])
        );
    }

    #[test]
    fn solve_board_timers_accepts_homogeneous_multi_driver() {
        // fishyservo-style: all four H-bridge channels across two driver blocks must
        // claim disjoint (timer, channel) pairs.
        let drivers = vec![
            (
                "m0".to_string(),
                test_driver("h_bridge", &["PA9", "PA8"], &["PB0", "PB15"]),
            ),
            (
                "m1".to_string(),
                test_driver("h_bridge", &["PA6", "PA10"], &["PA7", "PA11"]),
            ),
        ];
        let plan = solve_board_timers("stm32h503kbu6", &drivers).unwrap();
        assert_eq!(plan["m0"].timers, BTreeSet::from(["TIM1".to_string(), "TIM3".to_string()]));
        assert_eq!(plan["m1"].timers, BTreeSet::from(["TIM1".to_string(), "TIM3".to_string()]));
    }

    #[test]
    fn solve_rp2350_3pwm_and_6pwm() {
        let pwm3 = vec![
            PinSpec::parse("GP0"),
            PinSpec::parse("GP2"),
            PinSpec::parse("GP4"),
        ];
        let s3 = solve_half_bridge_3pwm("rp2350", &pwm3).unwrap();
        assert_eq!(s3.timer, "PWM");
        assert_eq!(s3.channels, [1, 1, 1]);

        let hi = vec![
            PinSpec::parse("GP0"),
            PinSpec::parse("GP2"),
            PinSpec::parse("GP4"),
        ];
        let lo = vec![
            PinSpec::parse("GP1"),
            PinSpec::parse("GP3"),
            PinSpec::parse("GP5"),
        ];
        let s6 = solve_half_bridge_6pwm("rp2350", &hi, &lo).unwrap();
        assert_eq!(s6.timer, "PWM");
    }

    #[test]
    fn solve_nrf52840_3pwm() {
        let pwm = vec![
            PinSpec::parse("P0.14"),
            PinSpec::parse("P0.15"),
            PinSpec::parse("P0.16"),
        ];
        let s = solve_half_bridge_3pwm("nrf52840", &pwm).unwrap();
        assert_eq!(s.timer, "PWM0");
        assert_eq!(s.channels, [3, 4, 1]);

        // Invalid Nordic pin has no caps.
        assert!(pin_timer_caps("nrf52840", "P2.00").is_empty());
        assert!(pin_timer_caps("nrf52840", "P0.32").is_empty());
        assert_eq!(pin_timer_caps("nrf52840", "P1.02").len(), 1);
    }
}