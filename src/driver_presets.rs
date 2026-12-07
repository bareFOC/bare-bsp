//! Data-driven hardware driver presets (bare-bsp).
//!
//! Hardware-only gate drivers (no SPI register file: `drv8311h`, `drv8316h`,
//! `drv8411a`, `generic_3pwm`, `generic_6pwm`, `generic_hbridge`) share one
//! firmware implementation — the generic half-bridge stage
//! (`barefoc_core::drivers::half_bridge::GenericHalfBridgeStage` driven via
//! the `HalfBridgeStage` trait) — and differ only in this metadata table.
//! Register-configurable SPI/UART chips (`drv8311s`, `drv8316c` via
//! `drv83xx-rs`; `tmc2209` STEP/DIR) keep their dedicated driver crates.
//!
//! Adding a hardware-only driver is a one-row entry in [`DRIVER_PRESETS`]:
//! zero new Rust driver code or runner modules.
//!
//! `capable_motor_mask` bits are `1 << MotorType as u8`
//! (`barefoc_registers::MotorType`: None=0, Bldc=1, Dc=2, Stepper=3), the
//! same wire format as `Driver{i}CapableMotorMask` in the control table.
//! `max_voltage_v`/`max_current_a` are conservative preset safety ceilings
//! for UI/validation defaults (board `.cfg` values may lower them).

use barefoc_registers::MotorType;

/// Firmware implementation a driver preset maps to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriverFirmwareImpl {
    /// One shared generic half-bridge stage (hardware-only drivers).
    GenericHalfBridgeStage,
    /// Dedicated SPI chip driver crate (`drv83xx-rs`).
    SpiChipDriver,
    /// Dedicated STEP/DIR (chip-internal indexer) driver.
    StepDirDriver,
}

impl DriverFirmwareImpl {
    /// Stable string emitted into generated `DriverSlotMeta::firmware_impl`.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::GenericHalfBridgeStage => "generic_half_bridge_stage",
            Self::SpiChipDriver => "spi_chip_driver",
            Self::StepDirDriver => "step_dir_driver",
        }
    }
}

/// One row of the data-driven driver preset table.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DriverPreset {
    /// Canonical preset name (the `type:` value in `barefoc.cfg`).
    pub name: &'static str,
    /// Additional accepted `type:` spellings (existing board configs).
    pub aliases: &'static [&'static str],
    /// Firmware implementation this preset compiles to.
    pub firmware_impl: DriverFirmwareImpl,
    /// Half-bridge count (`0` = indexed STEP/DIR silicon, no HB stage).
    pub half_bridge_count: u8,
    /// Capable motor types bitmask (`1 << MotorType as u8` per type).
    pub capable_motor_mask: u16,
    /// `false` = compile-time locked to the preset's single motor type.
    pub runtime_configurable: bool,
    /// PWM wiring mode (`"3pwm"`, `"6pwm"`, `"hbridge"`, `"spi"`, `"step_dir"`).
    pub pwm_mode: &'static str,
    /// Conservative preset voltage ceiling (V).
    pub max_voltage_v: f32,
    /// Conservative preset current ceiling (A).
    pub max_current_a: f32,
    /// Driver nSLEEP/wake settling delay (ms).
    pub wake_delay_ms: u32,
    /// Per-phase shunt + CSA current sensing fitted (vs total-current /
    /// mirror-only sensing, which degrades BLDC current-loop fidelity).
    pub has_per_phase_shunts: bool,
}

impl DriverPreset {
    /// Whether this preset can drive `motor_type` at runtime.
    pub const fn supports(&self, motor_type: MotorType) -> bool {
        (self.capable_motor_mask & motor_type.bit()) != 0
    }

    /// Human-readable motor-type label, flagging locked slots and
    /// degraded (total-current-only) BLDC operation.
    pub fn motor_type_label(&self, motor_type: MotorType) -> String {
        let base = match motor_type {
            MotorType::None => "None".to_string(),
            MotorType::Bldc => "BLDC".to_string(),
            MotorType::Dc => "DC".to_string(),
            MotorType::Stepper => "Stepper".to_string(),
        };
        if !self.runtime_configurable {
            return format!("{base} (Locked)");
        }
        if motor_type == MotorType::Bldc && !self.has_per_phase_shunts {
            return "BLDC (Voltage / Total-Current Mode)".to_string();
        }
        base
    }
}

const fn mask(types: &[MotorType]) -> u16 {
    let mut m = 0u16;
    let mut i = 0;
    while i < types.len() {
        m |= types[i].bit();
        i += 1;
    }
    m
}

/// The data-driven preset table. Hardware-only rows all map to
/// [`DriverFirmwareImpl::GenericHalfBridgeStage`].
pub const DRIVER_PRESETS: &[DriverPreset] = &[
    DriverPreset {
        name: "drv8311h",
        aliases: &["drv8311"],
        firmware_impl: DriverFirmwareImpl::GenericHalfBridgeStage,
        half_bridge_count: 3,
        capable_motor_mask: mask(&[MotorType::Bldc, MotorType::Dc]),
        runtime_configurable: true,
        pwm_mode: "3pwm",
        max_voltage_v: 60.0,
        max_current_a: 30.0,
        wake_delay_ms: 2,
        has_per_phase_shunts: true,
    },
    DriverPreset {
        name: "drv8316h",
        aliases: &["drv8316"],
        firmware_impl: DriverFirmwareImpl::GenericHalfBridgeStage,
        half_bridge_count: 3,
        capable_motor_mask: mask(&[MotorType::Bldc, MotorType::Dc]),
        runtime_configurable: true,
        pwm_mode: "3pwm",
        max_voltage_v: 60.0,
        max_current_a: 30.0,
        wake_delay_ms: 2,
        has_per_phase_shunts: true,
    },
    DriverPreset {
        name: "drv8411a",
        aliases: &["drv8411"],
        firmware_impl: DriverFirmwareImpl::GenericHalfBridgeStage,
        half_bridge_count: 4,
        capable_motor_mask: mask(&[MotorType::Dc, MotorType::Stepper, MotorType::Bldc]),
        runtime_configurable: true,
        pwm_mode: "hbridge",
        max_voltage_v: 40.0,
        max_current_a: 4.0,
        wake_delay_ms: 2,
        // IPROPI total-current mirror only: no per-phase shunts.
        has_per_phase_shunts: false,
    },
    DriverPreset {
        name: "generic_3pwm",
        aliases: &[],
        firmware_impl: DriverFirmwareImpl::GenericHalfBridgeStage,
        half_bridge_count: 3,
        capable_motor_mask: mask(&[MotorType::Bldc, MotorType::Dc]),
        runtime_configurable: true,
        pwm_mode: "3pwm",
        max_voltage_v: 24.0,
        max_current_a: 5.0,
        wake_delay_ms: 0,
        has_per_phase_shunts: false,
    },
    DriverPreset {
        name: "generic_6pwm",
        aliases: &[],
        firmware_impl: DriverFirmwareImpl::GenericHalfBridgeStage,
        half_bridge_count: 3,
        capable_motor_mask: mask(&[MotorType::Bldc, MotorType::Dc]),
        runtime_configurable: true,
        pwm_mode: "6pwm",
        max_voltage_v: 24.0,
        max_current_a: 5.0,
        wake_delay_ms: 0,
        has_per_phase_shunts: false,
    },
    DriverPreset {
        name: "generic_hbridge",
        aliases: &["generic_1pwm", "generic_2pwm"],
        firmware_impl: DriverFirmwareImpl::GenericHalfBridgeStage,
        half_bridge_count: 2,
        capable_motor_mask: mask(&[MotorType::Dc]),
        runtime_configurable: false,
        pwm_mode: "hbridge",
        max_voltage_v: 24.0,
        max_current_a: 5.0,
        wake_delay_ms: 0,
        has_per_phase_shunts: false,
    },
    DriverPreset {
        name: "drv8311s",
        aliases: &[],
        firmware_impl: DriverFirmwareImpl::SpiChipDriver,
        half_bridge_count: 3,
        capable_motor_mask: mask(&[MotorType::Bldc, MotorType::Dc]),
        runtime_configurable: true,
        pwm_mode: "spi",
        max_voltage_v: 60.0,
        max_current_a: 30.0,
        wake_delay_ms: 2,
        has_per_phase_shunts: true,
    },
    DriverPreset {
        name: "drv8316c",
        aliases: &[],
        firmware_impl: DriverFirmwareImpl::SpiChipDriver,
        half_bridge_count: 3,
        capable_motor_mask: mask(&[MotorType::Bldc, MotorType::Dc]),
        runtime_configurable: true,
        pwm_mode: "spi",
        max_voltage_v: 60.0,
        max_current_a: 30.0,
        wake_delay_ms: 2,
        has_per_phase_shunts: true,
    },
    DriverPreset {
        name: "tmc2209",
        aliases: &[],
        firmware_impl: DriverFirmwareImpl::StepDirDriver,
        half_bridge_count: 0,
        capable_motor_mask: mask(&[MotorType::Stepper]),
        runtime_configurable: false,
        pwm_mode: "step_dir",
        max_voltage_v: 29.0,
        max_current_a: 2.0,
        wake_delay_ms: 0,
        has_per_phase_shunts: false,
    },
    DriverPreset {
        name: "drv8825",
        aliases: &[],
        firmware_impl: DriverFirmwareImpl::StepDirDriver,
        half_bridge_count: 0,
        capable_motor_mask: mask(&[MotorType::Stepper]),
        runtime_configurable: false,
        pwm_mode: "step_dir",
        max_voltage_v: 45.0,
        max_current_a: 2.5,
        wake_delay_ms: 0,
        has_per_phase_shunts: false,
    },
];

/// Look up a preset by `type:` name (case-insensitive, aliases accepted).
pub fn lookup_driver_preset(name: &str) -> Option<&'static DriverPreset> {
    let needle = name.trim();
    DRIVER_PRESETS.iter().find(|p| {
        p.name.eq_ignore_ascii_case(needle)
            || p.aliases.iter().any(|a| a.eq_ignore_ascii_case(needle))
    })
}

/// Fallback half-bridge count for driver types with no named preset,
/// derived from the declared topology/pins (existing board configs keep
/// working): `half_bridge` → driven HB count, `h_bridge` → 2 per channel,
/// `stepper` → 4 (2 H-bridges) when hi/lo pins are present, else 2.
pub fn fallback_half_bridge_count(topology: &str, pwm_pins: usize, hi_lo_pins: usize) -> u8 {
    match topology.to_ascii_lowercase().as_str() {
        "half_bridge" => {
            let n = if hi_lo_pins > 0 { hi_lo_pins } else { pwm_pins };
            (n.clamp(1, 4)) as u8
        }
        "stepper" => {
            if hi_lo_pins >= 4 {
                4
            } else if hi_lo_pins > 0 {
                (hi_lo_pins.clamp(1, 4)) as u8
            } else {
                2
            }
        }
        _ => 2, // h_bridge: one H-bridge = 2 half-bridges
    }
}

/// Fallback capable-motor mask for unlisted driver types, from topology.
pub fn fallback_capable_motor_mask(topology: &str) -> u16 {
    match topology.to_ascii_lowercase().as_str() {
        "half_bridge" => mask(&[MotorType::Bldc, MotorType::Dc]),
        "stepper" => mask(&[MotorType::Stepper]),
        _ => mask(&[MotorType::Dc]),
    }
}

/// Total half-bridges claimed by `motor_types` on half-bridge-backed slots
/// (indexed STEP/DIR slots, count `0`, claim nothing). Host-side mirror of
/// the `ControlTable` budget rule, for bareConfig's allocator display.
pub fn total_half_bridge_claim(
    motor_types: &[MotorType],
    half_bridge_counts: &[u8],
) -> (u16, u16) {
    let mut claimed = 0u16;
    let mut total = 0u16;
    for (i, ty) in motor_types.iter().enumerate() {
        let count = half_bridge_counts.get(i).copied().unwrap_or(0);
        total += count as u16;
        if count > 0 {
            claimed += ty.half_bridge_claim() as u16;
        }
    }
    (claimed, total)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preset_table_metadata_sanity() {
        for p in DRIVER_PRESETS {
            assert!(p.capable_motor_mask != 0, "{}: empty mask", p.name);
            assert!(p.max_voltage_v > 0.0 && p.max_current_a > 0.0, "{}", p.name);
            if !p.runtime_configurable {
                // Locked presets carry exactly one capable type.
                assert_eq!(
                    p.capable_motor_mask.count_ones(),
                    1,
                    "{}: locked preset must be single-type",
                    p.name
                );
            }
            // Every capable type's claim fits the stage (indexed exempt).
            if p.half_bridge_count > 0 {
                for ty in MotorType::ALL {
                    if p.supports(*ty) {
                        assert!(
                            ty.half_bridge_claim() <= p.half_bridge_count,
                            "{}: {} claim {} > count {}",
                            p.name,
                            ty.as_str(),
                            ty.half_bridge_claim(),
                            p.half_bridge_count
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn hardware_only_presets_share_one_firmware_impl() {
        for name in [
            "drv8311h",
            "drv8316h",
            "drv8411a",
            "generic_3pwm",
            "generic_6pwm",
            "generic_hbridge",
        ] {
            let p = lookup_driver_preset(name).unwrap_or_else(|| panic!("{name} preset"));
            assert_eq!(
                p.firmware_impl,
                DriverFirmwareImpl::GenericHalfBridgeStage,
                "{name}"
            );
        }
        // SPI-configurable chips keep dedicated drivers.
        for name in ["drv8311s", "drv8316c"] {
            assert_eq!(
                lookup_driver_preset(name).unwrap().firmware_impl,
                DriverFirmwareImpl::SpiChipDriver,
                "{name}"
            );
        }
        //STEP/DIR silicon is compile-time locked to Stepper.
        for name in ["tmc2209", "drv8825"] {
            let p = lookup_driver_preset(name).unwrap();
            assert_eq!(p.firmware_impl, DriverFirmwareImpl::StepDirDriver);
            assert!(!p.runtime_configurable);
            assert!(p.supports(MotorType::Stepper));
            assert!(!p.supports(MotorType::Bldc));
            assert_eq!(
                p.motor_type_label(MotorType::Stepper),
                "Stepper (Locked)"
            );
        }
    }

    #[test]
    fn design_table_rows() {
        let d = lookup_driver_preset("drv8411a").unwrap();
        assert_eq!(d.half_bridge_count, 4);
        assert!(d.supports(MotorType::Dc) && d.supports(MotorType::Stepper) && d.supports(MotorType::Bldc));
        assert!(d.runtime_configurable);
        // No per-phase shunts → degraded BLDC label.
        assert_eq!(
            d.motor_type_label(MotorType::Bldc),
            "BLDC (Voltage / Total-Current Mode)"
        );

        let h = lookup_driver_preset("DRV8311H").unwrap();
        assert_eq!(h.half_bridge_count, 3);
        assert!(h.supports(MotorType::Bldc) && h.supports(MotorType::Dc));
        assert!(!h.supports(MotorType::Stepper));
        assert!(h.runtime_configurable);

        let g = lookup_driver_preset("generic_hbridge").unwrap();
        assert_eq!(g.half_bridge_count, 2);
        assert!(!g.runtime_configurable);
        assert_eq!(g.motor_type_label(MotorType::Dc), "DC (Locked)");
    }

    #[test]
    fn aliases_and_fallbacks() {
        // Existing board configs keep resolving.
        assert_eq!(lookup_driver_preset("drv8311").unwrap().name, "drv8311h");
        assert_eq!(lookup_driver_preset("drv8316").unwrap().name, "drv8316h");
        assert_eq!(lookup_driver_preset("drv8411").unwrap().name, "drv8411a");
        assert!(lookup_driver_preset("no_such_driver").is_none());

        assert_eq!(fallback_half_bridge_count("half_bridge", 3, 0), 3);
        assert_eq!(fallback_half_bridge_count("half_bridge", 0, 6), 4);
        assert_eq!(fallback_half_bridge_count("h_bridge", 1, 0), 2);
        assert_eq!(fallback_half_bridge_count("stepper", 0, 4), 4);
        assert_eq!(
            fallback_capable_motor_mask("half_bridge"),
            MotorType::Bldc.bit() | MotorType::Dc.bit()
        );
        assert_eq!(
            fallback_capable_motor_mask("stepper"),
            MotorType::Stepper.bit()
        );
    }

    #[test]
    fn budget_claim_totals() {
        // [Stepper(4) on 4HB][DC(2) on 3HB][DC(2) on 3HB] = 8 / 10, with an
        // indexed STEP/DIR slot claiming nothing.
        let types = [
            MotorType::Stepper,
            MotorType::Dc,
            MotorType::Dc,
            MotorType::Stepper,
        ];
        let counts = [4u8, 3, 3, 0];
        assert_eq!(total_half_bridge_claim(&types, &counts), (8, 10));
    }
}
