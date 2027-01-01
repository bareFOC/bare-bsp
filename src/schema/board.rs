#[cfg(feature = "foc")]
use barefoc_registers::SensorType;
#[cfg(feature = "foc")]
use serde::de::Deserializer;
#[cfg(feature = "foc")]
use serde::ser::Serializer;
use serde::{Deserialize, Serialize};
#[cfg(feature = "foc")]
use std::collections::BTreeSet;
use std::collections::BTreeMap;
#[cfg(feature = "foc")]
use super::memory::MemoryLayout;
use super::memory::RawMemoryLayout;
#[cfg(feature = "foc")]
use super::pin::{PinPull, ResolvedSafePin, SafePinSource};
use super::pin::PinSpec;

#[cfg(feature = "foc")]
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BarefocBoardConfig {
    pub board: BoardInfo,
    #[serde(default)]
    pub memory: MemoryLayout,
    #[serde(default)]
    pub communication: BTreeMap<String, CommunicationPortConfig>,
    #[serde(default)]
    pub bootloader: BootloaderConfig,
    #[serde(default)]
    pub safety: SafetyLimits,
    #[serde(default)]
    pub defaults: RuntimeDefaults,
    #[serde(default)]
    pub kinematics: BTreeMap<String, KinematicsJointConfig>,
    /// Derived from named `[kinematics <name>]` joints by `validate_kinematics` /
    /// `derive_coupling_mask_and_sensor_map` at parse time (not serialized).
    #[serde(skip)]
    pub kinematics_coupling_mask: u8,
    /// Derived motor-channel -> sensor-channel routing from named joints (not serialized).
    #[serde(skip)]
    pub kinematics_sensor_map: [u8; 4],
    #[serde(
        deserialize_with = "deserialize_motor_driver_map",
        serialize_with = "serialize_motor_driver_map"
    )]
    pub motor_driver: BTreeMap<String, MotorDriverConfig>,
    /// Declaration order of the `[motor_driver <name>]` blocks exactly as they appear in
    /// the `.cfg` source. Motor-channel indices (`0..N_MOTORS`) are assigned in this order,
    /// so `[motor_driver dc0]` declared before `[motor_driver bldc0]` maps `dc0 -> 0`.
    #[serde(skip)]
    pub motor_driver_order: Vec<String>,
    /// Board-wide timer/channel assignment solved across *all* `[motor_driver]` blocks
    /// (see `crate::timer_solver::solve_board_timers`). Derived at parse time, not serialized.
    #[serde(skip)]
    pub timer_plan: BTreeMap<String, crate::timer_solver::SolvedDriverTimers>,
    #[serde(default)]
    pub sensor: BTreeMap<String, SensorInstanceConfig>,
    #[serde(default)]
    pub aux_sensor: BTreeMap<String, AuxSensorInstanceConfig>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bemf_sense: Option<BemfSenseConfig>,
    #[serde(default)]
    pub assets: BundledAssets,
}

/// Terminal BEMF voltage-divider sensing configuration (`[bemf_sense]`),
/// independent of any angle encoder in `[sensor <name>]`.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct BemfSenseConfig {
    /// Virtual neutral (`COMMON`) ADC pin (e.g. `PA0`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub common_pin: Option<PinSpec>,
    /// Three phase BEMF divider ADC pins (`PH_A, PH_B, PH_C`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub phase_pins: Vec<PinSpec>,
    /// Resistor divider gain `(R_top + R_bot) / R_bot` (e.g. `11.0`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub divider_gain: Option<f32>,
}

#[cfg(feature = "foc")]
impl BarefocBoardConfig {
    /// Returns the total number of motor channels across all `[motor_driver]` blocks.
    pub fn total_motor_channels(&self) -> usize {
        let total: usize = self.motor_driver.values().map(|md| md.channel_count()).sum();
        total.max(1)
    }

    /// Returns all motor drivers matching `topo` (`"h_bridge"`, `"half_bridge"`, or `"stepper"`),
    /// in declaration order.
    pub fn motor_drivers_by_topology(&self, topo: &str) -> Vec<(&str, &MotorDriverConfig)> {
        self.motor_driver_slots()
            .into_iter()
            .filter(|(_, md)| md.topology.eq_ignore_ascii_case(topo))
            .collect()
    }

    /// Returns every `[motor_driver <name>]` block in `.cfg` declaration order.
    ///
    /// Declaration order defines the driver-slot index and the motor-channel index
    /// assignment used by symbolic `[kinematics <name>]` references.
    pub fn motor_driver_slots(&self) -> Vec<(&str, &MotorDriverConfig)> {
        let mut out: Vec<(&str, &MotorDriverConfig)> = Vec::new();
        for name in &self.motor_driver_order {
            if let Some(md) = self.motor_driver.get(name) {
                out.push((name.as_str(), md));
            }
        }
        for (name, md) in &self.motor_driver {
            if !self.motor_driver_order.iter().any(|n| n == name) {
                out.push((name.as_str(), md));
            }
        }
        out
    }

    /// Returns `(name, channel_start, channel_count)` for every driver slot in declaration order.
    pub fn motor_driver_slot_ranges(&self) -> Vec<(&str, usize, usize)> {
        let mut cursor = 0usize;
        self.motor_driver_slots()
            .into_iter()
            .map(|(name, md)| {
                let start = cursor;
                cursor += md.channel_count();
                (name, start, md.channel_count())
            })
            .collect()
    }

    /// Returns the shared `sleep_pin` / driver-level `en_pin` / `fault_pin` groups.
    ///
    /// A group is reported only when two or more `[motor_driver]` blocks reference the same
    /// GPIO pin with identical polarity and pull (enforced by `validate_motor_driver_pins`).
    /// Groups are ordered by kind (`Sleep`, `Enable`, `Fault`) then first-appearance.
    pub fn shared_driver_pins(&self) -> Vec<SharedDriverPin> {
        let slots = self.motor_driver_slots();
        let mut groups: Vec<SharedDriverPin> = Vec::new();
        for (slot_idx, (_name, md)) in slots.iter().enumerate() {
            for (kind, spec) in md.shareable_control_pins() {
                let pin_key = spec.as_pin_name().to_ascii_uppercase();
                match groups
                    .iter_mut()
                    .find(|g| g.kind == kind && g.spec.as_pin_name().to_ascii_uppercase() == pin_key)
                {
                    Some(g) => {
                        if !g.slots.contains(&slot_idx) {
                            g.slots.push(slot_idx);
                        }
                    }
                    None => groups.push(SharedDriverPin {
                        kind,
                        spec: spec.clone(),
                        slots: vec![slot_idx],
                    }),
                }
            }
        }
        groups.retain(|g| g.slots.len() > 1);
        groups.sort_by_key(|g| g.kind);
        groups
    }

    /// Returns the index of the shared driver pin of `kind` referenced by driver slot `slot`.
    pub fn shared_driver_pin_index(&self, kind: SharedPinKind, slot: usize) -> Option<usize> {
        self.shared_driver_pins()
            .iter()
            .position(|g| g.kind == kind && g.slots.contains(&slot))
    }
    /// Returns the primary host-facing communication port, selected by
    /// `bootloader == true` or `role` (`target` / `both`) — no magic key names.
    pub fn primary_host_port(&self) -> Option<(&str, &CommunicationPortConfig)> {
        fn is_host_role(p: &CommunicationPortConfig) -> bool {
            let role = p.role.to_ascii_lowercase();
            role == "target" || role == "both"
        }
        // 1. Bootloader-facing port with a host role.
        if let Some((k, v)) = self
            .communication
            .iter()
            .find(|(_, p)| p.bootloader && is_host_role(p))
        {
            return Some((k.as_str(), v));
        }
        // 2. Any port with a host role (target/both).
        if let Some((k, v)) = self.communication.iter().find(|(_, p)| is_host_role(p)) {
            return Some((k.as_str(), v));
        }
        // 3. No host-facing port declared.
        None
    }

    /// Returns all communication ports with `bootloader = true`.
    pub fn bootloader_ports(&self) -> Vec<(&str, &CommunicationPortConfig)> {
        self.communication
            .iter()
            .filter(|(_, p)| p.bootloader)
            .map(|(k, v)| (k.as_str(), v))
            .collect()
    }

    /// Returns the primary sensor instance, preferring `"motor"` or `"ext0"` if present.
    pub fn primary_sensor(&self) -> Option<(&str, &SensorInstanceConfig)> {
        self.sensor
            .get("motor")
            .map(|s| ("motor", s))
            .or_else(|| self.sensor.get("ext0").map(|s| ("ext0", s)))
            .or_else(|| self.sensor.iter().next().map(|(k, v)| (k.as_str(), v)))
    }

    /// Returns the combined `supported_mask` bitmask across all sensor instances.
    ///
    /// When no static `[sensor ...]` blocks are declared, falls back to the
    /// default capability mask of any `role: master` / `role: both` sensor
    /// bus (`i2c` / `i3c` / `spi`) so dynamic runtime discovery and assignment
    /// remain compiled in.
    pub fn supported_sensors_mask(&self) -> u16 {
        let mut mask = 0u16;
        for s in self.sensor.values() {
            mask |= s.supported_mask(&self.communication);
        }
        if mask == 0 {
            for p in self.communication.values() {
                let role = p.role.to_ascii_lowercase();
                if role == "master" || role == "both" {
                    mask |= SensorType::default_mask_for_protocol(&p.protocol);
                }
            }
        }
        mask
    }

    /// Returns `true` if any supported sensor slot uses an I2C transport.
    pub fn has_i2c_sensors(&self) -> bool {
        let mask = self.supported_sensors_mask();
        let bit = |t: SensorType| (mask & (1u16 << (t as u16))) != 0;
        bit(SensorType::Tmag5273) || bit(SensorType::As5600) || bit(SensorType::As5048b)
    }

    /// Returns `true` if any supported sensor slot uses an SPI or SSI transport.
    pub fn has_spi_sensors(&self) -> bool {
        let mask = self.supported_sensors_mask();
        let bit = |t: SensorType| (mask & (1u16 << (t as u16))) != 0;
        bit(SensorType::As5047p)
            || bit(SensorType::As5048a)
            || bit(SensorType::Ma730)
            || bit(SensorType::Mt6701)
            || bit(SensorType::GenericSsi)
    }

    /// Returns `true` if any supported sensor slot uses an SSI transport.
    pub fn has_ssi_sensors(&self) -> bool {
        let mask = self.supported_sensors_mask();
        let bit = |t: SensorType| (mask & (1u16 << (t as u16))) != 0;
        bit(SensorType::Mt6701) || bit(SensorType::GenericSsi)
    }

    /// Returns `true` if any supported sensor slot uses QEI or Hall inputs.
    pub fn has_qei_sensors(&self) -> bool {
        let mask = self.supported_sensors_mask();
        let bit = |t: SensorType| (mask & (1u16 << (t as u16))) != 0;
        bit(SensorType::Qei) || bit(SensorType::Hall)
    }

    /// Resolves safe boot pin states by auto-deriving from `[gate_driver]` (and
    /// `can_enable_pin` if present) and merging/overriding with explicit `[board] initial_pins`.
    pub fn resolved_initial_pins(&self) -> Vec<ResolvedSafePin> {
        let mut resolved: Vec<ResolvedSafePin> = Vec::new();
        let mut push_derived = |pin: &PinSpec, inverted: bool, pull: PinPull, source: &'static str| {
            let name = pin.as_pin_name().trim();
            if name.is_empty() {
                return;
            }
            let key = name.to_ascii_uppercase();
            if resolved.iter().any(|r| r.spec.as_pin_name().to_ascii_uppercase() == key) {
                return;
            }
            resolved.push(ResolvedSafePin {
                spec: PinSpec {
                    pin: name.to_string(),
                    inverted,
                    pull,
                },
                source: SafePinSource::Derived(source),
            });
        };

        for gd in self.motor_driver.values() {
            if let Some(sleep) = &gd.sleep_pin {
                push_derived(sleep, true, PinPull::None, "motor_driver.sleep_pin");
            }
            for en in &gd.en_pin {
                push_derived(en, true, PinPull::None, "motor_driver.en_pin");
            }
            for pwm in &gd.pwm_pin {
                push_derived(pwm, true, PinPull::None, "motor_driver.pwm_pin");
            }
            for hp in &gd.high_pwm_pin {
                push_derived(hp, true, PinPull::None, "motor_driver.high_pwm_pin");
            }
            for lp in &gd.low_pwm_pin {
                push_derived(lp, true, PinPull::None, "motor_driver.low_pwm_pin");
            }
            if let Some(cs) = &gd.cs_pin {
                // Active-low CS (`!PC4`) idles high (`PC4`); active-high CS idles low (`!pin`).
                push_derived(cs, !cs.inverted, PinPull::None, "motor_driver.cs_pin");
            }
        }

        for port in self.communication.values() {
            if let Some(can_en) = &port.can_enable_pin {
                // Active-high CAN enable idles low (`!pin`); active-low standby idles high (`pin`).
                push_derived(can_en, !can_en.inverted, PinPull::None, "communication.can_enable_pin");
            }
        }

        for explicit in &self.board.initial_pins {
            let key = explicit.as_pin_name().to_ascii_uppercase();
            if key.is_empty() {
                continue;
            }
            if let Some(existing) = resolved
                .iter_mut()
                .find(|r| r.spec.as_pin_name().to_ascii_uppercase() == key)
            {
                existing.spec = explicit.clone();
                existing.source = SafePinSource::Explicit;
            } else {
                resolved.push(ResolvedSafePin {
                    spec: explicit.clone(),
                    source: SafePinSource::Explicit,
                });
            }
        }

        resolved
    }
}

#[cfg(feature = "foc")]
#[derive(Debug, Clone, Deserialize)]
pub(super) struct RawBarefocBoardConfig {
    pub board: BoardInfo,
    #[serde(default)]
    pub memory: RawMemoryLayout,
    #[serde(default)]
    pub communication: BTreeMap<String, CommunicationPortConfig>,
    #[serde(default)]
    pub bootloader: RawBootloaderConfig,
    #[serde(default)]
    pub safety: Option<RawSafetyLimits>,
    #[serde(default)]
    pub defaults: RuntimeDefaults,
    #[serde(default)]
    pub kinematics: BTreeMap<String, RawKinematicsJointConfig>,
    #[serde(deserialize_with = "deserialize_motor_driver_map")]
    pub motor_driver: BTreeMap<String, MotorDriverConfig>,
    #[serde(default)]
    pub sensor: BTreeMap<String, SensorInstanceConfig>,
    #[serde(default)]
    pub aux_sensor: BTreeMap<String, AuxSensorInstanceConfig>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bemf_sense: Option<BemfSenseConfig>,
    #[serde(default)]
    pub assets: BundledAssets,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BoardInfo {
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub description: String,
    pub mcu: String,
    #[serde(default)]
    pub family: String,
    #[serde(default)]
    pub system_clock_hz: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub universal_led: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub power_led: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub warning_led: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub comm_led: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub initial_pins: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vbus_adc_peripheral: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vbus_adc_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vbus_divider_scale: Option<f32>,
}

impl BoardInfo {
    /// Returns the configured indicator LEDs as `(field_name, &PinSpec)` pairs.
    pub fn status_led_entries(&self) -> [(&'static str, Option<&PinSpec>); 4] {
        [
            ("universal_led", self.universal_led.as_ref()),
            ("power_led", self.power_led.as_ref()),
            ("warning_led", self.warning_led.as_ref()),
            ("comm_led", self.comm_led.as_ref()),
        ]
    }

    /// Returns `true` when `warning_led` and `power_led` reference the same GPIO pin.
    pub fn warning_shares_power_led(&self) -> bool {
        match (&self.power_led, &self.warning_led) {
            (Some(p), Some(w)) => {
                p.as_pin_name().eq_ignore_ascii_case(w.as_pin_name())
            }
            _ => false,
        }
    }

    /// Validates indicator LED pin assignments.
    ///
    /// `warning_led` and `power_led` may share the same GPIO pin provided their polarity
    /// (`!` active-low) matches; all other duplicate pin assignments are rejected.
    pub fn validate_status_leds(&self) -> Result<(), String> {
        let mut seen: BTreeMap<String, (&'static str, bool)> = BTreeMap::new();
        for (field, spec_opt) in self.status_led_entries() {
            let Some(spec) = spec_opt else { continue };
            let pin = spec.as_pin_name().to_ascii_uppercase();
            if pin.is_empty() {
                return Err(format!("[board].{field} has an empty pin name"));
            }
            if let Some(&(prev, prev_inv)) = seen.get(&pin) {
                if field == "warning_led" && prev == "power_led" {
                    if prev_inv != spec.inverted {
                        return Err(format!(
                            "Pin conflict: [board].warning_led shares GPIO pin {pin} with [board].power_led but has mismatched polarity"
                        ));
                    }
                    continue;
                }
                return Err(format!(
                    "Pin conflict: GPIO pin {pin} in [board].{field} is already claimed by [board].{prev}"
                ));
            }
            seen.insert(pin, (field, spec.inverted));
        }
        Ok(())
    }

    /// Infers `family` and `system_clock_hz` from `mcu` when omitted in TOML.
    pub fn apply_mcu_defaults(&mut self) {
        let mcu_lower = self.mcu.to_ascii_lowercase();
        if self.family.trim().is_empty() {
            self.family = if mcu_lower.starts_with("stm32h5") {
                "stm32h5".to_string()
            } else if mcu_lower.starts_with("stm32g4") {
                "stm32g4".to_string()
            } else if mcu_lower.starts_with("stm32f4") {
                "stm32f4".to_string()
            } else if mcu_lower.starts_with("stm32f1") {
                "stm32f1".to_string()
            } else if mcu_lower.starts_with("rp2350") {
                "rp2350".to_string()
            } else if mcu_lower.starts_with("rp2040") {
                "rp2040".to_string()
            } else if mcu_lower.starts_with("py32f0") {
                "py32f0".to_string()
            } else if mcu_lower.starts_with("py32f4") {
                "py32f4".to_string()
            } else if mcu_lower.starts_with("nrf52") {
                "nrf52".to_string()
            } else {
                "stm32".to_string()
            };
        }
        if self.system_clock_hz == 0 {
            self.system_clock_hz = if mcu_lower.starts_with("stm32h503") {
                250_000_000
            } else if mcu_lower.starts_with("stm32g431") || mcu_lower.starts_with("stm32g474") {
                170_000_000
            } else if mcu_lower.starts_with("stm32f405") || mcu_lower.starts_with("stm32f407") {
                168_000_000
            } else if mcu_lower.starts_with("stm32f446") {
                180_000_000
            } else if mcu_lower.starts_with("rp2350") {
                150_000_000
            } else if mcu_lower.starts_with("rp2040") {
                133_000_000
            } else if mcu_lower.starts_with("py32f072") {
                72_000_000
            } else if mcu_lower.starts_with("py32f403") {
                144_000_000
            } else if mcu_lower.starts_with("nrf52840") {
                64_000_000
            } else {
                64_000_000
            };
        }
    }
}

/// Default bus speed (Hz / baud) when `bitrate` is omitted from a `.cfg` file:
/// - `i2c` / `i3c`: `400_000` (400 kHz)
/// - `uart` / `uart-multibus` / `uart-single-wire` / `rs485`: `250_000` (250 kbaud)
/// - `can` / `fdcan`: `1_000_000` (1 Mbps)
pub fn default_comm_bitrate(protocol: &str) -> u32 {
    match protocol.trim().to_ascii_lowercase().as_str() {
        "i2c" | "i3c" => 400_000,
        "can" | "fdcan" => 1_000_000,
        "uart" | "uart-multibus" | "uart-single-wire" | "rs485" => 250_000,
        _ => 400_000,
    }
}

fn default_role_target() -> String {
    "target".to_string()
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
pub struct CommunicationPortConfig {
    #[serde(default)]
    pub protocol: String,
    #[serde(default = "default_role_target")]
    pub role: String,
    #[serde(default)]
    pub bootloader: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bitrate: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub peripheral: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mux: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mux_address: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scl_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sda_pin: Option<PinSpec>,
    #[serde(default, alias = "tx_scl_pin", skip_serializing_if = "Option::is_none")]
    pub tx_pin: Option<PinSpec>,
    #[serde(default, alias = "rx_sda_pin", skip_serializing_if = "Option::is_none")]
    pub rx_pin: Option<PinSpec>,
    /// Single-wire half-duplex data pin (STM32 `USART_CR3.HDSEL = 1`).
    /// Used exclusively with `protocol: uart-single-wire` when TX and RX are
    /// shorted internally onto a single GPIO pin (leaving the RX pin free).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub data_pin: Option<PinSpec>,
    /// Optional RS-485 transceiver direction-enable pin (1-pin `DE` tied to
    /// `/RE`). Required when `protocol: rs485`; asserts before TX and releases
    /// after hardware `TC`. Supports the Klipper `!` active-low modifier.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub de_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sck_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub miso_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mosi_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub can_enable_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub address: Option<u8>,
    /// Optional TX DMA channel for an async sensor bus (e.g. `GPDMA1_CH0`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tx_dma: Option<String>,
    /// Optional RX DMA channel for an async sensor bus (e.g. `GPDMA1_CH1`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rx_dma: Option<String>,
    /// Optional interrupt-binding opt-in for an async sensor bus (e.g. `I2C1_EV`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub irq: Option<String>,
}

impl CommunicationPortConfig {
    /// Returns the primary TX / SCL pin (`scl_pin` or `tx_pin`).
    pub fn primary_tx_scl_pin(&self) -> Option<&PinSpec> {
        self.scl_pin.as_ref().or(self.tx_pin.as_ref())
    }

    /// Returns the primary RX / SDA pin (`sda_pin` or `rx_pin`).
    pub fn primary_rx_sda_pin(&self) -> Option<&PinSpec> {
        self.sda_pin.as_ref().or(self.rx_pin.as_ref())
    }

    /// Returns all configured pins on this communication port.
    pub fn pins(&self) -> Vec<(&'static str, &PinSpec)> {        let mut out = Vec::new();
        if let Some(p) = &self.scl_pin {
            out.push(("scl_pin", p));
        }
        if let Some(p) = &self.sda_pin {
            out.push(("sda_pin", p));
        }
        if let Some(p) = &self.tx_pin {
            out.push(("tx_pin", p));
        }
        if let Some(p) = &self.rx_pin {
            out.push(("rx_pin", p));
        }
        if let Some(p) = &self.data_pin {
            out.push(("data_pin", p));
        }
        if let Some(p) = &self.de_pin {
            out.push(("de_pin", p));
        }
        if let Some(p) = &self.sck_pin {
            out.push(("sck_pin", p));
        }
        if let Some(p) = &self.miso_pin {
            out.push(("miso_pin", p));
        }
        if let Some(p) = &self.mosi_pin {
            out.push(("mosi_pin", p));
        }
        if let Some(p) = &self.can_enable_pin {
            out.push(("can_enable_pin", p));
        }
        out
    }

    /// Returns all configured DMA channel identifiers on this port as
    /// `(field_name, channel)` pairs. Empty for boards that keep the blocking
    /// path.
    pub fn dma_channels(&self) -> Vec<(&'static str, &str)> {
        let mut out = Vec::new();
        if let Some(c) = self.tx_dma.as_deref() {
            if !c.trim().is_empty() {
                out.push(("tx_dma", c));
            }
        }
        if let Some(c) = self.rx_dma.as_deref() {
            if !c.trim().is_empty() {
                out.push(("rx_dma", c));
            }
        }
        out
    }

    /// Validates a single `[communication.<name>]` port definition.
    pub fn validate(&self, port_name: &str) -> Result<(), String> {
        if self.protocol.trim().is_empty() {
            return Err(format!(
                "[communication.{port_name}]: 'protocol' is required"
            ));
        }
        let proto = self.protocol.to_ascii_lowercase();
        match proto.as_str() {
            "i3c" | "i2c" | "spi" | "can" | "fdcan" | "uart" | "uart-multibus"
            | "uart-single-wire" | "rs485" | "usb" | "rtt" => {}
            other => {
                return Err(format!(
                    "[communication.{port_name}]: unsupported protocol '{other}'"
                ));
            }
        }

        let role = self.role.to_ascii_lowercase();
        match role.as_str() {
            "target" | "master" | "both" => {}
            other => {
                return Err(format!(
                    "[communication.{port_name}]: invalid role '{other}' (expected target, master, or both)"
                ));
            }
        }

        if self.bootloader && role == "master" {
            return Err(format!(
                "[communication.{port_name}]: bootloader = true is only valid when role is 'target' or 'both'"
            ));
        }

        let has_txrx = self.tx_pin.is_some() && self.rx_pin.is_some();
        let has_any_txrx = self.tx_pin.is_some() || self.rx_pin.is_some();
        match proto.as_str() {
            "uart" => {
                if self.data_pin.is_some() {
                    return Err(format!(
                        "[communication.{port_name}]: protocol 'uart' does not accept 'data_pin'"
                    ));
                }
                if self.de_pin.is_some() {
                    return Err(format!(
                        "[communication.{port_name}]: protocol 'uart' does not accept 'de_pin' (use 'protocol: rs485')"
                    ));
                }
                if !has_txrx {
                    return Err(format!(
                        "[communication.{port_name}]: protocol 'uart' requires 'tx_pin' and 'rx_pin'"
                    ));
                }
            }
            "uart-multibus" => {
                if self.data_pin.is_some() {
                    return Err(format!(
                        "[communication.{port_name}]: protocol 'uart-multibus' does not accept 'data_pin' (use 'protocol: uart-single-wire')"
                    ));
                }
                if self.de_pin.is_some() {
                    return Err(format!(
                        "[communication.{port_name}]: protocol 'uart-multibus' does not accept 'de_pin' (use 'protocol: rs485')"
                    ));
                }
                if !has_txrx {
                    return Err(format!(
                        "[communication.{port_name}]: protocol 'uart-multibus' requires 'tx_pin' and 'rx_pin'"
                    ));
                }
            }
            "uart-single-wire" => {
                if self.de_pin.is_some() {
                    return Err(format!(
                        "[communication.{port_name}]: protocol 'uart-single-wire' does not accept 'de_pin' (use 'protocol: rs485')"
                    ));
                }
                if self.data_pin.is_some() && has_any_txrx {
                    return Err(format!(
                        "[communication.{port_name}]: protocol 'uart-single-wire' accepts either 'data_pin' alone (HDSEL) or 'tx_pin' + 'rx_pin' (tied), not both"
                    ));
                }
                if self.data_pin.is_none() && !has_txrx {
                    return Err(format!(
                        "[communication.{port_name}]: protocol 'uart-single-wire' requires either 'data_pin' (HDSEL) or 'tx_pin' + 'rx_pin' (tied)"
                    ));
                }
            }
            "rs485" => {
                if self.data_pin.is_some() {
                    return Err(format!(
                        "[communication.{port_name}]: protocol 'rs485' does not accept 'data_pin'"
                    ));
                }
                if self.de_pin.is_none() || !has_txrx {
                    return Err(format!(
                        "[communication.{port_name}]: protocol 'rs485' requires 'de_pin', 'tx_pin', and 'rx_pin'"
                    ));
                }
            }
            _ => {}
        }

        if (self.mux.is_some() || self.mux_address.is_some()) && (proto != "i2c" || role == "target")
        {
            return Err(format!(
                "[communication.{port_name}]: mux / mux_address is only valid on i2c master/both buses"
            ));
        }

        if let (Some(tx), Some(rx)) = (self.tx_dma.as_deref(), self.rx_dma.as_deref()) {
            let (tx, rx) = (tx.trim(), rx.trim());
            if !tx.is_empty() && tx.eq_ignore_ascii_case(rx) {
                return Err(format!(
                    "[communication.{port_name}]: tx_dma and rx_dma must be different DMA channels (both '{tx}')"
                ));
            }
        }
        if !self.dma_channels().is_empty() && !matches!(proto.as_str(), "i2c" | "i3c" | "spi") {
            return Err(format!(
                "[communication.{port_name}]: tx_dma / rx_dma are only valid on i2c/i3c/spi buses"
            ));
        }
        if self.irq.is_some() && role == "target" {
            return Err(format!(
                "[communication.{port_name}]: irq binding is only valid on a master sensor bus"
            ));
        }

        Ok(())
    }
}

/// Validates all `[communication.<name>]` ports and checks for GPIO pin conflicts.
pub fn validate_communication_ports(
    ports: &BTreeMap<String, CommunicationPortConfig>,
) -> Result<(), String> {
    let mut claimed_pins: BTreeMap<String, String> = BTreeMap::new();
    let mut claimed_dma: BTreeMap<String, String> = BTreeMap::new();
    for (port_name, port) in ports {
        port.validate(port_name)?;
        for (field_name, channel) in port.dma_channels() {
            let ch = channel.trim().to_ascii_uppercase();
            if ch.is_empty() {
                continue;
            }
            if let Some(prev_port) = claimed_dma.insert(ch.clone(), port_name.clone()) {
                return Err(format!(
                    "DMA conflict: channel {ch} ({field_name}) in [communication.{port_name}] is already claimed by [communication.{prev_port}]"
                ));
            }
        }
        for (field_name, pin_spec) in port.pins() {
            let pin = pin_spec.as_pin_name().to_ascii_uppercase();
            if pin.is_empty() {
                continue;
            }
            if let Some(prev_port) = claimed_pins.insert(pin.clone(), port_name.clone()) {
                return Err(format!(
                    "Pin conflict: GPIO pin {pin} ({field_name}) in [communication.{port_name}] is already claimed by [communication.{prev_port}]"
                ));
            }
        }
    }
    Ok(())
}

/// Validates `[board]` status indicator LEDs for internal duplicates and conflicts with
/// `[board].vbus_adc_pin` or `[communication.*]` pins.
pub fn validate_board_pins(
    board: &BoardInfo,
    ports: &BTreeMap<String, CommunicationPortConfig>,
) -> Result<(), String> {
    board.validate_status_leds()?;

    let mut claimed: BTreeMap<String, String> = BTreeMap::new();
    for (field, spec_opt) in board.status_led_entries() {
        if let Some(spec) = spec_opt {
            claimed.insert(spec.as_pin_name().to_ascii_uppercase(), format!("[board].{field}"));
        }
    }
    if let Some(vbus) = &board.vbus_adc_pin {
        let pin = vbus.as_pin_name().to_ascii_uppercase();
        if !pin.is_empty() {
            if let Some(prev) = claimed.insert(pin.clone(), "[board].vbus_adc_pin".to_string()) {
                return Err(format!(
                    "Pin conflict: GPIO pin {pin} in [board].vbus_adc_pin is already claimed by {prev}"
                ));
            }
        }
    }
    for (port_name, port) in ports {
        for (field_name, pin_spec) in port.pins() {
            let pin = pin_spec.as_pin_name().to_ascii_uppercase();
            if pin.is_empty() {
                continue;
            }
            if let Some(prev) = claimed.get(&pin) {
                return Err(format!(
                    "Pin conflict: GPIO pin {pin} ({field_name}) in [communication.{port_name}] is already claimed by {prev}"
                ));
            }
        }
    }
    Ok(())
}

#[derive(Debug, Clone, Deserialize)]
pub(super) struct RawBootloaderConfig {
    #[serde(default)]
    pub enabled: Option<bool>,
    #[serde(default = "default_boot_window")]
    pub boot_window_ms: u32,
    #[serde(default = "default_true")]
    pub preserve_nvm: bool,
    #[serde(default)]
    pub mailbox_address: Option<u32>,
    #[serde(default)]
    pub mailbox_magic: Option<u64>,
}

impl Default for RawBootloaderConfig {
    fn default() -> Self {
        Self {
            enabled: None,
            boot_window_ms: default_boot_window(),
            preserve_nvm: true,
            mailbox_address: None,
            mailbox_magic: None,
        }
    }
}

impl RawBootloaderConfig {
    pub(super) fn resolve(
        self,
        _board: &BoardInfo,
        communication: &BTreeMap<String, CommunicationPortConfig>,
    ) -> BootloaderConfig {
        let enabled = self
            .enabled
            .unwrap_or_else(|| communication.values().any(|p| p.bootloader));
        let mailbox_magic = if enabled {
            self.mailbox_magic.or(Some(0x5984_E3FA_6CA1_589B))
        } else {
            self.mailbox_magic
        };
        BootloaderConfig {
            enabled,
            boot_window_ms: self.boot_window_ms,
            preserve_nvm: self.preserve_nvm,
            mailbox_address: self.mailbox_address,
            mailbox_magic,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct BootloaderConfig {
    #[serde(default = "default_true")]
    pub enabled: bool,
    #[serde(default = "default_boot_window")]
    pub boot_window_ms: u32,
    #[serde(default = "default_true")]
    pub preserve_nvm: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mailbox_address: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mailbox_magic: Option<u64>,
}

impl Default for BootloaderConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            boot_window_ms: default_boot_window(),
            preserve_nvm: true,
            mailbox_address: Some(0x2000_7FF8),
            mailbox_magic: Some(0x5984_E3FA_6CA1_589B),
        }
    }
}

fn default_true() -> bool {
    true
}

fn default_boot_window() -> u32 {
    250
}

#[cfg(feature = "foc")]
mod foc_board_types {
    use super::*;

    fn default_max_voltage_v() -> f32 { 24.0 }
    fn default_max_current_a() -> f32 { 5.0 }
    fn default_calib_max_current_a() -> f32 { 0.5 }
    fn default_calib_max_voltage_v() -> f32 { 4.2 }
    fn default_max_velocity_rad_s() -> f32 { 200.0 }
    fn default_temp_limit_mosfet_c() -> f32 { 85.0 }

    /// Raw `[safety]` section before unit/default resolution.
    #[derive(Debug, Clone, Deserialize, Default)]
    pub(in super::super) struct RawSafetyLimits {
        #[serde(default)]
        pub max_voltage: Option<f32>,
        #[serde(default, alias = "min_bus_voltage")]
        pub min_bus_voltage_v: Option<f32>,
        #[serde(default)]
        pub max_current: Option<f32>,
        #[serde(default, alias = "continuous_current")]
        pub continuous_current_a: Option<f32>,
        #[serde(default)]
        pub i2t_limit: Option<f32>,
        #[serde(default)]
        pub max_velocity: Option<f32>,
        #[serde(default)]
        pub max_velocity_rad: Option<f32>,
        #[serde(default)]
        pub temp_limit_mosfet: Option<f32>,
        #[serde(default, alias = "temp_limit_mcu")]
        pub temp_limit_mcu_c: Option<f32>,
        #[serde(default, alias = "temp_limit_motor")]
        pub temp_limit_motor_c: Option<f32>,
        #[serde(default)]
        pub stall_timeout_ms: Option<u32>,
        #[serde(default)]
        pub comm_timeout_ms: Option<u32>,
        #[serde(default)]
        pub runaway_timeout_ms: Option<u32>,
        #[serde(default)]
        pub max_angle_jump_rad: Option<f32>,
        #[serde(default)]
        pub max_enable_step_rad: Option<f32>,
        #[serde(default, alias = "homing_current_limit")]
        pub calib_max_current: Option<f32>,
        #[serde(default, alias = "homing_voltage_limit")]
        pub calib_max_voltage: Option<f32>,
    }

    /// Hard PCB safety ceilings and fault trip thresholds (`[safety]`).
    #[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
    pub struct SafetyLimits {
    #[serde(rename = "max_voltage", default = "default_max_voltage_v")]
    pub max_voltage_v: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_bus_voltage_v: Option<f32>,
    #[serde(rename = "max_current", default = "default_max_current_a")]
    pub max_current_a: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub continuous_current_a: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub i2t_limit: Option<f32>,
    #[serde(rename = "max_velocity_rad", default = "default_max_velocity_rad_s")]
    pub max_velocity_rad_s: f32,
    #[serde(rename = "temp_limit_mosfet", default, skip_serializing_if = "Option::is_none")]
    pub temp_limit_mosfet_c: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub temp_limit_mcu_c: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub temp_limit_motor_c: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stall_timeout_ms: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub comm_timeout_ms: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub runaway_timeout_ms: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_angle_jump_rad: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_enable_step_rad: Option<f32>,
    #[serde(rename = "calib_max_current", default = "default_calib_max_current_a")]
    pub calib_max_current_a: f32,
    #[serde(rename = "calib_max_voltage", default = "default_calib_max_voltage_v")]
    pub calib_max_voltage_v: f32,
}

impl SafetyLimits {
    pub(in super::super) fn from_raw(raw: Option<RawSafetyLimits>) -> Result<Self, String> {
        let s = raw.ok_or_else(|| {
            "Missing required [safety] section (safety.max_voltage is mandatory)".to_string()
        })?;
        let max_voltage_v = match s.max_voltage {
            Some(v) if v.is_finite() && v > 0.0 => v,
            Some(v) => {
                return Err(format!(
                    "[safety].max_voltage must be > 0 (got {v})"
                ));
            }
            None => {
                return Err(
                    "Missing required [safety].max_voltage".to_string()
                );
            }
        };
        let max_current_a = s.max_current.unwrap_or_else(default_max_current_a);
        let calib_max_current_a = match s.calib_max_current {
            Some(v) if v.is_finite() && v > 0.0 => {
                if v > max_current_a {
                    return Err(format!(
                        "[safety].calib_max_current ({v}) exceeds [safety].max_current ({max_current_a})"
                    ));
                }
                v
            }
            Some(v) => {
                return Err(format!(
                    "[safety].calib_max_current must be > 0 (got {v})"
                ));
            }
            None => max_current_a * 0.10,
        };
        let calib_max_voltage_v = match s.calib_max_voltage {
            Some(v) if v.is_finite() && v > 0.0 => {
                if v > max_voltage_v {
                    return Err(format!(
                        "[safety].calib_max_voltage ({v}) exceeds [safety].max_voltage ({max_voltage_v})"
                    ));
                }
                v
            }
            Some(v) => {
                return Err(format!(
                    "[safety].calib_max_voltage must be > 0 (got {v})"
                ));
            }
            None => (max_voltage_v * 0.80).min(4.2),
        };
        let max_velocity_rad_s = match (s.max_velocity, s.max_velocity_rad) {
            (Some(_), Some(_)) => {
                return Err(
                    "Specify either [safety].max_velocity (RPM) or [safety].max_velocity_rad (rad/s), not both".to_string()
                );
            }
            (Some(rpm), None) => rpm * std::f32::consts::TAU / 60.0,
            (None, Some(rad)) => rad,
            (None, None) => default_max_velocity_rad_s(),
        };
        Ok(Self {
            max_voltage_v,
            min_bus_voltage_v: s.min_bus_voltage_v,
            max_current_a,
            continuous_current_a: s.continuous_current_a,
            i2t_limit: s.i2t_limit,
            max_velocity_rad_s,
            temp_limit_mosfet_c: Some(
                s.temp_limit_mosfet
                    .unwrap_or_else(default_temp_limit_mosfet_c),
            ),
            temp_limit_mcu_c: s.temp_limit_mcu_c,
            temp_limit_motor_c: s.temp_limit_motor_c,
            stall_timeout_ms: s.stall_timeout_ms,
            comm_timeout_ms: s.comm_timeout_ms,
            runaway_timeout_ms: s.runaway_timeout_ms,
            max_angle_jump_rad: s.max_angle_jump_rad,
            max_enable_step_rad: s.max_enable_step_rad,
            calib_max_current_a,
            calib_max_voltage_v,
        })
    }
}

impl Default for SafetyLimits {
    fn default() -> Self {
        Self {
            max_voltage_v: default_max_voltage_v(),
            min_bus_voltage_v: None,
            max_current_a: default_max_current_a(),
            continuous_current_a: None,
            i2t_limit: None,
            max_velocity_rad_s: default_max_velocity_rad_s(),
            temp_limit_mosfet_c: Some(default_temp_limit_mosfet_c()),
            temp_limit_mcu_c: None,
            temp_limit_motor_c: None,
            stall_timeout_ms: None,
            comm_timeout_ms: None,
            runaway_timeout_ms: None,
            max_angle_jump_rad: None,
            max_enable_step_rad: None,
            calib_max_current_a: default_calib_max_current_a(),
            calib_max_voltage_v: default_calib_max_voltage_v(),
        }
    }
}

/// Initial runtime operating defaults (`[defaults]`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct RuntimeDefaults {
    #[serde(default = "default_node_id")]
    pub node_id: u8,
    #[serde(default = "default_pole_pairs")]
    pub pole_pairs: u8,
    #[serde(default = "default_voltage_limit")]
    pub voltage_limit: f32,
    #[serde(default = "default_current_limit")]
    pub current_limit: f32,
    #[serde(default = "default_velocity_limit")]
    pub velocity_limit: f32,
    #[serde(default = "default_pid_vel_p")]
    pub pid_velocity_p: f32,
    #[serde(default = "default_pid_vel_i")]
    pub pid_velocity_i: f32,
    #[serde(default = "default_pid_vel_d")]
    pub pid_velocity_d: f32,
    #[serde(default = "default_pid_vel_ramp")]
    pub pid_velocity_output_ramp: f32,
    #[serde(default = "default_pid_ang_p")]
    pub pid_angle_p: f32,
    #[serde(default = "default_pid_ang_i")]
    pub pid_angle_i: f32,
    #[serde(default = "default_pid_ang_d")]
    pub pid_angle_d: f32,
    #[serde(default = "default_lpf_vel_tf")]
    pub lpf_velocity_tf: f32,
    #[serde(default = "default_lpf_ang_tf")]
    pub lpf_angle_tf: f32,
}

fn default_diff_matrix() -> [f32; 4] { [0.5, 0.5, 0.5, -0.5] }
fn default_linkage_lengths() -> [f32; 4] { [1.0; 4] }

/// A `[kinematics <name>]` motor reference.
///
/// Accepts either a numeric `0..N_MOTORS` index or a symbolic `[motor_driver <name>]`
/// (optionally `<name>:<ch>`) reference, resolved at parse time by `resolve_kinematics`.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(untagged)]
pub enum MotorRef {
    /// Numeric motor-channel index (`0..N_MOTORS`).
    Index(u8),
    /// Symbolic `[motor_driver <name>]` or `<name>:<ch>` reference.
    Name(String),
}

impl MotorRef {
    /// Returns the raw textual form of this reference.
    pub fn as_text(&self) -> String {
        match self {
            Self::Index(i) => i.to_string(),
            Self::Name(s) => s.clone(),
        }
    }
}

/// Raw `[kinematics <name>]` section before symbolic motor references are resolved.
#[derive(Debug, Clone, Deserialize)]
pub struct RawKinematicsJointConfig {
    #[serde(rename = "type")]
    pub joint_type: String,
    #[serde(default)]
    pub motor: Option<MotorRef>,
    #[serde(default)]
    pub motors: Vec<MotorRef>,
    #[serde(default)]
    pub sensor: Option<u8>,
    #[serde(default)]
    pub sensors: Vec<u8>,
    #[serde(default)]
    pub transmission: String,
    #[serde(default = "default_gear_ratio")]
    pub gear_ratio: f32,
    #[serde(default = "default_diff_matrix")]
    pub diff_matrix: [f32; 4],
    #[serde(default = "default_linkage_lengths")]
    pub linkage_lengths: [f32; 4],
    #[serde(default)]
    pub soft_limit_min_rad: Option<f32>,
    #[serde(default)]
    pub soft_limit_max_rad: Option<f32>,
}

/// Resolves symbolic `[motor_driver <name>]` / `<name>:<ch>` motor references in
/// `[kinematics <name>]` `motor` / `motors` fields to canonical `0..N_MOTORS` indices.
///
/// `slot_ranges` is `(driver_name, channel_start, channel_count)` in declaration order.
pub fn resolve_kinematics(
    raw: BTreeMap<String, RawKinematicsJointConfig>,
    slot_ranges: &[(&str, usize, usize)],
) -> Result<BTreeMap<String, KinematicsJointConfig>, String> {
    let mut out = BTreeMap::new();
    for (name, r) in raw {
        let section = format!("[kinematics.{name}]");
        let motor = match &r.motor {
            Some(reference) => Some(resolve_motor_ref(reference, slot_ranges, &section, "motor")?),
            None => None,
        };
        let mut motors = Vec::with_capacity(r.motors.len());
        for reference in &r.motors {
            motors.push(resolve_motor_ref(reference, slot_ranges, &section, "motors")?);
        }
        out.insert(
            name,
            KinematicsJointConfig {
                joint_type: r.joint_type,
                motor,
                motors,
                sensor: r.sensor,
                sensors: r.sensors,
                transmission: r.transmission,
                gear_ratio: r.gear_ratio,
                diff_matrix: r.diff_matrix,
                linkage_lengths: r.linkage_lengths,
                soft_limit_min_rad: r.soft_limit_min_rad,
                soft_limit_max_rad: r.soft_limit_max_rad,
            },
        );
    }
    Ok(out)
}

fn resolve_motor_ref(
    reference: &MotorRef,
    slot_ranges: &[(&str, usize, usize)],
    section: &str,
    field: &str,
) -> Result<u8, String> {
    let text = match reference {
        MotorRef::Index(i) => return Ok(*i),
        MotorRef::Name(s) => s,
    };
    let trimmed = text.trim();
    let (slot_name, channel) = match trimmed.split_once(':') {
        Some((n, ch)) => {
            let parsed = ch.trim().parse::<usize>().map_err(|_| {
                format!(
                    "{section}: '{field}' reference '{trimmed}' has an invalid channel selector '{ch}'"
                )
            })?;
            (n.trim(), Some(parsed))
        }
        None => (trimmed, None),
    };
    let Some((_name, start, count)) = slot_ranges
        .iter()
        .find(|(n, _, _)| n.eq_ignore_ascii_case(slot_name))
    else {
        let known: Vec<&str> = slot_ranges.iter().map(|(n, _, _)| *n).collect();
        return Err(format!(
            "{section}: '{field}' references unknown [motor_driver {slot_name}] (declared drivers: {})",
            known.join(", ")
        ));
    };
    let ch = channel.unwrap_or(0);
    if ch >= *count {
        return Err(format!(
            "{section}: '{field}' reference '{trimmed}' selects channel {ch} but [motor_driver {slot_name}] declares {count} channel(s)"
        ));
    }
    let index = start + ch;
    if index > u8::MAX as usize {
        return Err(format!(
            "{section}: '{field}' reference '{trimmed}' resolves to out-of-range motor index {index}"
        ));
    }
    Ok(index as u8)
}

/// One named `[kinematics <name>]` joint instance.
///
/// Mirrors the 1-DOF / 2-DOF runtime joint model in
/// `openspec/changes/simplify-kinematics-1dof-2dof/design.md` section 1.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct KinematicsJointConfig {
    /// Joint arity: `"1dof"` (one motor) or `"2dof"` (two coupled motors).
    #[serde(rename = "type")]
    pub joint_type: String,
    /// Motor index for a `1dof` joint (must be empty for `2dof`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motor: Option<u8>,
    /// Two distinct motor indices for a `2dof` joint (must be empty for `1dof`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub motors: Vec<u8>,
    /// Sensor channel for a `1dof` joint; defaults to `motor` when omitted.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sensor: Option<u8>,
    /// Two sensor channels for a `2dof` joint; defaults to `motors` when omitted.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sensors: Vec<u8>,
    /// Transmission model; defaults to `linear_gear` (1dof) / `differential` (2dof).
    #[serde(default)]
    pub transmission: String,
    /// Gear reduction ratio (default 1.0).
    #[serde(default = "default_gear_ratio")]
    pub gear_ratio: f32,
    /// 2x2 differential coupling matrix `[T11, T12, T21, T22]`.
    #[serde(default = "default_diff_matrix")]
    pub diff_matrix: [f32; 4],
    /// Four-bar / eccentric-cam linkage lengths.
    #[serde(default = "default_linkage_lengths")]
    pub linkage_lengths: [f32; 4],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub soft_limit_min_rad: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub soft_limit_max_rad: Option<f32>,
}

impl KinematicsJointConfig {
    /// Resolves the effective arity (case-insensitive) or `None` when unsupported.
    pub fn dof(&self) -> Option<u8> {
        match self.joint_type.trim().to_ascii_lowercase().as_str() {
            "1dof" => Some(1),
            "2dof" => Some(2),
            _ => None,
        }
    }

    /// Resolves the configured transmission, defaulting per arity.
    pub fn effective_transmission(&self) -> &str {
        if !self.transmission.trim().is_empty() {
            return &self.transmission;
        }
        match self.dof() {
            Some(2) => "differential",
            _ => "linear_gear",
        }
    }

    /// Fills in the arity-dependent default transmission when omitted.
    pub fn infer_defaults(&mut self) {
        if self.transmission.trim().is_empty() {
            self.transmission = self.effective_transmission().to_string();
        }
    }

    /// Returns the motor indices claimed by this joint.
    pub fn claimed_motors(&self) -> Vec<u8> {
        match self.dof() {
            Some(2) => self.motors.clone(),
            _ => self.motor.into_iter().collect(),
        }
    }

    /// Returns the effective sensor channels (defaults to the motor channels).
    pub fn effective_sensors(&self) -> Vec<u8> {
        match self.dof() {
            Some(2) => {
                if self.sensors.is_empty() {
                    self.motors.clone()
                } else {
                    self.sensors.clone()
                }
            }
            _ => vec![self.sensor.unwrap_or(self.motor.unwrap_or(0))],
        }
    }
}

/// Coupling bits assigned to supported `2dof` motor pairs by `ActuatorAssembly`.
fn coupling_bit_for_pair(pair: (u8, u8)) -> Option<u8> {
    match pair {
        (0, 1) => Some(0x01),
        (2, 3) => Some(0x02),
        (1, 2) => Some(0x04),
        (0, 2) => Some(0x08),
        (0, 3) => Some(0x10),
        (1, 3) => Some(0x20),
        _ => None,
    }
}

/// Validates all named `[kinematics <name>]` joints.
///
/// Enforces the rules in `design.md` section 2: arity, motor/sensor ranges,
/// unique motor ownership, and supported `2dof` coupling pairs.
pub fn validate_kinematics(
    joints: &BTreeMap<String, KinematicsJointConfig>,
) -> Result<(), String> {
    let mut claimed: BTreeMap<u8, &str> = BTreeMap::new();

    for (name, joint) in joints {
        let section = format!("[kinematics.{name}]");
        let Some(dof) = joint.dof() else {
            return Err(format!(
                "{section}: unsupported type '{}' (expected '1dof' or '2dof')",
                joint.joint_type
            ));
        };

        let motors: Vec<u8> = if dof == 1 {
            if !joint.motors.is_empty() {
                return Err(format!("{section}: 'motors' is only valid for type = \"2dof\""));
            }
            if !joint.sensors.is_empty() {
                return Err(format!("{section}: 'sensors' is only valid for type = \"2dof\""));
            }
            let Some(m) = joint.motor else {
                return Err(format!("{section}: 'motor' (0..3) is required for type = \"1dof\""));
            };
            if m > 3 {
                return Err(format!("{section}: motor index {m} out of range (expected 0..3)"));
            }
            if let Some(s) = joint.sensor {
                if s > 3 {
                    return Err(format!("{section}: sensor index {s} out of range (expected 0..3)"));
                }
            }
            vec![m]
        } else {
            if joint.motor.is_some() {
                return Err(format!("{section}: 'motor' is only valid for type = \"1dof\""));
            }
            if joint.sensor.is_some() {
                return Err(format!("{section}: 'sensor' is only valid for type = \"1dof\""));
            }
            if joint.motors.len() != 2 {
                return Err(format!(
                    "{section}: 'motors' must contain exactly 2 distinct indices for type = \"2dof\""
                ));
            }
            if joint.motors[0] == joint.motors[1] {
                return Err(format!("{section}: duplicate motor index in 'motors'"));
            }
            for &m in &joint.motors {
                if m > 3 {
                    return Err(format!("{section}: motor index {m} out of range (expected 0..3)"));
                }
            }
            if !joint.sensors.is_empty() {
                if joint.sensors.len() != 2 {
                    return Err(format!("{section}: 'sensors' must contain exactly 2 indices"));
                }
                for &s in &joint.sensors {
                    if s > 3 {
                        return Err(format!("{section}: sensor index {s} out of range (expected 0..3)"));
                    }
                }
            }
            let mut pair = joint.motors.clone();
            pair.sort_unstable();
            let (a, b) = (pair[0], pair[1]);
            if coupling_bit_for_pair((a, b)).is_none() {
                return Err(format!(
                    "{section}: unsupported 2dof motor pair ({a}, {b}); expected distinct indices in 0..=3"
                ));
            }
            pair.to_vec()
        };

        for &m in motors.iter() {
            if let Some(prev) = claimed.insert(m, name.as_str()) {
                return Err(format!(
                    "{section}: motor {m} is already claimed by [kinematics.{prev}]"
                ));
            }
        }
    }
    Ok(())
}

/// Derives the runtime coupling bitmask and sensor map from validated named joints.
///
/// `sensor_map[m] = s` for every claimed motor, and `2dof` pairs set bits
/// `0x01` `(0,1)`, `0x02` `(2,3)`, `0x04` `(1,2)`, `0x08` `(0,2)`,
/// `0x10` `(0,3)`, or `0x20` `(1,3)`.
pub fn derive_coupling_mask_and_sensor_map(
    joints: &BTreeMap<String, KinematicsJointConfig>,
) -> (u8, [u8; 4]) {
    let mut coupling_mask = 0u8;
    let mut sensor_map = [0u8, 1, 2, 3];
    for joint in joints.values() {
        let motors = joint.claimed_motors();
        let sensors = joint.effective_sensors();
        for (idx, &m) in motors.iter().enumerate() {
            if let Some(&s) = sensors.get(idx) {
                sensor_map[m as usize] = s;
            }
        }
        if joint.dof() == Some(2) && motors.len() == 2 {
            let mut pair = [motors[0], motors[1]];
            pair.sort_unstable();
            if let Some(bit) = coupling_bit_for_pair((pair[0], pair[1])) {
                coupling_mask |= bit;
            }
        }
    }
    (coupling_mask, sensor_map)
}

fn default_node_id() -> u8 { 1 }
fn default_pole_pairs() -> u8 { 7 }
fn default_voltage_limit() -> f32 { 6.0 }
fn default_current_limit() -> f32 { 2.0 }
fn default_velocity_limit() -> f32 { 100.0 }
fn default_pid_vel_p() -> f32 { 0.25 }
fn default_pid_vel_i() -> f32 { 3.5 }
fn default_pid_vel_d() -> f32 { 0.001 }
fn default_pid_vel_ramp() -> f32 { 100.0 }
fn default_pid_ang_p() -> f32 { 20.0 }
fn default_pid_ang_i() -> f32 { 0.0 }
fn default_pid_ang_d() -> f32 { 0.05 }
fn default_lpf_vel_tf() -> f32 { 0.015 }
fn default_lpf_ang_tf() -> f32 { 0.0 }
fn default_gear_ratio() -> f32 { 1.0 }

impl Default for RuntimeDefaults {
    fn default() -> Self {
        Self {
            node_id: default_node_id(),
            pole_pairs: default_pole_pairs(),
            voltage_limit: default_voltage_limit(),
            current_limit: default_current_limit(),
            velocity_limit: default_velocity_limit(),
            pid_velocity_p: default_pid_vel_p(),
            pid_velocity_i: default_pid_vel_i(),
            pid_velocity_d: default_pid_vel_d(),
            pid_velocity_output_ramp: default_pid_vel_ramp(),
            pid_angle_p: default_pid_ang_p(),
            pid_angle_i: default_pid_ang_i(),
            pid_angle_d: default_pid_ang_d(),
            lpf_velocity_tf: default_lpf_vel_tf(),
            lpf_angle_tf: default_lpf_ang_tf(),
        }
    }
}

/// Validates that `[defaults]` operating limits do not exceed `[safety]` hardware ceilings.
pub fn validate_safety_and_defaults(
    safety: &SafetyLimits,
    defaults: &RuntimeDefaults,
) -> Result<(), String> {
    if defaults.voltage_limit > safety.max_voltage_v {
        return Err(format!(
            "[defaults].voltage_limit ({}) exceeds [safety].max_voltage_v ({})",
            defaults.voltage_limit, safety.max_voltage_v
        ));
    }
    if defaults.current_limit > safety.max_current_a {
        return Err(format!(
            "[defaults].current_limit ({}) exceeds [safety].max_current_a ({})",
            defaults.current_limit, safety.max_current_a
        ));
    }
    if defaults.velocity_limit > safety.max_velocity_rad_s {
        return Err(format!(
            "[defaults].velocity_limit ({}) exceeds [safety].max_velocity_rad_s ({})",
            defaults.velocity_limit, safety.max_velocity_rad_s
        ));
    }
    if let Some(cc) = safety.continuous_current_a {
        if cc > safety.max_current_a {
            return Err(format!(
                "[safety].continuous_current_a ({cc}) exceeds [safety].max_current_a ({})",
                safety.max_current_a
            ));
        }
    }
    Ok(())
}

fn default_motor_driver_type() -> String {
    "generic".to_string()
}

fn default_pwm_frequency_hz() -> u32 {
    24_000
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MotorDriverConfig {
    #[serde(rename = "type", alias = "driver_type", default = "default_motor_driver_type")]
    pub driver_type: String,
    #[serde(default)]
    pub topology: String,
    #[serde(default = "default_pwm_frequency_hz")]
    pub pwm_frequency_hz: u32,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub high_pwm_pin: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub low_pwm_pin: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pwm_pin: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub en_pin: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub dir_pin: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sleep_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fault_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cs_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spi_bus: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spi_sck_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spi_mosi_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spi_miso_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub current_sense: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub current_adc_pin: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub csa_gain: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ripropi_ohms: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shunt_ohms: Option<f32>,
}

/// Classification of a `[motor_driver]` control pin that may be shared between blocks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum SharedPinKind {
    /// `sleep_pin`
    Sleep,
    /// Driver-level `en_pin` (only when `en_pin.len() == 1` on `h_bridge` / `stepper`).
    Enable,
    /// `fault_pin`
    Fault,
}

impl SharedPinKind {
    /// Returns the `.cfg` field name this kind originates from.
    pub fn field_name(self) -> &'static str {
        match self {
            Self::Sleep => "sleep_pin",
            Self::Enable => "en_pin",
            Self::Fault => "fault_pin",
        }
    }
}

/// A `sleep_pin` / driver-level `en_pin` / `fault_pin` shared by two or more
/// `[motor_driver]` blocks with identical polarity and pull.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SharedDriverPin {
    pub kind: SharedPinKind,
    pub spec: PinSpec,
    /// Driver slot indices (declaration order) referencing this pin.
    pub slots: Vec<usize>,
}

impl MotorDriverConfig {
    /// Returns the control pins of this block that are allowed to be shared with other
    /// `[motor_driver]` blocks: `sleep_pin`, `fault_pin`, and a driver-level `en_pin`
    /// when `en_pin.len() == 1` on an `h_bridge` / `stepper` topology.
    pub fn shareable_control_pins(&self) -> Vec<(SharedPinKind, &PinSpec)> {
        let mut out: Vec<(SharedPinKind, &PinSpec)> = Vec::new();
        if let Some(p) = self.sleep_pin.as_ref() {
            out.push((SharedPinKind::Sleep, p));
        }
        let topo = self.topology.to_ascii_lowercase();
        if self.en_pin.len() == 1 && (topo == "h_bridge" || topo == "stepper") {
            out.push((SharedPinKind::Enable, &self.en_pin[0]));
        }
        if let Some(p) = self.fault_pin.as_ref() {
            out.push((SharedPinKind::Fault, p));
        }
        out
    }

    /// Returns the number of motor channels driven by this `[motor_driver]` block.
    pub fn channel_count(&self) -> usize {
        if self.topology.eq_ignore_ascii_case("h_bridge") {
            if !self.high_pwm_pin.is_empty() {
                self.high_pwm_pin.len()
            } else {
                self.pwm_pin.len().max(1)
            }
        } else {
            1
        }
    }

    /// Returns the effective current-sense topology (`"lowside" | "highside" | "inline" | "none"`).
    pub fn effective_current_sense(&self) -> &str {
        if let Some(cs) = self.current_sense.as_deref() {
            cs
        } else if !self.current_adc_pin.is_empty() {
            "lowside"
        } else {
            "none"
        }
    }

    /// Data-driven driver preset for this block's `driver_type`, if one
    /// exists (hardware-only presets share the generic half-bridge stage;
    /// see `crate::driver_presets`). `None` for unlisted types — codegen
    /// falls back to topology-derived metadata.
    pub fn preset(&self) -> Option<&'static crate::driver_presets::DriverPreset> {
        crate::driver_presets::lookup_driver_preset(&self.driver_type)
    }

    /// Infers `topology` from `driver_type` when omitted.
    pub fn infer_defaults(&mut self) {
        if self.topology.trim().is_empty() {
            self.topology = match self.driver_type.to_ascii_lowercase().as_str() {
                "drv8411a" | "generic_1pwm" | "generic_2pwm" | "generic_hbridge" => {
                    "h_bridge".to_string()
                }
                "drv8311" | "drv8316" | "drv8311h" | "drv8316h" | "drv8311s" | "drv8316c"
                | "generic_3pwm" | "generic_6pwm" => "half_bridge".to_string(),
                "stepper_2pwm" | "stepper_4pwm" | "tmc2209" | "drv8825" => {
                    "stepper".to_string()
                }
                _ => {
                    let count = self.high_pwm_pin.len().max(self.pwm_pin.len());
                    if count == 3 {
                        "half_bridge".to_string()
                    } else {
                        "h_bridge".to_string()
                    }
                }
            };
        }
    }

    /// Validates drive arrays, topology, current-sense fields, and MCU timer assignment.
    ///
    /// Timer assignment here is solved for this block in isolation; board-wide cross-driver
    /// conflict checking is performed by `crate::timer_solver::solve_board_timers`.
    pub fn validate(&self, name: &str, mcu: &str) -> Result<(), String> {
        self.validate_shape(name)?;
        if mcu.to_ascii_lowercase().starts_with("stm32") {
            let mut claimed = crate::timer_solver::ClaimedTimers::new();
            crate::timer_solver::solve_driver_timers(mcu, name, self, &mut claimed)?;
        }
        Ok(())
    }

    /// Validates drive arrays, topology, and current-sense fields (no timer solving).
    pub fn validate_shape(&self, name: &str) -> Result<(), String> {
        let topo = self.topology.to_ascii_lowercase();
        if topo != "h_bridge" && topo != "half_bridge" && topo != "stepper" {
            return Err(format!(
                "[motor_driver.{name}]: invalid topology '{}' (expected 'h_bridge', 'half_bridge', or 'stepper')",
                self.topology
            ));
        }

        let cs = self.effective_current_sense().to_ascii_lowercase();
        if !matches!(cs.as_str(), "lowside" | "highside" | "inline" | "none") {
            return Err(format!(
                "[motor_driver.{name}]: invalid current_sense '{cs}' (expected 'lowside', 'highside', 'inline', or 'none')"
            ));
        }

        let has_hi_lo = !self.high_pwm_pin.is_empty() || !self.low_pwm_pin.is_empty();
        let has_pwm_en_dir = !self.pwm_pin.is_empty();
        if !has_hi_lo && !has_pwm_en_dir {
            return Err(format!(
                "[motor_driver.{name}]: must specify either high_pwm_pin/low_pwm_pin or pwm_pin (+ en_pin / dir_pin)"
            ));
        }
        if has_hi_lo && self.high_pwm_pin.len() != self.low_pwm_pin.len() {
            return Err(format!(
                "[motor_driver.{name}]: high_pwm_pin ({}) and low_pwm_pin ({}) must have equal lengths",
                self.high_pwm_pin.len(),
                self.low_pwm_pin.len()
            ));
        }
        if !self.en_pin.is_empty() {
            // high/low_pwm (H-bridge / 6-PWM) blocks take a single driver-level `en_pin`
            // or one `en_pin` per channel; pwm/en blocks pair `pwm_pin` with `en_pin`.
            let en_ok = if has_hi_lo {
                self.en_pin.len() == 1 || self.en_pin.len() == self.high_pwm_pin.len()
            } else {
                self.pwm_pin.len() == self.en_pin.len()
                    || (topo == "stepper" && self.en_pin.len() <= 2)
            };
            if !en_ok {
                return Err(format!(
                    "[motor_driver.{name}]: en_pin ({}) must be 1 (driver-level) or match the channel count ({})",
                    self.en_pin.len(),
                    if has_hi_lo { self.high_pwm_pin.len() } else { self.pwm_pin.len() }
                ));
            }
        }
        if !self.dir_pin.is_empty() && self.pwm_pin.len() != self.dir_pin.len() {
            return Err(format!(
                "[motor_driver.{name}]: pwm_pin ({}) and dir_pin ({}) must have equal lengths",
                self.pwm_pin.len(),
                self.dir_pin.len()
            ));
        }
        if !has_hi_lo && topo == "h_bridge" && self.dir_pin.is_empty() {
            return Err(format!(
                "[motor_driver.{name}]: h_bridge pwm_pin topology requires one dir_pin per channel (1-PWM bridges need a direction pin)"
            ));
        }
        if topo == "stepper" && self.pwm_pin.len() != 2 && self.pwm_pin.len() != 4 {
            return Err(format!(
                "[motor_driver.{name}]: stepper topology requires 2 or 4 pwm_pin entries (got {})",
                self.pwm_pin.len()
            ));
        }

        let count = if has_hi_lo {
            self.high_pwm_pin.len()
        } else {
            self.pwm_pin.len()
        };
        if !self.current_adc_pin.is_empty() && self.current_adc_pin.len() > count {
            return Err(format!(
                "[motor_driver.{name}]: current_adc_pin ({}) exceeds bridge/phase count ({count})",
                self.current_adc_pin.len()
            ));
        }

        Ok(())
    }
}

/// Validates GPIO pin usage across all `[motor_driver]` blocks (REQ-2).
///
/// - PWM pins (`pwm_pin` / `high_pwm_pin` / `low_pwm_pin`), ADC pins (`current_adc_pin`),
///   and driver SPI CS pins (`cs_pin`) MUST be strictly unique across all blocks.
/// - `sleep_pin`, driver-level `en_pin` (`en_pin.len() == 1` on `h_bridge` / `stepper`),
///   and `fault_pin` MAY be shared only when polarity (`inverted`) and `pull` match
///   identically across every referencing block.
pub fn validate_motor_driver_pins(
    drivers: &[(String, MotorDriverConfig)],
) -> Result<(), String> {
    // Strictly unique pins: PWM, ADC, and SPI CS.
    let mut unique: BTreeMap<String, (&'static str, String)> = BTreeMap::new();
    fn claim_unique(
        unique: &mut BTreeMap<String, (&'static str, String)>,
        name: &str,
        spec: &PinSpec,
        kind: &'static str,
    ) -> Result<(), String> {
        let pin = spec.as_pin_name().to_ascii_uppercase();
        if pin.is_empty() {
            return Ok(());
        }
        if let Some((prev_kind, prev_name)) = unique.get(&pin) {
            return Err(format!(
                "Pin conflict: GPIO pin {pin} ([motor_driver.{name}] {kind}) is already claimed by [motor_driver.{prev_name}] ({prev_kind}); PWM, ADC, and CS pins must be unique across all [motor_driver] blocks"
            ));
        }
        unique.insert(pin, (kind, name.to_string()));
        Ok(())
    }
    for (name, md) in drivers {
        for p in md.pwm_pin.iter().chain(md.high_pwm_pin.iter()).chain(md.low_pwm_pin.iter()) {
            claim_unique(&mut unique, name, p, "pwm_pin")?;
        }
        for p in &md.current_adc_pin {
            claim_unique(&mut unique, name, p, "current_adc_pin")?;
        }
        if let Some(cs) = &md.cs_pin {
            claim_unique(&mut unique, name, cs, "cs_pin")?;
        }
    }

    // Shareable control pins: identical GPIO, polarity, and pull required.
    let mut shared: BTreeMap<(SharedPinKind, String), (PinSpec, Vec<String>)> = BTreeMap::new();
    for (name, md) in drivers {
        for (kind, spec) in md.shareable_control_pins() {
            let pin = spec.as_pin_name().to_ascii_uppercase();
            if pin.is_empty() {
                continue;
            }
            let entry = shared.entry((kind, pin)).or_insert_with(|| (spec.clone(), Vec::new()));
            if entry.0.inverted != spec.inverted || entry.0.pull != spec.pull {
                let prev = entry
                    .1
                    .first()
                    .map(|n| format!("[motor_driver.{n}]"))
                    .unwrap_or_default();
                return Err(format!(
                    "Pin conflict: [motor_driver.{name}] {} '{}' has mismatched polarity/pull with {prev} ('{}' vs '{}'); shared sleep_pin / en_pin / fault_pin require identical polarity and pull",
                    kind.field_name(),
                    spec,
                    entry.0,
                    spec,
                ));
            }
            entry.1.push(name.clone());
        }
    }
    Ok(())
}

pub(super) fn deserialize_motor_driver_map<'de, D>(
    deserializer: D,
) -> Result<BTreeMap<String, MotorDriverConfig>, D::Error>
where
    D: Deserializer<'de>,
{
    let val = serde_json::Value::deserialize(deserializer)?;
    let table = val
        .as_object()
        .ok_or_else(|| serde::de::Error::custom("[motor_driver] must be a section table"))?;
    if table.is_empty() {
        return Err(serde::de::Error::custom("[motor_driver] cannot be empty"));
    }

    let all_tables = table.values().all(|v| v.is_object());
    if all_tables {
        let mut map = BTreeMap::new();
        for (k, v) in table {
            let gd: MotorDriverConfig = serde_json::from_value(v.clone())
                .map_err(|e| serde::de::Error::custom(format!("[motor_driver.{k}]: {e}")))?;
            map.insert(k.clone(), gd);
        }
        Ok(map)
    } else {
        let gd: MotorDriverConfig = serde_json::from_value(val)
            .map_err(|e| serde::de::Error::custom(format!("[motor_driver]: {e}")))?;
        let mut map = BTreeMap::new();
        map.insert("default".to_string(), gd);
        Ok(map)
    }
}

pub(super) fn serialize_motor_driver_map<S>(
    map: &BTreeMap<String, MotorDriverConfig>,
    serializer: S,
) -> Result<S::Ok, S::Error>
where
    S: Serializer,
{
    if map.len() == 1 {
        if let Some(gd) = map.get("default") {
            return gd.serialize(serializer);
        }
    }
    map.serialize(serializer)
}

/// Named `[sensor.<name>]` instance configuration.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
pub struct SensorInstanceConfig {
    #[serde(rename = "type", default, skip_serializing_if = "Option::is_none")]
    pub sensor_type: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub default: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub supported: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bus: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cs_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mosi_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clk_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub data_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub address: Option<u8>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub addresses: Vec<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motor: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mux_channel: Option<u8>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pins: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub index_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cpr: Option<u32>,
    #[serde(default)]
    pub crc: bool,
    /// Virtual neutral (`COMMON`) ADC pin for `sensorless_bemf` (e.g. `PA0`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub common_pin: Option<PinSpec>,
    /// Three phase BEMF divider ADC pins (`PH_A, PH_B, PH_C`) for `sensorless_bemf`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub phase_pins: Vec<PinSpec>,
    /// Resistor divider gain `(R_top + R_bot) / R_bot` for BEMF ADC scaling.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bemf_divider_gain: Option<f32>,
    /// Low-speed sine startup mode (`"voltage"` for `V/f` or `"current"` for `I/f`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sine_start_mode: Option<String>,
    /// Open-loop `V/f` startup voltage amplitude (Volts).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_voltage_vf: Option<f32>,
    /// Current-limited `I/f` startup target q-axis current (Amps).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_current_if: Option<f32>,
    /// Electrical angular velocity threshold (rad/s) to hand over to BEMF.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub changeover_elec_velocity: Option<f32>,
    /// Electrical angular velocity hysteresis re-entry threshold (rad/s).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reentry_elec_velocity: Option<f32>,
    /// BEMF commutation timing advance in electrical degrees (`0.0..=29.0`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub timing_advance_deg: Option<f32>,
    /// Demagnetization blanking fraction (`0.0..=0.8`) of commutation interval.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub blanking_fraction: Option<f32>,
    /// Consecutive-sample digital filter count for zero-crossing confirmation.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub filter_samples: Option<u8>,
    /// BEMF zero-crossing timeout per sector in microseconds.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bemf_timeout_us: Option<u32>,
    /// Effective resistance $R_{eff} = R_s + R_{DS(on)}$ in Ohms for Option B observers.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub r_eff: Option<f32>,
    /// Static dead-time voltage drop $V_{dead}$ in Volts for Option B observers.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub v_dead: Option<f32>,
    /// Direct-axis inductance $L_d$ in Henries.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub l_d: Option<f32>,
    /// Quadrature-axis inductance $L_q$ in Henries (used for Active Flux).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub l_q: Option<f32>,
    /// Permanent-magnet flux linkage $\lambda_m$ in Webers.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lambda_m: Option<f32>,
    /// Option B2 HFI carrier voltage $V_{hf}$ in Volts.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hfi_v: Option<f32>,
    /// Option B2 HFI injection angle in degrees (`0.0` = d-axis, `45.0` = `HFI_45`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hfi_angle_deg: Option<f32>,
    /// Option B2 Flux-Intensifying (`FI`) $d$-axis bias current in Amps.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fi_id_bias: Option<f32>,
    /// PWM carrier frequency in Hz for `V0`-synced HFI (e.g. `32000`–`40000`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pwm_freq_hz: Option<u32>,
    /// Maximum modulation index (`0.5..=0.98`) during HFI to preserve `V0` CSA window.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_mod_index: Option<f32>,
}

impl SensorInstanceConfig {
    /// Returns the active sensor type name (`type` or `default`).
    pub fn active_type(&self) -> &str {
        self.sensor_type
            .as_deref()
            .or(self.default.as_deref())
            .unwrap_or("virtual")
    }

    /// Returns the effective CPR, auto-defaulted from the sensor type if omitted.
    pub fn effective_cpr(&self) -> u32 {
        self.cpr
            .unwrap_or_else(|| default_cpr_for_sensor(self.active_type()))
    }

    /// Returns `true` when this slot is runtime-configurable (`default:` / `supported:` without a fixed `type:`).
    pub fn is_runtime_configurable(&self) -> bool {
        self.sensor_type.is_none()
    }

    /// Maps a sensor type string to the canonical `barefoc_registers::SensorType` u8 ID.
    pub fn sensor_type_id(name: &str) -> Option<u8> {
        SensorType::from_str_name(name).map(|ty| ty as u8)
    }

    /// Infer the bus protocol string (`"i2c"` / `"spi"`) for this sensor's `bus` field.
    fn bus_protocol<'a>(&self, comm: &'a BTreeMap<String, CommunicationPortConfig>) -> Option<&'a str> {
        let bus_name = self.bus.as_deref()?;
        if let Some(port) = comm.get(bus_name) {
            Some(port.protocol.as_str())
        } else {
            let upper = bus_name.to_ascii_uppercase();
            if upper.starts_with("I2C") || upper.starts_with("I3C") {
                Some("i2c")
            } else if upper.starts_with("SPI") {
                Some("spi")
            } else {
                None
            }
        }
    }

    /// Returns the per-slot capability bitmask (`1 << SensorType as u8`).
    ///
    /// - If `supported:` is non-empty, returns the union of its listed sensor bits.
    /// - If `type:` is set (locked onboard slot), returns only that single sensor's bit.
    /// - If `default:` is set without `supported:` (external runtime-selectable slot),
    ///   auto-derives all sensors matching `bus.protocol` (plus the default sensor bit).
    pub fn supported_mask(&self, comm: &BTreeMap<String, CommunicationPortConfig>) -> u16 {
        if !self.supported.is_empty() {
            let mut mask = 0u16;
            for item in &self.supported {
                if let Some(id) = Self::sensor_type_id(item) {
                    mask |= 1u16 << id;
                }
            }
            mask
        } else if self.sensor_type.is_some() {
            Self::sensor_type_id(self.active_type())
                .map(|id| 1u16 << id)
                .unwrap_or(0)
        } else {
            let mut mask = self
                .bus_protocol(comm)
                .map(SensorType::default_mask_for_protocol)
                .unwrap_or(0);
            if let Some(id) = Self::sensor_type_id(self.active_type()) {
                mask |= 1u16 << id;
            }
            mask
        }
    }
}

/// Returns the default counts-per-revolution for known magnetic/digital sensors.
pub fn default_cpr_for_sensor(sensor_type: &str) -> u32 {
    match sensor_type.to_ascii_lowercase().as_str() {
        "as5600" => 4096,
        "as5048b" | "mt6701" | "mt6701_ssi" | "as5047p" | "as5048a" | "ma730" => 16384,
        "tmag5273" => 65536,
        "hall" => 6,
        _ => 16384,
    }
}

/// Validates a single sensor type name against the slot's bus / pin configuration.
fn validate_sensor_transport(
    slot_name: &str,
    type_name: &str,
    s: &SensorInstanceConfig,
    bus_protocol: Option<&str>,
) -> Result<(), String> {
    let ty = SensorType::from_str_name(type_name)
        .ok_or_else(|| format!("[sensor.{slot_name}]: unknown sensor type '{type_name}'"))?;
    let transport = ty.transport();
    if matches!(transport, barefoc_registers::SensorTransport::SensorlessFoc) {
        if s.bus.is_some() {
            return Err(format!(
                "[sensor.{slot_name}]: '{type_name}' is CSA/ADC-based and must not specify 'bus'"
            ));
        }
        if let Some(m) = s.max_mod_index {
            if !(0.5..=0.98).contains(&m) {
                return Err(format!(
                    "[sensor.{slot_name}]: 'max_mod_index' ({m}) must be in 0.5..=0.98"
                ));
            }
        }
    } else if matches!(transport, barefoc_registers::SensorTransport::SensorlessBemf) {
        if s.bus.is_some() {
            return Err(format!(
                "[sensor.{slot_name}]: '{type_name}' is ADC-based and must not specify 'bus'"
            ));
        }
        if !s.phase_pins.is_empty() && s.phase_pins.len() != 3 {
            return Err(format!(
                "[sensor.{slot_name}]: 'phase_pins' must list exactly 3 pins (PH_A, PH_B, PH_C)"
            ));
        }
    } else if transport.is_pin_only() {
        if s.bus.is_some() {
            return Err(format!(
                "[sensor.{slot_name}]: '{type_name}' is pin-based and must not specify 'bus'"
            ));
        }
        if s.pins.is_empty() {
            return Err(format!(
                "[sensor.{slot_name}]: '{type_name}' requires 'pins'"
            ));
        }
    } else if transport.requires_bus() {
        if let (Some(bus_name), Some(proto)) = (s.bus.as_deref(), bus_protocol) {
            if !transport.matches_bus_protocol(proto) {
                return Err(format!(
                    "[sensor.{slot_name}]: sensor '{type_name}' ({transport:?}) is incompatible with bus '{bus_name}' (protocol '{proto}')"
                ));
            }
        }
    }
    Ok(())
}

/// Validates all `[sensor.<name>]` instances against `[communication.<name>]` buses.
///
/// `sensor.bus` must name a declared `[communication.<name>]` key; if it does not,
/// it is allowed only when it matches a recognized hardware peripheral id for `mcu`.
pub fn validate_sensors(
    sensors: &BTreeMap<String, SensorInstanceConfig>,
    comm: &BTreeMap<String, CommunicationPortConfig>,
    mcu: &str,
) -> Result<(), String> {
    if sensors.is_empty() {
        let has_dynamic_sensor_bus = comm.values().any(|p| {
            let role = p.role.to_ascii_lowercase();
            let proto = p.protocol.to_ascii_lowercase();
            (role == "master" || role == "both")
                && matches!(proto.as_str(), "i2c" | "i3c" | "spi")
        });
        if !has_dynamic_sensor_bus {
            return Err("At least one [sensor.<name>] section is required".to_string());
        }
        return Ok(());
    }

    let mut spi_cs_by_bus: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    let mut i2c_addr_by_bus: BTreeMap<String, BTreeSet<(Option<u8>, Option<u8>)>> = BTreeMap::new();
    let mut sensors_per_bus: BTreeMap<String, usize> = BTreeMap::new();

    for (name, s) in sensors {
        if s.sensor_type.is_none() && s.default.is_none() && s.supported.is_empty() {
            return Err(format!(
                "[sensor.{name}]: must specify 'type' or 'default' (with optional 'supported = [...]')"
            ));
        }

        if !s.supported.is_empty() {
            let def = s.default.as_deref().ok_or_else(|| {
                format!("[sensor.{name}]: 'default' is required when 'supported' is specified")
            })?;
            if !s.supported.iter().any(|x| x.eq_ignore_ascii_case(def)) {
                return Err(format!(
                    "[sensor.{name}]: 'default' ({def}) must be listed in 'supported'"
                ));
            }
            for item in &s.supported {
                if SensorInstanceConfig::sensor_type_id(item).is_none() {
                    return Err(format!(
                        "[sensor.{name}]: unsupported sensor variant '{item}' in 'supported'"
                    ));
                }
            }
        } else if let Some(ty) = &s.sensor_type {
            if SensorInstanceConfig::sensor_type_id(ty).is_none() {
                return Err(format!("[sensor.{name}]: unknown sensor type '{ty}'"));
            }
        } else if let Some(def) = &s.default {
            if SensorInstanceConfig::sensor_type_id(def).is_none() {
                return Err(format!("[sensor.{name}]: unknown default sensor type '{def}'"));
            }
        }

        if let Some(bus_name) = &s.bus {
            *sensors_per_bus.entry(bus_name.clone()).or_insert(0) += 1;
            if let Some(port) = comm.get(bus_name) {
                let role = port.role.to_ascii_lowercase();
                if role != "master" && role != "both" {
                    return Err(format!(
                        "[sensor.{name}]: referenced bus '[communication.{bus_name}]' must have role = \"master\" or \"both\" (found '{role}')"
                    ));
                }
                let proto = port.protocol.to_ascii_lowercase();
                if proto == "spi" {
                    if let Some(cs) = &s.cs_pin {
                        let cs_name = cs.as_pin_name().to_ascii_uppercase();
                        let set = spi_cs_by_bus.entry(bus_name.clone()).or_default();
                        if !set.insert(cs_name.clone()) {
                            return Err(format!(
                                "[sensor.{name}]: duplicate cs_pin '{cs_name}' on shared SPI bus '{bus_name}'"
                            ));
                        }
                    }
                } else if proto == "i2c" || proto == "i3c" {
                    for &cand in &s.addresses {
                        if cand == 0 || cand > 0x7F {
                            return Err(format!(
                                "[sensor.{name}]: invalid 7-bit candidate I2C address 0x{cand:02X}"
                            ));
                        }
                    }
                    if s.address.is_some() || s.addresses.is_empty() {
                        let key = (s.address, s.mux_channel);
                        let set = i2c_addr_by_bus.entry(bus_name.clone()).or_default();
                        if !set.insert(key) {
                            return Err(format!(
                                "[sensor.{name}]: duplicate (address={:?}, mux_channel={:?}) on shared I2C bus '{bus_name}'",
                                s.address, s.mux_channel
                            ));
                        }
                    }
                }
            } else {
                // Not a declared [communication.<name>]; allow only a recognized
                // hardware peripheral identifier for the target MCU (e.g. "SPI2", "I2C1").
                if !crate::peripheral_solver::is_recognized_hardware_peripheral(mcu, bus_name) {
                    return Err(format!(
                        "[sensor.{name}]: unknown bus '{bus_name}': not a declared [communication.<name>] key                          and not a recognized hardware peripheral on MCU '{mcu}'"
                    ));
                }
                // Inline hardware peripheral bus: still validate distinct cs_pin / (address, mux_channel)
                if let Some(cs) = &s.cs_pin {
                    let cs_name = cs.as_pin_name().to_ascii_uppercase();
                    let set = spi_cs_by_bus.entry(bus_name.clone()).or_default();
                    if !set.insert(cs_name.clone()) {
                        return Err(format!(
                            "[sensor.{name}]: duplicate cs_pin '{cs_name}' on bus '{bus_name}'"
                        ));
                    }
                }
                if s.address.is_some() || s.mux_channel.is_some() {
                    let key = (s.address, s.mux_channel);
                    let set = i2c_addr_by_bus.entry(bus_name.clone()).or_default();
                    if !set.insert(key) {
                        return Err(format!(
                            "[sensor.{name}]: duplicate (address={:?}, mux_channel={:?}) on bus '{bus_name}'",
                            s.address, s.mux_channel
                        ));
                    }
                }
            }
        }

        let resolved_proto = s.bus_protocol(comm);
        if let Some(ty) = &s.sensor_type {
            validate_sensor_transport(name, ty, s, resolved_proto)?;
        }
        if let Some(def) = &s.default {
            validate_sensor_transport(name, def, s, resolved_proto)?;
        }
        for item in &s.supported {
            validate_sensor_transport(name, item, s, resolved_proto)?;
        }
    }

    // Ensure every sensor on a shared SPI bus has a distinct cs_pin
    for (bus_name, count) in &sensors_per_bus {
        if *count > 1 {
            let is_spi = comm
                .get(bus_name)
                .map(|p| p.protocol.eq_ignore_ascii_case("spi"))
                .unwrap_or_else(|| bus_name.to_ascii_uppercase().starts_with("SPI"));
            if is_spi {
                let cs_count = spi_cs_by_bus.get(bus_name).map(|s| s.len()).unwrap_or(0);
                if cs_count != *count {
                    return Err(format!(
                        "Shared SPI bus '{bus_name}' has {count} sensors but only {cs_count} distinct cs_pin entries"
                    ));
                }
            }
        }
    }

    Ok(())
}

fn default_aux_role() -> String {
    "aux".to_string()
}

fn default_aux_rate_hz() -> u16 {
    200
}

/// Named `[aux_sensor <name>]` instance configuration for typed auxiliary sensors
/// (accelerometers, 6-axis IMUs, magnetometers) polled outside the FOC ISR.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct AuxSensorInstanceConfig {
    /// Logical sensor class: `"imu6"`, `"accel3"`, or `"mag3"`.
    pub kind: String,
    /// Driver identifier: `"lsm6dsv"`, `"stk8328"`, or `"tmag5273"`.
    pub driver: String,
    /// Declared `[communication.<name>]` key or recognized hardware peripheral (e.g. `i2c1`, `spi2`).
    pub bus: String,
    /// Bus-sharing role: `"aux"` (default, armed-safe) or `"foc"` (requires `allow_shared_foc: true`).
    #[serde(default = "default_aux_role")]
    pub role: String,
    /// Explicit opt-in required when `role` is `"foc"`.
    #[serde(default)]
    pub allow_shared_foc: bool,
    /// 7-bit I2C device address (required for I2C/I3C buses, rejected for SPI).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub address: Option<u8>,
    /// Chip-select GPIO pin (required for SPI buses, rejected for I2C/I3C).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cs_pin: Option<PinSpec>,
    /// Optional interrupt / data-ready / tap GPIO pin.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub int_pin: Option<PinSpec>,
    /// Target polling / output data rate in Hz (must be `> 0`).
    #[serde(default = "default_aux_rate_hz")]
    pub rate_hz: u16,
    /// Optional accelerometer full-scale range in ±g (defaults to `8`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub accel_range_g: Option<u8>,
    /// Optional gyroscope full-scale range in ±dps (defaults to `500`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gyro_range_dps: Option<u16>,
    /// Request hardware tap detection if supported by the driver.
    #[serde(default)]
    pub tap_enable: bool,
}

impl AuxSensorInstanceConfig {
    /// Effective accelerometer range in ±g (defaults to `8`).
    pub fn effective_accel_range_g(&self) -> u8 {
        self.accel_range_g.unwrap_or(8)
    }

    /// Effective gyroscope range in ±dps (defaults to `500`).
    pub fn effective_gyro_range_dps(&self) -> u16 {
        self.gyro_range_dps.unwrap_or(500)
    }

    /// Infer the bus protocol string (`"i2c"` / `"i3c"` / `"spi"`) for this aux sensor's `bus`.
    pub fn bus_protocol<'a>(
        &self,
        comm: &'a BTreeMap<String, CommunicationPortConfig>,
    ) -> Option<&'a str> {
        if let Some(port) = comm.get(&self.bus) {
            Some(port.protocol.as_str())
        } else {
            let upper = self.bus.to_ascii_uppercase();
            if upper.starts_with("I2C") {
                Some("i2c")
            } else if upper.starts_with("I3C") {
                Some("i3c")
            } else if upper.starts_with("SPI") {
                Some("spi")
            } else {
                None
            }
        }
    }
}

/// Validates all `[aux_sensor <name>]` sections against `[communication]`, `[sensor]`, and MCU rules.
pub fn validate_aux_sensors(
    aux_sensors: &BTreeMap<String, AuxSensorInstanceConfig>,
    sensors: &BTreeMap<String, SensorInstanceConfig>,
    comm: &BTreeMap<String, CommunicationPortConfig>,
    mcu: &str,
) -> Result<(), String> {
    if aux_sensors.is_empty() {
        return Ok(());
    }

    let mut i2c_addrs: BTreeSet<(String, u8)> = BTreeSet::new();
    let mut spi_cs_pins: BTreeMap<String, String> = BTreeMap::new();
    let mut claimed_aux_pins: BTreeMap<String, String> = BTreeMap::new();

    // Seed with existing motor-sensor I2C addresses and SPI CS pins for collision checks.
    for (sname, s) in sensors {
        if let Some(bus_name) = &s.bus {
            let bus_key = bus_name.to_ascii_uppercase();
            if let Some(addr) = s.address {
                i2c_addrs.insert((bus_key.clone(), addr));
            }
            if let Some(cs) = &s.cs_pin {
                let pin = cs.as_pin_name().to_ascii_uppercase();
                if !pin.is_empty() {
                    spi_cs_pins.insert(pin, format!("[sensor.{sname}]"));
                }
            }
        }
    }

    for (name, aux) in aux_sensors {
        let kind = aux.kind.trim().to_ascii_lowercase();
        let driver = aux.driver.trim().to_ascii_lowercase();
        let expected_kind = match driver.as_str() {
            "lsm6dsv" => "imu6",
            "stk8328" => "accel3",
            "tmag5273" => "mag3",
            other => {
                return Err(format!(
                    "[aux_sensor.{name}]: unsupported driver '{other}' (expected 'lsm6dsv', 'stk8328', or 'tmag5273')"
                ));
            }
        };
        if kind != expected_kind {
            return Err(format!(
                "[aux_sensor.{name}]: driver '{driver}' requires kind '{expected_kind}' (found '{kind}')"
            ));
        }

        if aux.rate_hz == 0 {
            return Err(format!("[aux_sensor.{name}]: 'rate_hz' must be > 0"));
        }

        let role = aux.role.trim().to_ascii_lowercase();
        match role.as_str() {
            "aux" => {}
            "foc" => {
                if !aux.allow_shared_foc {
                    return Err(format!(
                        "[aux_sensor.{name}]: role 'foc' shares a motor encoder bus and requires 'allow_shared_foc: true'"
                    ));
                }
            }
            other => {
                return Err(format!(
                    "[aux_sensor.{name}]: invalid role '{other}' (expected 'aux' or 'foc')"
                ));
            }
        }

        let bus_name = aux.bus.trim();
        if bus_name.is_empty() {
            return Err(format!("[aux_sensor.{name}]: 'bus' is required"));
        }
        if let Some(port) = comm.get(bus_name) {
            let port_role = port.role.to_ascii_lowercase();
            if port_role != "master" && port_role != "both" {
                return Err(format!(
                    "[aux_sensor.{name}]: referenced bus '[communication.{bus_name}]' must have role 'master' or 'both' (found '{port_role}')"
                ));
            }
        } else if !crate::peripheral_solver::is_recognized_hardware_peripheral(mcu, bus_name) {
            return Err(format!(
                "[aux_sensor.{name}]: unknown bus '{bus_name}': not a declared [communication.<name>] key and not a recognized hardware peripheral on MCU '{mcu}'"
            ));
        }

        let proto = aux
            .bus_protocol(comm)
            .map(|p| p.to_ascii_lowercase())
            .ok_or_else(|| {
                format!(
                    "[aux_sensor.{name}]: cannot determine bus protocol for '{bus_name}' (expected i2c, i3c, or spi)"
                )
            })?;

        let bus_key = bus_name.to_ascii_uppercase();
        match proto.as_str() {
            "i2c" | "i3c" => {
                if aux.cs_pin.is_some() {
                    return Err(format!(
                        "[aux_sensor.{name}]: '{proto}' bus '{bus_name}' must not specify 'cs_pin'"
                    ));
                }
                let addr = aux.address.ok_or_else(|| {
                    format!(
                        "[aux_sensor.{name}]: '{proto}' bus '{bus_name}' requires a 7-bit 'address'"
                    )
                })?;
                if addr == 0 || addr > 0x7F {
                    return Err(format!(
                        "[aux_sensor.{name}]: invalid 7-bit I2C address 0x{addr:02X}"
                    ));
                }
                if !i2c_addrs.insert((bus_key, addr)) {
                    return Err(format!(
                        "[aux_sensor.{name}]: duplicate I2C address 0x{addr:02X} on bus '{bus_name}'"
                    ));
                }
            }
            "spi" => {
                if aux.address.is_some() {
                    return Err(format!(
                        "[aux_sensor.{name}]: 'spi' bus '{bus_name}' must not specify 'address'"
                    ));
                }
                let cs = aux.cs_pin.as_ref().ok_or_else(|| {
                    format!(
                        "[aux_sensor.{name}]: 'spi' bus '{bus_name}' requires 'cs_pin'"
                    )
                })?;
                let cs_name = cs.as_pin_name().trim().to_ascii_uppercase();
                if cs_name.is_empty() {
                    return Err(format!(
                        "[aux_sensor.{name}]: 'cs_pin' must not be empty"
                    ));
                }
                if let Some(prev) = spi_cs_pins.insert(cs_name.clone(), format!("[aux_sensor.{name}]")) {
                    return Err(format!(
                        "Pin conflict: cs_pin '{cs_name}' in [aux_sensor.{name}] is already claimed by {prev}"
                    ));
                }
                if let Some(prev) = claimed_aux_pins.insert(cs_name.clone(), format!("[aux_sensor.{name}].cs_pin")) {
                    return Err(format!(
                        "Pin conflict: GPIO pin '{cs_name}' in [aux_sensor.{name}].cs_pin is already claimed by {prev}"
                    ));
                }
            }
            other => {
                return Err(format!(
                    "[aux_sensor.{name}]: unsupported bus protocol '{other}' on '{bus_name}' (expected i2c, i3c, or spi)"
                ));
            }
        }

        if let Some(int_pin) = &aux.int_pin {
            let pin_name = int_pin.as_pin_name().trim().to_ascii_uppercase();
            if pin_name.is_empty() {
                return Err(format!("[aux_sensor.{name}]: 'int_pin' must not be empty"));
            }
            if let Some(prev) = claimed_aux_pins.insert(pin_name.clone(), format!("[aux_sensor.{name}].int_pin")) {
                return Err(format!(
                    "Pin conflict: GPIO pin '{pin_name}' in [aux_sensor.{name}].int_pin is already claimed by {prev}"
                ));
            }
            if let Some(prev) = spi_cs_pins.get(&pin_name) {
                return Err(format!(
                    "Pin conflict: int_pin '{pin_name}' in [aux_sensor.{name}] is already claimed as cs_pin by {prev}"
                ));
            }
        }
    }

    Ok(())
}

    #[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
    pub struct BundledAssets {
        pub bootloader_bin: Option<String>,
        pub firmware_bin: Option<String>,
    }
}
#[cfg(feature = "foc")]
pub use foc_board_types::*;

#[derive(Debug, Clone, Deserialize)]
pub(super) struct RawBarebootCfgConfig {
    pub board: BoardInfo,
    #[serde(default)]
    pub memory: RawMemoryLayout,
    #[serde(default)]
    pub communication: BTreeMap<String, CommunicationPortConfig>,
    #[serde(default)]
    pub bootloader: RawBootloaderConfig,
}

/// Unified standalone `bareboot.cfg` schema using the exact same `[board]`, `[memory]`,
/// `[communication <name>]`, and `[bootloader]` sections as `barefoc.cfg`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BarebootCfgConfig {
    pub board: BoardInfo,
    #[serde(default)]
    pub memory: RawMemoryLayout,
    #[serde(default)]
    pub communication: BTreeMap<String, CommunicationPortConfig>,
    #[serde(default)]
    pub bootloader: BootloaderConfig,
}
