//! Build-time MCU peripheral auto-assignment solver.
//!
//! Resolves hardware peripheral instances from bare pin names using per-MCU
//! alternate-function (AF) tables, in the same spirit as `timer_solver.rs`
//! (which solves PWM timers). Two solvers live here:
//!
//! * [`resolve_vbus_adc_peripheral`] — `[board] vbus_adc_peripheral` auto-assignment
//!   from `board.mcu` + `board.vbus_adc_pin`.
//! * [`solve_comm_peripheral`] — `[communication <name>] peripheral` auto-assignment
//!   from `(board.mcu, protocol, pins)`, keyed by `(mcu, protocol, pin)`.
//!
//! Both honor explicit `peripheral` / `vbus_adc_peripheral` overrides and produce
//! clear validation errors on unknown or ambiguous pins.
//!
//! ## Per-MCU pin tables
//!
//! * **STM32H503** ADC1 `PA0..PA7`, `PB0`, `PB1`, `PC0..PC5`.
//! * **STM32G431** `PA0..PA3`->ADC1; `PB11`->ADC1/ADC2 (default ADC1);
//!   `PA4..PA7`,`PB0`,`PB1`,`PB2`,`PB12`,`PB14`,`PB15`,`PC0..PC5`->ADC1/ADC2 (default ADC1).
//! * **STM32F4** `PA0..PA7`,`PB0`,`PB1`,`PC0..PC5`->ADC1.
//! * **RP2040 / RP2350** `GP26..GP29` (`PIN_26..PIN_29`)->ADC.
//! * **PY32F072 / PY32F403** `PA0..PA7`,`PB0`,`PB1`->ADC1.
//!
//! Communication AF tables for STM32H503/STM32G431/STM32F4 are generated from
//! `stm32-metapac`; PY32F072/PY32F403 are best-effort datasheet transcriptions;
//! CH32* is best-effort; ESP32* routes any valid GPIO to any instance via its
//! GPIO matrix (always requiring explicit `peripheral` disambiguation).
//!
//! ### RP2040 / RP2350 communication routing (algorithmic, not giant tables)
//!
//! RP parts expose fixed 4-pin GPIO groups. With `n = GPIO number`:
//! * **UART0_TX** `GP0/12/16/28`, **UART0_RX** `GP1/13/17/29`, **UART1_TX** `GP4/8/20/24`, **UART1_RX** `GP5/9/21/25`
//!   (e.g. `GP0`/`GP1` -> `UART0`, `GP4`/`GP5` -> `UART1`; RP2350 aliases `PIN_n` accepted).
//! * **I2C0_SDA** `n%4==0`, **I2C0_SCL** `n%4==1`, **I2C1_SDA** `n%4==2`, **I2C1_SCL** `n%4==3`.
//! * **SPI0_SCLK** `GP2/6/18/22`, **SPI0_MOSI** `GP3/7/19/23`, **SPI0_MISO** `GP0/4/16/20`;
//!   **SPI1_SCLK** `GP10/14/26`, **SPI1_MOSI** `GP11/15/27`, **SPI1_MISO** `GP8/12/24/28`.
//!
//! RP has no CAN/FDCAN. Candidate sets are intersected across all provided pins.

use crate::schema::{parse_nrf_pin, CommunicationPortConfig, PinSpec};
use std::collections::BTreeSet;

// ======================================================================
// Pin normalization
// ======================================================================

/// Normalizes a raw pin token (Klipper `!`/`^`/`~` modifiers, whitespace, case).
pub fn normalize_pin_name(raw: &str) -> String {
    let spec = PinSpec::parse(raw);
    spec.pin.trim().to_ascii_uppercase()
}

fn normalize_mcu(mcu: &str) -> String {
    mcu.trim().to_ascii_lowercase()
}

// ======================================================================
// ADC auto-assignment
// ======================================================================

/// Deterministic ADC candidate order for `pin` on `mcu` (first entry = default).
fn adc_candidates(mcu: &str, pin: &str) -> Vec<&'static str> {
    let m = normalize_mcu(mcu);
    let p = normalize_pin_name(pin);
    if p.is_empty() {
        return Vec::new();
    }

    // --- RP2040 / RP2350: single ADC on GP26..GP29 ---
    if m.starts_with("rp2040") || m.starts_with("rp2350") {
        if let Some(n) = parse_rp_gpio_num(&p) {
            if (26..=29).contains(&n) {
                return vec!["ADC"];
            }
        }
        return Vec::new();
    }

    // --- Nordic nRF52840: single SAADC on AIN-capable pins ---
    if m.starts_with("nrf52840") {
        return match parse_nrf_pin(&p) {
            Some((0, 2)) | Some((0, 3)) | Some((0, 4)) | Some((0, 5)) | Some((0, 28))
            | Some((0, 29)) | Some((0, 30)) | Some((0, 31)) => vec!["SAADC"],
            _ => Vec::new(),
        };
    }

    // --- PY32F072 / PY32F403 ---
    if m.starts_with("py32f072") || m.starts_with("py32f403") {
        return match p.as_str() {
            "PA0" | "PA1" | "PA2" | "PA3" | "PA4" | "PA5" | "PA6" | "PA7" | "PB0" | "PB1" => {
                vec!["ADC1"]
            }
            _ => Vec::new(),
        };
    }

    // --- STM32H503 ---
    if m.starts_with("stm32h503") {
        return match p.as_str() {
            "PA0" | "PA1" | "PA2" | "PA3" | "PA4" | "PA5" | "PA6" | "PA7" | "PB0" | "PB1"
            | "PC0" | "PC1" | "PC2" | "PC3" | "PC4" | "PC5" => vec!["ADC1"],
            _ => Vec::new(),
        };
    }

    // --- STM32G431 ---
    if m.starts_with("stm32g431") {
        return match p.as_str() {
            // ADC1-only
            "PA0" | "PA1" | "PA2" | "PA3" => vec!["ADC1"],
            // shared ADC1/ADC2, deterministic ADC1 default
            "PA4" | "PA5" | "PA6" | "PA7" | "PB0" | "PB1" | "PB2" | "PB11" | "PB12" | "PB14"
            | "PB15" | "PC0" | "PC1" | "PC2" | "PC3" | "PC4" | "PC5" => vec!["ADC1", "ADC2"],
            _ => Vec::new(),
        };
    }

    // --- STM32F4 ---
    if m.starts_with("stm32f4") {
        return match p.as_str() {
            "PA0" | "PA1" | "PA2" | "PA3" | "PA4" | "PA5" | "PA6" | "PA7" | "PB0" | "PB1"
            | "PC0" | "PC1" | "PC2" | "PC3" | "PC4" | "PC5" => vec!["ADC1"],
            _ => Vec::new(),
        };
    }

    Vec::new()
}

/// Resolves the ADC peripheral instance for `[board] vbus_adc_pin` on `mcu`.
///
/// `pin` may be a bare pin name (`"PB1"`), a Klipper-style `PinSpec` string
/// (`"^!PB1"`), a `&PinSpec`, or any `AsRef<str>`. Pin names are normalized to
/// uppercase. Returns `None` when the pin has no ADC capability on the target MCU.
pub fn resolve_vbus_adc_peripheral<S: AsRef<str>>(mcu: &str, pin: S) -> Option<String> {
    adc_candidates(mcu, pin.as_ref()).first().map(|s| s.to_string())
}

// ======================================================================
// Communication peripheral solver
// ======================================================================

/// Canonical communication protocol key used in AF tables.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommProtocol {
    I2c,
    I3c,
    Uart,
    Spi,
    Can,
}

impl CommProtocol {
    /// Table key string (`"i2c"`, `"i3c"`, `"uart"`, `"spi"`, `"can"`).
    pub fn key(self) -> &'static str {
        match self {
            CommProtocol::I2c => "i2c",
            CommProtocol::I3c => "i3c",
            CommProtocol::Uart => "uart",
            CommProtocol::Spi => "spi",
            CommProtocol::Can => "can",
        }
    }
}

fn norm_protocol(p: &str) -> Option<CommProtocol> {
    match p.trim().to_ascii_lowercase().as_str() {
        "i2c" => Some(CommProtocol::I2c),
        "i3c" => Some(CommProtocol::I3c),
        // UART Multibus runs on a hardware USART (split DOWN/UP wiring is a
        // board-level property expressed via down_pin/up_pin, not a
        // different peripheral), so it resolves through the uart rows.
        "uart" | "uart-multibus" => Some(CommProtocol::Uart),
        "spi" => Some(CommProtocol::Spi),
        "can" | "fdcan" => Some(CommProtocol::Can),
        _ => None,
    }
}

/// Pin fields collected for a port, per protocol (see `solve_comm_peripheral`).
fn collect_port_pins(proto: CommProtocol, port: &CommunicationPortConfig) -> Vec<(String, String)> {
    let mut out: Vec<(String, String)> = Vec::new();
    let mut push = |field: &str, pin: &Option<PinSpec>| {
        if let Some(p) = pin {
            let name = p.as_pin_name().trim().to_ascii_uppercase();
            if !name.is_empty() {
                out.push((field.to_string(), name));
            }
        }
    };
    match proto {
        CommProtocol::I2c | CommProtocol::I3c => {
            push("scl_pin", &port.scl_pin);
            push("sda_pin", &port.sda_pin);
        }
        CommProtocol::Uart => {
            push("tx_pin", &port.tx_pin);
            push("rx_pin", &port.rx_pin);
            push("down_pin", &port.down_pin);
            push("up_pin", &port.up_pin);
            push("de_pin", &port.de_pin);
        }
        CommProtocol::Spi => {
            push("sck_pin", &port.sck_pin);
            push("miso_pin", &port.miso_pin);
            push("mosi_pin", &port.mosi_pin);
        }
        CommProtocol::Can => {
            push("tx_pin", &port.tx_pin);
            push("rx_pin", &port.rx_pin);
        }
    }
    out
}

/// Returns peripheral-instance candidates for `(mcu, protocol, pin)`.
pub fn comm_af_candidates(mcu: &str, proto: CommProtocol, pin: &str) -> BTreeSet<String> {
    let m = normalize_mcu(mcu);
    let p = normalize_pin_name(pin);
    let mut out = BTreeSet::new();
    if p.is_empty() {
        return out;
    }
    let key = proto.key();

    // ---- RP2040 / RP2350: algorithmic routing ----
    if m.starts_with("rp2040") || m.starts_with("rp2350") {
        rp_comm_candidates(&p, proto, &mut out);
        return out;
    }

    // ---- Nordic nRF52840: EasyDMA PSEL routing (any GPIO to any instance) ----
    // Deterministic single-instance defaults (TWIM0/UARTE0/SPIM0); boards may
    // override with an explicit `peripheral:`.
    if m.starts_with("nrf52840") {
        if parse_nrf_pin(&p).is_some() {
            match proto {
                CommProtocol::I2c => {
                    out.insert("TWIM0".into());
                }
                CommProtocol::Uart => {
                    out.insert("UARTE0".into());
                }
                CommProtocol::Spi => {
                    out.insert("SPIM0".into());
                }
                CommProtocol::I3c | CommProtocol::Can => {}
            }
        }
        return out;
    }

    // ---- ESP32: GPIO matrix routes any valid GPIO to any instance ----
    if m.starts_with("esp32") {
        if is_esp32_gpio(&p) {
            for inst in esp32_instances(proto) {
                out.insert(inst.to_string());
            }
        }
        return out;
    }

    // ---- PY32F072 / PY32F403: best-effort datasheet table ----
    if m.starts_with("py32f072") || m.starts_with("py32f403") {
        py32_comm_candidates(&p, proto, &mut out);
        return out;
    }

    // ---- CH32*: best-effort table ----
    if m.starts_with("ch32") {
        ch32_comm_candidates(&p, proto, &mut out);
        return out;
    }

    // ---- STM32 (H503 / G431 / F4 + generated table) ----
    let mcu_key = stm32_mcu_key(&m);
    if let Some(mcu_key) = mcu_key {
        for &(tmcu, tproto, tpin, tperiph) in STM32_AF_TABLE.iter() {
            if tmcu == mcu_key && tproto == key && tpin == p {
                out.insert(tperiph.to_string());
            }
        }
    }
    out
}

fn stm32_mcu_key(m: &str) -> Option<&'static str> {
    if m.starts_with("stm32h503") {
        Some("stm32h503")
    } else if m.starts_with("stm32g431") {
        Some("stm32g431")
    } else if m.starts_with("stm32f4") {
        Some("stm32f4")
    } else {
        None
    }
}

/// Solves the hardware peripheral instance for a `[communication.<name>]` port.
///
/// * `usb` / `rtt` -> `Ok(None)`.
/// * explicit `port.peripheral` -> `Ok(Some(uppercase))`.
/// * otherwise intersect per-MCU AF candidates across all provided protocol pins:
///   exactly 1 -> `Ok(Some(inst))`; 0 -> `Err`; >1 -> `Err` listing candidates
///   and instructing the user to set `peripheral: <INST>`.
pub fn solve_comm_peripheral(
    mcu: &str,
    port_name: &str,
    port: &CommunicationPortConfig,
) -> Result<Option<String>, String> {
    let proto_lower = port.protocol.trim().to_ascii_lowercase();

    // Non-pin transports have no hardware peripheral instance.
    if proto_lower == "usb" || proto_lower == "rtt" {
        return Ok(None);
    }

    // Explicit override always wins (uppercase).
    if let Some(explicit) = port.peripheral.as_deref() {
        let t = explicit.trim();
        if !t.is_empty() {
            return Ok(Some(t.to_ascii_uppercase()));
        }
    }

    let proto = norm_protocol(&proto_lower).ok_or_else(|| {
        format!(
            "[communication.{port_name}]: unsupported protocol '{}'",
            port.protocol
        )
    })?;

    let pins = collect_port_pins(proto, port);

    // Build a readable pin summary for diagnostics.
    let pin_summary = if pins.is_empty() {
        "<no pins>".to_string()
    } else {
        pins.iter()
            .map(|(f, p)| format!("{f}={p}"))
            .collect::<Vec<_>>()
            .join(", ")
    };

    if pins.is_empty() {
        return Err(format!(
            "[communication.{port_name}]: protocol '{}' on MCU '{mcu}' has no configured pins \
             and no explicit 'peripheral'; set the bus pins or `peripheral: <INST>`",
            proto_lower
        ));
    }

    // Intersect candidates across every provided pin.
    let mut intersection: Option<BTreeSet<String>> = None;
    for (field, pin) in &pins {
        let cands = comm_af_candidates(mcu, proto, pin);
        if cands.is_empty() {
            return Err(format!(
                "[communication.{port_name}]: pin {field}={pin} has no {} alternate-function match on MCU '{mcu}'; \
                 unknown pin or no such peripheral on this MCU — fix the pin or set `peripheral: <INST>` \
                 (pins: {pin_summary})",
                proto_lower
            ));
        }
        intersection = Some(match intersection {
            None => cands,
            Some(acc) => acc.intersection(&cands).cloned().collect(),
        });
    }

    let common = intersection.unwrap_or_default();
    match common.len() {
        1 => Ok(common.into_iter().next()),
        0 => Err(format!(
            "[communication.{port_name}]: no common {} peripheral across pins on MCU '{mcu}' ({pin_summary}); \
             check pin wiring or set `peripheral: <INST>` to disambiguate",
            proto_lower
        )),
        _ => {
            let cands: Vec<String> = common.into_iter().collect();
            Err(format!(
                "[communication.{port_name}]: ambiguous {} peripheral on MCU '{mcu}' ({pin_summary}); \
                 multiple candidates {:?} — set `peripheral: <INST>` to disambiguate",
                proto_lower, cands
            ))
        }
    }
}

// ======================================================================
// RP2040 / RP2350 algorithmic routing
// ======================================================================

fn parse_rp_gpio_num(pin: &str) -> Option<usize> {
    let s = pin.trim().to_ascii_uppercase();
    let s = s.strip_prefix("PIN_").unwrap_or(&s);
    let s = s.strip_prefix("GP").unwrap_or(s);
    s.parse::<usize>().ok()
}

fn rp_comm_candidates(pin: &str, proto: CommProtocol, out: &mut BTreeSet<String>) {
    let Some(n) = parse_rp_gpio_num(pin) else { return };
    match proto {
        // RP2040 datasheet GPIO function table (RP2350 is a superset).
        CommProtocol::Uart => {
            if [0, 12, 16, 28].contains(&n) { out.insert("UART0".into()); }   // UART0_TX
            if [1, 13, 17, 29].contains(&n) { out.insert("UART0".into()); }   // UART0_RX
            if [4, 8, 20, 24].contains(&n) { out.insert("UART1".into()); }    // UART1_TX
            if [5, 9, 21, 25].contains(&n) { out.insert("UART1".into()); }    // UART1_RX
        }
        CommProtocol::I2c => {
            if n % 4 == 0 { out.insert("I2C0".into()); }   // I2C0_SDA
            if n % 4 == 1 { out.insert("I2C0".into()); }   // I2C0_SCL
            if n % 4 == 2 { out.insert("I2C1".into()); }   // I2C1_SDA
            if n % 4 == 3 { out.insert("I2C1".into()); }   // I2C1_SCL
        }
        CommProtocol::Spi => {
            // SPI0
            if [2, 6, 18, 22].contains(&n) { out.insert("SPI0".into()); }     // SPI0_SCLK
            if [3, 7, 19, 23].contains(&n) { out.insert("SPI0".into()); }     // SPI0_MOSI(TX)
            if [0, 4, 16, 20].contains(&n) { out.insert("SPI0".into()); }     // SPI0_MISO(RX)
            // SPI1
            if [10, 14, 26].contains(&n) { out.insert("SPI1".into()); }       // SPI1_SCLK
            if [11, 15, 27].contains(&n) { out.insert("SPI1".into()); }       // SPI1_MOSI(TX)
            if [8, 12, 24, 28].contains(&n) { out.insert("SPI1".into()); }    // SPI1_MISO(RX)
        }
        // RP2040/RP2350 have no CAN/FDCAN; no I3C on RP2040.
        CommProtocol::I3c | CommProtocol::Can => {}
    }
}

// ======================================================================
// ESP32 GPIO-matrix procedural routing
// ======================================================================

fn is_esp32_gpio(pin: &str) -> bool {
    let s = pin.to_ascii_uppercase();
    let digits = s
        .strip_prefix("GPIO")
        .or_else(|| s.strip_prefix("IO"))
        .or_else(|| s.strip_prefix("GP"))
        .or_else(|| s.strip_prefix("PIN_"))
        .unwrap_or(&s);
    !digits.is_empty() && digits.chars().all(|c| c.is_ascii_digit())
}

fn esp32_instances(proto: CommProtocol) -> &'static [&'static str] {
    match proto {
        CommProtocol::Uart => &["UART0", "UART1", "UART2"],
        CommProtocol::I2c => &["I2C0", "I2C1"],
        CommProtocol::Spi => &["SPI2", "SPI3"],
        CommProtocol::I3c => &[],
        CommProtocol::Can => &["TWAI"],
    }
}

// ======================================================================
// PY32F072 / PY32F403 best-effort tables
// ======================================================================

fn py32_comm_candidates(pin: &str, proto: CommProtocol, out: &mut BTreeSet<String>) {
    match proto {
        CommProtocol::Uart => match pin {
            "PA9" | "PB6" => { out.insert("USART1".into()); }
            "PA10" | "PB7" => { out.insert("USART1".into()); }
            "PA2" => { out.insert("USART2".into()); }
            "PA3" => { out.insert("USART2".into()); }
            "PB10" => { out.insert("USART3".into()); }
            "PB11" => { out.insert("USART3".into()); }
            "PA0" => { out.insert("USART4".into()); }
            "PA1" => { out.insert("USART4".into()); }
            _ => {}
        },
        CommProtocol::I2c => match pin {
            "PB6" | "PB8" | "PA9" | "PA10" => { out.insert("I2C1".into()); }
            "PB7" | "PB9" => { out.insert("I2C1".into()); }
            "PB10" => { out.insert("I2C2".into()); }
            "PB11" => { out.insert("I2C2".into()); }
            _ => {}
        },
        CommProtocol::Spi => match pin {
            "PA5" | "PB3" => { out.insert("SPI1".into()); }
            "PA6" | "PB4" => { out.insert("SPI1".into()); }
            "PA7" | "PB5" => { out.insert("SPI1".into()); }
            "PB13" | "PB10" => { out.insert("SPI2".into()); }
            "PB14" => { out.insert("SPI2".into()); }
            "PB15" => { out.insert("SPI2".into()); }
            _ => {}
        },
        CommProtocol::I3c | CommProtocol::Can => {}
    }
}

// ======================================================================
// CH32* best-effort table
// ======================================================================

fn ch32_comm_candidates(pin: &str, proto: CommProtocol, out: &mut BTreeSet<String>) {
    match proto {
        CommProtocol::Uart => match pin {
            "PA9" | "PA10" | "PB6" | "PB7" | "PD5" | "PD6" => { out.insert("USART1".into()); }
            "PA2" | "PA3" | "PD3" => { out.insert("USART2".into()); }
            "PB10" | "PB11" => { out.insert("USART3".into()); }
            _ => {}
        },
        CommProtocol::I2c => match pin {
            "PB6" | "PB7" | "PB8" | "PB9" | "PC1" | "PC2" | "PD0" | "PD1" => { out.insert("I2C1".into()); }
            "PB10" | "PB11" => { out.insert("I2C2".into()); }
            _ => {}
        },
        CommProtocol::Spi => match pin {
            "PA5" | "PA6" | "PA7" | "PB3" | "PB4" | "PB5" => { out.insert("SPI1".into()); }
            "PB13" | "PB14" | "PB15" | "PB10" => { out.insert("SPI2".into()); }
            _ => {}
        },
        CommProtocol::I3c | CommProtocol::Can => {}
    }
}

// ======================================================================
// Recognized hardware peripheral identifiers (for strict sensor.bus validation)
// ======================================================================

/// Returns recognized hardware peripheral ids for `mcu` (uppercase).
pub fn recognized_hardware_peripherals(mcu: &str) -> BTreeSet<String> {
    let m = normalize_mcu(mcu);
    let mut out = BTreeSet::new();
    let mut add_range = |prefix: &str, lo: u32, hi: u32| {
        for n in lo..=hi {
            out.insert(format!("{prefix}{n}"));
        }
    };

    if m.starts_with("rp2040") || m.starts_with("rp2350") {
        add_range("SPI", 0, 1);
        add_range("I2C", 0, 1);
        add_range("UART", 0, 1);
        return out;
    }
    if m.starts_with("esp32") {
        add_range("SPI", 1, 4);
        add_range("I2C", 0, 1);
        add_range("UART", 0, 2);
        return out;
    }
    if m.starts_with("py32") {
        add_range("SPI", 1, 2);
        add_range("I2C", 1, 2);
        add_range("USART", 1, 4);
        return out;
    }
    if m.starts_with("ch32") {
        add_range("SPI", 1, 2);
        add_range("I2C", 1, 2);
        add_range("USART", 1, 4);
        return out;
    }
    if m.starts_with("nrf52840") {
        add_range("TWIM", 0, 1);
        add_range("TWIS", 0, 1);
        add_range("UARTE", 0, 3);
        add_range("SPIM", 0, 3);
        add_range("SPIS", 0, 3);
        add_range("PWM", 0, 3);
        out.insert("SAADC".to_string());
        return out;
    }

    // STM32 families.
    let (spi, i2c, i3c, can_prefix, can_count, uart_count) = if m.starts_with("stm32h503") {
        (3, 2, 2, "FDCAN", 1, 3)
    } else if m.starts_with("stm32g431") {
        (4, 4, 0, "FDCAN", 1, 4)
    } else if m.starts_with("stm32f4") {
        (6, 3, 0, "CAN", 2, 6)
    } else {
        // Generic STM32 fallback.
        (4, 4, 0, "FDCAN", 1, 4)
    };
    add_range("SPI", 1, spi);
    add_range("I2C", 1, i2c);
    if i3c > 0 {
        add_range("I3C", 1, i3c);
    }
    add_range(can_prefix, 1, can_count);
    add_range("USART", 1, uart_count);
    add_range("UART", 1, uart_count);
    out
}

/// True if `name` is a recognized hardware peripheral identifier for `mcu`.
pub fn is_recognized_hardware_peripheral(mcu: &str, name: &str) -> bool {
    let name = name.trim().to_ascii_uppercase();
    if name.is_empty() {
        return false;
    }
    recognized_hardware_peripherals(mcu).contains(&name)
}

// ======================================================================
// Per-MCU STM32 communication AF table (generated from stm32-metapac)
// ======================================================================

const STM32_AF_TABLE: &[(&str, &str, &str, &str)] = &[
    // ---- stm32h503 ----
    ("stm32h503", "can", "PA11", "FDCAN1"),
    ("stm32h503", "can", "PA12", "FDCAN1"),
    ("stm32h503", "can", "PA8", "FDCAN1"),
    ("stm32h503", "can", "PB15", "FDCAN1"),
    ("stm32h503", "can", "PB3", "FDCAN1"),
    ("stm32h503", "can", "PB4", "FDCAN1"),
    ("stm32h503", "can", "PB5", "FDCAN1"),
    ("stm32h503", "can", "PB6", "FDCAN1"),
    ("stm32h503", "can", "PB7", "FDCAN1"),
    ("stm32h503", "can", "PB8", "FDCAN1"),
    ("stm32h503", "i2c", "PB3", "I2C2"),
    ("stm32h503", "i2c", "PB4", "I2C2"),
    ("stm32h503", "i2c", "PB5", "I2C1"),
    ("stm32h503", "i2c", "PB5", "I2C2"),
    ("stm32h503", "i2c", "PB6", "I2C1"),
    ("stm32h503", "i2c", "PB7", "I2C1"),
    ("stm32h503", "i2c", "PB8", "I2C1"),
    ("stm32h503", "i2c", "PB8", "I2C2"),
    ("stm32h503", "i3c", "PB3", "I3C2"),
    ("stm32h503", "i3c", "PB4", "I3C2"),
    ("stm32h503", "i3c", "PB5", "I3C1"),
    ("stm32h503", "i3c", "PB5", "I3C2"),
    ("stm32h503", "i3c", "PB6", "I3C1"),
    ("stm32h503", "i3c", "PB7", "I3C1"),
    ("stm32h503", "i3c", "PB8", "I3C1"),
    ("stm32h503", "i3c", "PB8", "I3C2"),
    ("stm32h503", "spi", "PA0", "SPI1"),
    ("stm32h503", "spi", "PA1", "SPI3"),
    ("stm32h503", "spi", "PA12", "SPI2"),
    ("stm32h503", "spi", "PA15", "SPI2"),
    ("stm32h503", "spi", "PA15", "SPI3"),
    ("stm32h503", "spi", "PA2", "SPI1"),
    ("stm32h503", "spi", "PA2", "SPI3"),
    ("stm32h503", "spi", "PA3", "SPI1"),
    ("stm32h503", "spi", "PA3", "SPI3"),
    ("stm32h503", "spi", "PA4", "SPI1"),
    ("stm32h503", "spi", "PA4", "SPI3"),
    ("stm32h503", "spi", "PA5", "SPI1"),
    ("stm32h503", "spi", "PA5", "SPI2"),
    ("stm32h503", "spi", "PA5", "SPI3"),
    ("stm32h503", "spi", "PA6", "SPI1"),
    ("stm32h503", "spi", "PA7", "SPI1"),
    ("stm32h503", "spi", "PA7", "SPI2"),
    ("stm32h503", "spi", "PA8", "SPI1"),
    ("stm32h503", "spi", "PA8", "SPI2"),
    ("stm32h503", "spi", "PA9", "SPI1"),
    ("stm32h503", "spi", "PA9", "SPI2"),
    ("stm32h503", "spi", "PA9", "SPI3"),
    ("stm32h503", "spi", "PB1", "SPI2"),
    ("stm32h503", "spi", "PB15", "SPI2"),
    ("stm32h503", "spi", "PB15", "SPI3"),
    ("stm32h503", "spi", "PB3", "SPI1"),
    ("stm32h503", "spi", "PB3", "SPI3"),
    ("stm32h503", "spi", "PB4", "SPI1"),
    ("stm32h503", "spi", "PB4", "SPI3"),
    ("stm32h503", "spi", "PB5", "SPI1"),
    ("stm32h503", "spi", "PB5", "SPI2"),
    ("stm32h503", "spi", "PB5", "SPI3"),
    ("stm32h503", "spi", "PB7", "SPI3"),
    ("stm32h503", "uart", "PA1", "USART1"),
    ("stm32h503", "uart", "PA11", "USART1"),
    ("stm32h503", "uart", "PA11", "USART2"),
    ("stm32h503", "uart", "PA12", "USART1"),
    ("stm32h503", "uart", "PA12", "USART2"),
    ("stm32h503", "uart", "PA12", "USART3"),
    ("stm32h503", "uart", "PA13", "USART1"),
    ("stm32h503", "uart", "PA13", "USART2"),
    ("stm32h503", "uart", "PA14", "USART1"),
    ("stm32h503", "uart", "PA14", "USART2"),
    ("stm32h503", "uart", "PA15", "USART2"),
    ("stm32h503", "uart", "PA15", "USART3"),
    ("stm32h503", "uart", "PA2", "USART1"),
    ("stm32h503", "uart", "PA2", "USART2"),
    ("stm32h503", "uart", "PA3", "USART2"),
    ("stm32h503", "uart", "PA3", "USART3"),
    ("stm32h503", "uart", "PA4", "USART3"),
    ("stm32h503", "uart", "PA5", "USART2"),
    ("stm32h503", "uart", "PA5", "USART3"),
    ("stm32h503", "uart", "PA8", "USART2"),
    ("stm32h503", "uart", "PA8", "USART3"),
    ("stm32h503", "uart", "PA9", "USART1"),
    ("stm32h503", "uart", "PB0", "USART2"),
    ("stm32h503", "uart", "PB1", "USART2"),
    ("stm32h503", "uart", "PB15", "USART1"),
    ("stm32h503", "uart", "PB15", "USART2"),
    ("stm32h503", "uart", "PB3", "USART3"),
    ("stm32h503", "uart", "PB4", "USART2"),
    ("stm32h503", "uart", "PB5", "USART2"),
    ("stm32h503", "uart", "PB6", "USART1"),
    ("stm32h503", "uart", "PB7", "USART1"),
    ("stm32h503", "uart", "PB7", "USART3"),
    ("stm32h503", "uart", "PB8", "USART3"),
    // ---- stm32g431 ----
    ("stm32g431", "can", "PA11", "FDCAN1"),
    ("stm32g431", "can", "PA12", "FDCAN1"),
    ("stm32g431", "can", "PB8", "FDCAN1"),
    ("stm32g431", "can", "PB9", "FDCAN1"),
    ("stm32g431", "i2c", "PA13", "I2C1"),
    ("stm32g431", "i2c", "PA14", "I2C1"),
    ("stm32g431", "i2c", "PA15", "I2C1"),
    ("stm32g431", "i2c", "PA8", "I2C2"),
    ("stm32g431", "i2c", "PA8", "I2C3"),
    ("stm32g431", "i2c", "PA9", "I2C2"),
    ("stm32g431", "i2c", "PB5", "I2C3"),
    ("stm32g431", "i2c", "PB7", "I2C1"),
    ("stm32g431", "i2c", "PB8", "I2C1"),
    ("stm32g431", "i2c", "PB9", "I2C1"),
    ("stm32g431", "i2c", "PC11", "I2C3"),
    ("stm32g431", "i2c", "PC4", "I2C2"),
    ("stm32g431", "i2c", "PF0", "I2C2"),
    ("stm32g431", "spi", "PA10", "SPI2"),
    ("stm32g431", "spi", "PA11", "SPI2"),
    ("stm32g431", "spi", "PA5", "SPI1"),
    ("stm32g431", "spi", "PA6", "SPI1"),
    ("stm32g431", "spi", "PA7", "SPI1"),
    ("stm32g431", "spi", "PB13", "SPI2"),
    ("stm32g431", "spi", "PB14", "SPI2"),
    ("stm32g431", "spi", "PB15", "SPI2"),
    ("stm32g431", "spi", "PB3", "SPI1"),
    ("stm32g431", "spi", "PB3", "SPI3"),
    ("stm32g431", "spi", "PB4", "SPI1"),
    ("stm32g431", "spi", "PB4", "SPI3"),
    ("stm32g431", "spi", "PB5", "SPI1"),
    ("stm32g431", "spi", "PB5", "SPI3"),
    ("stm32g431", "spi", "PC10", "SPI3"),
    ("stm32g431", "spi", "PC11", "SPI3"),
    ("stm32g431", "spi", "PF1", "SPI2"),
    ("stm32g431", "uart", "PA10", "USART1"),
    ("stm32g431", "uart", "PA14", "USART2"),
    ("stm32g431", "uart", "PA15", "USART2"),
    ("stm32g431", "uart", "PA2", "USART2"),
    ("stm32g431", "uart", "PA3", "USART2"),
    ("stm32g431", "uart", "PA9", "USART1"),
    ("stm32g431", "uart", "PB10", "USART3"),
    ("stm32g431", "uart", "PB11", "USART3"),
    ("stm32g431", "uart", "PB3", "USART2"),
    ("stm32g431", "uart", "PB4", "USART2"),
    ("stm32g431", "uart", "PB6", "USART1"),
    ("stm32g431", "uart", "PB7", "USART1"),
    ("stm32g431", "uart", "PB8", "USART3"),
    ("stm32g431", "uart", "PB9", "USART3"),
    ("stm32g431", "uart", "PC10", "UART4"),
    ("stm32g431", "uart", "PC10", "USART3"),
    ("stm32g431", "uart", "PC11", "UART4"),
    ("stm32g431", "uart", "PC11", "USART3"),
    ("stm32g431", "uart", "PC4", "USART1"),
    // ---- stm32f4 ----
    ("stm32f4", "can", "PA11", "CAN1"),
    ("stm32f4", "can", "PA12", "CAN1"),
    ("stm32f4", "can", "PB12", "CAN2"),
    ("stm32f4", "can", "PB13", "CAN2"),
    ("stm32f4", "can", "PB5", "CAN2"),
    ("stm32f4", "can", "PB6", "CAN2"),
    ("stm32f4", "can", "PB8", "CAN1"),
    ("stm32f4", "can", "PB9", "CAN1"),
    ("stm32f4", "i2c", "PA8", "I2C3"),
    ("stm32f4", "i2c", "PB10", "I2C2"),
    ("stm32f4", "i2c", "PB11", "I2C2"),
    ("stm32f4", "i2c", "PB6", "I2C1"),
    ("stm32f4", "i2c", "PB7", "I2C1"),
    ("stm32f4", "i2c", "PB8", "I2C1"),
    ("stm32f4", "i2c", "PB9", "I2C1"),
    ("stm32f4", "i2c", "PC9", "I2C3"),
    ("stm32f4", "spi", "PA5", "SPI1"),
    ("stm32f4", "spi", "PA6", "SPI1"),
    ("stm32f4", "spi", "PA7", "SPI1"),
    ("stm32f4", "spi", "PB10", "SPI2"),
    ("stm32f4", "spi", "PB13", "SPI2"),
    ("stm32f4", "spi", "PB14", "SPI2"),
    ("stm32f4", "spi", "PB15", "SPI2"),
    ("stm32f4", "spi", "PB3", "SPI1"),
    ("stm32f4", "spi", "PB3", "SPI3"),
    ("stm32f4", "spi", "PB4", "SPI1"),
    ("stm32f4", "spi", "PB4", "SPI3"),
    ("stm32f4", "spi", "PB5", "SPI1"),
    ("stm32f4", "spi", "PB5", "SPI3"),
    ("stm32f4", "spi", "PC10", "SPI3"),
    ("stm32f4", "spi", "PC11", "SPI3"),
    ("stm32f4", "spi", "PC12", "SPI3"),
    ("stm32f4", "spi", "PC2", "SPI2"),
    ("stm32f4", "spi", "PC3", "SPI2"),
    ("stm32f4", "uart", "PA0", "UART4"),
    ("stm32f4", "uart", "PA1", "UART4"),
    ("stm32f4", "uart", "PA10", "USART1"),
    ("stm32f4", "uart", "PA2", "USART2"),
    ("stm32f4", "uart", "PA3", "USART2"),
    ("stm32f4", "uart", "PA9", "USART1"),
    ("stm32f4", "uart", "PB10", "USART3"),
    ("stm32f4", "uart", "PB11", "USART3"),
    ("stm32f4", "uart", "PB6", "USART1"),
    ("stm32f4", "uart", "PB7", "USART1"),
    ("stm32f4", "uart", "PC10", "UART4"),
    ("stm32f4", "uart", "PC10", "USART3"),
    ("stm32f4", "uart", "PC11", "UART4"),
    ("stm32f4", "uart", "PC11", "USART3"),
    ("stm32f4", "uart", "PC12", "UART5"),
    ("stm32f4", "uart", "PC6", "USART6"),
    ("stm32f4", "uart", "PC7", "USART6"),
    ("stm32f4", "uart", "PD2", "UART5"),
];
