use serde::{Deserialize, Deserializer, Serialize, Serializer};
use std::fmt;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PinPull {
    #[default]
    None,
    Up,
    Down,
}

/// Klipper-style pin specification supporting `!` (active-low / inverted), `^` (pull-up),
/// and `~` (pull-down) prefixes in any order before the pin name (e.g. `"^!PB12"`).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct PinSpec {
    pub pin: String,
    pub inverted: bool,
    pub pull: PinPull,
}

impl PinSpec {
    /// Parses a Klipper-style pin specification string (e.g. `"^!PB12"`, `"!PA9"`, `"PB5"`).
    pub fn parse(raw: &str) -> Self {
        let mut rest = raw.trim();
        let mut inverted = false;
        let mut pull = PinPull::None;
        while let Some(b) = rest.as_bytes().first().copied() {
            match b {
                b'!' => inverted = true,
                b'^' => pull = PinPull::Up,
                b'~' => pull = PinPull::Down,
                _ => break,
            }
            rest = &rest[1..];
        }
        Self {
            pin: rest.trim().to_string(),
            inverted,
            pull,
        }
    }

    /// Returns the bare pin identifier without modifier prefixes (e.g. `"PB12"`).
    pub fn as_pin_name(&self) -> &str {
        &self.pin
    }

    /// Formats the pin specification in canonical Klipper syntax (`^` / `~`, then `!`, then pin).
    pub fn to_klipper_string(&self) -> String {
        let mut s = String::new();
        match self.pull {
            PinPull::Up => s.push('^'),
            PinPull::Down => s.push('~'),
            PinPull::None => {}
        }
        if self.inverted {
            s.push('!');
        }
        s.push_str(&self.pin);
        s
    }
}

/// Parse a Nordic nRF52 pin identifier (`P0.00`..`P0.31`, `P1.00`..`P1.15`).
///
/// Accepts `.` or `_` separators and any ASCII case (`P0.13`, `p1_02`).
/// Returns `(port, pin)` with `port` 0 or 1. Rejects `P0.32+`, `P1.16+`,
/// `P2.xx`, missing separators, and non-numeric pin fields.
pub fn parse_nrf_pin(raw: &str) -> Option<(u8, u8)> {
    let rest = raw.trim();
    let bytes = rest.as_bytes();
    if bytes.len() < 4 || !(bytes[0] == b'P' || bytes[0] == b'p') {
        return None;
    }
    let port = match bytes[1] {
        b'0' => 0u8,
        b'1' => 1u8,
        _ => return None,
    };
    if bytes[2] != b'.' && bytes[2] != b'_' {
        return None;
    }
    let num = &rest[3..];
    if num.is_empty() || !num.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let pin: u8 = num.parse().ok()?;
    let max = if port == 0 { 31 } else { 15 };
    if pin > max {
        return None;
    }
    Some((port, pin))
}

/// True iff `pin` is a valid nRF52840 pin identifier (see [`parse_nrf_pin`]).
pub fn is_valid_nrf_pin(pin: &str) -> bool {
    parse_nrf_pin(pin).is_some()
}

impl fmt::Display for PinSpec {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.to_klipper_string())
    }
}

impl AsRef<str> for PinSpec {
    fn as_ref(&self) -> &str {
        &self.pin
    }
}

impl From<&str> for PinSpec {
    fn from(s: &str) -> Self {
        Self::parse(s)
    }
}

impl Serialize for PinSpec {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&self.to_klipper_string())
    }
}

impl<'de> Deserialize<'de> for PinSpec {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let s = String::deserialize(deserializer)?;
        Ok(Self::parse(&s))
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SafePinSource {
    Derived(&'static str),
    Explicit,
}

impl SafePinSource {
    pub fn label(&self) -> &'static str {
        match self {
            Self::Derived(src) => src,
            Self::Explicit => "board.initial_pins",
        }
    }
}

/// A resolved safe startup pin with its boot polarity/pull and origin.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ResolvedSafePin {
    pub spec: PinSpec,
    pub source: SafePinSource,
}
