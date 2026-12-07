//! Host-side runtime INI profile schema (`*.cfg`), parser, serializer, and
//! board-compatibility guard.
//!
//! Runtime profiles store deployment-specific settings (`[identity]`,
//! `[defaults]`, `[sensor s0..s3]`, `[kinematics j0..j3]`, `[calibration]`)
//! using the exact same `[section]\nkey: value` INI syntax as `barefoc.cfg`.

use std::fmt;

use serde::{Deserialize, Serialize};

use super::cfg_parser::parse_klipper_cfg_to_json;

/// Mandatory `[identity]` header in a runtime INI profile.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct RuntimeIdentityCfg {
    pub board_name: String,
    pub model_number: u16,
    pub fw_version: u8,
    pub node_id: u8,
}

impl Default for RuntimeIdentityCfg {
    fn default() -> Self {
        Self {
            board_name: String::new(),
            model_number: 0,
            fw_version: 1,
            node_id: 64,
        }
    }
}

/// Runtime control defaults (`[defaults]`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct RuntimeDefaultsCfg {
    pub pole_pairs: u16,
    pub voltage_limit: f32,
    pub current_limit: f32,
    pub velocity_limit: f32,
    pub pid_velocity_p: f32,
    pub pid_velocity_i: f32,
    pub pid_velocity_d: f32,
    pub pid_angle_p: f32,
    pub pid_angle_i: f32,
    pub pid_angle_d: f32,
    pub lpf_velocity_tf: f32,
    pub lpf_angle_tf: f32,
    pub pwm_frequency_hz: u32,
    pub bus_freq_hz: u32,
}

impl Default for RuntimeDefaultsCfg {
    fn default() -> Self {
        Self {
            pole_pairs: 7,
            voltage_limit: 5.0,
            current_limit: 1.5,
            velocity_limit: 25.0,
            pid_velocity_p: 0.5,
            pid_velocity_i: 10.0,
            pid_velocity_d: 0.0,
            pid_angle_p: 20.0,
            pid_angle_i: 0.0,
            pid_angle_d: 0.1,
            lpf_velocity_tf: 0.02,
            lpf_angle_tf: 0.0,
            pwm_frequency_hz: 24_000,
            bus_freq_hz: 1_000_000,
        }
    }
}

/// Per-slot sensor configuration (`[sensor s0..s3]`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct RuntimeSensorSlotCfg {
    /// Sensor driver type (`none`, `tmag5273`, `mt6701`, `as5048a`, `as5047p`, `as5600`, `generic_ssi`).
    pub sensor_type: String,
    /// 7-bit I2C address or SPI CS index.
    pub addr_or_cs: u8,
    pub range: u8,
    pub averaging: u8,
    pub crc_enable: bool,
    pub tempco: u8,
    pub read_mode: u8,
    pub gain_channel: u8,
    pub gain: u8,
    pub offset_1: i8,
    pub offset_2: i8,
}

impl Default for RuntimeSensorSlotCfg {
    fn default() -> Self {
        Self {
            sensor_type: "none".to_string(),
            addr_or_cs: 0,
            range: 1,
            averaging: 0,
            crc_enable: false,
            tempco: 0,
            read_mode: 0,
            gain_channel: 0,
            gain: 0,
            offset_1: 0,
            offset_2: 0,
        }
    }
}

/// Per-joint runtime kinematics configuration (`[kinematics j0..j3]`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct RuntimeKinematicsSlotCfg {
    pub joint_type: String,
    pub addr: u8,
    pub name: String,
    pub motor: u8,
    pub sensor: u8,
    pub gear_ratio: f32,
    pub soft_limit_min_rad: f32,
    pub soft_limit_max_rad: f32,
    pub homing_mode: u8,
    pub boundary_center: [f32; 2],
    pub boundary_r_max: [f32; 16],
    pub boundary_margin: f32,
    /// Per-joint outer-controller selector (`pid` | `adrc`), persisted to
    /// the control-table `OuterController{i}Mode` register on apply.
    pub outer_controller: String,
    /// ADRC controller bandwidth `ωc` (rad/s), persisted to `AdrcOmegaC{i}`.
    pub adrc_omega_c: f32,
    /// ADRC observer bandwidth `ωo` (rad/s), persisted to `AdrcOmegaO{i}`.
    pub adrc_omega_o: f32,
    /// ADRC nominal control gain `b0`, persisted to `AdrcB0{i}`.
    pub adrc_b0: f32,
    /// ADRC symmetric output limit (`0` = unlimited), persisted to
    /// `AdrcLimit{i}`.
    pub adrc_limit: f32,
}

impl Default for RuntimeKinematicsSlotCfg {
    fn default() -> Self {
        Self {
            joint_type: "1dof".to_string(),
            addr: 0,
            name: String::new(),
            motor: 0,
            sensor: 0,
            gear_ratio: 1.0,
            soft_limit_min_rad: -std::f32::consts::PI,
            soft_limit_max_rad: std::f32::consts::PI,
            homing_mode: 0,
            boundary_center: [0.0, 0.0],
            boundary_r_max: [0.0; 16],
            boundary_margin: 0.02,
            outer_controller: "pid".to_string(),
            adrc_omega_c: barefoc_registers::DEFAULT_ADRC_OMEGA_C,
            adrc_omega_o: barefoc_registers::DEFAULT_ADRC_OMEGA_O,
            adrc_b0: barefoc_registers::DEFAULT_ADRC_B0,
            adrc_limit: barefoc_registers::DEFAULT_ADRC_LIMIT,
        }
    }
}

/// Runtime calibration data (`[calibration]`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct RuntimeCalibrationCfg {
    pub valid: bool,
    pub calibration_voltage: f32,
    pub homing_offset: f32,
    pub coupling_mask: u8,
    pub zero_electric_angle: [f32; 4],
    pub sensor_direction: [u8; 4],
}

impl Default for RuntimeCalibrationCfg {
    fn default() -> Self {
        Self {
            valid: false,
            calibration_voltage: 1.5,
            homing_offset: 0.0,
            coupling_mask: 0,
            zero_electric_angle: [0.0; 4],
            sensor_direction: [0; 4],
        }
    }
}

/// Per-slot runtime motor configuration (`[motor m0..m3]`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct RuntimeMotorSlotCfg {
    /// Runtime motor type (`none`, `bldc`, `dc`, `stepper`), persisted to
    /// the control-table `Motor{i}Type` register on apply.
    pub motor_type: String,
}

impl Default for RuntimeMotorSlotCfg {
    fn default() -> Self {
        Self {
            motor_type: "none".to_string(),
        }
    }
}

/// Complete host-side runtime INI profile (`{board_name}-{profile_name}.cfg`).
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct RuntimeProfileCfg {
    pub identity: RuntimeIdentityCfg,
    pub defaults: RuntimeDefaultsCfg,
    pub sensors: [RuntimeSensorSlotCfg; 4],
    pub kinematics: [RuntimeKinematicsSlotCfg; 4],
    pub calibration: RuntimeCalibrationCfg,
    pub motors: [RuntimeMotorSlotCfg; 4],
}

/// Error returned when a runtime INI profile does not match the target board.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BoardCompatibilityError {
    MissingBoardName,
    BoardMismatch {
        profile_board: String,
        target_board: String,
        profile_model: u16,
        target_model: u16,
    },
}

impl fmt::Display for BoardCompatibilityError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MissingBoardName => {
                write!(f, "Runtime profile [identity] is missing board_name")
            }
            Self::BoardMismatch {
                profile_board,
                target_board,
                profile_model,
                target_model,
            } => write!(
                f,
                "Board mismatch: profile is for '{profile_board}' (model 0x{profile_model:04X}), \
                 but connected target is '{target_board}' (model 0x{target_model:04X})"
            ),
        }
    }
}

impl std::error::Error for BoardCompatibilityError {}

/// Build the canonical runtime INI profile filename `{board_name}-{profile_name}.cfg`.
pub fn runtime_profile_filename(board_name: &str, profile_name: &str) -> String {
    let sanitize = |s: &str| -> String {
        s.trim()
            .to_ascii_lowercase()
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                    c
                } else {
                    '-'
                }
            })
            .collect()
    };
    let b = sanitize(board_name);
    let p = sanitize(profile_name);
    let b = if b.is_empty() { "board" } else { b.as_str() };
    let p = if p.is_empty() { "default" } else { p.as_str() };
    format!("{b}-{p}.cfg")
}

/// Validate that `profile` matches the connected target board (`board_name` and `model_number`).
pub fn validate_board_compatibility(
    profile: &RuntimeProfileCfg,
    target_board_name: &str,
    target_model_number: u16,
) -> Result<(), BoardCompatibilityError> {
    let profile_board = profile.identity.board_name.trim();
    if profile_board.is_empty() {
        return Err(BoardCompatibilityError::MissingBoardName);
    }

    let target_board = target_board_name.trim();
    let name_matches =
        !target_board.is_empty() && profile_board.eq_ignore_ascii_case(target_board);
    let model_matches = profile.identity.model_number == target_model_number;

    if !name_matches || !model_matches {
        return Err(BoardCompatibilityError::BoardMismatch {
            profile_board: profile_board.to_string(),
            target_board: target_board.to_string(),
            profile_model: profile.identity.model_number,
            target_model: target_model_number,
        });
    }

    Ok(())
}

fn json_u64(map: &serde_json::Map<String, serde_json::Value>, key: &str) -> Option<u64> {
    map.get(key).and_then(|v| match v {
        serde_json::Value::Number(n) => n.as_u64(),
        serde_json::Value::String(s) => {
            let t = s.trim();
            if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
                u64::from_str_radix(hex, 16).ok()
            } else {
                t.parse::<u64>().ok()
            }
        }
        _ => None,
    })
}

fn json_i64(map: &serde_json::Map<String, serde_json::Value>, key: &str) -> Option<i64> {
    map.get(key).and_then(|v| match v {
        serde_json::Value::Number(n) => n.as_i64(),
        serde_json::Value::String(s) => s.trim().parse::<i64>().ok(),
        _ => None,
    })
}

fn json_f32(map: &serde_json::Map<String, serde_json::Value>, key: &str) -> Option<f32> {
    map.get(key).and_then(|v| match v {
        serde_json::Value::Number(n) => n.as_f64().map(|f| f as f32),
        serde_json::Value::String(s) => s.trim().parse::<f32>().ok(),
        _ => None,
    })
}

fn json_bool(map: &serde_json::Map<String, serde_json::Value>, key: &str) -> Option<bool> {
    map.get(key).and_then(|v| match v {
        serde_json::Value::Bool(b) => Some(*b),
        serde_json::Value::Number(n) => n.as_u64().map(|u| u != 0),
        serde_json::Value::String(s) => Some(matches!(
            s.trim().to_ascii_lowercase().as_str(),
            "true" | "yes" | "1"
        )),
        _ => None,
    })
}

fn json_str(map: &serde_json::Map<String, serde_json::Value>, key: &str) -> Option<String> {
    map.get(key)
        .and_then(|v| v.as_str())
        .map(|s| s.trim().to_string())
}

/// Parse a runtime INI profile (`[identity]`, `[defaults]`, `[sensor s0..s3]`,
/// `[kinematics j0..j3]`, `[calibration]`) using the `barefoc.cfg` INI syntax.
pub fn parse_runtime_cfg(cfg_str: &str) -> Result<RuntimeProfileCfg, String> {
    let root = parse_klipper_cfg_to_json(cfg_str)?;
    let obj = root
        .as_object()
        .ok_or_else(|| "Runtime profile root must be an object".to_string())?;

    let mut profile = RuntimeProfileCfg::default();
    for (idx, k) in profile.kinematics.iter_mut().enumerate() {
        k.motor = idx as u8;
        k.sensor = idx as u8;
        k.addr = idx as u8;
    }

    let id_obj = obj
        .get("identity")
        .and_then(|v| v.as_object())
        .ok_or_else(|| "Missing mandatory [identity] section".to_string())?;

    profile.identity.board_name = json_str(id_obj, "board_name")
        .filter(|s| !s.is_empty())
        .ok_or_else(|| "Missing [identity].board_name".to_string())?;
    profile.identity.model_number = json_u64(id_obj, "model_number")
        .ok_or_else(|| "Missing or invalid [identity].model_number".to_string())?
        as u16;
    if let Some(v) = json_u64(id_obj, "fw_version") {
        profile.identity.fw_version = v as u8;
    }
    if let Some(v) = json_u64(id_obj, "node_id") {
        profile.identity.node_id = v as u8;
    }

    if let Some(def) = obj.get("defaults").and_then(|v| v.as_object()) {
        if let Some(v) = json_u64(def, "pole_pairs") {
            profile.defaults.pole_pairs = v as u16;
        }
        if let Some(v) = json_f32(def, "voltage_limit") {
            profile.defaults.voltage_limit = v;
        }
        if let Some(v) = json_f32(def, "current_limit") {
            profile.defaults.current_limit = v;
        }
        if let Some(v) = json_f32(def, "velocity_limit") {
            profile.defaults.velocity_limit = v;
        }
        if let Some(v) = json_f32(def, "pid_velocity_p") {
            profile.defaults.pid_velocity_p = v;
        }
        if let Some(v) = json_f32(def, "pid_velocity_i") {
            profile.defaults.pid_velocity_i = v;
        }
        if let Some(v) = json_f32(def, "pid_velocity_d") {
            profile.defaults.pid_velocity_d = v;
        }
        if let Some(v) = json_f32(def, "pid_angle_p") {
            profile.defaults.pid_angle_p = v;
        }
        if let Some(v) = json_f32(def, "pid_angle_i") {
            profile.defaults.pid_angle_i = v;
        }
        if let Some(v) = json_f32(def, "pid_angle_d") {
            profile.defaults.pid_angle_d = v;
        }
        if let Some(v) = json_f32(def, "lpf_velocity_tf") {
            profile.defaults.lpf_velocity_tf = v;
        }
        if let Some(v) = json_f32(def, "lpf_angle_tf") {
            profile.defaults.lpf_angle_tf = v;
        }
        if let Some(v) = json_u64(def, "pwm_frequency_hz") {
            profile.defaults.pwm_frequency_hz = v as u32;
        }
        if let Some(v) = json_u64(def, "bus_freq_hz") {
            profile.defaults.bus_freq_hz = v as u32;
        }
    }

    if let Some(sensors_map) = obj.get("sensor").and_then(|v| v.as_object()) {
        for slot in 0..4 {
            let slot_name = format!("s{slot}");
            if let Some(s) = sensors_map.get(&slot_name).and_then(|v| v.as_object()) {
                let dst = &mut profile.sensors[slot];
                if let Some(v) = json_str(s, "type") {
                    dst.sensor_type = v;
                }
                if let Some(v) = json_u64(s, "addr_or_cs") {
                    dst.addr_or_cs = v as u8;
                }
                if let Some(v) = json_u64(s, "range") {
                    dst.range = v as u8;
                }
                if let Some(v) = json_u64(s, "averaging") {
                    dst.averaging = v as u8;
                }
                if let Some(v) = json_bool(s, "crc_enable") {
                    dst.crc_enable = v;
                }
                if let Some(v) = json_u64(s, "tempco") {
                    dst.tempco = v as u8;
                }
                if let Some(v) = json_u64(s, "read_mode") {
                    dst.read_mode = v as u8;
                }
                if let Some(v) = json_u64(s, "gain_channel") {
                    dst.gain_channel = v as u8;
                }
                if let Some(v) = json_u64(s, "gain") {
                    dst.gain = v as u8;
                }
                if let Some(v) = json_i64(s, "offset_1") {
                    dst.offset_1 = v as i8;
                }
                if let Some(v) = json_i64(s, "offset_2") {
                    dst.offset_2 = v as i8;
                }
            }
        }
    }

    if let Some(motor_map) = obj.get("motor").and_then(|v| v.as_object()) {
        for slot in 0..4 {
            let slot_name = format!("m{slot}");
            if let Some(m) = motor_map.get(&slot_name).and_then(|v| v.as_object()) {
                if let Some(v) = json_str(m, "motor_type") {
                    profile.motors[slot].motor_type = v;
                }
            }
        }
    }

    if let Some(kin_map) = obj.get("kinematics").and_then(|v| v.as_object()) {
        for slot in 0..4 {
            let slot_name = format!("j{slot}");
            if let Some(k) = kin_map.get(&slot_name).and_then(|v| v.as_object()) {
                let dst = &mut profile.kinematics[slot];
                if let Some(v) = json_str(k, "type") {
                    dst.joint_type = v;
                }
                if let Some(v) = json_u64(k, "addr") {
                    dst.addr = v as u8;
                }
                if let Some(v) = json_str(k, "name") {
                    dst.name = v;
                }
                if let Some(v) = json_u64(k, "motor") {
                    dst.motor = v as u8;
                }
                if let Some(v) = json_u64(k, "sensor") {
                    dst.sensor = v as u8;
                }
                if let Some(v) = json_f32(k, "gear_ratio") {
                    dst.gear_ratio = v;
                }
                if let Some(v) = json_f32(k, "soft_limit_min_rad") {
                    dst.soft_limit_min_rad = v;
                }
                if let Some(v) = json_f32(k, "soft_limit_max_rad") {
                    dst.soft_limit_max_rad = v;
                }
                if let Some(v) = json_u64(k, "homing_mode") {
                    dst.homing_mode = v as u8;
                }
                if let Some(arr) = k.get("boundary_center").and_then(|v| v.as_array()) {
                    for (i, item) in arr.iter().take(2).enumerate() {
                        if let Some(val) = item.as_f64() {
                            dst.boundary_center[i] = val as f32;
                        }
                    }
                } else if let Some(s) = json_str(k, "boundary_center") {
                    for (i, tok) in s.trim_matches(|c| c == '[' || c == ']').split(',').take(2).enumerate() {
                        if let Ok(val) = tok.trim().parse::<f32>() {
                            dst.boundary_center[i] = val;
                        }
                    }
                }
                if let Some(arr) = k.get("boundary_r_max").and_then(|v| v.as_array()) {
                    for (i, item) in arr.iter().take(16).enumerate() {
                        if let Some(val) = item.as_f64() {
                            dst.boundary_r_max[i] = val as f32;
                        }
                    }
                } else if let Some(s) = json_str(k, "boundary_r_max") {
                    for (i, tok) in s.trim_matches(|c| c == '[' || c == ']').split(',').take(16).enumerate() {
                        if let Ok(val) = tok.trim().parse::<f32>() {
                            dst.boundary_r_max[i] = val;
                        }
                    }
                }
                if let Some(v) = json_f32(k, "boundary_margin") {
                    dst.boundary_margin = v;
                }
                if let Some(v) = json_str(k, "outer_controller") {
                    dst.outer_controller = v;
                }
                if let Some(v) = json_f32(k, "adrc_omega_c") {
                    dst.adrc_omega_c = v;
                }
                if let Some(v) = json_f32(k, "adrc_omega_o") {
                    dst.adrc_omega_o = v;
                }
                if let Some(v) = json_f32(k, "adrc_b0") {
                    dst.adrc_b0 = v;
                }
                if let Some(v) = json_f32(k, "adrc_limit") {
                    dst.adrc_limit = v;
                }
            }
        }
    }

    if let Some(cal) = obj.get("calibration").and_then(|v| v.as_object()) {
        if let Some(v) = json_bool(cal, "valid") {
            profile.calibration.valid = v;
        }
        if let Some(v) = json_f32(cal, "calibration_voltage") {
            profile.calibration.calibration_voltage = v;
        }
        if let Some(v) = json_f32(cal, "homing_offset") {
            profile.calibration.homing_offset = v;
        }
        if let Some(v) = json_u64(cal, "coupling_mask") {
            profile.calibration.coupling_mask = v as u8;
        }
        for slot in 0..4 {
            let zkey = format!("zero_electric_angle_{slot}");
            if let Some(v) = json_f32(cal, &zkey) {
                profile.calibration.zero_electric_angle[slot] = v;
            }
            let dkey = format!("sensor_direction_{slot}");
            if let Some(v) = json_u64(cal, &dkey) {
                profile.calibration.sensor_direction[slot] = v as u8;
            }
        }
    }

    Ok(profile)
}

/// Serialize a [`RuntimeProfileCfg`] into `barefoc.cfg`-compatible INI text.
pub fn serialize_runtime_cfg(profile: &RuntimeProfileCfg) -> String {
    let mut out = String::new();

    out.push_str("[identity]\n");
    out.push_str(&format!("board_name: {}\n", profile.identity.board_name));
    out.push_str(&format!(
        "model_number: 0x{:04X}\n",
        profile.identity.model_number
    ));
    out.push_str(&format!("fw_version: {}\n", profile.identity.fw_version));
    out.push_str(&format!("node_id: {}\n\n", profile.identity.node_id));

    out.push_str("[defaults]\n");
    out.push_str(&format!("pole_pairs: {}\n", profile.defaults.pole_pairs));
    out.push_str(&format!("voltage_limit: {}\n", profile.defaults.voltage_limit));
    out.push_str(&format!("current_limit: {}\n", profile.defaults.current_limit));
    out.push_str(&format!(
        "velocity_limit: {}\n",
        profile.defaults.velocity_limit
    ));
    out.push_str(&format!(
        "pid_velocity_p: {}\n",
        profile.defaults.pid_velocity_p
    ));
    out.push_str(&format!(
        "pid_velocity_i: {}\n",
        profile.defaults.pid_velocity_i
    ));
    out.push_str(&format!(
        "pid_velocity_d: {}\n",
        profile.defaults.pid_velocity_d
    ));
    out.push_str(&format!("pid_angle_p: {}\n", profile.defaults.pid_angle_p));
    out.push_str(&format!("pid_angle_i: {}\n", profile.defaults.pid_angle_i));
    out.push_str(&format!("pid_angle_d: {}\n", profile.defaults.pid_angle_d));
    out.push_str(&format!(
        "lpf_velocity_tf: {}\n",
        profile.defaults.lpf_velocity_tf
    ));
    out.push_str(&format!("lpf_angle_tf: {}\n", profile.defaults.lpf_angle_tf));
    out.push_str(&format!(
        "pwm_frequency_hz: {}\n",
        profile.defaults.pwm_frequency_hz
    ));
    out.push_str(&format!("bus_freq_hz: {}\n\n", profile.defaults.bus_freq_hz));

    for (slot, s) in profile.sensors.iter().enumerate() {
        out.push_str(&format!("[sensor s{slot}]\n"));
        out.push_str(&format!("type: {}\n", s.sensor_type));
        out.push_str(&format!("addr_or_cs: 0x{:02X}\n", s.addr_or_cs));
        out.push_str(&format!("range: {}\n", s.range));
        out.push_str(&format!("averaging: {}\n", s.averaging));
        out.push_str(&format!("crc_enable: {}\n", s.crc_enable));
        out.push_str(&format!("tempco: {}\n", s.tempco));
        out.push_str(&format!("read_mode: {}\n", s.read_mode));
        out.push_str(&format!("gain_channel: {}\n", s.gain_channel));
        out.push_str(&format!("gain: {}\n", s.gain));
        out.push_str(&format!("offset_1: {}\n", s.offset_1));
        out.push_str(&format!("offset_2: {}\n\n", s.offset_2));
    }

    for (slot, m) in profile.motors.iter().enumerate() {
        out.push_str(&format!("[motor m{slot}]\n"));
        out.push_str(&format!("motor_type: {}\n\n", m.motor_type));
    }

    for (slot, k) in profile.kinematics.iter().enumerate() {
        out.push_str(&format!("[kinematics j{slot}]\n"));
        out.push_str(&format!("type: {}\n", k.joint_type));
        out.push_str(&format!("addr: {}\n", k.addr));
        if !k.name.is_empty() {
            out.push_str(&format!("name: {}\n", k.name));
        }
        out.push_str(&format!("motor: {}\n", k.motor));
        out.push_str(&format!("sensor: {}\n", k.sensor));
        out.push_str(&format!("gear_ratio: {}\n", k.gear_ratio));
        out.push_str(&format!("soft_limit_min_rad: {}\n", k.soft_limit_min_rad));
        out.push_str(&format!("soft_limit_max_rad: {}\n", k.soft_limit_max_rad));
        out.push_str(&format!("homing_mode: {}\n", k.homing_mode));
        out.push_str(&format!(
            "boundary_center: [{}, {}]\n",
            k.boundary_center[0], k.boundary_center[1]
        ));
        let r_list: Vec<String> = k.boundary_r_max.iter().map(|v| v.to_string()).collect();
        out.push_str(&format!("boundary_r_max: [{}]\n", r_list.join(", ")));
        out.push_str(&format!("boundary_margin: {}\n", k.boundary_margin));
        out.push_str(&format!("outer_controller: {}\n", k.outer_controller));
        out.push_str(&format!("adrc_omega_c: {}\n", k.adrc_omega_c));
        out.push_str(&format!("adrc_omega_o: {}\n", k.adrc_omega_o));
        out.push_str(&format!("adrc_b0: {}\n", k.adrc_b0));
        out.push_str(&format!("adrc_limit: {}\n\n", k.adrc_limit));
    }

    out.push_str("[calibration]\n");
    out.push_str(&format!("valid: {}\n", profile.calibration.valid));
    out.push_str(&format!(
        "calibration_voltage: {}\n",
        profile.calibration.calibration_voltage
    ));
    out.push_str(&format!(
        "homing_offset: {}\n",
        profile.calibration.homing_offset
    ));
    out.push_str(&format!(
        "coupling_mask: 0x{:02X}\n",
        profile.calibration.coupling_mask
    ));
    for slot in 0..4 {
        out.push_str(&format!(
            "zero_electric_angle_{slot}: {}\n",
            profile.calibration.zero_electric_angle[slot]
        ));
        out.push_str(&format!(
            "sensor_direction_{slot}: {}\n",
            profile.calibration.sensor_direction[slot]
        ));
    }

    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn runtime_cfg_round_trip() {
        let mut cfg = RuntimeProfileCfg::default();
        cfg.identity = RuntimeIdentityCfg {
            board_name: "fishyservo-stm32h5".to_string(),
            model_number: 0x0040,
            fw_version: 2,
            node_id: 65,
        };
        cfg.defaults.pole_pairs = 1;
        cfg.defaults.pid_angle_p = 28.5;
        cfg.defaults.pwm_frequency_hz = 32_000;
        cfg.sensors[0] = RuntimeSensorSlotCfg {
            sensor_type: "tmag5273".to_string(),
            addr_or_cs: 0x35,
            range: 1,
            averaging: 2,
            crc_enable: true,
            tempco: 1,
            read_mode: 1,
            gain_channel: 2,
            gain: 120,
            offset_1: -4,
            offset_2: 7,
        };
        cfg.sensors[1].sensor_type = "mt6701".to_string();
        cfg.sensors[1].addr_or_cs = 1;
        cfg.kinematics[0].name = "lowerleg_hip".to_string();
        cfg.kinematics[0].gear_ratio = 4.5;
        cfg.kinematics[0].homing_mode = 1;
        cfg.kinematics[0].boundary_center = [0.1, -0.1];
        cfg.kinematics[0].boundary_r_max = [0.65; 16];
        cfg.kinematics[0].boundary_margin = 0.03;
        cfg.kinematics[0].outer_controller = "adrc".to_string();
        cfg.kinematics[0].adrc_omega_c = 12.5;
        cfg.kinematics[0].adrc_omega_o = 95.0;
        cfg.kinematics[0].adrc_b0 = 2.25;
        cfg.kinematics[0].adrc_limit = 40.0;
        cfg.kinematics[1].outer_controller = "pid".to_string();
        cfg.calibration.valid = true;
        cfg.calibration.coupling_mask = 0x01;
        cfg.calibration.zero_electric_angle = [1.25, 2.5, 0.0, 0.75];
        cfg.calibration.sensor_direction = [1, 255, 1, 0];
        cfg.motors[0].motor_type = "dc".to_string();
        cfg.motors[1].motor_type = "bldc".to_string();
        cfg.motors[2].motor_type = "stepper".to_string();

        let serialized = serialize_runtime_cfg(&cfg);
        let parsed = parse_runtime_cfg(&serialized).expect("round-trip parse must succeed");
        assert_eq!(parsed, cfg);
    }

    #[test]
    fn board_compatibility_accepts_same_board_and_rejects_mismatch() {
        let mut cfg = RuntimeProfileCfg::default();
        cfg.identity = RuntimeIdentityCfg {
            board_name: "fishyservo-stm32h5".to_string(),
            model_number: 0x0040,
            fw_version: 1,
            node_id: 64,
        };

        // Same board across different units succeeds.
        assert!(validate_board_compatibility(&cfg, "fishyservo-stm32h5", 0x0040).is_ok());

        // Cross-board (Microspora onto FishyServo or FishyServo onto Microspora) is rejected.
        let err = validate_board_compatibility(&cfg, "microspora-stm32g4", 0x0050).unwrap_err();
        assert!(matches!(err, BoardCompatibilityError::BoardMismatch { .. }));

        // Same name but different model number is also rejected.
        let err_model =
            validate_board_compatibility(&cfg, "fishyservo-stm32h5", 0x0041).unwrap_err();
        assert!(matches!(
            err_model,
            BoardCompatibilityError::BoardMismatch { .. }
        ));
    }

    #[test]
    fn runtime_profile_filename_formatting() {
        assert_eq!(
            runtime_profile_filename("fishyservo", "lowerleg"),
            "fishyservo-lowerleg.cfg"
        );
        assert_eq!(
            runtime_profile_filename("fishyservo", "torso"),
            "fishyservo-torso.cfg"
        );
    }
}
