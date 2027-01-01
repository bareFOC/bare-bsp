use super::board::{
    validate_board_pins, validate_communication_ports, BarebootCfgConfig, RawBarebootCfgConfig,
};
#[cfg(feature = "foc")]
use super::board::{
    derive_coupling_mask_and_sensor_map, resolve_kinematics, validate_aux_sensors,
    validate_kinematics, validate_motor_driver_pins, validate_safety_and_defaults, validate_sensors,
    BarefocBoardConfig, RawBarefocBoardConfig, SafetyLimits,
};
use super::memory::MemoryLayout;
use super::pin::{PinPull, PinSpec};


fn strip_cfg_comment(line: &str) -> &str {
    let mut in_single = false;
    let mut in_double = false;
    let mut prev_ws = true;
    for (idx, ch) in line.char_indices() {
        match ch {
            '\'' if !in_double => {
                in_single = !in_single;
                prev_ws = false;
            }
            '"' if !in_single => {
                in_double = !in_double;
                prev_ws = false;
            }
            '#' | ';' if !in_single && !in_double && prev_ws => {
                return line[..idx].trim_end();
            }
            c if c.is_whitespace() => {
                prev_ws = true;
            }
            _ => {
                prev_ws = false;
            }
        }
    }
    line.trim_end()
}

fn is_cfg_list_key(key: &str) -> bool {
    matches!(
        key,
        "initial_pins"
            | "high_pwm_pin"
            | "low_pwm_pin"
            | "pwm_pin"
            | "en_pin"
            | "dir_pin"
            | "current_adc_pin"
            | "supported"
            | "addresses"
            | "pins"
            | "phase_pins"
            | "sensor_map"
            | "motors"
            | "sensors"
            | "diff_matrix"
            | "linkage_lengths"
    )
}

fn unquote_cfg_token(raw: &str) -> (&str, bool) {
    let s = raw.trim();
    if s.len() >= 2
        && ((s.starts_with('"') && s.ends_with('"')) || (s.starts_with('\'') && s.ends_with('\'')))
    {
        (&s[1..s.len() - 1], true)
    } else {
        (s, false)
    }
}

fn parse_cfg_scalar(raw: &str) -> serde_json::Value {
    let (s, was_quoted) = unquote_cfg_token(raw);
    if was_quoted {
        return serde_json::Value::String(s.to_string());
    }
    if s.eq_ignore_ascii_case("true") || s.eq_ignore_ascii_case("yes") {
        return serde_json::Value::Bool(true);
    }
    if s.eq_ignore_ascii_case("false") || s.eq_ignore_ascii_case("no") {
        return serde_json::Value::Bool(false);
    }
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        if !hex.is_empty() {
            if let Ok(v) = u64::from_str_radix(hex, 16) {
                return serde_json::Value::Number(v.into());
            }
        }
    }
    if let Ok(v) = s.parse::<u64>() {
        return serde_json::Value::Number(v.into());
    }
    if let Ok(v) = s.parse::<i64>() {
        return serde_json::Value::Number(v.into());
    }
    if (s.contains('.') || s.contains('e') || s.contains('E')) && !s.is_empty() {
        if let Ok(f) = s.parse::<f64>() {
            if let Some(num) = serde_json::Number::from_f64(f) {
                return serde_json::Value::Number(num);
            }
        }
    }
    serde_json::Value::String(s.to_string())
}

fn parse_cfg_value(key: &str, raw: &str) -> serde_json::Value {
    let trimmed = raw.trim();
    if is_cfg_list_key(key) {
        let inner = trimmed
            .strip_prefix('[')
            .and_then(|s| s.strip_suffix(']'))
            .unwrap_or(trimmed)
            .trim();
        if inner.is_empty() {
            return serde_json::Value::Array(Vec::new());
        }
        let items = inner
            .split(',')
            .map(|part| part.trim())
            .filter(|part| !part.is_empty())
            .map(parse_cfg_scalar)
            .collect();
        serde_json::Value::Array(items)
    } else {
        parse_cfg_scalar(trimmed)
    }
}

fn parse_section_header(header: &str) -> Result<(String, Option<String>), String> {
    let trimmed = header.trim();
    if trimmed.is_empty() {
        return Err("Empty section header `[]`".to_string());
    }
    // Support Klipper `[section name]` and `[section.name]`
    if let Some((sec, name)) = trimmed.split_once(char::is_whitespace) {
        let sec = sec.trim();
        let name = name.trim();
        if sec.is_empty() || name.is_empty() {
            return Err(format!("Invalid section header `[{trimmed}]`"));
        }
        Ok((sec.to_string(), Some(name.to_string())))
    } else if let Some((sec, name)) = trimmed.split_once('.') {
        let sec = sec.trim();
        let name = name.trim();
        if sec.is_empty() || name.is_empty() {
            return Err(format!("Invalid section header `[{trimmed}]`"));
        }
        Ok((sec.to_string(), Some(name.to_string())))
    } else {
        Ok((trimmed.to_string(), None))
    }
}

/// Parses a Klipper-style INI `.cfg` string into a nested JSON object.
pub fn parse_klipper_cfg_to_json(cfg_str: &str) -> Result<serde_json::Value, String> {
    let mut sections: Vec<(String, Option<String>, Vec<(String, String)>)> = Vec::new();

    for (line_idx, raw_line) in cfg_str.lines().enumerate() {
        let line_no = line_idx + 1;
        let stripped = strip_cfg_comment(raw_line);
        let trimmed = stripped.trim();
        if trimmed.is_empty() {
            continue;
        }

        if trimmed.starts_with('[') {
            if !trimmed.ends_with(']') {
                return Err(format!("Line {line_no}: unclosed section header `{trimmed}`"));
            }
            let inner = &trimmed[1..trimmed.len() - 1];
            let (sec, name) = parse_section_header(inner)
                .map_err(|e| format!("Line {line_no}: {e}"))?;
            sections.push((sec, name, Vec::new()));
            continue;
        }

        let is_indented = raw_line.starts_with(' ') || raw_line.starts_with('\t');
        if is_indented && !trimmed.contains(':') {
            let Some((_, _, entries)) = sections.last_mut() else {
                return Err(format!(
                    "Line {line_no}: indented continuation outside of any [section]"
                ));
            };
            let Some((_, prev_val)) = entries.last_mut() else {
                return Err(format!(
                    "Line {line_no}: indented continuation without a preceding `key: value`"
                ));
            };
            if prev_val.is_empty() {
                prev_val.push_str(trimmed);
            } else {
                prev_val.push(' ');
                prev_val.push_str(trimmed);
            }
            continue;
        }

        let Some((_, _, entries)) = sections.last_mut() else {
            return Err(format!(
                "Line {line_no}: key-value pair `{trimmed}` appears outside of any [section]"
            ));
        };

        let Some((k, v)) = trimmed.split_once(':') else {
            return Err(format!(
                "Line {line_no}: expected `key: value` syntax, found `{trimmed}`"
            ));
        };
        let key = k.trim();
        if key.is_empty() {
            return Err(format!("Line {line_no}: empty key name"));
        }
        entries.push((key.to_string(), v.trim().to_string()));
    }

    let mut root = serde_json::Map::new();
    for (sec, name, entries) in sections {
        let mut obj = serde_json::Map::new();
        for (k, v) in entries {
            obj.insert(k.clone(), parse_cfg_value(&k, &v));
        }
        if let Some(sub_name) = name {
            let parent = root
                .entry(sec)
                .or_insert_with(|| serde_json::Value::Object(serde_json::Map::new()));
            let parent_obj = parent.as_object_mut().ok_or_else(|| {
                format!("Section cannot be both unnamed and named (`{sub_name}`)")
            })?;
            parent_obj.insert(sub_name, serde_json::Value::Object(obj));
        } else {
            root.insert(sec, serde_json::Value::Object(obj));
        }
    }

    Ok(serde_json::Value::Object(root))
}

fn format_cfg_scalar(key: &str, val: &serde_json::Value) -> Option<String> {
    match val {
        serde_json::Value::Null => None,
        serde_json::Value::Bool(b) => Some(if *b { "true" } else { "false" }.to_string()),
        serde_json::Value::Number(n) => {
            if let Some(u) = n.as_u64() {
                if matches!(
                    key,
                    "mailbox_address"
                        | "flash_origin"
                        | "ram_origin"
                        | "bootloader_origin"
                        | "app_origin"
                        | "nvm_origin"
                        | "address"
                        | "mux_address"
                ) {
                    return Some(format!("0x{u:X}"));
                }
            }
            Some(n.to_string())
        }
        serde_json::Value::String(s) => {
            let needs_quotes = s.is_empty()
                || s.starts_with(' ')
                || s.ends_with(' ')
                || s.contains(" #")
                || s.contains(" ;")
                || s.starts_with('#')
                || s.starts_with(';');
            if needs_quotes {
                Some(format!("\"{}\"", s.replace('"', "\\\"")))
            } else {
                Some(s.clone())
            }
        }
        serde_json::Value::Array(_) | serde_json::Value::Object(_) => None,
    }
}

fn format_cfg_entry(key: &str, val: &serde_json::Value) -> Option<String> {
    match val {
        serde_json::Value::Array(items) => {
            if items.is_empty() {
                return None;
            }
            let rendered: Vec<String> = items
                .iter()
                .filter_map(|item| format_cfg_scalar(key, item))
                .collect();
            if rendered.is_empty() {
                None
            } else {
                Some(format!("{key}: {}", rendered.join(", ")))
            }
        }
        _ => format_cfg_scalar(key, val).map(|s| format!("{key}: {s}")),
    }
}

fn write_cfg_section(
    out: &mut String,
    header: &str,
    obj: &serde_json::Map<String, serde_json::Value>,
) {
    let mut lines = Vec::new();
    for (k, v) in obj {
        if let Some(line) = format_cfg_entry(k, v) {
            lines.push(line);
        }
    }
    if lines.is_empty() {
        return;
    }
    if !out.is_empty() {
        out.push('\n');
    }
    out.push_str(&format!("[{header}]\n"));
    for line in lines {
        out.push_str(&line);
        out.push('\n');
    }
}

fn serialize_json_to_klipper_cfg(root: &serde_json::Value) -> Result<String, String> {
    let obj = root
        .as_object()
        .ok_or_else(|| "Top-level config must be an object".to_string())?;
    let mut out = String::new();

    let ordered_sections = [
        "board",
        "memory",
        "communication",
        "bootloader",
        "safety",
        "defaults",
        "kinematics",
        "motor_driver",
        "sensor",
        "aux_sensor",
        "bemf_sense",
        "assets",
    ];

    for sec_name in ordered_sections {
        let Some(sec_val) = obj.get(sec_name) else {
            continue;
        };
        let Some(sec_obj) = sec_val.as_object() else {
            continue;
        };
        if sec_obj.is_empty() {
            continue;
        }
        let is_named_map = matches!(sec_name, "communication" | "sensor" | "aux_sensor" | "kinematics")
            || (sec_name == "motor_driver" && sec_obj.values().all(|v| v.is_object()));
        if is_named_map {
            for (sub_name, sub_val) in sec_obj {
                if let Some(sub_obj) = sub_val.as_object() {
                    write_cfg_section(&mut out, &format!("{sec_name} {sub_name}"), sub_obj);
                }
            }
        } else {
            write_cfg_section(&mut out, sec_name, sec_obj);
        }
    }

    Ok(out)
}

/// Solves and fills `peripheral` for every `[communication.<name>]` port that can be
/// auto-assigned from `(mcu, protocol, pins)`. Pin-backed ports never end with
/// `peripheral: None`; `usb`/`rtt` resolve to `Ok(None)`.
fn solve_communication_peripherals(
    mcu: &str,
    communication: &mut std::collections::BTreeMap<String, super::board::CommunicationPortConfig>,
) -> Result<(), String> {
    for (name, port) in communication.iter_mut() {
        if let Some(peripheral) =
            crate::peripheral_solver::solve_comm_peripheral(mcu, name, port)?
        {
            port.peripheral = Some(peripheral);
        }
    }
    Ok(())
}

/// Auto-assigns `[board] vbus_adc_peripheral` from `mcu` + `vbus_adc_pin` when omitted,
/// keeps explicit overrides (uppercase), and validates ADC capability.
fn resolve_vbus_adc(board: &mut super::board::BoardInfo) -> Result<(), String> {
    let Some(pin) = board.vbus_adc_pin.clone() else { return Ok(()) };
    match board.vbus_adc_peripheral.take() {
        Some(explicit) => {
            let t = explicit.trim();
            if !t.is_empty() {
                board.vbus_adc_peripheral = Some(t.to_ascii_uppercase());
                return Ok(());
            }
            // empty string treated as omitted
        }
        None => {}
    }
    match crate::peripheral_solver::resolve_vbus_adc_peripheral(&board.mcu, &pin) {
        Some(peripheral) => {
            board.vbus_adc_peripheral = Some(peripheral);
            Ok(())
        }
        None => Err(format!(
            "[board].vbus_adc_pin '{}' has no ADC capability on MCU '{}' and no explicit [board].vbus_adc_peripheral override;              choose an ADC-capable pin or set `vbus_adc_peripheral` explicitly",
            pin.as_pin_name(),
            board.mcu
        )),
    }
}

#[cfg(feature = "foc")]
/// Extracts the declaration order of named `[<section> <name>]` headers from a
/// `.cfg` source (e.g. `[motor_driver m0]`, `[motor_driver m1]`).
///
/// Unnamed `[<section>]` headers do not contribute an entry.
fn extract_named_section_order(cfg_str: &str, section: &str) -> Vec<String> {
    let mut out = Vec::new();
    for raw_line in cfg_str.lines() {
        let trimmed = strip_cfg_comment(raw_line).trim();
        if !(trimmed.starts_with('[') && trimmed.ends_with(']')) {
            continue;
        }
        let inner = &trimmed[1..trimmed.len() - 1];
        if let Ok((sec, Some(name))) = parse_section_header(inner) {
            if sec.eq_ignore_ascii_case(section) && !out.contains(&name) {
                out.push(name);
            }
        }
    }
    out
}

#[cfg(feature = "foc")]
pub fn parse_barefoc_cfg(cfg_str: &str) -> Result<BarefocBoardConfig, String> {
    let json_val = parse_klipper_cfg_to_json(cfg_str)
        .map_err(|e| format!("Failed to parse barefoc.cfg: {e}"))?;
    let mut raw: RawBarefocBoardConfig = serde_json::from_value(json_val)
        .map_err(|e| format!("Failed to decode barefoc.cfg: {e}"))?;

    raw.board.apply_mcu_defaults();

    // Shape-validate every [motor_driver] block first (no timer solving yet).
    for (name, gd) in raw.motor_driver.iter_mut() {
        gd.infer_defaults();
        gd.validate_shape(name)?;
    }

    // Declaration-order driver slots: symbolic [kinematics] references, shared-pin
    // validation, and board-wide timer solving all key off this order.
    let motor_driver_order = extract_named_section_order(cfg_str, "motor_driver");
    let mut ordered_drivers: Vec<(String, super::board::MotorDriverConfig)> = Vec::new();
    for name in &motor_driver_order {
        if let Some(md) = raw.motor_driver.get(name) {
            ordered_drivers.push((name.clone(), md.clone()));
        }
    }
    for (name, md) in &raw.motor_driver {
        if !motor_driver_order.iter().any(|n| n == name) {
            ordered_drivers.push((name.clone(), md.clone()));
        }
    }

    for sensor in raw.sensor.values_mut() {
        if sensor.cpr.is_none() {
            sensor.cpr = Some(sensor.effective_cpr());
        }
        if sensor.active_type().eq_ignore_ascii_case("tmag5273")
            && sensor.address.is_none()
            && sensor.addresses.is_empty()
        {
            sensor.addresses = vec![0x35, 0x22, 0x78, 0x44];
        }
    }

    let safety = SafetyLimits::from_raw(raw.safety)?;

    validate_communication_ports(&raw.communication)?;
    validate_board_pins(&raw.board, &raw.communication)?;
    solve_communication_peripherals(&raw.board.mcu, &mut raw.communication)?;
    resolve_vbus_adc(&mut raw.board)?;
    validate_sensors(&raw.sensor, &raw.communication, &raw.board.mcu)?;
    validate_aux_sensors(&raw.aux_sensor, &raw.sensor, &raw.communication, &raw.board.mcu)?;
    validate_safety_and_defaults(&safety, &raw.defaults)?;
    validate_motor_driver_pins(&ordered_drivers)?;
    let timer_plan = crate::timer_solver::solve_board_timers(&raw.board.mcu, &ordered_drivers)?;

    let slot_ranges: Vec<(&str, usize, usize)> = ordered_drivers
        .iter()
        .scan(0usize, |cursor, (name, md)| {
            let start = *cursor;
            *cursor += md.channel_count();
            Some((name.as_str(), start, md.channel_count()))
        })
        .collect();
    let mut kinematics = resolve_kinematics(raw.kinematics, &slot_ranges)?;
    for joint in kinematics.values_mut() {
        joint.infer_defaults();
    }
    validate_kinematics(&kinematics)?;
    let (kinematics_coupling_mask, kinematics_sensor_map) =
        derive_coupling_mask_and_sensor_map(&kinematics);

    let mut bootloader = raw.bootloader.resolve(&raw.board, &raw.communication);
    let memory = MemoryLayout::derive(&raw.board, &bootloader, &raw.memory);
    memory.validate()?;
    if bootloader.enabled && bootloader.mailbox_address.is_none() {
        bootloader.mailbox_address = Some(memory.ram_origin + memory.ram_size - 8);
    }

    Ok(BarefocBoardConfig {
        board: raw.board,
        memory,
        communication: raw.communication,
        bootloader,
        safety,
        defaults: raw.defaults,
        kinematics,
        kinematics_coupling_mask,
        kinematics_sensor_map,
        motor_driver: raw.motor_driver,
        motor_driver_order,
        timer_plan,
        sensor: raw.sensor,
        aux_sensor: raw.aux_sensor,
        bemf_sense: raw.bemf_sense,
        assets: raw.assets,
    })
}

#[cfg(feature = "foc")]
pub fn serialize_barefoc_cfg(config: &BarefocBoardConfig) -> Result<String, String> {
    let val = serde_json::to_value(config)
        .map_err(|e| format!("Failed to serialize barefoc.cfg: {e}"))?;
    serialize_json_to_klipper_cfg(&val)
}

/// Derives safe startup pins from `[gate_driver]` / `[communication]` in a parsed `.cfg` JSON
/// and merges/overrides them with explicit `[board] initial_pins`.
pub fn resolve_initial_pins_from_json(
    json_val: &serde_json::Value,
    cfg: &BarebootCfgConfig,
) -> Vec<PinSpec> {
    let mut resolved: Vec<PinSpec> = Vec::new();
    let mut push_derived = |raw: &str, force_low: bool, invert_polarity: bool, is_fault: bool| {
        let parsed = PinSpec::parse(raw);
        let name = parsed.as_pin_name().trim();
        if name.is_empty() {
            return;
        }
        let key = name.to_ascii_uppercase();
        if resolved.iter().any(|r| r.as_pin_name().to_ascii_uppercase() == key) {
            return;
        }
        if is_fault {
            if parsed.pull != PinPull::None {
                resolved.push(PinSpec {
                    pin: name.to_string(),
                    inverted: false,
                    pull: parsed.pull,
                });
            }
            return;
        }
        let inverted = if force_low {
            true
        } else if invert_polarity {
            !parsed.inverted
        } else {
            parsed.inverted
        };
        resolved.push(PinSpec {
            pin: name.to_string(),
            inverted,
            pull: PinPull::None,
        });
    };

    let mut apply_gd = |gd: &serde_json::Map<String, serde_json::Value>| {
        for key in [
            "sleep_pin",
            "enable_pin",
            "en_pin",
            "pwm_pin",
            "high_pwm_pin",
            "low_pwm_pin",
            "inl_a",
            "inl_b",
            "inl_c",
            "inh_a",
            "inh_b",
            "inh_c",
        ] {
            if let Some(val) = gd.get(key) {
                let invert_pol = matches!(key, "enable_pin" | "inl_a" | "inl_b" | "inl_c" | "inh_a" | "inh_b" | "inh_c");
                match val {
                    serde_json::Value::String(s) => push_derived(s, !invert_pol, invert_pol, false),
                    serde_json::Value::Array(arr) => {
                        for item in arr {
                            if let Some(s) = item.as_str() {
                                push_derived(s, !invert_pol, invert_pol, false);
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
        if let Some(cs) = gd.get("cs_pin").and_then(|v| v.as_str()) {
            push_derived(cs, false, true, false);
        }
        if let Some(fault) = gd.get("fault_pin").and_then(|v| v.as_str()) {
            push_derived(fault, false, false, true);
        }
    };

    if let Some(gd_obj) = json_val.get("motor_driver").and_then(|v| v.as_object()) {
        if gd_obj.values().all(|v| v.is_object()) {
            for sub in gd_obj.values() {
                if let Some(sub_obj) = sub.as_object() {
                    apply_gd(sub_obj);
                }
            }
        } else {
            apply_gd(gd_obj);
        }
    }

    for port in cfg.communication.values() {
        if let Some(can_en) = &port.can_enable_pin {
            push_derived(&can_en.to_klipper_string(), false, true, false);
        }
    }

    for explicit in &cfg.board.initial_pins {
        let key = explicit.as_pin_name().to_ascii_uppercase();
        if key.is_empty() {
            continue;
        }
        if let Some(existing) = resolved
            .iter_mut()
            .find(|r| r.as_pin_name().to_ascii_uppercase() == key)
        {
            *existing = explicit.clone();
        } else {
            resolved.push(explicit.clone());
        }
    }

    resolved
}

pub fn parse_bareboot_cfg(cfg_str: &str) -> Result<BarebootCfgConfig, String> {
    let json_val = parse_klipper_cfg_to_json(cfg_str)
        .map_err(|e| format!("Failed to parse bareboot.cfg: {e}"))?;
    let mut raw: RawBarebootCfgConfig = serde_json::from_value(json_val.clone())
        .map_err(|e| format!("Failed to decode bareboot.cfg: {e}"))?;
    raw.board.apply_mcu_defaults();
    validate_communication_ports(&raw.communication)?;
    validate_board_pins(&raw.board, &raw.communication)?;
    solve_communication_peripherals(&raw.board.mcu, &mut raw.communication)?;
    let mut bootloader = raw.bootloader.resolve(&raw.board, &raw.communication);
    let derived_mem = MemoryLayout::derive(&raw.board, &bootloader, &raw.memory);
    derived_mem.validate()?;
    if bootloader.enabled && bootloader.mailbox_address.is_none() {
        bootloader.mailbox_address = Some(derived_mem.ram_origin + derived_mem.ram_size - 8);
    }
    let mut cfg = BarebootCfgConfig {
        board: raw.board,
        memory: raw.memory,
        communication: raw.communication,
        bootloader,
    };
    cfg.board.initial_pins = resolve_initial_pins_from_json(&json_val, &cfg);
    Ok(cfg)
}

pub fn serialize_bareboot_cfg(config: &BarebootCfgConfig) -> Result<String, String> {
    let val = serde_json::to_value(config)
        .map_err(|e| format!("Failed to serialize bareboot.cfg: {e}"))?;
    serialize_json_to_klipper_cfg(&val)
}
