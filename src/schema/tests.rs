use super::*;

    #[cfg(feature = "foc")]
    const SAMPLE_MINIATA_CFG: &str = r#"
# Sample Miniata configuration
[board]
name: miniata-stm32h5
description: Miniata Ultra-Compact Integrated FOC Actuator (STM32H503KB)
mcu: stm32h503kbu6

[communication uart1]
protocol: uart
bootloader: true
tx_pin: PB6
rx_pin: PB7
bitrate: 250000

[bootloader]
mailbox_address: 0x20007FF8

[safety]
max_voltage: 12.6
max_current: 5.0
max_velocity_rad: 200.0
temp_limit_mosfet: 85.0

[defaults]
node_id: 1
pole_pairs: 7
voltage_limit: 6.0
current_limit: 2.0
velocity_limit: 100.0
pid_velocity_p: 0.25
pid_velocity_i: 3.5
pid_velocity_d: 0.001
pid_velocity_output_ramp: 100.0
pid_angle_p: 25.0
pid_angle_i: 0.0
pid_angle_d: 0.05
lpf_velocity_tf: 0.015
lpf_angle_tf: 0.0

[motor_driver]
type: drv8311
topology: half_bridge
pwm_pin: PB5, PA9, PA8
en_pin: PB1, PB0, PA7
sleep_pin: PB15
fault_pin: ^!PB12

[sensor motor]
type: mt6701_ssi
bus: SPI2

[assets]
bootloader_bin: katapult_uart.bin
firmware_bin: firmware_miniata.bin
"#;

    #[test]
    fn parse_pin_modifiers() {
        let p1 = PinSpec::parse("^!PB12");
        assert_eq!(p1.pin, "PB12");
        assert!(p1.inverted);
        assert_eq!(p1.pull, PinPull::Up);
        assert_eq!(p1.to_klipper_string(), "^!PB12");

        let p2 = PinSpec::parse("!^PA9");
        assert_eq!(p2.pin, "PA9");
        assert!(p2.inverted);
        assert_eq!(p2.pull, PinPull::Up);

        let p3 = PinSpec::parse("~PB1");
        assert_eq!(p3.pin, "PB1");
        assert!(!p3.inverted);
        assert_eq!(p3.pull, PinPull::Down);

        let p4 = PinSpec::parse("PB5");
        assert_eq!(p4.pin, "PB5");
        assert!(!p4.inverted);
        assert_eq!(p4.pull, PinPull::None);
    }

    #[cfg(feature = "foc")]
    #[test]
    fn parse_sample_miniata() {
        let config = parse_barefoc_cfg(SAMPLE_MINIATA_CFG).expect("Valid miniata cfg");
        assert_eq!(config.board.name, "miniata-stm32h5");
        assert_eq!(config.board.mcu, "stm32h503kbu6");
        assert_eq!(config.board.family, "stm32h5");
        assert_eq!(config.board.system_clock_hz, 250_000_000);
        assert_eq!(config.memory.app_origin, 0x08006000);
        assert!(config.bootloader.enabled);
        let (host_name, host) = config.primary_host_port().unwrap();
        assert_eq!(host_name, "uart1");
        assert_eq!(host.protocol, "uart");
        assert_eq!(host.peripheral.as_deref(), Some("USART1"));
        assert_eq!(host.bitrate, Some(250000));
        assert!(host.bootloader);
        assert_eq!(config.safety.max_voltage_v, 12.6);
        assert_eq!(config.defaults.voltage_limit, 6.0);
        assert_eq!(config.defaults.pole_pairs, 7);
        let gd = config.motor_driver.values().next().unwrap();
        assert_eq!(gd.driver_type, "drv8311");
        assert_eq!(gd.topology, "half_bridge");
        assert_eq!(gd.pwm_frequency_hz, 24000);
        assert_eq!(gd.fault_pin.as_ref().unwrap().pin, "PB12");
        assert!(gd.fault_pin.as_ref().unwrap().inverted);
        assert_eq!(gd.fault_pin.as_ref().unwrap().pull, PinPull::Up);
        let motor_sensor = &config.sensor["motor"];
        assert_eq!(motor_sensor.active_type(), "mt6701_ssi");
        assert_eq!(motor_sensor.effective_cpr(), 16384);

        let serialized = serialize_barefoc_cfg(&config).expect("Serialize cfg");
        assert!(serialized.contains("[communication uart1]"));
        assert!(serialized.contains("pwm_pin: PB5, PA9, PA8"));
        let reloaded = parse_barefoc_cfg(&serialized).expect("Reload cfg");
        assert_eq!(config, reloaded);
    }

    #[cfg(feature = "foc")]
    #[test]
    fn parse_klipper_comments_multiline_and_yes_no() {
        let cfg_str = r#"
; Semicolon header comment
[board]
name: test-board # inline comment
description: Motor Driver, Rev 2 ; comma in description
mcu: stm32g431cbu6
universal_led: PC6

[communication fdcan1]
protocol: can
bootloader: yes
tx_pin: PB9
rx_pin: PB8
bitrate: 1000000

[bootloader]
enabled: no

[safety]
max_voltage: 24.0

[motor_driver]
type: drv8316
topology: half_bridge
high_pwm_pin:
    PA10,
    PA9,
    PA8
low_pwm_pin: PB15, PB14, PB13

[sensor motor]
type: mt6701
bus: SPI1
cs_pin: !PA4
"#;
        let cfg = parse_barefoc_cfg(cfg_str).expect("Klipper features should parse");
        assert_eq!(cfg.board.name, "test-board");
        assert_eq!(cfg.board.description, "Motor Driver, Rev 2");
        assert_eq!(cfg.board.universal_led.as_ref().map(|p| p.pin.as_str()), Some("PC6"));
        assert!(cfg.board.power_led.is_none());
        assert!(cfg.board.comm_led.is_none());
        assert!(cfg.communication["fdcan1"].bootloader);
        assert!(!cfg.bootloader.enabled);
        let gd = cfg.motor_driver.values().next().unwrap();
        assert_eq!(gd.high_pwm_pin.len(), 3);
    }

    #[cfg(feature = "foc")]
    #[test]
    fn parse_four_channel_h_bridge_and_named_gate_drivers() {
        let fish_cfg = r#"
[board]
name: fishyservo-stm32h5
description: FishyServo
mcu: stm32h503kbu6

[communication i3c2]
protocol: i3c
bootloader: true
scl_pin: PB3
sda_pin: PB4
bitrate: 1000000
address: 0x40

[communication i2c1]
protocol: i2c
role: master
scl_pin: PB6
sda_pin: PB7
mux: tca9548a
mux_address: 0x70

[bootloader]
mailbox_address: 0x20007FE0

[safety]
max_voltage: 6.0
max_current: 2.0
max_velocity_rad: 50.0

[defaults]
voltage_limit: 5.0
current_limit: 1.0
velocity_limit: 50.0

[kinematics j0]
type: 1dof
motor: 0
sensor: 0

[kinematics j1]
type: 1dof
motor: 1
sensor: 1

[kinematics j2]
type: 1dof
motor: 2
sensor: 2

[kinematics j3]
type: 1dof
motor: 3
sensor: 3

[motor_driver]
type: drv8411a
topology: h_bridge
high_pwm_pin: PA9, PA8, PA6, PA15
low_pwm_pin: PB0, PB15, PA7, PB5
current_sense: lowside
current_adc_pin: PA5, PA3, PA4, PA2
ripropi_ohms: 1000.0

[sensor s0]
type: tmag5273
bus: i2c1
mux_channel: 0

[sensor s1]
type: tmag5273
bus: i2c1
mux_channel: 1
"#;
        let cfg = parse_barefoc_cfg(fish_cfg).expect("Array H-bridge board");
        let gd = cfg.motor_driver.values().next().unwrap();
        assert_eq!(gd.topology, "h_bridge");
        assert_eq!(gd.high_pwm_pin.len(), 4);
        assert_eq!(gd.effective_current_sense(), "lowside");
        assert_eq!(cfg.communication["i3c2"].protocol, "i3c");
        assert_eq!(cfg.communication["i3c2"].peripheral.as_deref(), Some("I3C2"));
        assert_eq!(cfg.communication["i2c1"].protocol, "i2c");
        assert_eq!(cfg.communication["i2c1"].peripheral.as_deref(), Some("I2C1"));
        assert_eq!(cfg.sensor["s0"].effective_cpr(), 65536);
        assert_eq!(cfg.sensor["s0"].addresses, vec![0x35, 0x22, 0x78, 0x44]);
        assert_eq!(cfg.kinematics.len(), 4);
        assert_eq!(cfg.kinematics["j0"].joint_type, "1dof");
        assert_eq!(cfg.kinematics["j3"].motor, Some(3));
        assert_eq!(cfg.kinematics_coupling_mask, 0x00);
        assert_eq!(cfg.kinematics_sensor_map, [0, 1, 2, 3]);

        // Also test named multi-driver [motor_driver <name>] with generic default
        let multi_cfg = r#"
[board]
name: dual-generic
mcu: stm32h503kbu6

[safety]
max_voltage: 12.0

[motor_driver drv_a]
topology: h_bridge
high_pwm_pin: PA9
low_pwm_pin: PB0

[motor_driver drv_b]
topology: h_bridge
high_pwm_pin: PA8
low_pwm_pin: PB15

[sensor s0]
type: virtual
"#;
        let multi = parse_barefoc_cfg(multi_cfg).expect("Named multi-driver board");
        assert_eq!(multi.motor_driver.len(), 2);
        assert_eq!(multi.motor_driver["drv_a"].driver_type, "generic");
        assert_eq!(multi.motor_driver["drv_b"].driver_type, "generic");
    }

    #[test]
    fn reject_shared_pin_dual_bootloader_transports() {
        let cfg_str = r#"
[board]
mcu: stm32h503kbu6

[communication uart1]
protocol: uart
bootloader: true
tx_pin: PB6
rx_pin: PB7
bitrate: 250000

[communication i2c1]
protocol: i2c
bootloader: true
scl_pin: PB6
sda_pin: PB7
address: 0x30
"#;
        let err = parse_bareboot_cfg(cfg_str).unwrap_err();
        assert!(err.contains("Pin conflict"), "Expected pin conflict error, got: {err}");
    }

    #[test]
    fn allow_distinct_pin_multi_bootloader_transports() {
        let cfg_str = r#"
[board]
mcu: stm32h503kbu6

[communication fdcan1]
protocol: can
peripheral: FDCAN1
bootloader: true
tx_pin: PB9
rx_pin: PB8
bitrate: 1000000

[communication uart1]
protocol: uart
peripheral: USART1
bootloader: true
tx_pin: PA2
rx_pin: PA3
bitrate: 250000
"#;
        let cfg = parse_bareboot_cfg(cfg_str).expect("Distinct-pin bootloader ports should succeed");
        assert_eq!(cfg.communication.len(), 2);
    }

    #[test]
    fn reject_bootloader_on_master_role() {
        let cfg_str = r#"
[board]
mcu: stm32h503kbu6

[communication spi1]
protocol: spi
role: master
bootloader: true
sck_pin: PB13
"#;
        let err = parse_bareboot_cfg(cfg_str).unwrap_err();
        assert!(err.contains("bootloader = true"), "got: {err}");
    }

    #[test]
    fn default_bitrates_applied_when_omitted() {
        assert_eq!(crate::schema::board::default_comm_bitrate("i2c"), 400_000);
        assert_eq!(crate::schema::board::default_comm_bitrate("i3c"), 400_000);
        assert_eq!(crate::schema::board::default_comm_bitrate("uart"), 250_000);
        assert_eq!(crate::schema::board::default_comm_bitrate("uart-multibus"), 250_000);
        assert_eq!(crate::schema::board::default_comm_bitrate("can"), 1_000_000);
        assert_eq!(crate::schema::board::default_comm_bitrate("fdcan"), 1_000_000);

        let cfg_str = r#"
[board]
mcu: stm32h503kbu6

[communication uart1]
protocol: uart
tx_pin: PA2
rx_pin: PA3
"#;
        let parsed = parse_bareboot_cfg(cfg_str).expect("omitted bitrate should use protocol default");
        let port = &parsed.communication["uart1"];
        assert_eq!(port.bitrate, None);
        assert_eq!(
            port.bitrate.unwrap_or_else(|| crate::schema::board::default_comm_bitrate(&port.protocol)),
            250_000
        );
    }

    #[cfg(feature = "foc")]
    #[test]
    fn shared_spi_bus_distinct_and_duplicate_cs() {
        let valid = SAMPLE_MINIATA_CFG.replace(
            "[sensor motor]\ntype: mt6701_ssi\nbus: SPI2",
            r#"[communication spi2]
protocol: spi
peripheral: SPI2
role: master
sck_pin: PB13
miso_pin: PB14

[sensor motor]
type: mt6701_ssi
bus: spi2
cs_pin: !PB12

[sensor joint]
type: as5047p
bus: spi2
cs_pin: !PA15"#,
        );
        let cfg = parse_barefoc_cfg(&valid).expect("Distinct CS pins should pass");
        assert_eq!(cfg.sensor.len(), 2);

        let dup = valid.replace("cs_pin: !PA15", "cs_pin: !PB12");
        let err = parse_barefoc_cfg(&dup).unwrap_err();
        assert!(err.contains("duplicate cs_pin"), "got: {err}");
    }

    #[cfg(feature = "foc")]
    #[test]
    fn runtime_selectable_external_sensor_mask() {
        let ext = SAMPLE_MINIATA_CFG.replace(
            "[sensor motor]\ntype: mt6701_ssi\nbus: SPI2",
            r#"[sensor ext0]
default: mt6701
supported: mt6701, as5047p, virtual
bus: SPI2
cs_pin: !PA4"#,
        );
        let cfg = parse_barefoc_cfg(&ext).expect("Runtime-selectable ext0 should pass");
        let expected = barefoc_registers::SensorType::Mt6701.bit()
            | barefoc_registers::SensorType::As5047p.bit()
            | barefoc_registers::SensorType::Virtual.bit();
        assert_eq!(cfg.supported_sensors_mask(), expected);
        assert!(cfg.sensor["ext0"].is_runtime_configurable());

        // External slot omitting `supported:` auto-derives from `bus.protocol`
        let auto_i2c = SAMPLE_MINIATA_CFG.replace(
            "[sensor motor]\ntype: mt6701_ssi\nbus: SPI2",
            "[communication ext_i2c]\nprotocol: i2c\nperipheral: I2C1\nrole: master\nsda: PB7\nscl: PB6\n\n[sensor ext0]\ndefault: tmag5273\nbus: ext_i2c\naddress: 0x35",
        );
        let auto_cfg = parse_barefoc_cfg(&auto_i2c).expect("External I2C slot without supported: should auto-derive");
        let ext0 = &auto_cfg.sensor["ext0"];
        assert!(ext0.is_runtime_configurable());
        assert_eq!(
            ext0.supported_mask(&auto_cfg.communication),
            barefoc_registers::SensorType::default_mask_for_protocol("i2c")
        );

        // Transport mismatch must be rejected
        let bad_i2c_on_spi = SAMPLE_MINIATA_CFG.replace(
            "[sensor motor]\ntype: mt6701_ssi\nbus: SPI2",
            "[sensor motor]\ntype: as5600\nbus: SPI2",
        );
        let err = parse_barefoc_cfg(&bad_i2c_on_spi).unwrap_err();
        assert!(err.contains("incompatible with bus"), "got: {err}");

        // Pin-only QEI with bus must be rejected
        let bad_qei = SAMPLE_MINIATA_CFG.replace(
            "[sensor motor]\ntype: mt6701_ssi\nbus: SPI2",
            "[sensor motor]\ntype: qei\nbus: SPI2\npins: PA0, PA1",
        );
        let err_qei = parse_barefoc_cfg(&bad_qei).unwrap_err();
        assert!(err_qei.contains("pin-based"), "got: {err_qei}");
    }

    #[cfg(feature = "foc")]
    #[test]
    fn reject_defaults_exceeding_safety() {
        let bad = SAMPLE_MINIATA_CFG.replace("current_limit: 2.0", "current_limit: 6.0");
        let err = parse_barefoc_cfg(&bad).unwrap_err();
        assert!(err.contains("exceeds [safety].max_current_a"), "got: {err}");
    }

    #[test]
    fn parse_unified_bareboot_cfg() {
        let cfg_str = r#"
[board]
mcu: stm32h503kbu6
universal_led: !PA1
comm_led: !PA0
initial_pins: !PA9, ^PB12

[memory]
flash_origin: 0x08000000
flash_size: 131072
app_origin: 0x08004000

[communication i3c2]
protocol: i3c
peripheral: I3C2
bootloader: true
address: 0x40
bitrate: 1000000

[bootloader]
enabled: true
boot_window_ms: 250
preserve_nvm: true
"#;
        let cfg = parse_bareboot_cfg(cfg_str).expect("Unified bareboot.cfg");
        assert_eq!(cfg.board.mcu, "stm32h503kbu6");
        assert_eq!(cfg.memory.app_origin, Some(0x08004000));
        assert_eq!(cfg.communication["i3c2"].address, Some(0x40));
        assert_eq!(cfg.board.initial_pins.len(), 2);
        assert!(cfg.board.initial_pins[0].inverted);
        assert_eq!(
            cfg.board.universal_led.as_ref().map(|p| p.to_klipper_string()),
            Some("!PA1".to_string())
        );
        assert_eq!(
            cfg.board.comm_led.as_ref().map(|p| p.to_klipper_string()),
            Some("!PA0".to_string())
        );

        let serialized = serialize_bareboot_cfg(&cfg).expect("Serialize bareboot.cfg");
        assert!(serialized.contains("[communication i3c2]"));
        let reloaded = parse_bareboot_cfg(&serialized).expect("Reload bareboot.cfg");
        assert_eq!(cfg, reloaded);
    }

    #[cfg(feature = "foc")]
    #[test]
    fn resolved_initial_pins_auto_derives_and_merges_overrides() {
        let cfg = parse_barefoc_cfg(SAMPLE_MINIATA_CFG).expect("Valid miniata cfg");
        let resolved = cfg.resolved_initial_pins();
        let klipper: Vec<String> = resolved.iter().map(|r| r.spec.to_klipper_string()).collect();
        assert_eq!(
            klipper,
            vec!["!PB15", "!PB1", "!PB0", "!PA7", "!PB5", "!PA9", "!PA8"]
        );
        assert!(resolved
            .iter()
            .all(|r| matches!(r.source, SafePinSource::Derived(_))));

        let overridden_cfg = SAMPLE_MINIATA_CFG.replace(
            "mcu: stm32h503kbu6",
            "mcu: stm32h503kbu6\ninitial_pins: PB15, ^!PC13",
        );
        let cfg2 = parse_barefoc_cfg(&overridden_cfg).expect("Overridden cfg");
        let resolved2 = cfg2.resolved_initial_pins();
        assert_eq!(resolved2[0].spec.to_klipper_string(), "PB15");
        assert_eq!(resolved2[0].source, SafePinSource::Explicit);
        assert_eq!(resolved2.last().unwrap().spec.to_klipper_string(), "^!PC13");
        assert_eq!(resolved2.last().unwrap().source, SafePinSource::Explicit);
    }

    #[cfg(feature = "foc")]
    #[test]
    fn infer_bootloader_topology_and_defaults() {
        let cfg_str = r#"
[board]
name: inferred-board
mcu: stm32h503kbu6
universal_led: !PA1
comm_led: !PA0

[communication i3c2]
protocol: i3c
bootloader: true
scl_pin: PB3
sda_pin: PB4
bitrate: 1000000
address: 0x40

[safety]
max_voltage: 12.0
max_velocity: 1000

[motor_driver]
type: drv8411a
high_pwm_pin: PA9, PA8
low_pwm_pin: PB0, PB15

[sensor s0]
type: tmag5273
"#;
        let cfg = parse_barefoc_cfg(cfg_str).expect("Inferred cfg should parse");
        assert!(cfg.bootloader.enabled);
        assert_eq!(cfg.bootloader.mailbox_address, Some(0x2000_7FF8));
        assert_eq!(
            cfg.board.universal_led.as_ref().map(|p| p.to_klipper_string()),
            Some("!PA1".to_string())
        );
        assert_eq!(
            cfg.board.comm_led.as_ref().map(|p| p.to_klipper_string()),
            Some("!PA0".to_string())
        );
        assert_eq!(cfg.memory.app_origin, 0x0800_6000);
        let gd = cfg.motor_driver.values().next().unwrap();
        assert_eq!(gd.topology, "h_bridge");
        assert_eq!(cfg.safety.max_current_a, 5.0);
        assert_eq!(cfg.safety.temp_limit_mosfet_c, Some(85.0));
        let expected_rad = 1000.0 * std::f32::consts::TAU / 60.0;
        assert!((cfg.safety.max_velocity_rad_s - expected_rad).abs() < 1e-3);
        assert_eq!(cfg.defaults.node_id, 1);
        assert_eq!(cfg.defaults.pole_pairs, 7);
        assert_eq!(cfg.defaults.pid_angle_p, 20.0);
    }

    #[cfg(feature = "foc")]
    #[test]
    fn reject_missing_safety_max_voltage_and_ambiguous_velocity() {
        let no_safety = r#"
[board]
name: no-safety
mcu: stm32h503kbu6

[motor_driver]
type: drv8311
pwm_pin: PB5, PA9, PA8

[sensor motor]
type: virtual
"#;
        let err = parse_barefoc_cfg(no_safety).unwrap_err();
        assert!(err.contains("safety"), "got: {err}");

        let no_max_v = r#"
[board]
name: no-max-v
mcu: stm32h503kbu6

[safety]
max_current: 5.0

[motor_driver]
type: drv8311
pwm_pin: PB5, PA9, PA8

[sensor motor]
type: virtual
"#;
        let err2 = parse_barefoc_cfg(no_max_v).unwrap_err();
        assert!(err2.contains("max_voltage"), "got: {err2}");

        let both_vel = r#"
[board]
name: both-vel
mcu: stm32h503kbu6

[safety]
max_voltage: 12.0
max_velocity: 1000
max_velocity_rad: 100.0

[motor_driver]
type: drv8311
pwm_pin: PB5, PA9, PA8

[sensor motor]
type: virtual
"#;
        let err3 = parse_barefoc_cfg(both_vel).unwrap_err();
        assert!(err3.contains("not both"), "got: {err3}");
    }

    #[cfg(feature = "foc")]
    fn with_kinematics(blocks: &str) -> String {
        format!("{SAMPLE_MINIATA_CFG}\n{blocks}\n")
    }

    #[cfg(feature = "foc")]
    #[test]
    fn named_kinematics_joints_derive_mask_and_sensor_map() {
        let cfg_str = with_kinematics(
            r#"[kinematics j0]
type: 1dof
motor: 0
sensor: 0

[kinematics j3]
type: 1DOF
motor: 3

[kinematics wrist]
type: 2dof
motors: 1, 2
sensors: 1, 2
transmission: differential
diff_matrix: 0.5, 0.5, 0.5, -0.5
linkage_lengths: 1.0, 2.0, 3.0, 4.0
"#,
        );
        let cfg = parse_barefoc_cfg(&cfg_str).expect("Named joints should parse");
        assert_eq!(cfg.kinematics.len(), 3);
        assert_eq!(cfg.kinematics["j0"].joint_type, "1dof");
        assert_eq!(cfg.kinematics["j3"].effective_transmission(), "linear_gear");
        assert_eq!(cfg.kinematics["j3"].effective_sensors(), vec![3]);
        assert_eq!(cfg.kinematics["wrist"].joint_type, "2dof");
        assert_eq!(cfg.kinematics["wrist"].diff_matrix, [0.5, 0.5, 0.5, -0.5]);
        assert_eq!(cfg.kinematics["wrist"].linkage_lengths, [1.0, 2.0, 3.0, 4.0]);
        assert_eq!(cfg.kinematics_coupling_mask, 0x04);
        assert_eq!(cfg.kinematics_sensor_map, [0, 1, 2, 3]);

        let generated = crate::codegen::generate_bsp_rust_code(&cfg);
        assert!(generated.contains("pub const KINEMATICS_JOINT_COUNT: usize = 3;"));
        assert!(generated.contains("pub const KINEMATICS_COUPLING_MASK: u8 = 0x04;"));
        assert!(generated.contains("name: \"wrist\""));
    }

    #[cfg(feature = "foc")]
    #[test]
    fn reject_overlapping_kinematics_motor_claims() {
        let cfg_str = with_kinematics(
            r#"[kinematics j0]
type: 1dof
motor: 2

[kinematics wrist]
type: 2dof
motors: 1, 2
"#,
        );
        let err = parse_barefoc_cfg(&cfg_str).unwrap_err();
        assert!(err.contains("motor 2"), "got: {err}");
        assert!(err.contains("kinematics.j0"), "got: {err}");
        assert!(err.contains("kinematics.wrist"), "got: {err}");
    }

    #[cfg(feature = "foc")]
    #[test]
    fn non_adjacent_2dof_motor_pairs_derive_expected_masks() {
        // Right lower leg: (0, 2) 2-DOF ankle + 1-DOF toe on motor 1 -> 0x08
        let cfg_str = with_kinematics(
            r#"[kinematics ankle]
type: 2dof
motors: 0, 2
sensors: 0, 2

[kinematics toe]
type: 1dof
motor: 1
sensor: 1
"#,
        );
        let cfg = parse_barefoc_cfg(&cfg_str).expect("Non-adjacent (0, 2) + 1-DOF toe should parse");
        assert_eq!(cfg.kinematics_coupling_mask, 0x08);
        assert_eq!(cfg.kinematics_sensor_map, [0, 1, 2, 3]);

        // Simultaneous non-adjacent pairs: (0, 3) -> 0x10 and (1, 2) -> 0x04 => 0x14
        let cfg_str2 = with_kinematics(
            r#"[kinematics pair_a]
type: 2dof
motors: 0, 3

[kinematics pair_b]
type: 2dof
motors: 1, 2
"#,
        );
        let cfg2 = parse_barefoc_cfg(&cfg_str2).expect("(0, 3) + (1, 2) should parse");
        assert_eq!(cfg2.kinematics_coupling_mask, 0x14);

        // (0, 2) -> 0x08 and (1, 3) -> 0x20 => 0x28
        let cfg_str3 = with_kinematics(
            r#"[kinematics pair_a]
type: 2dof
motors: 2, 0

[kinematics pair_b]
type: 2dof
motors: 3, 1
"#,
        );
        let cfg3 = parse_barefoc_cfg(&cfg_str3).expect("Unordered (2, 0) + (3, 1) should parse");
        assert_eq!(cfg3.kinematics_coupling_mask, 0x28);
    }

    #[cfg(feature = "foc")]
    #[test]
    fn serialize_named_kinematics_joints_preserves_names() {
        let cfg_str = with_kinematics(
            r#"[kinematics j0]
type: 1dof
motor: 0

[kinematics wrist]
type: 2dof
motors: 1, 2
sensors: 2, 1
"#,
        );
        let cfg = parse_barefoc_cfg(&cfg_str).expect("Named joints should parse");
        let serialized = serialize_barefoc_cfg(&cfg).expect("Serialize cfg");
        assert!(serialized.contains("[kinematics j0]"));
        assert!(serialized.contains("[kinematics wrist]"));
        assert!(serialized.contains("sensors: 2, 1"));
        let reloaded = parse_barefoc_cfg(&serialized).expect("Reload cfg");
        assert_eq!(cfg, reloaded);
        assert_eq!(cfg.kinematics_sensor_map, [0, 2, 1, 3]);
    }

    #[cfg(feature = "foc")]
    const MINIATA_UART_BLOCK: &str = "[communication uart1]\nprotocol: uart\nbootloader: true\ntx_pin: PB6\nrx_pin: PB7\nbitrate: 250000";

    #[cfg(feature = "foc")]
    #[test]
    fn vbus_adc_peripheral_is_auto_assigned_from_mcu_and_pin() {
        let cfg_str = SAMPLE_MINIATA_CFG.replace(
            "mcu: stm32h503kbu6",
            "mcu: stm32h503kbu6\nvbus_adc_pin: PB1",
        );
        let cfg = parse_barefoc_cfg(&cfg_str).expect("Auto-assigned ADC cfg");
        assert_eq!(cfg.board.vbus_adc_peripheral.as_deref(), Some("ADC1"));
    }

    #[cfg(feature = "foc")]
    #[test]
    fn vbus_adc_peripheral_explicit_override_and_invalid_pin_error() {
        let explicit = SAMPLE_MINIATA_CFG.replace(
            "mcu: stm32h503kbu6",
            "mcu: stm32h503kbu6\nvbus_adc_pin: PB1\nvbus_adc_peripheral: adc1",
        );
        let cfg = parse_barefoc_cfg(&explicit).expect("Explicit ADC override");
        assert_eq!(cfg.board.vbus_adc_peripheral.as_deref(), Some("ADC1"));

        let invalid = SAMPLE_MINIATA_CFG.replace(
            "mcu: stm32h503kbu6",
            "mcu: stm32h503kbu6\nvbus_adc_pin: PA15",
        );
        let err = parse_barefoc_cfg(&invalid).unwrap_err();
        assert!(err.contains("no ADC capability"), "got: {err}");
    }

    #[cfg(feature = "foc")]
    #[test]
    fn communication_peripheral_disambiguates_by_protocol_and_mcu() {
        let i3c = SAMPLE_MINIATA_CFG.replace(
            MINIATA_UART_BLOCK,
            "[communication host_bus]\nprotocol: i3c\nbootloader: true\nscl_pin: PB3\nsda_pin: PB4\nbitrate: 1000000\naddress: 0x40",
        );
        let cfg = parse_barefoc_cfg(&i3c).expect("I3C bus config");
        assert_eq!(cfg.communication["host_bus"].peripheral.as_deref(), Some("I3C2"));

        let i2c = SAMPLE_MINIATA_CFG.replace(
            MINIATA_UART_BLOCK,
            "[communication host_bus]\nprotocol: i2c\nbootloader: true\nscl_pin: PB3\nsda_pin: PB4\naddress: 0x40",
        );
        let cfg = parse_barefoc_cfg(&i2c).expect("I2C bus config");
        assert_eq!(cfg.communication["host_bus"].peripheral.as_deref(), Some("I2C2"));

        let rp = SAMPLE_MINIATA_CFG
            .replace("mcu: stm32h503kbu6", "mcu: rp2350")
            .replace("[sensor motor]\ntype: mt6701_ssi\nbus: SPI2", "[sensor motor]\ntype: virtual")
            .replace(
                MINIATA_UART_BLOCK,
                "[communication console_link]\nprotocol: uart\nbootloader: true\ntx_pin: GP0\nrx_pin: GP1\nbitrate: 250000",
            );
        let cfg = parse_barefoc_cfg(&rp).expect("RP2350 UART config");
        assert_eq!(
            cfg.communication["console_link"].peripheral.as_deref(),
            Some("UART0")
        );
    }

    #[cfg(feature = "foc")]
    #[test]
    fn uart_four_modes_parse_and_validate() {
        // 1. uart-multibus: two-wire split with tx_pin + rx_pin
        let mb = SAMPLE_MINIATA_CFG.replace(
            MINIATA_UART_BLOCK,
            "[communication host_bus]\nprotocol: uart-multibus\nbootloader: true\nperipheral: USART1\ntx_pin: PB6\nrx_pin: PB7\nbitrate: 115200\naddress: 0x40",
        );
        let cfg = parse_barefoc_cfg(&mb).expect("UART Multibus config");
        let port = &cfg.communication["host_bus"];
        assert_eq!(port.protocol, "uart-multibus");
        assert_eq!(port.peripheral.as_deref(), Some("USART1"));
        assert_eq!(port.tx_pin.as_ref().map(|p| p.as_pin_name()), Some("PB6"));
        assert_eq!(port.rx_pin.as_ref().map(|p| p.as_pin_name()), Some("PB7"));
        assert!(port.pins().iter().any(|(f, _)| *f == "tx_pin"));
        assert!(port.pins().iter().any(|(f, _)| *f == "rx_pin"));
        let code = crate::codegen::generate_bsp_rust_code(&cfg);
        assert!(code.contains("COMM_UART_WIRE_MODE: u8 = 0;"), "got: {code}");

        // Legacy down_pin/up_pin rejected.
        let legacy = SAMPLE_MINIATA_CFG.replace(
            MINIATA_UART_BLOCK,
            "[communication host_bus]\nprotocol: uart-multibus\nbootloader: true\ndown_pin: PB7\nup_pin: PB6\nbitrate: 115200",
        );
        assert!(parse_barefoc_cfg(&legacy).is_err(), "legacy down_pin/up_pin must be rejected");

        // Missing rx_pin on uart-multibus is rejected.
        let missing = SAMPLE_MINIATA_CFG.replace(
            MINIATA_UART_BLOCK,
            "[communication host_bus]\nprotocol: uart-multibus\nbootloader: true\ntx_pin: PB6\nbitrate: 115200",
        );
        let err = parse_barefoc_cfg(&missing).unwrap_err();
        assert!(err.contains("rx_pin"), "got: {err}");

        // uart-multibus rejects de_pin and data_pin.
        let bad_de = SAMPLE_MINIATA_CFG.replace(
            MINIATA_UART_BLOCK,
            "[communication host_bus]\nprotocol: uart-multibus\nbootloader: true\ntx_pin: PB6\nrx_pin: PB7\nde_pin: PA12\nbitrate: 115200",
        );
        assert!(parse_barefoc_cfg(&bad_de).unwrap_err().contains("de_pin"));

        // 2. uart-single-wire HDSEL via data_pin
        let hdsel = SAMPLE_MINIATA_CFG.replace(
            MINIATA_UART_BLOCK,
            "[communication host_bus]\nprotocol: uart-single-wire\nbootloader: true\nperipheral: USART1\ndata_pin: PB6\nbitrate: 250000\naddress: 0x40",
        );
        let cfg = parse_barefoc_cfg(&hdsel).expect("single-wire HDSEL config");
        let port = &cfg.communication["host_bus"];
        assert_eq!(port.data_pin.as_ref().map(|p| p.as_pin_name()), Some("PB6"));
        assert!(port.pins().iter().any(|(f, _)| *f == "data_pin"));
        let code = crate::codegen::generate_bsp_rust_code(&cfg);
        assert!(code.contains("PIN_COMM_DATA"), "missing PIN_COMM_DATA");
        assert!(code.contains("COMM_UART_WIRE_MODE: u8 = 1;"));

        // 3. uart-single-wire tied via tx_pin + rx_pin
        let tied = SAMPLE_MINIATA_CFG.replace(
            MINIATA_UART_BLOCK,
            "[communication host_bus]\nprotocol: uart-single-wire\nbootloader: true\nperipheral: USART1\ntx_pin: PB6\nrx_pin: PB7\nbitrate: 250000",
        );
        let cfg = parse_barefoc_cfg(&tied).expect("single-wire tied config");
        let code = crate::codegen::generate_bsp_rust_code(&cfg);
        assert!(code.contains("COMM_UART_WIRE_MODE: u8 = 2;"));

        // Invalid single-wire combinations rejected.
        let both = SAMPLE_MINIATA_CFG.replace(
            MINIATA_UART_BLOCK,
            "[communication host_bus]\nprotocol: uart-single-wire\nbootloader: true\ndata_pin: PB6\ntx_pin: PB6\nrx_pin: PB7\nbitrate: 250000",
        );
        assert!(parse_barefoc_cfg(&both).unwrap_err().contains("not both"));

        let sw_de = SAMPLE_MINIATA_CFG.replace(
            MINIATA_UART_BLOCK,
            "[communication host_bus]\nprotocol: uart-single-wire\nbootloader: true\ndata_pin: PB6\nde_pin: PA12\nbitrate: 250000",
        );
        assert!(parse_barefoc_cfg(&sw_de).unwrap_err().contains("de_pin"));

        let sw_none = SAMPLE_MINIATA_CFG.replace(
            MINIATA_UART_BLOCK,
            "[communication host_bus]\nprotocol: uart-single-wire\nbootloader: true\nbitrate: 250000",
        );
        assert!(parse_barefoc_cfg(&sw_none).unwrap_err().contains("data_pin"));

        // 4. rs485 explicit protocol
        let rs485 = SAMPLE_MINIATA_CFG.replace(
            MINIATA_UART_BLOCK,
            "[communication host_bus]\nprotocol: rs485\nbootloader: true\nperipheral: USART1\ntx_pin: PA9\nrx_pin: PA10\nde_pin: !PA12\nbitrate: 115200\naddress: 0x40",
        );
        let cfg = parse_barefoc_cfg(&rs485).expect("RS-485 config");
        let port = &cfg.communication["host_bus"];
        assert_eq!(port.tx_pin.as_ref().map(|p| p.as_pin_name()), Some("PA9"));
        assert_eq!(port.rx_pin.as_ref().map(|p| p.as_pin_name()), Some("PA10"));
        let de = port.de_pin.as_ref().expect("de_pin parsed");
        assert_eq!(de.as_pin_name(), "PA12");
        assert!(de.inverted, "! modifier must parse as active-low");
        assert!(port.pins().iter().any(|(f, _)| *f == "de_pin"));
        let code = crate::codegen::generate_bsp_rust_code(&cfg);
        assert!(code.contains("PIN_COMM_DE"), "missing de_pin codegen");
        assert!(code.contains("COMM_UART_WIRE_MODE: u8 = 3;"));

        // rs485 without de_pin is rejected.
        let missing_de = SAMPLE_MINIATA_CFG.replace(
            MINIATA_UART_BLOCK,
            "[communication host_bus]\nprotocol: rs485\nbootloader: true\ntx_pin: PA9\nrx_pin: PA10\nbitrate: 115200",
        );
        assert!(parse_barefoc_cfg(&missing_de).unwrap_err().contains("de_pin"));

        // Default bitrates for new protocols.
        assert_eq!(crate::schema::board::default_comm_bitrate("uart-single-wire"), 250_000);
        assert_eq!(crate::schema::board::default_comm_bitrate("rs485"), 250_000);
    }

    #[cfg(feature = "foc")]
    #[test]
    fn dynamic_comm_irqs_follow_resolved_peripheral() {
        let cfg_str = SAMPLE_MINIATA_CFG.replace(
            MINIATA_UART_BLOCK,
            "[communication host_bus]\nprotocol: i2c\nbootloader: true\nscl_pin: PB3\nsda_pin: PB4\naddress: 0x40",
        );
        let cfg = parse_barefoc_cfg(&cfg_str).expect("I2C2 config");
        let code = crate::codegen::generate_bsp_rust_code(&cfg);
        assert!(code.contains("bind_interrupts!"), "missing dynamic CommIrqs");
        assert!(code.contains("I2C2_EV"), "missing I2C2 interrupt binding");
        assert!(code.contains("I2C2_ER"), "missing I2C2 error interrupt binding");
    }

    #[cfg(feature = "foc")]
    #[test]
    fn strict_sensor_bus_validation_rejects_typos() {
        let typo = SAMPLE_MINIATA_CFG.replace("bus: SPI2", "bus: I2C9_TYPO");
        let err = parse_barefoc_cfg(&typo).unwrap_err();
        assert!(err.contains("unknown bus"), "got: {err}");
    }

    #[cfg(feature = "foc")]
    #[test]
    fn missing_protocol_is_rejected_by_both_parsers() {
        let no_protocol = SAMPLE_MINIATA_CFG.replace(MINIATA_UART_BLOCK, "[communication host_bus]\nbootloader: true\ntx_pin: PB6\nrx_pin: PB7\nbitrate: 250000");
        let err = parse_barefoc_cfg(&no_protocol).unwrap_err();
        assert!(err.contains("'protocol' is required"), "got: {err}");
        let err2 = parse_bareboot_cfg(&no_protocol).unwrap_err();
        assert!(err2.contains("'protocol' is required"), "got: {err2}");
    }

    #[test]
    fn reject_duplicate_status_indicator_pins() {
        let dup_leds = r#"
[board]
mcu: stm32h503kbu6
universal_led: !PA1
comm_led: PA1
"#;
        let err = parse_bareboot_cfg(dup_leds).unwrap_err();
        assert!(err.contains("Pin conflict"), "got: {err}");

        let conflict_comm = r#"
[board]
mcu: stm32h503kbu6
comm_led: PB3

[communication host]
protocol: i2c
peripheral: I2C2
scl_pin: PB3
sda_pin: PB4
"#;
        let err2 = parse_bareboot_cfg(conflict_comm).unwrap_err();
        assert!(err2.contains("Pin conflict"), "got: {err2}");
    }

    #[cfg(feature = "foc")]
    #[test]
    fn warning_led_standalone_and_shared_with_power_led() {
        let shared = r#"
[board]
mcu: stm32h503kbu6
power_led: PC14
warning_led: PC14
comm_led: PB8

[communication host]
protocol: uart
peripheral: USART1
tx_pin: PB6
rx_pin: PB7
bitrate: 250000

[safety]
max_voltage: 12.6

[motor_driver]
type: drv8311
pwm_pin: PB5, PA9, PA8
en_pin: PB1, PB0, PA7

[sensor s0]
type: mt6701_ssi
bus: SPI2
clk_pin: PA12
data_pin: PA15
cs_pin: !PA11
"#;
        let cfg = parse_barefoc_cfg(shared).expect("shared power_led + warning_led should parse");
        assert!(cfg.board.warning_shares_power_led());

        let code = crate::codegen::generate_bsp_rust_code(&cfg);
        assert!(code.contains("pub const WARNING_SHARES_POWER_LED: bool = true;"));
        assert!(!code.contains("pub warning_led: Peri"));
        assert!(code.contains("pub power_led: Peri"));

        let mismatched = shared.replace("warning_led: PC14", "warning_led: !PC14");
        let err = parse_barefoc_cfg(&mismatched).unwrap_err();
        assert!(err.contains("mismatched polarity"), "got: {err}");

        let conflict_comm = shared.replace("warning_led: PC14", "warning_led: PB8");
        let err2 = parse_barefoc_cfg(&conflict_comm).unwrap_err();
        assert!(err2.contains("Pin conflict"), "got: {err2}");
    }

    #[cfg(feature = "foc")]
    #[test]
    fn safety_calib_limits_defaults_and_validation() {
        let base_cfg = r#"
[board]
name: test-board
mcu: stm32h503kbu6

[communication host_bus]
protocol: i2c
peripheral: I2C2
scl_pin: PB3
sda_pin: PB4
address: 0x40

[communication sensor_bus]
protocol: i2c
role: master
scl_pin: PB6
sda_pin: PB7

[safety]
max_voltage: 6.0
max_current: 2.0

[defaults]
voltage_limit: 5.0
current_limit: 1.0

[motor_driver]
type: drv8411a
high_pwm_pin: PA9
low_pwm_pin: PB0

[sensor s0]
type: tmag5273
bus: sensor_bus
motor: 0
"#;
        let parsed = parse_barefoc_cfg(base_cfg).unwrap();
        assert!((parsed.safety.calib_max_current_a - 0.20).abs() < 1e-6);
        assert!((parsed.safety.calib_max_voltage_v - 4.2).abs() < 1e-6);

        let low_rail_cfg = base_cfg.replace("max_voltage: 6.0", "max_voltage: 5.0");
        let parsed_low_rail = parse_barefoc_cfg(&low_rail_cfg).unwrap();
        assert!((parsed_low_rail.safety.calib_max_voltage_v - 4.0).abs() < 1e-6);

        let explicit_cfg = format!(
            "{}\n",
            base_cfg.replace(
                "max_current: 2.0",
                "max_current: 2.0\ncalib_max_current: 0.45\ncalib_max_voltage: 3.8"
            )
        );
        let parsed_explicit = parse_barefoc_cfg(&explicit_cfg).unwrap();
        assert!((parsed_explicit.safety.calib_max_current_a - 0.45).abs() < 1e-6);
        assert!((parsed_explicit.safety.calib_max_voltage_v - 3.8).abs() < 1e-6);

        let bad_cur_cfg = base_cfg.replace(
            "max_current: 2.0",
            "max_current: 2.0\ncalib_max_current: 2.5",
        );
        let err_cur = parse_barefoc_cfg(&bad_cur_cfg).unwrap_err();
        assert!(err_cur.contains("calib_max_current"), "got: {err_cur}");

        let bad_volt_cfg = base_cfg.replace(
            "max_voltage: 6.0",
            "max_voltage: 6.0\ncalib_max_voltage: 7.0",
        );
        let err_volt = parse_barefoc_cfg(&bad_volt_cfg).unwrap_err();
        assert!(err_volt.contains("calib_max_voltage"), "got: {err_volt}");
    }

    #[cfg(feature = "foc")]
    #[test]
    fn parse_sensorless_bemf_and_synthesize_bareboot() {
        let cfg_str = r#"
[board]
name: miniata-stm32h5
mcu: stm32h503kbu6
warning_led: PC14
comm_led: PB8

[communication host_bus]
protocol: uart
bootloader: true
tx_pin: PB6
rx_pin: PB7
bitrate: 250000

[safety]
max_voltage: 12.6

[motor_driver]
type: drv8311
pwm_pin: PB5, PA9, PA8
en_pin: PB1, PB0, PA7
sleep_pin: PB15
fault_pin: ^!PB12

[sensor motor]
type: sensorless_bemf
common_pin: PA0
phase_pins: PA1, PA2, PA3
bemf_divider_gain: 11.0
sine_start_mode: current
start_voltage_vf: 1.4
start_current_if: 1.0
changeover_elec_velocity: 250.0
reentry_elec_velocity: 180.0
timing_advance_deg: 5.0
blanking_fraction: 0.25
filter_samples: 3
bemf_timeout_us: 25000
"#;
        let parsed = parse_barefoc_cfg(cfg_str).expect("sensorless_bemf cfg should parse");
        let motor_sensor = parsed.sensor.get("motor").expect("motor sensor slot");
        assert_eq!(motor_sensor.active_type(), "sensorless_bemf");
        assert_eq!(motor_sensor.phase_pins.len(), 3);
        assert_eq!(motor_sensor.sine_start_mode.as_deref(), Some("current"));
        assert!((motor_sensor.bemf_divider_gain.unwrap() - 11.0).abs() < 1e-6);

        let boot_cfg = parsed.to_bareboot_cfg_config();
        assert_eq!(boot_cfg.board.mcu, "stm32h503kbu6");
        assert!(boot_cfg.communication.contains_key("host_bus"));
        assert!(!boot_cfg.board.initial_pins.is_empty());
    }

    #[cfg(feature = "foc")]
    #[test]
    fn parse_sensorless_ortega_and_hfi_configs() {
        let cfg_str = r#"
[board]
name: microspora-stm32g4
mcu: stm32g431cbu6
vbus_adc_pin: PB11
vbus_divider_scale: 11.0

[communication host_bus]
protocol: can
tx_pin: PB9
rx_pin: PB8
bitrate: 1000000

[safety]
max_voltage: 24.0
max_current: 8.0

[motor_driver]
type: drv8316
high_pwm_pin: PA10, PA9, PA8
low_pwm_pin: PB15, PB14, PB13
cs_pin: !PC4

[sensor motor]
type: sensorless_hfi
r_eff: 0.25
v_dead: 0.10
l_d: 0.000118
l_q: 0.000122
lambda_m: 0.012
hfi_v: 1.5
hfi_angle_deg: 45.0
fi_id_bias: 0.5
pwm_freq_hz: 32000
max_mod_index: 0.90
"#;
        let parsed = parse_barefoc_cfg(cfg_str).expect("sensorless_hfi cfg should parse");
        let s = parsed.sensor.get("motor").expect("motor sensor");
        assert_eq!(s.active_type(), "sensorless_hfi");
        assert_eq!(s.pwm_freq_hz, Some(32_000));
        assert!((s.hfi_angle_deg.unwrap() - 45.0).abs() < 1e-6);

        let ortega_cfg = cfg_str.replace("type: sensorless_hfi", "type: sensorless_ortega");
        let parsed_ortega = parse_barefoc_cfg(&ortega_cfg).expect("sensorless_ortega should parse");
        assert_eq!(
            parsed_ortega.sensor.get("motor").unwrap().active_type(),
            "sensorless_ortega"
        );
    }

    #[cfg(feature = "foc")]
    const HYBRID_CFG: &str = r#"
[board]
name: hybrid-test
mcu: stm32g431cb

[communication sensor_bus]
protocol: i2c
role: master
scl_pin: PB8
sda_pin: PB9

[safety]
max_voltage: 12.0

[motor_driver dc0]
type: drv8411a
topology: h_bridge
high_pwm_pin: PA6
low_pwm_pin: PB6
sleep_pin: !PB15
fault_pin: ^PA3

[motor_driver bldc0]
type: drv8311
topology: half_bridge
pwm_pin: PA8, PA9, PA10
sleep_pin: !PB15
fault_pin: ^PA3

[kinematics arm]
type: 2dof
motors: dc0, bldc0

[sensor s0]
type: tmag5273
bus: sensor_bus
"#;

    /// REQ-1 + REQ-4: hybrid DC + BLDC board with symbolic `[kinematics]` motor refs,
    /// shared `sleep_pin` / `fault_pin`, per-slot peripherals, and per-bus sensor structs.
    #[cfg(feature = "foc")]
    #[test]
    fn symbolic_kinematics_and_hybrid_board_parse() {
        let cfg = parse_barefoc_cfg(HYBRID_CFG).expect("hybrid cfg should parse");

        // Symbolic refs resolve to declaration-order slot channel indices.
        assert_eq!(cfg.kinematics["arm"].motors, vec![0, 1]);
        assert_eq!(cfg.kinematics_coupling_mask, 0x01);
        assert_eq!(cfg.kinematics_sensor_map, [0, 1, 2, 3]);

        let generated = crate::codegen::generate_bsp_rust_code(&cfg);
        assert!(generated.contains("motors: &[0, 1]"), "KINEMATICS_JOINTS motors");

        // Per-slot peripherals for both topologies.
        assert!(generated.contains("pub struct DriverSlot0Peripherals"));
        assert!(generated.contains("pub struct DriverSlot1Peripherals"));
        assert!(generated.contains("pub ch0_in1: Peri<'static, peripherals::PA6>"));
        assert!(generated.contains("pub type Slot1Timer = peripherals::TIM1;"));
        assert!(generated.contains("pub timer: Peri<'static, Slot1Timer>"));

        // Shared sleep pin is emitted exactly once in SharedDriverPins,
        // with SharedEnableHandle bits 0x01 / 0x02 per sharing slot.
        assert!(generated.contains("pub struct SharedDriverPins"));
        assert!(generated.contains("pub sleep_0: Peri<'static, peripherals::PB15>"));
        assert!(generated.contains("SHARED_SLEEP_HANDLE_BITS: [u8; 2] = [1, 2"));
        assert_eq!(
            generated.match_indices("shared_sleep_idx: Some(0)").count(),
            2,
            "both slots share sleep group 0 in DRIVER_SLOT_METAS"
        );
        // fault_pin is handed off to the EXTI-owned struct, not the slot/shared pins.
        assert!(generated.contains("pub struct FaultPinPeripherals"));
        assert!(generated.contains("pub pin: Peri<'static, peripherals::PA3>"));
        assert!(generated.contains("pub exti: Peri<'static, peripherals::EXTI3>"));
        // Shared pins must not be duplicated into per-slot structs.
        assert!(!generated.contains("pub sleep: Peri"));
        assert!(!generated.contains("pub fault: Peri"));

        // Aggregate BoardPeripherals + build_motor_channels! constructor.
        assert!(generated.contains("pub struct BoardPeripherals"));
        assert!(generated.contains("macro_rules! take_board_peripherals"));
        assert!(generated.contains("macro_rules! build_motor_channels"));

        // Per-bus sensor peripherals for the declared I2C bus.
        assert!(generated.contains("pub struct I2cSensorBus0Peripherals"));
        assert!(generated.contains("macro_rules! take_i2c_sensor_bus0_peripherals"));
        assert!(generated.contains("pub scl: Peri<'static, peripherals::PB8>"));
        assert!(generated.contains("pub sda: Peri<'static, peripherals::PB9>"));
    }

    /// REQ-1: `<name>:<ch>` channel selectors and bare driver names resolve numerically;
    /// numeric indices keep working.
    #[cfg(feature = "foc")]
    #[test]
    fn kinematics_channel_selector_and_numeric_refs() {
        let cfg_str = r#"
[board]
name: quad-test
mcu: stm32h503kbu6

[safety]
max_voltage: 12.0

[motor_driver quad]
type: generic_2pwm
topology: h_bridge
high_pwm_pin: PA9, PA8
low_pwm_pin: PB0, PB15

[motor_driver aux]
type: generic_1pwm
topology: h_bridge
pwm_pin: PA6
dir_pin: PA7

[kinematics base]
type: 1dof
motor: quad:1

[kinematics grip]
type: 2dof
motors: quad:0, aux

[sensor s0]
type: virtual
"#;
        let cfg = parse_barefoc_cfg(cfg_str).expect("channel selector cfg");
        assert_eq!(cfg.kinematics["base"].motor, Some(1));
        assert_eq!(cfg.kinematics["grip"].motors, vec![0, 2]);

        let unknown = cfg_str.replace("motor: quad:1", "motor: nosuch");
        let err = parse_barefoc_cfg(&unknown).unwrap_err();
        assert!(err.contains("unknown [motor_driver nosuch]"), "got: {err}");

        let bad_ch = cfg_str.replace("motor: quad:1", "motor: quad:2");
        let err2 = parse_barefoc_cfg(&bad_ch).unwrap_err();
        assert!(err2.contains("selects channel 2"), "got: {err2}");
    }

    /// REQ-2 (conflict): a `sleep_pin` polarity mismatch across `[motor_driver]` blocks
    /// must fail parsing with a clear error.
    #[cfg(feature = "foc")]
    #[test]
    fn reject_shared_sleep_pin_polarity_mismatch() {
        let inverted_mismatch = HYBRID_CFG.replace(
            "pwm_pin: PA8, PA9, PA10\nsleep_pin: !PB15",
            "pwm_pin: PA8, PA9, PA10\nsleep_pin: PB15",
        );
        let err = parse_barefoc_cfg(&inverted_mismatch).unwrap_err();
        assert!(err.contains("mismatched polarity/pull"), "got: {err}");
        assert!(err.contains("sleep_pin"), "got: {err}");

        let pull_mismatch = HYBRID_CFG.replace(
            "pwm_pin: PA8, PA9, PA10\nsleep_pin: !PB15",
            "pwm_pin: PA8, PA9, PA10\nsleep_pin: ^!PB15",
        );
        let err2 = parse_barefoc_cfg(&pull_mismatch).unwrap_err();
        assert!(err2.contains("mismatched polarity/pull"), "got: {err2}");
    }

    /// REQ-2: PWM, ADC, and SPI CS pins must remain strictly unique across all
    /// `[motor_driver]` blocks.
    #[cfg(feature = "foc")]
    #[test]
    fn reject_duplicate_pwm_pin_across_drivers() {
        let dup_pwm = HYBRID_CFG.replace("pwm_pin: PA8, PA9, PA10", "pwm_pin: PA8, PA9, PA6");
        let dup_pwm = dup_pwm;
        let err = parse_barefoc_cfg(&dup_pwm).unwrap_err();
        assert!(err.contains("PWM, ADC, and CS pins must be unique"), "got: {err}");
    }

    /// REQ-2: shared driver-level `en_pin` (`en_pin.len() == 1`) with matching polarity
    /// parses and is emitted once in `SharedDriverPins`.
    #[cfg(feature = "foc")]
    #[test]
    fn shared_driver_level_en_pin_deduplicated() {
        let cfg_str = r#"
[board]
name: shared-en
mcu: stm32h503kbu6

[safety]
max_voltage: 12.0

[motor_driver a]
type: generic_1pwm
topology: h_bridge
pwm_pin: PA9
dir_pin: PA7
en_pin: PC13

[motor_driver b]
type: generic_1pwm
topology: h_bridge
pwm_pin: PA8
dir_pin: PB5
en_pin: PC13

[sensor s0]
type: virtual
"#;
        let cfg = parse_barefoc_cfg(cfg_str).expect("shared driver-level en_pin");
        let groups = cfg.shared_driver_pins();
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].kind, crate::schema::board::SharedPinKind::Enable);
        assert_eq!(groups[0].slots, vec![0, 1]);

        let generated = crate::codegen::generate_bsp_rust_code(&cfg);
        assert!(generated.contains("pub en_0: Peri<'static, peripherals::PC13>"));
        assert!(!generated.contains("pub en: Peri"), "en must not be duplicated per slot");
    }

    /// REQ-3: two `[motor_driver]` blocks mapping different pins onto the same
    /// `(TIM3, CH1)` must be rejected with a timer-channel conflict error.
    #[cfg(feature = "foc")]
    #[test]
    fn reject_cross_driver_timer_channel_conflict() {
        let cfg_str = r#"
[board]
name: conflict-test
mcu: stm32h503kbu6

[safety]
max_voltage: 12.0

[motor_driver a]
type: generic_2pwm
topology: h_bridge
high_pwm_pin: PA6
low_pwm_pin: PA7

[motor_driver b]
type: generic_2pwm
topology: h_bridge
high_pwm_pin: PB4
low_pwm_pin: PB5

[sensor s0]
type: virtual
"#;
        let err = parse_barefoc_cfg(cfg_str).unwrap_err();
        assert!(err.contains("Timer-channel conflict"), "got: {err}");
        assert!(err.contains("TIM3"), "got: {err}");
        assert!(err.contains("motor_driver.a"), "got: {err}");
        assert!(err.contains("motor_driver.b"), "got: {err}");

        // Same board with disjoint timer channels parses cleanly.
        let fixed = cfg_str.replace(
            "high_pwm_pin: PB4\nlow_pwm_pin: PB5",
            "high_pwm_pin: PA8\nlow_pwm_pin: PB15",
        );
        parse_barefoc_cfg(&fixed).expect("disjoint timer channels should parse");
    }
    #[cfg(feature = "foc")]
    const SENSOR_DMA_CFG: &str = r#"
[board]
name: sensor-dma-test
mcu: stm32g431cb

[safety]
max_voltage: 12.0

[communication sensor_bus]
protocol: i2c
role: master
scl_pin: PB8
sda_pin: PB9
tx_dma: DMA1_CH1
rx_dma: DMA1_CH2
irq: I2C1_EV

[motor_driver m0]
type: drv8411a
topology: h_bridge
high_pwm_pin: PA8
low_pwm_pin: PB15

[sensor s0]
type: tmag5273
bus: sensor_bus
"#;

    /// Task 1.3: optional DMA/IRQ keys are parsed and emitted only when present.
    #[cfg(feature = "foc")]
    #[test]
    fn sensor_bus_dma_fields_are_optional_and_emitted() {
        let cfg = parse_barefoc_cfg(SENSOR_DMA_CFG).expect("dma sensor cfg should parse");
        let port = &cfg.communication["sensor_bus"];
        assert_eq!(port.tx_dma.as_deref(), Some("DMA1_CH1"));
        assert_eq!(port.rx_dma.as_deref(), Some("DMA1_CH2"));
        assert_eq!(port.irq.as_deref(), Some("I2C1_EV"));

        let generated = crate::codegen::generate_bsp_rust_code(&cfg);
        assert!(generated.contains("pub tx_dma: Peri<'static, peripherals::DMA1_CH1>"));
        assert!(generated.contains("pub rx_dma: Peri<'static, peripherals::DMA1_CH2>"));
        assert!(generated.contains("SensorBus0Irqs"));

        // A board without the keys generates exactly the blocking struct.
        let blocking = parse_barefoc_cfg(HYBRID_CFG).expect("hybrid cfg should parse");
        let generated_blocking = crate::codegen::generate_bsp_rust_code(&blocking);
        assert!(!generated_blocking.contains("tx_dma"));
        assert!(!generated_blocking.contains("rx_dma"));
        assert!(!generated_blocking.contains("SensorBus0Irqs"));
    }

    /// Task 1.3: DMA channel conflicts are rejected.
    #[cfg(feature = "foc")]
    #[test]
    fn sensor_bus_dma_conflicts_are_rejected() {
        // Same channel for tx and rx on one port.
        let same = SENSOR_DMA_CFG.replace("rx_dma: DMA1_CH2", "rx_dma: DMA1_CH1");
        let err = parse_barefoc_cfg(&same).unwrap_err();
        assert!(err.contains("tx_dma and rx_dma must be different"), "got: {err}");

        // Shared channel across two communication ports.
        let shared = SENSOR_DMA_CFG.replace(
            "[sensor s0]",
            "[communication other_bus]\nprotocol: spi\nrole: master\nsck_pin: PA5\nmiso_pin: PA6\ntx_dma: DMA1_CH1\n\n[sensor s0]",
        );
        let err = parse_barefoc_cfg(&shared).unwrap_err();
        assert!(err.contains("DMA conflict"), "got: {err}");
        assert!(err.contains("DMA1_CH1"), "got: {err}");
    }

    #[cfg(feature = "foc")]
    #[test]
    fn aux_sensor_valid_i2c_and_spi_parse_and_codegen() {
        let cfg_str = format!(
            r#"{SAMPLE_MINIATA_CFG}
[communication aux_i2c]
protocol: i2c
role: master
peripheral: I2C1
scl_pin: PB8
sda_pin: PB9

[aux_sensor imu]
kind: imu6
driver: lsm6dsv
bus: aux_i2c
address: 0x6A
int_pin: PA2
rate_hz: 240
accel_range_g: 4
gyro_range_dps: 1000
tap_enable: true

[aux_sensor mag]
kind: mag3
driver: tmag5273
bus: aux_i2c
address: 0x35
rate_hz: 100

[aux_sensor accel]
kind: accel3
driver: stk8328
bus: SPI1
role: foc
allow_shared_foc: true
cs_pin: PA4
rate_hz: 250
"#
        );

        let cfg = parse_barefoc_cfg(&cfg_str).expect("valid aux_sensor config should parse");
        assert_eq!(cfg.aux_sensor.len(), 3);

        let imu = &cfg.aux_sensor["imu"];
        assert_eq!(imu.kind, "imu6");
        assert_eq!(imu.driver, "lsm6dsv");
        assert_eq!(imu.bus, "aux_i2c");
        assert_eq!(imu.role, "aux");
        assert!(!imu.allow_shared_foc);
        assert_eq!(imu.address, Some(0x6A));
        assert_eq!(imu.rate_hz, 240);
        assert_eq!(imu.effective_accel_range_g(), 4);
        assert_eq!(imu.effective_gyro_range_dps(), 1000);
        assert!(imu.tap_enable);

        let accel = &cfg.aux_sensor["accel"];
        assert_eq!(accel.role, "foc");
        assert!(accel.allow_shared_foc);
        assert_eq!(accel.cs_pin.as_ref().unwrap().pin, "PA4");
        assert_eq!(accel.effective_accel_range_g(), 8);
        assert_eq!(accel.effective_gyro_range_dps(), 500);

        let serialized = serialize_barefoc_cfg(&cfg).expect("serialize aux_sensor cfg");
        assert!(serialized.contains("[aux_sensor imu]"));
        let reloaded = parse_barefoc_cfg(&serialized).expect("reload serialized aux_sensor cfg");
        assert_eq!(cfg.aux_sensor, reloaded.aux_sensor);

        let code = crate::codegen::generate_bsp_rust_code(&cfg);
        assert!(code.contains("pub const AUX_SENSORS: &[AuxSensorConfig] = &["));
        assert!(code.contains("pub const N_AUX_SENSORS: usize = 3;"));
        assert!(code.contains("driver: \"lsm6dsv\""));
        assert!(code.contains("role: AuxSensorRole::Foc, allow_shared_foc: true"));
        assert!(code.contains("address: Some(0x6A)"));

        // Existing boards without [aux_sensor] emit an empty slice.
        let base = parse_barefoc_cfg(SAMPLE_MINIATA_CFG).expect("base cfg");
        let base_code = crate::codegen::generate_bsp_rust_code(&base);
        assert!(base_code.contains("pub const AUX_SENSORS: &[AuxSensorConfig] = &[\n];"));
        assert!(base_code.contains("pub const N_AUX_SENSORS: usize = 0;"));
    }

    #[cfg(feature = "foc")]
    #[test]
    fn aux_sensor_validation_rejects_misconfigurations() {
        // 1. role: foc without allow_shared_foc: true
        let foc_no_opt_in = format!(
            r#"{SAMPLE_MINIATA_CFG}
[aux_sensor imu]
kind: imu6
driver: lsm6dsv
bus: I2C1
role: foc
address: 0x6A
"#
        );
        let err = parse_barefoc_cfg(&foc_no_opt_in).unwrap_err();
        assert!(err.contains("allow_shared_foc"), "got: {err}");

        // 2. driver/kind mismatch
        let mismatch = format!(
            r#"{SAMPLE_MINIATA_CFG}
[aux_sensor imu]
kind: imu6
driver: stk8328
bus: I2C1
address: 0x18
"#
        );
        let err = parse_barefoc_cfg(&mismatch).unwrap_err();
        assert!(err.contains("requires kind 'accel3'"), "got: {err}");

        // 3. Duplicate (bus, address) collision on I2C
        let dup_addr = format!(
            r#"{SAMPLE_MINIATA_CFG}
[aux_sensor imu0]
kind: imu6
driver: lsm6dsv
bus: I2C1
address: 0x6A

[aux_sensor mag0]
kind: mag3
driver: tmag5273
bus: I2C1
address: 0x6A
"#
        );
        let err = parse_barefoc_cfg(&dup_addr).unwrap_err();
        assert!(err.contains("duplicate I2C address 0x6A"), "got: {err}");

        // 4. Missing address on I2C
        let no_addr = format!(
            r#"{SAMPLE_MINIATA_CFG}
[aux_sensor imu]
kind: imu6
driver: lsm6dsv
bus: I2C1
"#
        );
        let err = parse_barefoc_cfg(&no_addr).unwrap_err();
        assert!(err.contains("requires a 7-bit 'address'"), "got: {err}");

        // 5. Missing cs_pin on SPI
        let no_cs = format!(
            r#"{SAMPLE_MINIATA_CFG}
[aux_sensor imu]
kind: imu6
driver: lsm6dsv
bus: SPI1
"#
        );
        let err = parse_barefoc_cfg(&no_cs).unwrap_err();
        assert!(err.contains("requires 'cs_pin'"), "got: {err}");

        // 6. Address rejected on SPI
        let addr_on_spi = format!(
            r#"{SAMPLE_MINIATA_CFG}
[aux_sensor imu]
kind: imu6
driver: lsm6dsv
bus: SPI1
address: 0x6A
cs_pin: PA4
"#
        );
        let err = parse_barefoc_cfg(&addr_on_spi).unwrap_err();
        assert!(err.contains("must not specify 'address'"), "got: {err}");

        // 7. Duplicate cs_pin on SPI
        let dup_cs = format!(
            r#"{SAMPLE_MINIATA_CFG}
[aux_sensor imu]
kind: imu6
driver: lsm6dsv
bus: SPI1
cs_pin: PA4

[aux_sensor accel]
kind: accel3
driver: stk8328
bus: SPI1
cs_pin: PA4
"#
        );
        let err = parse_barefoc_cfg(&dup_cs).unwrap_err();
        assert!(err.contains("Pin conflict"), "got: {err}");

        // 8. rate_hz == 0 rejected
        let zero_rate = format!(
            r#"{SAMPLE_MINIATA_CFG}
[aux_sensor imu]
kind: imu6
driver: lsm6dsv
bus: I2C1
address: 0x6A
rate_hz: 0
"#
        );
        let err = parse_barefoc_cfg(&zero_rate).unwrap_err();
        assert!(err.contains("rate_hz"), "got: {err}");
    }
