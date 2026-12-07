//! Zero-GUI Board Support Package (BSP) schema, memory layout, and optional FOC codegen.

pub mod codegen;
pub mod driver_presets;
pub mod peripheral_solver;
pub mod schema;
#[cfg(feature = "foc")]
pub mod synthesis;
#[cfg(feature = "foc")]
pub mod timer_solver;

pub use codegen::generate_memory_x_from_layout;
pub use driver_presets::{
    fallback_capable_motor_mask, fallback_half_bridge_count, lookup_driver_preset,
    total_half_bridge_claim, DriverFirmwareImpl, DriverPreset, DRIVER_PRESETS,
};
#[cfg(feature = "foc")]
pub use codegen::{generate_bsp_rust_code, generate_memory_x, process_board_build, BUILD_RS_TEMPLATE};
pub use schema::{
    mcu_memory_defaults, parse_bareboot_cfg, parse_klipper_cfg_to_json, parse_runtime_cfg,
    runtime_profile_filename, serialize_bareboot_cfg, serialize_runtime_cfg,
    validate_board_compatibility, BarebootCfgConfig, BoardCompatibilityError, BoardInfo,
    BootloaderConfig, CommunicationPortConfig, McuMemoryDefaults, MemoryLayout, PinPull, PinSpec,
    RawMemoryLayout, ResolvedSafePin, RuntimeCalibrationCfg, RuntimeDefaultsCfg,
    RuntimeIdentityCfg, RuntimeKinematicsSlotCfg, RuntimeMotorSlotCfg, RuntimeProfileCfg,
    RuntimeSensorSlotCfg,
    SafePinSource,
};
#[cfg(feature = "foc")]
pub use schema::{parse_barefoc_cfg, serialize_barefoc_cfg, BarefocBoardConfig};
