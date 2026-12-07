use serde::{Deserialize, Serialize};
use super::board::{BoardInfo, BootloaderConfig};

/// and auto-derived from `board.mcu` + `bootloader`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq, Default)]
pub struct RawMemoryLayout {
    pub flash_origin: Option<u32>,
    pub flash_size: Option<u32>,
    pub ram_origin: Option<u32>,
    pub ram_size: Option<u32>,
    pub bootloader_origin: Option<u32>,
    pub bootloader_size: Option<u32>,
    pub app_origin: Option<u32>,
    pub app_size: Option<u32>,
    pub nvm_origin: Option<u32>,
    pub nvm_size: Option<u32>,
    pub page_size: Option<u32>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq, Default)]
pub struct MemoryLayout {
    pub flash_origin: u32,
    pub flash_size: u32,
    pub ram_origin: u32,
    pub ram_size: u32,
    pub bootloader_origin: Option<u32>,
    pub bootloader_size: Option<u32>,
    pub app_origin: u32,
    pub app_size: u32,
    pub nvm_origin: Option<u32>,
    pub nvm_size: Option<u32>,
    pub page_size: Option<u32>,
}

impl MemoryLayout {
    /// Derive default flash/RAM/bootloader/app/NVM layout from `board.mcu` and `bootloader`,
    /// applying any explicit `[memory]` overrides on top.
    pub fn derive(
        board: &BoardInfo,
        bootloader: &BootloaderConfig,
        overrides: &RawMemoryLayout,
    ) -> Self {
        let mcu_lower = board.mcu.to_ascii_lowercase();
        let (base_flash_origin, base_flash_size, base_ram_origin, base_ram_size, base_page_size) =
            if mcu_lower.starts_with("stm32h503") {
                (0x0800_0000u32, 131_072u32, 0x2000_0000u32, 32_768u32, 8_192u32)
            } else if mcu_lower.starts_with("stm32g431") {
                (0x0800_0000u32, 131_072u32, 0x2000_0000u32, 32_768u32, 2_048u32)
            } else if mcu_lower.starts_with("stm32g474") {
                (0x0800_0000u32, 524_288u32, 0x2000_0000u32, 131_072u32, 2_048u32)
            } else if mcu_lower.starts_with("stm32f405") || mcu_lower.starts_with("stm32f407") {
                (0x0800_0000u32, 1_048_576u32, 0x2000_0000u32, 131_072u32, 16_384u32)
            } else if mcu_lower.starts_with("stm32f446") {
                (0x0800_0000u32, 524_288u32, 0x2000_0000u32, 131_072u32, 16_384u32)
            } else if mcu_lower.starts_with("rp2350") {
                (0x1000_0000u32, 4_194_304u32, 0x2000_0000u32, 532_480u32, 4_096u32)
            } else if mcu_lower.starts_with("rp2040") {
                (0x1000_0000u32, 2_097_152u32, 0x2000_0000u32, 270_336u32, 4_096u32)
            } else if mcu_lower.starts_with("py32f072") {
                (0x0800_0000u32, 131_072u32, 0x2000_0000u32, 16_384u32, 4_096u32)
            } else if mcu_lower.starts_with("py32f403") {
                (0x0800_0000u32, 393_216u32, 0x2000_0000u32, 65_536u32, 4_096u32)
            } else if mcu_lower.starts_with("nrf52840") {
                // Nordic nRF52840: 1 MiB flash @ 0x0000_0000, 256 KiB SRAM,
                // 4 KiB NVMC pages.
                (0x0000_0000u32, 1_048_576u32, 0x2000_0000u32, 262_144u32, 4_096u32)
            } else {
                (0x0800_0000u32, 131_072u32, 0x2000_0000u32, 32_768u32, 2_048u32)
            };

        let flash_origin = overrides.flash_origin.unwrap_or(base_flash_origin);
        let flash_size = overrides.flash_size.unwrap_or(base_flash_size);
        let ram_origin = overrides.ram_origin.unwrap_or(base_ram_origin);
        let ram_size = overrides.ram_size.unwrap_or(base_ram_size);
        let page_size = overrides.page_size.or(Some(base_page_size));

        // nRF52840 reserve is the top two 4 KiB NVMC pages (8 KiB), matching
        // the bareBoot universal layout reserve for this target.
        let default_nvm_size = if mcu_lower.starts_with("nrf52840") {
            8_192u32
        } else {
            16_384u32
        };
        let default_commit_reserve = 8_192u32;

        let nvm_size = overrides.nvm_size.or(Some(default_nvm_size));
        let nvm_origin = overrides
            .nvm_origin
            .or_else(|| Some(flash_origin + flash_size - nvm_size.unwrap_or(0)));

        let (bootloader_origin, bootloader_size, app_origin, app_size) = if bootloader.enabled {
            let default_bl_size = if mcu_lower.starts_with("rp2")
                || mcu_lower.starts_with("nrf52")
            {
                32_768
            } else {
                16_384
            };
            let bl_origin = overrides.bootloader_origin.unwrap_or(flash_origin);
            let bl_size = overrides.bootloader_size.unwrap_or(default_bl_size);
            // Universal layout [bootloader][commit][app][reserve]: the commit
            // journal sits between bootloader and app. On RP2 it lives inside
            // the 32 KiB bootloader area, so no extra offset applies there.
            let commit_after = if mcu_lower.starts_with("rp2") { 0 } else { base_page_size };
            let commit_sub = if mcu_lower.starts_with("rp2") { default_commit_reserve } else { base_page_size };
            let app_orig = overrides.app_origin.unwrap_or(bl_origin + bl_size + commit_after);
            let app_sz = overrides.app_size.unwrap_or_else(|| {
                flash_size
                    .saturating_sub(bl_size)
                    .saturating_sub(commit_sub)
                    .saturating_sub(nvm_size.unwrap_or(0))
            });
            (Some(bl_origin), Some(bl_size), app_orig, app_sz)
        } else {
            let app_orig = overrides.app_origin.unwrap_or(flash_origin);
            let app_sz = overrides.app_size.unwrap_or_else(|| {
                flash_size
                    .saturating_sub(default_commit_reserve)
                    .saturating_sub(nvm_size.unwrap_or(0))
            });
            (overrides.bootloader_origin, overrides.bootloader_size, app_orig, app_sz)
        };

        Self {
            flash_origin,
            flash_size,
            ram_origin,
            ram_size,
            bootloader_origin,
            bootloader_size,
            app_origin,
            app_size,
            nvm_origin,
            nvm_size,
            page_size,
        }
    }
}
