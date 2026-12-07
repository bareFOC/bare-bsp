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

/// Per-MCU default physical memory geometry (the `bare-bsp` MCU default
/// table).
///
/// These defaults are the single source of truth for bare `mcu:` values in
/// `barefoc.cfg` / `bareboot.cfg`: [`MemoryLayout::derive`] applies explicit
/// `[memory]` overrides on top, and `bareConfig`'s memory inference reads
/// the same table instead of duplicating it. The derived layout follows the
/// universal BareBoot partition contract
/// (`bareBoot/crates/bareboot-partition`): `bootloader | commit journal |
/// application | reserve`, with the boot-loop guard at `RAM_END - 48` and
/// the soft-reset mailbox at `RAM_END - 32`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct McuMemoryDefaults {
    /// Flash base address (also the bootloader vector-table base).
    pub flash_origin: u32,
    /// Total flash size in bytes.
    pub flash_size: u32,
    /// SRAM base address.
    pub ram_origin: u32,
    /// Total SRAM size in bytes (physical).
    pub ram_size: u32,
    /// Erase-sector / page size; every flash region is aligned to it.
    pub page_size: u32,
    /// Default bootloader slot size in bytes.
    pub bootloader_size: u32,
    /// Default top-of-flash reserve (NVM) size in bytes.
    pub nvm_size: u32,
    /// `true` on RP2040/RP2350, where the commit journal occupies the last
    /// sector *inside* the bootloader area instead of sitting between the
    /// bootloader and the application.
    pub commit_inside_bootloader: bool,
}

impl McuMemoryDefaults {
    /// Application link address with a bootloader present:
    /// `flash_origin + bootloader_size + commit journal` (the journal term
    /// is zero when it lives inside the bootloader area, as on RP2 parts).
    pub fn app_origin_with_bootloader(&self) -> u32 {
        let commit_after = if self.commit_inside_bootloader {
            0
        } else {
            self.page_size
        };
        self.flash_origin + self.bootloader_size + commit_after
    }
}

/// Returns the default memory geometry for `mcu`, or `None` for a part with
/// no table row (derivation then falls back to a conservative STM32-shaped
/// geometry, while inference callers can report "unknown part").
pub fn mcu_memory_defaults(mcu: &str) -> Option<McuMemoryDefaults> {
    let mcu_lower = mcu.to_ascii_lowercase();
    let row = |flash_size: u32,
               ram_size: u32,
               page_size: u32,
               bootloader_size: u32,
               nvm_size: u32,
               commit_inside_bootloader: bool,
               flash_origin: u32| McuMemoryDefaults {
        flash_origin,
        flash_size,
        ram_origin: 0x2000_0000,
        ram_size,
        page_size,
        bootloader_size,
        nvm_size,
        commit_inside_bootloader,
    };
    if mcu_lower.starts_with("stm32h503") {
        // 128 KiB flash, 32 KiB SRAM, 8 KiB sectors; 16 KiB bootloader slot
        // (matches the bareboot-partition STM32H503 golden layout).
        Some(row(131_072, 32_768, 8_192, 16_384, 16_384, false, 0x0800_0000))
    } else if mcu_lower.starts_with("stm32g431") {
        Some(row(131_072, 32_768, 2_048, 16_384, 16_384, false, 0x0800_0000))
    } else if mcu_lower.starts_with("stm32g474") {
        Some(row(524_288, 131_072, 2_048, 16_384, 16_384, false, 0x0800_0000))
    } else if mcu_lower.starts_with("stm32f405") || mcu_lower.starts_with("stm32f407") {
        Some(row(1_048_576, 131_072, 16_384, 16_384, 16_384, false, 0x0800_0000))
    } else if mcu_lower.starts_with("stm32f446") {
        Some(row(524_288, 131_072, 16_384, 16_384, 16_384, false, 0x0800_0000))
    } else if mcu_lower.starts_with("rp2350") {
        Some(row(4_194_304, 532_480, 4_096, 32_768, 16_384, true, 0x1000_0000))
    } else if mcu_lower.starts_with("rp2040") {
        Some(row(2_097_152, 270_336, 4_096, 32_768, 16_384, true, 0x1000_0000))
    } else if mcu_lower.starts_with("py32f072") {
        // 128 KiB flash at 0x0800_0000, 16 KiB SRAM, 4 KiB pages; the PY32
        // bootloader slot + commit journal put the app at 0x0800_5000.
        Some(row(131_072, 16_384, 4_096, 16_384, 16_384, false, 0x0800_0000))
    } else if mcu_lower.starts_with("py32f403") {
        Some(row(393_216, 65_536, 4_096, 16_384, 16_384, false, 0x0800_0000))
    } else if mcu_lower.starts_with("nrf52840") {
        // Nordic nRF52840: 1 MiB flash @ 0x0000_0000, 256 KiB SRAM,
        // 4 KiB NVMC pages. The reserve is the top two 4 KiB NVMC pages
        // (8 KiB), matching the bareBoot universal layout reserve here.
        Some(row(1_048_576, 262_144, 4_096, 32_768, 8_192, false, 0x0000_0000))
    } else {
        None
    }
}

/// Fallback geometry for parts with no [`mcu_memory_defaults`] row
/// (historical STM32-shaped default; derivation stays total).
const FALLBACK_MEMORY_DEFAULTS: McuMemoryDefaults = McuMemoryDefaults {
    flash_origin: 0x0800_0000,
    flash_size: 131_072,
    ram_origin: 0x2000_0000,
    ram_size: 32_768,
    page_size: 2_048,
    bootloader_size: 16_384,
    nvm_size: 16_384,
    commit_inside_bootloader: false,
};

impl MemoryLayout {
    /// Physical flash end address (exclusive).
    pub fn flash_end(&self) -> u32 {
        self.flash_origin.wrapping_add(self.flash_size)
    }

    /// Physical RAM end address (exclusive).
    pub fn ram_end(&self) -> u32 {
        self.ram_origin.wrapping_add(self.ram_size)
    }

    /// Commit-journal base: one sector immediately below the application
    /// slot (on RP2 parts this is the last sector of the bootloader area).
    /// `None` when no bootloader slot is present in the layout.
    pub fn commit_origin(&self) -> Option<u32> {
        if self.bootloader_size.is_some() {
            Some(self.app_origin.wrapping_sub(self.page_size.unwrap_or(0)))
        } else {
            None
        }
    }

    /// Boot-loop guard address (`RAM_END - 48`, universal contract).
    pub fn guard_addr(&self) -> u32 {
        self.ram_end().wrapping_sub(48)
    }

    /// Soft-reset mailbox address (`RAM_END - 32`, universal contract).
    pub fn mailbox_addr(&self) -> u32 {
        self.ram_end().wrapping_sub(32)
    }

    /// Validates the derived layout against the universal partition
    /// contract: every flash region is page-aligned and page-sized,
    /// bootloader / application / NVM regions are strictly non-overlapping
    /// (adjacency allowed) and contained in flash, the bootloader ends at
    /// or below the application slot (leaving room for the commit
    /// journal), and RAM leaves room for the 48-byte guard+mailbox
    /// reservation at its top.
    pub fn validate(&self) -> Result<(), String> {
        let page_size = self.page_size.unwrap_or(0);
        if page_size == 0 {
            return Err("[memory] page_size must be non-zero".to_string());
        }
        if self.flash_size == 0 {
            return Err("[memory] flash_size must be non-zero".to_string());
        }
        if self.ram_size < 48 {
            return Err(
                "[memory] ram_size must leave room for guard+mailbox (48 B)".to_string(),
            );
        }
        if self.app_size == 0 {
            return Err("[memory] derived app_size is zero (flash over-committed)".to_string());
        }
        let align = |field: &str, addr: u32| -> Result<(), String> {
            if addr % page_size != 0 {
                return Err(format!(
                    "[memory] {field} 0x{addr:08X} is not page-aligned (page_size {page_size})"
                ));
            }
            Ok(())
        };
        let sized = |field: &str, size: u32| -> Result<(), String> {
            if size % page_size != 0 {
                return Err(format!(
                    "[memory] {field} {size} must be a multiple of page_size {page_size}"
                ));
            }
            Ok(())
        };
        align("flash_origin", self.flash_origin)?;
        sized("flash_size", self.flash_size)?;
        align("app_origin", self.app_origin)?;
        sized("app_size", self.app_size)?;

        // [name, origin, end) regions that must be disjoint and in-flash.
        let mut regions: Vec<(&str, u32, u32)> = Vec::new();
        if let (Some(origin), Some(size)) = (self.bootloader_origin, self.bootloader_size) {
            align("bootloader_origin", origin)?;
            sized("bootloader_size", size)?;
            let end = origin
                .checked_add(size)
                .ok_or_else(|| "[memory] bootloader region wraps flash".to_string())?;
            if end > self.app_origin {
                return Err(format!(
                    "[memory] bootloader end 0x{end:08X} overlaps application slot at 0x{:08X} (no room for commit journal)",
                    self.app_origin
                ));
            }
            regions.push(("bootloader", origin, end));
        }
        let app_end = self
            .app_origin
            .checked_add(self.app_size)
            .ok_or_else(|| "[memory] application region wraps flash".to_string())?;
        regions.push(("application", self.app_origin, app_end));
        if let (Some(origin), Some(size)) = (self.nvm_origin, self.nvm_size) {
            align("nvm_origin", origin)?;
            sized("nvm_size", size)?;
            if size > 0 {
                let end = origin
                    .checked_add(size)
                    .ok_or_else(|| "[memory] NVM region wraps flash".to_string())?;
                regions.push(("nvm", origin, end));
            }
        }
        let flash_end = self.flash_end();
        for (name, origin, end) in &regions {
            if *origin < self.flash_origin || *end > flash_end {
                return Err(format!(
                    "[memory] {name} region 0x{origin:08X}..0x{end:08X} is outside flash 0x{:08X}..0x{flash_end:08X}",
                    self.flash_origin
                ));
            }
        }
        for i in 0..regions.len() {
            for j in (i + 1)..regions.len() {
                let (an, a0, a1) = regions[i];
                let (bn, b0, b1) = regions[j];
                if a0 < b1 && b0 < a1 {
                    return Err(format!(
                        "[memory] {an} region 0x{a0:08X}..0x{a1:08X} overlaps {bn} region 0x{b0:08X}..0x{b1:08X}"
                    ));
                }
            }
        }
        Ok(())
    }

    /// Derive default flash/RAM/bootloader/app/NVM layout from `board.mcu` and `bootloader`,
    /// applying any explicit `[memory]` overrides on top.
    pub fn derive(
        board: &BoardInfo,
        bootloader: &BootloaderConfig,
        overrides: &RawMemoryLayout,
    ) -> Self {
        let defaults = mcu_memory_defaults(&board.mcu).unwrap_or(FALLBACK_MEMORY_DEFAULTS);
        let base_flash_origin = defaults.flash_origin;
        let base_flash_size = defaults.flash_size;
        let base_ram_origin = defaults.ram_origin;
        let base_ram_size = defaults.ram_size;
        let base_page_size = defaults.page_size;

        let flash_origin = overrides.flash_origin.unwrap_or(base_flash_origin);
        let flash_size = overrides.flash_size.unwrap_or(base_flash_size);
        let ram_origin = overrides.ram_origin.unwrap_or(base_ram_origin);
        let ram_size = overrides.ram_size.unwrap_or(base_ram_size);
        let page_size = overrides.page_size.or(Some(base_page_size));

        // nRF52840 reserve is the top two 4 KiB NVMC pages (8 KiB), matching
        // the bareBoot universal layout reserve for this target.
        let default_nvm_size = defaults.nvm_size;
        let default_commit_reserve = 8_192u32;

        let nvm_size = overrides.nvm_size.or(Some(default_nvm_size));
        let nvm_origin = overrides
            .nvm_origin
            .or_else(|| Some(flash_origin + flash_size - nvm_size.unwrap_or(0)));

        let (bootloader_origin, bootloader_size, app_origin, app_size) = if bootloader.enabled {
            let bl_origin = overrides.bootloader_origin.unwrap_or(flash_origin);
            let bl_size = overrides.bootloader_size.unwrap_or(defaults.bootloader_size);
            // Universal layout [bootloader][commit][app][reserve]: the commit
            // journal sits between bootloader and app. On RP2 it lives inside
            // the 32 KiB bootloader area, so no extra offset applies there.
            let commit_after = if defaults.commit_inside_bootloader {
                0
            } else {
                base_page_size
            };
            let commit_sub = if defaults.commit_inside_bootloader {
                default_commit_reserve
            } else {
                base_page_size
            };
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
            // Keep the historical 8 KiB commit reserve, rounded up to a
            // whole number of sectors so app_size stays page-aligned on
            // 16 KiB-sector parts (STM32F4) as well.
            let commit_reserve = default_commit_reserve.max(base_page_size);
            let app_sz = overrides.app_size.unwrap_or_else(|| {
                flash_size
                    .saturating_sub(commit_reserve)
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schema::board::BoardInfo;

    fn board(mcu: &str) -> BoardInfo {
        BoardInfo {
            name: "test-board".to_string(),
            description: String::new(),
            mcu: mcu.to_string(),
            family: String::new(),
            system_clock_hz: 0,
            universal_led: None,
            power_led: None,
            warning_led: None,
            comm_led: None,
            initial_pins: Vec::new(),
            vbus_adc_peripheral: None,
            vbus_adc_pin: None,
            vbus_divider_scale: None,
        }
    }

    fn bootloader() -> BootloaderConfig {
        BootloaderConfig {
            enabled: true,
            boot_window_ms: 250,
            preserve_nvm: true,
            mailbox_address: None,
            mailbox_magic: None,
        }
    }

    fn derive(mcu: &str) -> MemoryLayout {
        MemoryLayout::derive(&board(mcu), &bootloader(), &RawMemoryLayout::default())
    }

    #[test]
    fn mcu_defaults_table_rows() {
        let h503 = mcu_memory_defaults("stm32h503kbu6").unwrap();
        assert_eq!(h503.flash_size, 131_072);
        assert_eq!(h503.page_size, 8_192);
        assert_eq!(h503.bootloader_size, 16_384);
        assert_eq!(h503.app_origin_with_bootloader(), 0x0800_6000);

        let g431 = mcu_memory_defaults("stm32g431cb").unwrap();
        assert_eq!(g431.page_size, 2_048);
        assert_eq!(g431.app_origin_with_bootloader(), 0x0800_4800);

        let nrf = mcu_memory_defaults("nrf52840").unwrap();
        assert_eq!(nrf.flash_origin, 0x0000_0000);
        assert_eq!(nrf.nvm_size, 8_192);
        assert_eq!(nrf.app_origin_with_bootloader(), 0x0000_9000);

        let rp2350 = mcu_memory_defaults("rp2350").unwrap();
        assert!(rp2350.commit_inside_bootloader);
        assert_eq!(rp2350.app_origin_with_bootloader(), 0x1000_8000);

        let py32 = mcu_memory_defaults("py32f072").unwrap();
        assert_eq!(py32.app_origin_with_bootloader(), 0x0800_5000);

        assert!(mcu_memory_defaults("unknown-part").is_none());
    }

    #[test]
    fn stm32h503_layout_matches_bareboot_partition() {
        // Golden vector from bareboot-partition's own STM32H503 test.
        let layout = derive("stm32h503kbu6");
        let part = bareboot_partition::derive(&bareboot_partition::MemoryConfig {
            flash_base: 0x0800_0000,
            flash_size: 131_072,
            sector_size: 8_192,
            bootloader_size: 16_384,
            reserve_size: 16_384,
            ram_base: 0x2000_0000,
            ram_size: 32_768,
        })
        .unwrap();
        assert_eq!(layout.bootloader_origin, Some(0x0800_0000));
        assert_eq!(layout.app_origin, part.app_base);
        assert_eq!(layout.app_origin, 0x0800_6000);
        assert_eq!(layout.app_size, part.app_size);
        assert_eq!(layout.app_size, 90_112);
        assert_eq!(layout.commit_origin(), Some(part.commit_base));
        assert_eq!(layout.nvm_origin, Some(part.app_end));
        assert_eq!(layout.guard_addr(), part.guard_addr);
        assert_eq!(layout.mailbox_addr(), part.mailbox_addr);
        layout.validate().unwrap();
    }

    #[test]
    fn nrf52840_layout_matches_bareboot_partition() {
        let layout = derive("nrf52840");
        let part = bareboot_partition::derive(&bareboot_partition::MemoryConfig {
            flash_base: 0x0000_0000,
            flash_size: 1_048_576,
            sector_size: 4_096,
            bootloader_size: 32_768,
            reserve_size: 8_192,
            ram_base: 0x2000_0000,
            ram_size: 262_144,
        })
        .unwrap();
        assert_eq!(layout.app_origin, part.app_base);
        assert_eq!(layout.app_origin, 0x0000_9000);
        assert_eq!(layout.app_origin + layout.app_size, part.app_end);
        assert_eq!(layout.commit_origin(), Some(part.commit_base));
        assert_eq!(layout.nvm_origin, Some(part.app_end));
        layout.validate().unwrap();
    }

    #[test]
    fn py32f072_layout_matches_bareboot_partition() {
        let layout = derive("py32f072");
        let part = bareboot_partition::derive(&bareboot_partition::MemoryConfig {
            flash_base: 0x0800_0000,
            flash_size: 131_072,
            sector_size: 4_096,
            bootloader_size: 16_384,
            reserve_size: 16_384,
            ram_base: 0x2000_0000,
            ram_size: 16_384,
        })
        .unwrap();
        assert_eq!(layout.app_origin, part.app_base);
        assert_eq!(layout.app_origin, 0x0800_5000);
        assert_eq!(layout.app_origin + layout.app_size, part.app_end);
        layout.validate().unwrap();
    }

    #[test]
    fn all_default_rows_validate() {
        for mcu in [
            "stm32h503kbu6",
            "stm32g431cb",
            "stm32g474re",
            "stm32f405rg",
            "stm32f446re",
            "rp2350",
            "rp2040",
            "py32f072",
            "py32f403",
            "nrf52840",
        ] {
            let with_bl = derive(mcu);
            with_bl
                .validate()
                .unwrap_or_else(|e| panic!("{mcu} with bootloader: {e}"));
            let mut no_bl = bootloader();
            no_bl.enabled = false;
            let without_bl = MemoryLayout::derive(&board(mcu), &no_bl, &RawMemoryLayout::default());
            without_bl
                .validate()
                .unwrap_or_else(|e| panic!("{mcu} without bootloader: {e}"));
        }
    }

    #[test]
    fn validate_rejects_overlap_misalignment_and_overflow() {
        // NVM moved on top of the application slot.
        let mut bad = derive("stm32h503kbu6");
        bad.nvm_origin = Some(bad.app_origin);
        let err = bad.validate().unwrap_err();
        assert!(err.contains("overlap"), "got: {err}");

        // Application origin not page-aligned.
        let mut bad = derive("stm32h503kbu6");
        bad.app_origin += 256;
        let err = bad.validate().unwrap_err();
        assert!(err.contains("page-aligned"), "got: {err}");

        // Bootloader grown into the application slot.
        let mut bad = derive("stm32h503kbu6");
        bad.bootloader_size = Some(0x8000);
        let err = bad.validate().unwrap_err();
        assert!(err.contains("overlaps application"), "got: {err}");

        // Application size running past flash end.
        let mut bad = derive("stm32h503kbu6");
        bad.app_size = bad.flash_size;
        bad.nvm_origin = None;
        bad.nvm_size = None;
        let err = bad.validate().unwrap_err();
        assert!(err.contains("outside flash"), "got: {err}");

        // RAM too small for guard+mailbox.
        let mut bad = derive("stm32h503kbu6");
        bad.ram_size = 32;
        let err = bad.validate().unwrap_err();
        assert!(err.contains("guard+mailbox"), "got: {err}");
    }

    #[test]
    fn derive_applies_explicit_overrides_and_validates() {
        let mut raw = RawMemoryLayout::default();
        raw.bootloader_size = Some(32_768);
        let layout = MemoryLayout::derive(&board("stm32h503kbu6"), &bootloader(), &raw);
        assert_eq!(layout.app_origin, 0x0800_A000);
        layout.validate().unwrap();

        // Explicit app_origin inside the bootloader slot is rejected.
        let mut raw = RawMemoryLayout::default();
        raw.app_origin = Some(0x0800_2000);
        let layout = MemoryLayout::derive(&board("stm32h503kbu6"), &bootloader(), &raw);
        let err = layout.validate().unwrap_err();
        assert!(err.contains("overlaps application"), "got: {err}");
    }
}
