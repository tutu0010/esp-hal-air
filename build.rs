use std::env;

use esp_metadata_generated::Chip;

fn main() {
    println!("cargo:rerun-if-env-changed=TARGET");
    linker_be_nice();

    emit_usize_env("ESP_HAL_AIR_WIFI_SOCKETS", 8, 2);
    emit_usize_env("ESP_HAL_AIR_BLE_CONNS", 2, 1);
    emit_usize_env("ESP_HAL_AIR_BLE_CHANNELS", 2, 1);
    emit_usize_env("ESP_HAL_AIR_BLE_SCAN_QUEUE_CAP", 12, 1);

    let suppress_panics = env::var("RUSTC_WRAPPER")
        .unwrap_or_default()
        .contains("rust-analyzer");

    let chip = match Chip::from_cargo_feature() {
        Ok(c) => c,
        Err(_) => panic!(
            "\n\nesp-hal-air requires selecting exactly one target chip feature \
             (e.g. `features = [\"esp32\"]` or `features = [\"esp32s3\"]`).\n\n"
        ),
    };

    if matches!(chip, Chip::Esp32s2 | Chip::Esp32h2 | Chip::Esp32c2) {
        panic!(
            "\n\nChip `{}` is excluded from esp-hal-air (missing dual Wi-Fi + BLE capability or insufficient SRAM).\n\n",
            chip.name()
        );
    }

    let target = env::var("TARGET").unwrap_or_default();
    if !suppress_panics && target != chip.target() {
        panic!(
            "\n\nChip/target mismatch: chip `{}` requires target `{}`, but building for `{}`.\n\n",
            chip.name(),
            chip.target(),
            target
        );
    }

    // Emit Espressif hardware capability cfgs (`esp32`, `esp32s3`, `multi_core`, `xtensa`, `riscv`,
    // `bt_controller`, `wifi_has_wifi6`, `wifi_has_5g`, etc.).
    chip.define_cfgs();

    emit_chip_profile(chip);

    // make sure linkall.x is the last linker script (otherwise might cause problems with flip-link)
    println!("cargo:rustc-link-arg=-Tlinkall.x");
}

fn emit_chip_profile(chip: Chip) {
    let layout = chip.memory_layout();
    let max_reclaimed = layout
        .region("dram2_uninit")
        .map(|r| r.size() as usize)
        .expect("chip memory layout must define dram2_uninit");

    // Round down to 8 bytes so `RECLAIMED_ARENA: [u64; ...]` fits strictly within `dram2_uninit`.
    let aligned_reclaimed = max_reclaimed & !7;

    let (default_radio, default_primary, max_primary, iram_seg_bytes): (usize, usize, usize, usize) =
        match chip {
            Chip::Esp32 => (
                76 * 1024,
                48 * 1024,
                48 * 1024,
                128 * 1024 - 0x400,
            ),
            Chip::Esp32s3 => (
                // `dram2_uninit` on ESP32-S3 is 73,744 B (`72 KiB` fits with 16 B headroom).
                (72 * 1024).min(aligned_reclaimed),
                96 * 1024,
                96 * 1024,
                328 * 1024 - 0x8400,
            ),
            Chip::Esp32c3 | Chip::Esp32c6 | Chip::Esp32c5 | Chip::Esp32c61 => (
                (64 * 1024).min(aligned_reclaimed),
                64 * 1024,
                64 * 1024,
                0,
            ),
            _ => unreachable!("excluded chips rejected above"),
        };

    println!("cargo:rustc-env=ESP_HAL_AIR_CHIP_NAME={}", chip.name());
    println!("cargo:rustc-env=ESP_HAL_AIR_MAX_RECLAIMED_BYTES={max_reclaimed}");
    println!("cargo:rustc-env=ESP_HAL_AIR_DEFAULT_RADIO_HEAP_BYTES={default_radio}");
    println!("cargo:rustc-env=ESP_HAL_AIR_DEFAULT_PRIMARY_HEAP_BYTES={default_primary}");
    println!("cargo:rustc-env=ESP_HAL_AIR_MAX_PRIMARY_BYTES={max_primary}");
    println!("cargo:rustc-env=ESP_HAL_AIR_IRAM_SEG_BYTES={iram_seg_bytes}");
}

fn emit_usize_env(name: &str, default: usize, min: usize) {
    println!("cargo:rerun-if-env-changed={name}");
    let val: usize = match env::var(name) {
        Ok(raw) => {
            let parsed = raw
                .trim()
                .parse::<usize>()
                .unwrap_or_else(|_| panic!("{name} must be a positive integer"));
            assert!(parsed >= min, "{name} must be at least {min}");
            parsed
        }
        Err(_) => default,
    };
    println!("cargo:rustc-env={name}={val}");
}

fn linker_be_nice() {
    let args: Vec<String> = env::args().collect();
    if args.len() > 1 {
        let kind = &args[1];
        let what = &args[2];

        match kind.as_str() {
            "undefined-symbol" => match what.as_str() {
                what if what.starts_with("_defmt_") => {
                    eprintln!();
                    eprintln!(
                        "💡 `defmt` not found - make sure `defmt.x` is added as a linker script and you have included `use defmt_rtt as _;`"
                    );
                    eprintln!();
                }
                "_stack_start" => {
                    eprintln!();
                    eprintln!("💡 Is the linker script `linkall.x` missing?");
                    eprintln!();
                }
                what if what.starts_with("esp_rtos_") => {
                    eprintln!();
                    eprintln!(
                        "💡 `esp-radio` has no scheduler enabled. Make sure you have initialized `esp-rtos` or provided an external scheduler."
                    );
                    eprintln!();
                }
                "embedded_test_linker_file_not_added_to_rustflags" => {
                    eprintln!();
                    eprintln!(
                        "💡 `embedded-test` not found - make sure `embedded-test.x` is added as a linker script for tests"
                    );
                    eprintln!();
                }
                "free"
                | "malloc"
                | "calloc"
                | "get_free_internal_heap_size"
                | "malloc_internal"
                | "realloc_internal"
                | "calloc_internal"
                | "free_internal" => {
                    eprintln!();
                    eprintln!(
                        "💡 Did you forget the `esp-alloc` dependency or didn't enable the `compat` feature on it?"
                    );
                    eprintln!();
                }
                _ => (),
            },
            _ => {
                std::process::exit(1);
            }
        }

        std::process::exit(0);
    }

    println!(
        "cargo:rustc-link-arg=-Wl,--error-handling-script={}",
        env::current_exe().unwrap().display()
    );
}
