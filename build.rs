fn main() {
    compile_c_drivers();
    linker_be_nice();
    // make sure linkall.x is the last linker script (otherwise might cause problems with flip-link)
    println!("cargo:rustc-link-arg=-Tlinkall.x");
}

fn compile_c_drivers() {
    let mut build = cc::Build::new();
    let target = std::env::var("TARGET").unwrap_or_default();
    let cc_tool = match target.as_str() {
        "xtensa-esp32s3-none-elf" => Some(("xtensa-esp32s3-elf-gcc", "xtensa-esp32s3-elf-ar")),
        "xtensa-esp32-none-elf" => Some(("xtensa-esp32-elf-gcc", "xtensa-esp32-elf-ar")),
        _ => None,
    };
    if let Some((gcc, ar)) = cc_tool {
        if std::process::Command::new(gcc).arg("--version").output().is_ok() {
            build.compiler(gcc);
            build.archiver(ar);
        } else {
            build.flag_if_supported("-mlittle-endian");
        }
        build.flag_if_supported("-mlongcalls");
        build.flag_if_supported("-mtext-section-literals");
    }
    build.include("c_drivers/include");
    build.file("c_drivers/src/sensor_driver_acs71020.c");
    build.file("c_drivers/src/stpm33.c");
    build.file("c_drivers/src/sensor_driver.c");
    build.file("c_drivers/src/fram_mb85rs64.c");
    build.file("c_drivers/src/actuator_relay_triac.c");
    build.flag_if_supported("-std=c99");
    build.flag_if_supported("-Wno-unused-parameter");
    build.compile("industrial_c_drivers");

    println!("cargo:rerun-if-changed=c_drivers/include/platform_config.h");
    println!("cargo:rerun-if-changed=c_drivers/include/provisioning.h");
    println!("cargo:rerun-if-changed=c_drivers/include/fram_storage.h");
    println!("cargo:rerun-if-changed=c_drivers/include/sensor_driver.h");
    println!("cargo:rerun-if-changed=c_drivers/include/bus_interface.h");
    println!("cargo:rerun-if-changed=c_drivers/include/sensor_driver_acs71020.h");
    println!("cargo:rerun-if-changed=c_drivers/include/stpm33.h");
    println!("cargo:rerun-if-changed=c_drivers/include/fram_mb85rs64.h");
    println!("cargo:rerun-if-changed=c_drivers/include/actuator_relay_triac.h");
    println!("cargo:rerun-if-changed=c_drivers/include/rtc_driver.h");
    println!("cargo:rerun-if-changed=c_drivers/include/display_driver.h");
    println!("cargo:rerun-if-changed=c_drivers/src/sensor_driver_acs71020.c");
    println!("cargo:rerun-if-changed=c_drivers/src/stpm33.c");
    println!("cargo:rerun-if-changed=c_drivers/src/sensor_driver.c");
    println!("cargo:rerun-if-changed=c_drivers/src/fram_mb85rs64.c");
    println!("cargo:rerun-if-changed=c_drivers/src/actuator_relay_triac.c");
}

fn linker_be_nice() {
    let args: Vec<String> = std::env::args().collect();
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
            // we don't have anything helpful for "missing-lib" yet
            _ => {
                std::process::exit(1);
            }
        }

        std::process::exit(0);
    }

    println!(
        "cargo:rustc-link-arg=-Wl,--error-handling-script={}",
        std::env::current_exe().unwrap().display()
    );
}
