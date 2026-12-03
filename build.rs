use std::fmt::Write;
use std::path::Path;

use toml_edit::{DocumentMut, Item};

fn main() {
    generate_params();
    linker_be_nice();
    check_xtensa_linker_available();
    // make sure linkall.x is the last linker script (otherwise might cause problems with flip-link)
    println!("cargo:rustc-link-arg=-Tlinkall.x");
}

#[derive(Clone, Copy)]
enum Ty {
    F32,
    F32x4,
    U8,
    U16,
    U32,
    U64,
    I64,
    Usize,
}

impl Ty {
    fn name(self) -> &'static str {
        match self {
            Ty::F32 => "f32",
            Ty::F32x4 => "[f32; 4]",
            Ty::U8 => "u8",
            Ty::U16 => "u16",
            Ty::U32 => "u32",
            Ty::U64 => "u64",
            Ty::I64 => "i64",
            Ty::Usize => "usize",
        }
    }
}

struct Param {
    section: &'static [&'static str],
    key: &'static str,
    name: &'static str,
    ty: Ty,
}

const fn param_def(
    section: &'static [&'static str],
    key: &'static str,
    name: &'static str,
    ty: Ty,
) -> Param {
    Param {
        section,
        key,
        name,
        ty,
    }
}

const PARAMS: &[Param] = &[
    param_def(
        &["calibration"],
        "up_angle_ticks",
        "UP_ANGLE_TICKS",
        Ty::U16,
    ),
    param_def(
        &["control"],
        "control_period_us",
        "CONTROL_PERIOD_US",
        Ty::U64,
    ),
    param_def(
        &["control"],
        "theta_dot_filter_tau_s",
        "THETA_DOT_FILTER_TAU_S",
        Ty::F32,
    ),
    param_def(&["control"], "fall_angle_deg", "FALL_ANGLE_DEG", Ty::F32),
    param_def(
        &["control"],
        "handover_angle_deg",
        "HANDOVER_ANGLE_DEG",
        Ty::F32,
    ),
    param_def(&["control"], "handover_x_m", "HANDOVER_X_M", Ty::F32),
    param_def(&["control"], "max_accel_m_s2", "MAX_ACCEL_M_S2", Ty::F32),
    param_def(&["control", "lqr"], "gain", "GAIN", Ty::F32x4),
    param_def(&["control", "swingup"], "k_e", "K_E", Ty::F32),
    param_def(&["control", "swingup"], "k_x", "K_X", Ty::F32),
    param_def(&["control", "swingup"], "k_x_dot", "K_X_DOT", Ty::F32),
    param_def(
        &["control", "swingup"],
        "target_energy_scale",
        "TARGET_ENERGY_SCALE",
        Ty::F32,
    ),
    param_def(&["control", "cbf"], "alpha", "ALPHA", Ty::F32),
    param_def(&["control", "cbf"], "w", "W", Ty::F32),
    param_def(&["control", "cbf"], "x_limit_m", "X_LIMIT_M", Ty::F32),
    param_def(&["hardware"], "microsteps", "MICROSTEPS", Ty::Usize),
    param_def(
        &["hardware"],
        "full_steps_per_revolution",
        "FULL_STEPS_PER_REVOLUTION",
        Ty::Usize,
    ),
    param_def(&["hardware"], "rsense_ohm", "RSENSE", Ty::F32),
    param_def(&["hardware"], "irun_ma", "IRUN_MA", Ty::U16),
    param_def(&["hardware"], "pulley_teeth", "PULLEY_TEETH", Ty::Usize),
    param_def(&["hardware"], "belt_pitch_m", "BELT_PITCH_M", Ty::F32),
    param_def(
        &["hardware"],
        "encoder_ticks_per_revolution",
        "ENCODER_TICKS_PER_REVOLUTION",
        Ty::U16,
    ),
    param_def(
        &["hardware"],
        "i2c_frequency_khz",
        "I2C_FREQUENCY_KHZ",
        Ty::U32,
    ),
    param_def(
        &["hardware"],
        "tmc_uart_address",
        "TMC_UART_ADDRESS",
        Ty::U8,
    ),
    param_def(&["hardware"], "tmc_uart_baud", "TMC_UART_BAUD", Ty::U32),
    param_def(
        &["hardware"],
        "log_angle_sample_period_us",
        "LOG_ANGLE_SAMPLE_PERIOD_US",
        Ty::U64,
    ),
    param_def(
        &["hardware"],
        "rail_half_length_m",
        "RAIL_HALF_LENGTH_M",
        Ty::F32,
    ),
    param_def(&["motion"], "step_gen_tick_hz", "STEP_GEN_TICK_HZ", Ty::U32),
    param_def(&["motion"], "high_ticks", "HIGH_TICKS", Ty::U16),
    param_def(&["motion"], "block_us", "BLOCK_US", Ty::U32),
    param_def(
        &["motion"],
        "max_steps_per_block",
        "MAX_STEPS_PER_BLOCK",
        Ty::Usize,
    ),
    param_def(&["motion"], "min_velocity_steps_s", "MIN_VELOCITY", Ty::U32),
    param_def(&["motion"], "max_velocity_steps_s", "MAX_VELOCITY", Ty::U32),
    param_def(
        &["motion"],
        "position_deadband_steps",
        "POSITION_DEADBAND_STEPS",
        Ty::I64,
    ),
    param_def(&["motion"], "rmt_memsize", "RMT_MEMSIZE", Ty::U8),
    param_def(
        &["motion"],
        "dir_setup_delay_us",
        "DIR_SETUP_DELAY_US",
        Ty::U32,
    ),
];

fn generate_params() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("params.toml");
    println!("cargo:rerun-if-changed=params.toml");
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|err| panic!("failed to read {}: {err}", path.display()));
    let doc = text
        .parse::<DocumentMut>()
        .unwrap_or_else(|err| panic!("failed to parse {}: {err}", path.display()));

    let microsteps = u64_param(&doc, &["hardware"], "microsteps");
    assert!(
        matches!(microsteps, 1 | 2 | 4 | 8 | 16 | 32 | 64 | 128 | 256),
        "params.toml: [hardware.microsteps] must be one of 1, 2, 4, 8, 16, 32, 64, 128, 256"
    );

    let mut out = String::new();
    writeln!(
        out,
        "// @generated by build.rs from params.toml. Do not edit."
    )
    .unwrap();
    writeln!(out).unwrap();

    write_physical_module(&mut out, &doc);
    write_param_modules(&mut out, &doc);
    writeln!(out).unwrap();
    write_logging_module(&mut out, &doc);

    let dest = Path::new(&std::env::var("OUT_DIR").unwrap()).join("params.rs");
    std::fs::write(dest, out).unwrap();
}

fn write_physical_module(out: &mut String, doc: &DocumentMut) {
    let l0 = f32_param(doc, &["physical"], "l0_m") as f64;
    let l1 = f32_param(doc, &["physical"], "l1_m") as f64;
    let g = f32_param(doc, &["physical"], "g_m_s2") as f64;
    let mu = f32_param(doc, &["physical"], "mu") as f64;

    let length = l0 + l1;
    let offset = (l0 - l1) / 2.0;
    assert!(
        offset > 0.0,
        "params.toml: [physical.l0_m] must be greater than [physical.l1_m]"
    );
    let inertia = length * length / 12.0 + offset * offset;
    let l_eff = inertia / offset;
    let m_eff = inertia / (l_eff * l_eff);
    let wn = (g / l_eff).sqrt();

    writeln!(out, "pub mod physical {{").unwrap();
    writeln!(
        out,
        "    pub const G_M_S2: f32 = {};",
        f32_literal(g as f32)
    )
    .unwrap();
    writeln!(out, "    pub const MU: f32 = {};", f32_literal(mu as f32)).unwrap();
    writeln!(
        out,
        "    pub const L_EFF_M: f32 = {};",
        f32_literal(l_eff as f32)
    )
    .unwrap();
    writeln!(
        out,
        "    pub const INV_L_EFF_M: f32 = {};",
        f32_literal((1.0 / l_eff) as f32)
    )
    .unwrap();
    writeln!(
        out,
        "    pub const M_EFF: f32 = {};",
        f32_literal(m_eff as f32)
    )
    .unwrap();
    writeln!(
        out,
        "    pub const PENDULUM_WN: f32 = {};",
        f32_literal(wn as f32)
    )
    .unwrap();
    writeln!(
        out,
        "    pub const PENDULUM_WN_SQ: f32 = {};",
        f32_literal((wn * wn) as f32)
    )
    .unwrap();
    writeln!(out, "}}").unwrap();
    writeln!(out).unwrap();
}

fn write_param_modules(out: &mut String, doc: &DocumentMut) {
    let mut stack: Vec<&str> = Vec::new();
    let mut current_section: Option<&[&str]> = None;

    for param in PARAMS {
        let section_changed = match current_section {
            Some(section) => section != param.section,
            None => true,
        };
        if section_changed {
            let common = stack
                .iter()
                .zip(param.section.iter())
                .take_while(|(open, section)| open == section)
                .count();
            for _ in common..stack.len() {
                stack.pop();
                writeln!(out, "{}}}", indent(stack.len())).unwrap();
            }
            if !out.ends_with("\n\n") {
                writeln!(out).unwrap();
            }
            for part in param.section[common..].iter().copied() {
                writeln!(out, "{}pub mod {part} {{", indent(stack.len())).unwrap();
                stack.push(part);
            }
            current_section = Some(param.section);
        }
        write_param(out, doc, param, stack.len());
    }

    while stack.pop().is_some() {
        writeln!(out, "{}}}", indent(stack.len())).unwrap();
    }
}

fn write_param(out: &mut String, doc: &DocumentMut, param: &Param, depth: usize) {
    let value = match param.ty {
        Ty::F32 => f32_literal(f32_param(doc, param.section, param.key)),
        Ty::F32x4 => {
            let values = f32_array_param(doc, param.section, param.key);
            assert_eq!(
                values.len(),
                4,
                "params.toml: [{}.{}] must contain exactly 4 values",
                param.section.join("."),
                param.key
            );
            format!(
                "[{}]",
                values
                    .iter()
                    .map(|value| f32_literal(*value))
                    .collect::<Vec<_>>()
                    .join(", ")
            )
        }
        Ty::U8 => u8_param(doc, param.section, param.key).to_string(),
        Ty::U16 => u16_param(doc, param.section, param.key).to_string(),
        Ty::U32 => u32_param(doc, param.section, param.key).to_string(),
        Ty::U64 => u64_param(doc, param.section, param.key).to_string(),
        Ty::I64 => i64_param(doc, param.section, param.key).to_string(),
        Ty::Usize => usize_param(doc, param.section, param.key).to_string(),
    };
    writeln!(
        out,
        "{}pub const {}: {} = {};",
        indent(depth),
        param.name,
        param.ty.name(),
        value
    )
    .unwrap();
}

fn indent(depth: usize) -> String {
    "    ".repeat(depth)
}

fn write_logging_module(out: &mut String, doc: &DocumentMut) {
    writeln!(out, "pub mod logging {{").unwrap();
    writeln!(
        out,
        "    pub const PARAMS: &str = \"encoder_ticks_per_revolution={} control_period_us={} sample_period_us={}\";",
        u16_param(doc, &["hardware"], "encoder_ticks_per_revolution"),
        u64_param(doc, &["control"], "control_period_us"),
        u64_param(doc, &["hardware"], "log_angle_sample_period_us")
    )
    .unwrap();
    writeln!(out, "}}").unwrap();
}

fn param<'a>(doc: &'a DocumentMut, section: &[&str], key: &str) -> &'a Item {
    let mut current = doc.as_item();
    for part in section {
        current = current
            .as_table()
            .and_then(|table| table.get(part))
            .unwrap_or_else(|| panic!("params.toml: missing table [{}]", section.join(".")));
    }
    current
        .as_table()
        .and_then(|table| table.get(key))
        .unwrap_or_else(|| panic!("params.toml: missing key {key} in [{}]", section.join(".")))
}

fn u64_param(doc: &DocumentMut, section: &[&str], key: &str) -> u64 {
    i64_param(doc, section, key).try_into().unwrap_or_else(|_| {
        panic!(
            "params.toml: [{}.{}] must be non-negative",
            section.join("."),
            key
        )
    })
}

fn u32_param(doc: &DocumentMut, section: &[&str], key: &str) -> u32 {
    u64_param(doc, section, key).try_into().unwrap_or_else(|_| {
        panic!(
            "params.toml: [{}.{}] is out of range for u32",
            section.join("."),
            key
        )
    })
}

fn u16_param(doc: &DocumentMut, section: &[&str], key: &str) -> u16 {
    u64_param(doc, section, key).try_into().unwrap_or_else(|_| {
        panic!(
            "params.toml: [{}.{}] is out of range for u16",
            section.join("."),
            key
        )
    })
}

fn u8_param(doc: &DocumentMut, section: &[&str], key: &str) -> u8 {
    u64_param(doc, section, key).try_into().unwrap_or_else(|_| {
        panic!(
            "params.toml: [{}.{}] is out of range for u8",
            section.join("."),
            key
        )
    })
}

fn usize_param(doc: &DocumentMut, section: &[&str], key: &str) -> usize {
    u64_param(doc, section, key).try_into().unwrap_or_else(|_| {
        panic!(
            "params.toml: [{}.{}] is out of range for usize",
            section.join("."),
            key
        )
    })
}

fn i64_param(doc: &DocumentMut, section: &[&str], key: &str) -> i64 {
    param(doc, section, key).as_integer().unwrap_or_else(|| {
        panic!(
            "params.toml: [{}.{}] must be an integer",
            section.join("."),
            key
        )
    })
}

fn f32_param(doc: &DocumentMut, section: &[&str], key: &str) -> f32 {
    param(doc, section, key).as_float().unwrap_or_else(|| {
        panic!(
            "params.toml: [{}.{}] must be a float",
            section.join("."),
            key
        )
    }) as f32
}

fn f32_array_param(doc: &DocumentMut, section: &[&str], key: &str) -> Vec<f32> {
    param(doc, section, key)
        .as_array()
        .unwrap_or_else(|| {
            panic!(
                "params.toml: [{}.{}] must be an array",
                section.join("."),
                key
            )
        })
        .iter()
        .map(|value| {
            value.as_float().unwrap_or_else(|| {
                panic!(
                    "params.toml: [{}.{}] must contain only floats",
                    section.join("."),
                    key
                )
            }) as f32
        })
        .collect()
}

fn f32_literal(value: f32) -> String {
    format!("{value:?}")
}

#[cfg(unix)]
fn check_xtensa_linker_available() {
    println!("cargo:rerun-if-env-changed=PATH");

    let target = std::env::var("TARGET").unwrap_or_default();
    println!(
        "cargo:rerun-if-env-changed={}",
        cargo_linker_env_var(&target)
    );

    let linker = xtensa_linker(&target);

    let error = match std::process::Command::new(&linker)
        .arg("--version")
        .output()
    {
        Ok(_) => return,
        Err(error) => error,
    };

    let export_file = std::env::var("HOME")
        .map(|home| format!("{home}/export-esp.sh"))
        .unwrap_or_else(|_| "$HOME/export-esp.sh".to_string());

    panic!(
        "Xtensa linker `{linker}` was not found in PATH or could not be executed: {error}.\n\n\
         Xtensa targets on Unix require espup's environment export file to be sourced before building.\n\
         Try: `source {export_file}`\n\n\
         If the export file does not exist, run `espup install` first.\n\
         For more details, see:\n\
         https://github.com/esp-rs/espup?tab=readme-ov-file#environment-variables-setup"
    );
}

#[cfg(not(unix))]
fn check_xtensa_linker_available() {}

#[cfg(unix)]
fn xtensa_linker(target: &str) -> String {
    if let Some(linker) = cargo_configured_linker(target) {
        return linker;
    }

    target
        .strip_prefix("xtensa-")
        .and_then(|target| target.strip_suffix("-none-elf"))
        .map(|chip| format!("xtensa-{chip}-elf-gcc"))
        .unwrap_or_else(|| "xtensa-esp32-elf-gcc".to_string())
}

#[cfg(unix)]
fn cargo_configured_linker(target: &str) -> Option<String> {
    std::env::var(cargo_linker_env_var(target)).ok()
}

#[cfg(unix)]
fn cargo_linker_env_var(target: &str) -> String {
    let target = target.replace('-', "_").to_ascii_uppercase();
    format!("CARGO_TARGET_{target}_LINKER")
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
