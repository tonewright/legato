// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use legato::gpu::{HEADERS, cloth, driven, soft};

fn source(name: &str) -> &'static str {
    HEADERS.iter().find(|(file, _)| *file == name).expect("packaged include").1
}

#[test]
fn the_shader_tables_match_the_rust_layouts() {
    for (name, layout) in [
        ("driven_table.hlsli", driven::LAYOUT),
        ("soft_table.hlsli", soft::LAYOUT),
        ("cloth_table.hlsli", cloth::LAYOUT),
    ] {
        let expected =
            layout.iter().map(|(field, value)| format!("static const uint {field} = {value}u;")).collect::<Vec<_>>();
        let actual = source(name).lines().filter(|line| line.starts_with("static const uint ")).collect::<Vec<_>>();
        assert_eq!(actual, expected, "{name}");
    }
}

#[test]
fn every_shader_include_is_in_the_package() {
    let mut names = std::collections::BTreeSet::new();
    for &(name, text) in HEADERS {
        assert!(names.insert(name));
        for line in text.lines().filter_map(|s| s.trim().strip_prefix("#include ")) {
            let include = line.trim_matches('"');
            assert!(!include.contains('/'));
            assert!(!source(include).is_empty());
        }
    }
}

#[test]
fn every_driven_define_is_read_by_the_step_shader() {
    use driven::Kernel;
    let sources = HEADERS.iter().filter(|(name, _)| name.starts_with("driven_"));
    let text = sources.map(|(_, text)| *text).collect::<String>();
    assert_eq!(Kernel::General.define(), None);
    let kernels = [Kernel::Independent, Kernel::Matched, Kernel::Springless].map(|k| k.define().unwrap());
    for define in kernels.into_iter().chain([driven::BENDS_DEFINE]) {
        assert!(text.split(|c: char| !c.is_alphanumeric() && c != '_').any(|word| word == define), "{define}");
    }
}

#[test]
fn shader_tolerances_match_the_cpu_constants() {
    let number = |text: &str, name: &str| {
        let (_, tail) = text.split_once(&format!("{name}: f64 = ")).or(text.split_once(&format!("{name} = ")))?;
        tail.split([';', ',']).next()?.trim().parse::<f64>().ok()
    };
    let (soft, signal) = (include_str!("../src/soft.rs"), include_str!("../src/soft/driven/signal.rs"));
    for (rust, shader, names) in [
        (soft, "soft_common.hlsli", &["STRETCH_RESISTANCE", "LIMIT_START", "SWING_RADII", "MIN_TURN_RATIO"] as &[&str]),
        (signal, "driven_signal.hlsli", &["MIN_DETERMINANT", "MIN_AXIS_LENGTH", "MIN_SEGMENT_LENGTH"]),
    ] {
        for name in names {
            let expected = number(rust, name).expect(name);
            assert_eq!(number(source(shader), name), Some(expected), "{name}");
        }
    }
}
