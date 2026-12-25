// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use legato::gpu::{HEADERS, cloth, soft};

fn source(name: &str) -> &'static str {
    HEADERS.iter().find(|(file, _)| *file == name).expect("packaged include").1
}

#[test]
fn the_shader_tables_match_the_rust_layouts() {
    for (name, layout) in [("soft_table.hlsli", soft::LAYOUT), ("cloth_table.hlsli", cloth::LAYOUT)] {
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
