// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Shader names, replay tolerance and compile matrix for both native runners.
use legato::gpu::driven::{BENDS_DEFINE, Kernel};

pub const UPDATES: [(Kernel, &str); 4] = [
    (Kernel::General, "driven"),
    (Kernel::Independent, "independent"),
    (Kernel::Matched, "matched"),
    (Kernel::Springless, "springless"),
];

pub fn name(kernel: Kernel, bends: bool) -> String {
    let (_, base) = UPDATES.iter().find(|(k, _)| *k == kernel).expect("known update kernel");
    if bends { format!("bend_{base}") } else { (*base).into() }
}

// One line per update shader, its name and then the macros to define.
pub fn write_variants() {
    let variants = UPDATES.iter().flat_map(|&(kernel, _)| [(kernel, false), (kernel, true)]);
    let (mut names, mut lines) = (Vec::new(), Vec::new());
    for (kernel, bends) in variants {
        let name = name(kernel, bends);
        let defines = kernel.define().into_iter().chain(bends.then_some(BENDS_DEFINE));
        lines.push(std::iter::once(name.as_str()).chain(defines).collect::<Vec<_>>().join(" "));
        names.push(name);
    }
    std::fs::write("variants.txt", lines.join("\n")).unwrap();
    // Both runners use the component tolerance in docs/DRIVEN.md.
    let header = format!(
        "constexpr float tolerance = 0.0005f;\nconstexpr const char* updates[] = {{{}}};\n",
        names.iter().map(|n| format!("{n:?}")).collect::<Vec<_>>().join(",")
    );
    std::fs::write("variants.h", header).unwrap();
}
