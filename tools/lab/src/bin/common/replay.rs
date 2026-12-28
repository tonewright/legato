// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! One record per dispatch. Share word offsets with the shader and the host.
use std::{fmt::Write, fs};

macro_rules! layout {
    ($($name:ident = $value:expr;)+) => {
        $(pub const $name: usize = $value;)+
        fn header() -> String {
            let mut out = String::new();
            $(writeln!(out, "static const uint {} = {}u;", stringify!($name), $name).unwrap();)+
            out
        }
    };
}

layout! {
    // Four 2 KiB blocks. The first contains controls followed by the table.
    BLOCK_WORDS = 512;
    RECORD_WORDS = 4 * BLOCK_WORDS;
    TIME_WORD = 0;
    STEP_WORD = 1;
    PREVIOUS_WORD = 2;
    MASK_WORD = 3;
    SLOTS_WORD = 4;
    RESET_WORD = 5;
    TRAVEL_WORD = 6;
    COUNTER_WORD = 7;
    TABLE_WORD = COUNTER_WORD + 1;
    HISTORY_WORD = BLOCK_WORDS;
    POSE_WORD = 2 * BLOCK_WORDS;
    REFERENCE_WORD = 3 * BLOCK_WORDS;
    ROW_WORDS = 3 * 4;
    MAX_SLOTS = u32::BITS as usize; // One availability mask per record.
    PASS_UPDATE = 1;
    PASS_DUPLICATE = 2;
}

pub fn write_layout() {
    let mut out = header();
    out.push_str("#ifdef __cplusplus\ninline int fixture_count(const std::string& name) {\n");
    let names = fs::read_to_string("variants.txt").unwrap();
    for name in ["soft", "cloth"].into_iter().chain(names.lines().filter_map(|l| l.split(' ').next())) {
        let bytes = fs::metadata(format!("{name}.bin")).unwrap().len();
        let stride = size_of::<[u32; RECORD_WORDS]>() as u64;
        assert!(bytes > 0 && bytes.is_multiple_of(stride));
        writeln!(out, "    if (name == \"{name}\") return {};", bytes / stride).unwrap();
    }
    out.push_str("    return -1;\n}\n#endif\n");
    fs::write("replay_layout.h", out).unwrap();
}
