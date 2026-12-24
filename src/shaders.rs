// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! HLSL source files with flat, relative includes. Bind storage in the consuming shader.
//! Each entry uses a separate compilation unit. See the GPU contract in the repository.

/// The include name and contents of every file needed by the two solver kernels.
pub const HEADERS: &[(&str, &str)] = &[
    ("drive_math.hlsli", include_str!("../shaders/drive_math.hlsli")),
    ("soft_table.hlsli", include_str!("../shaders/soft_table.hlsli")),
    ("soft_step.hlsli", include_str!("../shaders/soft_step.hlsli")),
    ("cloth_table.hlsli", include_str!("../shaders/cloth_table.hlsli")),
    ("cloth_step.hlsli", include_str!("../shaders/cloth_step.hlsli")),
];
