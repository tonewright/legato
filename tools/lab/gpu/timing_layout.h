// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

// Generated in the timing directory by driven_bench.rs.
#include "fixture.h"

static const uint AFFINE_FLOATS = 12;
static const uint CURRENT = COUNTER + LINE_WORDS;
static const uint PREVIOUS = CURRENT + GROUP_BONES * AFFINE_FLOATS;
static const uint GROUP_WORDS = PREVIOUS + GROUP_BONES * AFFINE_FLOATS;
