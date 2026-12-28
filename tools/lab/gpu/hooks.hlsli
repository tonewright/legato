// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

// Define every optional host hook so a rename or a type change fails to compile.
RWStructuredBuffer<float4> hook_rows : register(u1);
#define LEGATO_OBSERVE_JUMP(now) hook_rows[0] = asfloat(now)
#define LEGATO_OBSERVE_STEP(lane, spring, lever, own, added) \
    hook_rows[1 + (lane)] = float4((spring).influence, (lever).size, (own).to.x - (own).from.x, (added) ? (own).m[0][0] : 0)
#define LEGATO_COPY_INPUT(lane, slot) hook_rows[1 + (lane)] = (float4)(slot)
