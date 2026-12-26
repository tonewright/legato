// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

#include "soft_step.hlsli"
#include "rows.hlsli"

uint soft_word(uint w) { return src.Load(32 + 4 * w); }
uint3 soft_words3(uint w) { return src.Load3(32 + 4 * w); }
uint soft_kept(uint w) { return src.Load(2048 + 4 * w); }
uint3 soft_kept3(uint w) { return src.Load3(2048 + 4 * w); }
void soft_keep(uint w, uint v) { buf.Store(2048 + 4 * w, v); }
void soft_keep3(uint w, uint3 v) { buf.Store3(2048 + 4 * w, v); }
bool soft_row(uint s, out Affine skin) {
    skin = pose_of(s);
    return (src.Load(12) & (1u << s)) != 0;
}
void soft_put(uint lane, uint s, float3x3 m, float3 t) { write_row(s, m, t); }
[numthreads(32, 1, 1)] void main(uint lane : SV_GroupIndex) {
    soft_swing(lane, src.Load(0), src.Load(4) != 0, src.Load(8) != 0, false, float3(asfloat(src.Load(24)), 0, 0));
}
