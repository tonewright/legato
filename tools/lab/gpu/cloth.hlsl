// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

#include "cloth_step.hlsli"
#include "rows.hlsli"

uint cw(uint w) { return src.Load(32 + 4 * w); }
float3 cvec(uint w) { return asfloat(src.Load3(32 + 4 * w)); }
float3 kept(uint w) { return asfloat(src.Load3(2048 + 4 * w)); }
void keep(uint w, float3 v) { buf.Store3(2048 + 4 * w, asuint(v)); }
float3 row_t(uint s) { return pose_of(s).t; }
Affine row_of(uint s, float3 origin) {
    Affine a = pose_of(s);
    a.t -= origin;
    return a;
}
uint cloth_state(uint w) { return src.Load(2048 + 4 * w); }
void cloth_clock(uint stood, uint now, uint owed) { buf.Store3(2048, uint3(stood, now, owed)); }
void cloth_put(uint s, float3x3 m, float3 t) { write_row(s, m, t); }
[numthreads(128, 1, 1)] void main(uint lane : SV_GroupIndex) {
    cloth_swing(lane, src.Load(0), src.Load(16), src.Load(4) != 0, src.Load(8) != 0);
}
