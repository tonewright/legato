// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

#include "cloth_step.hlsli"
#include "rows.hlsli"

uint cw(uint w) { return src.Load(table_byte(w)); }
float3 cvec(uint w) { return asfloat(src.Load3(table_byte(w))); }
float3 kept(uint w) { return asfloat(src.Load3(history_byte(w))); }
void keep(uint w, float3 v) { buf.Store3(history_byte(w), asuint(v)); }
float3 row_t(uint s) { return pose_of(s).t; }
Affine row_of(uint s, float3 origin) {
    Affine a = pose_of(s);
    a.t -= origin;
    return a;
}
uint cloth_state(uint w) { return src.Load(history_byte(w)); }
void cloth_clock(uint stood, uint now, uint owed) { buf.Store3(history_byte(0), uint3(stood, now, owed)); }
void cloth_put(uint s, float3x3 m, float3 t) { write_row(s, m, t); }
[numthreads(MOST_BONES, 1, 1)] void main(uint lane : SV_GroupIndex) {
    cloth_swing(lane, control(TIME_WORD), control(SLOTS_WORD), control(STEP_WORD) != 0, control(PREVIOUS_WORD) != 0);
}
