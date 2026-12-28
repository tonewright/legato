// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

#include "replay_layout.h"
static const uint WORD_BYTES = 4, VECTOR_BYTES = 4 * WORD_BYTES;
ByteAddressBuffer src : register(t0);
RWByteAddressBuffer buf : register(u0);
Affine pose_of(uint s) {
    uint a = WORD_BYTES * (POSE_WORD + s * ROW_WORDS);
    float4 x = asfloat(src.Load4(a)), y = asfloat(src.Load4(a + VECTOR_BYTES)), z = asfloat(src.Load4(a + 2 * VECTOR_BYTES));
    return affine_of(float3x3(x.xyz, y.xyz, z.xyz), float3(x.w, y.w, z.w));
}
void write_row(uint s, float3x3 m, float3 t) {
    uint a = WORD_BYTES * (POSE_WORD + s * ROW_WORDS);
    [unroll] for (uint j = 0; j < 3; j++) buf.Store4(a + VECTOR_BYTES * j, asuint(float4(m[j], t[j])));
}
uint control(uint word) { return src.Load(WORD_BYTES * word); }
uint table_byte(uint word) { return WORD_BYTES * (TABLE_WORD + word); }
uint history_byte(uint word) { return WORD_BYTES * (HISTORY_WORD + word); }
