// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

ByteAddressBuffer src : register(t0);
RWByteAddressBuffer buf : register(u0);
Affine pose_of(uint s) {
    uint a = 4096 + s * 48;
    float4 x = asfloat(src.Load4(a)), y = asfloat(src.Load4(a + 16)), z = asfloat(src.Load4(a + 32));
    return affine_of(float3x3(x.xyz, y.xyz, z.xyz), float3(x.w, y.w, z.w));
}
void write_row(uint s, float3x3 m, float3 t) {
    uint a = 4096 + s * 48;
    [unroll] for (uint j = 0; j < 3; j++) buf.Store4(a + 16 * j, asuint(float4(m[j], t[j])));
}
