// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

// One resident definition, 64 input poses, independent histories and outputs.
#if DRIVEN
#include "driven_step.hlsli"
#else
#include "soft_step.hlsli"
#endif
#include "timing_layout.h"
static const uint ROW_BYTES = 4 * AFFINE_FLOATS;
ByteAddressBuffer src : register(t0);
RWByteAddressBuffer buf : register(u0);
static uint stateBase, sampleBase, outputBase;
groupshared uint frameNumber;

uint soft_word(uint w) {return src.Load(4*w);}
uint3 soft_words3(uint w) {return src.Load3(4*w);}
uint soft_kept(uint w) {return buf.Load(stateBase + 4*w);}
uint3 soft_kept3(uint w) {return buf.Load3(stateBase + 4*w);}
void soft_keep(uint w,uint v) {buf.Store(stateBase + 4*w,v);}
void soft_keep3(uint w,uint3 v) {buf.Store3(stateBase + 4*w,v);}
bool soft_row(uint slot,out Affine skin) {
    uint base=sampleBase+ROW_BYTES*slot;
    float4 a=asfloat(src.Load4(base)), b=asfloat(src.Load4(base+16)), c=asfloat(src.Load4(base+32));
    skin=affine_of(float3x3(a.xyz,b.xyz,c.xyz),float3(a.w,b.w,c.w));
    return true;
}
void soft_put(uint lane,uint slot,float3x3 m,float3 t) {
    [unroll] for (uint j=0;j<3;j++) buf.Store4(outputBase+ROW_BYTES*slot+16*j,asuint(float4(m[j],t[j])));
}
#if DRIVEN && !EARLIER
[numthreads(DRIVEN_THREADS,1,1)]
#else
[numthreads(MOST_BONES,1,1)]
#endif
void main(uint lane:SV_GroupIndex,uint3 group:SV_GroupID) {
    stateBase=group.x*GROUP_WORDS*4;
    if (lane==0) {
        frameNumber=buf.Load(stateBase+COUNTER*4);
        if (!EARLIER) buf.Store(stateBase+COUNTER*4,++frameNumber);
    }
    GroupMemoryBarrierWithGroupSync();
    uint i=(frameNumber-1-EARLIER)%FRAMES;
    sampleBase=TABLE_WORDS*4+ROW_BYTES*SLOTS*i;
    outputBase=stateBase+(EARLIER ? PREVIOUS : CURRENT)*4;
#if DRIVEN
    driven_swing(lane,frameNumber*STEP_US,!EARLIER,EARLIER,false,float3(0,0,0));
#else
    soft_swing(lane,frameNumber*STEP_US,!EARLIER,EARLIER,false,float3(0,0,0));
#endif
}
