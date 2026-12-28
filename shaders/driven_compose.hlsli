// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

static const uint MATRIX_WORDS = 9;
static const float3x3 UNIT_MATRIX = float3x3(1,0,0,0,1,0,0,0,1);

float3x3 coefficients(uint at)
{
    return float3x3(soft_vec(at),soft_vec(at+3),soft_vec(at+6));
}
float3 mapped(uint at, Signal s, bool two, float weight)
{
    float3 cap = soft_vec(at);
#ifdef LEGATO_DRIVEN_BENDS
    // Only the first column contributes to a bend.
    at += MAP_HEADER;
    float3 gain = float3(soft_float(at),soft_float(at+3),soft_float(at+6));
    return weight * clamp(gain*s.a.x,-cap,cap);
#else
    uint flags = soft_word(at+MAP_HEADER-1);
    at += MAP_HEADER;
    // Validation guarantees at least one term. Its coefficients immediately
    // follow the header, so those reads can overlap the term selection.
    bool pose = (flags & POSE_TERM) != 0;
    float3 v = mul(coefficients(at), pose ? s.a : s.da);
    // A second matrix is either the second axis or the one-axis lag.
    // Only a two-axis map with both terms has a third and fourth matrix.
    bool both = flags == (POSE_TERM | LAG_TERM);
    if (two || both) v += mul(coefficients(at+MATRIX_WORDS), two ? (pose ? s.b : s.db) : s.da);
    if (two && both) {
        v += mul(coefficients(at+2*MATRIX_WORDS),s.da);
        v += mul(coefficients(at+3*MATRIX_WORDS),s.db);
    }
    return weight * clamp(v,-cap,cap);
#endif
}
// Only prepared matched groups guarantee both maps and identical limits.
#ifdef LEGATO_DRIVEN_MATCHED
static const bool MATCHED_MAPS = true;
#else
static const bool MATCHED_MAPS = false;
#endif

struct Correction {
    float3 offset, size;
};
Correction correction_of(uint3 t, bool held, inout Spring spring)
{
    Correction c = (Correction)0;
    bool bound = held && t.x != SOFT_NONE;
#ifdef LEGATO_DRIVEN_BENDS
    Signal s = (Signal)0;
    s.a.x = bends[bound ? t.x : 0];
    s.gate = 1;
#else
    Signal s = signals[bound ? t.x : 0];
#endif
    if (bound) {
        spring.influence *= s.gate;
        if (spring.influence > 0) {
            if (MATCHED_MAPS || t.y != SOFT_NONE) c.offset = mapped(t.y,s,s.two,spring.influence);
            if (MATCHED_MAPS || t.z != SOFT_NONE)
                c.size = MATCHED_MAPS ? c.offset : mapped(t.z+MATRIX_WORDS,s,s.two,spring.influence);
        }
    }
    return c;
}
float3x3 scale_rows(float3x3 m, float3 size)
{
    m[0] *= size.x;
    m[1] *= size.y;
    m[2] *= size.z;
    return m;
}
// Keep displacement separate from the world origin even for additive
// descendants. Only the final absolute output adds the origin back.
struct RelativeMotion {
    float3x3 m;
    float3 origin, pivot, shift;
};

RelativeMotion driven_local(uint3 t, Correction c, Affine skin, float3 joint, float3x3 turn)
{
    RelativeMotion own;
    own.m = turn;
    own.origin = skin.t;
    own.pivot = mul(skin.m,joint);
    own.shift = mul(turn, mul(skin.m,c.offset));
    float3x3 inv;
    if (t.z != SOFT_NONE && any(c.size != 0) && checked_inverse(skin.m,inv)) {
        float3x3 axes = coefficients(t.z);
        float3x3 back = scale_rows(mul(transpose(axes),inv),c.size);
        own.m += mul(mul(own.m,mul(skin.m,axes)),back);
    }
    return own;
}
#ifndef LEGATO_SKIP_PARENTS
groupshared RelativeMotion gs_motion[MOST_BONES];

void inherit_motion(uint rec, uint bones, inout RelativeMotion motion, inout bool passive)
{
    uint up = soft_word(rec + BONE_AFTER);
    [loop] for (uint k = 0; k < MOST_BONES && up < bones; ++k) {
        if (passive) passive = soft_float(bone_at(up) + BONE_INFLUENCE) == 0.0;
        RelativeMotion parent = gs_motion[up];
        float3 arm = (motion.origin - parent.origin) + (motion.pivot - parent.pivot);
        motion.shift = parent.shift + mul(parent.m, motion.shift) + mul(parent.m - UNIT_MATRIX, arm);
        motion.m = mul(parent.m, motion.m);
        up = soft_word(bone_at(up) + BONE_AFTER);
    }
}
#endif

// Independent rows can compose in bind space. The inverse cancels against
// the input matrix. Keep its singularity check for identical scale dropout.
void direct_row(uint basis, Correction c, float3 joint, float3x3 skin, float3x3 turn, bool additive,
                out float3x3 result, out float3 delta)
{
    float3x3 posed = mul(turn,skin);
    float3x3 change = mul(turn - UNIT_MATRIX,skin);
    float3x3 inv;
    float3x3 growth = (float3x3)0;
    if (basis != SOFT_NONE && any(c.size != 0) && checked_inverse(skin,inv)) {
        float3x3 axes = coefficients(basis);
        growth = mul(mul(posed,axes),scale_rows(transpose(axes),c.size));
        change += growth;
    }
    delta = mul(posed,c.offset) - mul(change,joint);
    result = additive ? change : posed + growth;
}
