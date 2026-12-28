// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

// Driven history is planar. Adjacent lanes read adjacent vectors in each plane.
// Previous output lives in the row cache, so there is no "before" plane.
static const uint STOOD_PLANE = 12; // way, speed, tip and velocity each take three words
static const uint TIME_PLANE = STOOD_PLANE + 1;
uint driver_at(uint bones, uint driver)
{
    return DRIVEN_HEADER + SOFT_HEADER + bones * SOFT_BONE_WORDS + driver * DRIVER_WORDS;
}
Moving moving_of(uint b)
{
    uint n = soft_word(TABLE_BASE + SOFT_BONES);
    uint v = 3*b, stride = 3*n;
    Moving h = (Moving)0;
    h.tip = asfloat(soft_kept3(v + 2*stride));
#ifndef LEGATO_DRIVEN_SPRINGLESS
    h.way = asfloat(soft_kept3(v));
    h.speed = asfloat(soft_kept3(v + stride));
    h.goes = asfloat(soft_kept3(v + 3*stride));
#endif
    h.stood = soft_kept(b + STOOD_PLANE*n);
    h.time = soft_kept(b + TIME_PLANE*n);
    return h;
}
void keep(uint b, Moving h, bool dynamicSpring, uint priorStood)
{
    uint n = soft_word(TABLE_BASE + SOFT_BONES);
    uint v = 3*b, stride = 3*n;
    // Springless bones still need the tip for jumps and time for late rows.
    if (dynamicSpring) {
        soft_keep3(v,asuint(h.way));
        soft_keep3(v + stride,asuint(h.speed));
        soft_keep3(v + 3*stride,asuint(h.goes));
    }
    soft_keep3(v + 2*stride,asuint(h.tip));
    if (priorStood != h.stood) soft_keep(b + STOOD_PLANE*n,h.stood);
    soft_keep(b + TIME_PLANE*n,h.time);
}

static const uint SAVED_AFFINE_WORDS = 12;
static const uint ROW_INDEX = 1, CURRENT_VALID = 2, PREVIOUS_VALID = 4, INPUT_VALID = 8;

// Cache the composed row once per step. Store translation relative to the
// input origin so the previous pose can be rebased without an extra solve.
uint saved_base(uint lane, uint bones)
{
    return bones * DRIVEN_SPRING_STATE + soft_word(DRIVER_COUNT) * DRIVER_STATE + lane;
}
// Flags come first, followed by two sets of four float3 planes.
uint row_address(uint at, uint lane, uint bones, uint index)
{
    uint base = at - lane + bones;
    return base + index * SAVED_AFFINE_WORDS * bones + 3*lane;
}
uint rotate_saved(uint at, uint flags, uint bones, uint lane, bool advance, bool same, bool active, bool partial)
{
    if (!same) {
        uint prior = advance && (flags & CURRENT_VALID) ? PREVIOUS_VALID : 0u;
        flags = ((flags ^ ROW_INDEX) & ROW_INDEX) | prior;
    }
    soft_keep(at, (flags & (ROW_INDEX | PREVIOUS_VALID)) | (active ? CURRENT_VALID : 0u) | (partial ? INPUT_VALID : 0u));
    return row_address(at, lane, bones, flags & ROW_INDEX);
}
void save_row(uint at, uint stride, float3x3 m, float3 t)
{
    soft_keep3(at,asuint(m[0]));
    soft_keep3(at+stride,asuint(m[1]));
    soft_keep3(at+2*stride,asuint(m[2]));
    soft_keep3(at+3*stride,asuint(t));
}
Affine load_row(uint p, uint stride)
{
    float3x3 m = float3x3(asfloat(soft_kept3(p)),asfloat(soft_kept3(p+stride)),asfloat(soft_kept3(p+2*stride)));
    return affine_of(m,asfloat(soft_kept3(p+3*stride)));
}
// The third row is the accepted input, independent of output rotation.
static const uint INPUT_ROW = 2;
void emit_saved(uint lane, uint bones, uint p, uint slot, uint adds, Affine skin, bool held, bool available)
{
    if (held && available) {
        Affine row = load_row(p,3*bones);
        if (adds == SOFT_NONE) soft_put(lane,slot,row.m,skin.t+row.t);
        else soft_put(lane,adds,row.m,row.t);
    } else if (held || adds != SOFT_NONE) {
        passive_row(lane,slot,adds,skin);
    }
}
void read_previous(uint lane, uint now, bool fresh)
{
    uint bones = soft_word(TABLE_BASE + SOFT_BONES);
    if (lane >= bones) return;
    uint rec = bone_at(lane);
    uint slot = soft_word(rec + BONE_SLOT);
    uint adds = soft_word(rec + BONE_ADDS);
    uint elapsed = now - soft_kept(lane+TIME_PLANE*bones);
    bool same = elapsed == 0;
    uint at = saved_base(lane,bones);
    uint flags = soft_kept(at);
    bool available = same ? (flags & PREVIOUS_VALID) != 0 :
        !fresh && elapsed <= soft_word(TABLE_BASE + SOFT_GAP) && (flags & CURRENT_VALID) != 0;
    Affine skin;
    bool held = soft_row(slot,skin);
    uint p = row_address(at, lane, bones, (flags & ROW_INDEX) ^ (same ? ROW_INDEX : 0u));
    emit_saved(lane,bones,p,slot,adds,skin,held,available);
}
