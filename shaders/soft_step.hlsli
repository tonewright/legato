// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

static const uint TABLE_BASE = 0;
#include "soft_common.hlsli"

groupshared Moved gs_moved[MOST_BONES];

Moving moving_of(uint b)
{
    const uint at = b * KEPT_WORDS;
    Moving     h;
    h.way    = asfloat(soft_kept3(at + KEPT_WAY));
    h.speed  = asfloat(soft_kept3(at + KEPT_SPEED));
    h.before = asfloat(soft_kept3(at + KEPT_BEFORE));
    h.tip    = asfloat(soft_kept3(at + KEPT_TIP));
    h.goes   = asfloat(soft_kept3(at + KEPT_GOES));
    h.stood  = soft_kept(at + KEPT_STOOD);
    h.time   = soft_kept(at + KEPT_TIME);
    return h;
}

void keep(uint b, Moving h)
{
    const uint at = b * KEPT_WORDS;
    soft_keep3(at + KEPT_WAY, asuint(h.way));
    soft_keep3(at + KEPT_SPEED, asuint(h.speed));
    soft_keep3(at + KEPT_BEFORE, asuint(h.before));
    soft_keep3(at + KEPT_TIP, asuint(h.tip));
    soft_keep3(at + KEPT_GOES, asuint(h.goes));
    soft_keep(at + KEPT_TIME, h.time);
    soft_keep(at + KEPT_STOOD, h.stood);
}

void soft_swing(uint lane, uint now, bool steps, bool earlier, bool fresh, float3 travel)
{
    uint bones = min(soft_word(SOFT_BONES), MOST_BONES);
    bool mine = lane < bones;
    uint rec = bone_at(mine ? lane : 0);
    Moving h = (Moving)0;
    if (mine) h = moving_of(lane);
    uint elapsed = now - h.time;
    bool lasts = !(fresh && elapsed != 0) && elapsed <= soft_word(SOFT_GAP);
    bool behind = earlier && elapsed == 0;
    steps = mine && steps && (elapsed != 0 || h.stood == NOTHING);
    if (lane == 0) gs_jumped = 0;
    GroupMemoryBarrierWithGroupSync();
    uint slot = mine ? soft_word(rec + BONE_SLOT) : 0;
    Affine skin = identity_affine();
    float3 tip = 0;
    bool held = false;
    if (mine) held = sample_tip(rec, slot, steps, h, travel, skin, tip);
    AllMemoryBarrierWithGroupSync();
#ifdef LEGATO_OBSERVE_JUMP
    if (lane == 0 && gs_jumped != 0) LEGATO_OBSERVE_JUMP(now);
#endif
    Spring spring = (Spring)0;
    Lever lever = (Lever)0;
    if (mine) {
        spring = spring_of(rec);
        lever = lever_of(rec, skin);
        if (steps) {
            advance_spring(h, now, held, lasts, spring, lever, tip, travel);
            keep(lane, h);
        } else if (!lasts) h = (Moving)0;
        gs_moved[lane] = shown(spring, lever, behind ? h.before : h.way, false);
        if (!held) gs_moved[lane].m = float3x3(1,0,0,0,1,0,0,0,1);
    }
    GroupMemoryBarrierWithGroupSync();
    if (!mine) return;
    uint adds = soft_word(rec + BONE_ADDS);
    if (!held) {
        if (adds != SOFT_NONE) soft_put(lane, adds, (float3x3)0, 0);
        return;
    }
    Moved all = gs_moved[lane];
#ifdef LEGATO_OBSERVE_STEP
    if (steps && !earlier && spring.beat > 0.0 && lever.size > 0.0)
        LEGATO_OBSERVE_STEP(lane, spring, lever, all, adds != SOFT_NONE);
#endif
    bool passive = spring.influence == 0.0;
    // A set's bone is carried only by one before it, so the walk up ends within its length.
    uint up = soft_word(rec + BONE_AFTER);
    [loop] for (uint k = 0; k < MOST_BONES && up < bones; ++k) {
        if (passive) passive = soft_float(bone_at(up) + BONE_INFLUENCE) == 0.0;
        const Moved by = gs_moved[up];
        all.m          = mul(by.m, all.m);
        all.to         = by.to + mul(by.m, all.to - by.from);
        up             = soft_word(bone_at(up) + BONE_AFTER);
    }
    if (passive) {
        passive_row(lane, slot, adds, skin);
        return;
    }
    if (adds == SOFT_NONE) {
        soft_put(lane, slot, mul(all.m, skin.m), all.to + mul(all.m, skin.t - all.from));
        return;
    }
    // Taken from the turn and not from two rows apart, whose places in the world leave a float no millimetre.
    const float3x3 turned = all.m - float3x3(1, 0, 0, 0, 1, 0, 0, 0, 1);
    soft_put(lane, adds, mul(turned, skin.m), all.to - all.from + mul(turned, skin.t - all.from));
}
