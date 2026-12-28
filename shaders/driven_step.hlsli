// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

// Each update uses one lane per bone and one per driver. A dedicated
// previous read needs only MOST_BONES lanes and never writes history.
#include "driven_table.hlsli"
static const uint TABLE_BASE = DRIVEN_HEADER;
#if defined(LEGATO_DRIVEN_INDEPENDENT) || defined(LEGATO_DRIVEN_MATCHED) || defined(LEGATO_DRIVEN_SPRINGLESS)
#define LEGATO_SKIP_PARENTS
#endif
#include "soft_common.hlsli"
#include "driven_history.hlsli"
#include "driven_signal.hlsli"
#include "driven_compose.hlsli"

void driven_swing(uint lane, uint now, bool steps, bool earlier, bool fresh, float3 travel)
{
    if (earlier) {
        read_previous(lane, now, fresh);
        return;
    }
    uint bones = soft_word(TABLE_BASE + SOFT_BONES);
    bool mine = lane < bones;
    if (lane == 0) { gs_jumped = 0; gs_filled = 0; gs_pending = 0; }
    GroupMemoryBarrierWithGroupSync();
    // Idle and driver lanes can still issue speculative loads.
    uint boneLane = mine ? lane : 0;
    uint rec = bone_at(boneLane);
    Moving h = (Moving)0;
    if (mine) h = moving_of(lane);
    uint elapsed = now - h.time;
    bool same = elapsed == 0;
    bool lasts = same || (!fresh && elapsed <= soft_word(TABLE_BASE + SOFT_GAP));
    bool advance = mine && steps && (!same || h.stood == NOTHING);
    uint3 target = mine ? soft_words3(soft_word(TARGET_AT)+boneLane*TARGET_WORDS) : SOFT_NONE;
    uint cache = saved_base(boneLane,bones);
    uint flags = mine && (steps || same) ? soft_kept(cache) : 0;

    uint driver = lane - MOST_BONES;
    bool samples = lane >= MOST_BONES && driver < soft_word(DRIVER_COUNT);
    Sources input = (Sources)0;
    if (samples) input = gather_driver(bones,driver,steps);
    uint slot = mine ? soft_word(rec + BONE_SLOT) : 0;
    Affine skin = identity_affine();
    float3 tip = 0;
    bool held = false;
    if (mine) held = sample_tip(rec, slot, advance, h, travel, skin, tip);
    // Availability for this output is distinct from the union of accepted
    // inputs. A late parent or driver must refresh the whole affected tree.
    bool accepted = mine && same && (flags & INPUT_VALID) != 0;
    if (accepted && !held) skin = load_row(row_address(cache,lane,bones,INPUT_ROW),3*bones);
    if (advance && !held) InterlockedOr(gs_pending,1);
    if (same && !held) advance = false;
    if (advance && held && same) InterlockedOr(gs_filled,1);
#ifdef LEGATO_SKIP_PARENTS
    GroupMemoryBarrierWithGroupSync();
#else
    AllMemoryBarrierWithGroupSync();
#endif
#ifdef LEGATO_OBSERVE_JUMP
    if (lane == 0 && gs_jumped != 0) LEGATO_OBSERVE_JUMP(now);
#endif
    if (samples) sample_driver(driver, bones, now, steps, fresh, input);
    Spring spring = (Spring)0;
    Lever lever = (Lever)0;
    if (mine) {
#ifdef LEGATO_DRIVEN_SPRINGLESS
        spring.influence = soft_float(rec + BONE_INFLUENCE);
        lever.from = apply(skin, soft_vec(rec + BONE_JOINT));
#else
        spring = spring_of(rec);
        lever = lever_of(rec, skin);
#endif
        if (advance) {
            uint priorStood = h.stood;
            advance_spring(h, now, held, lasts, spring, lever, tip, travel);
            keep(lane, h, spring.beat > 0, priorStood);
        } else if (!lasts) h = (Moving)0;
    }
    GroupMemoryBarrierWithGroupSync();
    // Only incomplete steps can receive late fills. Avoid writing the
    // extra input plane on normal frames, including a complete first step.
    bool partial = gs_pending != 0;
    if (partial && advance && held)
        save_row(row_address(cache,lane,bones,INPUT_ROW),3*bones,skin.m,skin.t);
    Moved swing = (Moved)0;
    Correction correction = (Correction)0;
    RelativeMotion motion = (RelativeMotion)0;
    float3 joint = soft_vec(rec+BONE_JOINT);
    if (mine) {
        correction = correction_of(target,held || accepted,spring);
        swing = shown(spring,lever,h.way,true);
#if !defined(LEGATO_SKIP_PARENTS) || defined(LEGATO_OBSERVE_STEP)
        motion = driven_local(target,correction,skin,joint,swing.m);
#endif
#ifndef LEGATO_SKIP_PARENTS
        if (!held && !accepted) motion.m = UNIT_MATRIX;
        gs_motion[lane] = motion;
#endif
    }
#ifndef LEGATO_SKIP_PARENTS
    GroupMemoryBarrierWithGroupSync();
#endif
    if (!mine) return;
    uint adds = soft_word(rec + BONE_ADDS);
    bool carry = lasts && gs_jumped == 0;
    // A read shows what the last update accepted, even if it can see more rows.
    if (same && gs_filled == 0 && (!steps || h.stood != NOTHING)) {
        uint p = row_address(cache,lane,bones,flags & ROW_INDEX);
        emit_saved(lane,bones,p,slot,adds,skin,held,(flags & CURRENT_VALID) != 0);
        return;
    }
    if (!held) {
        if (adds != SOFT_NONE) soft_put(lane, adds, (float3x3)0, 0);
        // Keep masked outputs untouched even when refreshing their history.
        if (steps && !same) rotate_saved(cache,flags,bones,lane,carry,false,false,false);
        if (!accepted || !steps) return;
    }
#ifdef LEGATO_OBSERVE_STEP
    if (advance && spring.beat > 0.0 && lever.size > 0.0) {
        Moved observed = swing;
        observed.m = motion.m;
        observed.to += motion.shift;
        LEGATO_OBSERVE_STEP(lane, spring, lever, observed, adds != SOFT_NONE);
    }
#endif
    bool passive = spring.influence == 0.0;
#ifndef LEGATO_SKIP_PARENTS
    inherit_motion(rec, bones, motion, passive);
#endif
    uint saved = 0;
    if (steps) saved = rotate_saved(cache,flags,bones,lane,carry,same,!passive,partial);
    if (passive) {
        if (held) passive_row(lane,slot,adds,skin);
        return;
    }
#ifdef LEGATO_SKIP_PARENTS
    float3x3 result;
    float3 delta;
    direct_row(target.z,correction,joint,skin.m,swing.m,adds!=SOFT_NONE,result,delta);
#else
    float3x3 change = motion.m - UNIT_MATRIX;
    float3x3 result = mul(adds != SOFT_NONE ? change : motion.m, skin.m);
    float3 delta = motion.shift - mul(change, motion.pivot);
#endif
    if (steps) save_row(saved,3*bones,result,delta);
    if (held) soft_put(lane, adds == SOFT_NONE ? slot : adds, result, adds == SOFT_NONE ? skin.t+delta : delta);
}
#undef LEGATO_SKIP_PARENTS
