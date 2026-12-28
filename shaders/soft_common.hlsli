// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

// Spring math and host callbacks shared by both dispatchers.
#include "soft_table.hlsli"
#include "drive_math.hlsli"

uint   soft_word(uint word);
uint3  soft_words3(uint word);
uint   soft_kept(uint word);
uint3  soft_kept3(uint word);
void   soft_keep(uint word, uint v);
void   soft_keep3(uint word, uint3 v);
bool   soft_row(uint slot, out Affine skin);
void   soft_put(uint lane, uint slot, float3x3 m, float3 t);

float  soft_float(uint word) { return asfloat(soft_word(word)); }
float3 soft_vec(uint word) { return asfloat(soft_words3(word)); }
uint   bone_at(uint b) { return TABLE_BASE + SOFT_HEADER + b * SOFT_BONE_WORDS; }

// Match soft.rs for directional energy and near-zero transverse offsets.
static const float STRETCH_RESISTANCE = 0.5, LIMIT_START = 0.5;
static const float SWING_RADII = 1.5, MIN_TURN_RATIO = 1e-9;
static const float MICROS_TO_SECONDS = 1e-6;
static const uint NOTHING = 0, PLACE = 1, MOTION = 2;

struct Moving {
    float3 way, speed, before, tip, goes;
    uint   stood, time;
};

struct Moved {
    float3x3 m;
    float3   from, to;
};

struct Lever {
    float3 from, along;
    float  size;
};

struct Spring {
    float decay, beat, limit, stretch, influence;
    bool directional;
};

groupshared uint  gs_jumped;
Lever lever_of(uint rec, Affine skin)
{
    Lever        l;
    const float3 bone = mul(skin.m, soft_vec(rec + BONE_TIP) - soft_vec(rec + BONE_JOINT));
    l.from  = apply(skin, soft_vec(rec + BONE_JOINT));
    l.size  = length(bone);
    l.along = l.size > 0.0 ? bone / l.size : float3(0, 0, 0);
    return l;
}

Spring spring_of(uint rec)
{
    Spring b;
    b.decay   = soft_float(rec + BONE_DECAY);
    b.beat    = soft_float(rec + BONE_BEAT);
    b.directional = b.beat < 0.0;
    b.beat    = abs(b.beat);
    b.limit   = soft_float(rec + BONE_LIMIT);
    b.stretch = soft_float(rec + BONE_STRETCH);
    b.influence = soft_float(rec + BONE_INFLUENCE);
    return b;
}

float strain(Spring b, Lever l, float3 way)
{
    const float3 share = way / (l.size * b.limit);
    return l.size > 0.0 ? dot(share, share) : 0.0;
}

// As soft::driven_speed: resist lengthwise motion and ease a strike into the remaining energy budget.
float3 driven_speed(Spring b, Lever l, Moving h, float3 change)
{
    const float  resist = b.stretch > 0.0 ? STRETCH_RESISTANCE : 1.0;
    const float3 speed = h.speed - change + l.along * (resist * dot(change, l.along));
    const float3 shift = h.way * b.decay, u = speed + shift;
    const float  reach = SWING_RADII * b.limit * l.size;
    const float  potential = dot(h.way, h.way) * (1.0 + 0.5 * strain(b, l, h.way));
    const float  peak = reach * reach * (1.0 + 0.5 * SWING_RADII * SWING_RADII);
    const float  budget = b.beat * b.beat * max(0.0, peak - potential);
    const float  kinetic = dot(u, u);
    const float3 before = h.speed + shift;
    const float  start = max(LIMIT_START * budget, dot(before, before));
    if (kinetic > start) {
        const float room = max(0.0, budget - start), extra = kinetic - start;
        const float kept = start + room * (extra / (room + extra));
        return u * sqrt(kept / kinetic) - shift;
    }
    return speed;
}

float holds(Spring b, Lever l, float3 way, float3 speed)
{
    const float3 u = speed + way * b.decay;
    return dot(u, u) + b.beat * b.beat * dot(way, way) * (1.0 + 0.5 * strain(b, l, way));
}

void turn_on(Spring b, float strained, inout float3 way, inout float3 speed, float seconds)
{
    const float  stiff = sqrt(1.0 + strained), decay = b.decay * stiff, beat = b.beat * stiff;
    const float  left = exp(-decay * seconds), c = left * cos(beat * seconds), s = left * sin(beat * seconds) / beat;
    const float3 was = way;
    way              = was * (c + decay * s) + speed * s;
    speed            = speed * (c - decay * s) - was * ((decay * decay + beat * beat) * s);
}

// A stiffness taken at one place of a step can feed a short swing without end at a low frame rate, so no part of a
// step ends with more than a damped spring keeps.
void swing_on(Spring b, Lever l, inout Moving h, float seconds)
{
    if (b.beat == 0.0) {
        h.way = h.speed = float3(0, 0, 0);
        return;
    }
    const float part = seconds / STEP_PARTS, kept = exp(-2.0 * b.decay * part);
    [unroll] for (uint k = 0; k < STEP_PARTS; ++k) {
        const float most   = holds(b, l, h.way, h.speed) * kept;
        float3      midway = h.way, unused = h.speed;
        turn_on(b, strain(b, l, h.way), midway, unused, 0.5 * part);
        turn_on(b, strain(b, l, midway), h.way, h.speed, part);
        const float now = holds(b, l, h.way, h.speed);
        if (now > most) {
            const float keeps = sqrt(most / now);
            h.way *= keeps;
            h.speed *= keeps;
        }
    }
}

// The intrinsic is not used, as WARP's runs past one.
float eased(float x)
{
    return 1.0 - 2.0 / (exp(2.0 * x) + 1.0);
}

Moved shown(Spring b, Lever l, float3 way, bool direct)
{
    Moved own;
    own.from = own.to = l.from;
    own.m             = float3x3(1, 0, 0, 0, 1, 0, 0, 0, 1);
    if (b.influence == 0.0 || b.beat == 0.0 || !(l.size > 0.0)) return own;
    const float3 along = l.along;
    const float  far   = dot(way, along);
    const float3 aside = way - along * far;
    const float  off   = length(aside);
    // Match MIN_TURN_RATIO in soft.rs before normalizing the transverse offset.
    const float  turn  = off > MIN_TURN_RATIO * l.size ? b.influence * b.limit * eased(off / l.size / b.limit) : 0.0;
    if (direct) {
        if (turn > 0.0) own.m = to_matrix(float4(cos(0.5*turn), cross(along,aside)*(sin(0.5*turn)/off)));
        if (b.stretch == 0.0) return own;
    } else {
        const float3 toward = turn > 0.0 ? along * cos(turn) + aside * (sin(turn) / off) : along;
        own.m = to_matrix(between(along,toward));
    }
    const float  size   = b.stretch > 0.0 ? 1.0 + b.influence * b.stretch * eased(far / l.size / b.stretch) : 1.0;
    const float  thin   = 1.0 / sqrt(size);
    float3x3     grown  = float3x3(along * along.x, along * along.y, along * along.z) * (size - thin);
    grown[0][0] += thin;
    grown[1][1] += thin;
    grown[2][2] += thin;
    own.m = mul(own.m, grown);
    return own;
}

// All lanes finish checking tips before any lane advances a spring.
bool sample_tip(uint rec, uint slot, bool steps, Moving h, float3 travel, out Affine skin, out float3 tip)
{
    tip = 0;
    bool held = soft_row(slot, skin);
    if (held) {
        tip = apply(skin, soft_vec(rec + BONE_TIP));
        if (steps && h.stood != NOTHING && length(tip - h.tip + travel) > soft_float(TABLE_BASE + SOFT_JUMP))
            InterlockedOr(gs_jumped, 1);
    }
    return held;
}

void advance_spring(inout Moving h, uint now, bool held, bool lasts, Spring spring, Lever lever,
                    float3 tip, float3 travel)
{
    uint elapsed = now - h.time;
    // Preserve the last visible sample on dropout and through same-instant submissions.
    const float3 prior = elapsed == 0 ? h.before : h.way;
    if (!held) {
        h = (Moving)0;
        if (lasts && gs_jumped == 0) h.before = prior;
    } else if (lasts && gs_jumped == 0 && h.stood != NOTHING) {
        const float  seconds = elapsed * MICROS_TO_SECONDS;
        const float3 goes    = (tip - h.tip + travel) / seconds;
        h.before             = h.way;
        if (h.stood == MOTION && spring.beat > 0.0) {
            const float3 change = goes - h.goes;
            h.speed = spring.directional && lever.size > 0.0 ? driven_speed(spring, lever, h, change) : h.speed - change;
        }
        swing_on(spring, lever, h, seconds);
        h.goes  = goes;
        h.tip   = tip;
        h.stood = MOTION;
    } else {
        h       = (Moving)0;
        if (elapsed == 0) h.before = prior;
        h.tip   = tip;
        h.stood = PLACE;
    }
    h.time = now;
}

void passive_row(uint lane, uint slot, uint adds, Affine skin)
{
    if (adds != SOFT_NONE) soft_put(lane, adds, (float3x3)0, 0);
#ifdef LEGATO_COPY_INPUT
    else LEGATO_COPY_INPUT(lane, slot);
#else
    else soft_put(lane, slot, skin.m, skin.t);
#endif
}
