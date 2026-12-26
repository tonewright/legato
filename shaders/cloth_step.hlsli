// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

// One group per cloth set. Poses are relative to the first row's origin for precision.
#include "cloth_table.hlsli"
#include "drive_math.hlsli"

uint   cw(uint word);
float3 cvec(uint word);
float3 kept(uint word);
void   keep(uint word, float3 v);
float3 row_t(uint slot);
Affine row_of(uint slot, float3 origin);
uint   cloth_state(uint word);
void   cloth_clock(uint stood, uint now, uint owed);
void   cloth_put(uint slot, float3x3 m, float3 t);

struct Posed {
    float3 joint, aim, pull;
};

groupshared uint     gs_past, gs_jumped;
groupshared Posed    gs_was[MOST_BONES], gs_now[MOST_BONES];
groupshared float3   gs_tip[MOST_BONES], gs_speed[MOST_BONES], gs_aim[MOST_BONES], gs_target[MOST_BONES], gs_held[MOST_BONES];
groupshared float3x3 gs_turn[MOST_BONES];
groupshared float3   gs_from_was[MOST_CAPSULES], gs_to_was[MOST_CAPSULES], gs_from[MOST_CAPSULES], gs_to[MOST_CAPSULES];
groupshared float    gs_radius[MOST_CAPSULES];
groupshared float3   gs_row_off[MOST_ROWS], gs_row_speed[MOST_ROWS];

static float3 g_origin;

static const float3x3 UNTURNED = float3x3(1, 0, 0, 0, 1, 0, 0, 0, 1);

float cf(uint word) { return asfloat(cw(word)); }
uint   bone_at(uint b) { return CLOTH_HEADER + b * CLOTH_BONE_WORDS; }
uint   kept_at(uint b) { return KEPT_HEADER + b * KEPT_BONE_WORDS; }

struct Spring {
    float held, carried, slowed, back, pushed;
};

Spring spring_of(uint rec, float time, bool tick)
{
    Spring s;
    if (tick) {
        s.held    = cf(rec + BONE_SPRING);
        s.carried = cf(rec + BONE_SPRING + 1);
        s.slowed  = cf(rec + BONE_SPRING + 2);
        s.back    = cf(rec + BONE_SPRING + 3);
        s.pushed  = cf(rec + BONE_SPRING + 4);
        return s;
    }
    const float omega = cf(rec + BONE_OMEGA), decay = cf(rec + BONE_DAMP) * omega, square = omega * omega;
    const float apart = square - decay * decay;
    float       even, odd;
    if (apart > 0.0) {
        const float turn = sqrt(apart), fades = exp(-decay * time);
        even = fades * cos(turn * time);
        odd  = turn * time > 1e-3 ? fades * sin(turn * time) / turn : fades * time;
    } else {
        const float split = sqrt(-apart), slow = exp(-(decay - split) * time), fast = exp(-(decay + split) * time);
        even = 0.5 * (slow + fast);
        odd  = split * time > 1e-2 ? 0.5 * (slow - fast) / split : time * exp(-decay * time);
    }
    s.held    = even + decay * odd;
    s.carried = odd;
    s.slowed  = even - decay * odd;
    s.back    = square * odd;
    // One less nearly one keeps few digits of a float32: a slow bone's push is its series.
    const float d = decay * time, w = square * time * time;
    s.pushed = max(d, omega * time) > 0.2
                   ? (1.0 - s.held) / square
                   : time * time * (0.5 - d / 3.0 + (4.0 * d * d - w) / 24.0 + (4.0 * d * w - 8.0 * d * d * d) / 120.0);
    return s;
}

struct Hung {
    float3 tip, hangs, way;
};

float3 unit_or(float3 a, float3 none)
{
    float3 u;
    return unit_of(a, u) ? u : none;
}

Hung hung(uint rec, float3 joint, float3 target, float3 tip, float at, float span)
{
    Hung       h;
    const uint capsules = cw(CLOTH_CAPSULES);
    const bool usable = span > 1e-12 && isfinite(span);
    h.hangs = unit_or(target - joint, cvec(CLOTH_DOWN));
    [loop] for (uint c = 0; c < capsules; ++c) {
        const float  radius = gs_radius[c];
        const float3 a = lerp(gs_from_was[c], gs_from[c], at), along = lerp(gs_to_was[c], gs_to[c], at) - a;
        const float  size = dot(along, along);
        const float3 near = a + along * (size > 0.0 ? saturate(dot(tip - a, along) / size) : 0.0), off = tip - near;
        if (length(off) < radius) tip = near + unit_or(off, unit_or(cross(along, h.hangs), h.hangs)) * radius;
    }
    h.way             = unit_or(tip - joint, h.hangs);
    const float cosine = dot(h.way, h.hangs), level = cf(rec + BONE_ALONG);
    if (cosine < level) {
        const float3 side = unit_or(h.way - h.hangs * cosine, unit_or(cross(h.hangs, float3(1, 0, 0)), float3(0, 1, 0)));
        h.way = h.hangs * level + side * cf(rec + BONE_WIDE);
    }
    h.tip = joint + h.way * (usable ? span : cf(rec + BONE_LENGTH));
    return h;
}

void swing_chain(uint chain, float time, bool tick, float at, float middle)
{
    const uint rec_of = cw(CLOTH_CHAIN_AT) + chain * CHAIN_WORDS, root = cw(rec_of + CHAIN_FIRST), bones = cw(rec_of + CHAIN_COUNT);
    const float each = 1.0 / time;
    [loop] for (uint k = root; k < root + bones; ++k) {
        const uint   rec = bone_at(k);
        const float3 driven = lerp(gs_was[k].joint, gs_now[k].joint, at), aim = lerp(gs_was[k].aim, gs_now[k].aim, at);
        const float3 pull  = lerp(gs_was[k].pull, gs_now[k].pull, middle);
        const float3 joint = k == root ? driven : gs_tip[k - 1];
        float3       target = aim;
        if (k != root) target = joint + mul(gs_turn[k - 1], aim - driven);
        const float3 goes = (aim - gs_aim[k]) * each, moves = (target - gs_target[k]) * each;
        const float3 push = pull + (goes - moves) * (2.0 * cf(rec + BONE_DAMP) * cf(rec + BONE_OMEGA));
        const float3 off = gs_tip[k] - gs_target[k], speed = gs_speed[k] - moves;
        const Spring s   = spring_of(rec, time, tick);
        const float3 free = target + off * s.held + speed * s.carried + push * s.pushed;
        const float span = lerp(length(gs_was[k].aim - gs_was[k].joint), length(gs_now[k].aim - gs_now[k].joint), at);
        const Hung   h    = hung(rec, joint, target, free, at, span);
        gs_speed[k]       = moves + speed * s.slowed - off * s.back + push * s.carried + (h.tip - free) * each;
        const float3x3 turn = to_matrix(between(h.hangs, h.way));
        gs_turn[k] = turn;
        if (k != root) gs_turn[k] = mul(turn, gs_turn[k - 1]);
        gs_tip[k]    = h.tip;
        gs_aim[k]    = aim;
        gs_target[k] = target;
    }
}

void row_sum(uint row, float share)
{
    const uint rec = cw(CLOTH_ROW_AT) + row * RING_ROW_WORDS, at = cw(rec + ROW_AT), bones = cw(rec + ROW_COUNT);
    float3     off = float3(0, 0, 0), speed = float3(0, 0, 0);
    [loop] for (uint i = 0; i < bones; ++i) {
        const uint k = cw(at + i);
        off += gs_tip[k] - gs_aim[k];
        speed += gs_speed[k];
    }
    gs_row_off[row]   = off * (share / bones);
    gs_row_speed[row] = speed * (share / bones);
}

void cloth_swing(uint lane, uint now, uint rows, bool advance, bool earlier)
{
    const uint bones = min(cw(CLOTH_BONES), MOST_BONES), chains = min(cw(CLOTH_CHAINS), MOST_BONES);
    const uint capsules = min(cw(CLOTH_CAPSULES), MOST_CAPSULES), ring_rows = min(cw(CLOTH_ROWS), MOST_ROWS);
    const bool mine = lane < bones, capsuled = lane < capsules;
    const uint rec = bone_at(lane), round = cw(CLOTH_CAPSULE_AT) + lane * CAPSULE_WORDS, own = kept_at(lane);
    const uint round_kept = kept_at(bones) + lane * KEPT_CAPSULE_WORDS;
    if (lane == 0) gs_past = gs_jumped = 0;
    GroupMemoryBarrierWithGroupSync();
    if ((mine && cw(rec + BONE_SLOT) >= rows) || (capsuled && cw(round + CAPSULE_SLOT) >= rows)) InterlockedOr(gs_past, 1);
    GroupMemoryBarrierWithGroupSync();
    if (gs_past != 0) return;

    const uint   stood = cloth_state(KEPT_STOOD), elapsed = now - cloth_state(KEPT_TIME);
    const int    owed  = asint(cloth_state(KEPT_OWED));
    const float3 from  = kept(KEPT_ORIGIN);
    const bool   steps = advance && (elapsed != 0 || stood == 0);
    bool         lasts = stood != 0 && elapsed <= cw(CLOTH_GAP);
    g_origin           = row_t(cw(bone_at(0) + BONE_SLOT));

    Affine skin = identity_affine(), root = identity_affine();
    if (mine) {
        skin = row_of(cw(rec + BONE_SLOT), g_origin);
        root = row_of(cw(bone_at(cw(rec + BONE_ROOT)) + BONE_SLOT), g_origin);
    }
    float3 before = float3(0, 0, 0), share = float3(0, 0, 0);
    if (steps) {
        const float3 shift = from - g_origin, gravity = cvec(CLOTH_GRAVITY);
        if (mine) {
            gs_now[lane].joint = apply(skin, cvec(rec + BONE_JOINT));
            gs_now[lane].aim   = apply(skin, cvec(rec + BONE_TIP));
            gs_now[lane].pull  = gravity - mul(to_matrix(from_matrix(skin.m)), gravity);
            gs_was[lane].joint = kept(own + KEPT_JOINT) + shift;
            gs_was[lane].aim   = kept(own + KEPT_DRIVEN) + shift;
            gs_was[lane].pull  = kept(own + KEPT_PULL);
            gs_tip[lane]       = kept(own + KEPT_TIP) + shift;
            gs_speed[lane]     = kept(own + KEPT_SPEED);
            gs_aim[lane]       = kept(own + KEPT_AIM) + shift;
            gs_target[lane]    = kept(own + KEPT_TARGET) + shift;
            gs_turn[lane]      = float3x3(kept(own + KEPT_TURN), kept(own + KEPT_TURN + 3), kept(own + KEPT_TURN + 6));
            before             = kept(own + KEPT_SHOWN);
            share              = kept(own + KEPT_SHARE);
            const bool jumped  = length(gs_was[lane].joint - gs_now[lane].joint) > cf(CLOTH_JUMP);
            if (lasts && cw(rec + BONE_ROOT) == lane && jumped) InterlockedOr(gs_jumped, 1);
        }
        if (capsuled) {
            const Affine by = row_of(cw(round + CAPSULE_SLOT), g_origin);
            const float3x3 axes = transpose(by.m);
            const float size = max(length(axes[0]), max(length(axes[1]), length(axes[2])));
            gs_radius[lane]   = cf(round + CAPSULE_RADIUS) * size;
            gs_from[lane]     = apply(by, cvec(round + CAPSULE_FROM));
            gs_to[lane]       = apply(by, cvec(round + CAPSULE_TO));
            gs_from_was[lane] = kept(round_kept) + shift;
            gs_to_was[lane]   = kept(round_kept + 3) + shift;
        }
        AllMemoryBarrierWithGroupSync();
        const bool  swings = lasts && gs_jumped == 0;
        const uint  tick = cw(CLOTH_TICK), most = cw(CLOTH_MOST), units = elapsed * CLOTH_UNITS;
        // Match the rounded CPU clock. Keep a one-unit deficit for the next frame.
        const uint due = swings ? uint(int(units) + owed) : 0;
        const uint  whole = (due + CLOTH_UNITS / 2) / tick, ticks = min(whole, most);
        const bool  ticking = whole <= most;
        const float length_of = ticking ? float(tick) : float(due) / most, second = 1e-6 / CLOTH_UNITS;
        const float time = length_of * second, keeps = ticking ? cf(CLOTH_OWN) : pow(abs(cf(CLOTH_OWN)), length_of / tick);
        const int   left = ticking ? int(due) - int(whole * tick) : 0;
        if (swings) {
            [loop] for (uint n = 1; n <= ticks; ++n) {
                const float ends = n * length_of - owed;
                if (lane < chains) swing_chain(lane, time, ticking, saturate(ends / units), saturate((ends - 0.5 * length_of) / units));
                GroupMemoryBarrierWithGroupSync();
                if (ring_rows == 0) continue;
                if (lane < ring_rows) row_sum(lane, 1.0 - keeps);
                GroupMemoryBarrierWithGroupSync();
                const uint row = mine ? cw(rec + BONE_ROW) : CLOTH_NONE;
                if (row != CLOTH_NONE) {
                    const float3 tip = gs_aim[lane] + gs_row_off[row] + (gs_tip[lane] - gs_aim[lane]) * keeps;
                    share            = (tip - gs_tip[lane]) / time;
                    gs_tip[lane]     = tip;
                    gs_speed[lane]   = gs_row_speed[row] + gs_speed[lane] * keeps;
                }
                GroupMemoryBarrierWithGroupSync();
            }
        } else if (mine) {
            gs_tip[lane] = gs_aim[lane] = gs_target[lane] = gs_now[lane].aim;
            gs_speed[lane] = share = float3(0, 0, 0);
            gs_turn[lane]          = UNTURNED;
        }
        if (mine) {
            gs_held[lane] = gs_tip[lane] + (gs_speed[lane] + share) * (max(0, left) * second);
            keep(own + KEPT_TIP, gs_tip[lane]);
            keep(own + KEPT_SPEED, gs_speed[lane]);
            keep(own + KEPT_SHARE, share);
            keep(own + KEPT_AIM, gs_aim[lane]);
            keep(own + KEPT_TARGET, gs_target[lane]);
            [unroll] for (uint i = 0; i < 3; ++i) keep(own + KEPT_TURN + i * 3, gs_turn[lane][i]);
            keep(own + KEPT_JOINT, gs_now[lane].joint);
            keep(own + KEPT_DRIVEN, gs_now[lane].aim);
            keep(own + KEPT_PULL, gs_now[lane].pull);
        }
        if (capsuled) {
            keep(round_kept, gs_from[lane]);
            keep(round_kept + 3, gs_to[lane]);
        }
        GroupMemoryBarrierWithGroupSync();
        if (swings && lane < chains) {
            const uint rec_of = cw(CLOTH_CHAIN_AT) + lane * CHAIN_WORDS, top = cw(rec_of + CHAIN_FIRST), under = top + cw(rec_of + CHAIN_COUNT);
            [loop] for (uint k = top; k < under; ++k) {
                float3 joint = gs_now[k].joint, target = gs_now[k].aim;
                if (k != top) {
                    target = gs_held[k - 1] + mul(gs_turn[k - 1], target - joint);
                    joint  = gs_held[k - 1];
                }
                const float weight = cf(bone_at(k) + BONE_INFLUENCE);
                const float3 span = gs_now[k].aim - gs_now[k].joint;
                const float3 base = joint + span;
                if (weight <= 0.0) {
                    gs_held[k] = weight < 0.0 ? gs_now[k].aim : base;
                    continue;
                }
                float3 tip = gs_held[k];
                if (weight < 1.0) {
                    target = lerp(base, target, weight);
                    tip = lerp(base, tip, weight);
                }
                gs_held[k] = hung(bone_at(k), joint, target, tip, 1.0, length(span)).tip;
            }
        }
        GroupMemoryBarrierWithGroupSync();
        if (mine) {
            Affine       back;
            const float3 shown = inverse_affine(root, back) ? apply(back, gs_held[lane]) : gs_held[lane] + g_origin;
            keep(own + KEPT_BEFORE, swings ? before : shown);
            keep(own + KEPT_SHOWN, shown);
            gs_held[lane] = shown;
        }
        if (lane == 0) {
            cloth_clock(1, now, asuint(left));
            keep(KEPT_ORIGIN, g_origin);
        }
        AllMemoryBarrierWithGroupSync();
    } else {
        // A place may still hold the swing of the body it was handed on from.
        if (!lasts) return;
        // The frame before's palette may be laid ahead of the frame's own, whose step then has not come.
        if (mine) gs_held[lane] = kept(own + (earlier && elapsed == 0 ? KEPT_BEFORE : KEPT_SHOWN));
        AllMemoryBarrierWithGroupSync();
    }
    if (!mine) return;
    if (cf(rec + BONE_INFLUENCE) < 0.0) {
        const uint slot = cw(rec + BONE_SLOT);
        const Affine original = row_of(slot, float3(0, 0, 0));
        cloth_put(slot, original.m, original.t);
        return;
    }
    const float3 driven = apply(skin, cvec(rec + BONE_JOINT));
    const float3 joint  = cw(rec + BONE_ROOT) == lane ? driven : apply(root, gs_held[lane - 1]);
    const float3x3 turn = to_matrix(between(mul(skin.m, cvec(rec + BONE_TIP) - cvec(rec + BONE_JOINT)), apply(root, gs_held[lane]) - joint));
    const float3x3 m    = mul(turn, skin.m);
    const float3   t    = joint + mul(turn, skin.t - driven) + g_origin;
    cloth_put(cw(rec + BONE_SLOT), m, t);
}
