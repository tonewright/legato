// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

// Match signal.rs. The determinant test uses a peak-normalized reference.
static const float MIN_DETERMINANT = 1e-6, MIN_AXIS_LENGTH = 1e-6;
static const float MIN_SEGMENT_LENGTH = 1e-6; // Scene units, as in signal.rs.
// Use the quadratic expansion of 1-exp(-r) where subtraction loses precision.
static const float SMALL_RATIO = 0.001;
// Included only for the opt-in specialization. One lane per shared driver.
struct Signal {
    float3 a, b, da, db;
    float gate;
    bool two;
};
#ifdef LEGATO_DRIVEN_BENDS
groupshared float bends[MOST_BONES];
#else
groupshared Signal signals[MOST_BONES];
#endif

bool checked_inverse(float3x3 m, out float3x3 result)
{
    result = (float3x3)0;
    float3 v = max(abs(m[0]), max(abs(m[1]), abs(m[2])));
    float peak = max(v.x, max(v.y, v.z));
    if (!(peak > 0)) return false;
    m /= peak;
    float3 bc = cross(m[1], m[2]);
    float det = dot(m[0], bc);
    if (!(abs(det) > MIN_DETERMINANT)) return false;
    result = transpose(float3x3(bc, cross(m[2],m[0]), cross(m[0],m[1]))) * ((1.0 / det) / peak);
    return true;
}

struct Directions {
    float3 a, b;
    bool valid;
};
bool axis_change(float3 source, float3 axis, float3x3 inv, out float3 change)
{
    change = 0;
    float3 u = mul(inv, source);
    float size = length(u);
    if (!(size > MIN_AXIS_LENGTH) || !isfinite(size)) return false;
    change = u / size - axis;
    return true;
}

// Start the palette reads before jump detection. Solve the relative frame
// alongside spring integration after the group has resolved its reset.
struct Sources {
    float3x3 reference;
    float3 first, second;
    uint3 history;
    bool bend;
    bool valid;
};
Sources gather_driver(uint bones, uint driver, bool steps)
{
    Sources rows = (Sources)0;
#ifdef LEGATO_DRIVEN_BENDS
    rows.bend = true;
#else
    rows.bend = driver >= soft_word(BEND_START);
#endif
    rows.history = soft_kept3(bones * DRIVEN_SPRING_STATE + driver*3);
    if (steps) {
        uint def = driver_at(bones,driver);
        Affine refRow, first, second = identity_affine();
        uint extra = soft_word(def+DRIVER_SECOND);
        bool refOk = soft_row(soft_word(def),refRow);
        bool aOk = soft_row(soft_word(def+DRIVER_FIRST),first);
        bool bOk = true;
        if (extra != SOFT_NONE) bOk = soft_row(extra,second);
        rows.valid = refOk && aOk && bOk;
        if (rows.valid) {
            rows.reference = refRow.m;
            rows.first = mul(first.m, soft_vec(def+DRIVER_FIRST+1));
            rows.second = mul(second.m, soft_vec(def+DRIVER_SECOND+1));
            if (rows.bend) {
                float3 pivot = mul(refRow.m, soft_vec(def+BEND_JOINT));
                rows.first = (first.t-refRow.t) + (rows.first-pivot);
                rows.second = (second.t-refRow.t) + (rows.second-pivot);
            }
        }
    }
    return rows;
}
Directions directions_of(uint def, Sources rows, bool two)
{
    Directions input = (Directions)0;
    if (rows.bend) {
        float a = length(rows.first), b = length(rows.second);
        input.valid = rows.valid && min(a,b) > MIN_SEGMENT_LENGTH && isfinite(a) && isfinite(b);
        if (input.valid) {
            // Rays point outwards. A straight chain has dot -1.
            float cosine = clamp(dot(rows.first/a, rows.second/b), -1.0, 1.0);
            input.a.x = max(0.0, soft_float(def+BEND_CUTOFF) + cosine);
        }
        return input;
    }
    float3x3 inv;
    if (rows.valid && checked_inverse(rows.reference,inv)) {
        input.valid = axis_change(rows.first,soft_vec(def+DRIVER_FIRST+1),inv,input.a);
        if (two && !axis_change(rows.second,soft_vec(def+DRIVER_SECOND+1),inv,input.b)) input.valid = false;
    }
    return input;
}

Signal read_signal(uint at, uint stride, uint gateAt)
{
    Signal s = (Signal)0;
    s.a = asfloat(soft_kept3(at));
    s.b = asfloat(soft_kept3(at+stride));
    s.da = asfloat(soft_kept3(at+2*stride));
    s.db = asfloat(soft_kept3(at+3*stride));
    s.gate = asfloat(soft_kept(gateAt));
    return s;
}
// Unused planes stay zero from initialization. Always write enabled terms,
// including their zeros on dropout, jumps and gap resets.
void save_signal(uint at, uint stride, uint gateAt, Signal s, bool two, bool lag, bool gated)
{
    soft_keep3(at, asuint(s.a));
    if (two) soft_keep3(at+stride, asuint(s.b));
    if (lag) {
        soft_keep3(at+2*stride, asuint(s.da));
        if (two) soft_keep3(at+3*stride, asuint(s.db));
    }
    if (gated) soft_keep(gateAt, asuint(s.gate));
}
// A late source can affect a masked descendant as well as a direct target.
groupshared uint gs_filled, gs_pending;
void note_driver(bool same, bool valid)
{
    if (!valid) InterlockedOr(gs_pending,1);
    else if (same) InterlockedOr(gs_filled,1);
}
void sample_driver(uint lane, uint bones, uint now, bool steps, bool fresh, Sources rows)
{
    uint def = driver_at(bones, lane);
    // [time, valid, speed] then four vector planes, then one scalar gate per lane.
    uint base = bones * DRIVEN_SPRING_STATE;
    uint at = base + lane*3;
    uint count = soft_word(DRIVER_COUNT);
    uint stride = count*3;
    uint gateAt = base + (DRIVER_STATE-1)*count + lane;
    uint3 history = rows.history;
    uint elapsed = now - history.x;
    bool valid = history.y != 0;
    bool same = elapsed == 0;
    bool lasts = same || (!fresh && elapsed <= soft_word(TABLE_BASE + SOFT_GAP));
#ifdef LEGATO_DRIVEN_BENDS
    // A bend is instantaneous. Its only live signal is pose X. Keep time and
    // validity in their usual locations so late fills and mixed batches agree.
    float value = 0;
    if (steps && (!same || !valid)) {
        Directions input = directions_of(def,rows,false);
        if (input.valid) value = input.a.x;
        note_driver(same,input.valid);
        if (!same || input.valid) {
            soft_keep3(at,uint3(now, input.valid ? 1u : 0u, 0));
            soft_keep(at+stride,asuint(value));
        }
    } else if (lasts) {
        value = asfloat(soft_kept(at+stride));
    }
    bends[lane] = value;
#else
    Signal old = read_signal(at+stride, stride, gateAt);
    Signal s = (Signal)0;
    bool two = !rows.bend && soft_word(def+DRIVER_SECOND) != SOFT_NONE;
    float lag = rows.bend ? 0 : soft_float(def+DRIVER_LAG);
    float tau = rows.bend ? 0 : soft_float(def+GATE_SECONDS);
    if (steps && (!same || !valid)) {
        Directions input = directions_of(def,rows,two);
        bool ok = input.valid;
        s.a = input.a;
        s.b = input.b;
        bool advance = lasts && gs_jumped == 0;
        float speed = 0;
        if (!ok) s = (Signal)0;
        if (ok && advance && !same && valid) {
            float dt = elapsed * MICROS_TO_SECONDS;
            float3 a = s.a - old.a, b = s.b - old.b;
            if (lag > 0) {
                float decay = exp(-dt / lag);
                s.da = (old.da + a) * decay;
                s.db = (old.db + b) * decay;
            }
            if (tau > 0) {
                float rate = (two ? (length(a)+length(b))*0.5 : length(a)) / dt;
                float r = dt / tau;
                float alpha = r < SMALL_RATIO ? r * (1.0 - 0.5*r) : 1.0 - exp(-r);
                speed = lerp(asfloat(history.z),rate,alpha);
                float low = soft_float(def+GATE_LOW), high = soft_float(def+GATE_HIGH);
                float z = saturate((speed-low)/(high-low));
                s.gate = z*z*(3.0-2.0*z);
            }
        }

        note_driver(same,ok);
        if (!same || ok) {
            soft_keep3(at,uint3(now, ok ? 1u : 0u, asuint(speed)));
            save_signal(at+stride,stride,gateAt,s,two,lag > 0,tau > 0);
        }
    } else if (lasts) {
        s = old;
    }

    if (tau==0) s.gate = 1;
    s.two = two;
    signals[lane] = s;
#endif
}
