// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef LEGATO_DRIVE_MATH
#define LEGATO_DRIVE_MATH

struct Affine {
    float3x3 m;
    float3   t;
};

static const float4 NO_TURN = float4(1.0, 0.0, 0.0, 0.0);

Affine affine_of(float3x3 m, float3 t)
{
    Affine a;
    a.m = m;
    a.t = t;
    return a;
}

Affine identity_affine()
{
    return affine_of(float3x3(1, 0, 0, 0, 1, 0, 0, 0, 1), float3(0, 0, 0));
}

float3 apply(Affine a, float3 p)
{
    return mul(a.m, p) + a.t;
}

Affine then_after(Affine a, Affine b)
{
    return affine_of(mul(a.m, b.m), apply(a, b.t));
}

Affine about(float3x3 m, float3 pivot, float3 to)
{
    return affine_of(m, to - mul(m, pivot));
}

bool inverse3(float3x3 m, out float3x3 into)
{
    const float3 c0  = cross(m[1], m[2]);
    const float  det = dot(m[0], c0);
    into             = (float3x3)0;
    if (abs(det) < 1e-18 || !isfinite(det)) return false;
    const float3 c1 = cross(m[2], m[0]);
    const float3 c2 = cross(m[0], m[1]);
    const float  d  = 1.0 / det;
    into            = transpose(float3x3(c0, c1, c2)) * d;
    return true;
}

bool inverse_affine(Affine a, out Affine into)
{
    float3x3 m;
    const bool has = inverse3(a.m, m);
    into           = affine_of(m, -mul(m, a.t));
    return has;
}

bool unit_of(float3 a, out float3 into)
{
    const float n = length(a);
    into          = float3(0, 0, 0);
    if (!(n > 1e-12) || !isfinite(n)) return false;
    into = a / n;
    return true;
}

bool orthonormal(float3x3 m, out float3x3 into)
{
    float3 x, y, z;
    into = (float3x3)0;
    if (!unit_of(m[0], x) || !unit_of(m[1] - x * dot(m[1], x), y) || !unit_of(cross(x, y), z)) return false;
    into = float3x3(x, y, z);
    return true;
}

float4 qmul(float4 a, float4 b)
{
    return float4(a.x * b.x - a.y * b.y - a.z * b.z - a.w * b.w, a.x * b.y + a.y * b.x + a.z * b.w - a.w * b.z,
                  a.x * b.z - a.y * b.w + a.z * b.x + a.w * b.y, a.x * b.w + a.y * b.z - a.z * b.y + a.w * b.x);
}

float4 conjugate(float4 q)
{
    return float4(q.x, -q.yzw);
}

float4 normalised(float4 q)
{
    const float n = sqrt(dot(q, q));
    return n < 1e-12 ? NO_TURN : q / n;
}

float3x3 to_matrix(float4 q)
{
    q             = normalised(q);
    const float w = q.x, x = q.y, y = q.z, z = q.w;
    return float3x3(1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y),
                    2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x),
                    2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y));
}

float4 from_matrix(float3x3 m)
{
    float3 c0 = float3(m[0][0], m[1][0], m[2][0]);
    float3 c1 = float3(m[0][1], m[1][1], m[2][1]);
    float3 c2 = float3(m[0][2], m[1][2], m[2][2]);
    if (dot(c0, cross(c1, c2)) < 0.0) c0 = -c0;
    float3 x, y;
    if (!unit_of(c0, x)) x = float3(1, 0, 0);
    if (!unit_of(c1 - x * dot(x, c1), y)) y = float3(0, 1, 0);
    const float3   z = cross(x, y);
    const float3x3 r = transpose(float3x3(x, y, z));
    const float    trace = r[0][0] + r[1][1] + r[2][2];
    float4         q;
    if (trace > 0.0) {
        const float s = sqrt(trace + 1.0) * 2.0;
        q = float4(0.25 * s, (r[2][1] - r[1][2]) / s, (r[0][2] - r[2][0]) / s, (r[1][0] - r[0][1]) / s);
    } else if (r[0][0] > r[1][1] && r[0][0] > r[2][2]) {
        const float s = sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2.0;
        q = float4((r[2][1] - r[1][2]) / s, 0.25 * s, (r[0][1] + r[1][0]) / s, (r[0][2] + r[2][0]) / s);
    } else if (r[1][1] > r[2][2]) {
        const float s = sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2.0;
        q = float4((r[0][2] - r[2][0]) / s, (r[0][1] + r[1][0]) / s, 0.25 * s, (r[1][2] + r[2][1]) / s);
    } else {
        const float s = sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2.0;
        q = float4((r[1][0] - r[0][1]) / s, (r[0][2] + r[2][0]) / s, (r[1][2] + r[2][1]) / s, 0.25 * s);
    }
    q = normalised(q);
    return q.x < 0.0 ? -q : q;
}

// Rust's antiparallel test is 1e-9 from -1, which float32 rounds to -1 itself: a turn of a half is caught a float32
// step short of it instead, or its normalised half-vector would collapse to no turn.
float4 between(float3 a, float3 b)
{
    float3 ua, ub;
    if (!unit_of(a, ua) || !unit_of(b, ub)) return NO_TURN;
    const float d = dot(ua, ub);
    if (d < -1.0 + 6e-8) {
        const float3 side = abs(ua.x) < 0.9 ? float3(1, 0, 0) : float3(0, 1, 0);
        float3       axis;
        if (!unit_of(cross(ua, side), axis)) axis = float3(0, 0, 1);
        return float4(0.0, axis);
    }
    return normalised(float4(1.0 + d, cross(ua, ub)));
}

float4 slerp(float4 a, float4 b, float t)
{
    float d = dot(a, b);
    if (d < 0.0) {
        b = -b;
        d = -d;
    }
    if (d > 0.9995) return normalised(a + t * (b - a));
    const float theta = acos(min(d, 1.0));
    const float s     = sin(theta);
    return normalised((sin((1.0 - t) * theta) / s) * a + (sin(t * theta) / s) * b);
}

float4 twist(float4 q, float3 axis)
{
    float3 a;
    if (!unit_of(axis, a)) return NO_TURN;
    return normalised(float4(q.x, a * dot(q.yzw, a)));
}

float4 swing(float4 q, float3 axis)
{
    float3 a;
    if (!unit_of(axis, a)) return q;
    const float4 tw = float4(q.x, a * dot(q.yzw, a));
    const float  n  = sqrt(dot(tw, tw));
    if (n < 1e-9) return q;
    return qmul(q, conjugate(tw / n));
}

#endif
