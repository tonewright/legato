// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

// The same bindings serve both spring entry points.
#ifdef CHECK_HOOKS
#include "hooks.hlsli"
#endif
#if DRIVEN
#include "driven_step.hlsli"
#define SPRING_KERNEL driven_swing
static const uint THREADS = DRIVEN_THREADS;
#else
#include "soft_step.hlsli"
#define SPRING_KERNEL soft_swing
static const uint THREADS = MOST_BONES;
#endif
#include "rows.hlsli"

uint soft_word(uint w) { return src.Load(table_byte(w)); }
uint3 soft_words3(uint w) { return src.Load3(table_byte(w)); }
uint soft_kept(uint w) { return src.Load(history_byte(w)); }
uint3 soft_kept3(uint w) { return src.Load3(history_byte(w)); }
// Spare control word in the replay record. The timing shader never uses counters.
void count_history(uint words) {
#ifdef COUNT_HISTORY
    const uint counterByte = COUNTER_WORD * WORD_BYTES;
    buf.InterlockedAdd(counterByte, words);
#endif
}
void soft_keep(uint w, uint v) {
    count_history(1);
    buf.Store(history_byte(w), v);
}
void soft_keep3(uint w, uint3 v) {
    count_history(3);
    buf.Store3(history_byte(w), v);
}
bool soft_row(uint s, out Affine skin) {
    skin = pose_of(s);
    return (control(MASK_WORD) & (1u << s)) != 0;
}
void soft_put(uint lane, uint s, float3x3 m, float3 t) { write_row(s, m, t); }
[numthreads(THREADS, 1, 1)] void main(uint lane : SV_GroupIndex) {
    SPRING_KERNEL(lane, control(TIME_WORD), control(STEP_WORD) != 0, control(PREVIOUS_WORD) != 0, false, float3(asfloat(control(TRAVEL_WORD)), 0, 0));
}
