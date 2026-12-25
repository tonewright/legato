// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

// Exercise the exact embedded WASM module without loading a graphics driver.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";

const page = readFileSync(new URL("../../../target/web/legato.html", import.meta.url), "utf8");
const encoded = page.match(/const moduleData\s*=\s*"([^"]+)"/)[1];
const { instance } = await WebAssembly.instantiate(Buffer.from(encoded, "base64"));
const { memory, simulate } = instance.exports;
for (const scene of [0, 1]) {
  const stride = scene ? 127 : 5;
  for (const rate of [30, 60, 120, 144]) {
    for (const motion of [0, 1, 2]) {
      const ptr = simulate(scene, motion, rate, 2.5, 0.65, 0.16, motion);
      assert.ok(ptr);
      const data = new Float64Array(memory.buffer, ptr, (rate * 2 + 1) * stride * 3);
      assert.ok(data.every(Number.isFinite));
      let largest = 0;
      for (let i = 0; i < data.length; i += stride * 3) {
        assert.ok(data[i] < 1e-8);
        largest = Math.max(largest, Math.abs(data[i + stride] - data[i + 2 * stride]));
      }
      assert.ok(largest > 0.01);
    }
  }
}
console.log("Verified 24 WebAssembly replays");
