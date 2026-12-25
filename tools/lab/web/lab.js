// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later
"use strict";
const el = (id) => document.getElementById(id);
const colors = ["#bac7dc", "#ffae6b", "#68e0c3"];
let engine,
  clip,
  hz,
  stride,
  max,
  names,
  cloth = false,
  time = 0.6;
let running = !matchMedia("(prefers-reduced-motion: reduce)").matches;
const frame = () => Math.round(time * hz);
const index = (i, k) => (i * 3 + k) * stride;
const number = (id) => parseFloat(el(id).value);
function simulate() {
  hz = number("rate");
  stride = cloth ? 127 : 5;
  names = cloth ? ["Off", "Free", "Capsule"] : ["Off", "Classic", "Directional"];
  const ptr = engine.simulate(
    +cloth,
    el("motion").selectedIndex,
    hz,
    number("hz"),
    number("decay"),
    number("stretch"),
    el("gravity").selectedIndex,
  );
  if (!ptr) throw Error("Invalid solver inputs");
  clip = new Float64Array(engine.memory.buffer, ptr, (2 * hz + 1) * stride * 3).slice();
  if (!clip.every(Number.isFinite)) throw Error("Invalid simulation output");
  el("spring").setAttribute("aria-pressed", !cloth);
  el("cloth").setAttribute("aria-pressed", cloth);
  el("gravityBox").hidden = !cloth;
  el("stretchBox").hidden = cloth;
  el("decayName").textContent = cloth ? "Damping ratio" : "Settle time";
  el("hzVal").textContent = number("hz").toFixed(1) + " Hz";
  el("decayVal").textContent = number("decay").toFixed(2) + (cloth ? "" : " s");
  el("stretchVal").textContent = Math.round(number("stretch") * 100) + "%";
  el("time").max = 2 * hz;
  el("hint").textContent = cloth
    ? "Nine linked strands share motion. The mint fabric also collides with a fixed capsule, viewed end-on. Compare the largest hem offset."
    : "All three pendants follow the same pivot. Directional softens large impulses and resists lengthwise motion. The dotted line shows the animated angle. Increase stretch to see axial travel.";
  el("metric").textContent = cloth ? "Max hem offset" : "Tip displacement";
  el("labels").innerHTML = names
    .map(
      (name, k) =>
        '<div style="color:' + colors[k] + '">' + name + '<span class="value" id="v' + k + '"></span></div>',
    )
    .join("");
  const peaks = [1, 2].map((k) =>
    Math.max(...Array.from({ length: 2 * hz + 1 }, (_, i) => clip[index(i, k)])),
  );
  max = Math.max(5, Math.ceil(Math.max(...peaks) / 5) * 5);
  el("peaks").innerHTML =
    "Peak " +
    peaks
      .map(
        (value, k) =>
          '<span style="color:' + colors[k + 1] + '">' + names[k + 1] + " " + value.toFixed(1) + " mm</span>",
      )
      .join("");
  draw();
}
function canvas(id) {
  const node = el(id),
    w = node.clientWidth,
    h = node.clientHeight,
    d = devicePixelRatio;
  if (node.width !== Math.round(w * d) || node.height !== Math.round(h * d)) {
    node.width = Math.round(w * d);
    node.height = Math.round(h * d);
  }
  const ctx = node.getContext("2d");
  ctx.setTransform(d, 0, 0, d, 0, 0);
  ctx.clearRect(0, 0, w, h);
  ctx.lineCap = "round";
  ctx.lineJoin = "round";
  return [ctx, w, h];
}
function path(c, points, color, width = 1, fill = null) {
  c.beginPath();
  points.forEach(([x, y], i) => (i ? c.lineTo(x, y) : c.moveTo(x, y)));
  if (fill) {
    c.closePath();
    c.fillStyle = fill;
    c.fill();
  }
  c.strokeStyle = color;
  c.lineWidth = width;
  c.stroke();
}
function disc(c, x, y, r, color) {
  c.beginPath();
  c.arc(x, y, r, 0, Math.PI * 2);
  c.fillStyle = color;
  c.fill();
}
function stage() {
  const [c, w, h] = canvas("view"),
    span = w / 3;
  const scale = Math.min(span / (cloth ? 0.53 : 0.42), (h - 16) / (cloth ? 0.44 : 0.53));
  for (let k = 0; k < 3; k++) {
    const color = colors[k],
      base = index(frame(), k);
    el("v" + k).textContent = clip[base].toFixed(1) + " mm";
    c.save();
    c.translate(span * (k + 0.5), h * 0.5 - 0.09 * scale);
    c.beginPath();
    c.rect(-span / 2, -h, span, h * 2);
    c.clip();
    for (let x = -span / 2 + 12; x < span / 2; x += 19)
      for (let y = -h; y < h; y += 19) disc(c, x, y, 0.75, "#46536788");
    if (k)
      path(
        c,
        [
          [-span / 2, -h],
          [-span / 2, h],
        ],
        "#354151",
        2,
      );
    function point(offset, n = 0) {
      return [clip[offset + 1 + 2 * n] * scale, clip[offset + 2 + 2 * n] * scale];
    }
    if (cloth) {
      if (k === 2) {
        const x = 0.082 * scale,
          y = 0.164 * scale,
          r = 0.043 * scale;
        disc(c, x, y, r + 1, "#e8c99a");
        disc(c, x, y, r, "#64513e");
        disc(c, x, y, r * 0.79, "#bc9961");
        disc(c, x, y, r * 0.66, "#4f453b");
      }
      const p = (a, b) => point(base, a * 7 + b);
      for (let a = 0; a < 8; a++)
        for (let b = 0; b < 6; b++) {
          path(
            c,
            [p(a, b), p(a + 1, b), p(a + 1, b + 1), p(a, b + 1)],
            color + "9a",
            0.8,
            color + ((a + b) % 2 ? "4b" : "69"),
          );
        }
      for (let a = 0; a < 9; a++) disc(c, ...p(a, 0), 2.5, color);
      path(c, [p(0, 0), p(8, 0)], color, 3);
      path(
        c,
        Array.from({ length: 9 }, (_, a) => p(a, 6)),
        color,
        2,
      );
    } else {
      const [x, y] = point(base),
        [tx, ty] = point(base, 1),
        r = scale * 0.033;
      const trail = Array.from({ length: Math.min(frame(), Math.floor(hz * 0.28)) + 1 }, (_, i) =>
        point(index(frame() - i, k), 1),
      );
      path(c, trail, color + "55", 2);
      if (k) {
        c.setLineDash([3, 5]);
        path(c, [[x, y], point(index(frame(), 0), 1)], "#a0adc299", 1.3);
        c.setLineDash([]);
      }
      path(
        c,
        [
          [x - 24, y],
          [x + 24, y],
        ],
        "#788799",
        3,
      );
      path(
        c,
        [
          [x, y],
          [tx, ty],
        ],
        "#0c1016",
        6,
      );
      path(
        c,
        [
          [x, y],
          [tx, ty],
        ],
        color,
        2.4,
      );
      disc(c, x, y, 7, "#131924");
      disc(c, x, y, 5, color);
      disc(c, x, y, 2, "#283347");
      c.save();
      c.translate(tx, ty);
      c.rotate(Math.atan2(y - ty, x - tx) + Math.PI / 2);
      const glow = c.createRadialGradient(-r * 0.36, -r * 0.45, 0, 0, 0, r);
      glow.addColorStop(0, "#fff");
      glow.addColorStop(0.44, color);
      glow.addColorStop(1, "#293039");
      disc(c, 0, 0, r + 1, color);
      disc(c, 0, 0, r, glow);
      disc(c, 0, 0, r * 0.58, "#14202deb");
      path(
        c,
        [
          [0, -r * 0.39],
          [r * 0.24, 0],
          [0, r * 0.39],
          [-r * 0.24, 0],
        ],
        color,
        1,
        color,
      );
      c.restore();
    }
    c.restore();
  }
}
function graph() {
  const [c, w, h] = canvas("plot"),
    x = (i) => 43 + ((w - 60) * i) / (2 * hz),
    y = (v) => h - 26 - ((h - 48) * v) / max;
  c.fillStyle = "#a7b0be";
  c.font = "11px monospace";
  c.textAlign = "right";
  for (const v of [0, max / 2, max]) {
    path(
      c,
      [
        [43, y(v)],
        [w - 17, y(v)],
      ],
      "#363e4b",
    );
    c.fillText(v + "", 35, y(v) + 4);
  }
  c.textAlign = "center";
  c.fillText("mm", 25, 10);
  for (let i = 0; i < 5; i++) c.fillText((i / 2).toFixed(1) + "s", x((i * hz) / 2), h - 6);
  path(
    c,
    [
      [x(frame()), 12],
      [x(frame()), h - 23],
    ],
    "#bbc3ce88",
  );
  for (const k of [1, 2]) {
    const pts = Array.from({ length: 2 * hz + 1 }, (_, i) => [x(i), y(clip[index(i, k)])]);
    if (k === 1) c.setLineDash([5, 4]);
    path(c, pts, colors[k], 2);
    c.setLineDash([]);
    disc(c, ...pts[frame()], 4, colors[k]);
  }
}
function draw() {
  if (!clip) return;
  el("time").value = frame();
  el("clock").textContent = (frame() / hz).toFixed(2) + " s";
  stage();
  graph();
}
function play(value) {
  running = value;
  el("play").setAttribute("aria-label", running ? "Pause" : "Play");
  el("play").innerHTML =
    '<svg width="18" height="18" viewBox="0 0 18 18"><path fill="currentColor" d="' +
    (running ? "M4 3h4v12H4zM11 3h4v12h-4z" : "M4 2L16 9 4 16Z") +
    '"/></svg>';
}
function seek(f) {
  play(false);
  time = Math.max(0, Math.min(2, Math.round(f) / hz));
  draw();
}
function init(exports) {
  engine = exports;
  el("spring").onclick = () => {
    cloth = false;
    simulate();
  };
  el("cloth").onclick = () => {
    cloth = true;
    simulate();
  };
  for (const id of ["motion", "rate", "hz", "decay", "stretch", "gravity"]) el(id).oninput = simulate;
  el("play").onclick = () => play(!running);
  el("next").onclick = () => seek(frame() + 1);
  el("prev").onclick = () => seek(frame() - 1);
  el("time").oninput = () => seek(number("time"));
  el("reset").onclick = () => {
    for (const id of ["motion", "gravity", "rate", "speed"]) el(id).selectedIndex = id === "gravity" ? 0 : 1;
    for (const id of ["hz", "stretch", "decay"]) el(id).value = el(id).defaultValue;
    time = 0.6;
    simulate();
  };
  const plot = el("plot");
  function scrub(e) {
    seek((2 * hz * (e.clientX - plot.getBoundingClientRect().left - 43)) / (plot.clientWidth - 60));
  }
  plot.onpointerdown = (e) => {
    plot.setPointerCapture(e.pointerId);
    scrub(e);
  };
  plot.onpointermove = (e) => {
    if (plot.hasPointerCapture(e.pointerId)) scrub(e);
  };
  window.addEventListener("resize", draw);
  play(running);
  simulate();
  el("status").className = "status ready";
  el("status").textContent = "Solver ready";
  let last = performance.now();
  function animate(now) {
    const was = frame();
    if (running) time = (time + Math.min(0.1, Math.max(0, (now - last) / 1000)) * number("speed")) % 2;
    if (was !== frame()) draw();
    last = now;
    requestAnimationFrame(animate);
  }
  requestAnimationFrame(animate);
}
WebAssembly.instantiate(Uint8Array.from(atob(moduleData), (c) => c.charCodeAt(0)))
  .then(({ instance }) => init(instance.exports))
  .catch((err) => {
    el("status").textContent = "Solver failed to load";
    console.error(err);
  });
