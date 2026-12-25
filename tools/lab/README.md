# Legato lab

These synthetic consumers have their own Cargo workspace and lockfile. Only the local Legato crates are linked. The browser, allocator instrumentation and Direct3D bindings stay outside the runtime libraries.

## Motion lab

From the repository root, install the WebAssembly standard library once and build the page with Python 3.11 or later.

```sh
rustup target add wasm32-unknown-unknown
python tools/lab/web/build.py
```

Open `target/web/legato.html` in a browser. The file embeds the solver, controls and styles. It runs offline without a server or a graphics SDK. The [Rust driver](src/lib.rs) computes a two-second clip each time settings change. The [viewer](web/lab.js) draws the returned points at the selected playback speed. Lowering playback speed leaves the simulation clock unchanged.

- **Pendant** compares the animated pose, Classic and Directional. Try Landing at 60 Hz with the default 16% stretch. At 0.60 seconds the tip is about 17.3 mm from its animated position in Classic and 10.6 mm in Directional. Choose Hard stop to see a mostly transverse input where both responses nearly agree.
- **Linked cloth** compares animation alone, nine coupled strands and the same strands against a fixed capsule. Each strand has six bones. The graph tracks the largest tip offset across all strands. Gravity affects the difference from the authored rest pose.
- Drag the plot or timeline to pause and inspect a sample. The arrows move one simulation frame. The orange dashed and mint solid lines show the two simulations. The displayed peak covers the whole clip.

These synthetic inputs use a 180 mm segment or strand. The [archived response fixture](../../docs/REPLAY.md) uses a separate 80 mm bone and different settings. The amplitudes and peak offsets depend on the fixture.

## Other checks

Run the following from the repository root after building the page. Node 22 runs the embedded module without browser dependencies.

```sh
cargo test --manifest-path tools/lab/Cargo.toml --locked --offline
node --check tools/lab/web/lab.js
node tools/lab/web/check.mjs
```

See the [CPU benchmark](../../docs/PERFORMANCE.md) for time and heap measurements and the [D3D11 replay](../../docs/REPLAY.md#shader-replay) for Windows requirements and numerical tolerances. The benchmark binary alone wraps the system allocator to count requests. Its instrumentation is excluded from the solver and WebAssembly module.
