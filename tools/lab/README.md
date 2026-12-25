# Motion lab

Compare spring and cloth settings in a browser. The demo runs Legato's Rust solvers through WebAssembly.

## Build and open

From the repository root, use Python 3.11+ and the pinned Rust toolchain.

```sh
rustup target add wasm32-unknown-unknown
python tools/lab/web/build.py
```

Open **`target/web/legato.html`** in a browser. The file works offline without a server.

## Try two comparisons

1. **Pendant** — Select Landing at 60 Hz. Pause at 0.60 s. With the default settings, Classic moves the tip about 17.3 mm and Directional about 10.6 mm. Switch to Hard stop to see a smaller difference.
2. **Linked cloth** — Compare Free and Capsule. The same nine strands move past a fixed obstacle in the Capsule view. The graph shows the largest offset across the nine tips.

Drag the timeline or graph to pause. Use the arrows to step one frame. Playback speed changes how fast you watch. Simulation rate changes the samples Legato computes.

The [Rust driver](src/lib.rs) uses a 180 mm pendant or strand. The [reference replay](../../docs/REPLAY.md) uses an 80 mm bone and different settings, so its peaks differ.

## Verify the build

Run these checks after building the page. The last two use Node 22.

```sh
cargo test --manifest-path tools/lab/Cargo.toml --locked --offline
node --check tools/lab/web/lab.js
node tools/lab/web/check.mjs
```

The lab has a separate Cargo workspace. Its [allocation counter](../../docs/PERFORMANCE.md) and [D3D11 bindings](../../docs/REPLAY.md#shader-replay) stay out of both libraries and the browser build.
