# Contributing

Start with a synthetic case that exposes the issue. For a solver change, report the pose, units, sample rate, input speed, peak offset and return time. Include a stationary case and a discontinuity. Keep data from commercial games and personal recordings out of this repository.

## Verification

Run the following from the root with the pinned Rust toolchain installed.

```sh
python tools/test_audit.py
python tools/check.py
cargo fmt --all --check
cargo test --locked --offline --workspace --all-targets
cargo test --locked --offline --workspace --doc
cargo clippy --locked --offline --workspace --all-targets -- -D warnings
cargo doc --locked --offline --workspace --no-deps
```

The [verification workflow](.github/workflows/check.yml) repeats tests in release mode, denies missing documentation and checks the separate tooling workspace. Run the [Windows shader replay](docs/REPLAY.md#shader-replay) when changing solver math or layouts.

The source check inspects dependency boundaries, shader includes and the frozen [declaration list](docs/api-0.2.0.txt). Run `python tools/api_surface.py` to inspect the current list. Keep the 0.2.0 snapshot fixed during integration. This source comparison cannot replace compilation or behavioral tests. The Rust suite exercises the solvers and packed layouts. A GPU consumer must also compile its adapters and compare the resulting poses to the CPU cases.

Keep [API.md](API.md) and its [public tests](tests/api.rs) in sync with exported behavior. Describe interface or unit changes in [DECISIONS.md](DECISIONS.md), update the examples, and record compatibility changes in [CHANGELOG.md](CHANGELOG.md). The [lab guide](tools/lab/README.md) covers browser verification. Run the separate workspace's formatting, Clippy and test commands after changing a lab tool.

Contributions retain their attribution and use the repository's GPL-3.0-or-later license.
