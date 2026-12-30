# Contributing

Start with the smallest synthetic rig that reproduces the issue. Keep game assets and personal recordings out of the repository.

Include the revision, platform, clock, units, frame rate and solver path. Compare the expected and
measured response and try a state reset. For solver changes, report CPU and GPU results, allocations
and any effect on saved state or table compatibility.

## Run the checks

Use the repository root, the pinned Rust toolchain and Python 3.11+.

```sh
python tools/test_audit.py
python tools/lab/test_driven_report.py
python tools/check.py
cargo fmt --all --check
cargo test --locked --offline --workspace --all-targets
cargo test --locked --offline --workspace --doc
cargo clippy --locked --offline --workspace --all-targets -- -D warnings
cargo doc --locked --offline --workspace --no-deps
```

[CI](.github/workflows/check.yml) also runs release tests, checks for missing documentation and verifies the lab workspace.

## Before opening a pull request

| Change | Include |
| --- | --- |
| Solver | Pose, units, frame rate, speed, peak offset and return time. Test rest and a sudden jump. |
| Solver math or GPU layout | [Shader replay](docs/REPLAY.md#shader-replay) and CPU comparison using identical poses |
| Public behavior | [API guide](API.md), [tests](tests/api.rs), examples and [changelog](CHANGELOG.md). Record interface or unit decisions in [DECISIONS.md](DECISIONS.md). |
| [Lab tools](tools/lab/README.md) | Run formatting, Clippy and tests with `--manifest-path tools/lab/Cargo.toml`. Verify the browser build for demo changes. |

Preserve the [0.2.0](docs/api-0.2.0.txt), [0.3.0](docs/api-0.3.0.txt) and [0.4.0](docs/api-0.4.0.txt) API snapshots. A change to the 0.4 contract needs a new minor version. Inspect declarations with `python tools/api_surface.py`.

Contributions retain their attribution and use [GPL-3.0-or-later](LICENSE).
