# Add Legato to a Rust project

Use Rust 1.95 or later. Both crates are available from Git. Registry publication is disabled.

## Cargo.toml

Pin the release tag. Cargo resolves both crates from the same commit.

```toml
[dependencies]
legato = { git = "https://github.com/tonewright/legato", tag = "v0.3.0" }
```

For a local checkout beside your project, use a path instead.

```toml
[dependencies]
legato = { path = "../legato" }
```

Run `cargo check`, then try the [frame loop](../API.md#one-simulation-frame).

## Which crate do I need?

- `legato` includes both solvers and common transforms through `legato::math`.
- For direct access to [`legato-math`](../crates/legato-math/README.md), use the same Git URL and tag so both crates share the same Rust types.

```toml
[dependencies]
legato-math = { git = "https://github.com/tonewright/legato", tag = "v0.3.0" }
```

Both crates use the standard library. The only Cargo dependency is the local math crate.

## Optional tools

| Task | Requirements |
| --- | --- |
| [Source checks](../CONTRIBUTING.md) and benchmark chart | Python 3.11+ |
| [Browser demo](../tools/lab/README.md) | Python 3.11+ and the WebAssembly target |
| [GPU integration](GPU.md) | Your HLSL compiler and graphics API |
| [D3D11 replay](REPLAY.md#shader-replay) | Windows, PowerShell 7, MSVC and Windows SDK |
