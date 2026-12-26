# Add Legato to a Rust project

Use Rust 1.95 or later. Both crates are available from Git. Registry publication is disabled.

## Cargo.toml

For 0.3 development, point Cargo at a local checkout of this branch.

```toml
[dependencies]
legato = { path = "../legato" }
```

For stable builds, this example pins a [verified 0.2.0 revision](https://github.com/tonewright/legato/commit/dace53570f68c5b9de4138b5bba659d444874881). The SSH URL requires repository access.

```toml
[dependencies]
legato = { git = "ssh://git@github.com/tonewright/legato.git", rev = "dace53570f68c5b9de4138b5bba659d444874881" }
```

Run `cargo check`, then try the [frame loop](../API.md#one-simulation-frame).

## Which crate do I need?

- `legato` includes both solvers and common transforms through `legato::math`.
- Add [`legato-math`](../crates/legato-math/README.md) for geometry, rotations or four-lane arithmetic. Use the same Git URL and revision so both crates share the same Rust types.

Both crates use the standard library. The only Cargo dependency is the local math crate.

## Optional tools

| Task | Requirements |
| --- | --- |
| [Source checks](../CONTRIBUTING.md) and benchmark chart | Python 3.11+ |
| [Browser demo](../tools/lab/README.md) | Python 3.11+ and the WebAssembly target |
| [GPU integration](GPU.md) | Your HLSL compiler and graphics API |
| [D3D11 replay](REPLAY.md#shader-replay) | Windows, PowerShell 7, MSVC and Windows SDK |
