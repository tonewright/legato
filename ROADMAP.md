# Roadmap

## Verify the extraction

- Compile the workspace and run the synthetic suite on Linux, Windows and macOS.
- Validate the HLSL adapters with a consumer and replay identical pose inputs on the CPU and GPU.
- Compare a hard stop and a landing across 30, 60 and 120 Hz. Record peak offset, return time and any persistent energy.
- Check zero steady-state allocations for prepared instances and measure the cost of long chains.

## Before stabilizing the API

- Give callers a way to detect a skipped drape. Keep the two-segment model optional and exercise rigs with different numbers of limbs.
- Compare identical motion in Y-up and Z-up spaces, in metres and centimetres. Cover zero gravity and collapsed axes explicitly on CPU and GPU.
- Check empty or mismatched fitting inputs before accessing joints. Validate slot widths before GPU packing.
- Test the [clock and size limits](docs/BOUNDARIES.md) with a second consumer before changing the packed layout.
- Extend GPU coverage for the optional leg drape pass only with a matching CPU reference.
- Document tolerance budgets for large world coordinates and packed palettes.

Changes to response curves need separate reference measurements. The extraction preserves the existing tuning for valid inputs.
