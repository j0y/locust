# locust

A deterministic multi-program VM for robots, with a warehouse simulator to
exercise it. Robot programs are WebAssembly modules; the same inputs give the
same state on every tick, on every host and thread count.

## Run it

Everything goes through [mise](https://mise.jdx.dev), which installs Rust and
the extra targets.

| Command | What it does |
|---|---|
| `mise run test` | Runtime and simulator tests |
| `mise run demo` | 20 robots carrying loads for one simulated minute, then prints the floor |
| `mise run view` | The demo in a browser at http://127.0.0.1:7878 |
| `mise run degraded` | The demo with noisy, late and lost sensor readings and scripted sensor failures |
| `mise run slick` | The demo on a slick floor, where the tyres slip |
| `mise run verify` | Checks that per-tick hashes match across thread counts and program order |
| `mise run cross-arch` | Checks that per-tick hashes match between a 64-bit and a 32-bit x86 build |
| `mise run replay` | Records one robot inside a 200-robot run, replays it alone, compares state on every tick |
| `mise run scale` | 1,000 robots, 4 programs each, 50 ticks per second |
| `mise run embedded` | Builds the runtime core for a Cortex-M4F (`no_std` check) |

`./target/release/locust-sim` with no arguments lists the simulator options.

## Viewer

`mise run view [scenario] [--port N]` runs a scenario at real-time speed and
serves a page showing the floor. Click a robot for its trail, lidar, programs,
bus and log; the bar at the bottom scrubs back through the run.

Keys: Space plays or pauses, the arrow keys move one tick (10 with Shift),
F fits the floor, Esc closes the robot panel. Drag to pan, scroll to zoom.

## Layout

| Path | Content |
|---|---|
| `crates/locust-core` | Runtime core, `no_std`: loader, bus, tick, fuel budgets, faults, state hash, record/replay. Runs on `wasmi` |
| `crates/robot-sdk` | Guest SDK: host API wrappers, `program!` entry points, `message!` types |
| `crates/fleet-msgs` | Message types shared by the programs and the simulator |
| `programs/` | Robot programs, built for `wasm32v1-none`: `drive`, `planner`, `tasks`, `health`, plus `faulty` and `rogue` for tests |
| `crates/locust-sim` | Simulator: 2D warehouse with physics and loads, sensor and radio models, fleet server, CLI, web viewer |
| `machines/`, `scenarios/` | Manifests and scenarios |

## Scenarios

A scenario file gives only what differs from the defaults. The main sections:

- **`[physics]`**: `mass_kg`, `motor_force_n`, `friction`. See `scenarios/slick.toml`.
- **`[payload]`**: `kg`, the range of load weights.
- **`[sensor.<source>]`**: noise, bias, dropout and delay for `locator`,
  `encoder`, `lidar`, `obstacles` or `accelerometer`. See `scenarios/degraded.toml`.
- **`[[event]]`**: scripted failures of one robot's sensor (`sensor_off`,
  `sensor_freeze`, `sensor_ok`) at a given tick.

## Things to know

- **`wasmi` needs its `deterministic` feature and eager compilation.** Without
  them NaN bits and fuel use depend on the host or on call history.
- **`wasmi` needs `portable-dispatch` on 32-bit x86**; the default dispatch
  overflows the native stack. Check this first on any new processor.
- **Programs must be built for `wasm32v1-none`.** The default
  `wasm32-unknown-unknown` target enables features the loader rejects.
- **Permissions are checked through imports.** Each topic and device is its
  own import module, so the loader can refuse a module before it runs.
- **A faulted activation is all-or-nothing**: its outputs are dropped and the
  instance is re-created.

## Not built

World snapshot/restore, the robot port (not yet run on ARM or on hardware),
per-function fuel profiling, a heap allocator in the SDK, signed modules.
