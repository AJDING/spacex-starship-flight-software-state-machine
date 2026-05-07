# Starship Flight State Machine — Reference Implementation

Embedded-style flight software defining the launch/recovery state machine for a
two-stage Starship-class vehicle, in **C++17** and **Rust**. Both
implementations share the same architecture, phase set, transition logic, and
redline overrides so the two trees can be cross-validated against each other.

This is a **didactic reference**, not flight-qualified software. Real
human-rated FSW requires triple-redundant hardware, voting GNC, formal
verification, MISRA/Power-of-Ten coding standards, decades of domain expertise,
and a great deal more than a single state machine. See the disclaimer at the
end of this file.

## What it covers

A single FSM type covers the union of phases for both stages; a `VehicleRole`
flag (`SuperHeavyBooster` vs `StarshipUpper`) gates branch-specific transitions.

```
                        ┌── BoostbackBurn → BoostbackCoast → EntryBurn
                        │     → AeroDescent → LandingBurn → TowerCatch
            (booster) ──┤                                       → BoosterSafed
                        │
Safed → PrelaunchChecks → PropellantLoad → TerminalCount → Ignition
  → Liftoff → AscentBoost → MECO → HotStageSeparation → PostSepCoast
                        │
            (ship) ─────┤
                        └── AscentVacuum → SECO → OrbitalCoast
                              → DeorbitBurn → EntryInterface → Reentry
                              → BellyflopDescent → LandingFlip
                              → PoweredLanding → StarshipSafed

Terminal (any time): Abort | Fts | Anomaly
```

Redline checks (attitude rate > 30 dps, GNC loss, engine-out thresholds,
loss of thrust at liftoff) can pre-empt any nominal transition.

## Architecture — shared by both implementations

- **No heap, no exceptions, no RTTI** (C++) / `no_std`, `deny(unsafe_code)`,
  `panic = abort` (Rust). Everything lives in static or stack memory.
- **HAL abstraction** — the FSM never touches hardware directly. It calls into
  an `IEffectors` / `ITelemetryLink` interface (C++ abstract class, Rust
  trait), which lets you plug in real I/O drivers in flight and stubs in
  HIL/sim.
- **Bounded SPSC event queue** — circular buffer, drops on overflow rather
  than blocking or panicking. Capacity is a template / const-generic
  parameter.
- **Pure `evaluate()` + side-effectful `transition()`** — the next-phase
  decision is a pure function of `(phase, event, telemetry)`. State changes
  go through one path that runs `on_exit` → publish telemetry → `on_entry`,
  so you can audit every transition.
- **Deterministic time** — mission elapsed time as `int64_t` / `i64`
  milliseconds. No floating point in the control flow on the safety MCU.
- **Fixed-point telemetry** — accel in milli-g, tank fills in tenths of a
  percent. Avoids FPU determinism issues and keeps wire format compact.
- **Chained transitions** — `tick()` re-evaluates after each event so a
  sequence like `PostSepCoast → AscentVacuum → SECO` can settle in a single
  tick when all the gates are satisfied. Bounded by `MAX_CHAIN = 8` so a bad
  guard can never spin.

## Build & run

### C++

```bash
cd cpp
g++ -std=c++17 -Wall -Wextra -Wpedantic -O2 \
    flight_state_machine.cpp main_sim.cpp -o sim
./sim
```

### Rust

```bash
cd rust
cargo test           # 6 tests: 4 FSM + 2 queue
cargo run --bin sim  # bench mission trace, both vehicles
cargo build --release
```

## File layout

```
cpp/
  flight_state_machine.hpp   # types, enums, EventQueue<N>, HAL ifaces, FSM decl
  flight_state_machine.cpp   # full impl: redlines, on_entry/exit/periodic, tick
  main_sim.cpp               # bench harness — both vehicles, stub HAL → stdout

rust/
  Cargo.toml
  src/
    lib.rs        # crate root, no_std cfg
    phase.rs      # FlightPhase enum + helpers
    events.rs     # EventId enum (~40 variants)
    telemetry.rs  # VehicleTelemetry struct
    queue.rs      # EventQueue<const N: usize>
    hal.rs        # Effectors + TelemetryLink traits
    fsm.rs        # FlightStateMachine + 4 inline tests
    bin/
      sim.rs      # bench harness mirroring main_sim.cpp
```

## Disclaimer

This is reference code. Do not fly it. It's missing — at minimum — input
validation against malicious telemetry, command authentication, watchdog/
deadman integration, voting across redundant computers, range-safety
interlocks, formal proofs, and the operational pedigree that a human-rated
launch vehicle requires. Treat it as an executable specification of how a
two-stage state machine *might* be organized, not as software that should ever
be near a real engine.
