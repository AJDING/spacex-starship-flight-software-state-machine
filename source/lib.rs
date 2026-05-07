//! # starship_fsw
//!
//! Starship-class launch vehicle flight software state machine.
//!
//! This crate is `no_std`-compatible and uses no heap allocation. It is
//! designed to run inside a deterministic 100 Hz control loop on the vehicle
//! flight computer (Cortex-M, RISC-V safety-class, or similar).
//!
//! Two independent FSM instances run concurrently on separate flight
//! computers — one for Super Heavy (booster), one for Starship (upper stage).
//! They exchange a small set of cross-vehicle events over the inter-stage bus
//! prior to MECO/separation, and over RF telemetry afterward.
//!
//! ## Design tenets
//!
//! - **No heap.** All state lives on the stack or in static storage.
//! - **No panics on the hot path.** All checked operations either return
//!   `Result` or use saturating arithmetic.
//! - **Effectors behind a trait.** The state machine never touches hardware
//!   directly, so the same code runs on the vehicle, in HIL test, and in pure
//!   software simulation.
//! - **Events and telemetry are separated.** Events are discrete causes
//!   (commands, threshold-crossings); telemetry is the continuous picture of
//!   the vehicle. The FSM consumes both each tick.

#![cfg_attr(not(test), no_std)]
#![deny(unsafe_code)]
#![warn(missing_docs)]

pub mod events;
pub mod fsm;
pub mod hal;
pub mod phase;
pub mod queue;
pub mod telemetry;

pub use events::EventId;
pub use fsm::{FlightStateMachine, VehicleRole};
pub use hal::{Effectors, TelemetryLink};
pub use phase::FlightPhase;
pub use queue::EventQueue;
pub use telemetry::VehicleTelemetry;

/// Mission elapsed time in milliseconds. Negative values are pre-launch
/// countdown. `i64` gives ~292M years of monotonic range and avoids the
/// floating-point determinism issues you get on FPU-less safety MCUs.
pub type MetMs = i64;
