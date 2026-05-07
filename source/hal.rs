//! Hardware abstraction layer traits. The FSM never touches a register
//! directly; it goes through these traits. In flight, an implementation
//! drives the effector bus (gimbal, valve, pyro). On the bench or in unit
//! tests, a mock implementation just records the calls.

use crate::{EventId, FlightPhase, MetMs};

/// All commandable vehicle effectors.
///
/// Methods take `&mut self` because in real implementations they update
/// internal state (last-commanded value caches, watchdog timers, etc.).
pub trait Effectors {
    /// Initiate the staggered engine start sequence. The engine controller
    /// owns the per-engine timing; the FSM only signals "start now".
    fn command_engine_start_sequence(&mut self);

    /// Throttle a specific engine, 0..=100 percent.
    fn command_engine_throttle(&mut self, engine_idx: u8, pct: u8);

    /// Shutdown a specific engine.
    fn command_engine_shutdown(&mut self, engine_idx: u8);

    /// Shutdown all engines on this vehicle.
    fn command_all_engines_shutdown(&mut self);

    /// Release all holddown clamps (irreversible).
    fn release_holddown_clamps(&mut self);

    /// Release stage separation latches (irreversible).
    fn release_separation_latches(&mut self);

    /// Deploy and lock grid fins (booster).
    fn deploy_grid_fins(&mut self);

    /// Stow grid fins (booster, prior to tower catch).
    fn stow_grid_fins(&mut self);

    /// Deploy ship body flaps to the entry-attitude config.
    fn deploy_flaps(&mut self);

    /// Set forward and aft flap positions, percent of full deflection.
    fn set_flap_command(&mut self, fwd_pct: i8, aft_pct: i8);

    /// Arm the Flight Termination System (no charge fired yet).
    fn arm_fts(&mut self);

    /// Fire the Flight Termination System charges. Irreversible, vehicle loss.
    fn fire_fts(&mut self);

    /// Enable / disable the RCS thrusters.
    fn set_rcs_enabled(&mut self, en: bool);

    /// Enable / disable autogenous tank pressurization.
    fn set_autogenous_press(&mut self, en: bool);

    /// Open propellant tank vent valves.
    fn open_vent_valves(&mut self);

    /// Close propellant tank vent valves.
    fn close_vent_valves(&mut self);
}

/// Telemetry / events publish channel back to the ground link or onboard
/// recorder. Implementations may compress, frame, or store-and-forward.
pub trait TelemetryLink {
    /// Publish a phase change. Called from the FSM transition path.
    fn publish_phase_change(&mut self, from: FlightPhase, to: FlightPhase, t: MetMs);

    /// Publish a consumed event (for ground replay / debug).
    fn publish_event(&mut self, e: EventId, t: MetMs);

    /// Publish an anomaly code. Use for queue overflows, redline trips, etc.
    fn publish_anomaly(&mut self, code: u16, t: MetMs);
}
