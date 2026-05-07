//! The flight state machine itself.
//!
//! ## Design
//!
//! - **Pure data + functions.** No virtual dispatch on the hot path.
//! - **`tick()` is the only public entry point.** Sensor task pushes events
//!   onto the queue; FSM task calls `tick(telemetry, &mut queue)` once per
//!   100 Hz frame.
//! - **`evaluate()` returns the desired next phase** without side effects;
//!   `transition()` performs the side-effectful entry/exit work.
//! - **Chained transitions in one tick.** A single event may cascade through
//!   several phases when telemetry has already moved past intermediate gates
//!   (e.g. arrive at separation already past SECO velocity). We loop in
//!   `tick()` until the phase stabilizes, bounded by `MAX_CHAIN`.
//!
//! ## Borrow-checker notes
//!
//! The FSM holds *mutable references* to its effectors and telemetry link,
//! tied to the lifetime `'a`. This means a single FSM instance is bound to a
//! single set of HW handles for its lifetime. On the vehicle each handle is a
//! singleton wrapping a peripheral, so this matches reality.

use crate::{
    events::EventId,
    hal::{Effectors, TelemetryLink},
    phase::FlightPhase,
    queue::EventQueue,
    telemetry::VehicleTelemetry,
    MetMs,
};

/// Which physical vehicle this FSM instance is running on.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum VehicleRole {
    /// Super Heavy first stage.
    SuperHeavyBooster,
    /// Starship upper stage / orbiter.
    StarshipUpper,
}

mod redline {
    /// Body rate redline on any axis, deg/s.
    pub const MAX_BODY_RATE_DPS: i16 = 30;
    /// Minimum healthy engines during booster ascent (33 - 3 out).
    pub const MIN_ENGINES_BOOSTER_ASCENT: u8 = 30;
    /// Minimum healthy engines during ship ascent (6 - 1 out).
    pub const MIN_ENGINES_SHIP_ASCENT: u8 = 5;
    /// Minimum engines required at holddown release.
    pub const MIN_ENGINES_BOOSTER_LIFTOFF: u8 = 28;
    /// Minimum engines required at holddown release for ship.
    pub const MIN_ENGINES_SHIP_LIFTOFF: u8 = 5;
    /// Velocity gate as backup SECO trigger, m/s.
    pub const SECO_VELOCITY_MPS: i32 = 7_700;
    /// Altitude at which we gate from BoostbackCoast to EntryBurn, m.
    pub const ENTRY_BURN_ALTITUDE_M: i32 = 75_000;
    /// Velocity at which we commit to landing burn, m/s.
    pub const LANDING_COMMIT_VELOCITY_MPS: i32 = 350;
}

/// Maximum number of chained transitions allowed in a single tick.
/// Defends against any pathological re-entry; in practice 3-4 is the deepest
/// chain we'd ever see in nominal flight.
const MAX_CHAIN: usize = 8;

/// The state machine.
pub struct FlightStateMachine<'a, E: Effectors, T: TelemetryLink> {
    role: VehicleRole,
    eff: &'a mut E,
    tlm: &'a mut T,
    phase: FlightPhase,
    phase_entry_met_ms: MetMs,
    fts_armed: bool,
    /// Reserved for future booster-recovery branching logic.
    #[allow(dead_code)]
    boostback_done: bool,
    /// Reserved for future booster-recovery branching logic.
    #[allow(dead_code)]
    entry_burn_done: bool,
}

impl<'a, E: Effectors, T: TelemetryLink> FlightStateMachine<'a, E, T> {
    /// Construct a new FSM bound to a specific role and HW handles.
    pub fn new(role: VehicleRole, eff: &'a mut E, tlm: &'a mut T) -> Self {
        Self {
            role,
            eff,
            tlm,
            phase: FlightPhase::Safed,
            phase_entry_met_ms: -60_000,
            fts_armed: false,
            boostback_done: false,
            entry_burn_done: false,
        }
    }

    /// Current phase.
    pub fn phase(&self) -> FlightPhase {
        self.phase
    }

    /// Vehicle role.
    pub fn role(&self) -> VehicleRole {
        self.role
    }

    /// Drive the FSM forward by one control tick.
    pub fn tick<const N: usize>(
        &mut self,
        tlm: &VehicleTelemetry,
        events: &mut EventQueue<N>,
    ) {
        let mut any_event = false;

        // Drain queued events. A single event may cascade through multiple
        // phases — apply it, then keep advancing on telemetry alone until the
        // phase stops changing.
        while let Some(e) = events.pop() {
            any_event = true;
            self.tlm.publish_event(e, tlm.met_ms);
            self.run_chain(tlm, e);
        }

        // No events? Still run telemetry-driven evaluation (T/W gates,
        // altitude thresholds, redlines).
        if !any_event {
            self.run_chain(tlm, EventId::None);
        }

        // Per-phase periodic action (e.g. landing burn engine throttle
        // schedule). Runs every tick regardless of phase changes.
        self.periodic(tlm);
    }

    /// Apply one event then advance on telemetry until stable. Bounded.
    fn run_chain(&mut self, tlm: &VehicleTelemetry, first_event: EventId) {
        let mut effective = first_event;
        for _ in 0..MAX_CHAIN {
            let next = self.evaluate(tlm, effective);
            if next == self.phase {
                break;
            }
            self.transition(next, tlm.met_ms);
            effective = EventId::None;
        }
    }

    // -------------------------------------------------------------------------
    // Transition machinery.
    // -------------------------------------------------------------------------

    fn transition(&mut self, next: FlightPhase, now: MetMs) {
        if next == self.phase {
            return;
        }
        let prev = self.phase;
        self.on_exit(prev, now);
        self.phase = next;
        self.tlm.publish_phase_change(prev, next, now);
        self.on_entry(next, now);
    }

    fn on_entry(&mut self, p: FlightPhase, now: MetMs) {
        self.phase_entry_met_ms = now;

        match p {
            FlightPhase::PropellantLoad => {
                self.eff.set_autogenous_press(false);
                self.eff.open_vent_valves();
            }
            FlightPhase::TerminalCount => {
                self.eff.set_autogenous_press(true);
                self.eff.close_vent_valves();
            }
            FlightPhase::Ignition => {
                // Engine controller owns the per-engine staggered ignition
                // timing; the FSM just initiates and waits for thrust-up.
                self.eff.command_engine_start_sequence();
            }
            FlightPhase::Liftoff => {
                self.eff.release_holddown_clamps();
            }
            FlightPhase::Meco => {
                // Booster: shut down center 13 engines, leave outer ring lit
                // briefly to maintain authority through hot-staging.
                if self.role == VehicleRole::SuperHeavyBooster {
                    for i in 0..13 {
                        self.eff.command_engine_shutdown(i);
                    }
                }
            }
            FlightPhase::HotStageSeparation => {
                // Ship engines should already be lit (event-gated transition).
                // Release the latches; differential thrust pushes us apart.
                self.eff.release_separation_latches();
            }
            FlightPhase::PostSepCoast => {
                // Booster: kill remaining engines, prep for boostback.
                // Ship: keeps burning — no booster-style action here.
                if self.role == VehicleRole::SuperHeavyBooster {
                    self.eff.command_all_engines_shutdown();
                }
            }

            // ---- Booster recovery branch ----
            FlightPhase::BoostbackBurn => {
                // Light center 13 engines; gimbal hard-over to flip the stack.
                for i in 0..13 {
                    self.eff.command_engine_throttle(i, 100);
                }
            }
            FlightPhase::BoostbackCoast => {
                self.eff.command_all_engines_shutdown();
                self.eff.set_rcs_enabled(true);
            }
            FlightPhase::EntryBurn => {
                // Re-light 3 center engines; retrograde; ~30s burn.
                for i in 0..3 {
                    self.eff.command_engine_throttle(i, 100);
                }
            }
            FlightPhase::AeroDescent => {
                self.eff.command_all_engines_shutdown();
                self.eff.deploy_grid_fins();
            }
            FlightPhase::LandingBurn => {
                // 13-engine landing burn for max thrust dispersion margin;
                // throttles down through the burn (see `periodic`).
                for i in 0..13 {
                    self.eff.command_engine_throttle(i, 100);
                }
            }
            FlightPhase::TowerCatch => {
                self.eff.stow_grid_fins();
            }
            FlightPhase::BoosterSafed => {
                self.eff.command_all_engines_shutdown();
                self.eff.set_rcs_enabled(false);
                self.eff.open_vent_valves();
            }

            // ---- Ship orbital + reentry branch ----
            FlightPhase::Seco => {
                self.eff.command_all_engines_shutdown();
                self.eff.set_autogenous_press(false);
            }
            FlightPhase::OrbitalCoast => {
                self.eff.set_rcs_enabled(true);
            }
            FlightPhase::DeorbitBurn => {
                // Three RVacs on the ship; lower throttle than ascent.
                for i in 3..6 {
                    self.eff.command_engine_throttle(i, 60);
                }
            }
            FlightPhase::EntryInterface => {
                self.eff.command_all_engines_shutdown();
                self.eff.set_rcs_enabled(true);
                self.eff.deploy_flaps();
                self.eff.set_flap_command(20, 20);
            }
            FlightPhase::Reentry => {
                // Active flap modulation — GNC owns this in real code; FSM
                // hands off control. We set a reasonable pre-handoff default.
                self.eff.set_flap_command(50, 50);
            }
            FlightPhase::BellyflopDescent => {
                // RCS off — atmosphere thick enough that flaps + body aero
                // dominate.
                self.eff.set_rcs_enabled(false);
            }
            FlightPhase::LandingFlip => {
                // Light 3 sea-level Raptors using header tank propellant.
                for i in 0..3 {
                    self.eff.command_engine_throttle(i, 100);
                }
            }
            FlightPhase::PoweredLanding => {
                // Drop to single engine just before touchdown.
                for i in 1..3 {
                    self.eff.command_engine_shutdown(i);
                }
                self.eff.command_engine_throttle(0, 50);
            }
            FlightPhase::StarshipSafed => {
                self.eff.command_all_engines_shutdown();
                self.eff.set_rcs_enabled(false);
                self.eff.open_vent_valves();
            }

            // ---- Off-nominal terminal states ----
            FlightPhase::Abort => {
                // Abort != FTS. Engines off, vehicle goes ballistic. Range
                // safety decides whether to escalate to FTS.
                self.eff.command_all_engines_shutdown();
                self.eff.arm_fts();
                self.fts_armed = true;
            }
            FlightPhase::Fts => {
                self.eff.fire_fts();
            }

            _ => {}
        }
    }

    fn on_exit(&mut self, p: FlightPhase, _now: MetMs) {
        if let FlightPhase::OrbitalCoast = p {
            // Re-pressurize main tanks for deorbit burn.
            self.eff.set_autogenous_press(true);
        }
    }

    /// Per-phase periodic action — runs every tick. Most controls live in
    /// dedicated controllers (GNC, engine, TPS); the FSM only owns discrete
    /// event logic. We do, however, run a few safety-critical schedules that
    /// change behavior over time within a phase.
    fn periodic(&mut self, tlm: &VehicleTelemetry) {
        match self.phase {
            FlightPhase::LandingBurn => {
                // Throttle handoff schedule: 13 engines until ~500m, then 3,
                // then 1.
                if tlm.altitude_agl_m < 100 {
                    for i in 1..13 {
                        self.eff.command_engine_shutdown(i);
                    }
                    self.eff.command_engine_throttle(0, 80);
                } else if tlm.altitude_agl_m < 500 {
                    for i in 3..13 {
                        self.eff.command_engine_shutdown(i);
                    }
                }
            }
            FlightPhase::PoweredLanding => {
                if tlm.altitude_agl_m < 50 {
                    self.eff.command_engine_throttle(0, 30);
                }
            }
            _ => {}
        }
    }

    // -------------------------------------------------------------------------
    // Evaluation (pure — returns next phase, no side effects).
    // -------------------------------------------------------------------------

    fn check_redlines(&self, tlm: &VehicleTelemetry) -> bool {
        // Attitude rate redline — active during powered flight.
        if self.phase >= FlightPhase::Liftoff && self.phase <= FlightPhase::PoweredLanding {
            let p = tlm.pitch_rate_dps.abs();
            let y = tlm.yaw_rate_dps.abs();
            let r = tlm.roll_rate_dps.abs();
            if p > redline::MAX_BODY_RATE_DPS
                || y > redline::MAX_BODY_RATE_DPS
                || r > redline::MAX_BODY_RATE_DPS
            {
                return true;
            }
        }

        // GNC solution loss during ascent or entry is fatal to the phase.
        if !tlm.gnc_solution_valid
            && self.phase != FlightPhase::Safed
            && self.phase != FlightPhase::PrelaunchChecks
            && self.phase != FlightPhase::OrbitalCoast
        {
            return true;
        }

        // Engine-out check during ascent.
        if self.phase == FlightPhase::AscentBoostPhase {
            let min_eng = match self.role {
                VehicleRole::SuperHeavyBooster => redline::MIN_ENGINES_BOOSTER_ASCENT,
                VehicleRole::StarshipUpper => redline::MIN_ENGINES_SHIP_ASCENT,
            };
            if tlm.engines_running < min_eng {
                return true;
            }
        }

        false
    }

    fn evaluate(&self, tlm: &VehicleTelemetry, e: EventId) -> FlightPhase {
        // Terminal absorbing states.
        if self.phase == FlightPhase::Fts || self.phase == FlightPhase::Anomaly {
            return self.phase;
        }

        // FTS / abort short-circuits everything.
        if e == EventId::GroundFtsFire {
            return FlightPhase::Fts;
        }
        if e == EventId::GroundAbortCommand {
            return FlightPhase::Abort;
        }
        if self.check_redlines(tlm) {
            return FlightPhase::Abort;
        }

        // Common pre-separation transitions.
        let common_next = self.evaluate_common(tlm, e);
        if common_next != self.phase {
            return common_next;
        }

        // Branch on role for post-separation phases.
        if self.phase >= FlightPhase::PostSepCoast {
            return match self.role {
                VehicleRole::SuperHeavyBooster => self.evaluate_booster(tlm, e),
                VehicleRole::StarshipUpper => self.evaluate_ship(tlm, e),
            };
        }

        self.phase
    }

    fn evaluate_common(&self, tlm: &VehicleTelemetry, e: EventId) -> FlightPhase {
        match self.phase {
            FlightPhase::Safed => {
                if e == EventId::GroundArmCommand {
                    return FlightPhase::PrelaunchChecks;
                }
            }
            FlightPhase::PrelaunchChecks => {
                if e == EventId::GroundAbortCommand {
                    return FlightPhase::Safed;
                }
                if e == EventId::PropLoadComplete {
                    return FlightPhase::TerminalCount;
                }
                // Sequencer: prelaunch checks finished -> propellant load.
                return FlightPhase::PropellantLoad;
            }
            FlightPhase::PropellantLoad => {
                if e == EventId::GroundAbortCommand {
                    return FlightPhase::Safed;
                }
                if e == EventId::PropLoadComplete
                    && tlm.lox_pct_x10 > 980
                    && tlm.lch4_pct_x10 > 980
                {
                    return FlightPhase::TerminalCount;
                }
            }
            FlightPhase::TerminalCount => {
                if e == EventId::GroundAbortCommand {
                    return FlightPhase::Safed;
                }
                if e == EventId::EngineStartCommand {
                    return FlightPhase::Ignition;
                }
            }
            FlightPhase::Ignition => {
                if e == EventId::GroundAbortCommand {
                    return FlightPhase::Safed;
                }
                let min_eng = match self.role {
                    VehicleRole::SuperHeavyBooster => redline::MIN_ENGINES_BOOSTER_LIFTOFF,
                    VehicleRole::StarshipUpper => redline::MIN_ENGINES_SHIP_LIFTOFF,
                };
                if e == EventId::ThrustToWeightOk && tlm.engines_running >= min_eng {
                    return FlightPhase::Liftoff;
                }
                // Insufficient thrust within 5s of ignition => scrub.
                if tlm.met_ms - self.phase_entry_met_ms > 5_000
                    && tlm.engines_running < min_eng
                {
                    return FlightPhase::Safed;
                }
            }
            FlightPhase::Liftoff => {
                if tlm.altitude_agl_m > 100 && tlm.vertical_mps > 10 {
                    return FlightPhase::AscentBoostPhase;
                }
            }
            FlightPhase::AscentBoostPhase => {
                if e == EventId::BoosterMecoReached {
                    return FlightPhase::Meco;
                }
            }
            FlightPhase::Meco => {
                if e == EventId::HotStageIgnitionConfirmed {
                    return FlightPhase::HotStageSeparation;
                }
            }
            FlightPhase::HotStageSeparation => {
                if e == EventId::StagesPhysicallyClear {
                    return FlightPhase::PostSepCoast;
                }
            }
            _ => {}
        }
        self.phase
    }

    fn evaluate_booster(&self, tlm: &VehicleTelemetry, e: EventId) -> FlightPhase {
        match self.phase {
            FlightPhase::PostSepCoast => {
                if e == EventId::BoostbackBurnStart {
                    return FlightPhase::BoostbackBurn;
                }
            }
            FlightPhase::BoostbackBurn => {
                if e == EventId::BoostbackBurnComplete {
                    return FlightPhase::BoostbackCoast;
                }
            }
            FlightPhase::BoostbackCoast => {
                if e == EventId::EntryBurnStart
                    || tlm.altitude_m < redline::ENTRY_BURN_ALTITUDE_M
                {
                    return FlightPhase::EntryBurn;
                }
            }
            FlightPhase::EntryBurn => {
                if e == EventId::EntryBurnComplete {
                    return FlightPhase::AeroDescent;
                }
            }
            FlightPhase::AeroDescent => {
                if e == EventId::LandingBurnStart
                    || tlm.velocity_mps < redline::LANDING_COMMIT_VELOCITY_MPS
                {
                    return FlightPhase::LandingBurn;
                }
            }
            FlightPhase::LandingBurn => {
                if e == EventId::TowerCatchAcquired || tlm.altitude_agl_m < 5 {
                    return FlightPhase::TowerCatch;
                }
            }
            FlightPhase::TowerCatch => {
                if e == EventId::BoosterSafingComplete
                    || tlm.met_ms - self.phase_entry_met_ms > 30_000
                {
                    return FlightPhase::BoosterSafed;
                }
            }
            _ => {}
        }
        self.phase
    }

    fn evaluate_ship(&self, tlm: &VehicleTelemetry, e: EventId) -> FlightPhase {
        match self.phase {
            FlightPhase::PostSepCoast => {
                // Ship engines are still firing; this phase is brief.
                return FlightPhase::AscentVacuumPhase;
            }
            FlightPhase::AscentVacuumPhase => {
                if e == EventId::SecoReached
                    || tlm.velocity_mps > redline::SECO_VELOCITY_MPS
                {
                    return FlightPhase::Seco;
                }
            }
            FlightPhase::Seco => {
                if e == EventId::OrbitInsertionConfirmed {
                    return FlightPhase::OrbitalCoast;
                }
            }
            FlightPhase::OrbitalCoast => {
                if e == EventId::DeorbitBurnStart {
                    return FlightPhase::DeorbitBurn;
                }
                if e == EventId::EntryInterfaceReached {
                    return FlightPhase::EntryInterface;
                }
            }
            FlightPhase::DeorbitBurn => {
                if e == EventId::DeorbitBurnComplete {
                    // Back to OrbitalCoast briefly until we hit the entry
                    // interface; in real code a CoastToEntry phase would be
                    // cleaner but it's redundant given the EI gate.
                    return FlightPhase::OrbitalCoast;
                }
            }
            FlightPhase::EntryInterface => {
                if tlm.altitude_m < 100_000 && tlm.dyn_press_pa > 100 {
                    return FlightPhase::Reentry;
                }
            }
            FlightPhase::Reentry => {
                if (e == EventId::PeakHeatingPassed && tlm.velocity_mps < 500)
                    || (tlm.altitude_m < 50_000 && tlm.velocity_mps < 600)
                {
                    return FlightPhase::BellyflopDescent;
                }
            }
            FlightPhase::BellyflopDescent => {
                if e == EventId::LandingFlipInitiated || tlm.altitude_agl_m < 600 {
                    return FlightPhase::LandingFlip;
                }
            }
            FlightPhase::LandingFlip => {
                if e == EventId::LandingFlipComplete {
                    return FlightPhase::PoweredLanding;
                }
            }
            FlightPhase::PoweredLanding => {
                if e == EventId::Touchdown || tlm.altitude_agl_m < 1 {
                    return FlightPhase::StarshipSafed;
                }
            }
            _ => {}
        }
        self.phase
    }
}

// =============================================================================
// Tests.
// =============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::RefCell;

    /// Mock effectors that just count calls. RefCell so the test can inspect
    /// counts without needing &mut access while the FSM holds the &mut ref.
    #[derive(Default)]
    struct MockEff {
        engine_starts: RefCell<u32>,
        all_shutdowns: RefCell<u32>,
        clamps_released: RefCell<u32>,
        latches_released: RefCell<u32>,
        fts_fired: RefCell<bool>,
    }

    impl Effectors for MockEff {
        fn command_engine_start_sequence(&mut self) {
            *self.engine_starts.borrow_mut() += 1;
        }
        fn command_engine_throttle(&mut self, _: u8, _: u8) {}
        fn command_engine_shutdown(&mut self, _: u8) {}
        fn command_all_engines_shutdown(&mut self) {
            *self.all_shutdowns.borrow_mut() += 1;
        }
        fn release_holddown_clamps(&mut self) {
            *self.clamps_released.borrow_mut() += 1;
        }
        fn release_separation_latches(&mut self) {
            *self.latches_released.borrow_mut() += 1;
        }
        fn deploy_grid_fins(&mut self) {}
        fn stow_grid_fins(&mut self) {}
        fn deploy_flaps(&mut self) {}
        fn set_flap_command(&mut self, _: i8, _: i8) {}
        fn arm_fts(&mut self) {}
        fn fire_fts(&mut self) {
            *self.fts_fired.borrow_mut() = true;
        }
        fn set_rcs_enabled(&mut self, _: bool) {}
        fn set_autogenous_press(&mut self, _: bool) {}
        fn open_vent_valves(&mut self) {}
        fn close_vent_valves(&mut self) {}
    }

    #[derive(Default)]
    struct MockTlm {
        last_phase: Option<FlightPhase>,
    }
    impl TelemetryLink for MockTlm {
        fn publish_phase_change(&mut self, _f: FlightPhase, t: FlightPhase, _: MetMs) {
            self.last_phase = Some(t);
        }
        fn publish_event(&mut self, _: EventId, _: MetMs) {}
        fn publish_anomaly(&mut self, _: u16, _: MetMs) {}
    }

    fn step<E: Effectors, T: TelemetryLink, const N: usize>(
        fsm: &mut FlightStateMachine<E, T>,
        tlm: &mut VehicleTelemetry,
        q: &mut EventQueue<N>,
        ev: EventId,
    ) {
        if ev != EventId::None {
            assert!(q.push(ev));
        }
        tlm.met_ms += 100;
        fsm.tick(tlm, q);
    }

    #[test]
    fn booster_full_mission() {
        let mut eff = MockEff::default();
        let mut tlm_link = MockTlm::default();
        let mut fsm =
            FlightStateMachine::new(VehicleRole::SuperHeavyBooster, &mut eff, &mut tlm_link);

        let mut tlm = VehicleTelemetry::pre_launch_default();
        tlm.engines_total = 33;
        let mut q: EventQueue<32> = EventQueue::new();

        step(&mut fsm, &mut tlm, &mut q, EventId::GroundArmCommand);
        tlm.lox_pct_x10 = 990;
        tlm.lch4_pct_x10 = 990;
        step(&mut fsm, &mut tlm, &mut q, EventId::PropLoadComplete);
        step(&mut fsm, &mut tlm, &mut q, EventId::EngineStartCommand);
        tlm.engines_running = 33;
        tlm.accel_mg = 1300;
        step(&mut fsm, &mut tlm, &mut q, EventId::ThrustToWeightOk);
        tlm.altitude_agl_m = 200;
        tlm.vertical_mps = 50;
        step(&mut fsm, &mut tlm, &mut q, EventId::None);

        for _ in 0..5 {
            tlm.altitude_m += 10_000;
            tlm.velocity_mps += 400;
            step(&mut fsm, &mut tlm, &mut q, EventId::None);
        }
        step(&mut fsm, &mut tlm, &mut q, EventId::BoosterMecoReached);
        step(&mut fsm, &mut tlm, &mut q, EventId::HotStageIgnitionConfirmed);
        step(&mut fsm, &mut tlm, &mut q, EventId::StagesPhysicallyClear);
        step(&mut fsm, &mut tlm, &mut q, EventId::BoostbackBurnStart);
        step(&mut fsm, &mut tlm, &mut q, EventId::BoostbackBurnComplete);
        tlm.altitude_m = 70_000;
        step(&mut fsm, &mut tlm, &mut q, EventId::EntryBurnStart);
        step(&mut fsm, &mut tlm, &mut q, EventId::EntryBurnComplete);
        tlm.velocity_mps = 200;
        step(&mut fsm, &mut tlm, &mut q, EventId::None);
        tlm.velocity_mps = 100;
        step(&mut fsm, &mut tlm, &mut q, EventId::LandingBurnStart);
        tlm.altitude_agl_m = 0;
        step(&mut fsm, &mut tlm, &mut q, EventId::TowerCatchAcquired);
        step(&mut fsm, &mut tlm, &mut q, EventId::BoosterSafingComplete);

        assert_eq!(fsm.phase(), FlightPhase::BoosterSafed);
        assert!(*eff.engine_starts.borrow() >= 1);
        assert!(*eff.clamps_released.borrow() >= 1);
        assert!(*eff.latches_released.borrow() >= 1);
    }

    #[test]
    fn ship_full_mission() {
        let mut eff = MockEff::default();
        let mut tlm_link = MockTlm::default();
        let mut fsm =
            FlightStateMachine::new(VehicleRole::StarshipUpper, &mut eff, &mut tlm_link);

        let mut tlm = VehicleTelemetry::pre_launch_default();
        tlm.engines_total = 6;
        let mut q: EventQueue<32> = EventQueue::new();

        step(&mut fsm, &mut tlm, &mut q, EventId::GroundArmCommand);
        tlm.lox_pct_x10 = 990;
        tlm.lch4_pct_x10 = 990;
        step(&mut fsm, &mut tlm, &mut q, EventId::PropLoadComplete);
        step(&mut fsm, &mut tlm, &mut q, EventId::EngineStartCommand);
        tlm.engines_running = 6;
        tlm.accel_mg = 1200;
        step(&mut fsm, &mut tlm, &mut q, EventId::ThrustToWeightOk);
        tlm.altitude_agl_m = 200;
        tlm.vertical_mps = 50;
        step(&mut fsm, &mut tlm, &mut q, EventId::None);
        for _ in 0..5 {
            tlm.altitude_m += 15_000;
            tlm.velocity_mps += 600;
            step(&mut fsm, &mut tlm, &mut q, EventId::None);
        }
        step(&mut fsm, &mut tlm, &mut q, EventId::BoosterMecoReached);
        step(&mut fsm, &mut tlm, &mut q, EventId::HotStageIgnitionConfirmed);
        step(&mut fsm, &mut tlm, &mut q, EventId::StagesPhysicallyClear);
        tlm.velocity_mps = 7800;
        step(&mut fsm, &mut tlm, &mut q, EventId::SecoReached);
        step(&mut fsm, &mut tlm, &mut q, EventId::OrbitInsertionConfirmed);
        step(&mut fsm, &mut tlm, &mut q, EventId::DeorbitBurnStart);
        step(&mut fsm, &mut tlm, &mut q, EventId::DeorbitBurnComplete);
        tlm.altitude_m = 120_000;
        tlm.velocity_mps = 7600;
        step(&mut fsm, &mut tlm, &mut q, EventId::EntryInterfaceReached);
        tlm.altitude_m = 80_000;
        tlm.dyn_press_pa = 5_000;
        step(&mut fsm, &mut tlm, &mut q, EventId::None);
        tlm.altitude_m = 30_000;
        tlm.velocity_mps = 400;
        step(&mut fsm, &mut tlm, &mut q, EventId::PeakHeatingPassed);
        tlm.altitude_agl_m = 500;
        step(&mut fsm, &mut tlm, &mut q, EventId::LandingFlipInitiated);
        step(&mut fsm, &mut tlm, &mut q, EventId::LandingFlipComplete);
        tlm.altitude_agl_m = 0;
        step(&mut fsm, &mut tlm, &mut q, EventId::Touchdown);

        assert_eq!(fsm.phase(), FlightPhase::StarshipSafed);
    }

    #[test]
    fn fts_fire_immediately_terminates() {
        let mut eff = MockEff::default();
        let mut tlm_link = MockTlm::default();
        let mut fsm =
            FlightStateMachine::new(VehicleRole::SuperHeavyBooster, &mut eff, &mut tlm_link);
        let mut tlm = VehicleTelemetry::pre_launch_default();
        let mut q: EventQueue<8> = EventQueue::new();

        step(&mut fsm, &mut tlm, &mut q, EventId::GroundArmCommand);
        step(&mut fsm, &mut tlm, &mut q, EventId::GroundFtsFire);
        assert_eq!(fsm.phase(), FlightPhase::Fts);

        // Subsequent events must not change phase.
        step(&mut fsm, &mut tlm, &mut q, EventId::EngineStartCommand);
        assert_eq!(fsm.phase(), FlightPhase::Fts);
        // After we drop the FSM, we can inspect the effector mock directly.
        drop(fsm);
        assert!(*eff.fts_fired.borrow());
    }

    #[test]
    fn redline_attitude_rate_aborts() {
        let mut eff = MockEff::default();
        let mut tlm_link = MockTlm::default();
        let mut fsm =
            FlightStateMachine::new(VehicleRole::SuperHeavyBooster, &mut eff, &mut tlm_link);
        let mut tlm = VehicleTelemetry::pre_launch_default();
        tlm.engines_running = 33;
        tlm.accel_mg = 1300;
        let mut q: EventQueue<8> = EventQueue::new();

        // Walk forward to powered flight.
        step(&mut fsm, &mut tlm, &mut q, EventId::GroundArmCommand);
        tlm.lox_pct_x10 = 990;
        tlm.lch4_pct_x10 = 990;
        step(&mut fsm, &mut tlm, &mut q, EventId::PropLoadComplete);
        step(&mut fsm, &mut tlm, &mut q, EventId::EngineStartCommand);
        step(&mut fsm, &mut tlm, &mut q, EventId::ThrustToWeightOk);
        tlm.altitude_agl_m = 200;
        tlm.vertical_mps = 50;
        step(&mut fsm, &mut tlm, &mut q, EventId::None);
        assert_eq!(fsm.phase(), FlightPhase::AscentBoostPhase);

        // Tumbling: pitch rate redline.
        tlm.pitch_rate_dps = 50;
        step(&mut fsm, &mut tlm, &mut q, EventId::None);
        assert_eq!(fsm.phase(), FlightPhase::Abort);
    }
}
