//! Discrete events that can drive an FSM transition.
//!
//! Events come from three sources:
//! 1. **Sensor monitors** — e.g. accelerometer crosses launch threshold.
//! 2. **Sequencer** — e.g. T-0 reached; propellant load complete.
//! 3. **Ground / range safety** — e.g. abort command, FTS arm.
//!
//! Events should be edge-triggered: the same condition shouldn't push the
//! same event repeatedly. The sensor task is responsible for de-bouncing
//! and latching; the FSM trusts each event to be intentional.

/// Event identifier. All variants fit in one byte.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum EventId {
    /// Sentinel — used when polling without a real event.
    None,

    // ---- Ground / sequencer ----
    /// Ground operator armed the vehicle for fueling.
    GroundArmCommand,
    /// Ground operator commanded an abort.
    GroundAbortCommand,
    /// Ground armed the FTS.
    GroundFtsArm,
    /// Ground (or autonomous range safety) fired the FTS.
    GroundFtsFire,
    /// Tanks above 98% per fill-level sensors.
    PropLoadComplete,
    /// T-60s; terminal sequence begins.
    TerminalCountStart,
    /// T-10s; auto-sequencer takes the count.
    AutoSequenceStart,
    /// T-3s; engine start commanded.
    EngineStartCommand,
    /// T-0; holddown released.
    HolddownRelease,

    // ---- Vehicle dynamics ----
    /// Body-axial acceleration > 1g sustained.
    ThrustToWeightOk,
    /// Umbilicals released and altitude rising.
    LiftoffSensed,
    /// Dynamic pressure peaked and now falling.
    MaxQPassed,
    /// Booster propellant or velocity gate met.
    BoosterMecoReached,
    /// Ship engines confirmed lit before separation latch.
    HotStageIgnitionConfirmed,
    /// Separation latches released.
    SeparationLatchesReleased,
    /// Stages > 5 m apart, rates damped.
    StagesPhysicallyClear,

    // ---- Booster-specific ----
    /// Boostback burn commanded and ignition confirmed.
    BoostbackBurnStart,
    /// Boostback burn complete.
    BoostbackBurnComplete,
    /// Entry burn ignition confirmed.
    EntryBurnStart,
    /// Entry burn shutdown.
    EntryBurnComplete,
    /// Grid fins deployed and locked.
    GridFinsDeployed,
    /// Landing burn 13-engine ignition.
    LandingBurnStart,
    /// 13 -> 3 engine throttle handoff.
    LandingBurnTransitionTo3,
    /// 3 -> 1 engine handoff.
    LandingBurnTransitionTo1,
    /// Mechazilla chopsticks closed on load pins.
    TowerCatchAcquired,
    /// Booster fully safed post-catch.
    BoosterSafingComplete,

    // ---- Starship-specific ----
    /// SECO reached.
    SecoReached,
    /// Orbit insertion velocity + altitude confirmed.
    OrbitInsertionConfirmed,
    /// Payload(s) deployed.
    PayloadDeployComplete,
    /// Deorbit burn started.
    DeorbitBurnStart,
    /// Deorbit burn complete.
    DeorbitBurnComplete,
    /// h < 122 km, v > 7.5 km/s.
    EntryInterfaceReached,
    /// Past peak heating; TPS still nominal.
    PeakHeatingPassed,
    /// Belly-down attitude acquired and stable.
    BellyflopAttitudeAcquired,
    /// Landing flip commanded.
    LandingFlipInitiated,
    /// Vehicle vertical, header tank engines lit.
    LandingFlipComplete,
    /// Touchdown sensed.
    Touchdown,
    /// Ship fully safed post-landing.
    StarshipSafingComplete,

    // ---- Faults ----
    /// Engine-out condition that exceeds redline margin.
    EngineOutNonRecoverable,
    /// Body rate redline (any axis).
    AttitudeRateRedline,
    /// GNC lost INS / star tracker convergence.
    LossOfGncSolution,
    /// Strain / load redline.
    StructuralRedline,
    /// Tank pressure outside operating envelope.
    TankPressureRedline,
}
