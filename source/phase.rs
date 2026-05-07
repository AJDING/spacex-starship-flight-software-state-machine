//! Flight phases. The FSM is the union of phases for both stages; transitions
//! are guarded by role so the booster never enters orbital phases and the
//! ship never enters tower-catch phases.

/// All flight phases for both stages plus terminal states.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum FlightPhase {
    // ---- Common pre-launch ----
    /// Power-on, all valves closed, no commanding.
    Safed = 0,
    /// GSE-tethered, sensor health, valve actuation tests.
    PrelaunchChecks = 1,
    /// LOX + LCH4 tanking, autogenous pressurization start.
    PropellantLoad = 2,
    /// T-60s through T-0; abort latching enabled.
    TerminalCount = 3,
    /// Engine start sequence; holddown clamps engaged.
    Ignition = 4,
    /// T-0; thrust-to-weight > 1.0 confirmed.
    Liftoff = 5,

    // ---- Powered ascent ----
    /// Max-Q region; gimbal-heavy.
    AscentBoostPhase = 6,
    /// Main Engine Cutoff (booster center engines first).
    Meco = 7,

    // ---- Stage separation ----
    /// Ship engines light through interstage vent.
    HotStageSeparation = 8,
    /// Booster + Ship physically separated.
    PostSepCoast = 9,

    // ---- Booster recovery branch ----
    /// Flip + reverse vector toward launch site.
    BoostbackBurn = 10,
    /// Coast between boostback and entry burns.
    BoostbackCoast = 11,
    /// 3-engine burn at ~70 km to bleed velocity.
    EntryBurn = 12,
    /// Grid fins active, hypersonic to subsonic.
    AeroDescent = 13,
    /// 13 -> 3 -> 1 engine burn profile.
    LandingBurn = 14,
    /// Mechazilla chopstick capture.
    TowerCatch = 15,
    /// Post-catch safing, propellant offload.
    BoosterSafed = 16,

    // ---- Starship upper-stage branch ----
    /// RVac-dominated; post-separation climb.
    AscentVacuumPhase = 17,
    /// Second Engine Cutoff.
    Seco = 18,
    /// On-orbit operations; payload deploy; RCS only.
    OrbitalCoast = 19,
    /// Retrograde burn to lower perigee into atmosphere.
    DeorbitBurn = 20,
    /// 122 km, atmospheric interface.
    EntryInterface = 21,
    /// Peak heating; TPS-critical.
    Reentry = 22,
    /// Skydiver attitude; body-flap controlled.
    BellyflopDescent = 23,
    /// Pitch-up maneuver, ~500 m AGL.
    LandingFlip = 24,
    /// 3-engine landing burn -> 1-engine touchdown.
    PoweredLanding = 25,
    /// Post-landing safing.
    StarshipSafed = 26,

    // ---- Off-nominal terminal states ----
    /// Abort triggered; FTS may follow.
    Abort = 27,
    /// Flight Termination System fired.
    Fts = 28,
    /// Caught fault, awaiting ground decision.
    Anomaly = 29,
}

impl FlightPhase {
    /// Stable string name for telemetry / logs. `&'static str` only — never
    /// allocates.
    pub const fn name(self) -> &'static str {
        match self {
            FlightPhase::Safed => "SAFED",
            FlightPhase::PrelaunchChecks => "PRELAUNCH_CHECKS",
            FlightPhase::PropellantLoad => "PROPELLANT_LOAD",
            FlightPhase::TerminalCount => "TERMINAL_COUNT",
            FlightPhase::Ignition => "IGNITION",
            FlightPhase::Liftoff => "LIFTOFF",
            FlightPhase::AscentBoostPhase => "ASCENT_BOOST",
            FlightPhase::Meco => "MECO",
            FlightPhase::HotStageSeparation => "HOT_STAGE_SEP",
            FlightPhase::PostSepCoast => "POST_SEP_COAST",
            FlightPhase::BoostbackBurn => "BOOSTBACK_BURN",
            FlightPhase::BoostbackCoast => "BOOSTBACK_COAST",
            FlightPhase::EntryBurn => "ENTRY_BURN",
            FlightPhase::AeroDescent => "AERO_DESCENT",
            FlightPhase::LandingBurn => "LANDING_BURN",
            FlightPhase::TowerCatch => "TOWER_CATCH",
            FlightPhase::BoosterSafed => "BOOSTER_SAFED",
            FlightPhase::AscentVacuumPhase => "ASCENT_VACUUM",
            FlightPhase::Seco => "SECO",
            FlightPhase::OrbitalCoast => "ORBITAL_COAST",
            FlightPhase::DeorbitBurn => "DEORBIT_BURN",
            FlightPhase::EntryInterface => "ENTRY_INTERFACE",
            FlightPhase::Reentry => "REENTRY",
            FlightPhase::BellyflopDescent => "BELLYFLOP",
            FlightPhase::LandingFlip => "LANDING_FLIP",
            FlightPhase::PoweredLanding => "POWERED_LANDING",
            FlightPhase::StarshipSafed => "STARSHIP_SAFED",
            FlightPhase::Abort => "ABORT",
            FlightPhase::Fts => "FTS",
            FlightPhase::Anomaly => "ANOMALY",
        }
    }

    /// Is this a terminal state from which we never leave?
    pub const fn is_terminal(self) -> bool {
        matches!(
            self,
            FlightPhase::Fts | FlightPhase::Anomaly |
            FlightPhase::BoosterSafed | FlightPhase::StarshipSafed
        )
    }

    /// Are we currently in powered flight (engines should be commanded)?
    pub const fn is_powered_flight(self) -> bool {
        matches!(
            self,
            FlightPhase::Ignition |
            FlightPhase::Liftoff |
            FlightPhase::AscentBoostPhase |
            FlightPhase::AscentVacuumPhase |
            FlightPhase::BoostbackBurn |
            FlightPhase::EntryBurn |
            FlightPhase::LandingBurn |
            FlightPhase::DeorbitBurn |
            FlightPhase::LandingFlip |
            FlightPhase::PoweredLanding
        )
    }
}
