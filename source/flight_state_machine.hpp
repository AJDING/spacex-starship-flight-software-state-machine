// =============================================================================
// flight_state_machine.hpp
//
// Starship-class two-stage launch vehicle flight software state machine.
// Embedded-target oriented: no dynamic allocation, no exceptions, no RTTI.
// Single translation unit per stage; designed to run inside a deterministic
// 100 Hz control loop on the vehicle flight computer.
//
// Two independent FSM instances run concurrently on separate flight computers:
//   - Super Heavy booster (B-stage)
//   - Starship upper stage / orbiter (S-stage)
//
// They exchange a small set of cross-vehicle events over the inter-stage bus
// prior to MECO/separation, and over RF telemetry afterward.
// =============================================================================

#ifndef STARSHIP_FSW_FLIGHT_STATE_MACHINE_HPP
#define STARSHIP_FSW_FLIGHT_STATE_MACHINE_HPP

#include <cstdint>
#include <cstddef>
#include <array>

namespace starship::fsw {

// -----------------------------------------------------------------------------
// Fixed-point time. Mission elapsed time (MET) in milliseconds since T-0.
// Negative values are pre-launch countdown. int64 gives us ~292M years of range
// which is overkill but cheaper than floats for monotonic comparisons.
// -----------------------------------------------------------------------------
using met_ms_t = std::int64_t;

// -----------------------------------------------------------------------------
// Vehicle role. Selected at boot from a hardware strap pin so the same binary
// can be flashed to either flight computer (with care -- in practice you'd
// build separate images, but this keeps the example compact).
// -----------------------------------------------------------------------------
enum class VehicleRole : std::uint8_t {
    SuperHeavyBooster = 0,
    StarshipUpper     = 1,
};

// -----------------------------------------------------------------------------
// Flight phases. The FSM is the union of phases for both stages; transitions
// are guarded by role so the booster never enters orbital phases and the ship
// never enters tower-catch phases.
// -----------------------------------------------------------------------------
enum class FlightPhase : std::uint8_t {
    // Common pre-launch
    Safed                = 0,   // Power-on, all valves closed, no commanding
    PrelaunchChecks      = 1,   // GSE-tethered, sensor health, valve actuation
    PropellantLoad       = 2,   // LOX + LCH4 tanking, autogenous press start
    TerminalCount        = 3,   // T-60s through T-0, abort latching enabled
    Ignition             = 4,   // Engine start sequence, holddown clamps engaged
    Liftoff              = 5,   // T-0, thrust-to-weight > 1.0 confirmed

    // Powered ascent (both stages, but booster owns thrust)
    AscentBoostPhase     = 6,   // Max-Q region, gimbal-heavy
    MECO                 = 7,   // Main Engine Cutoff (booster center engines first)

    // Stage separation
    HotStageSeparation   = 8,   // Ship engines light through interstage vent
    PostSepCoast         = 9,   // Booster + Ship physically separated

    // ---- Booster-only branch ----
    BoostbackBurn        = 10,  // Flip + reverse vector toward launch site
    BoostbackCoast       = 11,
    EntryBurn            = 12,  // 3-engine burn at ~70 km to bleed velocity
    AeroDescent          = 13,  // Grid fins active, hypersonic to subsonic
    LandingBurn          = 14,  // 13 -> 3 -> 1 engine burn profile
    TowerCatch           = 15,  // Mechazilla chopstick capture
    BoosterSafed         = 16,  // Post-catch safing, propellant offload

    // ---- Starship upper-stage branch ----
    AscentVacuumPhase    = 17,  // RVac-dominated, post-separation climb
    SECO                 = 18,  // Second Engine Cutoff
    OrbitalCoast         = 19,  // On-orbit operations, payload deploy, RCS only
    DeorbitBurn          = 20,
    EntryInterface       = 21,  // 122 km, atmospheric interface
    Reentry              = 22,  // Peak heating, TPS-critical
    BellyflopDescent     = 23,  // Skydiver attitude, body-flap controlled
    LandingFlip          = 24,  // Pitch-up maneuver, ~500 m AGL
    PoweredLanding       = 25,  // 3-engine landing burn -> 1-engine touchdown
    StarshipSafed        = 26,

    // Off-nominal terminal states
    Abort                = 27,  // Abort triggered, FTS may follow
    FTS                  = 28,  // Flight Termination System fired
    Anomaly              = 29,  // Caught fault, awaiting ground decision
};

constexpr const char* phase_name(FlightPhase p) noexcept {
    switch (p) {
        case FlightPhase::Safed:              return "SAFED";
        case FlightPhase::PrelaunchChecks:    return "PRELAUNCH_CHECKS";
        case FlightPhase::PropellantLoad:     return "PROPELLANT_LOAD";
        case FlightPhase::TerminalCount:      return "TERMINAL_COUNT";
        case FlightPhase::Ignition:           return "IGNITION";
        case FlightPhase::Liftoff:            return "LIFTOFF";
        case FlightPhase::AscentBoostPhase:   return "ASCENT_BOOST";
        case FlightPhase::MECO:               return "MECO";
        case FlightPhase::HotStageSeparation: return "HOT_STAGE_SEP";
        case FlightPhase::PostSepCoast:       return "POST_SEP_COAST";
        case FlightPhase::BoostbackBurn:      return "BOOSTBACK_BURN";
        case FlightPhase::BoostbackCoast:     return "BOOSTBACK_COAST";
        case FlightPhase::EntryBurn:          return "ENTRY_BURN";
        case FlightPhase::AeroDescent:        return "AERO_DESCENT";
        case FlightPhase::LandingBurn:        return "LANDING_BURN";
        case FlightPhase::TowerCatch:         return "TOWER_CATCH";
        case FlightPhase::BoosterSafed:       return "BOOSTER_SAFED";
        case FlightPhase::AscentVacuumPhase:  return "ASCENT_VACUUM";
        case FlightPhase::SECO:               return "SECO";
        case FlightPhase::OrbitalCoast:       return "ORBITAL_COAST";
        case FlightPhase::DeorbitBurn:        return "DEORBIT_BURN";
        case FlightPhase::EntryInterface:     return "ENTRY_INTERFACE";
        case FlightPhase::Reentry:            return "REENTRY";
        case FlightPhase::BellyflopDescent:   return "BELLYFLOP";
        case FlightPhase::LandingFlip:        return "LANDING_FLIP";
        case FlightPhase::PoweredLanding:     return "POWERED_LANDING";
        case FlightPhase::StarshipSafed:      return "STARSHIP_SAFED";
        case FlightPhase::Abort:              return "ABORT";
        case FlightPhase::FTS:                return "FTS";
        case FlightPhase::Anomaly:            return "ANOMALY";
    }
    return "UNKNOWN";
}

// -----------------------------------------------------------------------------
// Events. Anything that can cause a transition. Events come from three places:
//   1. Sensor monitors (e.g. accelerometer crosses launch threshold)
//   2. Sequencer (e.g. T-0 reached, propellant load complete)
//   3. Ground / range safety (e.g. abort command, FTS arm)
// -----------------------------------------------------------------------------
enum class EventId : std::uint8_t {
    None = 0,

    // Ground / sequencer
    GroundArmCommand,
    GroundAbortCommand,
    GroundFTSArm,
    GroundFTSFire,
    PropLoadComplete,
    TerminalCountStart,
    AutoSequenceStart,         // T-10s, computer takes the count
    EngineStartCommand,         // T-3s
    HolddownRelease,            // T-0

    // Vehicle dynamics
    ThrustToWeightOK,           // accel > 1g sustained
    LiftoffSensed,              // umbilicals released + altitude rising
    MaxQPassed,                 // dynamic pressure peaked and falling
    BoosterMECOReached,         // booster prop or velocity gate met
    HotStageIgnitionConfirmed,  // ship engines lit before separation latch
    SeparationLatchesReleased,
    StagesPhysicallyClear,      // separation distance > 5 m, rates damped

    // Booster-specific
    BoostbackBurnStart,
    BoostbackBurnComplete,
    EntryBurnStart,
    EntryBurnComplete,
    GridFinsDeployed,
    LandingBurnStart,
    LandingBurnTransitionTo3,   // 13 -> 3 engine throttle handoff
    LandingBurnTransitionTo1,
    TowerCatchAcquired,         // chopsticks closed on load pins
    BoosterSafingComplete,

    // Starship-specific
    SECOReached,
    OrbitInsertionConfirmed,
    PayloadDeployComplete,
    DeorbitBurnStart,
    DeorbitBurnComplete,
    EntryInterfaceReached,      // h < 122 km, v > 7.5 km/s
    PeakHeatingPassed,
    BellyflopAttitudeAcquired,
    LandingFlipInitiated,
    LandingFlipComplete,
    Touchdown,
    StarshipSafingComplete,

    // Faults
    EngineOutNonRecoverable,
    AttitudeRateRedline,
    LossOfGNCSolution,
    StructuralRedline,
    TankPressureRedline,
};

// -----------------------------------------------------------------------------
// Telemetry snapshot. The FSM reads this every tick and may raise events.
// All fields use SI base units except where noted; we keep ints where possible
// to stay deterministic on FPU-less safety MCUs.
// -----------------------------------------------------------------------------
struct VehicleTelemetry {
    met_ms_t  met_ms             = -60'000;  // mission elapsed time
    std::int32_t altitude_m      = 0;        // MSL
    std::int32_t altitude_agl_m  = 0;        // above pad / above sea
    std::int32_t velocity_mps    = 0;        // inertial speed magnitude
    std::int32_t vertical_mps    = 0;        // climb rate, signed
    std::int32_t accel_mg        = 0;        // body-axial acceleration, milli-g
    std::int32_t dyn_press_pa    = 0;        // 1/2 * rho * v^2
    std::int16_t pitch_rate_dps  = 0;        // body Y rate, deg/s
    std::int16_t yaw_rate_dps    = 0;
    std::int16_t roll_rate_dps   = 0;

    std::uint8_t engines_running = 0;        // count of healthy engines firing
    std::uint8_t engines_total   = 33;       // 33 for booster, 6 for ship
    std::uint16_t lox_pct_x10    = 0;        // tenths of percent, integer-safe
    std::uint16_t lch4_pct_x10   = 0;
    std::uint16_t header_lox_pct_x10  = 0;   // landing header tank (ship)
    std::uint16_t header_lch4_pct_x10 = 0;

    bool umbilicals_connected    = true;
    bool holddown_engaged        = true;
    bool fts_armed               = false;
    bool gnc_solution_valid      = true;
    bool sep_latches_engaged     = true;
    bool grid_fins_stowed        = true;
    bool flaps_stowed            = true;     // ship body flaps
};

// -----------------------------------------------------------------------------
// Bounded event queue. Single-producer (sensor task), single-consumer (FSM
// task). Lock-free isn't necessary on a cooperative scheduler but we still
// avoid std::queue / heap allocation.
// -----------------------------------------------------------------------------
template <std::size_t N>
class EventQueue {
public:
    bool push(EventId e) noexcept {
        const std::size_t next = (head_ + 1) % N;
        if (next == tail_) return false;     // full -- caller logs overflow
        buf_[head_] = e;
        head_ = next;
        return true;
    }

    bool pop(EventId& out) noexcept {
        if (head_ == tail_) return false;
        out = buf_[tail_];
        tail_ = (tail_ + 1) % N;
        return true;
    }

    bool empty() const noexcept { return head_ == tail_; }

private:
    std::array<EventId, N> buf_{};
    std::size_t head_ = 0;
    std::size_t tail_ = 0;
};

// -----------------------------------------------------------------------------
// Hardware abstraction. In flight this is implemented against the actual
// effector bus (gimbal, valve, pyro). The FSM only ever calls these -- it
// never pokes a register directly, which makes it testable on the bench with
// a mock implementation.
// -----------------------------------------------------------------------------
class IEffectors {
public:
    virtual ~IEffectors() = default;

    virtual void command_engine_start_sequence() noexcept = 0;
    virtual void command_engine_throttle(std::uint8_t engine_idx, std::uint8_t pct) noexcept = 0;
    virtual void command_engine_shutdown(std::uint8_t engine_idx) noexcept = 0;
    virtual void command_all_engines_shutdown() noexcept = 0;

    virtual void release_holddown_clamps() noexcept = 0;
    virtual void release_separation_latches() noexcept = 0;
    virtual void deploy_grid_fins() noexcept = 0;
    virtual void stow_grid_fins() noexcept = 0;
    virtual void deploy_flaps() noexcept = 0;
    virtual void set_flap_command(std::int8_t fwd_pct, std::int8_t aft_pct) noexcept = 0;

    virtual void arm_fts() noexcept = 0;
    virtual void fire_fts() noexcept = 0;

    virtual void set_rcs_enabled(bool en) noexcept = 0;
    virtual void set_autogenous_press(bool en) noexcept = 0;
    virtual void open_vent_valves() noexcept = 0;
    virtual void close_vent_valves() noexcept = 0;
};

class ITelemetryLink {
public:
    virtual ~ITelemetryLink() = default;
    virtual void publish_phase_change(FlightPhase from, FlightPhase to, met_ms_t t) noexcept = 0;
    virtual void publish_event(EventId e, met_ms_t t) noexcept = 0;
    virtual void publish_anomaly(std::uint16_t code, met_ms_t t) noexcept = 0;
};

// -----------------------------------------------------------------------------
// The state machine itself.
//
// Design notes:
//   - Pure switch-on-state, no virtual dispatch on the hot path.
//   - on_entry / on_exit hooks are inlined branches; keeps the icache hot and
//     gives a single point to set effector commands when entering a phase.
//   - guard() functions return true only when ALL preconditions hold; we
//     prefer to stay in a phase one extra tick than to transition prematurely.
//   - Every transition pushes to telemetry so ground can see exactly what
//     the vehicle thought, when.
// -----------------------------------------------------------------------------
class FlightStateMachine {
public:
    FlightStateMachine(VehicleRole role,
                       IEffectors& effectors,
                       ITelemetryLink& telemetry) noexcept
        : role_(role), eff_(effectors), tlm_(telemetry),
          phase_(FlightPhase::Safed), phase_entry_met_ms_(-60'000) {}

    // Called every control tick (typically 100 Hz). Pulls events, evaluates
    // telemetry-driven guards, advances the phase if appropriate, and runs
    // the per-phase periodic action.
    void tick(const VehicleTelemetry& tlm, EventQueue<64>& events) noexcept;

    FlightPhase phase() const noexcept { return phase_; }
    VehicleRole role()  const noexcept { return role_; }

private:
    void transition(FlightPhase next, met_ms_t now) noexcept;
    void on_entry(FlightPhase p, met_ms_t now) noexcept;
    void on_exit (FlightPhase p, met_ms_t now) noexcept;
    void periodic(FlightPhase p, const VehicleTelemetry& tlm) noexcept;

    // Per-tick guard evaluation -- returns the phase we *should* be in given
    // current telemetry. Returns the current phase if no transition is due.
    FlightPhase evaluate(const VehicleTelemetry& tlm, EventId latest_event) noexcept;

    // Booster + ship branch evaluators, separated so they're easier to read
    // and so the role check is explicit.
    FlightPhase evaluate_common (const VehicleTelemetry& tlm, EventId e) noexcept;
    FlightPhase evaluate_booster(const VehicleTelemetry& tlm, EventId e) noexcept;
    FlightPhase evaluate_ship   (const VehicleTelemetry& tlm, EventId e) noexcept;

    // Fault checks that can override into Abort / FTS regardless of phase.
    bool check_redlines(const VehicleTelemetry& tlm) noexcept;

    VehicleRole       role_;
    IEffectors&       eff_;
    ITelemetryLink&   tlm_;
    FlightPhase       phase_;
    met_ms_t          phase_entry_met_ms_;

    // Sticky flags that span phases. Kept here so the FSM is the single
    // source of truth; sensor task only feeds events.
    bool fts_armed_       = false;
    bool boostback_done_  = false;
    bool entry_burn_done_ = false;
};

} // namespace starship::fsw

#endif // STARSHIP_FSW_FLIGHT_STATE_MACHINE_HPP
