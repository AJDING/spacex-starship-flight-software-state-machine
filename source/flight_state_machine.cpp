// =============================================================================
// flight_state_machine.cpp
// =============================================================================

#include "flight_state_machine.hpp"

namespace starship::fsw {

// -----------------------------------------------------------------------------
// Redlines. If any of these trip during powered flight we go to Abort.
// During pre-launch we go to Safed; on the pad an abort means scrub, not FTS.
// Numbers are illustrative -- real values come from loads + GNC analysis.
// -----------------------------------------------------------------------------
namespace redline {
    constexpr std::int16_t kMaxBodyRateDps    = 30;     // any axis
    constexpr std::int32_t kMaxDynPressPa     = 50'000; // ~Max-Q + margin
    constexpr std::uint8_t kMinEnginesAscent  = 30;     // booster: 33 - 3 out
    constexpr std::uint8_t kMinEnginesShipAsc = 5;      // ship: 6 - 1 out
}

bool FlightStateMachine::check_redlines(const VehicleTelemetry& tlm) noexcept
{
    // Attitude rate redline -- always active once we're flying.
    if (phase_ >= FlightPhase::Liftoff && phase_ <= FlightPhase::PoweredLanding) {
        const auto p = tlm.pitch_rate_dps < 0 ? -tlm.pitch_rate_dps : tlm.pitch_rate_dps;
        const auto y = tlm.yaw_rate_dps   < 0 ? -tlm.yaw_rate_dps   : tlm.yaw_rate_dps;
        const auto r = tlm.roll_rate_dps  < 0 ? -tlm.roll_rate_dps  : tlm.roll_rate_dps;
        if (p > redline::kMaxBodyRateDps ||
            y > redline::kMaxBodyRateDps ||
            r > redline::kMaxBodyRateDps) {
            return true;
        }
    }

    // GNC solution loss during ascent or entry is always fatal to the phase.
    if (!tlm.gnc_solution_valid &&
        phase_ != FlightPhase::Safed &&
        phase_ != FlightPhase::PrelaunchChecks &&
        phase_ != FlightPhase::OrbitalCoast) {
        return true;
    }

    // Engine-out check during ascent only. Vacuum phase has different limits
    // because the ship can complete to orbit on 4-of-6 in some trajectories;
    // we keep the simple version here.
    if (phase_ == FlightPhase::AscentBoostPhase) {
        const std::uint8_t min_eng = (role_ == VehicleRole::SuperHeavyBooster)
                                     ? redline::kMinEnginesAscent
                                     : redline::kMinEnginesShipAsc;
        if (tlm.engines_running < min_eng) return true;
    }

    return false;
}

// -----------------------------------------------------------------------------
// Entry / exit / periodic actions.
//
// on_entry is where we actually command the world. Transitioning into
// HotStageSeparation, for instance, is what fires the latch pyros.
// -----------------------------------------------------------------------------
void FlightStateMachine::on_entry(FlightPhase p, met_ms_t now) noexcept
{
    phase_entry_met_ms_ = now;

    switch (p) {
    case FlightPhase::PropellantLoad:
        eff_.set_autogenous_press(false);
        eff_.open_vent_valves();
        break;

    case FlightPhase::TerminalCount:
        eff_.set_autogenous_press(true);
        eff_.close_vent_valves();
        break;

    case FlightPhase::Ignition:
        // Engine start sequence -- staggered ignition handled by the engine
        // controller. FSM just initiates and waits for thrust-up confirmation.
        eff_.command_engine_start_sequence();
        break;

    case FlightPhase::Liftoff:
        eff_.release_holddown_clamps();
        break;

    case FlightPhase::MECO:
        // Booster: shut down center engines first, leave outer ring lit
        // briefly to maintain authority through hot-staging.
        if (role_ == VehicleRole::SuperHeavyBooster) {
            for (std::uint8_t i = 0; i < 13; ++i) eff_.command_engine_shutdown(i);
        }
        break;

    case FlightPhase::HotStageSeparation:
        // Ship engines should already be lit (event gated transition).
        // Now release the latches and let differential thrust push us apart.
        eff_.release_separation_latches();
        break;

    case FlightPhase::PostSepCoast:
        // Booster: kill remaining engines momentarily, prepare for boostback.
        // Ship: continue burning -- no action here.
        if (role_ == VehicleRole::SuperHeavyBooster) {
            eff_.command_all_engines_shutdown();
        }
        break;

    // ---- Booster recovery branch ----
    case FlightPhase::BoostbackBurn:
        // Light center 13 engines, gimbal hard-over to flip the stack.
        for (std::uint8_t i = 0; i < 13; ++i) eff_.command_engine_throttle(i, 100);
        break;

    case FlightPhase::BoostbackCoast:
        eff_.command_all_engines_shutdown();
        eff_.set_rcs_enabled(true);
        break;

    case FlightPhase::EntryBurn:
        // Re-light 3 center engines, retrograde, ~30s burn.
        for (std::uint8_t i = 0; i < 3; ++i) eff_.command_engine_throttle(i, 100);
        break;

    case FlightPhase::AeroDescent:
        eff_.command_all_engines_shutdown();
        eff_.deploy_grid_fins();
        break;

    case FlightPhase::LandingBurn:
        // 13-engine landing burn for max thrust dispersion margin;
        // throttles down through the burn.
        for (std::uint8_t i = 0; i < 13; ++i) eff_.command_engine_throttle(i, 100);
        break;

    case FlightPhase::TowerCatch:
        // The catch itself is a Mechazilla / GSE action -- vehicle just holds
        // attitude on the center engine and zeroes vertical velocity at the
        // catch pins. Stow grid fins so they don't snag the chopsticks.
        eff_.stow_grid_fins();
        break;

    case FlightPhase::BoosterSafed:
        eff_.command_all_engines_shutdown();
        eff_.set_rcs_enabled(false);
        eff_.open_vent_valves();
        break;

    // ---- Ship orbital + reentry branch ----
    case FlightPhase::SECO:
        eff_.command_all_engines_shutdown();
        eff_.set_autogenous_press(false);
        break;

    case FlightPhase::OrbitalCoast:
        eff_.set_rcs_enabled(true);
        break;

    case FlightPhase::DeorbitBurn:
        // Three RVacs on the ship; lower throttle than ascent.
        for (std::uint8_t i = 3; i < 6; ++i) eff_.command_engine_throttle(i, 60);
        break;

    case FlightPhase::EntryInterface:
        eff_.command_all_engines_shutdown();
        eff_.set_rcs_enabled(true);
        eff_.deploy_flaps();
        // Initial flap config: belly-first, slight pitch authority.
        eff_.set_flap_command(20, 20);
        break;

    case FlightPhase::Reentry:
        // Active flap modulation -- in real code GNC owns this; FSM just
        // hands off control. Here we set a reasonable pre-handoff default.
        eff_.set_flap_command(50, 50);
        break;

    case FlightPhase::BellyflopDescent:
        // RCS off (atmosphere thick enough that flaps + body aero dominate).
        eff_.set_rcs_enabled(false);
        break;

    case FlightPhase::LandingFlip:
        // Light 3 sea-level Raptors using header tank propellant.
        for (std::uint8_t i = 0; i < 3; ++i) eff_.command_engine_throttle(i, 100);
        break;

    case FlightPhase::PoweredLanding:
        // Throttle down + drop to single engine just before touchdown.
        for (std::uint8_t i = 1; i < 3; ++i) eff_.command_engine_shutdown(i);
        eff_.command_engine_throttle(0, 50);
        break;

    case FlightPhase::StarshipSafed:
        eff_.command_all_engines_shutdown();
        eff_.set_rcs_enabled(false);
        eff_.open_vent_valves();
        break;

    case FlightPhase::Abort:
        // Abort != FTS. Engines shut down, vehicle goes ballistic.
        // Range safety decides whether to go to FTS based on impact prediction.
        eff_.command_all_engines_shutdown();
        eff_.arm_fts();
        fts_armed_ = true;
        break;

    case FlightPhase::FTS:
        eff_.fire_fts();
        break;

    default:
        break;
    }
}

void FlightStateMachine::on_exit(FlightPhase p, met_ms_t now) noexcept
{
    (void)now;
    switch (p) {
    case FlightPhase::OrbitalCoast:
        // Re-pressurize main tanks for deorbit burn.
        eff_.set_autogenous_press(true);
        break;
    default:
        break;
    }
}

void FlightStateMachine::periodic(FlightPhase p, const VehicleTelemetry& tlm) noexcept
{
    // Most per-phase work belongs in dedicated controllers (GNC, engine, TPS);
    // the FSM only owns the discrete-event logic. We do, however, run a few
    // safety-critical checks that change behavior over time within a phase.

    switch (p) {
    case FlightPhase::LandingBurn: {
        // Throttle handoff schedule: 13 engines until ~500m, then 3, then 1.
        if (tlm.altitude_agl_m < 100) {
            for (std::uint8_t i = 1; i < 13; ++i) eff_.command_engine_shutdown(i);
            eff_.command_engine_throttle(0, 80);
        } else if (tlm.altitude_agl_m < 500) {
            for (std::uint8_t i = 3; i < 13; ++i) eff_.command_engine_shutdown(i);
        }
        break;
    }
    case FlightPhase::PoweredLanding: {
        if (tlm.altitude_agl_m < 50) {
            eff_.command_engine_throttle(0, 30);
        }
        break;
    }
    default:
        break;
    }
}

// -----------------------------------------------------------------------------
// Transition with telemetry.
// -----------------------------------------------------------------------------
void FlightStateMachine::transition(FlightPhase next, met_ms_t now) noexcept
{
    if (next == phase_) return;
    const FlightPhase prev = phase_;
    on_exit(prev, now);
    phase_ = next;
    // Publish from on_entry uses phase_ which is now `next`; we want the
    // transition message to show prev->next, so do it here explicitly.
    tlm_.publish_phase_change(prev, next, now);
    on_entry(next, now);
}

// -----------------------------------------------------------------------------
// Common (pre-separation) evaluator. Both vehicles share these phases up to
// PostSepCoast; afterward they diverge.
// -----------------------------------------------------------------------------
FlightPhase FlightStateMachine::evaluate_common(const VehicleTelemetry& tlm, EventId e) noexcept
{
    switch (phase_) {
    case FlightPhase::Safed:
        if (e == EventId::GroundArmCommand) return FlightPhase::PrelaunchChecks;
        break;

    case FlightPhase::PrelaunchChecks:
        if (e == EventId::GroundAbortCommand) return FlightPhase::Safed;
        // Sequencer transitions to PropellantLoad once health checks pass.
        if (e == EventId::PropLoadComplete) return FlightPhase::TerminalCount;
        // (in reality there'd be an explicit start-prop-load event; we
        // simplify by skipping straight in once arming completes)
        return FlightPhase::PropellantLoad;

    case FlightPhase::PropellantLoad:
        if (e == EventId::GroundAbortCommand) return FlightPhase::Safed;
        if (e == EventId::PropLoadComplete &&
            tlm.lox_pct_x10 > 980 && tlm.lch4_pct_x10 > 980) {
            return FlightPhase::TerminalCount;
        }
        break;

    case FlightPhase::TerminalCount:
        if (e == EventId::GroundAbortCommand) return FlightPhase::Safed;
        if (e == EventId::EngineStartCommand) return FlightPhase::Ignition;
        break;

    case FlightPhase::Ignition:
        if (e == EventId::GroundAbortCommand) return FlightPhase::Safed;
        // T/W must clear before holddown release. This is the launch commit
        // gate -- if we don't see it, holddown clamps stay engaged.
        // Min healthy engines depends on role.
        {
            const std::uint8_t min_eng =
                (role_ == VehicleRole::SuperHeavyBooster) ? 28 : 5;
            if (e == EventId::ThrustToWeightOK && tlm.engines_running >= min_eng) {
                return FlightPhase::Liftoff;
            }
            // Insufficient thrust => abort start, scrub.
            if (tlm.met_ms - phase_entry_met_ms_ > 5'000 &&
                tlm.engines_running < min_eng) {
                eff_.command_all_engines_shutdown();
                return FlightPhase::Safed;
            }
        }
        break;

    case FlightPhase::Liftoff:
        // Brief phase -- just confirm we cleared the tower / are climbing.
        if (tlm.altitude_agl_m > 100 && tlm.vertical_mps > 10) {
            return FlightPhase::AscentBoostPhase;
        }
        break;

    case FlightPhase::AscentBoostPhase:
        // Booster owns MECO timing; ship FSM mirrors it via inter-stage event.
        if (e == EventId::BoosterMECOReached) return FlightPhase::MECO;
        break;

    case FlightPhase::MECO:
        // Hot-staging: ship lights its engines while booster outers still on,
        // then we transition. Gated on actual ignition confirmation, not time.
        if (e == EventId::HotStageIgnitionConfirmed) {
            return FlightPhase::HotStageSeparation;
        }
        break;

    case FlightPhase::HotStageSeparation:
        if (e == EventId::SeparationLatchesReleased &&
            e == EventId::StagesPhysicallyClear) {
            return FlightPhase::PostSepCoast;
        }
        // Single-event version (events arrive separately):
        if (e == EventId::StagesPhysicallyClear) {
            return FlightPhase::PostSepCoast;
        }
        break;

    case FlightPhase::PostSepCoast:
        // Branch into role-specific evaluators -- handled by caller.
        break;

    default:
        break;
    }
    return phase_; // no transition
}

// -----------------------------------------------------------------------------
// Booster recovery evaluator.
// -----------------------------------------------------------------------------
FlightPhase FlightStateMachine::evaluate_booster(const VehicleTelemetry& tlm, EventId e) noexcept
{
    switch (phase_) {
    case FlightPhase::PostSepCoast:
        // Wait until rates are damped and we're clear of the ship plume.
        if (e == EventId::BoostbackBurnStart) return FlightPhase::BoostbackBurn;
        break;

    case FlightPhase::BoostbackBurn:
        if (e == EventId::BoostbackBurnComplete) {
            boostback_done_ = true;
            return FlightPhase::BoostbackCoast;
        }
        break;

    case FlightPhase::BoostbackCoast:
        // ~70 km altitude, nose up, prep for entry.
        if (e == EventId::EntryBurnStart || tlm.altitude_m < 75'000) {
            return FlightPhase::EntryBurn;
        }
        break;

    case FlightPhase::EntryBurn:
        if (e == EventId::EntryBurnComplete) {
            entry_burn_done_ = true;
            return FlightPhase::AeroDescent;
        }
        break;

    case FlightPhase::AeroDescent:
        // Subsonic gate -- below ~Mach 1 we're ready to commit to landing burn.
        if (e == EventId::LandingBurnStart || tlm.velocity_mps < 350) {
            return FlightPhase::LandingBurn;
        }
        break;

    case FlightPhase::LandingBurn:
        if (e == EventId::TowerCatchAcquired || tlm.altitude_agl_m < 5) {
            return FlightPhase::TowerCatch;
        }
        break;

    case FlightPhase::TowerCatch:
        if (e == EventId::BoosterSafingComplete ||
            tlm.met_ms - phase_entry_met_ms_ > 30'000) {
            return FlightPhase::BoosterSafed;
        }
        break;

    default: break;
    }
    return phase_;
}

// -----------------------------------------------------------------------------
// Starship orbital + reentry evaluator.
// -----------------------------------------------------------------------------
FlightPhase FlightStateMachine::evaluate_ship(const VehicleTelemetry& tlm, EventId e) noexcept
{
    switch (phase_) {
    case FlightPhase::PostSepCoast:
        // Ship engines are still firing -- this phase is brief.
        return FlightPhase::AscentVacuumPhase;

    case FlightPhase::AscentVacuumPhase:
        if (e == EventId::SECOReached) return FlightPhase::SECO;
        // Velocity gate as backup: orbital insertion velocity threshold.
        if (tlm.velocity_mps > 7'700) return FlightPhase::SECO;
        break;

    case FlightPhase::SECO:
        if (e == EventId::OrbitInsertionConfirmed) return FlightPhase::OrbitalCoast;
        break;

    case FlightPhase::OrbitalCoast:
        if (e == EventId::DeorbitBurnStart) return FlightPhase::DeorbitBurn;
        break;

    case FlightPhase::DeorbitBurn:
        if (e == EventId::DeorbitBurnComplete) {
            // Coast to entry interface -- we model this as staying in
            // OrbitalCoast briefly until EntryInterface event, but in practice
            // a dedicated CoastToEntry phase would be cleaner.
            return FlightPhase::OrbitalCoast;
        }
        break;

    case FlightPhase::EntryInterface:
        if (tlm.altitude_m < 100'000 && tlm.dyn_press_pa > 100) {
            return FlightPhase::Reentry;
        }
        if (e == EventId::EntryInterfaceReached) {
            // already in this phase, no-op
        }
        break;

    case FlightPhase::Reentry:
        if (e == EventId::PeakHeatingPassed && tlm.velocity_mps < 500) {
            return FlightPhase::BellyflopDescent;
        }
        // Backup: low altitude + low dyn press means we're past peak heating.
        if (tlm.altitude_m < 50'000 && tlm.velocity_mps < 600) {
            return FlightPhase::BellyflopDescent;
        }
        break;

    case FlightPhase::BellyflopDescent:
        // Flip altitude is critical -- header tank propellant is finite.
        if (e == EventId::LandingFlipInitiated || tlm.altitude_agl_m < 600) {
            return FlightPhase::LandingFlip;
        }
        break;

    case FlightPhase::LandingFlip:
        if (e == EventId::LandingFlipComplete) {
            return FlightPhase::PoweredLanding;
        }
        // Backup: vertical attitude (would actually come from IMU; we approximate)
        break;

    case FlightPhase::PoweredLanding:
        if (e == EventId::Touchdown || tlm.altitude_agl_m < 1) {
            return FlightPhase::StarshipSafed;
        }
        break;

    default: break;
    }

    // OrbitalCoast -> EntryInterface transition lives outside the switch
    // because it can fire from inside DeorbitBurn's fall-through.
    if (phase_ == FlightPhase::OrbitalCoast && e == EventId::EntryInterfaceReached) {
        return FlightPhase::EntryInterface;
    }

    return phase_;
}

// -----------------------------------------------------------------------------
// Top-level evaluate. Order matters:
//   1) FTS / Anomaly are absorbing terminal states -- never leave them.
//   2) Redline checks can short-circuit any phase to Abort.
//   3) Common transitions, then role-specific.
// -----------------------------------------------------------------------------
FlightPhase FlightStateMachine::evaluate(const VehicleTelemetry& tlm, EventId e) noexcept
{
    if (phase_ == FlightPhase::FTS || phase_ == FlightPhase::Anomaly) {
        return phase_;
    }

    if (e == EventId::GroundFTSFire) return FlightPhase::FTS;
    if (e == EventId::GroundFTSArm)  fts_armed_ = true;

    if (e == EventId::GroundAbortCommand) return FlightPhase::Abort;

    if (check_redlines(tlm)) return FlightPhase::Abort;

    // Try common pre-separation transitions first.
    const FlightPhase common_next = evaluate_common(tlm, e);
    if (common_next != phase_) return common_next;

    // Branch: only apply if we're in (or past) PostSepCoast.
    if (phase_ >= FlightPhase::PostSepCoast) {
        if (role_ == VehicleRole::SuperHeavyBooster) {
            return evaluate_booster(tlm, e);
        } else {
            return evaluate_ship(tlm, e);
        }
    }
    return phase_;
}

// -----------------------------------------------------------------------------
// Tick: drain events, evaluate, run periodic effector adjustments.
//
// Invariant: by the time tick() returns, the FSM is in a phase that is stable
// w.r.t. the current telemetry and pending events. We achieve this by looping
// until no transition fires; this lets a single event drive a chain of
// transitions (e.g. PostSepCoast -> AscentVacuum -> SECO when velocity is
// already past the SECO gate at separation).
//
// We bound the loop to defend against any pathological re-entry. In practice
// 3-4 chained transitions is the deepest chain we'd ever see.
// -----------------------------------------------------------------------------
void FlightStateMachine::tick(const VehicleTelemetry& tlm, EventQueue<64>& events) noexcept
{
    constexpr int kMaxChain = 8;

    EventId e = EventId::None;
    bool any_event = false;

    // Drain queued events. Each event may cascade through several transitions
    // before stabilizing.
    while (events.pop(e)) {
        any_event = true;
        tlm_.publish_event(e, tlm.met_ms);

        // Apply this event, then keep advancing on telemetry alone until
        // no more transitions fire. The event itself only counts on the
        // first iteration; subsequent loop iterations use EventId::None.
        EventId effective = e;
        for (int i = 0; i < kMaxChain; ++i) {
            const FlightPhase next = evaluate(tlm, effective);
            if (next == phase_) break;
            transition(next, tlm.met_ms);
            effective = EventId::None;
        }
    }

    // No events this tick? Still run telemetry-driven evaluation; same
    // chained-transition handling.
    if (!any_event) {
        for (int i = 0; i < kMaxChain; ++i) {
            const FlightPhase next = evaluate(tlm, EventId::None);
            if (next == phase_) break;
            transition(next, tlm.met_ms);
        }
    }

    // Per-phase periodic action (e.g. landing burn engine throttle schedule).
    periodic(phase_, tlm);
}

} // namespace starship::fsw
