// =============================================================================
// main_sim.cpp -- bench-test driver. Mocks effectors, walks a nominal mission.
// Compile: g++ -std=c++17 -Wall -Wextra -O2 main_sim.cpp flight_state_machine.cpp -o sim
// =============================================================================

#include "flight_state_machine.hpp"
#include <cstdio>

using namespace starship::fsw;

class StubEffectors final : public IEffectors {
public:
    void command_engine_start_sequence() noexcept override {
        std::printf("  [EFF] engine start sequence\n");
    }
    void command_engine_throttle(std::uint8_t i, std::uint8_t pct) noexcept override {
        // very chatty; comment out for cleaner output
        (void)i; (void)pct;
    }
    void command_engine_shutdown(std::uint8_t i) noexcept override { (void)i; }
    void command_all_engines_shutdown() noexcept override {
        std::printf("  [EFF] ALL ENGINES OFF\n");
    }
    void release_holddown_clamps() noexcept override {
        std::printf("  [EFF] holddown clamps released\n");
    }
    void release_separation_latches() noexcept override {
        std::printf("  [EFF] sep latches released\n");
    }
    void deploy_grid_fins() noexcept override   { std::printf("  [EFF] grid fins deployed\n"); }
    void stow_grid_fins() noexcept override     { std::printf("  [EFF] grid fins stowed\n"); }
    void deploy_flaps() noexcept override       { std::printf("  [EFF] flaps deployed\n"); }
    void set_flap_command(std::int8_t f, std::int8_t a) noexcept override { (void)f;(void)a; }
    void arm_fts() noexcept override            { std::printf("  [EFF] FTS ARMED\n"); }
    void fire_fts() noexcept override           { std::printf("  [EFF] FTS FIRED\n"); }
    void set_rcs_enabled(bool en) noexcept override {
        std::printf("  [EFF] RCS %s\n", en ? "ON" : "OFF");
    }
    void set_autogenous_press(bool en) noexcept override {
        std::printf("  [EFF] autogenous press %s\n", en ? "ON" : "OFF");
    }
    void open_vent_valves() noexcept override   { std::printf("  [EFF] vents open\n"); }
    void close_vent_valves() noexcept override  { std::printf("  [EFF] vents closed\n"); }
};

class StubTlm final : public ITelemetryLink {
public:
    void publish_phase_change(FlightPhase from, FlightPhase to, met_ms_t t) noexcept override {
        std::printf("[T%+.2fs]  PHASE  %s -> %s\n",
                    t / 1000.0, phase_name(from), phase_name(to));
    }
    void publish_event(EventId, met_ms_t) noexcept override {}
    void publish_anomaly(std::uint16_t code, met_ms_t t) noexcept override {
        std::printf("[T%+.2fs]  !! ANOMALY 0x%04X\n", t / 1000.0, code);
    }
};

// Run one tick with optional event injection.
static void step(FlightStateMachine& fsm, VehicleTelemetry& tlm,
                 EventQueue<64>& q, EventId inject = EventId::None,
                 met_ms_t dt_ms = 100)
{
    if (inject != EventId::None) q.push(inject);
    tlm.met_ms += dt_ms;
    fsm.tick(tlm, q);
}

int main()
{
    StubEffectors eff_b, eff_s;
    StubTlm tlm_link_b, tlm_link_s;

    FlightStateMachine booster(VehicleRole::SuperHeavyBooster, eff_b, tlm_link_b);
    FlightStateMachine ship   (VehicleRole::StarshipUpper,     eff_s, tlm_link_s);

    VehicleTelemetry t_b, t_s;
    t_b.engines_total = 33;
    t_s.engines_total = 6;

    EventQueue<64> q_b, q_s;

    std::printf("\n=== BOOSTER MISSION ===\n\n");
    step(booster, t_b, q_b, EventId::GroundArmCommand);
    t_b.lox_pct_x10 = 990; t_b.lch4_pct_x10 = 990;
    step(booster, t_b, q_b, EventId::PropLoadComplete);
    step(booster, t_b, q_b, EventId::EngineStartCommand);
    t_b.engines_running = 33; t_b.accel_mg = 1300;
    step(booster, t_b, q_b, EventId::ThrustToWeightOK);
    t_b.altitude_agl_m = 200; t_b.vertical_mps = 50;
    step(booster, t_b, q_b);
    // Powered ascent
    for (int i = 0; i < 5; ++i) { t_b.altitude_m += 10000; t_b.velocity_mps += 400; step(booster, t_b, q_b); }
    step(booster, t_b, q_b, EventId::BoosterMECOReached);
    step(booster, t_b, q_b, EventId::HotStageIgnitionConfirmed);
    step(booster, t_b, q_b, EventId::StagesPhysicallyClear);
    step(booster, t_b, q_b, EventId::BoostbackBurnStart);
    step(booster, t_b, q_b, EventId::BoostbackBurnComplete);
    t_b.altitude_m = 70000;
    step(booster, t_b, q_b, EventId::EntryBurnStart);
    step(booster, t_b, q_b, EventId::EntryBurnComplete);
    t_b.velocity_mps = 200;
    step(booster, t_b, q_b);  // -> AeroDescent via velocity gate
    t_b.velocity_mps = 100;
    step(booster, t_b, q_b, EventId::LandingBurnStart);
    t_b.altitude_agl_m = 0;
    step(booster, t_b, q_b, EventId::TowerCatchAcquired);
    step(booster, t_b, q_b, EventId::BoosterSafingComplete);

    std::printf("\nFinal booster phase: %s\n", phase_name(booster.phase()));

    std::printf("\n=== SHIP MISSION ===\n\n");
    step(ship, t_s, q_s, EventId::GroundArmCommand);
    t_s.lox_pct_x10 = 990; t_s.lch4_pct_x10 = 990;
    step(ship, t_s, q_s, EventId::PropLoadComplete);
    step(ship, t_s, q_s, EventId::EngineStartCommand);
    t_s.engines_running = 6; t_s.accel_mg = 1200;
    step(ship, t_s, q_s, EventId::ThrustToWeightOK);
    t_s.altitude_agl_m = 200; t_s.vertical_mps = 50;
    step(ship, t_s, q_s);
    for (int i = 0; i < 5; ++i) { t_s.altitude_m += 15000; t_s.velocity_mps += 600; step(ship, t_s, q_s); }
    step(ship, t_s, q_s, EventId::BoosterMECOReached);
    step(ship, t_s, q_s, EventId::HotStageIgnitionConfirmed);
    step(ship, t_s, q_s, EventId::StagesPhysicallyClear);
    // Now ship-specific
    t_s.velocity_mps = 7800;
    step(ship, t_s, q_s, EventId::SECOReached);
    step(ship, t_s, q_s, EventId::OrbitInsertionConfirmed);
    // ... time on orbit ...
    step(ship, t_s, q_s, EventId::DeorbitBurnStart);
    step(ship, t_s, q_s, EventId::DeorbitBurnComplete);
    t_s.altitude_m = 120000; t_s.velocity_mps = 7600;
    step(ship, t_s, q_s, EventId::EntryInterfaceReached);
    t_s.altitude_m = 80000; t_s.dyn_press_pa = 5000;
    step(ship, t_s, q_s);  // -> Reentry
    t_s.altitude_m = 30000; t_s.velocity_mps = 400;
    step(ship, t_s, q_s, EventId::PeakHeatingPassed);
    t_s.altitude_agl_m = 500;
    step(ship, t_s, q_s, EventId::LandingFlipInitiated);
    step(ship, t_s, q_s, EventId::LandingFlipComplete);
    t_s.altitude_agl_m = 0;
    step(ship, t_s, q_s, EventId::Touchdown);

    std::printf("\nFinal ship phase: %s\n", phase_name(ship.phase()));
    return 0;
}
