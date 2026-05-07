//! Bench simulation driver. Walks both vehicles through a nominal mission.

use starship_fsw::{
    EventId, EventQueue, Effectors, FlightPhase, FlightStateMachine, MetMs,
    TelemetryLink, VehicleRole, VehicleTelemetry,
};

struct StubEffectors;

impl Effectors for StubEffectors {
    fn command_engine_start_sequence(&mut self) {
        println!("  [EFF] engine start sequence");
    }
    fn command_engine_throttle(&mut self, _: u8, _: u8) {}
    fn command_engine_shutdown(&mut self, _: u8) {}
    fn command_all_engines_shutdown(&mut self) {
        println!("  [EFF] ALL ENGINES OFF");
    }
    fn release_holddown_clamps(&mut self) {
        println!("  [EFF] holddown clamps released");
    }
    fn release_separation_latches(&mut self) {
        println!("  [EFF] sep latches released");
    }
    fn deploy_grid_fins(&mut self) {
        println!("  [EFF] grid fins deployed");
    }
    fn stow_grid_fins(&mut self) {
        println!("  [EFF] grid fins stowed");
    }
    fn deploy_flaps(&mut self) {
        println!("  [EFF] flaps deployed");
    }
    fn set_flap_command(&mut self, _: i8, _: i8) {}
    fn arm_fts(&mut self) {
        println!("  [EFF] FTS ARMED");
    }
    fn fire_fts(&mut self) {
        println!("  [EFF] FTS FIRED");
    }
    fn set_rcs_enabled(&mut self, en: bool) {
        println!("  [EFF] RCS {}", if en { "ON" } else { "OFF" });
    }
    fn set_autogenous_press(&mut self, en: bool) {
        println!("  [EFF] autogenous press {}", if en { "ON" } else { "OFF" });
    }
    fn open_vent_valves(&mut self) {
        println!("  [EFF] vents open");
    }
    fn close_vent_valves(&mut self) {
        println!("  [EFF] vents closed");
    }
}

struct StubTelemetry;
impl TelemetryLink for StubTelemetry {
    fn publish_phase_change(&mut self, from: FlightPhase, to: FlightPhase, t: MetMs) {
        println!(
            "[T{:+.2}s]  PHASE  {} -> {}",
            t as f64 / 1000.0,
            from.name(),
            to.name()
        );
    }
    fn publish_event(&mut self, _e: EventId, _t: MetMs) {}
    fn publish_anomaly(&mut self, code: u16, t: MetMs) {
        println!("[T{:+.2}s]  !! ANOMALY 0x{:04X}", t as f64 / 1000.0, code);
    }
}

fn step<E: Effectors, T: TelemetryLink, const N: usize>(
    fsm: &mut FlightStateMachine<E, T>,
    tlm: &mut VehicleTelemetry,
    q: &mut EventQueue<N>,
    inject: EventId,
) {
    if inject != EventId::None {
        let _ = q.push(inject);
    }
    tlm.met_ms += 100;
    fsm.tick(tlm, q);
}

fn run_booster() {
    println!("\n=== BOOSTER MISSION ===\n");
    let mut eff = StubEffectors;
    let mut tlm_link = StubTelemetry;
    let mut fsm = FlightStateMachine::new(VehicleRole::SuperHeavyBooster, &mut eff, &mut tlm_link);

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

    println!("\nFinal booster phase: {}", fsm.phase().name());
}

fn run_ship() {
    println!("\n=== SHIP MISSION ===\n");
    let mut eff = StubEffectors;
    let mut tlm_link = StubTelemetry;
    let mut fsm = FlightStateMachine::new(VehicleRole::StarshipUpper, &mut eff, &mut tlm_link);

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
    tlm.velocity_mps = 7_800;
    step(&mut fsm, &mut tlm, &mut q, EventId::SecoReached);
    step(&mut fsm, &mut tlm, &mut q, EventId::OrbitInsertionConfirmed);
    step(&mut fsm, &mut tlm, &mut q, EventId::DeorbitBurnStart);
    step(&mut fsm, &mut tlm, &mut q, EventId::DeorbitBurnComplete);
    tlm.altitude_m = 120_000;
    tlm.velocity_mps = 7_600;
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

    println!("\nFinal ship phase: {}", fsm.phase().name());
}

fn main() {
    run_booster();
    run_ship();
}
