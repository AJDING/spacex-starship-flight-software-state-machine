//! Telemetry snapshot. The FSM reads this every tick and may raise events
//! based on threshold crossings. All fields use SI base units except where
//! noted; we keep ints where possible to stay deterministic on FPU-less
//! safety MCUs.

use crate::MetMs;

/// Per-tick telemetry from the sensor task.
#[derive(Copy, Clone, Debug)]
pub struct VehicleTelemetry {
    /// Mission elapsed time. T-0 = 0; pre-launch is negative.
    pub met_ms: MetMs,
    /// Altitude above mean sea level, meters.
    pub altitude_m: i32,
    /// Altitude above pad / sea, meters (used for landing).
    pub altitude_agl_m: i32,
    /// Inertial speed magnitude, m/s.
    pub velocity_mps: i32,
    /// Vertical rate (signed), m/s.
    pub vertical_mps: i32,
    /// Body-axial acceleration in milli-g (1000 = 1g).
    pub accel_mg: i32,
    /// Dynamic pressure, Pa.
    pub dyn_press_pa: i32,
    /// Body Y rate, deg/s.
    pub pitch_rate_dps: i16,
    /// Body Z rate, deg/s.
    pub yaw_rate_dps: i16,
    /// Body X rate, deg/s.
    pub roll_rate_dps: i16,

    /// Count of healthy engines currently firing.
    pub engines_running: u8,
    /// Total engines on this vehicle (33 for booster, 6 for ship).
    pub engines_total: u8,
    /// Main LOX tank fill, tenths of a percent (e.g. 985 = 98.5 %).
    pub lox_pct_x10: u16,
    /// Main LCH4 tank fill, tenths of a percent.
    pub lch4_pct_x10: u16,
    /// Header LOX tank fill (ship landing propellant), tenths of a percent.
    pub header_lox_pct_x10: u16,
    /// Header LCH4 tank fill (ship landing propellant), tenths of a percent.
    pub header_lch4_pct_x10: u16,

    /// GSE umbilicals connected.
    pub umbilicals_connected: bool,
    /// Holddown clamps engaged.
    pub holddown_engaged: bool,
    /// FTS armed.
    pub fts_armed: bool,
    /// GNC has a valid navigation solution.
    pub gnc_solution_valid: bool,
    /// Stage separation latches engaged.
    pub sep_latches_engaged: bool,
    /// Grid fins stowed (booster).
    pub grid_fins_stowed: bool,
    /// Body flaps stowed (ship).
    pub flaps_stowed: bool,
}

impl VehicleTelemetry {
    /// Conservative pre-launch defaults. The sensor task overwrites every
    /// field each tick; this constant is for FSM construction and tests.
    pub const fn pre_launch_default() -> Self {
        Self {
            met_ms: -60_000,
            altitude_m: 0,
            altitude_agl_m: 0,
            velocity_mps: 0,
            vertical_mps: 0,
            accel_mg: 0,
            dyn_press_pa: 0,
            pitch_rate_dps: 0,
            yaw_rate_dps: 0,
            roll_rate_dps: 0,
            engines_running: 0,
            engines_total: 33,
            lox_pct_x10: 0,
            lch4_pct_x10: 0,
            header_lox_pct_x10: 0,
            header_lch4_pct_x10: 0,
            umbilicals_connected: true,
            holddown_engaged: true,
            fts_armed: false,
            gnc_solution_valid: true,
            sep_latches_engaged: true,
            grid_fins_stowed: true,
            flaps_stowed: true,
        }
    }
}
