// Gear changes, the clutch the box or the driver works, stalls, and when the clutch holds.
// FH2 UpdateShiftState 0x82e2ba08, UpdateShiftStateManualWithClutch 0x82e2c080 (FH1 0x82d31280, the same code),
// UpdateAutomaticShiftControls 0x82e2c658, CalcClutchVel 0x82e2b620, ClutchCalcCurMaxTorque 0x82e1e498,
// PostIntegrationStep 0x82e25c58. Not ported: the downshift throttle blip, gearbox damage from shifts without
// the clutch (longer shift times), CVT, the auto-hold brake.
const std = @import("std");

pub const neutral = 0;
pub const reverse = 10;

pub const Mode = enum {
    automatic, // the box picks the gear and works the clutch
    manual, // the driver picks the gear, the box works the clutch
    clutch_pedal, // the driver picks the gear and works the clutch
};

// the game's shift states; normal is its 2, stalled its 10
pub const Phase = enum { normal, launch, clutch_in, change, match, clutch_out, starting, stalled };

pub const State = struct {
    gear: usize = neutral,
    target: usize = neutral,
    phase: Phase = .normal,
    timer: f32 = 0,
    clutch: f32 = 0, // 0 in .. 1 out
    used_pedal: bool = false, // the driver pressed the pedal past 0.8 for this shift
    locked: bool = false,
    last_slip: f32 = 0,
};

pub const Params = struct {
    gears: [11]f32, // engine/shaft
    top: usize,
    shift_time: f32, // s, an automatic box; the manual boxes take 0.75 of it
    clutch_in: f32, // per s, an automatic box; the manual boxes are 1/0.75 faster
    clutch_out: f32,
    mode: Mode = .manual,
    up: [11]f32 = @splat(0), // rad/s: shift up past this
    down: [11]f32 = @splat(0),
    stall: f32, // rad/s: below it the engine stops (clutch pedal box only)
    idle: f32,
    start: f32, // rad/s the clutch holds the engine near on a launch
    redline: f32,
};

const manual_time_scale = 0.75; // ShiftTimeScaleManualTrans
const pedal_rate: f32 = 15; // ClutchMaxVel, per s
const box_rate: f32 = 3; // ClutchVelShiftWithoutClutch: the box's own speed when the driver leaves the pedal
const pedal_dead = 0.2; // ClutchPedalDistBeforeTorqueStarts
const pedal_exponent = 3; // ClutchTorqueCurveExponent
const stall_time = 2; // s, ClutchStallTimeout
const reverse_speed = 15 * 0.44704; // m/s, MaxForwardVelShiftReverseMPH (FH1 ini)

pub fn shiftPoints(params: *Params) void {
    for (1..params.top + 1) |gear_index| {
        params.up[gear_index] = if (params.mode == .automatic and gear_index < params.top) params.redline * 0.96 else params.redline;
        params.down[gear_index] = if (gear_index < 2) 0 else if (params.gears[gear_index - 1] <= params.gears[gear_index] or params.gears[gear_index] <= 0.001) params.redline * 0.5 else params.gears[gear_index] / params.gears[gear_index - 1] * params.up[gear_index - 1] * 0.85;
    }
}

// the share of the clutch's torque it passes at the position; the pedal box has a dead zone and a cubic curve
pub fn engagement(params: Params, state: State) f32 {
    if (params.mode != .clutch_pedal) return 1 - state.clutch;
    return std.math.pow(f32, std.math.clamp(1 - state.clutch / (1 - pedal_dead), 0, 1), pedal_exponent);
}

pub const Frame = struct {
    request: ?usize, // a gear: 0 neutral, 1.., 10 reverse
    throttle: f32,
    pedal: f32, // 0 up .. 1 down
    engine: f32, // rad/s
    shaft: f32, // the gearbox output, rad/s
    forward_speed: f32, // m/s
    slip_ok: bool, // no driven wheel spins past 1.1 normalized slip
};

// once a frame: the gear, the clutch position, the stall; gives the throttle the box allows
pub fn update(params: Params, state: *State, frame: Frame, substep: f32) f32 {
    const time = if (params.mode == .automatic) params.shift_time else params.shift_time * manual_time_scale;
    const speeds = [2]f32{ params.clutch_in, params.clutch_out };
    const in_rate, const out_rate = if (params.mode == .automatic) speeds else .{ speeds[0] / manual_time_scale, speeds[1] / manual_time_scale };

    if (params.mode == .automatic and state.phase == .normal and state.locked and state.gear >= 1 and state.gear <= params.top) {
        if (frame.engine < params.down[state.gear] and state.gear > 1) state.target = state.gear - 1;
        if (frame.engine > params.up[state.gear] and frame.slip_ok and state.gear < params.top) state.target = state.gear + 1;
    }
    if (frame.request) |requested| if (requested != state.target and (requested <= params.top or requested == reverse) and !(requested == reverse and frame.forward_speed > reverse_speed)) {
        state.target = requested;
        state.used_pedal = false;
        state.phase = .clutch_in; // from any phase, as the game's shift requests
    };
    if (params.mode == .clutch_pedal) return pedalBox(params, state, frame, time, substep);

    if (state.target != state.gear and (state.phase == .normal or state.phase == .launch)) state.phase = .clutch_in;
    // from rest the clutch slips until the wheels catch up with the launch speed
    if (state.phase == .normal and state.gear != neutral and @abs(frame.shaft * params.gears[state.gear]) < params.idle) {
        state.phase = .launch;
        state.locked = false;
    }
    switch (state.phase) {
        .normal, .starting, .stalled => {},
        .launch => {
            const low = params.idle + 0.2 * (params.start - params.idle);
            const high = params.start + 0.2 * (params.redline - params.start);
            const hold = (high - low) * std.math.clamp(frame.throttle, 0, 1) + low;
            if (@abs(frame.shaft * params.gears[state.gear]) > hold) {
                state.phase = .clutch_out;
            } else state.clutch = std.math.clamp(state.clutch + (hold - frame.engine) / params.redline * 53 * substep, 0, 1);
        },
        .clutch_in => {
            state.clutch += in_rate * substep;
            if (state.clutch >= 1) {
                state.clutch = 1;
                state.timer = 0;
                state.phase = .change;
            }
        },
        .change => {
            state.timer += substep;
            if (state.timer >= time) {
                state.gear = state.target;
                state.timer = 0;
                state.locked = false;
                state.phase = if (state.gear == neutral) .normal else .match;
            }
        },
        .match => {
            state.timer += substep;
            if (state.timer >= 0.05) state.phase = .clutch_out;
        },
        .clutch_out => {
            state.clutch -= out_rate * substep;
            if (state.clutch <= 0) {
                state.clutch = 0;
                state.phase = .normal;
            }
        },
    }
    return if (state.phase == .clutch_in or state.phase == .change) 0 else frame.throttle;
}

// the pedal moves the clutch at up to 15/s; a shift opens it at least at 3/s and, if the driver did not
// use the pedal, closes it at most at 3/s. No throttle blip, no match phase.
fn pedalBox(params: Params, state: *State, frame: Frame, time: f32, substep: f32) f32 {
    if (state.phase == .clutch_in and frame.pedal > 0.8) state.used_pedal = true;
    // the engine is at or below its stall speed: the clutch opens, the throttle is cut for 2 s
    if (frame.engine <= params.stall) {
        state.phase = .stalled;
        state.clutch = 1;
        state.locked = false;
        state.timer = 0;
    }
    const difference = frame.pedal - state.clutch;
    var rate = if (@abs(difference) < pedal_rate * substep) difference / substep else std.math.sign(difference) * pedal_rate;
    switch (state.phase) {
        .clutch_in => rate = @max(rate, box_rate),
        .clutch_out => if (!state.used_pedal) {
            rate = @max(rate, -box_rate);
        },
        .change, .starting, .stalled => rate = 0,
        else => {},
    }
    state.clutch = std.math.clamp(state.clutch + rate * substep, 0, 1);
    switch (state.phase) {
        .clutch_in => if (state.clutch >= 1) {
            if (state.target == neutral) state.gear = neutral else {
                state.timer = 0;
                state.phase = .change;
            }
        },
        .change => {
            state.timer += substep;
            if (state.timer >= time) {
                state.gear = state.target;
                state.locked = false;
                state.phase = .clutch_out;
            }
        },
        .clutch_out => if (state.clutch <= 0) {
            state.phase = .normal;
        },
        .stalled => {
            state.timer += substep;
            if (state.timer >= stall_time) state.phase = .starting;
            return 0;
        },
        // after a stall: the clutch stays out until the driver lets the pedal up from the floor with the engine
        // revving or the wheels turning
        .starting => {
            state.gear = state.target;
            const at_stall = @abs(frame.shaft * params.gears[state.gear]) <= params.stall and frame.engine <= params.idle + 0.2 * (params.start - params.idle);
            if (!at_stall and frame.pedal < 1) {
                state.used_pedal = true;
                state.phase = .clutch_out;
            }
        },
        .normal, .launch, .match => {},
    }
    return frame.throttle;
}

// after each substep: the clutch locks when it can hold the engine and the slip is small or crosses zero
pub fn lock(params: Params, state: *State, capacity: f32, engine_torque: f32, engine: f32, shaft: f32) void {
    if (state.gear == neutral) {
        state.locked = false;
        return;
    }
    const slip = engine - shaft * params.gears[state.gear];
    if (state.locked) {
        if (@abs(engine_torque) > 1.02 * capacity) state.locked = false;
    } else if (capacity >= @abs(engine_torque) and state.phase == .normal and (@abs(slip) < 31.4159 or slip * state.last_slip < 0)) {
        state.locked = true;
    }
    state.last_slip = slip;
}
