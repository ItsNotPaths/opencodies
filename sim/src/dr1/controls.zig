// the driver's side of Car::updateAll: pedals, launch control, auto handbrake, steering, the auto clutch, rev
// matching and the gearbox
const std = @import("std");
const body = @import("body.zig");
const math = @import("math.zig");
const aero = @import("aero.zig");
const engine_model = @import("engine.zig");
const drivetrain = @import("drivetrain.zig");
const car = @import("car.zig");
const State = car.State;

// CAR_CONTROLS: m_controls[14] at car+0x6648, a union of bool, float and int
pub const Control = enum(u4) {
    ignition, // bool [likely]
    throttle,
    brake,
    gear_up, // bool
    gear_down, // bool
    gear, // int: a gear asked for, 9 neutral
    steering,
    adjusted_steering,
    manual_clutch,
    automatic_clutch,
    handbrake,
    horn, // bool
    boost,
    final_clutch,
};

pub fn get(state: *const State, control: Control) f32 {
    return @bitCast(state.controls[@backingInt(control)]);
}

pub fn set(state: *State, control: Control, value: f32) void {
    state.controls[@backingInt(control)] = @bitCast(value);
}

// a bool reads and writes the low byte only, also of a float control
pub fn flag(state: *const State, control: Control) bool {
    return state.controls[@backingInt(control)] & 0xff != 0;
}

pub fn setFlag(state: *State, control: Control, value: bool) void {
    const index = @backingInt(control);
    state.controls[index] = (state.controls[index] & ~@as(u32, 0xff)) | @intFromBool(value);
}

fn requested(state: *const State) i32 {
    return @bitCast(state.controls[@backingInt(Control.gear)]);
}

fn unit(value: f32) f32 {
    return if (value > 1) 1 else math.maxss(value, 0);
}

fn limitedRate(state: *const State) f32 {
    return math.minss(state.engine.rate, state.engine.revolution_limit * 1.1);
}

// 0xf193a0 Car::updateControls
pub fn update(state: *State, dt: f32) void {
    const transmission = &state.transmission;
    const old_gear = transmission.gear;
    const swap = old_gear == 10 and transmission.automatic_reverse;
    var throttle = if (swap) get(state, .brake) else get(state, .throttle);
    const brake = if (swap) get(state, .throttle) else get(state, .brake);
    state.brake = brake;
    state.engine.throttle = throttle;
    state.engine.drift_friction[0] = 1;
    state.horn = @truncate(state.controls[@backingInt(Control.horn)]);
    if (state.launch.enabled and state.launch.active) {
        if (!state.launch.available and flag(state, .handbrake) or brake > 0 or 0.1 > throttle) {
            state.launch.active = false;
        } else if (!flag(state, .handbrake)) {
            throttle = 1;
            state.engine.throttle = 1;
        }
    }
    state.automatic_handbrake = false;
    if (!state.automatic_handbrake_enabled) {
        set(state, .handbrake, 0);
    } else if (0.01 > get(state, .handbrake) and 0.5 > state.speed) {
        const idle = throttle == 0 and brake == 0 or !transmission.automatic_clutch and get(state, .final_clutch) == 1 or old_gear == 0;
        if (idle and state.system.wheels_on_ground == state.wheel_count) {
            set(state, .handbrake, 1);
            state.automatic_handbrake = true;
        }
    }
    steeringSystem(state, dt);
    autoClutch(state, dt);
    revMatching(state);

    var start = flag(state, .ignition);
    if (!start and state.engine.idle > state.engine.rate and state.fuel_level > 0 and state.engine.throttle > 0.5) {
        start = true;
        if (!(get(state, .final_clutch) > 0.95)) start = gearRatio(state.*) == 0;
    }
    state.engine.starter.on = start;
    gearbox(state, dt);
    if (state.damage.gearbox_state != 8) {
        setFlag(state, .ignition, false);
        state.engine.starter.on = false;
        if (transmission.gear != 1) transmission.swing = 0;
        transmission.gear = 1;
        state.engine.throttle = 0;
    }
    launchControl(state, dt);
}

// the ratio the wheels see now: blended through a seamless shift
fn gearRatio(state: State) f32 {
    const transmission = state.transmission;
    const time = if (transmission.automatic_gearbox) transmission.shift_time[0] else transmission.shift_time[1];
    const to_ratio = transmission.ratios[@intCast(transmission.gear)];
    if (!transmission.seamless or !(time > 0)) return to_ratio;
    const from_ratio = transmission.ratios[@intCast(transmission.previous)];
    return (to_ratio - from_ratio) * unit(transmission.since_change / time) + from_ratio;
}

// armed after half a second on the handbrake in first, active while the revs stay in the window around the
// optimum
fn launchControl(state: *State, dt: f32) void {
    const launch = &state.launch;
    const optimum = state.optimum_launch_revolutions;
    if (!launch.enabled or !(optimum > 0)) {
        launch.available = false;
        launch.active = false;
        return;
    }
    const first = state.transmission.gear == 1;
    launch.standing = if (first and 0.1 > state.speed and flag(state, .handbrake)) dt + launch.standing else 0;
    const window_low = math.maxss(optimum - 500, state.engine.idle);
    const window_high = math.minss(500 + optimum, state.engine.revolution_limit * 60 / 6.2831855);
    if (!(launch.standing > 0.5)) {
        launch.available = false;
        if (!launch.active) return;
    } else {
        launch.available = true;
        const rpm = 60 * limitedRate(state) / 6.2831855;
        if (!(rpm >= window_low) or !(window_high >= rpm)) {
            if (launch.sweet_spot > 0) launch.sweet_spot = launch.sweet_spot - dt;
        } else {
            launch.sweet_spot = dt + launch.sweet_spot;
        }
        if (launch.sweet_spot >= 0.2) {
            launch.active = true;
            launch.sweet_spot = 0.2;
        } else {
            if (!launch.active) return;
            if (0.1 > launch.sweet_spot) {
                launch.active = false;
                launch.sweet_spot = 0;
                return;
            }
        }
    }
    if (!first) launch.active = false;
}

// the recorded steering a benchmark replays (VehicleControllerRecorder, the control hook; outside the car)
pub const Recorder = extern struct { playing: bool, adjusted_steering: f32 };

// .data 0x32ec5a0 = 3, a tweak, picks the pad's rate limit; the other modes (and computeDesiredSteeringAngle
// 0xef8240, which only they read) are not ported
const crossing_rate: f32 = 5; // .data 0x32ec59c

// 0xef83f0 Car::updateSteeringSystem: the input to a wheel angle, with the damage wobble, and on a pad the lock by
// speed, the response curve and a rate limit; then Ackermann, toe and the rendered wheel headings
pub fn steeringSystem(state: *State, dt: f32) void {
    var input = get(state, .steering);
    const wobble = state.damage.steer_wobble;
    if (wobble > 0) {
        const speed_fraction = state.speed / 5;
        const by_speed = if (speed_fraction > 1) 1 else math.maxss(speed_fraction, 0);
        const strength = (1 - wobble) * 0.5 + wobble;
        var oscillation = math.sin(state.internal_clock * 5.3) * math.sin(state.internal_clock * 8);
        if (0.5 > wobble) oscillation = -@abs(oscillation);
        input = input + by_speed * (oscillation * strength) * 0.14;
    }
    const clamped = if (input > 1) 1 else math.maxss(input, -1);
    const count = state.wheel_count;
    var kept: [4][2]f32 = undefined; // the headings a disconnected wheel keeps
    for (state.wheels[0..count], kept[0..count]) |wheel, *kept_direction| kept_direction.* = wheel.direction;
    const angle = if (state.pad_assists) rateLimit(state, padTarget(state, clamped), dt) else clamped * state.steering_lock;

    set(state, .adjusted_steering, angle);
    if (state.recorder.playing) set(state, .adjusted_steering, state.recorder.adjusted_steering);
    const adjusted = get(state, .adjusted_steering);
    applySteering(state, adjusted);
    applyToeIn(state);
    state.steering = adjusted;
    state.wheel_turn = adjusted / state.steering_lock;
    if (count == 0) return;

    for (state.wheels[0..count]) |*wheel| wheel.last_direction = wheel.direction[1];
    var rate = dt * 5;
    if (state.pad_assists) rate = rate * state.visual_turn_rate;
    for (state.wheels[0..count], kept[0..count], state.damage.disconnect_steering[0..count]) |*wheel, kept_direction, disconnected| {
        const target = if (disconnected) kept_direction[1] else wheel.direction[1];
        const render_current = wheel.render_direction[1];
        const next = if (target > rate + render_current) rate + render_current else math.maxss(target, render_current - rate);
        wheel.previous_render_direction = wheel.render_direction;
        if (render_current != next) wheel.render_direction = .{ if (next == 0) 1 else @sqrt(1 - next * next), next };
        const damage_angle = wheel.visual_damage_angle + wheel.visual_damage_angle;
        if (@abs(damage_angle) > 1e-7) wheel.direction = rotate(wheel.direction, math.sin(damage_angle), math.cos(damage_angle));
    }
    for (state.wheels[0..count], kept[0..count], state.damage.disconnect_steering[0..count]) |*wheel, kept_direction, disconnected| {
        if (disconnected) wheel.direction = kept_direction;
    }
}

// a heading {z, x} turned by sin, cos
fn rotate(direction: [2]f32, sine: f32, cosine: f32) [2]f32 {
    return .{ direction[0] * cosine - direction[1] * sine, sine * direction[0] + cosine * direction[1] };
}

// the pad's lock: by speed (graph or v0 / v), never under the minimum, opened by the drift angle with counter steer;
// the input through the response curve
fn padTarget(state: *State, input: f32) f32 {
    const lock = state.steering_lock;
    const drift: f32 = if (state.setup.counter_steer) state.drift_angle else 0;
    var lock_now = lock;
    if (state.setup.lock_by_graph) {
        const speed_ratio = state.speed / state.setup.pad_lock_scale;
        const whole = math.truncate(speed_ratio);
        const entry: usize, const fraction: f32 = if (whole < 0) .{ 0, 0 } else if (whole <= 23) .{ @intCast(whole), speed_ratio - @as(f32, @floatFromInt(whole)) } else .{ 23, 1 };
        const lower = state.setup.pad_lock[entry];
        lock_now = (state.setup.pad_lock[entry + 1] - lower) * fraction + lower;
    } else if (state.speed > 0 and state.speed > state.lowest_speed_maximum_lock) {
        lock_now = state.lowest_speed_maximum_lock / state.speed * lock;
    }
    lock_now = math.maxss(lock_now, state.pad_minimum_lock);
    const negative = math.minss(math.maxss(-drift, lock_now), lock);
    const positive = math.minss(math.maxss(drift, lock_now), lock);
    state.lock = .{ -negative, positive };
    const sign: f32 = if (input > 0) 1 else if (input < 0) -1 else 0;
    const linearity = state.steering_linearity;
    const exponent = if (linearity >= 0) linearity + 1 else 1 / (1 - linearity);
    const curved = math.pow(input * sign, exponent) * sign;
    const scaled = (if (0 < curved) positive else negative) * curved;
    return if (scaled > lock) lock else math.maxss(scaled, -lock);
}

// the pad's rate limit (mode 3): faster back through the centre than away from it, and with the gap to the target
fn rateLimit(state: *const State, target: f32, dt: f32) f32 {
    const lock_low, const lock_high = state.lock;
    const range = lock_high - lock_low;
    const rate = dt * (range * 0.5 / state.steering_lock * state.steering_sensitivity);
    const current = state.steering;
    const away = 0.5 * @abs(target - current);
    const back = 0.5 * (@abs(target) + @abs(current) * crossing_rate);
    var gap: f32 = 0;
    if (0 > current and current > target) {
        gap = away;
    } else if (current >= 0 and current > target) {
        gap = back;
    } else if (current > 0 and target > current) {
        gap = away;
    } else if (current <= 0 and target > current) {
        gap = back;
    }
    const fraction = unitPositive((gap / range - 0.05) / 0.45);
    const step = (fraction * (state.setup.steering.return_centre - 1) + 1) * state.setup.steering.high_rate * rate;
    var next: f32 = undefined;
    if (target > current) {
        next = current + step;
        if (next > target) next = target;
    } else {
        next = current - step;
        if (target > next) next = target;
    }
    return if (next > lock_high) lock_high else math.maxss(next, lock_low);
}

fn unitPositive(value: f32) f32 {
    return if (value > 1) 1 else if (0 < value) value else 0;
}

// 0xee84b0 Car::applySteering: Ackermann on the two steered wheels, the rear ones straight
fn applySteering(state: *State, angle: f32) void {
    const ackerman = state.ackerman;
    const tangent = math.tan(@abs(angle));
    const tangent_length = tangent * ackerman.wheelbase;
    const half_track = 0.5 * ackerman.track * tangent;
    const outer_base = ackerman.wheelbase - half_track;
    const inner_base = ackerman.wheelbase + half_track;
    const tangent_length_squared = tangent_length * tangent_length;
    const inverse_outer = 1 / @sqrt(outer_base * outer_base + tangent_length_squared);
    const inverse_inner = 1 / @sqrt(tangent_length_squared + inner_base * inner_base);
    const outer: [2]f32 = .{ outer_base * inverse_outer, tangent_length * inverse_outer }; // {z, x}
    const inner: [2]f32 = .{ inverse_inner * inner_base, tangent_length * inverse_inner };
    if (0 > angle) {
        state.wheels[ackerman.wheels[0]].direction = .{ outer[0], -outer[1] };
        state.wheels[ackerman.wheels[1]].direction = .{ inner[0], -inner[1] };
    } else {
        state.wheels[ackerman.wheels[0]].direction = inner;
        state.wheels[ackerman.wheels[1]].direction = outer;
    }
    state.wheels[0].direction = .{ 1, 0 };
    state.wheels[1].direction = .{ 1, 0 };
}

// 0xee86b0 Car::applyToeIn: static and travel toe, mirrored on the left, and the damage misalignment
fn applyToeIn(state: *State) void {
    for (state.wheels[0..state.wheel_count], 0..) |*wheel, wheel_index| {
        const toe_graph = if (wheel_index < 2) state.setup.toe[1] else state.setup.toe[0];
        var toe = toe_graph.at(wheel.height) + wheel.toe_in;
        if (0 > wheel.rest_position[0]) toe = 0 - toe;
        toe = toe + state.damage.misalign[wheel_index];
        if (toe != 0) wheel.direction = rotateToe(wheel.direction, math.sin(toe), math.cos(toe));
    }
}

fn rotateToe(direction: [2]f32, sine: f32, cosine: f32) [2]f32 {
    return .{ direction[1] * sine + direction[0] * cosine, cosine * direction[1] - sine * direction[0] };
}

// 0xee8930 Car::updateAutoClutch: engaged by the revs between a slip and a lock rate (by gear and throttle), with
// an anti stall; full while shifting
pub fn autoClutch(state: *State, dt: f32) void {
    const transmission = state.transmission;
    if (!transmission.automatic_clutch) {
        set(state, .automatic_clutch, 0);
        set(state, .final_clutch, if (transmission.dual_clutch) math.maxss(0, get(state, .manual_clutch)) else get(state, .manual_clutch));
        return;
    }
    const sequential = !transmission.automatic_gearbox;
    const rates = state.setup.clutch[@intFromBool(sequential)];
    if (get(state, .handbrake) > 0 and 0.1 > state.speed) {
        set(state, .automatic_clutch, 1);
    } else {
        const engine = state.engine;
        const idle = engine.idle;
        const crawl = transmission.ratios[1] * idle * state.wheels[0].tyre_radius;
        const rolled = unitPositive((@abs(drivetrain.centreAngvel(&state.drivetrain) * state.wheels[0].radius) - crawl) / (0.25 * crawl - crawl));
        const slip, const lock, const stall = window(state.*, rolled, idle, engine.revolution_limit);
        const engaged = get(state, .automatic_clutch);
        const lift = rates.lift * dt;
        const predicted = ((1 - engaged) / lift + 1) * (engine.rate - engine.previous_rate) + engine.previous_rate;
        state.anti_stall = if (predicted < stall) 1 else 0;
        var target = (lock - engine.rate) / (lock - slip);
        if (transmission.gear == 10) target = math.maxss(target, math.minss(((lock + 183.25957) - engine.rate) / ((lock + 183.25957) - (slip + 157.07964)), engaged));
        target = unitPositive(math.maxss(target, state.anti_stall));
        set(state, .automatic_clutch, if (target > engaged) math.minss(target, engaged + dt * rates.lift) else math.maxss(target, engaged - dt * rates.lift));
    }
    if (!transmission.seamless) {
        const damage_factor = 0.5 * state.damage.gearbox + 1;
        if (damage_factor * rates.gear_time > transmission.since_change) set(state, .automatic_clutch, 1);
        const cut_time = rates.off_throttle_up;
        if (cut_time > state.since_gear_up) {
            state.engine.throttle = 0;
        } else if (cut_time + 0.15 > state.since_gear_up) {
            const phase = (state.since_gear_up - cut_time) / 0.15;
            const back: f32 = if (phase > 1) 0 else if (phase > 0) phase - 1 else -1;
            state.engine.throttle = math.minss(state.engine.throttle, 1 + back * math.maxss(0, get(state, .automatic_clutch) - get(state, .manual_clutch)));
        }
    }
    set(state, .final_clutch, if (transmission.dual_clutch) math.maxss(get(state, .automatic_clutch), get(state, .manual_clutch)) else get(state, .automatic_clutch));
}

// the clutch window by gear: rates where it slips and locks, and the predicted rate under which it opens to save the
// engine; rolled: how far the car rolls toward the first gear's idle speed
fn window(state: State, rolled: f32, idle: f32, rev_limit: f32) [3]f32 {
    const points = state.setup.clutch_points;
    const throttle = state.engine.throttle;
    switch (state.transmission.gear) {
        1 => {
            const blend = unitPositive((throttle - 0.3) / 0.7);
            const full = points[0] * idle;
            const none = points[1] * idle;
            const slip = (((((rev_limit - idle) * 0.5 + idle) - full) * rolled + full) - 1.25 * idle) * blend + 1.25 * idle;
            const lock = ((rolled * (rev_limit - none) + none) - 1.5 * idle) * blend + 1.5 * idle;
            return .{ slip, lock, full };
        },
        10 => {
            const blend = unitPositive((throttle - 0.3) / 0.7);
            const slip = (points[2] * idle - 1.25 * idle) * blend + 1.25 * idle;
            const lock = blend * (idle * points[3] - 1.5 * idle) + 1.5 * idle;
            return .{ slip, lock, 1.25 * idle };
        },
        else => return .{ 1.05 * idle, 1.25 * idle, 1.05 * idle },
    }
}

const rev_match_blip: f32 = 250; // .data 0x32ec598, rpm, a tweak
const rev_match_span: f32 = 500; // .data 0x32ec594

// 0xee8f50 Car::updateRevMatching: after the upshift's throttle cut the throttle is opened toward the gearbox input
// speed, as far as the clutches allow
pub fn revMatching(state: *State) void {
    const transmission = state.transmission;
    const cut_time = if (transmission.automatic_gearbox) state.setup.clutch[0].off_throttle_up else state.setup.clutch[1].off_throttle_up;
    if (cut_time > state.since_gear_up or !transmission.automatic_clutch) return;
    const low, const top = if (0 > rev_match_blip) .{ @as(f32, 0), @as(f32, 1) } else .{ (rev_match_blip + rev_match_blip) * std.math.pi / 60, rev_match_blip + 1 };
    const span = std.math.pi * (math.maxss(top, rev_match_span) + math.maxss(top, rev_match_span)) / 60 - low;
    const match = unit(((state.drivetrain.gearbox.angular_velocity_at_input - state.side.engine_rate) - low) / span);
    const auto_level = unit(get(state, .automatic_clutch));
    const manual_release = unit(1 - get(state, .manual_clutch));
    if (1e-6 > state.anti_stall) state.engine.throttle = math.maxss(math.minss(math.minss(match, auto_level), manual_release), state.engine.throttle);
}

// 0xf18e10 Car::updateGearbox: the auto box's choice, the shift requests (up, down, a gear) held off while a shift
// or its throttle cut runs; then updateGearChange
pub fn gearbox(state: *State, dt: f32) void {
    const transmission = &state.transmission;
    const old = transmission.gear;
    const auto = transmission.automatic_gearbox;
    if (state.damage.gearbox_state != 8) {
        setFlag(state, .ignition, false);
        set(state, .manual_clutch, 0);
        set(state, .automatic_clutch, 0);
        set(state, .brake, 1);
        set(state, .throttle, 0);
        set(state, .final_clutch, 0);
        if (old != 1) transmission.swing = 0;
        transmission.gear = 1;
    }
    if (transmission.manual_upshift) {
        setFlag(state, .gear_down, false);
        setRequested(state, 0);
        autoGearbox(state, dt, false);
    } else if (transmission.manual_override) {
        setRequested(state, 0);
        autoGearbox(state, dt, false);
    } else if (auto) {
        setFlag(state, .gear_down, false);
        setFlag(state, .gear_up, false);
        setRequested(state, 0);
        autoGearbox(state, dt, false);
    } else {
        autoGearbox(state, dt, true);
    }
    const rates = state.setup.clutch[@intFromBool(!auto)];
    const busy = (0.5 * state.damage.gearbox + 1) * rates.gear_time > transmission.since_change or rates.off_throttle_up > state.since_gear_up or 0.2 >= transmission.since_change;
    const worn = state.damage.gear_drop > 0.8;
    const top = transmission.top_gear;
    var chosen = if (worn and old == top - 1) top else old;
    if (busy or rates.on_throttle_down > state.since_gear_down) {
        setFlag(state, .gear_down, false);
        setFlag(state, .gear_up, false);
    } else {
        if (flag(state, .gear_down)) {
            setFlag(state, .gear_down, false);
            if (old == 0) {
                chosen = 10;
            } else if (old != 10) {
                chosen = old - 1;
                if (auto and 0.8 * state.engine.idle > limitedRate(state) and chosen > 1) chosen = 1;
                if (chosen != 0) state.since_gear_down = 0;
            }
            if (worn and chosen == top - 1) chosen = top - 2;
        }
        if (flag(state, .gear_up)) {
            setFlag(state, .gear_up, false);
            if (old == 10) {
                chosen = 0;
            } else if (transmission.ratios[@intCast(old + 1)] > 0) {
                chosen = old + 1;
                if (old != 0) state.since_gear_up = 0;
            }
            if (worn and chosen == top - 1) chosen = top;
        }
    }
    var target = chosen;
    if (state.gear_request != 11) {
        target = state.gear_request;
        state.gear_request = 11;
    }
    const request = requested(state);
    if (request > 0) {
        const ratio = transmission.ratios[@intCast(request)];
        if (ratio == 0 or request > top and request != 10) {
            if (request == 9) return toNeutral(state, old);
            setRequested(state, 0);
            if (target != old) shift(state, target) else if (target == 0) transmission.jammed = false;
            return;
        }
        if (request == old) {
            setRequested(state, 0);
            if (request == 9) shift(state, 0);
            return;
        }
        const input_speed = @abs(ratio * limitedRate(state) * state.wheels[0].radius);
        if (input_speed > @abs(drivetrain.centreAngvel(&state.drivetrain) * state.wheels[0].radius)) state.since_gear_up = 0 else state.since_gear_down = 0;
        if (request == 9) return toNeutral(state, old);
        setRequested(state, 0);
        return shift(state, request);
    }
    setRequested(state, 0);
    if (request < 0) {
        if (old != 10) shift(state, 10);
        return;
    }
    if (target != old) shift(state, target) else if (target == 0) transmission.jammed = false;
}

fn setRequested(state: *State, gear: i32) void {
    state.controls[@backingInt(Control.gear)] = @bitCast(gear);
}

fn toNeutral(state: *State, old: i32) void {
    setRequested(state, 0);
    if (old != 0) shift(state, 0) else state.transmission.jammed = false;
}

fn shift(state: *State, gear: i32) void {
    const transmission = &state.transmission;
    transmission.damaged_drop = transmission.automatic_gearbox and !transmission.automatic_reverse;
    transmission.since_change = 0;
    transmission.swing = 0;
    gearChange(state, gear);
    if (gear == 0) transmission.jammed = false;
}

// 0xef7fa0 Car::updateGearChange: into the gear unless a manual clutch grinds it (the gears jam until the clutch
// goes down); a worn gearbox may crunch an upshift
pub fn gearChange(state: *State, gear: i32) void {
    const transmission = &state.transmission;
    const old = transmission.gear;
    const was_jammed = transmission.jammed;
    const ratio = transmission.ratios[@intCast(gear)];
    const inverse: f32 = if (ratio == 0) 0 else 1 / ratio;
    const centre_spin = drivetrain.centreAngvel(&state.drivetrain);
    var apply = true;
    var crunch = false;
    if (gear == 0) {
        transmission.jammed = false;
    } else if (!transmission.automatic_clutch) {
        var mismatch = (@abs(state.engine.rate - centre_spin * inverse) - 10.471975) / 2.6179943;
        const clutch = get(state, .final_clutch);
        const grind = if (mismatch > 0.98) 0.98 > clutch else grind: {
            mismatch = if (0 < mismatch) mismatch else 0;
            break :grind mismatch > clutch;
        };
        if (grind and !transmission.seamless) transmission.jammed = true;
        if (grind and !transmission.seamless or transmission.jammed) {
            apply = false;
            crunch = !was_jammed;
        }
    }
    if (apply) {
        transmission.since_change = 0;
        transmission.gear = gear;
        transmission.swing = 0;
        transmission.previous = old;
        const time = if (transmission.automatic_gearbox) transmission.shift_time[0] else transmission.shift_time[1];
        transmission.seamless = time > 0 and old != 10 and old != 0 and gear != 10 and gear != 0;
    }
    const drop = state.damage.gear_drop;
    if (drop > 0.5 and gear != 1 and old != 10 and @intFromBool(gear > old) > @intFromBool(crunch)) {
        const random_byte: f32 = @floatFromInt(engine_model.random(&state.engine.random) & 0xff);
        crunch = ((drop - 0.5) + (drop - 0.5)) * 256 > random_byte;
    }
    if (crunch) {
        state.gear_crunch = 1;
    } else if (!transmission.seamless) {
        state.gear_clunk = 1;
    }
}

// 0xf179d0 Car::updateAutoGearbox: the torque at the wheels in each gear (engine, turbo, friction) weighted by when
// a shift into it makes sense; the best gear after a swing timer. advise: only update the advised gear
pub fn autoGearbox(state: *State, dt: f32, advise: bool) void {
    const transmission = &state.transmission;
    const engine = &state.engine;
    const gear = transmission.gear;
    var driving = gear != 0 and gear != 10;
    if (driving) {
        const throttle = engine.throttle;
        const lifted = state.automatic_gear.throttle > throttle;
        state.automatic_gear.timer = if (lifted) 0 else state.automatic_gear.timer + dt;
        state.automatic_gear.throttle = throttle;
        const target = if (transmission.ratios[@intCast(gear)] > 0) bestGear(state, lifted) else gear;
        const up_rate = rateFrom(throttle);
        const down_rate = rateFrom(state.brake);
        var swing = transmission.swing;
        var settle = false;
        var up = false;
        var down = false;
        var hold = false; // past the "gear changed" fallthrough
        if (target > gear and get(state, .final_clutch) == 0) {
            swing = swing + dt * up_rate;
            if (0 > swing) {
                swing = 0;
                settle = true;
            } else hold = true;
        } else if (target < gear) {
            const next_swing = swing - down_rate * dt;
            if (next_swing > 0) {
                swing = 0;
                settle = true;
            } else swing = next_swing;
        } else if (swing > 0) {
            swing = swing - dt;
            if (0 > swing) {
                swing = 0;
                settle = true;
            }
        } else {
            const next_swing = dt + swing;
            if (next_swing > 0) {
                swing = 0;
                settle = true;
            } else swing = next_swing;
        }
        if (!settle) {
            if (!hold) driving = false;
            if (swing > 2) {
                swing = 2;
                up = driving;
            } else if (swing > -2) {
                if (swing > 1 and driving) {
                    up = true;
                } else down = target < gear and -1 > swing;
            } else {
                swing = -2;
                down = target < gear;
            }
        }
        state.best_gear = if (up or down) target else gear;
        if (!advise) {
            if (up) setFlag(state, .gear_up, true);
            if (down) setFlag(state, .gear_down, true);
        }
        transmission.swing = swing;
    }
    if (advise) return;
    if (transmission.automatic_reverse) autoReverse(state);
    transmission.jammed = false;
}

fn rateFrom(pedal: f32) f32 {
    const divisor = pedal * -0.3 + 0.5;
    return if (divisor > 1e-6) 1 / divisor else 0;
}

// the gear the auto box would pick: each gear's torque at the wheels for the throttle and for full power, times
// the lowest of the factors that make a shift there sensible
fn bestGear(state: *State, lifted: bool) i32 {
    const transmission = state.transmission;
    const engine = state.engine;
    const gear = transmission.gear;
    const rev_limit = engine.revolution_limit;
    const idle = engine.idle;
    const throttle = engine.throttle;
    const now = limitedRate(state) * transmission.ratios[@intCast(gear)];
    const rates = state.setup.clutch[@intFromBool(!transmission.automatic_gearbox)];
    const clutch = get(state, .final_clutch);
    const pedal = throttle - state.brake;
    const slope = body.dot4(.{ 0, 0, -9.81, 0 }, -@as(body.V4, state.body.rows[1])); // gravity along forward
    const projected = slope * rates.off_throttle_up / state.wheels[0].radius + now;
    const pedal_blend = (pedal + 1) * 0.5;

    var load_sum: f32 = 0;
    var slip_sum: f32 = 0;
    var counted: i32 = 0;
    var driven: i32 = 0;
    for (state.wheels, state.damage.detached) |wheel, detached| {
        if (detached) continue;
        if (wheel.drive_proportion > 0) {
            const longitudinal = wheel.tyre.set.longitudinal;
            const load = wheel.load_multiple;
            const peak = if (wheel.tyre.has_record) (if (load > 4) 4 else if (1 < load) load else 1) * (longitudinal.peak_x4 - longitudinal.peak_x1) + longitudinal.peak_x1 else 0.1;
            slip_sum = slip_sum - wheel.tyre.slip.ratio / peak;
            driven += 1;
        }
        load_sum = load_sum + wheel.load_multiple;
        counted += 1;
    }
    const average_slip = slip_sum / @as(f32, @floatFromInt(driven));
    const density = aero.airDensity(state.altitude, state.sea_level_raw);
    const by_load = unit(load_sum / @as(f32, @floatFromInt(counted)) / 0.1);

    var throttle_torque: [11]f32 = @splat(0);
    var full_torque: [11]f32 = @splat(0);
    var gear_rate: [11]f32 = @splat(0);
    var weight: [11]f32 = @splat(0);
    for (1..11) |gear_index| {
        const candidate: i32 = @intCast(gear_index);
        const ratio = transmission.ratios[gear_index];
        if (!(ratio > 0)) continue;
        const raw_rate = (if (candidate == gear) now else projected) / ratio;
        const rate = if (0.001 < raw_rate) raw_rate else 0.001;
        gear_rate[gear_index] = rate;
        if (candidate != gear and (!(rate > idle) or !((math.maxss(state.brake, throttle) * 0.34999996 + 0.6) * rev_limit > rate))) continue;

        const pressure = if (engine.turbo.enabled) engine_model.estimatePressure(engine.turbo, rate, density, engine.restrictor) else pressure: {
            const flow = engine.turbo.capacity * rate * density;
            break :pressure unit(engine.restrictor / (if (1e-6 < flow) flow else 1e-6)) * density;
        };
        const drive = engine_model.powerAt(engine, rate) * engine.power_scale * engine.difficulty * pressure;
        const friction = engine_model.frictionAt(engine, rate, clutch);
        const friction_total = (engine.friction + engine.friction_drive) * engine.drivetrain_friction_scale * 3000 * engine.drift_friction[0] * engine.drift_friction[1];
        var friction_factor = @abs(rate) / 30;
        if (rate > 0) friction_factor = -math.minss(friction_factor, math.maxss(0, (@abs(rate - idle) - 1) / 30));
        const drag = engine.inertia / 0.2 * friction_total * friction_factor;
        const back = state.side.transmission_torque * ratio;
        const full = (drive + drag) / rate - back;
        const part = (((1 - throttle) * friction + throttle * drive) + (1 - clutch) * drag) / rate - back;
        const sign: f32 = if (pedal > 0) 1 else if (pedal < 0) -1 else 0;

        var slip_factor: f32 = 1;
        var down_factor: f32 = 1;
        var cross_factor: f32 = 1;
        var rate_factor: f32 = 1;
        var idle_factor: f32 = 1;
        var lift_factor: f32 = 1;
        var clutch_factor: f32 = 1;
        var load_factor: f32 = 1;
        if (candidate <= gear) {
            const cross = math.minss(0.96 * rev_limit, transmission.crossover[gear_index]);
            if (cross > idle) {
                const low = math.maxss(0.94 * rev_limit, cross);
                const mid = (cross - low) * pedal_blend + low;
                const top = 0.5 * (math.maxss(rev_limit, mid + 1) + mid);
                cross_factor = unit((top - rate) / (top - mid));
            }
        }
        if (!(candidate == 1 and gear > 0)) {
            if (candidate != 1) {
                const crossover_mid = (transmission.ratios[gear_index - 1] * transmission.crossover[gear_index - 1] / ratio + idle) * 0.5;
                const crossover_low = math.minss(idle, crossover_mid - 1);
                down_factor = unit((rate - crossover_low) / (crossover_mid - crossover_low));
            }
            const by_idle = unit((rate - 1.05 * idle) / (1.25 * idle - 1.05 * idle));
            if (candidate <= gear) {
                idle_factor = by_idle;
            } else {
                const current = gear_rate[@intCast(gear)];
                rate_factor = unit(((current - idle) / (rev_limit - idle) - 0.3) / 0.2);
                if (candidate != 1) idle_factor = by_idle;
                lift_factor = if (lifted) 0 else math.maxss(unit((state.automatic_gear.timer - 1) + (state.automatic_gear.timer - 1)), unit((current / rev_limit - 0.92) / 0.050000012)) * unit(throttle + throttle);
                slip_factor = unit(-(average_slip - 2));
                clutch_factor = if (clutch == 0) 1 else 0;
                load_factor = by_load;
            }
        }
        var factor = math.minss(slip_factor, down_factor);
        for ([_]f32{ cross_factor, rate_factor, idle_factor, lift_factor, clutch_factor, load_factor }) |entry| factor = math.minss(factor, entry);
        weight[gear_index] = factor;
        throttle_torque[gear_index] = sign * part * factor;
        full_torque[gear_index] = full * factor;
    }
    throttle_torque[1] = throttle_torque[1] * 0.9;
    full_torque[1] = 0.9 * full_torque[1];
    if (0.8 * idle > limitedRate(state)) {
        throttle_torque[1] = 1;
        full_torque[1] = 1;
        weight[1] = 1;
    }
    var best_throttle: usize = @intCast(gear);
    var best_full: usize = @intCast(gear);
    var last: i32 = 0;
    for (0..11) |index| {
        if (throttle_torque[index] > 0 and throttle_torque[index] > throttle_torque[best_throttle]) best_throttle = index;
        if (full_torque[index] > 0 and full_torque[index] > full_torque[best_full]) best_full = index;
        if (weight[index] != 0) last = @intCast(index);
    }
    if (last == 0) return gear;
    const pick_throttle: i32 = if (best_throttle > last) last else if (best_throttle > 0) @intCast(best_throttle) else 1;
    const pick_full: i32 = if (best_full > last) last else if (best_full > 0) @intCast(best_full) else 1;
    return if (pick_full > pick_throttle) pick_throttle else pick_full;
}

// with the auto reverse: out of first into reverse on the brake at a standstill, and back out on the throttle
fn autoReverse(state: *State) void {
    const transmission = &state.transmission;
    const reverse = state.setup.reverse;
    if (transmission.gear == 0) {
        transmission.swing = 0;
        transmission.gear = 1;
    }
    const throttle = get(state, .throttle);
    const brake = get(state, .brake);
    var to_reverse = false;
    if (throttle != 0) state.permit_reverse = false;
    if (reverse.first_to_reverse_speed > state.speed) {
        if (throttle == 0 and state.permit_reverse) {
            to_reverse = true;
        } else if (reverse.threshold > math.maxss(throttle, brake)) {
            state.permit_reverse = true;
            to_reverse = true;
        } else to_reverse = state.permit_reverse;
    }
    if (to_reverse and brake > reverse.threshold + throttle) {
        if (transmission.gear != 10) transmission.swing = 0;
        transmission.gear = 10;
        transmission.damaged_drop = false;
        if (reverse.reverse_to_first_speed > state.speed and throttle > brake + 0.05) {
            transmission.swing = 0;
            transmission.gear = 1;
            transmission.damaged_drop = false;
        }
        return;
    }
    if (reverse.reverse_to_first_speed > state.speed and (transmission.gear == 10 or transmission.gear == 0) and throttle > 0.05 + brake) {
        transmission.swing = 0;
        transmission.gear = 1;
        transmission.damaged_drop = false;
    }
}
