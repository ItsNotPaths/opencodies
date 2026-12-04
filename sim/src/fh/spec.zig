// Car to the step's Params: the curve tables, brake pressures, gear ratios and the speed-sensitive lock.
// FH2 SetWheelsFromInit 0x82e2e398, InitSpeedSensitiveSteeringCurve, InitGearBasedShiftPoints.
const std = @import("std");
const vec = @import("../shared/vec.zig");
const car_model = @import("../car.zig");
const tyre = @import("tyre.zig");
const suspension = @import("suspension.zig");
const drivetrain = @import("drivetrain.zig");
const steering = @import("steering.zig");
const gearbox = @import("gearbox.zig");
const fh = @import("car.zig");

const Car = car_model.Car;
const gravity = suspension.g;
const rpm = std.math.pi / 30.0;

pub const Error = error{ NotThisModel, MissingField };

pub fn parameters(car: Car) Error!fh.Params {
    const curve = switch (car.engine.curve) {
        .sampled => |sampled| sampled,
        else => return Error.NotThisModel,
    };
    const diffs = switch (car.differentials) {
        .limited_slip => |limited| limited,
        else => return Error.NotThisModel,
    };
    const axles = switch (car.aerodynamics) {
        .axles => |aero_axles| aero_axles,
        else => return Error.NotThisModel,
    };
    var wheels: [4]fh.Wheel = undefined;
    for (&wheels, car.wheels, 0..) |*wheel, car_wheel, wheel_index| {
        const tyre_table = switch (car_wheel.tyre) {
            .curve_table => |found| found,
            else => return Error.NotThisModel,
        };
        const caps = car_wheel.damper_caps orelse .{ std.math.inf(f32), std.math.inf(f32) };
        const stop = car_wheel.bump_stop orelse car_model.BumpStop{ .rate = 0, .damping = 0 };
        const brake_unit = car.mass * (gravity / 4.0) * car_wheel.radius; // N m at brake pressure 1
        const brake = car_wheel.maximum_brake_torque / brake_unit;
        wheel.* = .{
            .suspension = .{
                .hub = car_wheel.rest_position,
                .radius = car_wheel.radius,
                .spring = car_wheel.spring.linear.rate,
                .free_travel = car_wheel.spring.linear.preload,
                .bump = car_wheel.slow_bump,
                .rebound = car_wheel.slow_rebound,
                .bump_cap = caps[0],
                .rebound_cap = caps[1],
                .bump_stop = stop.rate,
                .bump_stop_damping = stop.damping,
                .maximum_stretch = car_wheel.minimum_height,
                .maximum_compress = car_wheel.maximum_height,
                .tyre_maximum_compress = car_wheel.tyre_depth orelse return Error.MissingField,
                .unsprung = car_wheel.unsprung_mass orelse return Error.MissingField,
            },
            .lateral = tyre.table(tyre_table.lateral),
            .longitudinal = tyre.table(tyre_table.longitudinal),
            .lateral_grip = tyre_table.lateral_grip,
            .longitudinal_grip = tyre_table.longitudinal_grip,
            .free_grip = tyre_table.free_grip,
            .inertia = car_wheel.inertia,
            .brake = brake,
            .handbrake = if (car_wheel.handbrake) brake * car.handbrake_strength else 0,
            .steered = wheel_index >= 2,
        };
    }
    const sample_count = curve.table.len;
    const max_speed = @as(f32, @floatFromInt(sample_count - 1)) * curve.step;
    var peak_power: f32 = 0;
    var max_power_speed: f32 = 0;
    for (curve.table, 0..) |torque, sample_index| {
        const spin = @as(f32, @floatFromInt(sample_index)) * curve.step;
        if (torque * spin > peak_power) {
            peak_power = torque * spin;
            max_power_speed = spin;
        }
    }
    const redline = curve.redline;
    const clutch = car.gearbox.clutch_speeds orelse return Error.MissingField;
    const launch = car.launch orelse return Error.MissingField;
    var box: gearbox.Params = .{
        .gears = @splat(0),
        .top = @intCast(car.gearbox.top_gear),
        .shift_time = (car.gearbox.shift_time orelse return Error.MissingField)[0],
        .clutch_in = clutch[0],
        .clutch_out = clutch[1],
        .mode = if (car.gearbox.automatic_gearbox orelse false) .automatic else .manual,
        .stall = curve.stall,
        .idle = car.engine.idle,
        .start = launch.optimum_revolutions * rpm,
        .redline = redline,
    };
    for (&box.gears, car.gearbox.ratios) |*gear, ratio| gear.* = if (ratio == 0) 0 else 1 / (ratio * diffs.final_drive);
    gearbox.shiftPoints(&box);
    const line = car.driveline orelse car_model.Driveline{ .gearbox_inertia = 0, .shaft_inertia = 0, .torque_scale = 1 };
    const front = car.wheels[2].drive_proportion + car.wheels[3].drive_proportion;
    const rear = car.wheels[0].drive_proportion + car.wheels[1].drive_proportion;
    var step_params: fh.Params = .{
        .mass = car.mass,
        .inertia = car.inertia,
        .wheels = wheels,
        .bars = .{ bar(car.wheels[0]), bar(car.wheels[2]) },
        .rear_slide = car.rear_slide_grip,
        .engine = .{
            .inertia = car.engine.inertia,
            .idle = car.engine.idle,
            .torque = curve.table,
            .step = curve.step,
            .redline = redline,
            .maximum_speed = max_speed,
            .maximum_power_speed = max_power_speed,
            .braking = curve.braking,
            .braking_low = curve.low_speed_braking,
        },
        .revolution_limit = car.engine.revolution_limit,
        .gearbox = box,
        .clutch_torque = car.gearbox.clutch_torque,
        .line = .{ .gearbox_inertia = line.gearbox_inertia, .shaft_inertia = line.shaft_inertia, .efficiency = line.torque_scale },
        .layout = if (front > 0 and rear > 0) .all else if (front > 0) .front else .rear,
        .differentials = .{ diffs.rear, diffs.front, diffs.centre },
        .final_drive = diffs.final_drive,
        .aerodynamics = axles,
        .steering = .{ .maximum = car.steer_lock orelse return Error.MissingField, .lock = undefined, .rates = car.speed_steering },
    };
    step_params.steering.lock = lockCurve(step_params, axles);
    return step_params;
}

fn bar(wheel: car_model.Wheel) suspension.Bar {
    return .{ .stiffness = wheel.anti_roll, .damping = wheel.anti_roll_damping orelse 0 };
}

// the lock that holds max_gees of the peak lateral acceleration: atan(wheelbase a / v^2), as on a bicycle
fn lockCurve(step_params: fh.Params, axles: car_model.Axles) [steering.samples]f32 {
    var lock_curve: [steering.samples]f32 = undefined;
    const rates = step_params.steering.rates orelse return @splat(step_params.steering.maximum);
    const rear = (-step_params.wheels[0].suspension.hub[1] + -step_params.wheels[1].suspension.hub[1]) * 0.5; // along forward
    const front = (-step_params.wheels[2].suspension.hub[1] + -step_params.wheels[3].suspension.hub[1]) * 0.5;
    const front_share = -rear / (front - rear);
    const wheelbase = front - rear;
    for (&lock_curve, 0..) |*entry, sample_index| {
        const speed = @max(@as(f32, @floatFromInt(sample_index)) * (steering.curve_speed / (steering.samples - 1.0)), 0.01);
        const axle_load = [2]f32{
            step_params.mass * gravity * (1 - front_share) + @max(axles.downforce[0], 0) * speed * speed,
            step_params.mass * gravity * front_share + @max(axles.downforce[1], 0) * speed * speed,
        };
        var force: f32 = 0;
        for (0..2) |axle| {
            const wheel = step_params.wheels[axle * 2];
            const free = if (wheel.free_grip) |free_grip| free_grip.lateral else 1;
            force += peakAt(wheel.lateral, axle_load[axle] / 2) * axle_load[axle] * wheel.lateral_grip * free;
        }
        const lateral_acceleration = force / step_params.mass;
        entry.* = std.math.clamp(std.math.atan(rates.maximum_gees * wheelbase * lateral_acceleration / (speed * speed)), @min(rates.minimum_lock, step_params.steering.maximum), step_params.steering.maximum);
    }
    return lock_curve;
}

// GetPeakFrictionAtLoad: the peak friction between the two curves, the load clamped to their loads
fn peakAt(table: tyre.Table, load: f32) f32 {
    const fraction = std.math.clamp((load - table.light) / (table.heavy - table.light), 0, 1);
    return (table.peak[1] - table.peak[0]) * fraction + table.peak[0];
}
