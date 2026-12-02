// Engine torque, clutch, brakes and the driven-wheel solve. FH2 CCarEngine 0x82e1d9a8..0x82e1dd40,
// ClutchCalcTorque 0x82e2b488, WheelCalcBrakeTorque 0x82e32a78, CalcDrivetrainDerivativeData2WD 0x82e34550.
const std = @import("std");

pub const Engine = struct {
    inertia: f32,
    idle: f32, // rad/s
    torque: []const f32, // N m at full throttle, sample i at i * step rad/s
    step: f32,
    redline: f32, // rad/s
    maximum_speed: f32,
    maximum_power_speed: f32,
    braking: f32, // N m: the zero-throttle torque is this times a shape of the speed
    braking_low: f32, // times the fixed low-speed shape
};

pub fn fullThrottle(engine: Engine, spin: f32) f32 {
    const count = engine.torque.len;
    const position = std.math.clamp(spin, 0, @as(f32, @floatFromInt(count - 1)) * engine.step) / engine.step;
    const sample_index = @min(@as(usize, @intFromFloat(position)), count - 2);
    const fraction = position - @as(f32, @floatFromInt(sample_index));
    return (engine.torque[sample_index + 1] - engine.torque[sample_index]) * fraction + engine.torque[sample_index];
}

const low_shape = [9]f32{ 0.1, 0.09, 0.08, 0.07, 0.06, 0.05, 0.0385, 0.0192, 0 };
const braking_start = 83.77576; // rad/s, 800 rpm

// engine braking, < 0: a fixed shape over the first 8 samples, then 0 at 800 rpm to -1 at peak power,
// -1 to the redline, -1.63 more by max_speed
pub fn zeroThrottle(engine: Engine, spin: f32) f32 {
    const clamped_spin = std.math.clamp(spin, 0, engine.maximum_speed);
    const position = std.math.clamp(clamped_spin / engine.step, 0, @as(f32, @floatFromInt(engine.torque.len - 1)));
    if (position < 8) {
        const sample_index: usize = @intFromFloat(position);
        const fraction = position - @floor(position);
        return ((low_shape[sample_index + 1] - low_shape[sample_index]) * fraction + low_shape[sample_index]) * engine.braking_low * engine.braking;
    }
    const shape: f32 = if (clamped_spin < engine.maximum_power_speed and clamped_spin < engine.redline)
        -(clamped_spin - braking_start) / (engine.maximum_power_speed - braking_start)
    else if (clamped_spin < engine.redline)
        -1
    else if (engine.redline < engine.maximum_speed)
        (clamped_spin - engine.redline) / (engine.maximum_speed - engine.redline) * -1.63 - 1
    else
        -2.63;
    return shape * engine.braking;
}

pub fn engineTorque(engine: Engine, spin: f32, throttle: f32) f32 {
    const zero_torque = zeroThrottle(engine, spin);
    return std.math.clamp(throttle, 0, 1) * (fullThrottle(engine, spin) - zero_torque) + zero_torque;
}

// the clutch passes at most max(|engine torque| + 4, capacity) times the pedal; its sign follows the
// slip, linear within +-10 pi rad/s
pub fn clutch(engine_torque: f32, capacity: f32, pedal: f32, slip: f32) f32 {
    const reach = 31.415909;
    const sign = std.math.clamp(slip / reach, -1, 1);
    return sign * pedal * @max(@abs(engine_torque) + 4, capacity);
}

// N m against the spin, full past +-pi rad/s; pressure 1 stops the car at 1 g on four wheels
pub fn brake(mass: f32, radius: f32, pressure: f32, spin: f32) f32 {
    return mass * (9.80665 / 4.0) * radius * pressure * std.math.clamp(-spin / std.math.pi, -1, 1);
}

pub const Diff = struct {
    ratio: f32, // shaft/wheel
    acceleration_lock: f32, // N m of locking torque at full_lock_torque of drive
    deceleration_lock: f32, // N m at zero or negative drive
    full_lock_torque: f32, // N m of drive
    full_lock_slip: f32, // rad/s of spin difference for the full locking torque
};

// locking torque on the first wheel of the pair, from the spin difference first - second
pub fn lsd(diff: Diff, drive: f32, spin_diff: f32) f32 {
    const low = @min(0, diff.full_lock_torque);
    const high = @max(0, diff.full_lock_torque);
    const lock_share = if (drive <= low) diff.deceleration_lock else if (drive < high) (drive - low) / (high - low) * (diff.acceleration_lock - diff.deceleration_lock) + diff.deceleration_lock else diff.acceleration_lock;
    return std.math.clamp(spin_diff / @abs(diff.full_lock_slip), -1, 1) * lock_share;
}

// the parts between the clutch and the wheels
pub const Line = struct {
    gearbox_inertia: f32, // kg m^2 at the gearbox output
    shaft_inertia: f32,
    efficiency: f32, // times the torque through the gearbox
};

pub const Drive = struct {
    ratio: f32, // engine/shaft of the gear
    locked: bool, // the clutch holds: the engine turns with the shaft
    engine: f32, // N m
    clutch: f32, // N m through the clutch when it slips
    engine_inertia: f32,
};

pub const Result = struct { spin_acceleration: [4]f32, engine_acceleration: f32 };

// wheels 0, 1 driven through diff, 2, 3 free; torque: brake and tyre torque on each wheel
pub fn twoWheel(diff: Diff, line: Line, drive: Drive, torque: [4]f32, spin: [4]f32, inertia: [4]f32) Result {
    const final_ratio = diff.ratio;
    const engine_side = if (drive.locked) drive.ratio * drive.ratio * drive.engine_inertia else 0;
    const drive_inertia = (engine_side + line.gearbox_inertia + line.shaft_inertia) * final_ratio * final_ratio;
    const drive_torque = drive.ratio * (if (drive.locked) drive.engine else drive.clutch) * line.efficiency * final_ratio;
    const lock = lsd(diff, drive_torque, spin[0] - spin[1]);
    const torques: [2]f32 = .{ torque[0] + drive_torque * 0.5 - lock, torque[1] + drive_torque * 0.5 + lock };
    const determinant = (inertia[1] + inertia[0]) * drive_inertia + inertia[0] * inertia[1] * 4;
    const acc_first = (torques[0] * inertia[1] * 4 + (torques[0] * drive_inertia - torques[1] * drive_inertia)) / determinant;
    const acc_second = (torques[1] * inertia[0] * 4 + (torques[1] * drive_inertia - torques[0] * drive_inertia)) / determinant;
    return .{
        .spin_acceleration = .{ acc_first, acc_second, torque[2] / inertia[2], torque[3] / inertia[3] },
        .engine_acceleration = if (drive.locked) (acc_first + acc_second) * final_ratio * 0.5 * drive.ratio else (drive.engine - drive.clutch) / drive.engine_inertia,
    };
}

// wheels 0, 1 front, 2, 3 rear; final_drive turns shaft torque into the diffs' locking input
pub fn allWheel(front: Diff, rear: Diff, centre: Diff, final_drive: f32, line: Line, drive: Drive, torque: [4]f32, spin: [4]f32, inertia: [4]f32, radius: [4]f32) Result {
    const front_ratio = front.ratio;
    const rear_ratio = rear.ratio;
    const gearbox = line.gearbox_inertia + if (drive.locked) drive.ratio * drive.ratio * drive.engine_inertia else 0;
    const shaft_torque = line.efficiency * drive.ratio * (if (drive.locked) drive.engine else drive.clutch);
    const lock_torque = final_drive * shaft_torque;
    const lock_front = lsd(front, lock_torque, spin[0] - spin[1]);
    const lock_rear = lsd(rear, lock_torque, spin[2] - spin[3]);
    const lock_centre = lsd(centre, lock_torque, (spin[0] + spin[1]) * 0.5 / radius[2] * radius[0] - (spin[2] + spin[3]) * 0.5);
    const to_front = shaft_torque * front_ratio * 0.25 - lock_centre;
    const to_rear = shaft_torque * rear_ratio * 0.25 + lock_centre;
    var torques: [4]f32 = .{ to_front + torque[0] - lock_front, to_front + torque[1] + lock_front, to_rear + torque[2] - lock_rear, to_rear + torque[3] + lock_rear };
    const shared = line.shaft_inertia * 0.25 + gearbox * 0.0625;
    const front_inertia = shared * front_ratio * front_ratio;
    const rear_inertia = shared * rear_ratio * rear_ratio;
    const cross_inertia = gearbox * front_ratio * rear_ratio * 0.0625;
    var matrix: [4][4]f32 = .{
        .{ inertia[0] + front_inertia, front_inertia, cross_inertia, cross_inertia },
        .{ front_inertia, inertia[1] + front_inertia, cross_inertia, cross_inertia },
        .{ cross_inertia, cross_inertia, inertia[2] + rear_inertia, rear_inertia },
        .{ cross_inertia, cross_inertia, rear_inertia, inertia[3] + rear_inertia },
    };
    solve4(&matrix, &torques);
    return .{
        .spin_acceleration = torques,
        .engine_acceleration = if (drive.locked) ((torques[2] + torques[3]) * rear_ratio * 0.5 + (torques[0] + torques[1]) * front_ratio * 0.5) * 0.5 * drive.ratio else (drive.engine - drive.clutch) / drive.engine_inertia,
    };
}

// Gaussian elimination with partial pivoting; vector becomes the solution
fn solve4(matrix: *[4][4]f32, vector: *[4]f32) void {
    for (0..4) |column| {
        var best = column;
        for (column + 1..4) |row| if (@abs(matrix[row][column]) > @abs(matrix[best][column])) {
            best = row;
        };
        std.mem.swap([4]f32, &matrix[column], &matrix[best]);
        std.mem.swap(f32, &vector[column], &vector[best]);
        for (column + 1..4) |row| {
            const factor = matrix[row][column] / matrix[column][column];
            for (column..4) |column_after| matrix[row][column_after] -= factor * matrix[column][column_after];
            vector[row] -= factor * vector[column];
        }
    }
    var row_index: usize = 4;
    while (row_index > 0) {
        row_index -= 1;
        var value = vector[row_index];
        for (row_index + 1..4) |column_after| value -= matrix[row_index][column_after] * vector[column_after];
        vector[row_index] = value / matrix[row_index][row_index];
    }
}
