// the physics engine's rigid body as the car code reads it (Physics::PhysicsRigidBody), and the
// DirectXMath vector sums the car code uses
const std = @import("std");

pub const V4 = @Vector(4, f32);

pub const Body = extern struct {
    angular_velocity: [4]f32, // +0x1e0, world
    velocity: [4]f32, // +0x1f0
    centre_of_mass: [4]f32, // *(+0x3b0): centre of mass, world
};

// 0xe72d40 PhysicsRigidBody::computeVelocityOfPointOnBody: vel + angvel x (point - com), lane by lane as
// DirectXMath's permuted cross product, so lane w is vel.w + (angvel.w r.w - angvel.w r.w)
pub fn pointVelocity(body: Body, point: V4) V4 {
    const offset = point - @as(V4, body.centre_of_mass);
    const spin: V4 = body.angular_velocity;
    const spin_yzx: V4 = .{ spin[1], spin[2], spin[0], spin[3] };
    const offset_zxy: V4 = .{ offset[2], offset[0], offset[1], offset[3] };
    const spin_zxy: V4 = .{ spin[2], spin[0], spin[1], spin[3] };
    const offset_yzx: V4 = .{ offset[1], offset[2], offset[0], offset[3] };
    return @as(V4, body.velocity) + (spin_yzx * offset_zxy - spin_zxy * offset_yzx);
}

// XMVector4Dot: (y + w) + (x + z) in the game's lanes; its y is our z, its z our -y
pub fn dot4(first: V4, second: V4) f32 {
    const product = first * second;
    return (product[2] + product[3]) + (product[0] + product[1]);
}

// XMVector4Normalize with the sum of squares given (its order differs between call sites):
// 0 for a zero vector, QNaN for an infinite one
pub fn normalize4(vector: V4, length_squared: f32) V4 {
    const length = @sqrt(length_squared);
    if (length_squared == std.math.inf(f32)) return @splat(std.math.nan(f32));
    if (length == 0) return @splat(0);
    return vector / @as(V4, @splat(length));
}

// XMVector3Cross as the car code permutes it: (b.zxy a.yzx - b.yzx a.zxy), lane w = b.w a.w - b.w a.w
pub fn cross(left: V4, right: V4) V4 {
    const left_yzx: V4 = .{ left[1], left[2], left[0], left[3] };
    const right_zxy: V4 = .{ right[2], right[0], right[1], right[3] };
    const left_zxy: V4 = .{ left[2], left[0], left[1], left[3] };
    const right_yzx: V4 = .{ right[1], right[2], right[0], right[3] };
    return right_zxy * left_yzx - right_yzx * left_zxy;
}

// in Car::updateAllCars (0xf75f70) after the car jobs: the pose rows made orthonormal again, forward first
pub fn orthonormal(rows: [4][4]f32) [4][4]f32 {
    const forward = unit(-@as(V4, rows[1]));
    const up = unit(cross(forward, rows[0]));
    return .{ unit(cross(up, forward)), -forward, up, rows[3] };
}

fn unit(vector: V4) V4 {
    return normalize4(vector, dot4(vector, vector));
}

// the car's own body (RigidBody, car+0x6590), integrated by the car code
pub const RigidBody = extern struct {
    mass: f32,
    inverse_mass: f32,
    inertia: [3]f32, // body frame diagonal
    velocity: [4]f32, // +0x20
    angular_velocity: [4]f32, // +0x30, world
    rows: [4][4]f32, // +0x40 orientation rows (left, back, up) and position; the game's are (left, up, forward)
    force: [4]f32, // +0x80, summed until the integration
    torque: [4]f32, // +0x90
};

// XMVector4Transform by the orientation rows: lane k = (y r1 + w r3) + (z r2 + x r0) in the game's rows
pub fn transform(rows: [4][4]f32, vector: V4) V4 {
    const left_row: V4 = rows[0];
    const back_row: V4 = rows[1];
    const up_row: V4 = rows[2];
    const position_row: V4 = rows[3];
    return (@as(V4, @splat(vector[2])) * up_row + @as(V4, @splat(vector[3])) * position_row) + (@as(V4, @splat(vector[1])) * back_row + @as(V4, @splat(vector[0])) * left_row);
}

// 0xf4f0d0 calculateChangeInAngularVelocity: of an impulse at offset from the position
pub fn angularChange(body: RigidBody, impulse: V4, offset: V4) V4 {
    const torque = cross(offset, impulse);
    const local: V4 = .{ dot4(body.rows[0], torque) / body.inertia[0], dot4(body.rows[1], torque) / body.inertia[1], dot4(body.rows[2], torque) / body.inertia[2], 0 };
    return transform(body.rows, local);
}

// 0xf51810 RigidBody::applyForceAtRelativePosition: summed until the integration; torque offset x force, lane w
// offset.w force.w - offset.w force.w
pub fn applyForce(body: *RigidBody, force: V4, offset: V4) void {
    body.force = @as(V4, body.force) + force;
    const positive_terms: V4 = .{ offset[1] * force[2], offset[2] * force[0], offset[0] * force[1], offset[3] * force[3] };
    const negative_terms: V4 = .{ offset[2] * force[1], offset[0] * force[2], offset[1] * force[0], offset[3] * force[3] };
    body.torque = (positive_terms - negative_terms) + @as(V4, body.torque);
}

fn splat(value: f32) V4 {
    return @splat(value);
}

fn bits(pattern: u32) f32 {
    return @bitCast(pattern);
}

// cvtps2dq then back: round half to even
fn roundEven(value: f32) f32 {
    const truncated = @trunc(value);
    const fraction = value - truncated;
    if (@abs(fraction) > 0.5 or (@abs(fraction) == 0.5 and @mod(truncated, 2) != 0)) return truncated + std.math.sign(fraction);
    return truncated;
}

// 0x55b610 XMVectorSinCos: reduced to +-pi by a multiple of 2 pi, then Taylor series to x^23 and x^22
pub fn sinCos(angle: f32) [2]f32 {
    var turns = angle * bits(0x3e22f983); // 1/(2 pi)
    if (0x4b000000 > @as(i32, @bitCast(@as(u32, @bitCast(turns)) & 0x7fffffff))) turns = roundEven(turns);
    const reduced = angle - turns * bits(0x40c90fdb); // 2 pi
    var powers: [24]f32 = undefined;
    powers[1] = reduced;
    powers[2] = reduced * reduced;
    powers[3] = reduced * powers[2];
    powers[4] = powers[2] * powers[2];
    powers[5] = powers[3] * powers[2];
    powers[6] = powers[3] * powers[3];
    powers[7] = powers[4] * powers[3];
    powers[8] = powers[4] * powers[4];
    powers[9] = powers[5] * powers[4];
    powers[10] = powers[5] * powers[5];
    powers[11] = powers[6] * powers[5];
    powers[12] = powers[6] * powers[6];
    powers[13] = powers[6] * powers[7];
    powers[14] = powers[7] * powers[7];
    powers[15] = powers[7] * powers[8];
    powers[16] = powers[8] * powers[8];
    powers[17] = powers[8] * powers[9];
    powers[18] = powers[9] * powers[9];
    powers[19] = powers[9] * powers[10];
    powers[20] = powers[10] * powers[10];
    powers[21] = powers[10] * powers[11];
    powers[22] = powers[11] * powers[11];
    powers[23] = powers[11] * powers[12];
    const cos_coefficients = [_]u32{ 0x3d2aaaab, 0xbab60b61, 0x37d00d01, 0xb493f27e, 0x310f76c8, 0xad49cba5, 0x29573f9f, 0xa53413c3, 0x20f2a15d, 0x9c8671cb };
    const sin_coefficients = [_]u32{ 0x3c088889, 0xb9500d01, 0x3638ef1d, 0xb2d7322b, 0x2f309231, 0xab573f9f, 0x274a963c, 0xa317a4da, 0x1eb8dc78, 0x9a3b0da1 };
    var cosine = powers[2] * -0.5 + 1;
    for (cos_coefficients, 0..) |coefficient, term_index| cosine = cosine + bits(coefficient) * powers[4 + 2 * term_index];
    var sine = powers[3] * bits(0xbe2aaaab) + reduced;
    for (sin_coefficients, 0..) |coefficient, term_index| sine = sine + bits(coefficient) * powers[5 + 2 * term_index];
    return .{ sine, cosine };
}

// the rows times the rotation by angle about the unit axis n (XMMatrixRotationNormal; also neon::rotateAboutAxis
// 0xeb9770)
fn turn(result: *[4][4]f32, rows: [3]V4, axis: V4, angle: f32) void {
    const sine, const cosine = sinCos(angle);
    const sine_axis = splat(sine) * axis;
    const negative_sine_axis = splat(0) - sine_axis;
    const one_minus_cosine = splat(1) - splat(cosine);
    var rotation: [3]V4 = .{
        (splat(0) + axis * splat(axis[0])) * one_minus_cosine + V4{ cosine, sine_axis[2], negative_sine_axis[1], 0 },
        V4{ negative_sine_axis[2], cosine, sine_axis[0], 0 } + (splat(axis[1]) * axis + splat(0)) * one_minus_cosine,
        V4{ sine_axis[1], negative_sine_axis[0], cosine, 0 } + (splat(axis[2]) * axis + splat(0)) * one_minus_cosine,
    };
    for (&rotation) |*row| row[3] = 0;
    const position_rotation: V4 = .{ 0, 0, 0, 1 };
    for (result[0..3], rows) |*target_row, source_row| {
        target_row.* = (splat(source_row[2]) * rotation[2] + splat(source_row[3]) * position_rotation) + (splat(source_row[0]) * rotation[0] + splat(source_row[1]) * rotation[1]);
    }
}

// the car's body in the physics world (Physics::PhysicsRigidBody): its centre of mass frame (+0x160, row 3 the
// position), velocity (+0x1f0) and angular velocity (+0x1e0, world)
pub const WorldPose = extern struct {
    rows: [4][4]f32,
    velocity: [4]f32,
    angular_velocity: [4]f32,
};

// 0xe638c0 PhysicsRigidBody::integratePositionAndOrientation: the world moves the body by its end velocities, not the
// car code's midpoint; the car takes this pose back in pre_update. Not ported: the world's orthonormalisation of one
// body per frame (round robin, the 555 among 957 bodies)
pub fn integrateInWorld(pose: *WorldPose, dt: f32) void {
    pose.rows[3] = splat(dt) * @as(V4, pose.velocity) + @as(V4, pose.rows[3]);
    const angular_velocity: V4 = pose.angular_velocity;
    const length = @sqrt(dot4(angular_velocity, angular_velocity));
    if (length > bits(0x233877aa)) turn(&pose.rows, .{ pose.rows[0], pose.rows[1], pose.rows[2] }, angular_velocity * splat(1 / length), dt * length);
}

// 0xf54030 RigidBody::integrate: the summed force and torque over dt, semi-implicit; the rotation as the
// orientation times the rotation about the new angular velocity
pub fn integrate(body: *RigidBody, dt: f32) void {
    const left_row: V4 = body.rows[0];
    const back_row: V4 = body.rows[1];
    const up_row: V4 = body.rows[2];
    const position_row: V4 = body.rows[3];
    const torque_step = @as(V4, body.torque) * splat(dt);
    const velocity_change = splat(body.inverse_mass * dt) * @as(V4, body.force);
    const local_angular: V4 = .{ dot4(torque_step, left_row) / body.inertia[0], dot4(torque_step, back_row) / body.inertia[1], dot4(torque_step, up_row) / body.inertia[2], 0 };
    const angular_change = (back_row * splat(local_angular[1]) + splat(local_angular[0]) * left_row) + (splat(0) * position_row + up_row * splat(local_angular[2]));
    const new_position = splat(dt) * (splat(0.5) * velocity_change + @as(V4, body.velocity)) + position_row;
    const angular_velocity = @as(V4, body.angular_velocity) + angular_change;
    const angular_speed_squared = dot4(angular_velocity, angular_velocity);
    if (angular_speed_squared > bits(0x0704ec3c)) {
        const length = @sqrt(angular_speed_squared);
        turn(&body.rows, .{ left_row, back_row, up_row }, splat(1 / length) * angular_velocity, length * dt);
    }
    body.rows[3] = new_position;
    body.angular_velocity = angular_velocity;
    body.velocity = velocity_change + @as(V4, body.velocity);
    body.force = .{ 0, 0, 0, 0 };
    body.torque = .{ 0, 0, 0, 0 };
}
