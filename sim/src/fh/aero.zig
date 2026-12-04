// Body drag along each axis, side drag and downforce at the axles, wings. FH2 CalcAeroForceTorque 0x82e1caa8.
// Drafting, damage, wind and the downforce-to-tyre hack are not ported.
const std = @import("std");
const vec = @import("../shared/vec.zig");
const body_model = @import("../shared/body.zig");
const Axles = @import("../car.zig").Axles;

const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;
const cross = vec.cross;

// PhysicsSettings.ini HighSpeedDrag: the forward drag grows by half from 119.3 to 122.9 m/s
const high_speed = [2]f32{ 119.3, 122.9 };
const high_speed_scale = [2]f32{ 1, 1.5 };

pub const Push = struct { force: V3, torque: V3 };

// axle_forward: rear, front axle position along the body's forward axis (-y), from the centre of mass
pub fn forces(axles: Axles, body: body_model.State, axle_forward: [2]f32) Push {
    const side, const back, const up = body.axes;
    const forward = -back;
    const velocity = body.velocity;
    const velocity_forward = dot(velocity, forward);
    const velocity_right = dot(velocity, side);
    const velocity_up = dot(velocity, up);
    const speed = @sqrt(dot(velocity, velocity));
    const angle_cosine = if (speed > 0) velocity_forward / speed else 1;
    const drag_fraction = std.math.clamp((@abs(velocity_forward) - high_speed[0]) / (high_speed[1] - high_speed[0]), 0, 1);
    const drag_scale = (high_speed_scale[1] - high_speed_scale[0]) * drag_fraction + high_speed_scale[0];

    var result: Push = .{ .force = forward * splat(-drag_scale * axles.forward_drag * velocity_forward * @abs(velocity_forward)) + up * splat(-axles.vertical_drag * velocity_up * @abs(velocity_up)), .torque = splat(0) };
    for (0..2) |axle| {
        const axle_position = vec.toWorld(body.axes, .{ 0, -axle_forward[axle], 0 });
        var axle_force = side * splat(-axles.side_drag[axle] * velocity_right * @abs(velocity_right));
        axle_force += up * splat(downforce(axles.downforce[axle], axles.zero_downforce_cosine, angle_cosine, velocity_forward, velocity - up * splat(velocity_up)));
        if (axles.wings[axle]) |wing| {
            axle_force += forward * splat(-wing.drag * velocity_forward * @abs(velocity_forward)) + side * splat(-wing.side_drag * velocity_right * @abs(velocity_right));
            const wing_downforce = up * splat(downforce(wing.downforce, wing.zero_downforce_cosine, angle_cosine, velocity_forward, velocity - up * splat(velocity_up)));
            result.force += wing_downforce;
            result.torque += cross(axle_position, wing_downforce * splat(wing.torque_share));
        }
        result.force += axle_force;
        result.torque += cross(axle_position, axle_force);
    }
    return result;
}

// along up: < 0 presses down; fades to 0 as the velocity turns from forward to the zero angle.
// A negative coefficient is lift, on the speed in the ground plane.
fn downforce(coefficient: f32, zero_cosine: f32, angle_cosine: f32, velocity_forward: f32, flat: V3) f32 {
    if (coefficient < 0) return -coefficient * dot(flat, flat);
    const fade = std.math.clamp((angle_cosine - zero_cosine) / (1 - zero_cosine), 0, 1);
    return -coefficient * fade * velocity_forward * velocity_forward;
}
