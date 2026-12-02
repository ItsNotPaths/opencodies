// C exports of single FH functions, for tools/fh checks against the recompiled game.
const tyre = @import("tyre.zig");

export fn fh_tyre_table(curves: *const tyre.Curves, result: *tyre.Table) void {
    result.* = tyre.table(curves.*);
}

export fn fh_tyre_friction(lateral: *const tyre.Table, longitudinal: *const tyre.Table, rear: bool, handbrake: bool, rear_slide: ?*const tyre.RearSlide, surface: *const tyre.Surface, grip: *const tyre.Grip, load: f32, velocity_longitudinal: f32, velocity_lateral: f32, velocity_slip: f32, steer: f32, handbrake_input: f32, speed: f32, result: *tyre.Out) void {
    const wheel: tyre.Wheel = .{ .rear = rear, .handbrake = handbrake, .rear_slide = if (rear_slide) |slide| slide.* else null };
    result.* = tyre.friction(lateral.*, longitudinal.*, wheel, surface.*, grip.*, load, velocity_longitudinal, velocity_lateral, velocity_slip, steer, handbrake_input, speed);
}
