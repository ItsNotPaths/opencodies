// The car's body in the physics world after the car step (dirt-rally.md §15): the world moves it by its own
// integration, the hull meets the track (shared/chassis.zig), and the next pre_update takes the pose back
const body = @import("body.zig");
const car = @import("car.zig");
const chassis = @import("../shared/chassis.zig");
const shared = @import("../shared/body.zig");
const vec = @import("../shared/vec.zig");
const Car = @import("../car.zig").Car;
const Mesh = @import("../shared/mesh.zig").Mesh;

const V3 = vec.V3;

// start: the pose pre_update gave the car (the world body's) before car.frame; state: the car after car.frame
pub fn step(car_setup: Car, state: *car.State, start: [4][4]f32, track: *const Mesh, dt: f32) void {
    var pose: body.WorldPose = .{ .rows = start, .velocity = state.world_body.velocity, .angular_velocity = state.world_body.angular_velocity };
    body.integrateInWorld(&pose, dt);
    if (car_setup.hull) |hull| collide(car_setup.rigid(), hull, &pose, track, dt);
    state.body.rows = pose.rows;
    state.world_body = .{ .velocity = pose.velocity, .angular_velocity = pose.angular_velocity, .centre_of_mass = pose.rows[3] };
    state.side.body = state.world_body;
}

// (hole dr1-hull-on-world :tags world :sev missing-system :needs world-core) the hull contacts are on chassis.zig, not the world
// the island solve on the integrated pose: contacts, velocities, the position pass
pub fn collide(rigid: shared.Body, hull: chassis.Hull, pose: *body.WorldPose, track: *const Mesh, dt: f32) void {
    var shared_state: shared.State = .{ .position = xyz(pose.rows[3]), .axes = .{ xyz(pose.rows[0]), xyz(pose.rows[1]), xyz(pose.rows[2]) }, .velocity = xyz(pose.velocity), .angular_velocity = xyz(pose.angular_velocity) };
    chassis.step(rigid, hull, &shared_state, track, dt);
    pose.* = .{ .rows = .{ lanes(shared_state.axes[0], 0), lanes(shared_state.axes[1], 0), lanes(shared_state.axes[2], 0), lanes(shared_state.position, 1) }, .velocity = lanes(shared_state.velocity, 0), .angular_velocity = lanes(shared_state.angular_velocity, 0) };
}

fn xyz(row: [4]f32) V3 {
    return .{ row[0], row[1], row[2] };
}

fn lanes(vector: V3, weight: f32) [4]f32 {
    return .{ vector[0], vector[1], vector[2], weight };
}
