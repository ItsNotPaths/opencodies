const std = @import("std");
const sim_model = @import("sim.zig");
const vec = @import("shared/vec.zig");
const body_model = @import("shared/body.zig");
const force = @import("d3/force.zig");
const suspension = @import("d3/suspension.zig");
const mesh = @import("shared/mesh.zig");
const zon = @import("zon.zig");
const material_model = @import("material.zig");
const Material = material_model.Material;
const dr1_car = @import("dr1/car.zig");
const dr1_ground = @import("dr1/ground.zig");
const fh_car = @import("fh/car.zig");
const Mesh = mesh.Mesh;

const Sim = sim_model.Sim;
const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;
const allocator = sim_model.allocator;

pub const WheelView = extern struct {
    centre: [3]f32, // body frame, hub at the current travel
    radius: f32,
    steer: f32, // rad about body up
    travel: f32, // m
    spin: f32, // rad/s, > 0 rolls forward
    load: f32, // N, spring force
    slip_angle: f32, // rad
    slip_ratio: f32,
    grounded: bool,
    surface: [4]u8, // material under the hub, "----" off the mesh
};

pub const CarView = extern struct { engine_revolutions: f32, wheels: [4]WheelView };

// a plain triangle list as a level, materials by code from a list of Material (sim/data/materials); no sea level (0)
export fn sim_load_mesh(sim: *Sim, corners: [*]const [3][3]f32, codes: [*]const [4]u8, count: u32, materials_path: [*:0]const u8) bool {
    sim.world.setTrack(loadMesh(corners[0..count], codes[0..count], materials_path) catch return false) catch return false;
    return sim.fitLevel();
}

fn loadMesh(corners: []const [3][3]f32, codes: []const [4]u8, materials_path: [*:0]const u8) !Mesh {
    var files: std.heap.ArenaAllocator = .init(allocator);
    defer files.deinit();
    const materials = try zon.load([]Material, allocator, files.allocator(), std.mem.span(materials_path));
    if (materials.len == 0) return error.NoMaterials;
    const triangles = try allocator.alloc(mesh.Triangle, corners.len);
    defer allocator.free(triangles);
    for (triangles, corners, codes) |*triangle, triangle_corners, code| triangle.* = .fromCorners(.{ triangle_corners[0], triangle_corners[1], triangle_corners[2] }, @intCast(material_model.find(materials, code) orelse 0));
    return Mesh.init(allocator, triangles, materials);
}

export fn view_track_triangle_count(sim: *const Sim) u32 {
    const track = sim.world.track orelse return 0;
    return @intCast(track.triangles.len);
}

// returns the count written
export fn view_track_triangles(sim: *const Sim, corners: [*][3][3]f32, codes: [*][4]u8, limit: u32) u32 {
    const track = sim.world.track orelse return 0;
    const count = @min(limit, track.triangles.len);
    for (track.triangles[0..count], corners[0..count], codes[0..count]) |triangle, *out, *code| {
        for (out, triangle.corners) |*target_corner, corner| target_corner.* = corner;
        code.* = track.materials[triangle.material].code();
    }
    return @intCast(count);
}

export fn view_car(sim: *Sim, out: *CarView) void {
    switch (sim.game) {
        .d3 => |*d3| viewD3(sim, d3.*, out),
        .dr1 => |*dr1| out.* = viewDr1(dr1.state, if (sim.world.track) |*track| track else null),
        .fh => |*fh| out.* = viewFh(fh.parameters, fh.state),
    }
}

// an FH car's top gear; -1 for the others
export fn view_top_gear(sim: *const Sim) i32 {
    return switch (sim.game) {
        .fh => |*fh| @intCast(fh.parameters.gearbox.top),
        else => -1,
    };
}

// the DR1 or FH gearbox's gear: 1..top, 10 reverse, 0 neutral. -1 for D3: its gear is the input's
export fn view_gear(sim: *const Sim) i32 {
    return switch (sim.game) {
        .dr1 => |*dr1| dr1.state.transmission.gear,
        .fh => |*fh| @intCast(fh.state.box.gear),
        .d3 => -1,
    };
}

fn rpm(rate: f32) f32 {
    return rate * 60 / (2 * std.math.pi);
}

fn viewD3(sim: *Sim, state: force.State, out: *CarView) void {
    const body = state.body;
    out.engine_revolutions = rpm(state.engine.rate);
    for (&out.wheels, state.wheels, sim.car.wheels) |*wheel_view, wheel, fitted| {
        const geometry = suspension.geometry(body, fitted, wheel.steer);
        const contact = suspension.contactPoint(geometry, wheel.travel);
        const speed = body_model.pointVelocity(body, contact);
        const longitudinal, const lateral = .{ dot(speed, geometry.longitudinal), dot(speed, geometry.lateral) };
        const rolling = @abs(longitudinal) > 0.5;
        wheel_view.* = .{
            .centre = fitted.rest_position + fitted.spring_axis * splat(wheel.travel),
            .radius = fitted.radius,
            .steer = std.math.asin(wheel.steer),
            .travel = wheel.travel,
            .spin = wheel.spin,
            .load = @max(0, fitted.spring.linear.rate * (wheel.travel - fitted.spring.linear.preload)),
            .slip_angle = if (rolling) std.math.atan2(lateral, @abs(longitudinal)) else 0,
            .slip_ratio = (wheel.spin * fitted.radius - longitudinal) / @max(@abs(longitudinal), 1),
            .grounded = wheel.contact,
            .surface = surfaceUnder(sim, contact, body.axes[1]),
        };
    }
}

fn viewDr1(state: dr1_car.State, track: ?*const Mesh) CarView {
    var out: CarView = .{ .engine_revolutions = rpm(state.engine.rate), .wheels = undefined };
    for (&out.wheels, state.wheels, state.data) |*wheel_view, wheel, data| {
        const V4 = @Vector(4, f32);
        const hub = @as(V4, wheel.rest_position) + @as(V4, data.spring_axis) * @as(V4, @splat(wheel.height)); // the drawn hub (wheel_transform)
        wheel_view.* = .{
            .centre = .{ hub[0], hub[1], hub[2] },
            .radius = wheel.radius,
            .steer = std.math.atan2(wheel.direction[1], wheel.direction[0]), // {z, x}
            .travel = wheel.height,
            .spin = wheel.rotation_rate,
            .load = wheel.upward_force[0],
            .slip_angle = wheel.tyre.slip.angle,
            .slip_ratio = wheel.tyre.slip.ratio,
            .grounded = wheel.contact,
            .surface = if (wheel.contact_surface == dr1_ground.none) "----".* else track.?.materials[wheel.contact_surface].code(),
        };
    }
    return out;
}

fn viewFh(params: fh_car.Params, state: fh_car.State) CarView {
    var out: CarView = .{ .engine_revolutions = rpm(state.engine), .wheels = undefined };
    for (&out.wheels, state.wheels, params.wheels) |*wheel_view, wheel, fitted| {
        const result = wheel.out;
        wheel_view.* = .{
            .centre = .{ fitted.suspension.hub[0], wheel.travel.y, fitted.suspension.hub[2] },
            .radius = fitted.suspension.radius,
            .steer = if (fitted.steered) state.steer.angle else 0,
            .travel = wheel.travel.y - fitted.suspension.hub[1],
            .spin = wheel.spin,
            .load = wheel.load,
            .slip_angle = if (result) |output| output.slip_angle else 0,
            .slip_ratio = if (result) |output| output.slip_ratio else 0,
            .grounded = wheel.travel.contact,
            .surface = if (wheel.material) |material| material.code() else "----".*,
        };
    }
    return out;
}

// a ray along body up through the contact
fn surfaceUnder(sim: *Sim, point: V3, up: V3) [4]u8 {
    const track = sim.world.track orelse return sim.world.plane_material.code();
    const hit = track.raycast(point + up * splat(0.5), point - up * splat(0.5)) orelse return "----".*;
    return hit.material.code();
}
