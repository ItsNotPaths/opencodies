// (hole diff-exports) out of order: the 0.17 port took the C layout off the structs they pass; the tools are not here
// the DR1 model function by function, for tools/dr1/fndiff.py
const std = @import("std");
const aero_model = @import("aero.zig");
const car_model = @import("car.zig");
const controls = @import("controls.zig");
const body_model = @import("body.zig");
const drivetrain_model = @import("drivetrain.zig");
const engine_model = @import("engine.zig");
const ground_model = @import("ground.zig");
const mesh = @import("../shared/mesh.zig");
const sim_root = @import("../sim.zig");
const softness = @import("softness.zig");
const world = @import("world.zig");
const chassis = @import("../shared/chassis.zig");
const spec = @import("spec.zig");
const suspension = @import("suspension.zig");
const tyre_model = @import("tyre.zig");
const wheel_model = @import("wheel.zig");
const wiper_model = @import("wiper.zig");
const Material = @import("../material.zig").Material;

export fn dr1_tyre_load_graph(graph: *const tyre_model.Graph, exponent: f32, load_ratio: f32, out: *tyre_model.LoadGraph) void {
    out.* = tyre_model.loadGraph(graph.*, exponent, load_ratio);
}

export fn dr1_tyre_sample(graph: *const tyre_model.LoadGraph, slip: f32) f32 {
    return tyre_model.sample(graph.*, slip);
}

export fn dr1_tyre_ellipse(set: *const tyre_model.GraphSet, surface: u32, slip: *const tyre_model.Slip, load_ratio: f32, camber: f32, out: *tyre_model.Forces) void {
    out.* = tyre_model.ellipse(set.*, surface, slip.*, load_ratio, camber);
}

export fn dr1_tyre_similarity(set: *const tyre_model.GraphSet, surface: u32, slip: *const tyre_model.Slip, legacy: bool, load_ratio: f32, camber: f32, out: *tyre_model.Forces) void {
    out.* = tyre_model.similarity(set.*, surface, slip.*, legacy, load_ratio, camber);
}

export fn dr1_tyre_set_slip_ratio(tyre: *tyre_model.Tyre, wheel_forward: f32, patch_forward: f32, patch_side: f32) void {
    tyre.setSlipRatio(wheel_forward, patch_forward, patch_side);
}

export fn dr1_tyre_set_slip_angle(tyre: *tyre_model.Tyre, wheel_forward: f32, wheel_side: f32) void {
    tyre.setSlipAngle(wheel_forward, wheel_side);
}

export fn dr1_tyre_peak_slip_ratio(tyre: *const tyre_model.Tyre, load: f32) f32 {
    return tyre.peakSlipRatio(load);
}

export fn dr1_tyre_peak_slip_angle(tyre: *const tyre_model.Tyre, load: f32) f32 {
    return tyre.peakSlipAngle(load);
}

export fn dr1_tyre_skid_slip_ratio(tyre: *const tyre_model.Tyre, min_speed: f32) f32 {
    return tyre.skidSlipRatio(min_speed);
}

export fn dr1_tyre_skid_slip_angle(tyre: *const tyre_model.Tyre, min_speed: f32) f32 {
    return tyre.skidSlipAngle(min_speed);
}

export fn dr1_tyre_set_skidding(tyre: *tyre_model.Tyre, wheel_forward: f32, patch_forward_relative: f32, load: f32) void {
    tyre.setSkidding(wheel_forward, patch_forward_relative, load);
}

export fn dr1_tyre_slip_direction(wheel_forward: f32, patch_forward_relative: f32, patch_side_relative: f32, out: *[2]f32) void {
    out.* = tyre_model.slipDirection(wheel_forward, patch_forward_relative, patch_side_relative);
}

export fn dr1_point_velocity(body: *const body_model.Body, point: *const [4]f32, out: *[4]f32) void {
    out.* = body_model.pointVelocity(body.*, point.*);
}

export fn dr1_update_abs(abs: *suspension.Abs, assists: *const suspension.Assists, rotating_forwards: bool, speed_proportional: bool, forward_force: f32, abs_limit: f32, tyre: *const tyre_model.Tyre, load_multiple: f32, handbrake_wheel: bool, braking_torque: f32) void {
    suspension.updateAbs(abs, assists.*, rotating_forwards, speed_proportional, forward_force, abs_limit, tyre.*, load_multiple, handbrake_wheel, braking_torque);
}

export fn dr1_gravel(sim: *const suspension.Surface, sinking: *const suspension.Sinking, tyre: *const tyre_model.Tyre, ground_impulse: f32, out: *suspension.SurfaceForce) void {
    out.* = suspension.gravel(sim.*, sinking.*, tyre.*, ground_impulse);
}

export fn dr1_tyre_impulses(system: *suspension.System, car: *const suspension.Car, data: *[4]suspension.WheelData, wheels: *[4]suspension.Wheel, dt: f32, ground_impulse: *[4]f32, grip: *const [4]f32, out: *suspension.Impulses) void {
    out.* = suspension.tyreImpulses(system, car.*, data, wheels, dt, ground_impulse, grip.*);
}

export fn dr1_ground_impulses(system: *const suspension.System, mass: f32, data: *[4]suspension.WheelData, wheels: *const [4]suspension.Wheel, dt: f32, out: *[4]f32) void {
    out.* = suspension.groundImpulses(system.*, mass, data, wheels.*, dt);
}

export fn dr1_load_impulses(system: *const suspension.System, springs: *const suspension.Springs, data: *const [4]suspension.WheelData, wheels: *const [4]suspension.Wheel, dt: f32, out: *[4]f32) void {
    suspension.loadImpulses(system.*, springs.*, data.*, wheels.*, dt, out);
}

export fn dr1_engine_update(engine: *engine_model.Engine, car: *const engine_model.Motion, dt: f32, clutch: f32, external_pressure: f32) f32 {
    return engine_model.update(engine, car.*, dt, clutch, external_pressure);
}

export fn dr1_wheel_position(system: *const suspension.System, body: *const body_model.RigidBody, wheel_data: *suspension.WheelData, wheel: *const suspension.Wheel) void {
    suspension.wheelPosition(system.*, body.*, wheel_data, wheel.*);
}

export fn dr1_force_response_tables(system: *suspension.System, body: *const body_model.RigidBody, data: *[4]suspension.WheelData, wheels: *const [4]suspension.Wheel) void {
    suspension.forceResponseTables(system, body.*, data, wheels.*);
}

export fn dr1_drivetrain_integrate(drivetrain: *drivetrain_model.Drivetrain, car: *drivetrain_model.CarSide, engine_torque: f32, substep: f32, copy: bool) void {
    drivetrain_model.integrate(drivetrain, car, engine_torque, substep);
    if (copy) drivetrain_model.copyBack(drivetrain, car);
}

export fn dr1_rigid_integrate(body: *body_model.RigidBody, dt: f32) void {
    body_model.integrate(body, dt);
}

export fn dr1_sin_cos(angle: f32, out: *[2]f32) void {
    out.* = body_model.sinCos(angle);
}

export fn dr1_aero(aero: *const aero_model.Aero, body: *body_model.RigidBody) void {
    aero_model.update(aero.*, body);
}

export fn dr1_copy_state_back(system: *const suspension.System, body: *body_model.RigidBody, data: *[4]suspension.WheelData, wheels: *[4]suspension.Wheel, roll_centre: *const [2][3]f32, dt: f32) void {
    suspension.copyStateBack(system.*, body, data, wheels, roll_centre.*, dt);
}

export fn dr1_sub_setup(system: *suspension.System, body: *body_model.RigidBody, start: *const suspension.Frame, data: *[4]suspension.WheelData, wheels: *[4]suspension.Wheel, dt: f32, ground: *const ground_model.Ground) void {
    suspension.subSetup(system, body, start.*, data, wheels, dt, ground.*);
}

export fn dr1_setup_for_frame(system: *suspension.System, body: *body_model.RigidBody, frames: *const [2]suspension.Frame, tyre_burst: *const [4]bool, data: *[4]suspension.WheelData, wheels: *[4]suspension.Wheel, dt: f32, ground: *const ground_model.Ground) void {
    suspension.setupForFrame(system, body, frames[0], frames[1], tyre_burst.*, data, wheels, dt, ground.*);
}

export fn dr1_sub_update(system: *suspension.System, car: *const suspension.Car, springs: *const suspension.Springs, traction: *const suspension.Traction, data: *[4]suspension.WheelData, wheels: *[4]suspension.Wheel, drivetrain: *drivetrain_model.Drivetrain, side: *drivetrain_model.CarSide, dt: f32, grip: *const [4]f32, engine_torque: f32) void {
    suspension.subUpdate(system, car.*, springs.*, traction.*, data, wheels, drivetrain, side, dt, grip.*, engine_torque);
}

export fn dr1_update(system: *suspension.System, vehicle: *const suspension.Vehicle, data: *[4]suspension.WheelData, wheels: *[4]suspension.Wheel, dt: f32, ground: *const ground_model.Ground) void {
    suspension.update(system, vehicle.*, data, wheels, dt, ground.*);
}

export fn dr1_height_checks(ground: *const ground_model.Ground, system: *suspension.System, body: *const body_model.RigidBody, data: *[4]suspension.WheelData, wheels: *[4]suspension.Wheel, end_frame: bool, dt: f32) void {
    ground_model.doHeightChecks(ground.*, system, body.*, data, wheels, end_frame, dt);
}

export fn dr1_precalculate(wheels: *const [4]suspension.Wheel, count: u32, rows: *const [4][4]f32, out: *wheel_model.Solver) void {
    wheel_model.precalculate(out, wheels[0..count], rows.*);
}

export fn dr1_patch_points(wheel: *suspension.Wheel, solver: *const wheel_model.Solver, wheel_index: u32, position: *const [4]f32, dt: f32) void {
    wheel_model.patchPoints(wheel, solver.*, wheel_index, position.*, dt);
}

export fn dr1_temperature(wheel: *suspension.Wheel, heat_model: *const wheel_model.Heat, rows: *const [4][4]f32, dt: f32) void {
    wheel_model.temperature(wheel, heat_model.*, rows.*, dt);
}

// contact: wear multiple, dirt buildup (as 0 or 1); null off the ground
export fn dr1_suspension_new(wheel: *suspension.Wheel, contact: ?*const [2]f32, wear: *const wheel_model.Wear, speed: f32, heat_model: *const wheel_model.Heat, rows: *const [4][4]f32, dt: f32, wear_rate: f32) bool {
    const surface_contact: ?wheel_model.Contact = if (contact) |pair| .{ .wear_multiple = pair[0], .dirt_buildup = pair[1] != 0 } else null;
    return wheel_model.suspensionNew(wheel, surface_contact, wear.*, speed, heat_model.*, rows.*, dt, wear_rate);
}

export fn dr1_brake_temperatures(wheels: *[4]suspension.Wheel, count: u32, inverse_mass: f32, speed: f32, brake: f32, dt: f32) void {
    wheel_model.brakeTemperatures(wheels[0..count], inverse_mass, speed, brake, dt);
}

export fn dr1_wiper(wiper: *wiper_model.Wiper, random: *u32, dt: f32, speed: f32) void {
    wiper_model.update(wiper, random, dt, speed);
}

export fn dr1_update_all(state: *car_model.State, dt: f32, ground: *const ground_model.Ground) void {
    car_model.updateAll(state, dt, ground.*);
}

export fn dr1_frame(state: *car_model.State, dt: f32, ground: *const ground_model.Ground) void {
    car_model.frame(state, dt, ground.*);
}

export fn dr1_orthonormal(rows: *[4][4]f32) void {
    rows.* = body_model.orthonormal(rows.*);
}

// the parts of updateAll the game calls as functions: 0 updateControls, 1 updateSteeringSystem, 2 updateAutoClutch,
// 3 updateRevMatching, 4 updateGearbox, 5 updateAutoGearbox (arg: advise), 6 updateGearChange (arg: the gear),
// 7 updateSuspensionAndIntegration, 8 updateSurfaceEffects
export fn dr1_car_part(which: u32, state: *car_model.State, dt: f32, ground: *const ground_model.Ground, arg: i32) void {
    switch (which) {
        0 => controls.update(state, dt),
        1 => controls.steeringSystem(state, dt),
        2 => controls.autoClutch(state, dt),
        3 => controls.revMatching(state),
        4 => controls.gearbox(state, dt),
        5 => controls.autoGearbox(state, dt, arg != 0),
        6 => controls.gearChange(state, arg),
        7 => car_model.suspensionAndIntegration(state, dt, ground.*),
        8 => car_model.surfaceEffects(state, dt, ground.*),
        else => {},
    }
    car_model.syncSide(state);
}

export fn dr1_slow_down(state: *car_model.State, dt: f32, blend: f32, params: *const [4]ground_model.Slowdown, has: *const [4]bool) void {
    var slowdowns: car_model.Slowdowns = undefined;
    for (&slowdowns, params, has) |*target, parameter, present| target.* = if (present) parameter else null;
    car_model.slowDown(state, dt, blend, slowdowns);
    car_model.syncSide(state);
}

// the track a Sim loaded (sim_load_dr1_track), and its material codes
export fn dr1_track(sim: *const sim_root.Sim) ?*const mesh.Mesh {
    return if (sim.world.track) |*track| track else null;
}

export fn dr1_track_codes(track: *const mesh.Mesh, out: [*][4]u8, limit: u32) u32 {
    const count = @min(track.materials.len, limit);
    for (track.materials[0..count], out[0..count]) |material, *code| code.* = material.code();
    return @intCast(track.materials.len);
}

export fn dr1_gather(track: *const mesh.Mesh, low: *const [4]f32, high: *const [4]f32, out: *[100]ground_model.Triangle) u32 {
    var cache: ground_model.Cache = .{};
    ground_model.gather(track, low.*, high.*, &cache);
    @memcpy(out[0..cache.count], cache.items());
    return @intCast(cache.count);
}

export fn dr1_ray_cast(triangles: [*]const ground_model.Triangle, count: u32, start: *const [4]f32, end: *const [4]f32, out: *ground_model.Hit) bool {
    out.* = ground_model.rayCast(triangles[0..count], start.*, end.*) orelse return false;
    return true;
}

export fn dr1_box_overlaps(center: *const [4]f32, half: *const [4]f32, triangle: *const [3][4]f32) bool {
    return ground_model.boxOverlaps(center.*, half.*, .{ triangle[0], triangle[1], triangle[2] });
}

// size: Wheel radius, max_radius, width, critical_cos
export fn dr1_ellipsoid(triangles: [*]const ground_model.Triangle, count: u32, materials: [*]const ground_model.Material, size: *const [4]f32, center: *const [4]f32, side: *const [4]f32, axis: *const [4]f32, out: *ground_model.Push) void {
    var wheel = std.mem.zeroes(suspension.Wheel);
    wheel.radius, wheel.maximum_radius, wheel.width, wheel.critical_cosine = size.*;
    out.* = ground_model.ellipsoid(triangles[0..count], materials, wheel, center.*, side.*, axis.*);
}

export fn dr1_bump_offset(material: *const ground_model.Material, position: *const [4]f32, scale: f32) f32 {
    return ground_model.bumpOffset(material.*, position.*, scale);
}

export fn dr1_velocity_at(body: *const body_model.RigidBody, offset: *const [4]f32, out: *[4]f32) void {
    out.* = ground_model.velocityAt(body.*, offset.*);
}

export fn dr1_set_active_surface(tyre: *tyre_model.Tyre, target: *tyre_model.GraphSet, rate: *tyre_model.GraphSet, compound: [*]const tyre_model.SubTyre, count: u32, surface: u32) void {
    tyre_model.setActiveSurface(tyre, target, rate, compound[0..count], surface);
}

// spec.zig for tools/dr1/specdiff.py: init(specOf(s)) at s's pose, sea level and damage
export fn dr1_spec_round_trip(state: *const car_model.State, ground: *const ground_model.Ground, out: *car_model.State) void {
    out.* = spec.init(spec.specOf(state.*, ground.*), state.body.rows, state.sea_level_raw, spec.damageOf(state.*));
}

// specOf(s) and the materials as the car and material files
export fn dr1_spec_save(state: *const car_model.State, ground: *const ground_model.Ground, materials: [*]const ground_model.Material, count: u32, car_path: [*:0]const u8, materials_path: [*:0]const u8) bool {
    spec.save(std.mem.span(car_path), spec.specOf(state.*, ground.*)) catch return false;
    const neutral = sim_root.allocator.alloc(Material, count) catch return false;
    defer sim_root.allocator.free(neutral);
    for (neutral, materials[0..count]) |*record, material| record.* = spec.materialOf(material);
    spec.save(std.mem.span(materials_path), neutral) catch return false;
    return true;
}

// all of a materials file as the step's materials (spec.groundMaterial); returns the count, writes up to cap
export fn dr1_spec_load_materials(path: [*:0]const u8, out: [*]ground_model.Material, limit: u32) u32 {
    const allocator = sim_root.allocator;
    var file: std.heap.ArenaAllocator = .init(allocator);
    defer file.deinit();
    const all = spec.load([]Material, allocator, file.allocator(), std.mem.span(path)) catch return 0;
    const count = @min(all.len, limit);
    for (all[0..count], out[0..count]) |material, *ground_material| ground_material.* = spec.groundMaterial(material);
    return @intCast(all.len);
}

// the car and the track's materials from the files, kept until the next load
const Loaded = struct { files: std.heap.ArenaAllocator, car: @import("../car.zig").Car, materials: []ground_model.Material };
var loaded: ?Loaded = null;

export fn dr1_spec_load(car_path: [*:0]const u8, materials_path: [*:0]const u8, track: *const mesh.Mesh) bool {
    if (loaded) |previous| previous.files.deinit();
    loaded = specLoad(car_path, materials_path, track) catch null;
    return loaded != null;
}

fn specLoad(car_path: [*:0]const u8, materials_path: [*:0]const u8, track: *const mesh.Mesh) !Loaded {
    const allocator = sim_root.allocator;
    var files: std.heap.ArenaAllocator = .init(allocator);
    errdefer files.deinit();
    const arena_allocator = files.allocator();
    const car = try spec.load(@import("../car.zig").Car, allocator, arena_allocator, std.mem.span(car_path));
    const all = try spec.load([]Material, allocator, arena_allocator, std.mem.span(materials_path));
    return .{ .files = files, .car = car, .materials = try spec.trackMaterials(arena_allocator, track, all) };
}

export fn dr1_spec_init(from: *const car_model.State, out: *car_model.State) void {
    out.* = spec.init(loaded.?.car, from.body.rows, from.sea_level_raw, spec.damageOf(from.*));
}

export fn dr1_spec_apply(state: *car_model.State) void {
    spec.apply(loaded.?.car, state);
}

export fn dr1_spec_ground(state: *const car_model.State, track: *const mesh.Mesh, out: *ground_model.Ground) void {
    out.* = spec.groundOf(loaded.?.car, state.*, track, loaded.?.materials.ptr);
}

// struct sizes, so the tools' ctypes mirrors can check they match
export fn dr1_size(which: u32) usize {
    return switch (which) {
        0 => @sizeOf(suspension.WheelData),
        1 => @sizeOf(suspension.Wheel),
        2 => @sizeOf(suspension.System),
        3 => @sizeOf(tyre_model.Tyre),
        4 => @sizeOf(body_model.RigidBody),
        5 => @sizeOf(drivetrain_model.Drivetrain),
        6 => @sizeOf(engine_model.Engine),
        7 => @sizeOf(aero_model.Aero),
        8 => @sizeOf(suspension.Vehicle),
        9 => @sizeOf(ground_model.Ground),
        10 => @sizeOf(ground_model.Material),
        11 => @sizeOf(ground_model.Triangle),
        12 => @sizeOf(ground_model.Push),
        13 => @sizeOf(car_model.State),
        else => 0,
    };
}

// table: the n entries of Hull.impact_softness
export fn dr1_speed_scale(table: [*]const f32, count: u32, speed: f32) f32 {
    return softness.speedScale(table[0..count], speed);
}

// out[0] the impulse per metre; out[1] the directional one, left alone when false is returned
export fn dr1_absorbed(mass: f32, points: [*]const softness.Point, count: u32, cube: f32, position: *const [4]f32, direction: *const [4]f32, reach: f32, out: *[2]f32) bool {
    const result = softness.absorbed(mass, points[0..count], cube, position.*, direction.*, reach);
    out[0] = result.all;
    out[1] = result.directional orelse return false;
    return true;
}

export fn dr1_integrate_in_world(pose: *body_model.WorldPose, dt: f32) void {
    body_model.integrateInWorld(pose, dt);
}

// the physics world after car.frame for the loaded car (dr1_spec_load); start: the pose before car.frame
export fn dr1_world_step(state: *car_model.State, start: *const [4][4]f32, track: *const mesh.Mesh, dt: f32) void {
    world.step(loaded.?.car, state, start.*, track, dt);
}

// the loaded car's hull against the track from an integrated world pose; false: the car has no hull
export fn dr1_body_contacts(pose: *body_model.WorldPose, track: *const mesh.Mesh, dt: f32) bool {
    const car = loaded.?.car;
    world.collide(car.rigid(), car.hull orelse return false, pose, track, dt);
    return true;
}

// the car file with a hull: n pieces, counts[i] corners each (body frame, xyz), one after the other; the impact
// softness table (impact_n entries, none if 0)
export fn dr1_car_set_hull(car_path: [*:0]const u8, corners: [*]const [3]f32, counts: [*]const u32, count: u32, margin: f32, friction: f32, softness_value: f32, impact: [*]const f32, impact_count: u32) bool {
    const allocator = sim_root.allocator;
    var arena: std.heap.ArenaAllocator = .init(allocator);
    defer arena.deinit();
    const arena_allocator = arena.allocator();
    var car = spec.load(@import("../car.zig").Car, allocator, arena_allocator, std.mem.span(car_path)) catch return false;
    const pieces = arena_allocator.alloc(chassis.Piece, count) catch return false;
    var offset: usize = 0;
    for (pieces, counts[0..count]) |*slot, corner_count| {
        const piece = arena_allocator.alloc(@import("../shared/vec.zig").V3, corner_count) catch return false;
        for (piece, corners[offset..][0..corner_count]) |*target, source| target.* = source;
        slot.* = piece;
        offset += corner_count;
    }
    car.hull = .{ .pieces = pieces, .margin = margin, .friction = friction, .softness = softness_value, .impact_softness = if (impact_count > 0) impact[0..impact_count] else null };
    spec.save(std.mem.span(car_path), car) catch return false;
    return true;
}

pub const BodyContact = extern struct { point: [3]f32, normal: [3]f32, depth: f32, piece: u32 };

// the contacts world.collide would solve, for the tools
export fn dr1_body_contact_list(pose: *const body_model.WorldPose, track: *const mesh.Mesh, out: [*]BodyContact, limit: u32) u32 {
    const hull = loaded.?.car.hull orelse return 0;
    const rows = pose.rows;
    const shared_state: @import("../shared/body.zig").State = .{ .position = .{ rows[3][0], rows[3][1], rows[3][2] }, .axes = .{ .{ rows[0][0], rows[0][1], rows[0][2] }, .{ rows[1][0], rows[1][1], rows[1][2] }, .{ rows[2][0], rows[2][1], rows[2][2] } }, .velocity = @splat(0), .angular_velocity = @splat(0) };
    var found: [256]chassis.Contact = undefined;
    const contacts = chassis.collide(hull, shared_state, track, &found);
    const count = @min(contacts.len, limit);
    for (contacts[0..count], out[0..count]) |contact, *target| target.* = .{ .point = contact.point, .normal = contact.normal, .depth = contact.depth, .piece = contact.piece };
    return @intCast(count);
}
