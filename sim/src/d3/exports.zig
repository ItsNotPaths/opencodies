// (hole diff-exports :tags tools :sev wrong-behavior) out of order: the 0.17 port took the C layout off the structs they pass
// the D3 model function by function, on the loaded car (d3_load_car), for tools/forcediff.py, groundiff.py,
// mathdiff.py and friends
const std = @import("std");
const sim = @import("../sim.zig");
const body_model = @import("../shared/body.zig");
const chassis = @import("../shared/chassis.zig");
const d3math = @import("../shared/d3math.zig");
const ground = @import("../shared/ground.zig");
const material_model = @import("../material.zig");
const vec = @import("../shared/vec.zig");
const aero = @import("aero.zig");
const engine = @import("engine.zig");
const force = @import("force.zig");
const integrate = @import("integrate.zig");
const longitudinal = @import("longitudinal.zig");
const slowdown = @import("slowdown.zig");
const steering = @import("steering.zig");

const car_model = @import("car.zig");
const zon = @import("../zon.zig");
const Car = @import("../car.zig").Car;
const Material = material_model.Material;
const Input = sim.Input;
const State = sim.State;
const Level = @import("../world/level.zig").Level;
const allocator = sim.allocator;

pub const Body = extern struct { mass: f32, inertia: [3]f32 };
pub const Impulse = extern struct { full: [3]f32, weighted: [3]f32 };
pub const Contact = extern struct { point: [3]f32, suspension: Impulse, lateral: Impulse, longitudinal: Impulse, across: Impulse };
pub const Forces = extern struct {
    acceleration: [3]f32,
    angular_acceleration: [3]f32,
    tyre_inertia: [3]f32,
    contacts: [*]const Contact,
    contact_count: u32,
};

const max_contacts = 4; // wheels

fn impulseFromAbi(impulse: Impulse) integrate.Impulse {
    return .{ .full = impulse.full, .weighted = impulse.weighted };
}

export fn body_step(body: *const Body, state: *State, abi_forces: *const Forces, dt: f32) void {
    var contacts: [max_contacts]integrate.Contact = undefined;
    const count = @min(abi_forces.contact_count, max_contacts);
    for (abi_forces.contacts[0..count], contacts[0..count]) |contact, *result| {
        result.* = .{
            .point = contact.point,
            .suspension = impulseFromAbi(contact.suspension),
            .lateral = impulseFromAbi(contact.lateral),
            .longitudinal = impulseFromAbi(contact.longitudinal),
            .across = impulseFromAbi(contact.across),
        };
    }
    const forces: integrate.Forces = .{ .acceleration = abi_forces.acceleration, .angular_acceleration = abi_forces.angular_acceleration, .tyre_inertia = abi_forces.tyre_inertia, .contacts = contacts[0..count] };
    state.* = sim.toAbi(integrate.step(.{ .mass = body.mass, .inertia = body.inertia }, sim.fromAbi(state.*), forces, dt));
}

var car: Car = sim.default_car; // the car the functions below use
var car_file: ?std.heap.ArenaAllocator = null; // holds car when it came from a file

// a car file (sim/data/cars, import/d3.py); false keeps the car
export fn d3_load_car(path: [*:0]const u8) bool {
    var file: std.heap.ArenaAllocator = .init(allocator);
    const loaded = zon.load(Car, allocator, file.allocator(), std.mem.span(path)) catch {
        file.deinit();
        return false;
    };
    if (car_file) |old| old.deinit();
    car = loaded;
    car_file = file;
    return true;
}

export fn sim_longitudinal_step(fit: *const longitudinal.Fit, speed: f32, input: *const Input, dt: f32) f32 {
    return longitudinal.step(longitudinal.of(car, fit.*), input.*, speed, dt);
}

export fn level_create() ?*Level {
    const level = allocator.create(Level) catch return null;
    level.* = .{};
    return level;
}

export fn level_destroy(level: *Level) void {
    level.deinit();
    allocator.destroy(level);
}

export fn level_set_planes(level: *Level, planes: *const [4]ground.Plane) void {
    level.planes = planes.*;
}

// the planes' material: the one material of a file
export fn level_set_plane_material(level: *Level, path: [*:0]const u8) bool {
    var file: std.heap.ArenaAllocator = .init(allocator);
    defer file.deinit();
    const material = zon.load(Material, allocator, file.allocator(), std.mem.span(path)) catch return false;
    level.plane_material = material;
    return true;
}

export fn level_load_track(level: *Level, jpk_path: [*:0]const u8, materials_path: [*:0]const u8) bool {
    level.load(jpk_path, materials_path, .d3) catch return false;
    return true;
}

export fn ground_cast(level: *Level, wheel: u32, from: *const vec.V3, to: *const vec.V3, result: *ground.Hit) bool {
    result.* = level.surface().cast(wheel, from.*, to.*) orelse return false;
    return true;
}

// a Hit's or Contact's material code; Material has Zig's own layout
export fn ground_material_code(material: *const material_model.Material, result: *[4]u8) void {
    result.* = material.code();
}

export fn ground_query(level: *Level, wheel: u32, probe: *const ground.Probe, time: f32, speed: f32, result: *ground.Contact) void {
    result.* = ground.query(car_model.groundWheel(car, wheel), car.bumps.?, level.surface(), wheel, probe.*, time, speed);
}

export fn force_step(state: *force.State, input: *const Input, level: *Level, dt: f32) void {
    force.step(car, state, input.*, level.surface(), dt);
}

export fn force_draw_wheels(state: *force.State) void {
    force.drawWheels(car, state);
}

export fn chassis_step(state: *force.State, level: *Level, dt: f32) void {
    if (car.hull) |hull| level.collide(car.rigid(), hull, &state.body, dt);
}

pub const Contact3 = extern struct { point: [3]f32, normal: [3]f32, depth: f32 };

export fn chassis_contacts(state: *const force.State, level: *Level, result: [*]Contact3, limit: u32) u32 {
    const track = if (level.track) |*loaded| loaded else return 0;
    var found: [256]chassis.Contact = undefined;
    const contacts = chassis.collide(car.hull.?, state.body, track, &found);
    const count = @min(contacts.len, limit);
    for (contacts[0..count], result[0..count]) |contact, *entry| entry.* = .{ .point = contact.point, .normal = contact.normal, .depth = contact.depth };
    return @intCast(count);
}

export fn force_anchor(state: *force.State, dt: f32) void {
    force.anchor(car, state, dt);
}

export fn force_steer(wheels: *[4]force.Wheel, steer: f32, speed: f32, dt: f32) void {
    steering.update(car, wheels, steer, speed, dt);
}

export fn force_aero(state: *body_model.State, wheels: *const [4]force.Wheel, dt: f32) void {
    aero.apply(car, state, wheels.*, dt);
}

export fn force_react(state: *body_model.State, engine_state: *force.Engine, wheels: *const [4]force.Wheel) void {
    engine.react(car, state, engine_state, wheels.*);
}

export fn force_engine_torque(rate: f32, throttle: f32, rolling_back: bool) f32 {
    return engine.torque(car, rate, throttle, rolling_back);
}

export fn force_setup(state: *force.State, moved: *const body_model.State, input: *const Input, level: *Level, speed: f32, substep_length: f32, dt: f32, result: *force.Step) void {
    result.* = force.setup(car, state, moved.*, input.*, level.surface(), speed, substep_length, dt);
}

export fn force_slowdown(state: *force.State, surfaces: *const [4]material_model.Slowdown, arms: *const [4]vec.V3, speed: f32, dt: f32) void {
    slowdown.apply(car, state, surfaces.*, arms.*, speed, dt);
}

export fn force_rows(state: *const body_model.State, step_state: *force.Step) void {
    force.couple(car, state.*, &step_state.wheels);
}

export fn force_substep(step_state: *force.Step, substep_length: f32, fraction: f32) void {
    force.substep(car, step_state, substep_length, fraction);
}

export fn d3_sin(value: f32) f32 {
    return d3math.sin(value);
}

export fn d3_cos(value: f32) f32 {
    return d3math.cos(value);
}

export fn d3_pow(base: f32, exponent: f32) f32 {
    return d3math.pow(base, exponent);
}

export fn d3_rotation(axis: *const [3]f32, angle: f32, result: *[3][3]f32) void {
    const matrix = vec.rotation(axis.*, angle);
    for (result, matrix) |*out_row, row| out_row.* = row;
}
