// The world in the C ABI (world.zig). Every export checks its pointers and slots; false: nothing changed
const std = @import("std");
const sim_model = @import("../sim.zig");
const zon = @import("../zon.zig");
const Car = @import("../car.zig").Car;
const body_model = @import("../shared/body.zig");
const chassis = @import("../shared/chassis.zig");
const vec = @import("../shared/vec.zig");
const V3 = vec.V3;
const mesh_model = @import("../shared/mesh.zig");
const contact = @import("contact.zig");
const Material = @import("../material.zig").Material;
const solver = @import("solver.zig");
const world_model = @import("world.zig");

const World = world_model.World;
const max_loose = world_model.max_loose;
const allocator = sim_model.allocator;

// a world of slot_count open slots, its own count: 16 for D3, 64 for RBR. null: 0 or past world max_slot_count, or no
// memory
pub export fn world_create(slot_count: u32) ?*World {
    if (slot_count == 0 or slot_count > world_model.max_slot_count) return null;
    const world = allocator.create(World) catch return null;
    world.* = World.init(slot_count) catch {
        allocator.destroy(world);
        return null;
    };
    return world;
}

pub export fn world_destroy(world: ?*World) void {
    const target = world orelse return;
    target.deinit();
    allocator.destroy(target);
}

pub export fn world_slots(world: ?*const World, count: ?*u32) bool {
    const target = world orelse return false;
    const written = count orelse return false;
    written.* = @intCast(target.slots.len);
    return true;
}

pub export fn world_loose_places() u32 {
    return max_loose;
}

// a free body as C gives it: its hull in convex pieces, each its corners in the body frame (left, back, up)
pub const FreeBody = extern struct {
    mass: f32, // kg
    inertia: [3]f32, // body frame diagonal, kg m^2
    margin: f32, // m the shape reaches past its corners
    friction: f32,
    softness: f32, // N s/m: the normal impulse per m of depth a track contact may give
    crush_speed: f32 = chassis.default_crush_speed, // m/s closing past which it gives way and slides; infinite: rigid
    pieces: ?[*]const Piece,
    piece_count: u32,
};

pub const Piece = extern struct { corners: ?[*]const [3]f32, corner_count: u32 };

// the body copied into its own memory, at the pose with its motion; null: a null pointer, past contact.max_corners in
// all, or a value that would break a step
fn placeFree(given: ?*const FreeBody, pose: ?*const sim_model.State) ?world_model.Free {
    const body = given orelse return null;
    const start = pose orelse return null;
    if (!sim_model.validState(start.*)) return null;
    var files: std.heap.ArenaAllocator = .init(allocator);
    const free_body = copyBody(body.*, files.allocator()) catch {
        files.deinit();
        return null;
    };
    return .{ .body = free_body, .state = sim_model.fromAbi(start.*), .files = files };
}

fn copyBody(given: FreeBody, arena: std.mem.Allocator) !world_model.FreeBody {
    if (given.piece_count == 0 or given.piece_count > contact.max_corners) return error.InvalidBody;
    const given_pieces = (given.pieces orelse return error.InvalidBody)[0..given.piece_count];
    var corner_total: usize = 0;
    for (given_pieces) |piece| {
        if (piece.corners == null) return error.InvalidBody;
        corner_total += piece.corner_count;
        if (corner_total > contact.max_corners) return error.InvalidBody;
    }
    const pieces = try arena.alloc(chassis.Piece, given_pieces.len);
    for (pieces, given_pieces) |*piece, given_piece| {
        const corners = try arena.alloc(V3, given_piece.corner_count);
        for (corners, given_piece.corners.?[0..given_piece.corner_count]) |*corner, value| corner.* = value;
        piece.* = corners;
    }
    const free_body: world_model.FreeBody = .{
        .mass = given.mass,
        .inertia = given.inertia,
        .hull = .{ .pieces = pieces, .margin = given.margin, .friction = given.friction, .softness = given.softness, .crush_speed = given.crush_speed },
    };
    const positive = given.mass > 0 and std.math.isFinite(given.mass) and for (given.inertia) |value| {
        if (!(value > 0 and std.math.isFinite(value))) break false;
    } else true;
    if (!positive or !contact.validHull(free_body.hull)) return error.InvalidBody;
    return free_body;
}

// a solid body at the pose, in an open slot: it pushes the cars and is in the snapshot
pub export fn world_add_body(world: ?*World, slot: u32, body: ?*const FreeBody, pose: ?*const sim_model.State) bool {
    const target = world orelse return false;
    if (slot >= target.slots.len or target.slots[slot] != .open) return false;
    target.addFree(slot, placeFree(body, pose) orelse return false);
    return true;
}

// a car its host steps, at the pose, in an open slot. Each step, as a solid body's: the host steps its vehicle up to
// its new velocity and sets its state (world_set_hosted_state); world_step solves its contacts, the level's and the
// other bodies', as a car's; the host reads the state back and moves it
pub export fn world_add_hosted_car(world: ?*World, slot: u32, body: ?*const FreeBody, pose: ?*const sim_model.State) bool {
    const target = world orelse return false;
    if (slot >= target.slots.len or target.slots[slot] != .open) return false;
    target.addHosted(slot, placeFree(body, pose) orelse return false);
    return true;
}

// a hosted car's state after its host's step. false: not a hosted car's slot, or a state that would break a step
pub export fn world_set_hosted_state(world: ?*World, slot: u32, state: ?*const sim_model.State) bool {
    const target = world orelse return false;
    const given = state orelse return false;
    if (slot >= target.slots.len or target.slots[slot] != .hosted or !sim_model.validState(given.*)) return false;
    target.slots[slot].hosted.state = sim_model.fromAbi(given.*);
    return true;
}

// a loose body at the pose, in an open place: the solid ones push it, it never pushes them, it is not in
// the snapshot, and world_step_loose steps it
pub export fn world_add_loose_body(world: ?*World, index: u32, body: ?*const FreeBody, pose: ?*const sim_model.State) bool {
    const target = world orelse return false;
    if (index >= max_loose or target.loose[index] != null) return false;
    target.addLoose(index, placeFree(body, pose) orelse return false);
    return true;
}

// false: no loose body in the place
pub export fn world_remove_loose_body(world: ?*World, index: u32) bool {
    const target = world orelse return false;
    if (index >= max_loose or target.loose[index] == null) return false;
    target.removeLoose(index);
    return true;
}

// a D3 level: its track.jpk and its materials (import/d3.py: <out>/d3/materials.zon); the DR1 cars fit to it
pub export fn world_load_track(world: ?*World, jpk_path: ?[*:0]const u8, materials_path: ?[*:0]const u8) bool {
    const target = world orelse return false;
    target.loadTrack(jpk_path orelse return false, materials_path orelse return false) catch return false;
    return true;
}

pub const max_level_triangles = 1 << 22;
pub const max_level_surfaces = 1 << 16; // a triangle's material is a u16
pub const max_level_cells = 1 << 24; // the triangles' grid cells, summed: a level's memory
pub const max_level_extent = 1e6; // m, a corner's farthest from the origin on any axis

pub const LevelTriangle = extern struct { corners: [3][3]f32, surface: u32 }; // surface: into the surfaces given with it
pub const LevelSurface = extern struct { friction: f32, softness: f32 }; // softness N s/m; infinite: rigid

// a level handed over as triangles, each with the surface a hull meets on it, as rb-rowser's ground and fixed props.
// Its game's wheels read their own surfaces: there are no materials for the D3 and DR1 wheels. false and nothing
// changed: a null pointer; no triangles or surfaces, or too many; a corner not finite or past max_level_extent; a
// triangle with no area; a surface past the surfaces; a friction not finite or negative; a softness not over 0;
// more than max_level_cells grid cells; a D3 or DR1 car in a slot
pub export fn world_set_triangles(world: ?*World, triangles: ?[*]const LevelTriangle, count: u32, surfaces: ?[*]const LevelSurface, surface_count: u32) bool {
    const target = world orelse return false;
    const given = (triangles orelse return false)[0..count];
    const given_surfaces = (surfaces orelse return false)[0..surface_count];
    if (count == 0 or count > max_level_triangles or surface_count == 0 or surface_count > max_level_surfaces) return false;
    const own_surfaces = allocator.alloc(contact.Surface, surface_count) catch return false;
    defer allocator.free(own_surfaces);
    for (given_surfaces, own_surfaces) |surface, *own| {
        if (!(std.math.isFinite(surface.friction) and surface.friction >= 0 and surface.softness > 0)) return false; // NaN fails
        own.* = .{ .friction = surface.friction, .softness = surface.softness };
    }
    const own_triangles = allocator.alloc(mesh_model.Triangle, count) catch return false;
    defer allocator.free(own_triangles);
    var cells: u64 = 0;
    for (given, own_triangles) |triangle, *own| {
        if (triangle.surface >= surface_count) return false;
        var corners: [3]V3 = undefined;
        for (triangle.corners, &corners) |corner, *out| {
            for (corner) |value| if (!(@abs(value) <= max_level_extent)) return false; // NaN fails
            out.* = corner;
        }
        const area = vec.cross(corners[1] - corners[0], corners[2] - corners[0]);
        if (!(vec.dot(area, area) > 0)) return false;
        own.* = .fromCorners(corners, @intCast(triangle.surface));
        cells += own.cellCount();
        if (cells > max_level_cells) return false;
    }
    target.setTriangles(own_triangles, own_surfaces) catch return false;
    return true;
}

pub const max_cast_length = 1000; // m: a cast walks the grid cells under it

pub const CastOn = enum(u32) { level = 0, slot = 1, prop = 2 };

// a face a cast found; on: CastOn; index: the level's triangle, the slot or the prop; velocity: the face's at point
pub const WorldCast = extern struct { fraction: f32, point: [3]f32, normal: [3]f32, velocity: [3]f32, on: u32, index: u32 };

// the nearest face along from -> to: the level's triangles, the slots' bodies and the sleeping props; loose bodies
// are never ground. found false: no face. false: a null pointer, a point not finite, a cast longer than
// max_cast_length
pub export fn world_cast(world: ?*World, from: ?*const [3]f32, to: ?*const [3]f32, out: ?*WorldCast, found: ?*bool) bool {
    const target = world orelse return false;
    return castFor(target, .any, from orelse return false, to orelse return false, out orelse return false, found orelse return false);
}

// world_cast for the wheels of the car or body in slot: its own body is not its ground, and it stands only on the
// kinds it meets. false also: a slot out of range or open
pub export fn world_cast_for_slot(world: ?*World, slot: u32, from: ?*const [3]f32, to: ?*const [3]f32, out: ?*WorldCast, found: ?*bool) bool {
    const target = world orelse return false;
    if (slot >= target.slots.len or target.slots[slot] == .open) return false;
    return castFor(target, .{ .slot = slot }, from orelse return false, to orelse return false, out orelse return false, found orelse return false);
}

fn castFor(world: *World, caster: world_model.Caster, from: *const [3]f32, to: *const [3]f32, out: *WorldCast, found: *bool) bool {
    const start: V3 = from.*;
    const end: V3 = to.*;
    for ([2][3]f32{ from.*, to.* }) |point| for (point) |value| if (!std.math.isFinite(value)) return false;
    if (!(vec.length(end - start) <= max_cast_length)) return false;
    const cast = world.cast(start, end, caster) orelse {
        found.* = false;
        return true;
    };
    const on: CastOn, const index = switch (cast.on) {
        .level => |triangle| .{ .level, triangle },
        .slot => |slot| .{ .slot, slot },
        .prop => |prop| .{ .prop, prop },
    };
    out.* = .{ .fraction = cast.fraction, .point = cast.point, .normal = cast.normal, .velocity = cast.velocity, .on = @intFromEnum(on), .index = index };
    found.* = true;
    return true;
}

// a D3 car from its file, at rest at the pose, in an open slot; not on a level handed over as triangles
pub export fn world_add_d3_car(world: ?*World, slot: u32, car_path: ?[*:0]const u8, pose: ?*const sim_model.State) bool {
    const target = world orelse return false;
    const path = car_path orelse return false;
    const start = pose orelse return false;
    if (slot >= target.slots.len or target.slots[slot] != .open or !sim_model.validState(start.*)) return false;
    if (target.level.tyres == .own) return false;
    var files: std.heap.ArenaAllocator = .init(allocator);
    const car = zon.load(Car, allocator, files.allocator(), std.mem.span(path)) catch {
        files.deinit();
        return false;
    };
    target.addD3(slot, car, files, sim_model.fromAbi(start.*));
    return true;
}

// a DR1 car from its files (spec.save) at rest at the pose, undamaged, in an open slot, at the level's sea level;
// it borrows what the level's materials lack from its own. Not on a level handed over as triangles
pub export fn world_add_dr1_car(world: ?*World, slot: u32, car_path: ?[*:0]const u8, materials_path: ?[*:0]const u8, pose: ?*const sim_model.State) bool {
    const target = world orelse return false;
    const car_file = car_path orelse return false;
    const materials_file = materials_path orelse return false;
    const start = pose orelse return false;
    if (slot >= target.slots.len or target.slots[slot] != .open or !sim_model.validState(start.*)) return false;
    if (target.level.tyres == .own) return false;
    var files: std.heap.ArenaAllocator = .init(allocator);
    addDr1(target, slot, &files, car_file, materials_file, start.*) catch {
        files.deinit();
        return false;
    };
    return true;
}

fn addDr1(world: *World, slot: u32, files: *std.heap.ArenaAllocator, car_path: [*:0]const u8, materials_path: [*:0]const u8, pose: sim_model.State) !void {
    const car = try zon.load(Car, allocator, files.allocator(), std.mem.span(car_path));
    const materials = try zon.load([]Material, allocator, files.allocator(), std.mem.span(materials_path));
    try world.addDr1(slot, car, materials, files.*, sim_model.rowsOf(pose));
}

// false: an open slot
pub export fn world_remove(world: ?*World, slot: u32) bool {
    const target = world orelse return false;
    if (slot >= target.slots.len) return false;
    switch (target.slots[slot]) {
        .open, .prop => return false, // a prop's slot is the world's: its sleep rule hands it back
        .d3, .dr1, .free, .hosted => {},
    }
    target.remove(slot);
    return true;
}

// inputs: one per slot, count world_slots(); only a car's is read. The loose bodies are not stepped: a rollback
// steps again. false: dt out of (0, sim max_dt], or a car's input not finite
pub export fn world_step(world: ?*World, inputs: ?[*]const sim_model.Input, count: u32, dt: f32) bool {
    const target = world orelse return false;
    const list = inputs orelse return false;
    if (count != target.slots.len or !sim_model.validDt(dt)) return false;
    for (target.slots, list[0..count]) |slot, input| switch (slot) {
        .open, .free, .prop, .hosted => {},
        .d3, .dr1 => if (!sim_model.validInput(input)) return false,
    };
    target.step(list[0..count], dt);
    return true;
}

// once a real step, after world_step, never in a rollback's steps: the loose bodies
pub export fn world_step_loose(world: ?*World, dt: f32) bool {
    const target = world orelse return false;
    if (!sim_model.validDt(dt)) return false;
    target.stepLoose(dt);
    return true;
}

pub export fn world_get_state(world: ?*const World, slot: u32, out: ?*sim_model.State) bool {
    const target = world orelse return false;
    const result = out orelse return false;
    if (slot >= target.slots.len) return false;
    switch (target.slots[slot]) {
        .open => return false,
        .d3 => |d3| result.* = sim_model.toAbi(d3.state.body),
        .dr1 => |dr1| result.* = sim_model.toAbiDr1(dr1.game.state.body),
        .free, .hosted => |free| result.* = sim_model.toAbi(free.state),
        .prop => |prop| result.* = sim_model.toAbi(prop.state),
    }
    return true;
}

pub export fn world_get_loose_state(world: ?*const World, index: u32, out: ?*sim_model.State) bool {
    const target = world orelse return false;
    const result = out orelse return false;
    if (index >= max_loose) return false;
    const free = target.loose[index] orelse return false;
    result.* = sim_model.toAbi(free.state);
    return true;
}

// the slot pairs the last step pushed apart, at most limit, and how many in count; first < second, slots
pub export fn world_hits(world: ?*const World, out: ?[*]solver.Hit, limit: u32, count: ?*u32) bool {
    const target = world orelse return false;
    const list = out orelse return false;
    const written = count orelse return false;
    const taken = @min(target.hit_count, limit);
    @memcpy(list[0..taken], target.hits[0..taken]);
    written.* = @intCast(taken);
    return true;
}

pub const max_props = 1 << 16;

// a kind of level prop: its body, whether a woken one sleeps again after delay s still, under speed m/s and spin
// rad/s, resting on something nothing moves, and whether casts stand on it
pub const PropModel = extern struct {
    body: FreeBody,
    settle: u32, // Settle
    delay: f32, // s
    speed: f32, // m/s
    spin: f32, // rad/s
    ground: bool, // false: the wheels go through it, as RBR's cones and signs
};

pub const Settle = enum(u32) { never = 0, after = 1 }; // never: delay, speed and spin are not read

pub const PropPlacement = extern struct {
    model: u32, // into the models given with it
    position: [3]f32,
    axes: [3][3]f32, // rows: left, back, up
};

// the level's props, all asleep where placed; the old ones go, awake ones too. false and nothing changed: a null
// pointer, no models or more than max_props props, a model past the models, a body a step cannot take, a placement
// or settle value not finite, a negative settle value, a settle out of range
pub export fn world_set_props(world: ?*World, models: ?[*]const PropModel, model_count: u32, placements: ?[*]const PropPlacement, count: u32) bool {
    const target = world orelse return false;
    const given_models = (models orelse return false)[0..model_count];
    const given_placements = (placements orelse return false)[0..count];
    if (model_count == 0 or count > max_props) return false;
    var props: world_model.Props = .{};
    const built = buildProps(&props, given_models, given_placements);
    if (!built) {
        props.memory.deinit();
        return false;
    }
    target.setProps(props) catch {
        props.memory.deinit();
        return false;
    };
    return true;
}

fn buildProps(props: *world_model.Props, models: []const PropModel, placements: []const PropPlacement) bool {
    const arena = props.memory.allocator();
    props.models = arena.alloc(world_model.PropModel, models.len) catch return false;
    for (props.models, models) |*model, given| {
        model.* = .{ .body = copyBody(given.body, arena) catch return false, .settle = settleOf(given) catch return false, .ground = given.ground };
    }
    props.model_of = arena.alloc(u32, placements.len) catch return false;
    props.placements = arena.alloc(body_model.State, placements.len) catch return false;
    props.places = arena.alloc(world_model.PropPlace, placements.len) catch return false;
    @memset(props.places, .placed);
    for (placements, props.model_of, props.placements) |placement, *model, *placed| {
        if (placement.model >= models.len) return false;
        const pose: sim_model.State = .{ .position = placement.position, .axes = placement.axes, .velocity = @splat(0), .angular_velocity = @splat(0) };
        if (!sim_model.validState(pose)) return false;
        model.* = placement.model;
        placed.* = sim_model.fromAbi(pose);
    }
    return true;
}

fn settleOf(given: PropModel) !world_model.Settle {
    switch (std.enums.fromInt(Settle, given.settle) orelse return error.InvalidProp) {
        .never => return .never,
        .after => {
            for ([3]f32{ given.delay, given.speed, given.spin }) |value| if (!(std.math.isFinite(value) and value >= 0)) return error.InvalidProp;
            return .{ .after = .{ .delay = given.delay, .speed = given.speed, .spin = given.spin } };
        },
    }
}

// where a level prop is and how it moves, asleep or awake
pub export fn world_get_prop_state(world: ?*const World, index: u32, out: ?*sim_model.State) bool {
    const target = world orelse return false;
    const result = out orelse return false;
    if (index >= target.props.places.len) return false;
    result.* = switch (target.props.places[index]) {
        .placed => sim_model.toAbi(target.props.placements[index]),
        .asleep => |pose| sim_model.toAbi(pose),
        .awake => |slot| sim_model.toAbi(target.slots[slot].prop.state),
    };
    return true;
}

// the level prop an awake prop's slot holds; false: a null pointer, a slot out of range or holding no prop
pub export fn world_slot_prop(world: ?*const World, slot: u32, index: ?*u32) bool {
    const target = world orelse return false;
    const result = index orelse return false;
    if (slot >= target.slots.len) return false;
    switch (target.slots[slot]) {
        .prop => |prop| result.* = prop.index,
        .open, .d3, .dr1, .free, .hosted => return false,
    }
    return true;
}

// whether bodies of two kinds collide (contact.Kind: 0 car, 1 free body, 2 the level, 3 a level prop); a match's setting, before
// its first step. false: a null world or a kind out of range
pub export fn world_set_kinds_meet(world: ?*World, first: u32, second: u32, meet: bool) bool {
    const target = world orelse return false;
    const first_kind = std.enums.fromInt(contact.Kind, first) orelse return false;
    const second_kind = std.enums.fromInt(contact.Kind, second) orelse return false;
    target.meets.set(first_kind, second_kind, meet);
    return true;
}

// the slots the last step pushed off the level, at most limit, and how many in count
pub export fn world_level_hits(world: ?*const World, out: ?[*]world_model.LevelHit, limit: u32, count: ?*u32) bool {
    const target = world orelse return false;
    const list = out orelse return false;
    const written = count orelse return false;
    const taken = @min(target.level_hit_count, limit);
    @memcpy(list[0..taken], target.level_hits[0..taken]);
    written.* = @intCast(taken);
    return true;
}

pub export fn world_snapshot_size(world: ?*const World, out: ?*u32) bool {
    const target = world orelse return false;
    const result = out orelse return false;
    result.* = target.snapshotSize();
    return true;
}

// size: world_snapshot_size()
pub export fn world_snapshot(world: ?*const World, out: ?[*]u8, size: u32) bool {
    const target = world orelse return false;
    const bytes = out orelse return false;
    if (size != target.snapshotSize()) return false;
    target.snapshot(bytes[0..size]);
    return true;
}

// false, and nothing changed: not one whole snapshot, a car or solid body joined or left since it was made, or a prop
// it names past the props or twice. Slots the sim fills with props may differ: a rollback crosses wakes and sleeps
pub export fn world_restore(world: ?*World, source: ?[*]const u8, size: u32) bool {
    const target = world orelse return false;
    const bytes = source orelse return false;
    return target.restore(bytes[0..size]);
}

pub export fn world_hash(world: ?*const World, out: ?*u64) bool {
    const target = world orelse return false;
    const result = out orelse return false;
    result.* = target.hash();
    return true;
}
