const std = @import("std");
const body_model = @import("shared/body.zig");
const chassis = @import("shared/chassis.zig");
const ground = @import("shared/ground.zig");
const vec = @import("shared/vec.zig");
const Mesh = @import("shared/mesh.zig").Mesh;
const jpk = @import("shared/jpk.zig");
const surface_xml = @import("shared/surface.zig");
const zon = @import("zon.zig");
const material_model = @import("material.zig");
const contact = @import("world/contact.zig");
const solver = @import("world/solver.zig");
const Material = material_model.Material;
const force = @import("d3/force.zig");
const Car = @import("car.zig").Car;
const dr1_car = @import("dr1/car.zig");
const dr1_ground = @import("dr1/ground.zig");
const dr1_input = @import("dr1/input.zig");
const dr1_world = @import("dr1/world.zig");
const spec = @import("dr1/spec.zig");
const fh_car = @import("fh/car.zig");
const fh_spec = @import("fh/spec.zig");
const fh_gearbox = @import("fh/gearbox.zig");

comptime {
    _ = @import("view.zig"); // render and HUD exports, plain mesh tracks
    _ = @import("d3/exports.zig"); // the D3 model function by function, for the diff tools
    _ = @import("dr1/exports.zig"); // the same for DR1
    _ = @import("fh/exports.zig"); // single FH functions, for the recompiled-game checks
    _ = @import("fork/exports.zig"); // parts with no game behind them (car against car)
}

// sim_create's car: made up, no game's data (sim/data/cars/hatch.zon)
pub const default_car: Car = @import("generic_car");
const splat = vec.splat;

pub const Input = extern struct { steer: f32 = 0, throttle: f32 = 0, brake: f32 = 0, gear: i32 = 0, clutch: f32 = 0, handbrake: bool = false }; // gear 1..5, 10 reverse, else neutral

pub const State = extern struct {
    position: [3]f32,
    axes: [3][3]f32, // body axes in world: right, up, forward
    velocity: [3]f32,
    angular_velocity: [3]f32, // world frame
};

const start: body_model.State = .{ // wheels just touching flat ground
    .position = .{ 0, 0.39, 0 },
    .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } },
    .velocity = splat(0),
    .angular_velocity = splat(0),
};

// (hole world-module :tags world :sev missing-system) World shares sim.zig with Sim and the C ABI
// where the wheels find the ground: one plane per wheel until a level is loaded
pub const World = struct {
    planes: [4]ground.Plane = ground.flat,
    plane_material: Material = ground.plain,
    track: ?Mesh = null,
    level: []Material = &.{}, // the level's own materials, by material index
    sea_level: f64 = 0, // m; D3 levels have none: 0

    pub fn surface(world: *World) ground.Ground {
        return if (world.track) |*track| .{ .track = track } else .{ .planes = .{ .each = world.planes, .material = &world.plane_material } };
    }

    // the car's hull against the track, if both exist
    pub fn collide(world: *World, car: Car, body: *body_model.State, dt: f32) void {
        const track = if (world.track) |*track| track else return;
        const hull = car.hull orelse return;
        const bodies = [1]contact.Body{.{ .rigid = car.rigid(), .hull = hull, .state = body }};
        var found: [contact.max_contacts]contact.Pair = undefined;
        var hits: [solver.max_hits]solver.Hit = undefined; // body pairs only: none here
        _ = solver.solve(&bodies, contact.collideTrack(&bodies, track, &found, dt), dt, &hits);
    }

    // FH's hull path, frozen as it was before the world (ws.md, workstream W)
    pub fn collideChassis(world: *World, car: Car, body: *body_model.State, dt: f32) void {
        const track = if (world.track) |*track| track else return;
        if (car.hull) |hull| chassis.step(car.rigid(), hull, body, track, dt);
    }

    // a D3 level's materials: a list of Material (import/d3.py, sim/data/materials); a DR1 surface_materials.xml gives
    // only the codes: stand-ins until fill
    pub fn load(world: *World, jpk_path: [*:0]const u8, materials_path: [*:0]const u8, packing: jpk.Packing) !void {
        const track = try readFile(jpk_path);
        defer allocator.free(track);
        var files: std.heap.ArenaAllocator = .init(allocator);
        defer files.deinit();
        const materials = switch (packing) {
            .d3 => try zon.load([]Material, allocator, files.allocator(), std.mem.span(materials_path)),
            .dr1 => try standIns(files.allocator(), materials_path),
        };
        try world.setTrack(try jpk.load(allocator, track, materials, packing));
    }

    // sea level 0 until the level gives one
    pub fn setTrack(world: *World, mesh: Mesh) !void {
        var track = mesh;
        errdefer track.deinit();
        const level = try allocator.dupe(Material, mesh.materials);
        world.deinit();
        world.track = mesh;
        world.level = level;
        world.sea_level = 0;
    }

    // the stand-ins take the real material of their code from list
    pub fn fill(world: *World, list: []const Material) void {
        for (world.level) |*material| {
            if (!material.isBare()) continue;
            const index = material_model.find(list, material.code()) orelse continue;
            if (std.mem.eql(u8, list[index].origin(), material.origin())) material.* = list[index];
        }
    }

    pub fn deinit(world: *World) void {
        if (world.track) |*track| track.deinit();
        allocator.free(world.level);
        world.track = null;
        world.level = &.{};
    }
};

fn standIns(arena: std.mem.Allocator, codes_path: [*:0]const u8) ![]Material {
    const bxml = try readFile(codes_path);
    defer allocator.free(bxml);
    const codes = try surface_xml.codes(allocator, bxml);
    defer allocator.free(codes);
    const out = try arena.alloc(Material, codes.len);
    for (out, codes) |*material, code| material.* = material_model.bare("dr1", code);
    return out;
}

pub const d3_dt: f32 = 0.04; // s, one D3 vehicle step; force.step runs its substeps
pub const dr1_dt: f32 = 1.0 / 60.0;

pub const Sim = struct {
    car: Car = default_car,
    game: Game = .{ .d3 = .{ .body = start, .engine = .{ .rate = default_car.engine.idle, .mean = default_car.engine.idle } } },
    world: World = .{},
    materials: []const Material = &.{}, // the car's own, to borrow from on another level; sim_create's car has none
    files: ?std.heap.ArenaAllocator = null, // holds car and materials; null: sim_create's static car

    fn unload(sim: *Sim) void {
        switch (sim.game) {
            .dr1 => |*dr1| allocator.free(dr1.track_materials),
            .d3, .fh => {},
        }
        const files = sim.files orelse return;
        files.deinit();
        sim.* = .{ .world = sim.world };
    }

    fn own(sim: *Sim, files: std.heap.ArenaAllocator, car: Car, materials: []Material) void {
        sim.unload();
        sim.car = car;
        sim.materials = materials;
        sim.files = files;
    }

    // a new level or car: the car's step reads the level's materials, borrowing what they lack (material.borrow),
    // and a DR1 car takes the level's sea level
    pub fn fitLevel(sim: *Sim) bool {
        if (sim.game == .dr1) setSeaLevel(&sim.game.dr1.state, spec.seaLevelRaw(sim.world.sea_level));
        const track = if (sim.world.track) |*track| track else return true;
        sim.world.fill(sim.materials);
        var borrowed: std.EnumSet(material_model.Field) = .empty;
        var counts: std.EnumArray(material_model.How, u32) = .initFill(0);
        for (track.materials, sim.world.level) |*view, material| view.* = sim.borrowFor(material, &borrowed, &counts);
        if (borrowed.count() > 0) logBorrowed(@tagName(sim.game), sim.world.level[0].origin(), borrowed, counts);
        const dr1 = switch (sim.game) {
            .dr1 => |*dr1| dr1,
            .d3, .fh => return true,
        };
        const by_track = allocator.alloc(dr1_ground.Material, track.materials.len) catch return false;
        for (by_track, track.materials) |*ground_material, material| ground_material.* = spec.groundMaterial(material);
        allocator.free(dr1.track_materials);
        dr1.track_materials = by_track;
        return true;
    }

    // m as the car's step reads it: a material of the car's own list stays as it is, unless its bumps are in
    // another model
    fn borrowFor(sim: *const Sim, material: Material, borrowed: *std.EnumSet(material_model.Field), counts: *std.EnumArray(material_model.How, u32)) Material {
        const model = bumpsModel(sim.game);
        const fits = if (model) |bumps_tag| std.meta.activeTag(material.bumps) == bumps_tag else true;
        if (fits and sim.materials.len > 0 and std.mem.eql(u8, material.origin(), sim.materials[0].origin())) return material;
        const index, const how = material_model.match(material, sim.materials) orelse return withBumpsOf(material, model);
        if (how == .default) log.warn("{s}: no {s} match, {s}", .{ std.mem.sliceTo(&material.name, 0), @tagName(sim.game), std.mem.sliceTo(&sim.materials[index].name, 0) });
        counts.getPtr(how).* += 1;
        const out, const taken = material_model.borrow(material, sim.materials[index]);
        borrowed.setUnion(taken);
        return withBumpsOf(out, model);
    }
};

// the bumps model a step reads; null: none
fn bumpsModel(game: Game) ?material_model.Model {
    return switch (game) {
        .d3 => .by_time,
        .dr1 => .by_distance,
        .fh => null,
    };
}

// bumps in another model than the step reads: none
fn withBumpsOf(material: Material, model: ?material_model.Model) Material {
    const bumps_model = model orelse return material;
    if (std.meta.activeTag(material.bumps) == bumps_model) return material;
    var out = material;
    out.bumps = material_model.smooth(bumps_model);
    return out;
}

const log = std.log.scoped(.material);

fn logBorrowed(car: []const u8, level: []const u8, borrowed: std.EnumSet(material_model.Field), counts: std.EnumArray(material_model.How, u32)) void {
    var names: [256]u8 = undefined;
    var writer: std.Io.Writer = .fixed(&names);
    var fields = borrowed.iterator();
    while (fields.next()) |field| writer.print(" {s}", .{@tagName(field)}) catch {};
    log.info("{s} car on a {s} level borrows{s}; matches: {} exact, {} family, {} table, {} DEFA", .{
        car, level, writer.buffered(), counts.get(.exact), counts.get(.family), counts.get(.table), counts.get(.default),
    });
}

fn setSeaLevel(state: *dr1_car.State, raw: u64) void {
    state.sea_level_raw = raw;
    state.aerodynamics.sea_level_raw = raw;
}

pub const Game = union(enum) { d3: force.State, dr1: Dr1, fh: Fh }; // the tag is the origin of the car's materials

pub const Fh = struct { parameters: fh_car.Params, state: fh_car.State };

pub const Dr1 = struct {
    state: dr1_car.State,
    track_materials: []dr1_ground.Material = &.{}, // by the track's material index

    pub fn ground(dr1: *const Dr1, car: Car, track: *const Mesh) dr1_ground.Ground {
        return spec.groundOf(car, dr1.state, track, dr1.track_materials.ptr);
    }
};

pub const allocator = std.heap.page_allocator;

const max_file_size = 256 << 20; // a track.jpk is tens of MB

pub fn readFile(path: [*:0]const u8) ![]u8 {
    const io = std.Io.Threaded.global_single_threaded.io();
    return std.Io.Dir.cwd().readFileAlloc(io, std.mem.span(path), allocator, .limited(max_file_size));
}

pub fn fromAbi(abi_state: State) body_model.State {
    return .{ .position = abi_state.position, .axes = .{ abi_state.axes[0], abi_state.axes[1], abi_state.axes[2] }, .velocity = abi_state.velocity, .angular_velocity = abi_state.angular_velocity };
}

pub fn toAbi(state: body_model.State) State {
    return .{ .position = state.position, .axes = .{ state.axes[0], state.axes[1], state.axes[2] }, .velocity = state.velocity, .angular_velocity = state.angular_velocity };
}

// (hole abi-boundary :tags world :sev wrong-behavior) the exports trust their pointers: a null from C is undefined behavior
// the made-up friction-circle car (sim/data/cars/hatch.zon) on flat ground, without surfaces to borrow from
export fn sim_create() ?*Sim {
    const sim = allocator.create(Sim) catch return null;
    sim.* = .{};
    force.rest(sim.car, &sim.game.d3);
    return sim;
}

export fn sim_destroy(sim: *Sim) void {
    sim.unload();
    sim.world.deinit();
    allocator.destroy(sim);
}

// a D3 level: its track.jpk and its materials (import/d3.py: <out>/d3/materials.zon); no sea level (0)
export fn sim_load_track(sim: *Sim, jpk_path: [*:0]const u8, materials_path: [*:0]const u8) bool {
    sim.world.load(jpk_path, materials_path, .d3) catch return false;
    return sim.fitLevel();
}

// a DR1 track.jpk and a surface_materials.xml for its material codes: stand-ins until a DR1 car brings its materials;
// sea level 0 until sim_load_dr1_car gives one
export fn sim_load_dr1_track(sim: *Sim, jpk_path: [*:0]const u8, materials_path: [*:0]const u8) bool {
    sim.world.load(jpk_path, materials_path, .dr1) catch return false;
    return sim.fitLevel();
}

// a DR1 level: the track, its real materials (materials.zon, spec.save) and its sea level in m (Engine::s_seaLevel)
export fn sim_load_dr1_level(sim: *Sim, jpk_path: [*:0]const u8, codes_path: [*:0]const u8, materials_path: [*:0]const u8, sea_level: f64) bool {
    var files: std.heap.ArenaAllocator = .init(allocator);
    defer files.deinit();
    const all = zon.load([]Material, allocator, files.allocator(), std.mem.span(materials_path)) catch return false;
    sim.world.load(jpk_path, codes_path, .dr1) catch return false;
    sim.world.fill(all);
    sim.world.sea_level = sea_level;
    return sim.fitLevel();
}

// a car for the friction-circle step (sim/data/cars/hatch.zon, import/d3.py) at rest at the pose, with its surfaces
// to borrow from on another level
export fn sim_load_d3_car(sim: *Sim, car_path: [*:0]const u8, materials_path: [*:0]const u8, pose: *const State) bool {
    loadD3(sim, car_path, materials_path, pose.*) catch return false;
    return sim.fitLevel();
}

fn loadD3(sim: *Sim, car_path: [*:0]const u8, materials_path: [*:0]const u8, pose: State) !void {
    var files: std.heap.ArenaAllocator = .init(allocator);
    errdefer files.deinit();
    const car = try zon.load(Car, allocator, files.allocator(), std.mem.span(car_path));
    const materials = try zon.load([]Material, allocator, files.allocator(), std.mem.span(materials_path));
    sim.own(files, car, materials);
    sim.game = (Sim{}).game;
    sim.game.d3.engine = .{ .rate = car.engine.idle, .mean = car.engine.idle };
    sim.game.d3.body = fromAbi(pose);
    force.rest(car, &sim.game.d3);
}

// a DR1 car from its files (spec.save), at rest at the pose, undamaged, on any level or none.
// sea_level: m, set as the level's (sim_load_dr1_car_on_level takes the level's)
export fn sim_load_dr1_car(sim: *Sim, car_path: [*:0]const u8, materials_path: [*:0]const u8, pose: *const State, sea_level: f64) bool {
    sim.world.sea_level = sea_level;
    return sim_load_dr1_car_on_level(sim, car_path, materials_path, pose);
}

export fn sim_load_dr1_car_on_level(sim: *Sim, car_path: [*:0]const u8, materials_path: [*:0]const u8, pose: *const State) bool {
    loadDr1(sim, car_path, materials_path, pose.*) catch return false;
    return sim.fitLevel();
}

fn loadDr1(sim: *Sim, car_path: [*:0]const u8, materials_path: [*:0]const u8, pose: State) !void {
    var files: std.heap.ArenaAllocator = .init(allocator);
    errdefer files.deinit();
    const car = try zon.load(Car, allocator, files.allocator(), std.mem.span(car_path));
    const materials = try zon.load([]Material, allocator, files.allocator(), std.mem.span(materials_path));
    sim.own(files, car, materials);
    const state = spec.init(car, rowsOf(pose), spec.seaLevelRaw(sim.world.sea_level), spec.undamaged);
    sim.game = .{ .dr1 = .{ .state = state } };
}

// a car for the curve-table tyre step from its file (sim/data/cars, import/fh1.py) at rest at the pose, with the
// surfaces it borrows from on another level. Its gearbox starts in the manual mode (sim_fh_gearbox).
export fn sim_load_fh_car(sim: *Sim, car_path: [*:0]const u8, materials_path: [*:0]const u8, pose: *const State) bool {
    loadFh(sim, car_path, materials_path, pose.*) catch return false;
    return sim.fitLevel();
}

fn loadFh(sim: *Sim, car_path: [*:0]const u8, materials_path: [*:0]const u8, pose: State) !void {
    var files: std.heap.ArenaAllocator = .init(allocator);
    errdefer files.deinit();
    const car = try zon.load(Car, allocator, files.allocator(), std.mem.span(car_path));
    const params = try fh_spec.parameters(car);
    const materials = try zon.load([]Material, allocator, files.allocator(), std.mem.span(materials_path));
    sim.own(files, car, materials);
    sim.game = .{ .fh = .{ .parameters = params, .state = fh_car.rest(params, fromAbi(pose)) } };
}

// the step sim_step expects: 1/60 s for DR1 and FH
export fn sim_dt(sim: *const Sim) f32 {
    return switch (sim.game) {
        .d3 => d3_dt,
        .dr1, .fh => dr1_dt,
    };
}

// the DR1 car's state, for the tools; null for D3
export fn sim_dr1_state(sim: *Sim) ?*dr1_car.State {
    return switch (sim.game) {
        .dr1 => |*dr1| &dr1.state,
        .d3, .fh => null,
    };
}

// the track height under x, z (a ray from 1 km above), or ground.none
export fn sim_track_height(sim: *Sim, x: f32, z: f32) f32 {
    const track = if (sim.world.track) |*track| track else return ground.none;
    const hit = track.raycast(.{ x, 1000, z }, .{ x, -1000, z }) orelse return ground.none;
    return 1000 - 2000 * hit.fraction;
}

// body rows: right, up, forward, position
fn rowsOf(abi_state: State) [4][4]f32 {
    const axes = abi_state.axes;
    return .{ .{ axes[0][0], axes[0][1], axes[0][2], 0 }, .{ axes[1][0], axes[1][1], axes[1][2], 0 }, .{ axes[2][0], axes[2][1], axes[2][2], 0 }, .{ abi_state.position[0], abi_state.position[1], abi_state.position[2], 1 } };
}

fn xyz(row: [4]f32) [3]f32 {
    return row[0..3].*;
}

// DR1: the car at rest at the pose again (engine, gearbox, wheels), then moving as st says; the damage stays
export fn sim_set_state(sim: *Sim, abi_state: *const State) void {
    switch (sim.game) {
        .d3 => |*d3| {
            d3.body = fromAbi(abi_state.*);
            force.rest(sim.car, d3);
        },
        .dr1 => |*dr1| {
            dr1.state = spec.init(sim.car, rowsOf(abi_state.*), dr1.state.sea_level_raw, spec.damageOf(dr1.state));
            dr1.state.body.velocity = .{ abi_state.velocity[0], abi_state.velocity[1], abi_state.velocity[2], 0 };
            dr1.state.body.angular_velocity = .{ abi_state.angular_velocity[0], abi_state.angular_velocity[1], abi_state.angular_velocity[2], 0 };
            dr1_car.postUpdate(&dr1.state);
            dr1_car.endFrame(&dr1.state);
        },
        .fh => |*fh| {
            fh.state = fh_car.rest(fh.parameters, fromAbi(abi_state.*));
            fh.state.body.velocity = abi_state.velocity;
            fh.state.body.angular_velocity = abi_state.angular_velocity;
        },
    }
}

export fn sim_get_state(sim: *const Sim, out: *State) void {
    out.* = switch (sim.game) {
        .d3 => |d3| toAbi(d3.body),
        .dr1 => |dr1| dr1_pose: {
            const body = dr1.state.body;
            break :dr1_pose .{ .position = xyz(body.rows[3]), .axes = .{ xyz(body.rows[0]), xyz(body.rows[1]), xyz(body.rows[2]) }, .velocity = xyz(body.velocity), .angular_velocity = xyz(body.angular_velocity) };
        },
        .fh => |fh| toAbi(fh.state.body),
    };
}

// Rollback: all that a D3 car's sim_step and sim_collide_cars change (force.State); the car, the level and the
// materials stay. Other cars: size 0, restore false, hash 0
pub const snapshot_size = packedSize(force.State);

pub export fn sim_snapshot_size(sim: *const Sim) u32 {
    return if (sim.game == .d3) snapshot_size else 0;
}

pub export fn sim_snapshot(sim: *const Sim, out: [*]u8) void {
    if (sim.game != .d3) return;
    var cursor = out;
    move(&sim.game.d3, &cursor, .save);
}

pub export fn sim_restore(sim: *Sim, source: [*]const u8) bool {
    if (sim.game != .d3) return false;
    var cursor = source;
    move(&sim.game.d3, &cursor, .load);
    return true;
}

// over the snapshot's bytes
pub export fn sim_hash(sim: *const Sim) u64 {
    if (sim.game != .d3) return 0;
    var bytes: [snapshot_size]u8 = undefined;
    sim_snapshot(sim, &bytes);
    return std.hash.Wyhash.hash(0, &bytes);
}

// each scalar of x.* to or from at, in field order, little endian: no padding, no vector padding lanes
fn move(target: anytype, cursor: anytype, comptime direction: enum { save, load }) void {
    const T = @TypeOf(target.*);
    switch (@typeInfo(T)) {
        .@"struct" => |struct_info| inline for (struct_info.field_names) |name| move(&@field(target.*, name), cursor, direction),
        .array => for (target) |*element| move(element, cursor, direction),
        .vector => |vector_info| {
            var lanes: [vector_info.len]vector_info.child = target.*;
            move(&lanes, cursor, direction);
            if (direction == .load) target.* = lanes;
        },
        .bool => {
            var byte: u8 = @intFromBool(target.*);
            move(&byte, cursor, direction);
            if (direction == .load) target.* = byte != 0;
        },
        .float, .int => {
            const U = @Int(.unsigned, @bitSizeOf(T));
            const bytes = cursor.*[0..@sizeOf(T)];
            switch (direction) {
                .save => std.mem.writeInt(U, bytes, @bitCast(target.*), .little),
                .load => target.* = @bitCast(std.mem.readInt(U, bytes, .little)),
            }
            cursor.* += @sizeOf(T);
        },
        else => @compileError("no snapshot of " ++ @typeName(T)),
    }
}

fn packedSize(comptime T: type) u32 {
    return switch (@typeInfo(T)) {
        .@"struct" => |struct_info| sizes: {
            var total: u32 = 0;
            for (struct_info.field_types) |Type| total += packedSize(Type);
            break :sizes total;
        },
        .array => |array_info| array_info.len * packedSize(array_info.child),
        .vector => |vector_info| vector_info.len * packedSize(vector_info.child),
        .bool => 1,
        else => @sizeOf(T),
    };
}

// DR1: the car, then the physics world (its integration, the hull if the car has one); no step without a level
pub export fn sim_step(sim: *Sim, input: *const Input, dt: f32) void {
    switch (sim.game) {
        .d3 => |*d3| {
            force.step(sim.car, d3, input.*, sim.world.surface(), dt);
            force.drawWheels(sim.car, d3);
            sim.world.collide(sim.car, &d3.body, dt);
        },
        .dr1 => |*dr1| {
            const track = if (sim.world.track) |*track| track else return; // DR1 needs a mesh
            dr1_input.apply(&dr1.state, input.*);
            const pose = dr1.state.body.rows;
            dr1_car.frame(&dr1.state, dt, dr1.ground(sim.car, track));
            dr1_world.step(sim.car, &dr1.state, pose, track, dt);
        },
        .fh => |*fh| { // unsupported, frozen: keeps shared/chassis.zig (ws.md, workstream W)
            const inputs = input.*;
            const gearbox = fh.parameters.gearbox;
            const gear = if (gearbox.mode == .automatic) automaticRequest(inputs.gear, fh.state.box.gear) else manualRequest(inputs.gear, gearbox.top);
            const step: fh_car.Input = .{ .throttle = inputs.throttle, .brake = inputs.brake, .handbrake = if (inputs.handbrake) 1 else 0, .steer = inputs.steer, .gear = gear, .clutch = inputs.clutch };
            fh_car.step(fh.parameters, &fh.state, step, sim.world.surface(), dt);
            sim.world.collideChassis(sim.car, &fh.state.body, dt);
            fh_car.syncMomentum(fh.parameters, &fh.state);
        },
    }
}

// FH gear requests. The automatic box picks the forward gear: the input only selects reverse (10), neutral (0)
// or drive (1..9). The manual boxes take the gear as it is; past the top gear or below 0 it is neutral.
fn automaticRequest(gear: i32, current: usize) ?usize {
    if (gear == 10) return 10;
    if (gear < 1 or gear > 9) return 0;
    return if (current == 0 or current == 10) 1 else null;
}

fn manualRequest(gear: i32, top: usize) usize {
    if (gear == 10) return 10;
    return if (gear >= 1 and gear <= top) @intCast(gear) else 0;
}

// the FH gearbox mode: 0 automatic, 1 manual (the box works the clutch), 2 manual with the clutch pedal
// (Input.clutch). false for other cars
export fn sim_fh_gearbox(sim: *Sim, mode: u32) bool {
    const fh = switch (sim.game) {
        .fh => |*fh| fh,
        else => return false,
    };
    if (mode > 2) return false;
    fh.parameters.gearbox.mode = @fromBackingInt(@intCast(mode));
    fh_gearbox.shiftPoints(&fh.parameters.gearbox);
    fh.state.box.target = fh.state.box.gear;
    return true;
}
