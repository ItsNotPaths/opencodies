// The world of a match: one level and its cars in fixed slots (ws.md, workstream W). Made for an authoritative
// server with client rollback: every peer steps the same inputs by slot, restores the server's snapshots and
// compares hashes. Joins and leaves happen on steps the server has confirmed, so a rollback never crosses one: a
// restore needs the same slots taken. The world's level is a D3 level; a DR1 car borrows what its materials lack.
// Free bodies: solid ones take a slot and are in rollback; loose ones are not, and never push a solid one.
const std = @import("std");
const sim_model = @import("../sim.zig");
const body_model = @import("../shared/body.zig");
const force = @import("../d3/force.zig");
const dr1_car = @import("../dr1/car.zig");
const dr1_ground = @import("../dr1/ground.zig");
const spec = @import("../dr1/spec.zig");
const pack = @import("../shared/pack.zig");
const Car = @import("../car.zig").Car;
const Material = @import("../material.zig").Material;
const Level = @import("level.zig").Level;
const chassis = @import("../shared/chassis.zig");
const V3 = @import("../shared/vec.zig").V3;
const contact = @import("contact.zig");
const solver = @import("solver.zig");

const allocator = sim_model.allocator;
const Input = sim_model.Input;

// (hole slot-count :tags world :sev missing-system) one slot count for every sim; RBR wants 64. With it: max_bodies, max_contacts and max_hits
pub const max_slots = 16; // cars and solid bodies
// (hole loose-props :tags world :sev missing-system :needs (level-props)) 16 loose places; RBR's cones and signs run to hundreds a stage: loose props asleep in the level, waking into a place, as the solid ones
pub const max_loose = 16;
const gravity = 9.81; // m/s^2

pub const Slot = union(enum) {
    open,
    d3: D3,
    dr1: Dr1,
    free: Free, // a solid body
};

// a body with no vehicle: gravity, the track, the other bodies
pub const FreeBody = struct {
    mass: f32,
    inertia: V3, // body frame diagonal, kg m^2
    hull: chassis.Hull,

    pub fn rigid(free_body: FreeBody) body_model.Body {
        return .{ .mass = free_body.mass, .inertia = free_body.inertia };
    }
};

pub const Free = struct {
    body: FreeBody,
    state: body_model.State,
    files: std.heap.ArenaAllocator, // holds the hull

    fn contactBody(free: *Free) contact.Body {
        return .of(free.body.rigid(), free.body.hull, &free.state, .free);
    }

    // its own step around the world's solve: gravity before it, the move after it. A car's vehicle step moves it
    // before the solve: the game ports move inside their steps
    fn fall(free: *Free, dt: f32) void {
        free.state.velocity[2] -= gravity * dt;
    }

    fn move(free: *Free, dt: f32) void {
        free.state = body_model.advance(free.state, dt);
    }
};

pub const D3 = struct {
    car: Car,
    state: force.State,
    files: std.heap.ArenaAllocator, // holds the car when it came from a file
};

// steps as sim_step does, on the world's tick; outside the car pairs: DR1's car-on-car was never ported
pub const Dr1 = struct {
    car: Car,
    game: sim_model.Dr1, // its state, its ground materials on the level
    materials: []const Material, // its own, to borrow from on the level
    files: std.heap.ArenaAllocator, // holds car and materials
};

const Kind = std.meta.Tag(Slot);
const d3_size = pack.packedSize(force.State);
const dr1_size = pack.packedSize(dr1_car.State);
const free_size = pack.packedSize(body_model.State);
const max_slot_size: u32 = 1 + @max(d3_size, dr1_size, free_size); // its kind, then its state
pub const max_snapshot_size: u32 = max_slots * max_slot_size;

fn stateSize(slot: Slot) u32 {
    return switch (slot) {
        .open => 0,
        .d3 => d3_size,
        .dr1 => dr1_size,
        .free => free_size,
    };
}

// the contacts of bodies[0..level] and of the level, bodies[level]: the track's first, so a stack settles from the
// ground up, then the bodies' with each other
fn collideAll(world_level: *Level, bodies: []const contact.Body, level: u16, found: []contact.Pair, dt: f32) []contact.Pair {
    var count: usize = 0;
    if (world_level.track) |*track| count = contact.collideLevel(bodies, level, track, found, dt).len;
    count += contact.collide(bodies[0..level], found[count..], dt).len;
    return found[0..count];
}

// a slot's body in the pairs: a D3 car with a hull, or a solid body
fn pairBody(slot: *Slot) ?contact.Body {
    return switch (slot.*) {
        .open, .dr1 => null,
        .d3 => |*d3| if (d3.car.hull) |hull| .of(d3.car.rigid(), hull, &d3.state.body, .car) else null,
        .free => |*free| free.contactBody(),
    };
}

// a DR1 car's ground materials on level, by the track's material index; none without a track
fn dr1Ground(own: []const Material, level: *const Level) ![]dr1_ground.Material {
    if (level.track == null) return &.{};
    const views = try allocator.alloc(Material, level.materials.len);
    defer allocator.free(views);
    sim_model.fitMaterials(.dr1, own, level.materials, views);
    return sim_model.dr1Ground(views);
}

// (hole level-props :tags world :sev missing-system :needs (slot-count)) no props in the level: a table of rest poses, sleeping ones as statics found through a grid, a contact waking one into a slot, the sleep rule handing the slot back; collide pairs every body with every other
pub const World = struct {
    level: Level = .{},
    slots: [max_slots]Slot = @splat(.open),
    loose: [max_loose]?Free = @splat(null), // outside the snapshot
    hits: [solver.max_hits]solver.Hit = undefined, // of the last step, slot to slot
    hit_count: usize = 0,

    pub fn deinit(world: *World) void {
        for (0..max_slots) |slot| if (world.slots[slot] != .open) world.remove(slot);
        for (0..max_loose) |index| if (world.loose[index] != null) world.removeLoose(index);
        world.level.deinit();
    }

    // a D3 car at rest at the pose in an open slot; the slot owns files
    pub fn addD3(world: *World, slot: usize, car: Car, files: std.heap.ArenaAllocator, pose: body_model.State) void {
        var state: force.State = .{ .body = pose, .engine = .{ .rate = car.engine.idle, .mean = car.engine.idle } };
        force.rest(car, &state);
        world.slots[slot] = .{ .d3 = .{ .car = car, .state = state, .files = files } };
    }

    // a solid body in an open slot
    pub fn addFree(world: *World, slot: usize, free: Free) void {
        world.slots[slot] = .{ .free = free };
    }

    // a loose body in an open place
    pub fn addLoose(world: *World, index: usize, free: Free) void {
        world.loose[index] = free;
    }

    pub fn removeLoose(world: *World, index: usize) void {
        if (world.loose[index]) |*free| free.files.deinit();
        world.loose[index] = null;
    }

    // a DR1 car at rest at the pose, undamaged, in an open slot, at the level's sea level; the slot owns files
    pub fn addDr1(world: *World, slot: usize, car: Car, materials: []const Material, files: std.heap.ArenaAllocator, pose: [4][4]f32) !void {
        const track_materials = try dr1Ground(materials, &world.level);
        const state = spec.init(car, pose, spec.seaLevelRaw(world.level.sea_level), spec.undamaged);
        world.slots[slot] = .{ .dr1 = .{ .car = car, .game = .{ .state = state, .track_materials = track_materials }, .materials = materials, .files = files } };
    }

    // a D3 level; the DR1 cars fit to it. On an error the old level and its fits stay
    pub fn loadTrack(world: *World, jpk_path: [*:0]const u8, materials_path: [*:0]const u8) !void {
        var next: Level = .{};
        errdefer next.deinit();
        try next.load(jpk_path, materials_path, .d3);
        try world.setLevel(next);
    }

    // the world takes level, and the DR1 cars fit to it; on an error nothing changed and level stays the caller's
    pub fn setLevel(world: *World, level: Level) !void {
        var fits: [max_slots][]dr1_ground.Material = @splat(&.{});
        errdefer for (fits) |fit| allocator.free(fit);
        for (world.slots, &fits) |slot, *fit| switch (slot) {
            .open, .d3, .free => {},
            .dr1 => |dr1| fit.* = try dr1Ground(dr1.materials, &level),
        };
        world.level.deinit();
        world.level = level;
        for (&world.slots, fits) |*slot, fit| switch (slot.*) {
            .open, .d3, .free => {},
            .dr1 => |*dr1| {
                allocator.free(dr1.game.track_materials);
                dr1.game.track_materials = fit;
                dr1.game.state.sea_level_raw = spec.seaLevelRaw(level.sea_level);
                dr1.game.state.aerodynamics.sea_level_raw = dr1.game.state.sea_level_raw;
            },
        };
    }

    pub fn remove(world: *World, slot: usize) void {
        switch (world.slots[slot]) {
            .open => {},
            .d3 => |*d3| d3.files.deinit(),
            .dr1 => |*dr1| {
                allocator.free(dr1.game.track_materials);
                dr1.files.deinit();
            },
            .free => |*free| free.files.deinit(),
        }
        world.slots[slot] = .open;
    }

    // each body's own step in slot order (a car's vehicle step, a solid body's fall); then one solve over every
    // contact, the level's and the pairs', so a body held between a wall and another is solved against both; then the
    // solid bodies move. The loose bodies are not stepped: a rollback steps again, they are not in it (stepLoose)
    pub fn step(world: *World, inputs: *const [max_slots]Input, dt: f32) void {
        for (&world.slots, inputs) |*slot, input| switch (slot.*) {
            .open => {},
            .d3 => |*d3| sim_model.stepD3Vehicle(d3.car, &d3.state, &world.level, input, dt),
            .dr1 => |*dr1| if (world.level.track) |*track| dr1.game.step(dr1.car, track, input, dt), // DR1 needs a mesh
            .free => |*free| free.fall(dt),
        };
        world.collideSolid(dt);
        for (&world.slots) |*slot| switch (slot.*) {
            .open, .d3, .dr1 => {},
            .free => |*free| free.move(dt),
        };
    }

    // once a real step, after step: the loose bodies against the level, each other and the solid ones
    pub fn stepLoose(world: *World, dt: f32) void {
        for (&world.loose) |*place| if (place.*) |*free| free.fall(dt);
        world.collideLoose(dt);
        for (&world.loose) |*place| if (place.*) |*free| free.move(dt);
    }

    // the slots' bodies against the level and each other; the hits of slot pairs kept
    fn collideSolid(world: *World, dt: f32) void {
        var bodies: [max_slots + 1]contact.Body = undefined;
        var slot_of: [max_slots]u32 = undefined;
        var count: usize = 0;
        for (&world.slots, 0..) |*slot, slot_index| {
            bodies[count] = pairBody(slot) orelse continue;
            slot_of[count] = @intCast(slot_index);
            count += 1;
        }
        bodies[count] = world.level.body();
        var found: [contact.max_contacts]contact.Pair = undefined;
        const pairs = collideAll(&world.level, bodies[0 .. count + 1], @intCast(count), &found, dt);
        var hits: [solver.max_hits]solver.Hit = undefined;
        world.hit_count = 0;
        for (solver.solve(bodies[0 .. count + 1], pairs, dt, &hits)) |hit| {
            if (hit.second == count) continue; // (hole hit-point) the level has no slot
            world.hits[world.hit_count] = .{ .first = slot_of[hit.first], .second = slot_of[hit.second], .impulse = hit.impulse, .speed = hit.speed };
            world.hit_count += 1;
        }
    }

    // the loose bodies against the level, each other and the solid ones, in one solve. The solid ones are fixed
    // copies: no push reaches them, and nothing here can change their states. Their hits are not kept
    fn collideLoose(world: *World, dt: f32) void {
        var bodies: [max_loose + max_slots + 1]contact.Body = undefined;
        var copies: [max_slots]body_model.State = undefined;
        var count: usize = 0;
        for (&world.loose) |*place| if (place.*) |*free| {
            bodies[count] = free.contactBody();
            count += 1;
        };
        const loose_count = count;
        if (loose_count == 0) return;
        for (&world.slots) |*slot| {
            var solid = pairBody(slot) orelse continue;
            const copy = &copies[count - loose_count];
            copy.* = solid.state.*;
            solid.state = copy;
            bodies[count] = solid.fixed();
            count += 1;
        }
        bodies[count] = world.level.body();
        var found: [contact.max_contacts]contact.Pair = undefined;
        const pairs = collideAll(&world.level, bodies[0 .. count + 1], @intCast(count), &found, dt);
        var hits: [solver.max_hits]solver.Hit = undefined;
        _ = solver.solve(bodies[0 .. count + 1], pairs, dt, &hits);
    }

    pub fn snapshotSize(world: *const World) u32 {
        var size: u32 = 0;
        for (world.slots) |slot| size += 1 + stateSize(slot);
        return size;
    }

    // per slot its kind, a byte, then its car's state; out.len: snapshotSize
    pub fn snapshot(world: *const World, out: []u8) void {
        var cursor = out.ptr;
        for (&world.slots) |*slot| save(slot, &cursor);
    }

    fn save(slot: *const Slot, cursor: *[*]u8) void {
        cursor.*[0] = @backingInt(std.meta.activeTag(slot.*));
        cursor.* += 1;
        switch (slot.*) {
            .open => {},
            .d3 => |*d3| pack.move(&d3.state, cursor, .save),
            .dr1 => |*dr1| pack.move(&dr1.game.state, cursor, .save),
            .free => |*free| pack.move(&free.state, cursor, .save),
        }
    }

    // false, and nothing changed: another size, or other slots taken
    // (hole prop-restore :tags world :sev missing-system :needs (level-props)) restore needs the same slots taken; with the sim filling slots on wake, the snapshot must carry each slot's occupant (the level's prop index) and the moved-prop list
    pub fn restore(world: *World, source: []const u8) bool {
        if (source.len != world.snapshotSize()) return false;
        var at: usize = 0;
        for (world.slots) |slot| {
            if (source[at] != @backingInt(std.meta.activeTag(slot))) return false;
            var cursor = source.ptr + at + 1;
            const fits = switch (slot) {
                .open => true,
                .d3 => pack.fits(force.State, &cursor),
                .dr1 => pack.fits(dr1_car.State, &cursor),
                .free => pack.fits(body_model.State, &cursor),
            };
            if (!fits) return false; // an enum's bytes name no tag
            at += 1 + stateSize(slot);
        }
        var cursor = source.ptr;
        for (&world.slots) |*slot| {
            cursor += 1;
            switch (slot.*) {
                .open => {},
                .d3 => |*d3| pack.move(&d3.state, &cursor, .load),
                .dr1 => |*dr1| pack.move(&dr1.game.state, &cursor, .load),
                .free => |*free| pack.move(&free.state, &cursor, .load),
            }
        }
        return true;
    }

    // over the snapshot's bytes, a slot at a time
    pub fn hash(world: *const World) u64 {
        var hasher: std.hash.Wyhash = .init(0);
        var bytes: [max_slot_size]u8 = undefined;
        for (&world.slots) |*slot| {
            var cursor: [*]u8 = &bytes;
            save(slot, &cursor);
            hasher.update(bytes[0 .. 1 + stateSize(slot.*)]);
        }
        return hasher.final();
    }
};

comptime {
    std.debug.assert(@backingInt(Kind.open) == 0 and @backingInt(Kind.d3) == 1 and @backingInt(Kind.dr1) == 2 and @backingInt(Kind.free) == 3); // the snapshot's kind bytes
    std.debug.assert(max_slots + max_loose + 1 <= contact.max_bodies); // and the level
}
