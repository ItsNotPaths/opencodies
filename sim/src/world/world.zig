// The world of a match: one level and its cars in fixed slots (ws.md, workstream W). Made for an authoritative
// server with client rollback: every peer steps the same inputs by slot, restores the server's snapshots and
// compares hashes. Joins and leaves happen on steps the server has confirmed, so a rollback never crosses one: a
// restore needs the same slots taken.
const std = @import("std");
const sim_model = @import("../sim.zig");
const body_model = @import("../shared/body.zig");
const force = @import("../d3/force.zig");
const pack = @import("../shared/pack.zig");
const Car = @import("../car.zig").Car;
const Level = @import("level.zig").Level;
const contact = @import("contact.zig");
const solver = @import("solver.zig");

const allocator = sim_model.allocator;
const Input = sim_model.Input;

pub const max_slots = contact.max_bodies;

pub const Slot = union(enum) {
    open,
    d3: D3,
};

pub const D3 = struct {
    car: Car,
    state: force.State,
    files: std.heap.ArenaAllocator, // holds the car when it came from a file
};

const Kind = std.meta.Tag(Slot);
const d3_size = pack.packedSize(force.State);
pub const max_snapshot_size = max_slots * (1 + d3_size);

pub const World = struct {
    level: Level = .{},
    slots: [max_slots]Slot = @splat(.open),
    hits: [solver.max_hits]solver.Hit = undefined, // of the last step, slot to slot
    hit_count: usize = 0,

    pub fn deinit(world: *World) void {
        for (0..max_slots) |slot| if (world.slots[slot] != .open) world.remove(slot);
        world.level.deinit();
    }

    // a D3 car at rest at the pose in an open slot; the slot owns files
    pub fn addD3(world: *World, slot: usize, car: Car, files: std.heap.ArenaAllocator, pose: body_model.State) void {
        var state: force.State = .{ .body = pose, .engine = .{ .rate = car.engine.idle, .mean = car.engine.idle } };
        force.rest(car, &state);
        world.slots[slot] = .{ .d3 = .{ .car = car, .state = state, .files = files } };
    }

    pub fn remove(world: *World, slot: usize) void {
        switch (world.slots[slot]) {
            .open => {},
            .d3 => |*d3| d3.files.deinit(),
        }
        world.slots[slot] = .open;
    }

    // each car's vehicle step with its hull against the level, in slot order, then the car pairs
    pub fn step(world: *World, inputs: *const [max_slots]Input, dt: f32) void {
        for (&world.slots, inputs) |*slot, input| switch (slot.*) {
            .open => {},
            .d3 => |*d3| {
                force.step(d3.car, &d3.state, input, world.level.surface(), dt);
                force.drawWheels(d3.car, &d3.state);
                world.level.collide(d3.car, &d3.state.body, dt);
            },
        };
        world.collidePairs(dt);
    }

    // as sim_collide_cars: the cars with a hull push each other apart
    fn collidePairs(world: *World, dt: f32) void {
        var bodies: [max_slots]contact.Body = undefined;
        var slot_of: [max_slots]u32 = undefined;
        var count: usize = 0;
        for (&world.slots, 0..) |*slot, slot_index| switch (slot.*) {
            .open => {},
            .d3 => |*d3| {
                const hull = d3.car.hull orelse continue;
                bodies[count] = .{ .rigid = d3.car.rigid(), .hull = hull, .state = &d3.state.body };
                slot_of[count] = @intCast(slot_index);
                count += 1;
            },
        };
        var found: [contact.max_pairs]contact.Pair = undefined;
        const pairs = contact.collide(bodies[0..count], &found, dt);
        const hits = solver.solve(bodies[0..count], pairs, dt, &world.hits);
        for (hits) |*hit| {
            hit.first = slot_of[hit.first];
            hit.second = slot_of[hit.second];
        }
        world.hit_count = hits.len;
    }

    pub fn snapshotSize(world: *const World) u32 {
        var size: u32 = 0;
        for (world.slots) |slot| size += 1 + switch (slot) {
            .open => 0,
            .d3 => d3_size,
        };
        return size;
    }

    // per slot its kind, a byte, then its car's state; out.len: snapshotSize
    pub fn snapshot(world: *const World, out: []u8) void {
        var cursor = out.ptr;
        for (&world.slots) |*slot| {
            cursor[0] = @backingInt(std.meta.activeTag(slot.*));
            cursor += 1;
            switch (slot.*) {
                .open => {},
                .d3 => |*d3| pack.move(&d3.state, &cursor, .save),
            }
        }
    }

    // false, and nothing changed: another size, or other slots taken
    pub fn restore(world: *World, source: []const u8) bool {
        if (source.len != world.snapshotSize()) return false;
        var at: usize = 0;
        for (world.slots) |slot| {
            if (source[at] != @backingInt(std.meta.activeTag(slot))) return false;
            at += 1 + switch (slot) {
                .open => 0,
                .d3 => d3_size,
            };
        }
        var cursor = source.ptr;
        for (&world.slots) |*slot| {
            cursor += 1;
            switch (slot.*) {
                .open => {},
                .d3 => |*d3| pack.move(&d3.state, &cursor, .load),
            }
        }
        return true;
    }

    // over the snapshot's bytes
    pub fn hash(world: *const World) u64 {
        var bytes: [max_snapshot_size]u8 = undefined;
        const size = world.snapshotSize();
        world.snapshot(bytes[0..size]);
        return std.hash.Wyhash.hash(0, bytes[0..size]);
    }
};

comptime {
    std.debug.assert(@backingInt(Kind.open) == 0 and @backingInt(Kind.d3) == 1); // the snapshot's kind bytes
}
