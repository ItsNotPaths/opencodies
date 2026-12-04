// The world of a match: one level and its cars in fixed slots (ws.md, workstream W). Made for an authoritative
// server with client rollback: every peer steps the same inputs by slot, restores the server's snapshots and
// compares hashes. Joins and leaves happen on steps the server has confirmed, so a rollback never crosses one: a
// restore needs the same slots taken. The world's level is a D3 level; a DR1 car borrows what its materials lack.
// Free bodies: solid ones take a slot and are in rollback; loose ones are not, and never push a solid one. Level props
// sleep where they lie, as statics, until a contact wakes one into a slot; the sleep rule hands the slot back.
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
const mesh_model = @import("../shared/mesh.zig");
const chassis = @import("../shared/chassis.zig");
const vec = @import("../shared/vec.zig");
const V3 = vec.V3;
const contact = @import("contact.zig");
const cast_model = @import("cast.zig");
const solver = @import("solver.zig");

const allocator = sim_model.allocator;
const Input = sim_model.Input;

pub const max_slot_count = 256; // cars and solid bodies; each world takes its own count, as 16 for D3, 64 for RBR
// (hole loose-props :tags world :sev missing-system) 16 loose places; RBR's cones and signs run to hundreds a stage: loose props asleep in the level, waking into a place, as the solid ones
pub const max_loose = 16;
const gravity = 9.81; // m/s^2
const contacts_per_body = 16; // a world's solve holds this many per body it can hold, as the 256 of 16 slots

pub const Slot = union(enum) {
    open,
    d3: D3,
    dr1: Dr1,
    free: Free, // a solid body
    prop: PropSlot, // an awake level prop
    hosted: Free, // a car its host steps, as RBR's in Odin: its velocity before the solve, its move after; the world only solves its contacts
};

// whose ground a cast finds: anyone's, or a slot's car's, whose own body is never its ground and which stands only on
// the kinds its kind meets
pub const Caster = union(enum) { any, slot: u32 };

// a cast's face: the level's triangle, a slot's body or a sleeping prop. velocity: the face's, at point
pub const Cast = struct { fraction: f32, point: V3, normal: V3, velocity: V3, on: union(enum) { level: u32, slot: u32, prop: u32 } };

fn slotKind(slot: Slot) contact.Kind {
    return switch (slot) {
        .open => unreachable, // a caster's slot holds a body
        .d3, .dr1, .hosted => .car,
        .free => .free,
        .prop => .prop,
    };
}

// a slot's body that the last step's solve pushed off the level: as solver.Hit, the normal the way out for the body
pub const LevelHit = extern struct { slot: u32, impulse: f32, speed: f32, point: [3]f32, normal: [3]f32 };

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

// a kind of level prop, its placements share it: its body, when a woken one sleeps again, and whether casts stand on
// it: not one the wheels go through, as RBR's cones and signs (its VerySoft, read only by the wheel probes)
pub const PropModel = struct { body: FreeBody, settle: Settle, ground: bool };

// RBR's rule: still for delay s, speed under speed m/s and spin under spin rad/s, resting on a body nothing moves.
// Or never: once woken it keeps its slot
pub const Settle = union(enum) {
    never,
    after: struct { delay: f32, speed: f32, spin: f32 },
};

// where a level prop is: asleep where the level placed it, asleep at a pose it was moved to, or awake in a slot.
// Asleep it has no motion and is a static to every body
pub const PropPlace = union(enum) { placed, asleep: body_model.State, awake: u32 };

// a level's props: their kinds, where the level placed each one and where each one is
pub const Props = struct {
    memory: std.heap.ArenaAllocator = .init(allocator), // the models' hulls
    models: []PropModel = &.{},
    model_of: []u32 = &.{}, // per prop, into models
    placements: []body_model.State = &.{}, // per prop, with no motion
    places: []PropPlace = &.{},
};

// an awake level prop: which prop, its state, how long it has been still
pub const PropSlot = struct {
    index: u32,
    state: body_model.State,
    still: f32, // s

    fn fall(prop: *PropSlot, dt: f32) void {
        prop.state.velocity[2] -= gravity * dt;
    }

    fn move(prop: *PropSlot, dt: f32) void {
        prop.state = body_model.advance(prop.state, dt);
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
const prop_size = pack.packedSize(PropSlot);
pub const max_slot_size: u32 = 1 + @max(d3_size, dr1_size, free_size, prop_size); // its kind, then its state
const moved_size = 4 + free_size; // a moved prop in the snapshot: its index, its pose

fn stateSize(slot: Slot) u32 {
    return switch (slot) {
        .open => 0,
        .d3 => d3_size,
        .dr1 => dr1_size,
        .free, .hosted => free_size,
        .prop => prop_size,
    };
}

// the contacts of bodies[0..level] and of the level, bodies[level]: the track's first, so a stack settles from the
// ground up, then the bodies' with each other
fn collideAll(world_level: *Level, meets: contact.Meets, bodies: []const contact.Body, level: u16, found: []contact.Pair, dt: f32) []contact.Pair {
    var count: usize = 0;
    if (world_level.track) |*track| count = contact.collideLevel(bodies, level, meets, track, world_level.surfaces, found, dt).len;
    count += contact.collide(bodies[0..level], meets, found[count..], dt).len;
    return found[0..count];
}


// a DR1 car's ground materials on level, by the track's material index; none without a track
fn dr1Ground(own: []const Material, level: *const Level) ![]dr1_ground.Material {
    if (level.track == null) return &.{};
    const views = try allocator.alloc(Material, level.materials.len);
    defer allocator.free(views);
    sim_model.fitMaterials(.dr1, own, level.materials, views);
    return sim_model.dr1Ground(views);
}

pub const World = struct {
    memory: std.heap.ArenaAllocator, // the slots and the room, sized once
    level: Level = .{},
    slots: []Slot,
    loose: [max_loose]?Free = @splat(null), // outside the snapshot
    hits: []solver.Hit, // of the last step, slot to slot
    hit_count: usize = 0,
    level_hits: []LevelHit, // of the last step, one per slot and surface it met
    level_hit_count: usize = 0,
    meets: contact.Meets = .{}, // which kinds collide: the match's setting, not in the snapshot
    props: Props = .{},
    room: Room,

    // a solve's working room for every body the world can hold: its slots, its loose places, its sleeping props and
    // the level. The contacts are the moving bodies': sleeping props meet nothing but them
    const Room = struct {
        bodies: []contact.Body,
        slot_of: []u32,
        sleeper_of: []u32, // a sleeping prop's body: its prop
        rested: []bool, // per slot, pushed off the level or a sleeping prop in the last solve
        copies: []body_model.State,
        before: []body_model.State, // the moving bodies' states before a solve that woke a prop
        claimed: []bool, // per prop, named once in a snapshot being restored
        found: []contact.Pair,
        hits: []solver.Hit,
        scratch: solver.Scratch,

        fn init(arena: std.mem.Allocator, slot_count: usize, prop_count: usize) !Room {
            const moving = slot_count + max_loose + 1;
            const bodies = moving + prop_count;
            const contacts = moving * contacts_per_body;
            return .{
                .bodies = try arena.alloc(contact.Body, bodies),
                .slot_of = try arena.alloc(u32, slot_count),
                .sleeper_of = try arena.alloc(u32, prop_count),
                .rested = try arena.alloc(bool, slot_count),
                .copies = try arena.alloc(body_model.State, slot_count),
                .before = try arena.alloc(body_model.State, slot_count),
                .claimed = try arena.alloc(bool, prop_count),
                .found = try arena.alloc(contact.Pair, contacts),
                .hits = try arena.alloc(solver.Hit, contacts),
                .scratch = try .init(arena, contacts, bodies),
            };
        }
    };

    // slot_count open slots, 1 up to max_slot_count
    pub fn init(slot_count: usize) !World {
        std.debug.assert(slot_count > 0 and slot_count <= max_slot_count);
        var memory: std.heap.ArenaAllocator = .init(allocator);
        errdefer memory.deinit();
        const arena = memory.allocator();
        const slots = try arena.alloc(Slot, slot_count);
        @memset(slots, .open);
        const room: Room = try .init(arena, slot_count, 0);
        return .{ .memory = memory, .slots = slots, .hits = try arena.alloc(solver.Hit, room.found.len), .level_hits = try arena.alloc(LevelHit, room.found.len), .room = room };
    }

    pub fn deinit(world: *World) void {
        for (0..world.slots.len) |slot| if (world.slots[slot] != .open) world.remove(slot);
        for (0..max_loose) |index| if (world.loose[index] != null) world.removeLoose(index);
        world.props.memory.deinit();
        world.level.deinit();
        world.memory.deinit();
    }

    // the level's props, all asleep where props places them; the world takes props. The old props go, awake ones
    // too. On an error nothing changed and props stays the caller's
    pub fn setProps(world: *World, props: Props) !void {
        const room: Room = try .init(world.memory.allocator(), world.slots.len, props.places.len);
        for (world.slots) |*slot| if (slot.* == .prop) {
            slot.* = .open;
        };
        world.props.memory.deinit();
        world.props = props;
        world.room = room;
    }

    // a slot's body in the pairs: a D3 car with a hull, a solid body, an awake prop
    fn pairBody(world: *World, slot: *Slot) ?contact.Body {
        return switch (slot.*) {
            .open, .dr1 => null,
            .d3 => |*d3| if (d3.car.hull) |hull| .of(d3.car.rigid(), hull, &d3.state.body, .car) else null,
            .free => |*free| free.contactBody(),
            .hosted => |*hosted| .of(hosted.body.rigid(), hosted.body.hull, &hosted.state, .car),
            .prop => |*prop| .of(world.propModel(prop.index).body.rigid(), world.propModel(prop.index).body.hull, &prop.state, .prop),
        };
    }

    fn propModel(world: *const World, index: u32) PropModel {
        return world.props.models[world.props.model_of[index]];
    }

    // a sleeping prop's pose; null: awake
    pub fn sleepingPose(world: *World, index: u32) ?*body_model.State {
        return switch (world.props.places[index]) {
            .placed => &world.props.placements[index],
            .asleep => |*pose| pose,
            .awake => null,
        };
    }

    // after bodies[0..count]: the sleeping props that a moving one of bodies[0..moving] can reach in the next step,
    // as bodies nothing moves; the new count
    fn gatherSleepers(world: *World, bodies: []contact.Body, moving: usize, count: usize, dt: f32) usize {
        var next = count;
        for (0..world.props.places.len) |index| {
            const pose = world.sleepingPose(@intCast(index)) orelse continue;
            const model = world.propModel(@intCast(index));
            const sleeper = contact.Body.of(model.body.rigid(), model.body.hull, pose, .prop).fixed();
            const box = contact.reachBox(sleeper, dt);
            for (bodies[0..moving]) |body| {
                if (!contact.overlaps(contact.reachBox(body, dt), box)) continue;
                bodies[next] = sleeper;
                world.room.sleeper_of[next - count] = @intCast(index);
                next += 1;
                break;
            }
        }
        return next;
    }

    // the nearest face along from -> to: the level's triangles met from in front, the slots' bodies and the sleeping
    // props, not the props that are no ground. A level of planes has no faces here; loose bodies are never ground, as they never push a solid body. A tie goes to the
    // level, then the slots, then the props, each by index
    pub fn cast(world: *World, from: V3, to: V3, caster: Caster) ?Cast {
        const ray = to - from;
        var best: ?Cast = null;
        if (world.level.track) |track| if (world.standsOn(caster, .level)) if (track.nearestFrontFace(from, to)) |hit| {
            best = .{ .fraction = hit.fraction, .point = from + ray * vec.splat(hit.fraction), .normal = track.triangles[hit.triangle].normal, .velocity = vec.splat(0), .on = .{ .level = hit.triangle } };
        };
        for (world.slots, 0..) |*slot, slot_index| {
            if (caster == .slot and caster.slot == slot_index) continue; // its own body
            const body = world.pairBody(slot) orelse continue;
            if (!world.standsOn(caster, body.kind)) continue;
            if (slot.* == .prop and !world.propModel(slot.prop.index).ground) continue;
            const face = cast_model.throughBody(body, from, ray) orelse continue;
            if (best != null and face.fraction >= best.?.fraction) continue;
            const point = from + ray * vec.splat(face.fraction);
            best = .{ .fraction = face.fraction, .point = point, .normal = face.normal, .velocity = body_model.pointVelocity(body.state.*, point), .on = .{ .slot = @intCast(slot_index) } };
        }
        if (!world.standsOn(caster, .prop)) return best;
        for (0..world.props.places.len) |index| {
            const pose = world.sleepingPose(@intCast(index)) orelse continue;
            const model = world.propModel(@intCast(index));
            if (!model.ground) continue;
            const face = cast_model.throughBody(.of(model.body.rigid(), model.body.hull, pose, .prop), from, ray) orelse continue;
            if (best != null and face.fraction >= best.?.fraction) continue;
            best = .{ .fraction = face.fraction, .point = from + ray * vec.splat(face.fraction), .normal = face.normal, .velocity = vec.splat(0), .on = .{ .prop = @intCast(index) } };
        }
        return best;
    }

    // a slot's car stands only on the kinds its kind meets
    fn standsOn(world: *const World, caster: Caster, kind: contact.Kind) bool {
        return switch (caster) {
            .any => true,
            .slot => |slot| world.meets.between(slotKind(world.slots[slot]), kind),
        };
    }

    // a push that would move the prop faster than it may move asleep wakes it: a hit, or a body's weight on it, not
    // the jitter of one resting against it. One that never sleeps again wakes on any push
    fn wakes(world: *const World, index: u32, impulse: f32) bool {
        const model = world.propModel(index);
        return switch (model.settle) {
            .never => impulse > 0,
            .after => |rule| impulse / model.body.mass > rule.speed,
        };
    }

    // a sleeping prop into the lowest open slot, falling as the others did this step; false: no slot open, it
    // stays asleep and a static for this contact
    fn wake(world: *World, index: u32, dt: f32) bool {
        const slot = for (world.slots, 0..) |slot, slot_index| {
            if (slot == .open) break slot_index;
        } else return false;
        var prop: PropSlot = .{ .index = index, .state = world.sleepingPose(index).?.*, .still = 0 };
        prop.fall(dt);
        world.slots[slot] = .{ .prop = prop };
        world.props.places[index] = .{ .awake = @intCast(slot) };
        return true;
    }

    // a woken prop that has kept still long enough on something nothing moves sleeps again where it is
    fn settle(world: *World, slot: usize, dt: f32) void {
        const prop = &world.slots[slot].prop;
        const rule = switch (world.propModel(prop.index).settle) {
            .never => return,
            .after => |rule| rule,
        };
        const state = prop.state;
        const slow = vec.dot(state.velocity, state.velocity) < rule.speed * rule.speed and vec.dot(state.angular_velocity, state.angular_velocity) < rule.spin * rule.spin;
        prop.still = if (slow and world.room.rested[slot]) prop.still + dt else 0;
        if (prop.still <= rule.delay) return;
        var pose = state;
        pose.velocity = @splat(0);
        pose.angular_velocity = @splat(0);
        world.props.places[prop.index] = .{ .asleep = pose };
        world.slots[slot] = .open;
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

    // a car its host steps, in an open slot
    pub fn addHosted(world: *World, slot: usize, car: Free) void {
        world.slots[slot] = .{ .hosted = car };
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

    // a level handed over as triangles (Level.setTriangles). On an error the old level stays
    pub fn setTriangles(world: *World, triangles: []const mesh_model.Triangle, surfaces: []const contact.Surface) !void {
        var next: Level = .{};
        errdefer next.deinit();
        try next.setTriangles(triangles, surfaces);
        try world.setLevel(next);
    }

    // a D3 or DR1 car in a slot: their wheels read a track's materials
    pub fn hasGameWheels(world: *const World) bool {
        for (world.slots) |slot| switch (slot) {
            .open, .free, .prop, .hosted => {},
            .d3, .dr1 => return true,
        };
        return false;
    }

    // the world takes level, and the DR1 cars fit to it; on an error nothing changed and level stays the caller's.
    // A level with no tyres for the D3 and DR1 wheels is refused while one of their cars is in
    pub fn setLevel(world: *World, level: Level) !void {
        if (level.tyres == .own and world.hasGameWheels()) return error.CarsNeedTyres;
        const fits = try allocator.alloc([]dr1_ground.Material, world.slots.len);
        defer allocator.free(fits);
        @memset(fits, &.{});
        errdefer for (fits) |fit| allocator.free(fit);
        for (world.slots, fits) |slot, *fit| switch (slot) {
            .open, .d3, .free, .prop, .hosted => {},
            .dr1 => |dr1| fit.* = try dr1Ground(dr1.materials, &level),
        };
        world.level.deinit();
        world.level = level;
        for (world.slots, fits) |*slot, fit| switch (slot.*) {
            .open, .d3, .free, .prop, .hosted => {},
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
            .free, .hosted => |*free| free.files.deinit(),
            .prop => |prop| { // asleep where it is
                var pose = prop.state;
                pose.velocity = @splat(0);
                pose.angular_velocity = @splat(0);
                world.props.places[prop.index] = .{ .asleep = pose };
            },
        }
        world.slots[slot] = .open;
    }

    // each body's own step in slot order (a car's vehicle step, a solid body's fall; a hosted car's host stepped it); then one solve over every
    // contact, the level's and the pairs', so a body held between a wall and another is solved against both; then the
    // solid bodies move and the still props sleep. The loose bodies are not stepped: a rollback steps again, they are
    // not in it (stepLoose)
    pub fn step(world: *World, inputs: []const Input, dt: f32) void {
        std.debug.assert(inputs.len == world.slots.len);
        for (world.slots, inputs) |*slot, input| switch (slot.*) {
            .open => {},
            .d3 => |*d3| sim_model.stepD3Vehicle(d3.car, &d3.state, &world.level, input, dt),
            .dr1 => |*dr1| if (world.level.track) |*track| dr1.game.step(dr1.car, track, input, dt), // DR1 needs a mesh
            .free => |*free| free.fall(dt),
            .prop => |*prop| prop.fall(dt),
            .hosted => {},
        };
        world.collideSolid(dt);
        for (world.slots, 0..) |*slot, slot_index| switch (slot.*) {
            .open, .d3, .dr1, .hosted => {},
            .free => |*free| free.move(dt),
            .prop => |*prop| {
                prop.move(dt);
                world.settle(slot_index, dt);
            },
        };
    }

    // once a real step, after step: the loose bodies against the level, each other and the solid ones
    pub fn stepLoose(world: *World, dt: f32) void {
        for (&world.loose) |*place| if (place.*) |*free| free.fall(dt);
        world.collideLoose(dt);
        for (&world.loose) |*place| if (place.*) |*free| free.move(dt);
    }

    // the slots' bodies against the level, each other and the sleeping props they reach, in one solve. A sleeping
    // prop the solve pushed hard enough wakes; then the moving bodies go back to where they were before it, and the contacts are
    // found and solved again with it awake, so it meets the level and its neighbours, which may wake in turn. A body
    // only near a sleeping prop, or resting against it, leaves it asleep. The hits kept by slot
    fn collideSolid(world: *World, dt: f32) void {
        const bodies = world.room.bodies;
        const slot_of = world.room.slot_of;
        var count: usize = 0;
        var moving: usize = undefined;
        var hits: []solver.Hit = undefined;
        while (true) {
            count = 0;
            for (world.slots, 0..) |*slot, slot_index| {
                bodies[count] = world.pairBody(slot) orelse continue;
                slot_of[count] = @intCast(slot_index);
                world.room.before[count] = bodies[count].state.*;
                count += 1;
            }
            moving = count;
            count = world.gatherSleepers(bodies, moving, count, dt);
            bodies[count] = world.level.body();
            const pairs = collideAll(&world.level, world.meets, bodies[0 .. count + 1], @intCast(count), world.room.found, dt);
            hits = solver.solve(bodies[0 .. count + 1], pairs, dt, world.room.scratch, world.room.hits);
            var woke = false;
            for (hits) |hit| {
                if (hit.second < moving or hit.second >= count) continue;
                const index = world.room.sleeper_of[hit.second - moving];
                if (world.props.places[index] != .awake and world.wakes(index, hit.impulse) and world.wake(index, dt)) woke = true;
            }
            if (!woke) break;
            for (bodies[0..moving], world.room.before[0..moving]) |body, state| body.state.* = state;
        }
        world.hit_count = 0;
        world.level_hit_count = 0;
        @memset(world.room.rested, false);
        for (hits) |hit| {
            if (hit.second >= moving) world.room.rested[slot_of[hit.first]] = true; // the level or a sleeping prop
            if (hit.second == count) {
                world.level_hits[world.level_hit_count] = .{ .slot = slot_of[hit.first], .impulse = hit.impulse, .speed = hit.speed, .point = hit.point, .normal = hit.normal };
                world.level_hit_count += 1;
                continue;
            }
            if (hit.second >= moving) continue; // (hole prop-hits :tags world :sev missing-system) a hit on a sleeping prop that found no slot open is not kept; damage reads none
            var slot_hit = hit;
            slot_hit.first = slot_of[hit.first];
            slot_hit.second = slot_of[hit.second];
            world.hits[world.hit_count] = slot_hit;
            world.hit_count += 1;
        }
    }

    // the loose bodies against the level, each other and the solid ones, in one solve. The solid ones are fixed
    // copies: no push reaches them, and nothing here can change their states. Their hits are not kept
    fn collideLoose(world: *World, dt: f32) void {
        const bodies = world.room.bodies;
        const copies = world.room.copies;
        var count: usize = 0;
        for (&world.loose) |*place| if (place.*) |*free| {
            bodies[count] = free.contactBody();
            count += 1;
        };
        const loose_count = count;
        if (loose_count == 0) return;
        for (world.slots) |*slot| {
            var solid = world.pairBody(slot) orelse continue;
            const copy = &copies[count - loose_count];
            copy.* = solid.state.*;
            solid.state = copy;
            bodies[count] = solid.fixed();
            count += 1;
        }
        count = world.gatherSleepers(bodies, loose_count, count, dt);
        bodies[count] = world.level.body();
        const pairs = collideAll(&world.level, world.meets, bodies[0 .. count + 1], @intCast(count), world.room.found, dt);
        _ = solver.solve(bodies[0 .. count + 1], pairs, dt, world.room.scratch, world.room.hits);
    }

    pub fn snapshotSize(world: *const World) u32 {
        var size: u32 = 0;
        for (world.slots) |slot| size += 1 + stateSize(slot);
        return size + 4 + world.movedCount() * moved_size;
    }

    // per slot its kind, a byte, then its state; then the props asleep where they were moved to, a count and each
    // one's index and pose, by index. The props asleep where placed are not in it. out.len: snapshotSize
    pub fn snapshot(world: *const World, out: []u8) void {
        var cursor = out.ptr;
        for (world.slots) |*slot| save(slot, &cursor);
        var count = world.movedCount();
        pack.move(&count, &cursor, .save);
        for (world.props.places, 0..) |*place, index| switch (place.*) {
            .placed, .awake => {},
            .asleep => |*pose| saveMoved(@intCast(index), pose, &cursor),
        };
    }

    fn movedCount(world: *const World) u32 {
        var count: u32 = 0;
        for (world.props.places) |place| count += @intFromBool(place == .asleep);
        return count;
    }

    fn save(slot: *const Slot, cursor: *[*]u8) void {
        cursor.*[0] = @backingInt(std.meta.activeTag(slot.*));
        cursor.* += 1;
        switch (slot.*) {
            .open => {},
            .d3 => |*d3| pack.move(&d3.state, cursor, .save),
            .dr1 => |*dr1| pack.move(&dr1.game.state, cursor, .save),
            .free, .hosted => |*free| pack.move(&free.state, cursor, .save),
            .prop => |*prop| pack.move(prop, cursor, .save),
        }
    }

    fn saveMoved(index: u32, pose: *const body_model.State, cursor: *[*]u8) void {
        var named = index;
        pack.move(&named, cursor, .save);
        pack.move(pose, cursor, .save);
    }

    // false, and nothing changed: the bytes not one whole snapshot, a car or solid body's slot taken or open
    // otherwise than in it, or a prop past the props or named twice. A slot may be open in one and hold a prop in
    // the other: the sim fills and empties those, so a rollback crosses wakes and sleeps
    pub fn restore(world: *World, source: []const u8) bool {
        if (!world.restorable(source)) return false;
        var cursor = source.ptr;
        @memset(world.props.places, .placed);
        for (world.slots, 0..) |*slot, slot_index| {
            const kind = std.enums.fromInt(Kind, cursor[0]).?; // restorable checked it
            cursor += 1;
            switch (kind) {
                .open => slot.* = .open,
                .d3 => pack.move(&slot.d3.state, &cursor, .load),
                .dr1 => pack.move(&slot.dr1.game.state, &cursor, .load),
                .free => pack.move(&slot.free.state, &cursor, .load),
                .hosted => pack.move(&slot.hosted.state, &cursor, .load),
                .prop => {
                    var prop: PropSlot = undefined;
                    pack.move(&prop, &cursor, .load);
                    slot.* = .{ .prop = prop };
                    world.props.places[prop.index] = .{ .awake = @intCast(slot_index) };
                },
            }
        }
        var count: u32 = undefined;
        pack.move(&count, &cursor, .load);
        for (0..count) |_| {
            var index: u32 = undefined;
            var pose: body_model.State = undefined;
            pack.move(&index, &cursor, .load);
            pack.move(&pose, &cursor, .load);
            world.props.places[index] = .{ .asleep = pose };
        }
        return true;
    }

    fn restorable(world: *World, source: []const u8) bool {
        @memset(world.room.claimed, false);
        var cursor = source.ptr;
        const end = source.ptr + source.len;
        for (world.slots) |slot| {
            if (cursor == end) return false;
            const kind = std.enums.fromInt(Kind, cursor[0]) orelse return false;
            const own = std.meta.activeTag(slot);
            const swaps = (kind == .open or kind == .prop) and (own == .open or own == .prop);
            if (kind != own and !swaps) return false;
            cursor += 1;
            const size = switch (kind) {
                .open => 0,
                .d3 => d3_size,
                .dr1 => dr1_size,
                .free, .hosted => free_size,
                .prop => prop_size,
            };
            if (end - cursor < size) return false;
            const state_start = cursor;
            const fits = switch (kind) {
                .open => true,
                .d3 => pack.fits(force.State, &cursor),
                .dr1 => pack.fits(dr1_car.State, &cursor),
                .free, .hosted => pack.fits(body_model.State, &cursor),
                .prop => pack.fits(PropSlot, &cursor) and world.claim(std.mem.readInt(u32, state_start[0..4], .little)),
            };
            if (!fits) return false; // an enum's bytes name no tag
        }
        if (end - cursor < 4) return false;
        const count = std.mem.readInt(u32, cursor[0..4], .little);
        cursor += 4;
        if (count > world.props.places.len or end - cursor != count * moved_size) return false;
        var last: ?u32 = null;
        for (0..count) |_| {
            const index = std.mem.readInt(u32, cursor[0..4], .little);
            if (last != null and index <= last.?) return false; // by index, once each
            if (!world.claim(index)) return false;
            last = index;
            cursor += moved_size;
        }
        return true;
    }

    // a prop a snapshot names: false when past the props or named before
    fn claim(world: *World, index: u32) bool {
        if (index >= world.props.places.len or world.room.claimed[index]) return false;
        world.room.claimed[index] = true;
        return true;
    }

    // over the snapshot's bytes, a slot and then a moved prop at a time
    pub fn hash(world: *const World) u64 {
        var hasher: std.hash.Wyhash = .init(0);
        var bytes: [max_slot_size]u8 = undefined;
        for (world.slots) |*slot| {
            var cursor: [*]u8 = &bytes;
            save(slot, &cursor);
            hasher.update(bytes[0 .. 1 + stateSize(slot.*)]);
        }
        var count = world.movedCount();
        var cursor: [*]u8 = &bytes;
        pack.move(&count, &cursor, .save);
        hasher.update(bytes[0..4]);
        for (world.props.places, 0..) |*place, index| switch (place.*) {
            .placed, .awake => {},
            .asleep => |*pose| {
                cursor = &bytes;
                saveMoved(@intCast(index), pose, &cursor);
                hasher.update(bytes[0..moved_size]);
            },
        };
        return hasher.final();
    }
};

comptime {
    std.debug.assert(@backingInt(Kind.open) == 0 and @backingInt(Kind.d3) == 1 and @backingInt(Kind.dr1) == 2 and @backingInt(Kind.free) == 3 and @backingInt(Kind.prop) == 4 and @backingInt(Kind.hosted) == 5); // the snapshot's kind bytes
}
