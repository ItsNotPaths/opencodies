// The velocity solve and position pass over the contacts of the world (ws.md, workstream W). Not game correct.
// One row for every pair: a static side is a body with inverse mass 0 and no motion
const std = @import("std");
const body_model = @import("../shared/body.zig");
const chassis = @import("../shared/chassis.zig");
const vec = @import("../shared/vec.zig");
const contact = @import("contact.zig");

const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;
const cross = vec.cross;
const Body = contact.Body;
const Pair = contact.Pair;

// (hole car-pair-friction :tags fork :sev tune) a guess; low, so that bodies slide apart and do not lock
pub const pair_friction = 0.2;

// a pair that the solve pushed apart, indexing the bodies given: impulse N s, the sum of its normal rows; point and
// normal: its contacts' mean, the normal the way out for first; speed m/s, closing along it before the solve. Each
// game's damage reads where its car was struck
pub const Hit = extern struct { first: u32, second: u32, impulse: f32, speed: f32, point: [3]f32, normal: [3]f32 };

const constraint_mixing = 0.01;
const error_reduction = 0.2;
const slop = 0.003; // m
const max_push = 1.0; // m/s, the depth term of a normal row
const iterations = 5;
const project_slop = 0.02; // m, depth that the position pass leaves
const project_iterations = 3;

// a solve's working room: rows and patches for its contacts, ghost states for its bodies. Made once by its owner
pub const Scratch = struct {
    rows: []Row,
    patches: []Patch,
    project_rows: []Row,
    moved: []body_model.State,
    ghosts: []Body,

    pub fn init(allocator: std.mem.Allocator, contacts: usize, bodies: usize) !Scratch {
        const rows = try allocator.alloc(Row, contacts);
        errdefer allocator.free(rows);
        const patches = try allocator.alloc(Patch, contacts);
        errdefer allocator.free(patches);
        const project_rows = try allocator.alloc(Row, contacts);
        errdefer allocator.free(project_rows);
        const moved = try allocator.alloc(body_model.State, bodies);
        errdefer allocator.free(moved);
        return .{ .rows = rows, .patches = patches, .project_rows = project_rows, .moved = moved, .ghosts = try allocator.alloc(Body, bodies) };
    }

    pub fn deinit(scratch: Scratch, allocator: std.mem.Allocator) void {
        allocator.free(scratch.rows);
        allocator.free(scratch.patches);
        allocator.free(scratch.project_rows);
        allocator.free(scratch.moved);
        allocator.free(scratch.ghosts);
    }
};

// working room on the stack, for a small solve
pub fn FixedScratch(comptime contacts: usize, comptime bodies: usize) type {
    return struct {
        rows: [contacts]Row = undefined,
        patches: [contacts]Patch = undefined,
        project_rows: [contacts]Row = undefined,
        moved: [bodies]body_model.State = undefined,
        ghosts: [bodies]Body = undefined,

        pub fn scratch(fixed: *@This()) Scratch {
            return .{ .rows = &fixed.rows, .patches = &fixed.patches, .project_rows = &fixed.project_rows, .moved = &fixed.moved, .ghosts = &fixed.ghosts };
        }
    };
}

// a soft normal row per contact, then one friction patch per run of pairs with the same two bodies on the same
// surface, bound by the friction times the patch's normal sum. Then the position pass. The hits go in out, in pair order, up to its length.
// scratch holds at least the pairs and the bodies
pub fn solve(bodies: []const Body, pairs: []const Pair, dt: f32, scratch: Scratch, out: []Hit) []Hit {
    std.debug.assert(pairs.len <= scratch.rows.len and bodies.len <= scratch.ghosts.len);
    if (pairs.len == 0) return out[0..0];
    const rows = scratch.rows;
    const patches = scratch.patches;
    var patch_count: usize = 0;
    for (pairs, rows[0..pairs.len], 0..) |pair, *row, pair_index| {
        const first = bodies[pair.first];
        const second = bodies[pair.second];
        const depth = pair.contact.depth;
        row.* = .at(pair, bodies, pair.contact.point, pair.contact.normal);
        // a gap: stop only the approach that closes it in the next step. One row on either side of depth 0, so a
        // contact just touching and one just apart are solved alike
        row.target = if (depth < 0) depth / dt else @min(error_reduction / dt * @max(depth - slop, 0), max_push);
        row.constraint_mixing = constraint_mixing * (first.inverse_mass + second.inverse_mass) / dt; // over the reduced mass
        // capped by the depth the contact reaches in this step if nothing stops it, so an impact can stop
        const relative = body_model.pointVelocity(first.state.*, pair.contact.point) - body_model.pointVelocity(second.state.*, pair.contact.point);
        const approach = @max(-dot(pair.contact.normal, relative), 0);
        row.high = softness(first.hull.softness, pair.surface.softness) * @max(depth + approach * dt, 0);
        if (pair_index == 0 or !samePatch(pair, pairs[pair_index - 1])) {
            patches[patch_count] = .{ .from = pair_index, .to = pair_index };
            patch_count += 1;
        }
        patches[patch_count - 1].to = pair_index + 1;
    }
    for (patches[0..patch_count]) |*patch| patch.place(pairs, bodies);
    for (0..iterations) |_| for (patches[0..patch_count]) |*patch| {
        var pressed: f32 = 0;
        for (rows[patch.from..patch.to]) |*row| {
            row.relax(bodies, 0, row.high);
            pressed += row.sum;
        }
        for (&patch.rows) |*row| row.relax(bodies, -patch.friction * pressed, patch.friction * pressed);
    };
    project(bodies, pairs, scratch);
    var count: usize = 0;
    for (patches[0..patch_count]) |patch| {
        var impulse: f32 = 0;
        for (rows[patch.from..patch.to]) |row| impulse += row.sum;
        if (impulse <= 0 or count == out.len) continue;
        const pair = pairs[patch.from];
        out[count] = .{ .first = pair.first, .second = pair.second, .impulse = impulse, .speed = patch.speed, .point = patch.point, .normal = patch.normal };
        count += 1;
    }
    return out[0..count];
}

// a patch is a run of contacts between the same two bodies on the same surface
fn samePatch(pair: Pair, before: Pair) bool {
    return pair.first == before.first and pair.second == before.second and std.meta.eql(pair.surface, before.surface);
}

// N s/m, two softnesses in series; a static's is infinite
fn softness(first: f32, second: f32) f32 {
    return 1 / (1 / first + 1 / second);
}

// one side of a row as the row sees it
const Motion = struct { inverse_mass: f32, velocity: V3, angular_velocity: V3, turn: V3 };

fn motion(body: Body, angular: V3) Motion {
    return .{ .inverse_mass = body.inverse_mass, .velocity = body.state.velocity, .angular_velocity = body.state.angular_velocity, .turn = inverseInertia(body, angular) };
}

fn push(body: Body, linear: V3, turn: V3, change: f32) void {
    body.state.velocity += linear * splat(change * body.inverse_mass);
    body.state.angular_velocity += turn * splat(change);
}

// one row on a pair: dot(linear, v_first - v_second) + dot(angular_first, w_first) + dot(angular_second, w_second);
// impulses equal and opposite
const Row = struct {
    first: u16,
    second: u16,
    linear: V3,
    angular_first: V3,
    angular_second: V3,
    target: f32 = 0, // target speed
    constraint_mixing: f32 = 0,
    high: f32 = std.math.inf(f32),
    sum: f32 = 0,

    fn at(pair: Pair, bodies: []const Body, point: V3, direction: V3) Row {
        return .{ .first = pair.first, .second = pair.second, .linear = direction, .angular_first = cross(point - bodies[pair.first].state.position, direction), .angular_second = cross(direction, point - bodies[pair.second].state.position) };
    }

    fn twist(pair: Pair, normal: V3) Row {
        return .{ .first = pair.first, .second = pair.second, .linear = splat(0), .angular_first = normal, .angular_second = -normal };
    }

    // a projected Gauss-Seidel step, as chassis
    fn relax(row: *Row, bodies: []const Body, low: f32, high: f32) void {
        const first = motion(bodies[row.first], row.angular_first);
        const second = motion(bodies[row.second], row.angular_second);
        const denominator = dot(row.linear, row.linear) * (first.inverse_mass + second.inverse_mass) + dot(row.angular_first, first.turn) + dot(row.angular_second, second.turn);
        const speed = dot(row.linear, first.velocity - second.velocity) + dot(row.angular_first, first.angular_velocity) + dot(row.angular_second, second.angular_velocity);
        const total = std.math.clamp(row.sum + (row.target - speed - row.constraint_mixing * row.sum) / (denominator + row.constraint_mixing), low, high);
        const change = total - row.sum;
        push(bodies[row.first], row.linear, first.turn, change);
        push(bodies[row.second], -row.linear, second.turn, change);
        row.sum = total;
    }
};

// a pair's contacts pairs[from..to] and its friction rows: twist and two slides at the mean point and normal
const Patch = struct {
    from: usize,
    to: usize,
    rows: [3]Row = undefined,
    point: V3 = splat(0), // the contacts' mean
    normal: V3 = splat(0), // the contacts' mean, the way out for first
    speed: f32 = 0, // m/s, closing at point along normal
    friction: f32 = 0,

    fn place(patch: *Patch, pairs: []const Pair, bodies: []const Body) void {
        const own = pairs[patch.from..patch.to];
        var point = splat(0);
        var normal = splat(0);
        for (own) |pair| {
            point += pair.contact.point;
            normal += pair.contact.normal;
        }
        const count = splat(@floatFromInt(own.len));
        point /= count;
        // normals that cancel: the first contact's, a real way out between the two (chassis.zig falls back to up)
        normal = if (vec.length(normal) > 1e-4) vec.normalize(normal / count) else own[0].contact.normal;
        const axis: V3 = if (@abs(normal[2]) <= 0.707) .{ 0, 0, 1 } else .{ 1, 0, 0 };
        const slide = vec.normalize(cross(axis, normal));
        const pair = own[0];
        const first = bodies[pair.first];
        const second = bodies[pair.second];
        patch.point = point;
        patch.normal = normal;
        patch.speed = dot(normal, body_model.pointVelocity(second.state.*, point) - body_model.pointVelocity(first.state.*, point));
        patch.friction = if (first.kind == .car and second.kind == .car) pair_friction else @sqrt(first.hull.friction * pair.surface.friction);
        // past the softer side's crush speed its front gives way and slides along: the friction falls as the impact grows,
        // as a tyre's grip falls past its peak, so a hard hit cannot pin a corner
        const crush_speed = @min(first.hull.crush_speed, pair.surface.crush_speed);
        if (patch.speed > crush_speed) patch.friction *= crush_speed / patch.speed;
        patch.rows = .{ .twist(pair, normal), .at(pair, bodies, point, slide), .at(pair, bodies, point, cross(slide, normal)) };
    }
};

fn inverseInertia(body: Body, vector: V3) V3 {
    return vec.toWorld(body.state.axes, vec.toBody(body.state.axes, vector) * body.inverse_inertia);
}

// depth past the position slop goes in one step, shared by the inverse masses; the poses move, the velocities do not
fn project(bodies: []const Body, pairs: []const Pair, scratch: Scratch) void {
    const rows = scratch.project_rows;
    var deep = false;
    for (pairs, rows[0..pairs.len]) |pair, *row| {
        row.* = .at(pair, bodies, pair.contact.point, pair.contact.normal);
        row.target = if (pair.contact.depth < 0) pair.contact.depth else @max(pair.contact.depth - project_slop, 0); // a gap may close
        deep = deep or pair.contact.depth >= project_slop;
    }
    if (!deep) return;
    const moved = scratch.moved;
    const ghosts = scratch.ghosts;
    for (bodies, moved[0..bodies.len], ghosts[0..bodies.len]) |body, *moved_state, *ghost| {
        moved_state.* = body.state.*;
        moved_state.velocity = splat(0);
        moved_state.angular_velocity = splat(0);
        ghost.* = body;
        ghost.state = moved_state;
    }
    for (0..project_iterations) |_| for (rows[0..pairs.len]) |*row| row.relax(ghosts[0..bodies.len], 0, row.high);
    for (bodies, moved[0..bodies.len]) |body, moved_state| {
        const pushed = body_model.advance(moved_state, 1);
        body.state.position = pushed.position;
        body.state.axes = pushed.axes;
    }
}
