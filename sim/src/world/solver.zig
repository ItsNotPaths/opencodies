// The velocity solve and position pass over the contacts of the world (ws.md, workstream W). Not game correct.
const std = @import("std");
const body_model = @import("../shared/body.zig");
const vec = @import("../shared/vec.zig");
const contact = @import("contact.zig");

const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;
const cross = vec.cross;
const Body = contact.Body;
const Side = contact.Side;
const Pair = contact.Pair;

// (hole car-pair-friction :tags fork :sev tune) a guess; low, so that bodies slide apart and do not lock
pub const pair_friction = 0.2;
const track_friction = 0.55; // the track material [measured], as chassis

pub const max_hits = contact.max_bodies * (contact.max_bodies - 1) / 2; // one per body pair

// a body pair that the solve pushed apart: impulse N s, the sum of its normal rows; speed m/s, closing along the mean
// normal before the solve
// (hole hit-point :tags world :sev missing-system) a hit has no point or normal, and none for a static pair; each game's damage needs where its car was struck
pub const Hit = extern struct { first: u32, second: u32, impulse: f32, speed: f32 };

const constraint_mixing = 0.01;
const error_reduction = 0.2;
const slop = 0.003; // m
const max_push = 1.0; // m/s, the depth term of a normal row
const iterations = 5;
const project_slop = 0.02; // m, depth that the position pass leaves
const project_iterations = 3;

// a soft normal row per contact, then one friction patch per run of pairs with the same two sides, bound by the
// friction times the patch's normal sum. Then the position pass. The hits of body pairs go in out, in pair order
pub fn solve(bodies: []const Body, pairs: []const Pair, dt: f32, out: *[max_hits]Hit) []Hit {
    if (pairs.len == 0) return out[0..0];
    var rows: [contact.max_contacts]Row = undefined;
    var patches: [contact.max_contacts]Patch = undefined;
    var patch_count: usize = 0;
    for (pairs, rows[0..pairs.len], 0..) |pair, *row, pair_index| {
        const first = bodies[pair.first];
        const depth = pair.contact.depth;
        row.* = .at(pair, bodies, pair.contact.point, pair.contact.normal);
        if (depth < 0) {
            row.target = depth / dt; // a gap: stop only the approach that closes it in the next step
        } else {
            row.target = @min(error_reduction / dt * @max(depth - slop, 0), max_push);
            switch (pair.second) {
                .body => |index| {
                    const second = bodies[index];
                    row.constraint_mixing = constraint_mixing / (dt * first.rigid.mass * second.rigid.mass / (first.rigid.mass + second.rigid.mass)); // the reduced mass
                },
                .moving => row.constraint_mixing = constraint_mixing / (dt * first.rigid.mass), // takes no push: the first's mass
                // (hole static-as-body) a static side's own rules: this cap and track_friction; a static side should be zeros through the one row (its friction from its material), so a wall and an inverse-mass-0 box give bit-equal results (a test)
                .static => {
                    row.constraint_mixing = constraint_mixing / (dt * first.rigid.mass);
                    // capped by the depth the contact reaches in this step if nothing stops it, so an impact can stop
                    const approach = @max(-dot(pair.contact.normal, body_model.pointVelocity(first.state.*, pair.contact.point)), 0);
                    row.high = first.hull.softness * (depth + approach * dt);
                },
            }
        }
        if (pair_index == 0 or pair.first != pairs[pair_index - 1].first or !std.meta.eql(pair.second, pairs[pair_index - 1].second)) {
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
    project(bodies, pairs);
    var count: usize = 0;
    for (patches[0..patch_count]) |patch| {
        var impulse: f32 = 0;
        for (rows[patch.from..patch.to]) |row| impulse += row.sum;
        if (impulse <= 0) continue;
        const pair = pairs[patch.from];
        switch (pair.second) {
            .body => |second| {
                out[count] = .{ .first = pair.first, .second = second, .impulse = impulse, .speed = patch.speed };
                count += 1;
            },
            .moving, .static => {},
        }
    }
    return out[0..count];
}

// one side of a row as the row sees it; a static side has none of it
const Motion = struct { inverse_mass: f32 = 0, velocity: V3 = splat(0), angular_velocity: V3 = splat(0), turn: V3 = splat(0) };

fn motion(bodies: []const Body, side: Side, angular: V3) Motion {
    return switch (side) {
        .body => |index| .{
            .inverse_mass = 1 / bodies[index].rigid.mass,
            .velocity = bodies[index].state.velocity,
            .angular_velocity = bodies[index].state.angular_velocity,
            .turn = inverseInertia(bodies[index].rigid, bodies[index].state.*, angular),
        },
        .moving => |index| .{ .velocity = bodies[index].state.velocity, .angular_velocity = bodies[index].state.angular_velocity },
        .static => .{},
    };
}

fn push(bodies: []const Body, side: Side, linear: V3, turn: V3, change: f32) void {
    switch (side) {
        .body => |index| {
            bodies[index].state.velocity += linear * splat(change / bodies[index].rigid.mass);
            bodies[index].state.angular_velocity += turn * splat(change);
        },
        .moving, .static => {},
    }
}

// one row on a pair: dot(linear, v_first - v_second) + dot(angular_first, w_first) + dot(angular_second, w_second);
// impulses equal and opposite
const Row = struct {
    first: u16,
    second: Side,
    linear: V3,
    angular_first: V3,
    angular_second: V3,
    target: f32 = 0, // target speed
    constraint_mixing: f32 = 0,
    high: f32 = std.math.inf(f32),
    sum: f32 = 0,

    fn at(pair: Pair, bodies: []const Body, point: V3, direction: V3) Row {
        const angular_second = switch (pair.second) {
            .body, .moving => |index| cross(direction, point - bodies[index].state.position),
            .static => splat(0),
        };
        return .{ .first = pair.first, .second = pair.second, .linear = direction, .angular_first = cross(point - bodies[pair.first].state.position, direction), .angular_second = angular_second };
    }

    fn twist(pair: Pair, normal: V3) Row {
        const angular_second = switch (pair.second) {
            .body, .moving => -normal,
            .static => splat(0),
        };
        return .{ .first = pair.first, .second = pair.second, .linear = splat(0), .angular_first = normal, .angular_second = angular_second };
    }

    // a projected Gauss-Seidel step, as chassis
    fn relax(row: *Row, bodies: []const Body, low: f32, high: f32) void {
        const first = motion(bodies, .{ .body = row.first }, row.angular_first);
        const second = motion(bodies, row.second, row.angular_second);
        const denominator = dot(row.linear, row.linear) * (first.inverse_mass + second.inverse_mass) + dot(row.angular_first, first.turn) + dot(row.angular_second, second.turn);
        const speed = dot(row.linear, first.velocity - second.velocity) + dot(row.angular_first, first.angular_velocity) + dot(row.angular_second, second.angular_velocity);
        const total = std.math.clamp(row.sum + (row.target - speed - row.constraint_mixing * row.sum) / (denominator + row.constraint_mixing), low, high);
        const change = total - row.sum;
        push(bodies, .{ .body = row.first }, row.linear, first.turn, change);
        push(bodies, row.second, -row.linear, second.turn, change);
        row.sum = total;
    }
};

// a pair's contacts pairs[from..to] and its friction rows: twist and two slides at the mean point and normal
const Patch = struct {
    from: usize,
    to: usize,
    rows: [3]Row = undefined,
    speed: f32 = 0, // m/s, closing at the mean point along the mean normal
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
        const second_velocity = switch (pair.second) {
            .body, .moving => |index| body_model.pointVelocity(bodies[index].state.*, point),
            .static => splat(0),
        };
        patch.speed = dot(normal, second_velocity - body_model.pointVelocity(first.state.*, point));
        patch.friction = switch (pair.second) {
            .body, .moving => |index| if (first.kind == .car and bodies[index].kind == .car) pair_friction else @sqrt(first.hull.friction * bodies[index].hull.friction),
            .static => @sqrt(first.hull.friction * track_friction),
        };
        patch.rows = .{ .twist(pair, normal), .at(pair, bodies, point, slide), .at(pair, bodies, point, cross(slide, normal)) };
    }
};

fn inverseInertia(rigid: body_model.Body, state: body_model.State, vector: V3) V3 {
    return vec.toWorld(state.axes, vec.toBody(state.axes, vector) / rigid.inertia);
}

// depth past the position slop goes in one step, shared by the inverse masses; the poses move, the velocities do not
fn project(bodies: []const Body, pairs: []const Pair) void {
    var rows: [contact.max_contacts]Row = undefined;
    var deep = false;
    for (pairs, rows[0..pairs.len]) |pair, *row| {
        row.* = .at(pair, bodies, pair.contact.point, pair.contact.normal);
        row.target = if (pair.contact.depth < 0) pair.contact.depth else @max(pair.contact.depth - project_slop, 0); // a gap may close
        deep = deep or pair.contact.depth >= project_slop;
    }
    if (!deep) return;
    var moved: [contact.max_bodies]body_model.State = undefined;
    var ghosts: [contact.max_bodies]Body = undefined;
    for (bodies, moved[0..bodies.len], ghosts[0..bodies.len]) |body, *moved_state, *ghost| {
        moved_state.* = body.state.*;
        moved_state.velocity = splat(0);
        moved_state.angular_velocity = splat(0);
        ghost.* = .{ .rigid = body.rigid, .hull = body.hull, .state = moved_state };
    }
    for (0..project_iterations) |_| for (rows[0..pairs.len]) |*row| row.relax(ghosts[0..bodies.len], 0, row.high);
    for (bodies, moved[0..bodies.len]) |body, moved_state| {
        const pushed = body_model.advance(moved_state, 1);
        body.state.position = pushed.position;
        body.state.axes = pushed.axes;
    }
}
