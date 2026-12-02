// Car against car, hand-rolled. Not game correct: no telemetry with two cars exists, so no tool checks it
// against a game.
const std = @import("std");
const body_model = @import("../shared/body.zig");
const chassis = @import("../shared/chassis.zig");
const gjk = @import("../shared/gjk.zig");
const vec = @import("../shared/vec.zig");

const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;
const cross = vec.cross;

// (hole car-pair-friction :tags fork :sev tune) a guess; low, so that bodies slide apart and do not lock
pub const friction = 0.2;

pub const Car = struct { body: body_model.Body, hull: chassis.Hull, state: *body_model.State };

pub const Pair = struct { first: u16, second: u16, contact: chassis.Contact }; // a < b; contact.normal: the way out for a; depth < 0: a gap

pub const max_cars = 8; // a lobby
pub const per_pair = 8; // contacts a car pair keeps
pub const max_hits = max_cars * (max_cars - 1) / 2; // one per car pair
pub const max_pairs = max_hits * per_pair; // every pair fits

// a car pair that the solve pushed apart: impulse N s, the sum of its normal rows; speed m/s, closing along the mean
// normal before the solve
pub const Hit = extern struct { first: u32, second: u32, impulse: f32, speed: f32 };

const max_corners = 1024; // all pieces of a hull
const merge = 0.05; // m, a contact this close to a kept one of its pair merges into it, the deeper stays
const max_ahead = 5.0; // m, the farthest a pair looks for contacts past the margins: 2 x 225 km/h in one step

// as chassis
const constraint_mixing = 0.01;
const error_reduction = 0.2;
const slop = 0.003; // m
const max_push = 1.0; // m/s, the depth term of a normal row
const iterations = 5;
const project_slop = 0.02; // m, depth that the position pass leaves
const project_iterations = 3;

// (hole world-core :tags world :sev missing-system) car pairs only; statics and free bodies are not on this narrow phase and solve
// pairs a < b where the cores come closer than both margins plus the distance the pair can close in the next
// step (speculative contacts): one contact per piece pair, a's pieces first, merged by point; a full pair swaps
// its shallowest for a deeper one
pub fn collide(cars: []const Car, out: []Pair, dt: f32) []Pair {
    var count: usize = 0;
    var world_a: [max_corners]V3 = undefined;
    var world_b: [max_corners]V3 = undefined;
    for (cars, 0..) |car_a, index_a| {
        const all_a = place(car_a, &world_a);
        for (cars[index_a + 1 ..], index_a + 1..) |car_b, index_b| {
            const all_b = place(car_b, &world_b);
            const range = car_a.hull.margin + car_b.hull.margin;
            const reach = range + @min(closing(car_a, all_a, car_b, all_b) * dt, max_ahead);
            if (!overlaps(bounds(all_a, reach), bounds(all_b, 0))) continue;
            const axes = car_a.state.axes ++ car_b.state.axes;
            const first = count;
            var at_a: usize = 0;
            for (car_a.hull.pieces, 0..) |piece_a, piece_index| {
                const corners_a = all_a[at_a..][0..piece_a.len];
                at_a += piece_a.len;
                var at_b: usize = 0;
                for (car_b.hull.pieces) |piece_b| {
                    const corners_b = all_b[at_b..][0..piece_b.len];
                    at_b += piece_b.len;
                    if (!overlaps(bounds(corners_a, reach), bounds(corners_b, 0))) continue;
                    var candidate = contact(corners_a, corners_b, all_a, all_b, axes, car_b.hull.margin, range, reach) orelse continue;
                    candidate.piece = @intCast(piece_index);
                    const pair: Pair = .{ .first = @intCast(index_a), .second = @intCast(index_b), .contact = candidate };
                    const kept = out[first..count];
                    if (close(kept, candidate.point) orelse if (kept.len == per_pair) shallowest(kept) else null) |old| {
                        if (candidate.depth > old.contact.depth) old.* = pair;
                    } else if (count < out.len) {
                        out[count] = pair;
                        count += 1;
                    }
                }
            }
        }
    }
    return out[0..count];
}

fn close(kept: []Pair, point: V3) ?*Pair {
    for (kept) |*kept_pair| {
        const offset = kept_pair.contact.point - point;
        if (dot(offset, offset) < merge * merge) return kept_pair;
    }
    return null;
}

fn shallowest(kept: []Pair) *Pair {
    var low = &kept[0];
    for (kept[1..]) |*kept_pair| if (kept_pair.contact.depth < low.contact.depth) {
        low = kept_pair;
    };
    return low;
}

// m/s, a bound on how fast any two points of the cars approach
fn closing(car_a: Car, all_a: []const V3, car_b: Car, all_b: []const V3) f32 {
    const relative_velocity = car_a.state.velocity - car_b.state.velocity;
    return @sqrt(dot(relative_velocity, relative_velocity)) + spinSpeed(car_a, all_a) + spinSpeed(car_b, all_b);
}

fn spinSpeed(car: Car, corners: []const V3) f32 {
    var far: f32 = 0;
    for (corners) |corner| far = @max(far, dot(corner - car.state.position, corner - car.state.position));
    return @sqrt(dot(car.state.angular_velocity, car.state.angular_velocity) * far);
}

fn place(car: Car, buffer: *[max_corners]V3) []V3 {
    var count: usize = 0;
    for (car.hull.pieces) |piece| for (piece) |corner| {
        buffer[count] = vec.toWorld(car.state.axes, corner) + car.state.position;
        count += 1;
    };
    return buffer[0..count];
}

fn bounds(points: []const V3, margin: f32) [2]V3 {
    var low = points[0];
    var high = points[0];
    for (points[1..]) |point| {
        low = @min(low, point);
        high = @max(high, point);
    }
    return .{ low - splat(margin), high + splat(margin) };
}

fn overlaps(first: [2]V3, second: [2]V3) bool {
    return @reduce(.And, first[0] <= second[1]) and @reduce(.And, second[0] <= first[1]);
}

// as chassis.contact with b as the track: the closest points of the cores (GJK), out to reach. Cores that
// overlap push out along the body axis on which the whole hulls overlap least: one way for all pieces, so a
// seam between two pieces is no way out. The point: the middle of where the pieces overlap across the normal,
// on b's margin
fn contact(corners_a: []const V3, corners_b: []const V3, hull_a: []const V3, hull_b: []const V3, axes: [6]V3, margin_b: f32, range: f32, reach: f32) ?chassis.Contact {
    const near = gjk.closest(corners_b, corners_a);
    if (near.distance >= reach) return null;
    const normal, const depth = if (near.distance > 1e-4)
        .{ (near.second - near.first) / splat(near.distance), range - near.distance }
    else normal_and_depth: {
        const escape = way(hull_a, hull_b, axes);
        break :normal_and_depth .{ escape, range - gap(corners_a, corners_b, escape) };
    };
    const across_1 = vec.normalize(cross(if (@abs(normal[1]) <= 0.707) V3{ 0, 1, 0 } else V3{ 1, 0, 0 }, normal));
    const across_2 = cross(across_1, normal);
    const point = normal * splat(span(corners_b, normal)[1] + margin_b) + across_1 * splat(middle(corners_a, corners_b, across_1)) +
        across_2 * splat(middle(corners_a, corners_b, across_2));
    return .{ .point = point, .normal = normal, .depth = depth };
}

// the middle of the overlap of the two spans along dir
fn middle(points_a: []const V3, points_b: []const V3, direction: V3) f32 {
    const span_a = span(points_a, direction);
    const span_b = span(points_b, direction);
    return (@max(span_a[0], span_b[0]) + @min(span_a[1], span_b[1])) * 0.5;
}

// the axis, toward a, with the largest gap between the point sets
fn way(points_a: []const V3, points_b: []const V3, axes: [6]V3) V3 {
    var best: V3 = undefined;
    var most = -std.math.inf(f32);
    const apart = center(points_a) - center(points_b);
    for (axes) |axis| {
        const signed = if (dot(axis, apart) < 0) -axis else axis;
        const separation = gap(points_a, points_b, signed);
        if (separation > most) {
            most = separation;
            best = signed;
        }
    }
    return best;
}

fn gap(points_a: []const V3, points_b: []const V3, direction: V3) f32 {
    return span(points_a, direction)[0] - span(points_b, direction)[1]; // m, < 0 inside
}

fn center(points: []const V3) V3 {
    var sum = splat(0);
    for (points) |point| sum += point;
    return sum / splat(@floatFromInt(points.len));
}

fn span(points: []const V3, direction: V3) [2]f32 {
    var low = dot(points[0], direction);
    var high = low;
    for (points[1..]) |point| {
        low = @min(low, dot(point, direction));
        high = @max(high, dot(point, direction));
    }
    return .{ low, high };
}

// as chassis.solve with each row on both cars: a soft normal row per contact, then one friction patch per car
// pair, bound by the friction times the pair's normal sum. Then the position pass. The hits go in out, in pair order
pub fn solve(cars: []const Car, pairs: []const Pair, dt: f32, out: *[max_hits]Hit) []Hit {
    if (pairs.len == 0) return out[0..0];
    var rows: [max_pairs]Row = undefined;
    var patches: [max_pairs]Patch = undefined;
    var patch_count: usize = 0;
    for (pairs, rows[0..pairs.len], 0..) |pair, *row, pair_index| {
        const car_a = cars[pair.first];
        const car_b = cars[pair.second];
        const pair_contact = pair.contact;
        row.* = .at(pair, car_a.state.*, car_b.state.*, pair_contact.point, pair_contact.normal);
        if (pair_contact.depth < 0) {
            row.target = pair_contact.depth / dt; // a gap: stop only the approach that closes it in the next step
        } else {
            row.target = @min(error_reduction / dt * @max(pair_contact.depth - slop, 0), max_push);
            row.constraint_mixing = constraint_mixing / (dt * car_a.body.mass * car_b.body.mass / (car_a.body.mass + car_b.body.mass)); // the reduced mass
        }
        if (pair_index == 0 or pair.first != pairs[pair_index - 1].first or pair.second != pairs[pair_index - 1].second) {
            patches[patch_count] = .{ .from = pair_index, .to = pair_index };
            patch_count += 1;
        }
        patches[patch_count - 1].to = pair_index + 1;
    }
    for (patches[0..patch_count]) |*patch| patch.place(pairs, cars);
    for (0..iterations) |_| for (patches[0..patch_count]) |*patch| {
        var pressed: f32 = 0;
        for (rows[patch.from..patch.to]) |*row| {
            row.relax(cars, 0, row.high);
            pressed += row.sum;
        }
        for (&patch.rows) |*row| row.relax(cars, -friction * pressed, friction * pressed);
    };
    project(cars, pairs);
    var count: usize = 0;
    for (patches[0..patch_count]) |patch| {
        var impulse: f32 = 0;
        for (rows[patch.from..patch.to]) |row| impulse += row.sum;
        if (impulse <= 0) continue;
        const pair = pairs[patch.from];
        out[count] = .{ .first = pair.first, .second = pair.second, .impulse = impulse, .speed = patch.speed };
        count += 1;
    }
    return out[0..count];
}

// one row on two cars: dot(lin, v_a - v_b) + dot(ang_a, w_a) + dot(ang_b, w_b); impulses equal and opposite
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

    fn at(pair: Pair, state_a: body_model.State, state_b: body_model.State, point: V3, direction: V3) Row {
        return .{ .first = pair.first, .second = pair.second, .linear = direction, .angular_first = cross(point - state_a.position, direction), .angular_second = cross(direction, point - state_b.position) };
    }

    // a projected Gauss-Seidel step, as chassis
    fn relax(row: *Row, cars: []const Car, low: f32, high: f32) void {
        const car_a = cars[row.first];
        const car_b = cars[row.second];
        const turn_a = inverseInertia(car_a.body, car_a.state.*, row.angular_first);
        const turn_b = inverseInertia(car_b.body, car_b.state.*, row.angular_second);
        const denominator = dot(row.linear, row.linear) * (1 / car_a.body.mass + 1 / car_b.body.mass) + dot(row.angular_first, turn_a) + dot(row.angular_second, turn_b);
        const speed = dot(row.linear, car_a.state.velocity - car_b.state.velocity) + dot(row.angular_first, car_a.state.angular_velocity) + dot(row.angular_second, car_b.state.angular_velocity);
        const total = std.math.clamp(row.sum + (row.target - speed - row.constraint_mixing * row.sum) / (denominator + row.constraint_mixing), low, high);
        const change = total - row.sum;
        car_a.state.velocity += row.linear * splat(change / car_a.body.mass);
        car_a.state.angular_velocity += turn_a * splat(change);
        car_b.state.velocity -= row.linear * splat(change / car_b.body.mass);
        car_b.state.angular_velocity += turn_b * splat(change);
        row.sum = total;
    }
};

// a car pair's contacts pairs[from..to] and its friction rows: twist and two slides at the mean point and normal
const Patch = struct {
    from: usize,
    to: usize,
    rows: [3]Row = undefined,
    speed: f32 = 0, // m/s, closing at the mean point along the mean normal

    fn place(patch: *Patch, pairs: []const Pair, cars: []const Car) void {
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
        const axis: V3 = if (@abs(normal[1]) <= 0.707) .{ 0, 1, 0 } else .{ 1, 0, 0 };
        const slide = vec.normalize(cross(axis, normal));
        const pair = own[0];
        const state_a = cars[pair.first].state.*;
        const state_b = cars[pair.second].state.*;
        patch.speed = dot(normal, body_model.pointVelocity(state_b, point) - body_model.pointVelocity(state_a, point));
        patch.rows = .{
            .{ .first = pair.first, .second = pair.second, .linear = splat(0), .angular_first = normal, .angular_second = -normal },
            .at(pair, state_a, state_b, point, slide),
            .at(pair, state_a, state_b, point, cross(slide, normal)),
        };
    }
};

fn inverseInertia(body: body_model.Body, state: body_model.State, vector: V3) V3 {
    return vec.toWorld(state.axes, vec.toBody(state.axes, vector) / body.inertia);
}

// as chassis.project on both cars of a row: depth past the position slop goes in one step, shared by the
// inverse masses; the poses move, the velocities do not
fn project(cars: []const Car, pairs: []const Pair) void {
    var rows: [max_pairs]Row = undefined;
    var deep = false;
    for (pairs, rows[0..pairs.len]) |pair, *row| {
        row.* = .at(pair, cars[pair.first].state.*, cars[pair.second].state.*, pair.contact.point, pair.contact.normal);
        row.target = if (pair.contact.depth < 0) pair.contact.depth else @max(pair.contact.depth - project_slop, 0); // a gap may close
        deep = deep or pair.contact.depth >= project_slop;
    }
    if (!deep) return;
    var moved: [max_cars]body_model.State = undefined;
    var ghosts: [max_cars]Car = undefined;
    for (cars, moved[0..cars.len], ghosts[0..cars.len]) |car, *moved_state, *ghost| {
        moved_state.* = car.state.*;
        moved_state.velocity = splat(0);
        moved_state.angular_velocity = splat(0);
        ghost.* = .{ .body = car.body, .hull = car.hull, .state = moved_state };
    }
    for (0..project_iterations) |_| for (rows[0..pairs.len]) |*row| row.relax(ghosts[0..cars.len], 0, row.high);
    for (cars, moved[0..cars.len]) |car, moved_state| {
        const pushed = body_model.advance(moved_state, 1);
        car.state.position = pushed.position;
        car.state.axes = pushed.axes;
    }
}
