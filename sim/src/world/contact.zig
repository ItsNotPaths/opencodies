// Contacts between bodies of the world (ws.md, workstream W). Not game correct: no tool checks it against a game.
const std = @import("std");
const body_model = @import("../shared/body.zig");
const chassis = @import("../shared/chassis.zig");
const gjk = @import("../shared/gjk.zig");
const vec = @import("../shared/vec.zig");

const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;
const cross = vec.cross;

pub const Body = struct { rigid: body_model.Body, hull: chassis.Hull, state: *body_model.State };

// what the first body of a contact meets
pub const Side = union(enum) {
    body: u16,
    static, // no motion, no mass: the track
};

pub const Pair = struct { first: u16, second: Side, contact: chassis.Contact }; // first < second; contact.normal: the way out for first; depth < 0: a gap

pub const max_bodies = 8; // a lobby
pub const per_pair = 8; // contacts a body pair keeps
pub const max_pairs = max_bodies * (max_bodies - 1) / 2 * per_pair; // every body pair fits

const max_corners = 1024; // all pieces of a hull
const merge = 0.05; // m, a contact this close to a kept one of its pair merges into it, the deeper stays
const max_ahead = 5.0; // m, the farthest a pair looks for contacts past the margins: 2 x 225 km/h in one step

// pairs a < b where the cores come closer than both margins plus the distance the pair can close in the next
// step (speculative contacts): one contact per piece pair, a's pieces first, merged by point; a full pair swaps
// its shallowest for a deeper one
pub fn collide(bodies: []const Body, out: []Pair, dt: f32) []Pair {
    var count: usize = 0;
    var world_a: [max_corners]V3 = undefined;
    var world_b: [max_corners]V3 = undefined;
    for (bodies, 0..) |body_a, index_a| {
        const all_a = place(body_a, &world_a);
        for (bodies[index_a + 1 ..], index_a + 1..) |body_b, index_b| {
            const all_b = place(body_b, &world_b);
            const range = body_a.hull.margin + body_b.hull.margin;
            const reach = range + @min(closing(body_a, all_a, body_b, all_b) * dt, max_ahead);
            if (!overlaps(bounds(all_a, reach), bounds(all_b, 0))) continue;
            const axes = body_a.state.axes ++ body_b.state.axes;
            const first = count;
            var at_a: usize = 0;
            for (body_a.hull.pieces, 0..) |piece_a, piece_index| {
                const corners_a = all_a[at_a..][0..piece_a.len];
                at_a += piece_a.len;
                var at_b: usize = 0;
                for (body_b.hull.pieces) |piece_b| {
                    const corners_b = all_b[at_b..][0..piece_b.len];
                    at_b += piece_b.len;
                    if (!overlaps(bounds(corners_a, reach), bounds(corners_b, 0))) continue;
                    var candidate = contact(corners_a, corners_b, all_a, all_b, &axes, body_b.hull.margin, range, reach) orelse continue;
                    candidate.piece = @intCast(piece_index);
                    const pair: Pair = .{ .first = @intCast(index_a), .second = .{ .body = @intCast(index_b) }, .contact = candidate };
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

// m/s, a bound on how fast any two points of the bodies approach
fn closing(body_a: Body, all_a: []const V3, body_b: Body, all_b: []const V3) f32 {
    const relative_velocity = body_a.state.velocity - body_b.state.velocity;
    return @sqrt(dot(relative_velocity, relative_velocity)) + spinSpeed(body_a, all_a) + spinSpeed(body_b, all_b);
}

fn spinSpeed(body: Body, corners: []const V3) f32 {
    var far: f32 = 0;
    for (corners) |corner| far = @max(far, dot(corner - body.state.position, corner - body.state.position));
    return @sqrt(dot(body.state.angular_velocity, body.state.angular_velocity) * far);
}

fn place(body: Body, buffer: *[max_corners]V3) []V3 {
    var count: usize = 0;
    for (body.hull.pieces) |piece| for (piece) |corner| {
        buffer[count] = vec.toWorld(body.state.axes, corner) + body.state.position;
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

// the closest points of the cores (GJK), out to reach. Cores that overlap push out along the axis on which the
// whole shapes overlap least: one way for all pieces, so a seam between two pieces is no way out. The point: the
// middle of where the pieces overlap across the normal, on b's margin
fn contact(corners_a: []const V3, corners_b: []const V3, hull_a: []const V3, hull_b: []const V3, axes: []const V3, margin_b: f32, range: f32, reach: f32) ?chassis.Contact {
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

// the middle of the overlap of the two spans along direction
fn middle(points_a: []const V3, points_b: []const V3, direction: V3) f32 {
    const span_a = span(points_a, direction);
    const span_b = span(points_b, direction);
    return (@max(span_a[0], span_b[0]) + @min(span_a[1], span_b[1])) * 0.5;
}

// the axis, toward a, with the largest gap between the point sets
fn way(points_a: []const V3, points_b: []const V3, axes: []const V3) V3 {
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
