// Contacts between bodies of the world (ws.md, workstream W). Not game correct: no tool checks it against a game.
const std = @import("std");
const body_model = @import("../shared/body.zig");
const chassis = @import("../shared/chassis.zig");
const gjk = @import("../shared/gjk.zig");
const mesh = @import("../shared/mesh.zig");
const vec = @import("../shared/vec.zig");

const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;
const cross = vec.cross;

pub const Body = struct { rigid: body_model.Body, hull: chassis.Hull, state: *body_model.State, kind: Kind = .car };

// a pair of cars keeps one point per piece pair and the pair friction, for their bits (tests/fork.zig). A pair with a
// free body adds a patch, so a body on another does not balance on one point, and takes the hulls' friction
// (hole collision-kinds :tags world :sev missing-system) every pair of kinds collides; no table of which kinds meet (car-car off for an RBR rally, on for D3 modes)
pub const Kind = enum { car, free };

// what the first body of a contact meets
pub const Side = union(enum) {
    body: u16,
    moving: u16, // moves, takes no push: a solid body against a loose one
    static, // no motion, no mass: the track
};

pub const Pair = struct { first: u16, second: Side, contact: chassis.Contact }; // first < second; contact.normal: the way out for first; depth < 0: a gap

pub const max_bodies = 32; // in one solve: a world's slots and its loose bodies
pub const per_pair = 8; // contacts a body pair keeps
pub const max_contacts = 256; // a solve's; when full, a collide keeps the ones it found first. 8 cars fit

pub const max_corners = 1024; // all pieces of a hull
const merge = 0.05; // m, a contact this close to a kept one of its pair merges into it, the deeper stays
const max_ahead = 5.0; // m, the farthest a pair looks for contacts past the margins: 2 x 225 km/h in one step
const max_faces = 4096;
const face_normal_cos = 0.7; // a contact this close to the face normal takes it, as chassis

// pairs a < b where the cores come closer than both margins plus the distance the pair can close in the next
// step (speculative contacts)
pub fn collide(bodies: []const Body, out: []Pair, dt: f32) []Pair {
    var count: usize = 0;
    var world_a: [max_corners]V3 = undefined;
    var world_b: [max_corners]V3 = undefined;
    for (bodies, 0..) |body_a, index_a| {
        const all_a = place(body_a, &world_a);
        for (bodies[index_a + 1 ..], index_a + 1..) |body_b, index_b| {
            count = collidePair(body_a, all_a, @intCast(index_a), body_b, place(body_b, &world_b), .{ .body = @intCast(index_b) }, out, count, dt);
        }
    }
    return out[0..count];
}

// as collide, each of bodies[0..moving_from] against each of bodies[moving_from..], which take no push
pub fn collideMoving(bodies: []const Body, moving_from: usize, out: []Pair, dt: f32) []Pair {
    var count: usize = 0;
    var world_a: [max_corners]V3 = undefined;
    var world_b: [max_corners]V3 = undefined;
    for (bodies[0..moving_from], 0..) |body_a, index_a| {
        const all_a = place(body_a, &world_a);
        for (bodies[moving_from..], moving_from..) |body_b, index_b| {
            count = collidePair(body_a, all_a, @intCast(index_a), body_b, place(body_b, &world_b), .{ .moving = @intCast(index_b) }, out, count, dt);
        }
    }
    return out[0..count];
}

// a's contacts with b after out[0..count], and the new count: one per piece pair, a's pieces first, and a patch
// when either takes one; merged by point, a full pair swaps its shallowest for a deeper one
fn collidePair(body_a: Body, all_a: []const V3, index_a: u16, body_b: Body, all_b: []const V3, second: Side, out: []Pair, count: usize, dt: f32) usize {
    const range = body_a.hull.margin + body_b.hull.margin;
    const reach = range + @min(closing(body_a, all_a, body_b, all_b) * dt, max_ahead);
    if (!overlaps(bounds(all_a, reach), bounds(all_b, 0))) return count;
    const axes = body_a.state.axes ++ body_b.state.axes;
    const patch = body_a.kind == .free or body_b.kind == .free;
    const first = count;
    var next = count;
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
            if (!patch) {
                next = keepInPair(out, first, next, .{ .first = index_a, .second = second, .contact = candidate });
                continue;
            }
            const face_b = faceOf(body_b.state.axes, candidate.normal);
            const face_a = faceOf(body_a.state.axes, candidate.normal);
            const reference_is_a = referenceIsA(face_a, face_b, candidate.normal);
            if (if (reference_is_a) face_a else face_b) |face| { // the face's normal, as the track's
                candidate.normal = face.axis;
                candidate.depth = range - gap(corners_a, corners_b, face.axis);
            }
            next = keepInPair(out, first, next, .{ .first = index_a, .second = second, .contact = candidate });
            if (reference_is_a) { // b's corners on a's face
                const face = face_a.?;
                const plane = span(corners_a, face.axis)[0];
                for (corners_b) |corner| {
                    const along = plane - dot(corner, face.axis);
                    if (!over(corner, along, corners_a, face.across, range, reach)) continue;
                    const point = corner + face.axis * splat(body_b.hull.margin);
                    next = keepInPair(out, first, next, .{ .first = index_a, .second = second, .contact = .{ .point = point, .normal = face.axis, .depth = range - along, .piece = @intCast(piece_index) } });
                }
            } else if (face_b) |face| { // a's corners on b's face
                const plane = span(corners_b, face.axis)[1];
                for (corners_a) |corner| {
                    const along = dot(corner, face.axis) - plane;
                    if (!over(corner, along, corners_b, face.across, range, reach)) continue;
                    const point = corner + face.axis * splat(plane + body_b.hull.margin - dot(corner, face.axis));
                    next = keepInPair(out, first, next, .{ .first = index_a, .second = second, .contact = .{ .point = point, .normal = face.axis, .depth = range - along, .piece = @intCast(piece_index) } });
                }
            }
        }
    }
    return next;
}

// a pair's contact after out[first..count], and the new count: one close to a kept one merges, the deeper stays;
// a full pair swaps its shallowest for a deeper one
fn keepInPair(out: []Pair, first: usize, count: usize, pair: Pair) usize {
    const kept = out[first..count];
    if (close(kept, pair.contact.point) orelse if (kept.len == per_pair) shallowest(kept) else null) |old| {
        if (pair.contact.depth > old.contact.depth) old.* = pair;
        return count;
    }
    if (count == out.len) return count;
    out[count] = pair;
    return count + 1;
}

// (hole stack-creep :tags world :sev tune) a stack of two moving bodies holds but walks, about 5 mm/s: the lower one
// rocks about its long axis while its track friction holds the contact point (tests/world.zig, the stack test)
// a face of a box-like piece that the normal meets: the body axis nearest it, signed along it, and the other two.
// A piece's face is its span on the axis: exact for a box on the body axes, the bounds of any other piece
const Face = struct { axis: V3, across: [2]V3 };

fn faceOf(axes: [3]V3, normal: V3) ?Face {
    for (0..3) |index| {
        const along = dot(axes[index], normal);
        if (@abs(along) > face_normal_cos) return .{ .axis = if (along < 0) -axes[index] else axes[index], .across = .{ axes[(index + 1) % 3], axes[(index + 2) % 3] } };
    }
    return null;
}

// the patch takes one face, so its rows push one way: b's, unless a's meets the normal clearly better, so two flat
// faces do not swap from step to step
fn referenceIsA(face_a: ?Face, face_b: ?Face, normal: V3) bool {
    const a = face_a orelse return false;
    const b = face_b orelse return true;
    return dot(a.axis, normal) > dot(b.axis, normal) + 0.02;
}

// a corner along from the other piece's face (< 0 inside) within reach and no deeper than the margins, and over the
// face: inside the other's span on the face's two other axes, or past it by no more than the margins, so a corner
// on an edge of a stack stays
fn over(corner: V3, along: f32, other: []const V3, across: [2]V3, range: f32, reach: f32) bool {
    if (along >= reach or along < -range) return false;
    for (across) |axis| {
        const extent = span(other, axis);
        const at = dot(corner, axis);
        if (at < extent[0] - range or at > extent[1] + range) return false;
    }
    return true;
}

// a hull from a file that the contacts can take: pieces with corners, max_corners in all, finite values, a positive
// softness
pub fn validHull(hull: chassis.Hull) bool {
    var corners: usize = 0;
    for (hull.pieces) |piece| {
        if (piece.len == 0) return false;
        corners += piece.len;
        for (piece) |corner| for (@as([3]f32, corner)) |value| if (!std.math.isFinite(value)) return false;
    }
    const finite = std.math.isFinite(hull.margin) and std.math.isFinite(hull.friction) and std.math.isFinite(hull.softness);
    return corners > 0 and corners <= max_corners and finite and hull.margin >= 0 and hull.friction >= 0 and hull.softness > 0;
}

// each body against the track triangles, as pairs: the cores closer than both margins plus what the body can
// close toward a face in the next step. Per piece and track chunk up to per_pair, merged by point
// (hole static-as-body :tags world :sev wrong-behavior) the track has its own contact routine and patch rule; a triangle should be a flat piece of a body with inverse mass 0 through collidePair, so a wall and an infinitely heavy box give the same contacts
pub fn collideTrack(bodies: []const Body, track: *const mesh.Mesh, out: []Pair, dt: f32) []Pair {
    var count: usize = 0;
    var chunks: [max_contacts]u16 = undefined;
    var world: [max_corners]V3 = undefined;
    var buffer: [max_faces]u32 = undefined;
    for (bodies, 0..) |body, body_index| {
        const all = place(body, &world);
        const range = body.hull.margin + chassis.track_margin;
        const spin = spinSpeed(body, all);
        const most_ahead = @min((vec.length(body.state.velocity) + spin) * dt, max_ahead);
        const low, const high = bounds(all, range + most_ahead);
        const faces = track.faces(low, high, &buffer);
        var at: usize = 0;
        for (body.hull.pieces, 0..) |piece, piece_index| {
            const corners = all[at..][0..piece.len];
            at += piece.len;
            const piece_low, const piece_high = bounds(corners, range + most_ahead);
            const first = count;
            for (faces) |face_index| {
                const face = track.triangles[face_index];
                if (!face.overlaps(piece_low, piece_high)) continue;
                const toward = @max(-dot(body.state.velocity, face.normal), 0) + spin; // m/s, closing on the face's plane
                const reach = range + @min(toward * dt, max_ahead);
                var candidate = faceContact(corners, all, face, body.state.axes, body.state.velocity, range, reach) orelse continue;
                candidate.piece = @intCast(piece_index);
                count = keepOnChunk(out, &chunks, first, count, .{ .first = @intCast(body_index), .second = .static, .contact = candidate }, face.chunk);
                if (dot(candidate.normal, face.normal) <= face_normal_cos) continue;
                for (corners) |corner| { // a patch, so a flat piece does not balance on one point
                    var extra = cornerContact(corner, face, range, reach) orelse continue;
                    extra.piece = @intCast(piece_index);
                    count = keepOnChunk(out, &chunks, first, count, .{ .first = @intCast(body_index), .second = .static, .contact = extra }, face.chunk);
                }
            }
        }
    }
    return out[0..count];
}

// a piece's contact on a chunk after out[0..count], and the new count: one close to a kept one of its chunk merges,
// the deeper stays; a chunk that holds per_pair swaps its shallowest for a deeper one
fn keepOnChunk(out: []Pair, chunks: []u16, first: usize, count: usize, pair: Pair, chunk: u16) usize {
    var held: usize = 0;
    var shallow: ?*Pair = null;
    for (out[first..count], chunks[first..count]) |*kept, kept_chunk| {
        if (kept_chunk != chunk) continue;
        const offset = kept.contact.point - pair.contact.point;
        if (dot(offset, offset) < merge * merge) {
            if (pair.contact.depth > kept.contact.depth) kept.* = pair;
            return count;
        }
        held += 1;
        if (shallow == null or kept.contact.depth < shallow.?.contact.depth) shallow = kept;
    }
    if (held == per_pair) {
        if (pair.contact.depth > shallow.?.contact.depth) shallow.?.* = pair;
        return count;
    }
    if (count == @min(out.len, chunks.len)) return count;
    out[count] = pair;
    chunks[count] = chunk;
    return count + 1;
}

// a corner over the face, within reach of its plane and no deeper than the margins: a contact along the face normal
fn cornerContact(corner: V3, face: mesh.Triangle, range: f32, reach: f32) ?chassis.Contact {
    const along = dot(face.normal, corner - face.corners[0]);
    if (along >= reach or along < -range) return null;
    const on_plane = corner - face.normal * splat(along);
    for (0..3) |index| {
        const edge = face.corners[(index + 1) % 3] - face.corners[index];
        if (dot(cross(edge, on_plane - face.corners[index]), face.normal) < 0) return null;
    }
    return .{ .point = on_plane + face.normal * splat(chassis.track_margin), .normal = face.normal, .depth = range - along };
}

// a piece against one face, out to reach; never a push toward the back of the face. Cores apart: the closest
// points (GJK), the face normal when the way out is near it. Cores that overlap: the way out of least overlap
// over the face normal, the body axes and the face edges across them, so the depth is never below the margins
fn faceContact(corners: []const V3, hull: []const V3, face: mesh.Triangle, axes: [3]V3, velocity: V3, range: f32, reach: f32) ?chassis.Contact {
    const near = gjk.closest(&face.corners, corners);
    if (near.distance >= reach) return null;
    if (near.distance > 1e-4) {
        const normal = (near.second - near.first) / splat(near.distance);
        const facing = dot(normal, face.normal);
        if (facing < 0) return null; // behind the face
        if (facing > face_normal_cos) {
            const along = dot(face.normal, near.second - near.first);
            return .{ .point = near.first + face.normal * splat(chassis.track_margin), .normal = face.normal, .depth = range - along };
        }
        return .{ .point = near.first + normal * splat(chassis.track_margin), .normal = normal, .depth = range - near.distance };
    }
    var candidates: [13]V3 = undefined;
    var count: usize = 0;
    for (axes) |axis| {
        candidates[count] = axis;
        count += 1;
        for (0..3) |index| {
            const across = cross(face.corners[(index + 1) % 3] - face.corners[index], axis);
            if (vec.length(across) < 1e-4) continue;
            candidates[count] = vec.normalize(across);
            count += 1;
        }
    }
    const references = [3]V3{ face.normal, -velocity, center(hull) - center(&face.corners) };
    var escape = face.normal;
    var most = gap(hull, &face.corners, face.normal);
    for (candidates[0..count]) |axis| {
        const signed = signedBy(axis, references);
        const separation = gap(hull, &face.corners, signed);
        if (separation > most) {
            most = separation;
            escape = signed;
        }
    }
    const depth = range - gap(corners, &face.corners, escape);
    return .{ .point = contactPoint(corners, &face.corners, escape, chassis.track_margin), .normal = escape, .depth = depth };
}

// the axis signed by the first reference it is not square to: the face's front, against the motion, toward the body
fn signedBy(axis: V3, references: [3]V3) V3 {
    for (references) |reference| {
        const along = dot(axis, reference);
        if (@abs(along) > 1e-3) return if (along < 0) -axis else axis;
    }
    return axis;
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
    return .{ .point = contactPoint(corners_a, corners_b, normal, margin_b), .normal = normal, .depth = depth };
}

// on b's margin along normal, the middle of where the point sets overlap across it
fn contactPoint(points_a: []const V3, points_b: []const V3, normal: V3, margin_b: f32) V3 {
    const across_1 = vec.normalize(cross(if (@abs(normal[2]) <= 0.707) V3{ 0, 0, 1 } else V3{ 1, 0, 0 }, normal));
    const across_2 = cross(across_1, normal);
    return normal * splat(span(points_b, normal)[1] + margin_b) + across_1 * splat(middle(points_a, points_b, across_1)) +
        across_2 * splat(middle(points_a, points_b, across_2));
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
