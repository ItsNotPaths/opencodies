const std = @import("std");
const vec = @import("vec.zig");
const body_model = @import("body.zig");
const mesh = @import("mesh.zig");
const gjk = @import("gjk.zig");

const Mesh = mesh.Mesh;
const Triangle = mesh.Triangle;
const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;
const cross = vec.cross;
const toBody = vec.toBody;
const toWorld = vec.toWorld;

pub const Piece = []const V3; // the corners of a convex shape, body frame

// (hole crush-speed :tags world :sev tune) one value for every game's hulls, tuned on RBR's Xsara at 50 mph and 45 degrees
pub const default_crush_speed = 5.0; // m/s

pub const Hull = struct {
    pieces: []const Piece,
    margin: f32, // m the shapes reach past their corners
    friction: f32, // the body material; the track's joins it in a geometric mean
    softness: f32, // N s/m: the normal impulse per m of depth that a contact may give [stub]
    impact_softness: ?[]const f32 = null, // the softness divides by this, by impact speed in steps of 10 mph; null: 1
    crush_speed: f32 = default_crush_speed, // m/s closing past which the body gives way and slides; infinite: rigid
};

pub const Contact = struct { point: V3, normal: V3, depth: f32, piece: u16 = 0 }; // normal: the way out for the car

// the rigid-body world around the car (island +0xd0..+0xf4, the material pair of 0x80c2f0)
pub const track_margin = 0.02; // shape+0xd8 of a track triangle, 0xfb49e8
const track_friction = 0.55; // the track material [measured]
const constraint_mixing = 0.01;
const error_reduction = 0.2;
const slop = 0.003; // m
const max_push = 1.0; // m/s, the depth term of a normal row
const iterations = 5;
const project_slop = 0.02; // m, depth that the position pass leaves
const project_iterations = 3;

const reach = 0.5; // m, deepest a hull corner may sit behind a face and still count when the cores overlap
const face_normal_cos = 0.7;
const max_contacts = 256;
const max_faces = 4096;
const max_corners = 1024; // all pieces of a hull

// D3's world stages 2-5 after the vehicle step (ghidra-physics.md §16): contacts, the velocity solve, the position pass
pub fn step(body: body_model.Body, hull: Hull, state: *body_model.State, track: *const Mesh, dt: f32) void {
    var found: [max_contacts]Contact = undefined;
    const contacts = collide(hull, state.*, track, &found);
    if (contacts.len == 0) return;
    solve(body, hull, state, contacts, dt);
    const pushed = project(body, state.*, contacts);
    state.position = pushed.position;
    state.axes = pushed.axes;
}

// 0x86a0f0 / 0x852380: where the cores come closer than both margins; the deepest per piece and track chunk
pub fn collide(hull: Hull, state: body_model.State, track: *const Mesh, out: []Contact) []Contact {
    var chunks: [max_contacts]u16 = undefined;
    const range = hull.margin + track_margin;
    var world: [max_corners]V3 = undefined;
    var corner_count: usize = 0;
    for (hull.pieces) |piece| for (piece) |corner| {
        world[corner_count] = toWorld(state.axes, corner) + state.position;
        corner_count += 1;
    };
    const low, const high = bounds(world[0..corner_count], range);
    var buffer: [max_faces]u32 = undefined;
    const faces = track.faces(low, high, &buffer);
    var count: usize = 0;
    var corner_offset: usize = 0;
    for (hull.pieces, 0..) |piece, index| {
        const corners = world[corner_offset..][0..piece.len];
        corner_offset += piece.len;
        const piece_low, const piece_high = bounds(corners, range);
        const first = count;
        for (faces) |face_index| {
            const face = track.triangles[face_index];
            if (!face.overlaps(piece_low, piece_high)) continue;
            var candidate = contact(corners, face, range) orelse continue;
            candidate.piece = @intCast(index);
            const same = for (out[first..count], chunks[first..count]) |*kept, kept_chunk| {
                if (kept_chunk == face.chunk) break kept;
            } else null;
            if (same) |kept| {
                if (candidate.depth > kept.depth) kept.* = candidate;
            } else if (count < @min(out.len, chunks.len)) {
                out[count] = candidate;
                chunks[count] = face.chunk;
                count += 1;
            }
        }
    }
    return out[0..count];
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

// 0x852380: the closest points of the two cores (GJK), the point on the triangle's margin. Cores that
// overlap take the deepest corner under the face instead
fn contact(corners: []const V3, face: Triangle, range: f32) ?Contact {
    const near = gjk.closest(&face.corners, corners);
    if (near.distance >= range) return null;
    if (near.distance > 1e-4) {
        const normal = (near.second - near.first) / splat(near.distance);
        if (dot(normal, face.normal) > face_normal_cos) {
            const gap = dot(face.normal, near.second - near.first);
            return .{ .point = near.first + face.normal * splat(track_margin), .normal = face.normal, .depth = range - gap };
        }
        return .{ .point = near.first + normal * splat(track_margin), .normal = normal, .depth = range - near.distance };
    }
    var best: ?Contact = null;
    for (corners) |corner| {
        const offset = dot(face.normal, corner - face.corners[0]);
        if (offset < -reach or !inside(face, corner - face.normal * splat(offset))) continue;
        if (best == null or range - offset > best.?.depth)
            best = .{ .point = corner - face.normal * splat(offset - track_margin), .normal = face.normal, .depth = range - offset };
    }
    return best;
}

fn inside(face: Triangle, point: V3) bool {
    const corners = face.corners;
    for (0..3) |index| if (dot(cross(corners[(index + 1) % 3] - corners[index], point - corners[index]), face.normal) < -1e-6) return false;
    return true;
}

// one constraint row on the body: dot(lin, v) + dot(ang, w), its summed impulse within lo..hi
const Row = struct {
    linear: V3,
    angular: V3,
    target: f32 = 0, // target speed
    constraint_mixing: f32 = 0,
    high: f32 = std.math.inf(f32),
    sum: f32 = 0,

    fn at(arm: V3, direction: V3) Row {
        return .{ .linear = direction, .angular = cross(arm, direction) };
    }

    // a projected Gauss-Seidel step (0x83a3e0)
    fn relax(row: *Row, body: body_model.Body, state: *body_model.State, low: f32, high: f32) void {
        const turn = inverseInertia(body, state.*, row.angular);
        const denominator = dot(row.linear, row.linear) / body.mass + dot(row.angular, turn);
        const speed = dot(row.linear, state.velocity) + dot(row.angular, state.angular_velocity);
        const total = std.math.clamp(row.sum + (row.target - speed - row.constraint_mixing * row.sum) / (denominator + row.constraint_mixing), low, high);
        const change = total - row.sum;
        state.velocity += row.linear * splat(change / body.mass);
        state.angular_velocity += turn * splat(change);
        row.sum = total;
    }
};

fn inverseInertia(body: body_model.Body, state: body_model.State, vector: V3) V3 {
    return toWorld(state.axes, toBody(state.axes, vector) / body.inertia);
}

// 0x854160: a soft normal row per contact, capped by the softness, then one friction patch for all of them
// (twist and two slides at the mean point and normal), bound by the friction times the normal sum
fn solve(body: body_model.Body, hull: Hull, state: *body_model.State, contacts: []const Contact, dt: f32) void {
    var rows: [max_contacts]Row = undefined;
    var point = splat(0);
    var normal = splat(0);
    for (contacts, rows[0..contacts.len]) |entry, *row| {
        row.* = .at(entry.point - state.position, entry.normal);
        row.target = @min(error_reduction / dt * @max(entry.depth - slop, 0), max_push);
        row.constraint_mixing = constraint_mixing / (dt * body.mass);
        row.high = hull.softness * entry.depth;
        point += entry.point;
        normal += entry.normal;
    }
    const count = splat(@floatFromInt(contacts.len));
    point /= count;
    normal = if (vec.length(normal) > 1e-4) vec.normalize(normal / count) else .{ 0, 0, 1 }; // 0x82394d: normals that cancel
    const axis: V3 = if (@abs(normal[2]) <= 0.707) .{ 0, 0, 1 } else .{ 1, 0, 0 };
    const slide = vec.normalize(cross(axis, normal));
    const arm = point - state.position;
    var patch = [3]Row{ .{ .linear = splat(0), .angular = normal }, .at(arm, slide), .at(arm, cross(slide, normal)) };
    const friction = @sqrt(hull.friction * track_friction);
    for (0..iterations) |_| {
        var pressed: f32 = 0;
        for (rows[0..contacts.len]) |*row| {
            row.relax(body, state, 0, row.high);
            pressed += row.sum;
        }
        for (&patch) |*row| row.relax(body, state, -friction * pressed, friction * pressed);
    }
}

// 0x854d70: depth past the position slop goes in one step; the pose moves, the velocity does not
fn project(body: body_model.Body, state: body_model.State, contacts: []const Contact) body_model.State {
    var rows: [max_contacts]Row = undefined;
    var deep = false;
    for (contacts, rows[0..contacts.len]) |entry, *row| {
        row.* = .at(entry.point - state.position, entry.normal);
        row.target = @max(entry.depth - project_slop, 0);
        deep = deep or entry.depth >= project_slop;
    }
    if (!deep) return state;
    var moved = state;
    moved.velocity = splat(0);
    moved.angular_velocity = splat(0);
    for (0..project_iterations) |_| for (rows[0..contacts.len]) |*row| row.relax(body, &moved, 0, row.high);
    return body_model.advance(moved, 1);
}
