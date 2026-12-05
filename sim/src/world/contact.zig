// Contacts between bodies of the world (ws.md, workstream W). Not game correct: no tool checks it against a game.
// One routine for every pair of pieces, a body's or a level triangle. A static is a body with inverse mass 0 and no
// motion: nothing here asks whether a body is static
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

pub const Body = struct {
    inverse_mass: f32,
    inverse_inertia: V3, // body frame diagonal, 1/(kg m^2)
    hull: chassis.Hull,
    state: *body_model.State,
    kind: Kind = .car,

    pub fn of(rigid: body_model.Body, hull: chassis.Hull, state: *body_model.State, kind: Kind) Body {
        return .{ .inverse_mass = 1 / rigid.mass, .inverse_inertia = splat(1) / rigid.inertia, .hull = hull, .state = state, .kind = kind };
    }

    // the same body, moved by no push: it keeps its motion
    pub fn fixed(body: Body) Body {
        var out = body;
        out.inverse_mass = 0;
        out.inverse_inertia = splat(0);
        return out;
    }

    fn movable(body: Body) bool {
        return body.inverse_mass > 0 or @reduce(.Or, body.inverse_inertia > splat(0));
    }
};

pub const Kind = enum(u32) { car, free, level, prop };

// which kinds of body collide: a match's setting, as car on car off for an RBR rally and on for D3 modes. All meet
// until set
pub const Meets = struct {
    table: [kind_count][kind_count]bool = @splat(@splat(true)),

    const kind_count = std.enums.values(Kind).len;

    pub fn set(meets: *Meets, first: Kind, second: Kind, meet: bool) void {
        meets.table[@intFromEnum(first)][@intFromEnum(second)] = meet;
        meets.table[@intFromEnum(second)][@intFromEnum(first)] = meet;
    }

    pub fn between(meets: Meets, first: Kind, second: Kind) bool {
        return meets.table[@intFromEnum(first)][@intFromEnum(second)];
    }
};

// what a contact's second side brings: a body's hull, or the level's surface under the contact. softness: N s/m,
// infinite for a rigid one
pub const Surface = struct { friction: f32, softness: f32, crush_speed: f32 = std.math.inf(f32) };
pub const track_surface: Surface = .{ .friction = 0.55, .softness = std.math.inf(f32) }; // the D3 track material [measured], as chassis

// the level as a body: no mass, at the world frame and still; its pieces are its track's triangles, each with its
// surface
pub const level_hull: chassis.Hull = .{ .pieces = &.{}, .margin = chassis.track_margin, .friction = track_surface.friction, .softness = track_surface.softness, .crush_speed = std.math.inf(f32) };
pub const still: body_model.State = .{ .position = splat(0), .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = splat(0), .angular_velocity = splat(0) };

pub fn levelBody(state: *body_model.State) Body {
    return .{ .inverse_mass = 0, .inverse_inertia = splat(0), .hull = level_hull, .state = state, .kind = .level };
}

// first < second; contact.normal: the way out for first; depth < 0: a gap. surface: second's at the contact
pub const Pair = struct { first: u16, second: u16, contact: chassis.Contact, surface: Surface };

pub const per_pair = 8; // contacts a piece keeps on a body
pub const max_contacts = 256; // a small solve's (one car, a few cars); when full, a collide keeps the ones it found first

pub const max_corners = 1024; // all pieces of a hull
const merge = 0.05; // m, a contact this close to a kept one of its piece merges into it, the deeper stays
const max_ahead = 5.0; // m, the farthest a pair looks for contacts past the margins: 2 x 225 km/h in one step
const max_faces = 4096;
const face_normal_cos = 0.7; // a contact this close to a face normal takes it, as chassis

// pairs a < b whose pieces the next step can bring within both margins (look-ahead contacts); a pair that neither
// body can move, or whose kinds do not meet, is no pair
pub fn collide(bodies: []const Body, meets: Meets, out: []Pair, dt: f32) []Pair {
    var count: usize = 0;
    var world_a: [max_corners]V3 = undefined;
    var world_b: [max_corners]V3 = undefined;
    for (bodies, 0..) |body_a, index_a| {
        const all_a = place(body_a, &world_a);
        for (bodies[index_a + 1 ..], index_a + 1..) |body_b, index_b| {
            if (!body_a.movable() and !body_b.movable() or !meets.between(body_a.kind, body_b.kind)) continue;
            count = collidePair(body_a, all_a, @intCast(index_a), body_b, place(body_b, &world_b), @intCast(index_b), out, count, dt);
        }
    }
    return out[0..count];
}

fn collidePair(body_a: Body, all_a: []const V3, index_a: u16, body_b: Body, all_b: []const V3, index_b: u16, out: []Pair, count: usize, dt: f32) usize {
    const closing: Closing = .between(body_a, all_a, body_b, all_b);
    const bound = body_a.hull.margin + body_b.hull.margin + @min(closing.bound() * dt, max_ahead);
    if (!overlaps(bounds(all_a, bound), bounds(all_b, 0))) return count;
    var next = count;
    var at_a: usize = 0;
    for (body_a.hull.pieces, 0..) |piece_a, piece_index| {
        const corners_a = all_a[at_a..][0..piece_a.len];
        at_a += piece_a.len;
        var keep: Keep = .{ .out = out, .first = next, .count = next, .first_body = index_a, .second_body = index_b, .piece = @intCast(piece_index), .surface = .{ .friction = body_b.hull.friction, .softness = body_b.hull.softness, .crush_speed = body_b.hull.crush_speed } };
        var at_b: usize = 0;
        for (body_b.hull.pieces) |piece_b| {
            const corners_b = all_b[at_b..][0..piece_b.len];
            at_b += piece_b.len;
            if (!overlaps(bounds(corners_a, bound), bounds(corners_b, 0))) continue;
            const a: Piece = .{ .corners = corners_a, .whole = all_a, .outline = .{ .box = body_a.state.axes } };
            const b: Piece = .{ .corners = corners_b, .whole = all_b, .outline = .{ .box = body_b.state.axes } };
            collidePieces(a, b, closing, .{ body_a.hull.margin, body_b.hull.margin }, dt, &keep);
        }
        next = keep.count;
    }
    return next;
}

// each movable body of bodies[0..level] against the track of bodies[level]: the same routine as a pair, the level's
// pieces the triangles near the body, each meeting it with its surface, by the triangle's material
pub fn collideLevel(bodies: []const Body, level: u16, meets: Meets, track: *const mesh.Mesh, surfaces: []const Surface, out: []Pair, dt: f32) []Pair {
    var count: usize = 0;
    var world: [max_corners]V3 = undefined;
    var buffer: [max_faces]u32 = undefined;
    const ground = bodies[level];
    for (bodies[0..level], 0..) |body, body_index| {
        if (!body.movable() or !meets.between(body.kind, ground.kind)) continue;
        const all = place(body, &world);
        const closing: Closing = .between(body, all, ground, &.{});
        const bound = body.hull.margin + ground.hull.margin + @min(closing.bound() * dt, max_ahead);
        const low, const high = bounds(all, bound);
        const faces = track.faces(low, high, &buffer);
        var at: usize = 0;
        for (body.hull.pieces, 0..) |piece, piece_index| {
            const corners = all[at..][0..piece.len];
            at += piece.len;
            const piece_low, const piece_high = bounds(corners, bound);
            var keep: Keep = .{ .out = out, .first = count, .count = count, .first_body = @intCast(body_index), .second_body = level, .piece = @intCast(piece_index), .surface = undefined };
            for (faces) |face_index| {
                const triangle = &track.triangles[face_index];
                if (!triangle.overlaps(piece_low, piece_high)) continue;
                keep.surface = surfaces[triangle.material];
                const a: Piece = .{ .corners = corners, .whole = all, .outline = .{ .box = body.state.axes } };
                const b: Piece = .{ .corners = &triangle.corners, .whole = &triangle.corners, .outline = .{ .flat = triangle } };
                collidePieces(a, b, closing, .{ body.hull.margin, ground.hull.margin }, dt, &keep);
            }
            count = keep.count;
        }
    }
    return out[0..count];
}

// a convex piece in world: a body's, its faces and edges on the body axes (exact for a box, the bounds of any other
// piece), or a level triangle, one sided: nothing is pushed toward its back
const Piece = struct {
    corners: []const V3,
    whole: []const V3, // its body's corners, for the way out: a seam between two pieces is no way out
    outline: Outline,
};

const Outline = union(enum) {
    box: [3]V3, // the body axes
    flat: *const mesh.Triangle,
};

// how fast two bodies close: a's velocity less b's, and both spins at their farthest corners
const Closing = struct {
    relative: V3,
    spin: f32, // m/s

    fn between(body_a: Body, all_a: []const V3, body_b: Body, all_b: []const V3) Closing {
        return .{ .relative = body_a.state.velocity - body_b.state.velocity, .spin = spinSpeed(body_a, all_a) + spinSpeed(body_b, all_b) };
    }

    // m/s, any two points
    fn bound(closing: Closing) f32 {
        return @sqrt(dot(closing.relative, closing.relative)) + closing.spin;
    }

    // m/s, toward each other along normal, the way out for a
    fn along(closing: Closing, normal: V3) f32 {
        return @max(-dot(normal, closing.relative), 0) + closing.spin;
    }
};

// a piece's contacts on one body, merged by point, up to per_pair: a full one swaps its shallowest for a deeper one
const Keep = struct {
    out: []Pair,
    first: usize,
    count: usize,
    first_body: u16,
    second_body: u16,
    piece: u16,
    surface: Surface, // of the second side, for the contacts added next

    fn add(keep: *Keep, point: V3, normal: V3, depth: f32) void {
        const pair: Pair = .{ .first = keep.first_body, .second = keep.second_body, .contact = .{ .point = point, .normal = normal, .depth = depth, .piece = keep.piece }, .surface = keep.surface };
        const kept = keep.out[keep.first..keep.count];
        if (close(kept, point) orelse if (kept.len == per_pair) shallowest(kept) else null) |old| {
            if (depth > old.contact.depth) old.* = pair;
            return;
        }
        if (keep.count == keep.out.len) return;
        keep.out[keep.count] = pair;
        keep.count += 1;
    }
};

// a's contacts with b, out to what the pair can close in the next step. Cores apart: the closest points (GJK).
// Cores that overlap: the way out of least overlap. When a face of either meets the normal, the contact takes its
// normal, and the other piece's corners over that face add a patch, so a flat piece does not balance on one point
fn collidePieces(a: Piece, b: Piece, closing: Closing, margins: [2]f32, dt: f32, keep: *Keep) void {
    const range = margins[0] + margins[1];
    const near = gjk.closest(b.corners, a.corners);
    const apart = near.distance > 1e-4;
    var normal: V3 = undefined;
    var point: V3 = undefined;
    if (apart) {
        normal = (near.second - near.first) / splat(near.distance);
        if (!inFront(a, b, normal) or acrossSeam(b, near.second)) return;
        point = near.first + normal * splat(margins[1]);
    } else {
        normal = wayOut(a, b, closing.relative);
        point = contactPoint(a.corners, b.corners, normal, margins[1]);
    }
    const reach = range + @min(closing.along(towardFront(a, b, normal)) * dt, max_ahead);
    if (apart and near.distance >= reach) return;
    const face_a = faceOf(a, -normal);
    const face_b = faceOf(b, normal);
    const reference_is_a = referenceIsA(face_a, face_b, normal);
    const reference = if (reference_is_a) face_a else face_b;
    if (reference) |face| normal = if (reference_is_a) -face.normal else face.normal;
    const depth = range - if (apart) dot(normal, near.second - near.first) else gap(a.corners, b.corners, normal);
    keep.add(point, normal, depth);
    const face = reference orelse return;
    if (reference_is_a) { // b's corners on a's face
        const plane = span(a.corners, normal)[0];
        for (b.corners) |corner| {
            const along = plane - dot(corner, normal);
            if (over(corner, along, a.corners, face, range, reach)) keep.add(corner + normal * splat(margins[1]), normal, range - along);
        }
    } else { // a's corners on b's face
        const plane = span(b.corners, normal)[1];
        for (a.corners) |corner| {
            const along = dot(corner, normal) - plane;
            if (over(corner, along, b.corners, face, range, reach)) keep.add(corner + normal * splat(plane + margins[1] - dot(corner, normal)), normal, range - along);
        }
    }
}

// the way the pair must close to meet, from b to a: a flat piece is met only through its front, so a body moving
// beside a triangle, over the next face, does not reach its edge ahead
fn towardFront(a: Piece, b: Piece, normal: V3) V3 {
    if (b.outline == .flat) return b.outline.flat.normal;
    if (a.outline == .flat) return -a.outline.flat.normal;
    return normal;
}

// normal, from b to a, pushes neither piece toward the back of a flat one
fn inFront(a: Piece, b: Piece, normal: V3) bool {
    const behind_b = b.outline == .flat and dot(normal, b.outline.flat.normal) < 0;
    const behind_a = a.outline == .flat and dot(normal, a.outline.flat.normal) > 0;
    return !behind_a and !behind_b;
}

// a's closest point lies past the triangle's seams only, seen along its normal: the face across the seam gives
// that contact
fn acrossSeam(piece: Piece, point: V3) bool {
    const triangle = switch (piece.outline) {
        .box => return false,
        .flat => |triangle| triangle,
    };
    const corners = triangle.corners;
    const area = dot(triangle.normal, cross(corners[1] - corners[0], corners[2] - corners[0]));
    var past_seam = false;
    for (0..3) |edge| {
        const from = corners[edge];
        const to = corners[(edge + 1) % 3];
        const inside = dot(triangle.normal, cross(to - from, point - from)) / area; // the opposite corner's weight
        if (inside >= -1e-4) continue;
        if (triangle.edges[edge] == .outer) return false;
        past_seam = true;
    }
    return past_seam;
}

// (hole stack-creep :tags world :sev tune) a stack of two moving bodies holds but walks, about 5 mm/s: the lower one
// rocks about its long axis while its track friction holds the contact point (tests/world.zig, the stack test)
// a face of a piece, its normal out of the piece, and the directions in its plane on which the piece's span bounds it
const Face = struct { normal: V3, sides: [3]V3, side_count: usize };

// the face whose normal meets outward: a box's along the nearest body axis, a triangle's front
fn faceOf(piece: Piece, outward: V3) ?Face {
    switch (piece.outline) {
        .box => |axes| for (0..3) |index| {
            const along = dot(axes[index], outward);
            if (@abs(along) > face_normal_cos) return .{ .normal = if (along < 0) -axes[index] else axes[index], .sides = .{ axes[(index + 1) % 3], axes[(index + 2) % 3], undefined }, .side_count = 2 };
        },
        .flat => |triangle| if (dot(triangle.normal, outward) > face_normal_cos) {
            var face: Face = .{ .normal = triangle.normal, .sides = undefined, .side_count = 3 };
            for (&face.sides, 0..) |*side, index| side.* = vec.normalize(cross(triangle.normal, triangle.corners[(index + 1) % 3] - triangle.corners[index]));
            return face;
        },
    }
    return null;
}

// the patch takes one face, so its rows push one way: b's, unless a's meets the normal clearly better, so two flat
// faces do not swap from step to step
fn referenceIsA(face_a: ?Face, face_b: ?Face, normal: V3) bool {
    const a = face_a orelse return false;
    const b = face_b orelse return true;
    return dot(-a.normal, normal) > dot(b.normal, normal) + 0.02;
}

// a corner along from the face (< 0 inside) within reach and no deeper than the margins, and over it: inside the
// face piece's span on each side, or past it by no more than the margins, so a corner on an edge of a stack stays
fn over(corner: V3, along: f32, face_corners: []const V3, face: Face, range: f32, reach: f32) bool {
    if (along >= reach or along < -range) return false;
    for (face.sides[0..face.side_count]) |side| {
        const extent = span(face_corners, side);
        const at = dot(corner, side);
        if (at < extent[0] - range or at > extent[1] + range) return false;
    }
    return true;
}

// the axis, toward a, on which the whole shapes overlap least: the face normals of both pieces and the crossings
// of their edges, signed first by a flat piece's front, then from b's middle to a's, then against the motion
fn wayOut(a: Piece, b: Piece, relative: V3) V3 {
    var candidates: [15]V3 = undefined;
    var count: usize = 0;
    for ([_]Piece{ a, b }) |piece| switch (piece.outline) {
        .box => |axes| for (axes) |axis| {
            candidates[count] = axis;
            count += 1;
        },
        .flat => |triangle| {
            candidates[count] = triangle.normal;
            count += 1;
        },
    };
    var edges_a: [3]V3 = undefined;
    var edges_b: [3]V3 = undefined;
    for (edges(a, &edges_a)) |edge_a| for (edges(b, &edges_b)) |edge_b| {
        const across = cross(edge_a, edge_b);
        if (vec.length(across) < 1e-4) continue;
        candidates[count] = vec.normalize(across);
        count += 1;
    };
    var references: [4]V3 = undefined;
    var reference_count: usize = 0;
    if (b.outline == .flat) {
        references[reference_count] = b.outline.flat.normal;
        reference_count += 1;
    }
    if (a.outline == .flat) {
        references[reference_count] = -a.outline.flat.normal;
        reference_count += 1;
    }
    references[reference_count] = center(a.whole) - center(b.whole);
    references[reference_count + 1] = -relative;
    reference_count += 2;
    var best: V3 = undefined;
    var most = -std.math.inf(f32);
    for (candidates[0..count]) |axis| {
        const signed = signedBy(axis, references[0..reference_count]);
        const separation = gap(a.whole, b.whole, signed);
        if (separation > most) {
            most = separation;
            best = signed;
        }
    }
    return best;
}

// a box's edges run along the body axes; a triangle's are its sides but its seams: a seam is no way out
fn edges(piece: Piece, out: *[3]V3) []const V3 {
    switch (piece.outline) {
        .box => |axes| {
            out.* = axes;
            return out;
        },
        .flat => |triangle| {
            var count: usize = 0;
            for (triangle.edges, 0..) |kind, index| if (kind == .outer) {
                out[count] = triangle.corners[(index + 1) % 3] - triangle.corners[index];
                count += 1;
            };
            return out[0..count];
        },
    }
}

// the axis signed by the first reference it is not square to
fn signedBy(axis: V3, references: []const V3) V3 {
    for (references) |reference| {
        const along = dot(axis, reference);
        if (@abs(along) > 1e-3) return if (along < 0) -axis else axis;
    }
    return axis;
}

// a hull from a file that the contacts can take: pieces with corners, max_corners in all, finite values, a positive
// softness and crush speed
pub fn validHull(hull: chassis.Hull) bool {
    var corners: usize = 0;
    for (hull.pieces) |piece| {
        if (piece.len == 0) return false;
        corners += piece.len;
        for (piece) |corner| for (@as([3]f32, corner)) |value| if (!std.math.isFinite(value)) return false;
    }
    const finite = std.math.isFinite(hull.margin) and std.math.isFinite(hull.friction) and std.math.isFinite(hull.softness);
    return corners > 0 and corners <= max_corners and finite and hull.margin >= 0 and hull.friction >= 0 and hull.softness > 0 and hull.crush_speed > 0; // NaN fails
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

fn spinSpeed(body: Body, corners: []const V3) f32 {
    var far: f32 = 0;
    for (corners) |corner| far = @max(far, dot(corner - body.state.position, corner - body.state.position));
    return @sqrt(dot(body.state.angular_velocity, body.state.angular_velocity) * far);
}

// the box the body can reach in the next step: its corners, its margin and what it can close
pub fn reachBox(body: Body, dt: f32) [2]V3 {
    var world: [max_corners]V3 = undefined;
    const all = place(body, &world);
    const speed = @sqrt(dot(body.state.velocity, body.state.velocity)) + spinSpeed(body, all);
    return bounds(all, body.hull.margin + @min(speed * dt, max_ahead));
}

// its pieces' corners in world, piece after piece
pub fn place(body: Body, buffer: *[max_corners]V3) []V3 {
    var count: usize = 0;
    for (body.hull.pieces) |piece| for (piece) |corner| {
        buffer[count] = vec.toWorld(body.state.axes, corner) + body.state.position;
        count += 1;
    };
    return buffer[0..count];
}

pub fn bounds(points: []const V3, margin: f32) [2]V3 {
    var low = points[0];
    var high = points[0];
    for (points[1..]) |point| {
        low = @min(low, point);
        high = @max(high, point);
    }
    return .{ low - splat(margin), high + splat(margin) };
}

pub fn overlaps(first: [2]V3, second: [2]V3) bool {
    return @reduce(.And, first[0] <= second[1]) and @reduce(.And, second[0] <= first[1]);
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
