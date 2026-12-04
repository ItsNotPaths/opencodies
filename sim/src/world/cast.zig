// The nearest face along a segment: of the level's triangles, or of a body's convex pieces (ws.md, workstream W). The
// wheels' ground: one path for the ground and for a heavy car's roof
const std = @import("std");
const vec = @import("../shared/vec.zig");
const gjk = @import("../shared/gjk.zig");
const contact = @import("contact.zig");
const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;

pub const Face = struct { fraction: f32, normal: V3 }; // fraction along the segment; normal the way out of the face

const max_steps = 32;
const reached = 1e-4; // m: this near the piece's margin is on it

// from + fraction * ray against one convex piece, its corners in world, grown by margin: conservative advancement,
// each step as far as GJK's gap allows. null: it misses, starts within it (nothing stands on a face from inside), or
// grazes it without closing in max_steps
pub fn throughPiece(from: V3, ray: V3, corners: []const V3, margin: f32) ?Face {
    var fraction: f32 = 0;
    var near = gjk.closest(&[1]V3{from}, corners);
    if (near.distance - margin <= reached) return null;
    for (0..max_steps) |_| {
        const at = from + ray * splat(fraction);
        const normal = (at - near.second) / splat(near.distance);
        const closing = -dot(normal, ray);
        if (closing <= 0) return null; // moving away
        fraction += (near.distance - margin) / closing;
        if (fraction > 1) return null;
        const next = from + ray * splat(fraction);
        near = gjk.closest(&[1]V3{next}, corners);
        if (near.distance - margin > reached) continue;
        // on its core with no margin: the last step's way out
        return .{ .fraction = fraction, .normal = if (near.distance > 1e-6) (next - near.second) / splat(near.distance) else normal };
    }
    return null;
}

// a body's nearest face along the segment, over its pieces; the lower piece wins a tie
pub fn throughBody(body: contact.Body, from: V3, ray: V3) ?Face {
    var world: [contact.max_corners]V3 = undefined;
    const all = contact.place(body, &world);
    const segment: [2]V3 = .{ @min(from, from + ray), @max(from, from + ray) };
    if (!contact.overlaps(contact.bounds(all, body.hull.margin), segment)) return null;
    var best: ?Face = null;
    var at: usize = 0;
    for (body.hull.pieces) |piece| {
        const corners = all[at..][0..piece.len];
        at += piece.len;
        const face = throughPiece(from, ray, corners, body.hull.margin) orelse continue;
        if (best == null or face.fraction < best.?.fraction) best = face;
    }
    return best;
}
