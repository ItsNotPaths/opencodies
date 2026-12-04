const std = @import("std");
const vec = @import("vec.zig");
const Material = @import("../material.zig").Material;

const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;
const cross = vec.cross;

pub const Hit = struct { fraction: f32, normal: V3, material: *const Material }; // t along from -> to

pub const Triangle = struct {
    corners: [3]V3,
    normal: V3,
    material: u16, // into Mesh.materials
    chunk: u16 = 0, // the track.jpk chunk; the chassis contact keeps one contact per chunk

    pub fn overlaps(triangle: Triangle, low: V3, high: V3) bool {
        const corners = triangle.corners;
        return !@reduce(.Or, @min(corners[0], corners[1], corners[2]) > high) and !@reduce(.Or, @max(corners[0], corners[1], corners[2]) < low);
    }

    pub fn fromCorners(corners: [3]V3, material: u16) Triangle {
        const vertices = corners;
        return .{ .corners = vertices, .normal = vec.normalize(cross(vertices[1] - vertices[0], vertices[2] - vertices[0])), .material = material };
    }
};

const cell_size = 8; // m, xy
const pad = 1e-3; // m, the hit test reaches a little past the edges

const Cell = [2]i32; // x, y
const Range = struct { start: u32, end: u32 };

// a triangle soup with its surfaces, binned on an xy grid
pub const Mesh = struct {
    arena: std.heap.ArenaAllocator,
    triangles: []Triangle,
    materials: []Material, // by material index, as the car's step reads them (sim.zig Sim.fitLevel)
    cells: std.AutoHashMapUnmanaged(Cell, Range) = .empty,
    references: []u32 = &.{}, // triangle indices, grouped by cell

    pub fn init(allocator: std.mem.Allocator, triangles: []const Triangle, materials: []const Material) !Mesh {
        var mesh: Mesh = .{ .arena = .init(allocator), .triangles = &.{}, .materials = &.{} };
        errdefer mesh.arena.deinit();
        const arena_allocator = mesh.arena.allocator();
        mesh.triangles = try arena_allocator.dupe(Triangle, triangles);
        mesh.materials = try arena_allocator.dupe(Material, materials);
        try mesh.bin(allocator);
        return mesh;
    }

    pub fn deinit(mesh: *Mesh) void {
        mesh.arena.deinit();
    }

    fn bin(mesh: *Mesh, allocator: std.mem.Allocator) !void {
        const Ref = struct { cell: Cell, triangle: u32 };
        var refs: std.ArrayList(Ref) = .empty;
        defer refs.deinit(allocator);
        for (mesh.triangles, 0..) |triangle, triangle_index| {
            var cells = Cells.init(cellSpan(triangle));
            while (cells.next()) |cell| try refs.append(allocator, .{ .cell = cell, .triangle = @intCast(triangle_index) });
        }
        std.mem.sort(Ref, refs.items, {}, struct {
            fn less(_: void, left: Ref, right: Ref) bool {
                if (left.cell[1] != right.cell[1]) return left.cell[1] < right.cell[1];
                if (left.cell[0] != right.cell[0]) return left.cell[0] < right.cell[0];
                return left.triangle < right.triangle;
            }
        }.less);
        const arena_allocator = mesh.arena.allocator();
        mesh.references = try arena_allocator.alloc(u32, refs.items.len);
        var start: u32 = 0;
        for (refs.items, mesh.references, 0..) |ref, *out, ref_index| {
            out.* = ref.triangle;
            const last = ref_index + 1 == refs.items.len or !std.meta.eql(refs.items[ref_index + 1].cell, ref.cell);
            if (!last) continue;
            try mesh.cells.put(arena_allocator, ref.cell, .{ .start = start, .end = @intCast(ref_index + 1) });
            start = @intCast(ref_index + 1);
        }
    }

    fn inCell(mesh: Mesh, cell: Cell) []const u32 {
        const range = mesh.cells.get(cell) orelse return &.{};
        return mesh.references[range.start..range.end];
    }

    // 0x7e9340 without the quadtree: the nearest hit over the whole ray; the lower triangle index wins a tie
    pub fn raycast(mesh: Mesh, from: V3, to: V3) ?Hit {
        const ray = to - from;
        var best: ?struct { fraction: f32, triangle: u32 } = null;
        var cells = Cells.init(.{ cellOf(@min(from, to)), cellOf(@max(from, to)) });
        while (cells.next()) |cell| for (mesh.inCell(cell)) |triangle_index| {
            const fraction = hitFraction(from, ray, mesh.triangles[triangle_index].corners) orelse continue;
            if (best == null or fraction < best.?.fraction or (fraction == best.?.fraction and triangle_index < best.?.triangle)) best = .{ .fraction = fraction, .triangle = triangle_index };
        };
        const chosen = best orelse return null;
        const triangle = mesh.triangles[chosen.triangle];
        return .{ .fraction = chosen.fraction, .normal = triangle.normal, .material = &mesh.materials[triangle.material] };
    }

    // the indices of the triangles whose box meets low..high, each once, in mesh order, so the grid never shows in
    // a result; past out.len the first found in the grid's order stay
    pub fn faces(mesh: Mesh, low: V3, high: V3, out: []u32) []u32 {
        const first = cellOf(low);
        var cells = Cells.init(.{ first, cellOf(high) });
        var count: usize = 0;
        gather: while (cells.next()) |cell| for (mesh.inCell(cell)) |triangle_index| {
            const triangle = mesh.triangles[triangle_index];
            const triangle_low = cellSpan(triangle)[0];
            if (@max(triangle_low[0], first[0]) != cell[0] or @max(triangle_low[1], first[1]) != cell[1]) continue; // listed in an earlier cell
            if (!triangle.overlaps(low, high)) continue;
            if (count == out.len) break :gather;
            out[count] = triangle_index;
            count += 1;
        };
        std.mem.sort(u32, out[0..count], {}, std.sort.asc(u32));
        return out[0..count];
    }

    // a flat 100 m TSD* square around the origin, for tests
    pub fn testQuad(allocator: std.mem.Allocator) !Mesh {
        const materials = [_]Material{@import("ground.zig").plain};
        const quad = [2]Triangle{
            .fromCorners(.{ .{ -50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, 50, 0 } }, 0),
            .fromCorners(.{ .{ 50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, -50, 0 } }, 0),
        };
        return init(allocator, &quad, &materials);
    }
};

// the cells of a box, y rows of x
const Cells = struct {
    low: Cell,
    high: Cell,
    at: Cell,

    fn init(box: [2]Cell) Cells {
        return .{ .low = box[0], .high = box[1], .at = box[0] };
    }

    fn next(cells: *Cells) ?Cell {
        if (cells.at[1] > cells.high[1]) return null;
        const out = cells.at;
        cells.at[0] += 1;
        if (cells.at[0] > cells.high[0]) cells.at = .{ cells.low[0], cells.at[1] + 1 };
        return out;
    }
};

fn cellOf(point: V3) Cell {
    return .{ @intFromFloat(@floor(point[0] / cell_size)), @intFromFloat(@floor(point[1] / cell_size)) };
}

fn cellSpan(triangle: Triangle) [2]Cell {
    const corners = triangle.corners;
    return .{ cellOf(@min(corners[0], corners[1], corners[2]) - splat(pad)), cellOf(@max(corners[0], corners[1], corners[2]) + splat(pad)) };
}

const tolerance: f32 = 1e-6; // 0xe85e08
const just_past_one: f32 = 0x1.000008p0; // 0xf00a60

// 0x8055d0: two-sided Moller-Trumbore, the fraction of ray at the hit
fn hitFraction(origin: V3, ray: V3, corners: [3]V3) ?f32 {
    const first_corner, const second_corner, const third_corner = corners;
    const first_edge = second_corner - first_corner;
    const second_edge = third_corner - first_corner;
    const perpendicular = cross(ray, second_edge);
    const determinant = dot(perpendicular, first_edge);
    if (determinant > -tolerance and determinant < tolerance) return null;
    const inverse = 1 / determinant;
    const to_origin = origin - first_corner;
    const first_weight = dot(perpendicular, to_origin) * inverse;
    if (first_weight < -tolerance or first_weight > just_past_one) return null;
    const edge_cross = cross(to_origin, first_edge);
    const second_weight = dot(ray, edge_cross) * inverse;
    if (second_weight < -tolerance or second_weight + first_weight > just_past_one) return null;
    const fraction = dot(second_edge, edge_cross) * inverse;
    if (fraction < -tolerance or fraction > just_past_one) return null;
    return fraction;
}
