// track.jpk of D3 and DR1: the .vcqtc chunks to one triangle list; the quadtree nodes and leaf lists are not read
const std = @import("std");
const vec = @import("vec.zig");
const material_model = @import("../material.zig");
const Material = material_model.Material;
const mesh = @import("mesh.zig");

const V3 = vec.V3;
const Triangle = mesh.Triangle;
const cross = vec.cross;

// the 4-byte triangle record: first vertex, flags, material slot, then two vertex steps
pub const Packing = enum {
    d3, // 2 flag bits, 10-bit first vertex, 4-bit slot
    dr1, // 10-bit first vertex, 3 flag bits (edges [guess]), 3-bit slot

    fn decode(packing: Packing, bytes: [4]u8) struct { first: usize, slot: u4 } {
        return switch (packing) {
            .d3 => .{ .first = @as(usize, bytes[0] & 0x3f) << 4 | bytes[1] >> 4, .slot = @intCast(bytes[1] & 0xf) },
            .dr1 => .{ .first = @as(usize, bytes[0]) << 2 | bytes[1] >> 6, .slot = @intCast(bytes[1] & 0x7) },
        };
    }
};

// materials: the track's codes index them
pub fn load(allocator: std.mem.Allocator, jpk: []const u8, materials: []const Material, packing: Packing) !mesh.Mesh {
    if (materials.len == 0) return error.NoMaterials;
    var triangles: std.ArrayList(Triangle) = .empty;
    defer triangles.deinit(allocator);
    var entries = try Entries.init(jpk);
    var index: u16 = 0;
    while (try entries.next()) |entry| {
        if (!std.mem.endsWith(u8, entry.name, ".vcqtc")) continue;
        try chunk(allocator, entry.data, materials, packing, index, &triangles);
        index = std.math.add(u16, index, 1) catch return error.TooManyChunks;
    }
    return mesh.Mesh.init(allocator, triangles.items, materials);
}

// header: box, -triangle count, -vertex count, code count, vertex and triangle offsets, 4-char codes at 52
fn chunk(allocator: std.mem.Allocator, data: []const u8, materials: []const Material, packing: Packing, index: u16, out: *std.ArrayList(Triangle)) !void {
    if (data.len < 52) return error.Truncated;
    const low: V3 = .{ f32At(data, 0), f32At(data, 4), f32At(data, 8) };
    const high: V3 = .{ f32At(data, 12), f32At(data, 16), f32At(data, 20) };
    const triangle_count = try negatedCount(data, 24);
    const vertex_count = try negatedCount(data, 28);
    const code_count: usize = @min(le32(data, 32), 16);
    const vertices_offset: usize = le32(data, 36);
    const triangles_offset: usize = le32(data, 44);
    if (!fits(data, vertices_offset, 8, vertex_count) or !fits(data, triangles_offset, 4, triangle_count) or !fits(data, 52, 4, code_count)) return error.Truncated;

    const vertices = try allocator.alloc(V3, vertex_count);
    defer allocator.free(vertices);
    const normal_vertices = try allocator.alloc(V3, vertex_count);
    defer allocator.free(normal_vertices);
    const scale = (high - low) * V3{ 0x1p-24, 0x1p-16, 0x1p-24 };
    for (vertices, normal_vertices, 0..) |*vertex, *normal_vertex, vertex_index| {
        const record = data[vertices_offset + 8 * vertex_index ..][0..8];
        const quantized: V3 = .{
            @floatFromInt(std.mem.readInt(u24, record[0..3], .big)),
            @floatFromInt(std.mem.readInt(u16, record[3..5], .big)),
            @floatFromInt(std.mem.readInt(u24, record[5..8], .big)),
        };
        vertex.* = vec.fromYUp(quantized * (high - low) * V3{ 0x1p-24, 0x1p-16, 0x1p-24 } + low); // 0x870a90, for the hit test
        normal_vertex.* = vec.fromYUp(quantized * scale + low); // 0x86cde0, for the face normal
    }

    var slots: [16]u16 = undefined;
    for (&slots, 0..) |*slot, slot_index| {
        const code = if (slot_index < code_count) data[52 + 4 * slot_index ..][0..4].* else "BARR".*;
        slot.* = @intCast(material_model.find(materials, code) orelse 0); // unknown: the first record, BARR
    }

    for (0..triangle_count) |triangle_index| {
        const record = data[triangles_offset + 4 * triangle_index ..][0..4];
        const decoded = packing.decode(record.*);
        const corner_indices = [3]usize{ decoded.first, decoded.first + record[2], decoded.first + record[3] };
        for (corner_indices) |corner_index| if (corner_index >= vertex_count) return error.BadTriangle;
        const normals = normal_vertices;
        try out.append(allocator, .{
            .corners = .{ vertices[corner_indices[0]], vertices[corner_indices[1]], vertices[corner_indices[2]] },
            .normal = vec.normalize(cross(normals[corner_indices[1]] - normals[corner_indices[0]], normals[corner_indices[2]] - normals[corner_indices[0]])),
            .material = slots[decoded.slot],
            .chunk = index,
        });
    }
}

// the header stores the counts negated
fn negatedCount(data: []const u8, offset: usize) !usize {
    const raw: i32 = @bitCast(le32(data, offset));
    if (raw > 0 or raw == std.math.minInt(i32)) return error.BadCount;
    return @intCast(-raw);
}

// count records of size bytes from at lie inside data, without overflow on a 32-bit usize
fn fits(data: []const u8, offset: usize, size: usize, count: usize) bool {
    const length = std.math.mul(usize, size, count) catch return false;
    const end = std.math.add(usize, offset, length) catch return false;
    return end <= data.len;
}

fn le32(data: []const u8, offset: usize) u32 {
    return std.mem.readInt(u32, data[offset..][0..4], .little);
}

fn f32At(data: []const u8, offset: usize) f32 {
    return @bitCast(le32(data, offset));
}

// JPAK: entry count at 8, then 32-byte records of name offset, size, data offset from 32
const Entries = struct {
    data: []const u8,
    count: u32,
    index: u32 = 0,

    const Entry = struct { name: []const u8, data: []const u8 };

    fn init(data: []const u8) !Entries {
        if (data.len < 32) return error.Truncated;
        return .{ .data = data, .count = le32(data, 8) };
    }

    fn next(entries: *Entries) !?Entry {
        if (entries.index == entries.count) return null;
        const record_offset = 32 + 32 * @as(usize, entries.index);
        entries.index += 1;
        if (record_offset + 12 > entries.data.len) return error.Truncated;
        const name_offset, const size, const start = .{ le32(entries.data, record_offset), le32(entries.data, record_offset + 4), le32(entries.data, record_offset + 8) };
        const end = std.mem.indexOfScalarPos(u8, entries.data, name_offset, 0) orelse return error.Truncated;
        if (!fits(entries.data, start, 1, size)) return error.Truncated;
        return .{ .name = entries.data[name_offset..end], .data = entries.data[start..][0..size] };
    }
};
