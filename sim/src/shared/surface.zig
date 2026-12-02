const std = @import("std");

// The track codes of a DR1 surface_materials.xml: the codes in file order, the materials come from elsewhere.
// \0BXML: an element is u32 size, attribute count, name, the attribute pairs and one byte (0 or 1);
// children follow, then the end mark 04 05 00 00 00 00 (04 06 .. closes the file)
pub fn codes(allocator: std.mem.Allocator, bxml: []const u8) ![][4]u8 {
    if (!std.mem.startsWith(u8, bxml, "\x00BXML\x00")) return error.NotBxml;
    var reader: Reader = .{ .data = bxml, .at = 6 };
    var out: std.ArrayList([4]u8) = .empty;
    errdefer out.deinit(allocator);
    while (reader.at < bxml.len) {
        if (reader.endMark()) continue;
        const element = try reader.element();
        if (!std.mem.eql(u8, element.name, "MATERIAL")) continue;
        const code = element.get("name") orelse return error.NoCode;
        if (code.len != 4) return error.BadCode;
        try out.append(allocator, code[0..4].*);
    }
    return out.toOwnedSlice(allocator);
}

const Element = struct {
    name: []const u8,
    attributes: []const u8, // count pairs of NUL-terminated strings
    count: u8,

    fn get(element: Element, key: []const u8) ?[]const u8 {
        var fields = std.mem.splitScalar(u8, element.attributes, 0);
        for (0..element.count) |_| {
            const attribute_key = fields.next() orelse return null;
            const attribute_value = fields.next() orelse return null;
            if (std.mem.eql(u8, attribute_key, key)) return attribute_value;
        }
        return null;
    }
};

const Reader = struct {
    data: []const u8,
    at: usize,

    fn endMark(reader: *Reader) bool {
        const rest = reader.data[reader.at..];
        if (rest.len < 2 or rest[0] != 4 or (rest[1] != 5 and rest[1] != 6)) return false;
        reader.at += @min(rest.len, 6);
        return true;
    }

    fn element(reader: *Reader) !Element {
        if (reader.at + 5 > reader.data.len) return error.Truncated;
        reader.at += 4; // size
        const count = reader.data[reader.at];
        reader.at += 1;
        const name = try reader.string();
        const start = reader.at;
        for (0..2 * @as(usize, count)) |_| _ = try reader.string();
        const attributes = reader.data[start..reader.at];
        if (reader.at >= reader.data.len) return error.Truncated;
        reader.at += 1;
        return .{ .name = name, .attributes = attributes, .count = count };
    }

    fn string(reader: *Reader) ![]const u8 {
        const end = std.mem.indexOfScalarPos(u8, reader.data, reader.at, 0) orelse return error.Truncated;
        defer reader.at = end + 1;
        return reader.data[reader.at..end];
    }
};
