// State to bytes and back for snapshots: each scalar in field order, little endian, no padding, no vector padding lanes
const std = @import("std");

pub fn move(target: anytype, cursor: anytype, comptime direction: enum { save, load }) void {
    const T = @TypeOf(target.*);
    switch (@typeInfo(T)) {
        .@"struct" => |struct_info| inline for (struct_info.field_names) |name| move(&@field(target.*, name), cursor, direction),
        .array => for (target) |*element| move(element, cursor, direction),
        .vector => |vector_info| {
            var lanes: [vector_info.len]vector_info.child = target.*;
            move(&lanes, cursor, direction);
            if (direction == .load) target.* = lanes;
        },
        .bool => {
            var byte: u8 = @intFromBool(target.*);
            move(&byte, cursor, direction);
            if (direction == .load) target.* = byte != 0;
        },
        .@"enum" => {
            var value = @backingInt(target.*);
            move(&value, cursor, direction);
            if (direction == .load) target.* = @fromBackingInt(value);
        },
        .float, .int => {
            const U = @Int(.unsigned, @bitSizeOf(T));
            const bytes = cursor.*[0..@sizeOf(T)];
            switch (direction) {
                .save => std.mem.writeInt(U, bytes, @bitCast(target.*), .little),
                .load => target.* = @bitCast(std.mem.readInt(U, bytes, .little)),
            }
            cursor.* += @sizeOf(T);
        },
        else => @compileError("no snapshot of " ++ @typeName(T)),
    }
}

pub fn packedSize(comptime T: type) u32 {
    @setEvalBranchQuota(100_000);
    return switch (@typeInfo(T)) {
        .@"struct" => |struct_info| sizes: {
            var total: u32 = 0;
            inline for (struct_info.field_types) |Type| total += packedSize(Type);
            break :sizes total;
        },
        .array => |array_info| array_info.len * packedSize(array_info.child),
        .vector => |vector_info| vector_info.len * packedSize(vector_info.child),
        .bool => 1,
        .@"enum" => |enum_info| packedSize(enum_info.tag_type),
        else => @sizeOf(T),
    };
}
