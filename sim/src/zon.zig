// The dataset's files: a Car or a list of Material as ZON. Floats keep their bits.
const std = @import("std");

pub fn save(path: []const u8, value: anytype) !void {
    @setEvalBranchQuota(100_000);
    var out: std.Io.Writer.Allocating = .init(std.heap.page_allocator);
    defer out.deinit();
    try std.zon.stringify.serialize(value, .{}, &out.writer);
    try out.writer.writeByte('\n');
    try std.Io.Dir.cwd().writeFile(io(), .{ .sub_path = path, .data = out.written() });
}

// the result lives in arena and goes with it; gpa holds only the scratch
pub fn load(T: type, gpa: std.mem.Allocator, arena: std.mem.Allocator, path: []const u8) !T {
    const source = try std.Io.Dir.cwd().readFileAllocOptions(io(), path, gpa, .unlimited, .of(u8), 0);
    defer gpa.free(source);
    return parseNamed(T, gpa, arena, source, path);
}

pub fn parse(T: type, gpa: std.mem.Allocator, arena: std.mem.Allocator, source: [:0]const u8) !T {
    return parseNamed(T, gpa, arena, source, "<zon>");
}

fn parseNamed(T: type, gpa: std.mem.Allocator, arena: std.mem.Allocator, source: [:0]const u8, name: []const u8) !T {
    @setEvalBranchQuota(100_000);
    var diagnostics: std.zon.parse.Diagnostics = undefined;
    return std.zon.parse.fromSlice(T, .{ .gpa = gpa, .arena = arena, .source = source, .diagnostics = &diagnostics }) catch |err| {
        if (err == error.ParseZon) diagnostics.log(name);
        return err;
    };
}

fn io() std.Io {
    return std.Io.Threaded.global_single_threaded.io();
}
