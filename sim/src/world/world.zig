// The world around the cars: where the wheels find the ground, the track and its materials, the hulls against it
// (ws.md, workstream W)
const std = @import("std");
const body_model = @import("../shared/body.zig");
const chassis = @import("../shared/chassis.zig");
const ground = @import("../shared/ground.zig");
const Mesh = @import("../shared/mesh.zig").Mesh;
const jpk = @import("../shared/jpk.zig");
const surface_xml = @import("../shared/surface.zig");
const zon = @import("../zon.zig");
const material_model = @import("../material.zig");
const contact = @import("contact.zig");
const solver = @import("solver.zig");
const Material = material_model.Material;
const Car = @import("../car.zig").Car;
const allocator = @import("../sim.zig").allocator;

// where the wheels find the ground: one plane per wheel until a level is loaded
pub const World = struct {
    planes: [4]ground.Plane = ground.flat,
    plane_material: Material = ground.plain,
    track: ?Mesh = null,
    level: []Material = &.{}, // the level's own materials, by material index
    sea_level: f64 = 0, // m; D3 levels have none: 0

    pub fn surface(world: *World) ground.Ground {
        return if (world.track) |*track| .{ .track = track } else .{ .planes = .{ .each = world.planes, .material = &world.plane_material } };
    }

    // the car's hull against the track, if both exist
    pub fn collide(world: *World, car: Car, body: *body_model.State, dt: f32) void {
        const track = if (world.track) |*track| track else return;
        const hull = car.hull orelse return;
        const bodies = [1]contact.Body{.{ .rigid = car.rigid(), .hull = hull, .state = body }};
        var found: [contact.max_contacts]contact.Pair = undefined;
        var hits: [solver.max_hits]solver.Hit = undefined; // body pairs only: none here
        _ = solver.solve(&bodies, contact.collideTrack(&bodies, track, &found, dt), dt, &hits);
    }

    // FH's hull path, frozen as it was before the world (ws.md, workstream W)
    pub fn collideChassis(world: *World, car: Car, body: *body_model.State, dt: f32) void {
        const track = if (world.track) |*track| track else return;
        if (car.hull) |hull| chassis.step(car.rigid(), hull, body, track, dt);
    }

    // a D3 level's materials: a list of Material (import/d3.py, sim/data/materials); a DR1 surface_materials.xml gives
    // only the codes: stand-ins until fill
    pub fn load(world: *World, jpk_path: [*:0]const u8, materials_path: [*:0]const u8, packing: jpk.Packing) !void {
        const track = try readFile(jpk_path);
        defer allocator.free(track);
        var files: std.heap.ArenaAllocator = .init(allocator);
        defer files.deinit();
        const materials = switch (packing) {
            .d3 => try zon.load([]Material, allocator, files.allocator(), std.mem.span(materials_path)),
            .dr1 => try standIns(files.allocator(), materials_path),
        };
        try world.setTrack(try jpk.load(allocator, track, materials, packing));
    }

    // sea level 0 until the level gives one
    pub fn setTrack(world: *World, mesh: Mesh) !void {
        var track = mesh;
        errdefer track.deinit();
        const level = try allocator.dupe(Material, mesh.materials);
        world.deinit();
        world.track = mesh;
        world.level = level;
        world.sea_level = 0;
    }

    // the stand-ins take the real material of their code from list
    pub fn fill(world: *World, list: []const Material) void {
        for (world.level) |*material| {
            if (!material.isBare()) continue;
            const index = material_model.find(list, material.code()) orelse continue;
            if (std.mem.eql(u8, list[index].origin(), material.origin())) material.* = list[index];
        }
    }

    pub fn deinit(world: *World) void {
        if (world.track) |*track| track.deinit();
        allocator.free(world.level);
        world.track = null;
        world.level = &.{};
    }
};

fn standIns(arena: std.mem.Allocator, codes_path: [*:0]const u8) ![]Material {
    const bxml = try readFile(codes_path);
    defer allocator.free(bxml);
    const codes = try surface_xml.codes(allocator, bxml);
    defer allocator.free(codes);
    const out = try arena.alloc(Material, codes.len);
    for (out, codes) |*material, code| material.* = material_model.bare("dr1", code);
    return out;
}

const max_file_size = 256 << 20; // a track.jpk is tens of MB

fn readFile(path: [*:0]const u8) ![]u8 {
    const io = std.Io.Threaded.global_single_threaded.io();
    return std.Io.Dir.cwd().readFileAlloc(io, std.mem.span(path), allocator, .limited(max_file_size));
}
