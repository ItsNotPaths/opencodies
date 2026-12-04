// The level around the cars: where the wheels find the ground, the track and its materials, the hulls against it
// (ws.md, workstream W)
const std = @import("std");
const body_model = @import("../shared/body.zig");
const chassis = @import("../shared/chassis.zig");
const ground = @import("../shared/ground.zig");
const mesh_model = @import("../shared/mesh.zig");
const Mesh = mesh_model.Mesh;
const jpk = @import("../shared/jpk.zig");
const surface_xml = @import("../shared/surface.zig");
const zon = @import("../zon.zig");
const material_model = @import("../material.zig");
const contact = @import("contact.zig");
const solver = @import("solver.zig");
const Material = material_model.Material;
const Car = @import("../car.zig").Car;
const allocator = @import("../sim.zig").allocator;

// whose wheels the level has materials for: the D3 and DR1 cars' (a track loaded from its game's files), or only
// its own game's, which read their own surfaces (a level handed over as triangles, as rb-rowser's)
pub const Tyres = enum { carried, own };

// where the wheels find the ground: one plane per wheel until a level is loaded
pub const Level = struct {
    planes: [4]ground.Plane = ground.flat,
    plane_material: Material = ground.plain,
    track: ?Mesh = null,
    materials: []Material = &.{}, // the level's own materials for the wheels, by material index: tyres carried
    surfaces: []contact.Surface = &.{}, // what a hull meets on each material, by material index
    tyres: Tyres = .carried,
    sea_level: f64 = 0, // m; D3 levels have none: 0
    pose: body_model.State = contact.still, // of the level as a body: the world frame; nothing moves it

    // (hole wheel-cast :tags world :sev missing-system) the wheels find only the track or planes; they should find the nearest face of any body, static or moving, and that face's velocity (rb-rowser's prop_cast)
    pub fn surface(level: *Level) ground.Ground {
        return if (level.track) |*track| .{ .track = track } else .{ .planes = .{ .each = level.planes, .material = &level.plane_material } };
    }

    // the level as a body in a solve: no mass, still
    pub fn body(level: *Level) contact.Body {
        return contact.levelBody(&level.pose);
    }

    // a car's hull against the track, if there is one: the world's solve with one car
    pub fn collide(level: *Level, rigid: body_model.Body, hull: chassis.Hull, state: *body_model.State, dt: f32) void {
        const track = if (level.track) |*track| track else return;
        const bodies = [2]contact.Body{ .of(rigid, hull, state, .car), level.body() };
        var found: [contact.max_contacts]contact.Pair = undefined;
        var fixed: solver.FixedScratch(contact.max_contacts, bodies.len) = .{};
        var hits: [1]solver.Hit = undefined;
        _ = solver.solve(&bodies, contact.collideLevel(&bodies, 1, .{}, track, level.surfaces, &found, dt), dt, fixed.scratch(), &hits);
    }

    // FH's hull path, frozen as it was before the world (ws.md, workstream W)
    pub fn collideChassis(level: *Level, car: Car, state: *body_model.State, dt: f32) void {
        const track = if (level.track) |*track| track else return;
        if (car.hull) |hull| chassis.step(car.rigid(), hull, state, track, dt);
    }

    // a D3 level's materials: a list of Material (import/d3.py, sim/data/materials); a DR1 surface_materials.xml gives
    // only the codes: stand-ins until fill
    pub fn load(level: *Level, jpk_path: [*:0]const u8, materials_path: [*:0]const u8, packing: jpk.Packing) !void {
        const track = try readFile(jpk_path);
        defer allocator.free(track);
        var files: std.heap.ArenaAllocator = .init(allocator);
        defer files.deinit();
        const materials = switch (packing) {
            .d3 => try zon.load([]Material, allocator, files.allocator(), std.mem.span(materials_path)),
            .dr1 => try standIns(files.allocator(), materials_path),
        };
        try level.setTrack(try jpk.load(allocator, track, materials, packing));
    }

    // sea level 0 until the level gives one; every material meets a hull as the D3 track does
    pub fn setTrack(level: *Level, mesh: Mesh) !void {
        var track = mesh;
        errdefer track.deinit();
        const materials = try allocator.dupe(Material, mesh.materials);
        errdefer allocator.free(materials);
        const surfaces = try allocator.alloc(contact.Surface, mesh.materials.len);
        @memset(surfaces, contact.track_surface);
        level.deinit();
        level.track = mesh;
        level.materials = materials;
        level.surfaces = surfaces;
        level.tyres = .carried;
        level.sea_level = 0;
    }

    // a level handed over as triangles, each with its surface by its material; no materials for the D3 and DR1
    // wheels. Sea level 0
    pub fn setTriangles(level: *Level, triangles: []const mesh_model.Triangle, surfaces: []const contact.Surface) !void {
        var track = try Mesh.init(allocator, triangles, &.{});
        errdefer track.deinit();
        const own = try allocator.dupe(contact.Surface, surfaces);
        level.deinit();
        level.track = track;
        level.surfaces = own;
        level.tyres = .own;
        level.sea_level = 0;
    }

    // the stand-ins take the real material of their code from list
    pub fn fill(level: *Level, list: []const Material) void {
        for (level.materials) |*material| {
            if (!material.isBare()) continue;
            const index = material_model.find(list, material.code()) orelse continue;
            if (std.mem.eql(u8, list[index].origin(), material.origin())) material.* = list[index];
        }
    }

    pub fn deinit(level: *Level) void {
        if (level.track) |*track| track.deinit();
        allocator.free(level.materials);
        allocator.free(level.surfaces);
        level.track = null;
        level.materials = &.{};
        level.surfaces = &.{};
        level.tyres = .carried;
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
