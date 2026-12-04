// SuspensionSystem::doHeightChecks 0xf59570: where each wheel finds the ground, on the shared track mesh. The game
// copies the triangles in a box around each wheel's ray from its CQTC grid into a TriangleCache (100 at most) and
// queries that; here the mesh gives the triangles, through the same triangle-box test.
const std = @import("std");
const body_model = @import("body.zig");
const math = @import("math.zig");
const suspension = @import("suspension.zig");
const tyre = @import("tyre.zig");
const mesh = @import("../shared/mesh.zig");

const V4 = body_model.V4;
const dot4 = body_model.dot4;
const System = suspension.System;
const WheelData = suspension.WheelData;
const Wheel = suspension.Wheel;

pub const none: u16 = 0xffff; // no material

// a NePhysicsMaterial and its SurfaceSpec (the material manager's data entry), the fields the query reads
pub const Material = extern struct {
    code: [4]u8, // m_ID
    ellipsoid: bool, // +0x38 m_useEllipsoidTyreCollision
    bumps_wavelength: f32, // SurfaceSpec+0x4
    bumps_magnitude: f32, // +0x8
    depth: f32, // +0xc
    simulation: suspension.Surface, // +0x1c, the tyre code at +0x44
    slowdown: [3]Slowdown, // +0x48 on the surface, +0x54 wall riding, +0x60 soft edges
    wear_multiple: f32, // +0xb4
    dirt_buildup: bool, // +0xb8 m_dirtTyreBuildup
    roughness: f32, // +0x6c: kicks the car's spin above 8 m/s
};

// SurfaceSlowDownParameters
pub const Slowdown = extern struct {
    factor: f32, // m/s^2 at full slowdown
    minimum_speed: f32, // none below it
    full_speed: f32, // full from it
};

// the car fields the query reads
pub const Car = extern struct {
    render_offsets: [4][4]f32, // car+0x60 m_wheelRenderOffsets
    detached: [4]bool, // car+0x11fd4 CarDamage::getWheelDetached
    speed: f32, // car+0x8264
    bump_scale: f32, // car+0x69ac
    simulation_type: u32, // car+0x6db0: 0 records the contacted materials
};

pub const Ground = extern struct {
    track: *const mesh.Mesh,
    materials: [*]const Material, // one per track material
    compounds: [4][*]const tyre.SubTyre, // each wheel's tyre compound (RuntimeTyre+0x28)
    compound_lens: [4]u32,
    car: Car,

    pub fn heightChecks(ground: Ground, system: *System, body: body_model.RigidBody, data: *[4]WheelData, wheels: *[4]Wheel, dt: f32) void {
        doHeightChecks(ground, system, body, data, wheels, true, dt);
    }

    fn compound(ground: Ground, wheel_index: usize) []const tyre.SubTyre {
        return ground.compounds[wheel_index][0..ground.compound_lens[wheel_index]];
    }
};

pub const Triangle = extern struct { vertices: [3][4]f32, material: u16 };

pub const Hit = extern struct { fraction: f32, normal: [4]f32, material: u16 };

const capacity = 100; // TriangleCache

pub const Cache = struct {
    buffer: [capacity]Triangle = undefined,
    count: usize = 0,

    pub fn items(cache: *const Cache) []const Triangle {
        return cache.buffer[0..cache.count];
    }
};

fn splat(value: f32) V4 {
    return @splat(value);
}

const cos75: f32 = 0.258819043636322; // 0x2736320

// 0xf59570; end_frame: the bumps move the contact
pub fn doHeightChecks(ground: Ground, system: *System, body: body_model.RigidBody, data: *[4]WheelData, wheels: *[4]Wheel, end_frame: bool, dt: f32) void {
    const count = @min(system.wheel_count, 4);
    const left: V4 = body.rows[0];
    const back: V4 = body.rows[1];
    const up: V4 = body.rows[2];
    var old: [4]f32 = undefined;
    var push: [4]V4 = @splat(splat(0)); // the ellipsoid's push out of the triangles
    var start: [4]V4 = undefined;
    var end: [4]V4 = undefined;
    for (data[0..count], wheels[0..count], 0..) |*entry, *wheel, wheel_index| {
        old[wheel_index] = entry.height_if_on_ground;
        entry.height_if_on_ground = -1000;
        setContactSurface(ground, wheel, wheel_index, none);
        wheel.has_geometry = false;
        wheel.has_material = false;
        wheel.metal = false;
        wheel.surface_normal = up;
        var offset: V4 = ground.car.render_offsets[wheel_index];
        offset[3] = 0;
        var base = (splat(0) * @as(V4, body.rows[3]) + splat(offset[2]) * up) + (splat(offset[0]) * left + splat(offset[1]) * back);
        base = base + @as(V4, entry.rest_position) + splat(system.computer_driver_centre_of_mass_offset) * up;
        base[3] = 1;
        const top = (0 + wheel.maximum_height) + wheel.maximum_radius;
        const bottom = wheel.minimum_height - 0.1;
        const air = entry.in_air_factor * 1.4 - 0.2;
        const splay = if (air > 1) 1 else math.maxss(air, 0);
        const lean = left * splat(splay) * splat(math.sign(wheel.rest_position[0])); // a wheel long in the air feels outward
        start[wheel_index] = splat(top) * up + base + splat(0.05) * lean;
        end[wheel_index] = (base + up * splat(bottom)) - lean * splat(0.2);
    }

    for (data[0..count], wheels[0..count], 0..) |*entry, *wheel, wheel_index| {
        if (ground.car.detached[wheel_index]) continue;
        const top = (0 + wheel.maximum_height) + wheel.maximum_radius;
        const span = (wheel.minimum_height - 0.1) - top;
        const pad = wheel.maximum_radius * 1.01;
        const pads: V4 = .{ pad, pad, pad, 0 };
        var cache: Cache = .{};
        if (system.ground_geometries == 0) gather(ground.track, minps(start[wheel_index], end[wheel_index]) - pads, pads + maxps(start[wheel_index], end[wheel_index]), &cache);
        const hit = rayCast(cache.items(), start[wheel_index], end[wheel_index]) orelse continue;
        const axis: V4 = entry.spring_axis_world;
        const normal: V4 = hit.normal;
        const facing = dot4(axis, normal);
        if (cos75 >= facing) continue; // steeper than 75 deg; small entities are not queried
        entry.height_if_on_ground = span * hit.fraction + top;

        if (cache.count != 0) {
            const center = (splat(hit.fraction) * (end[wheel_index] - start[wheel_index]) + start[wheel_index]) + axis * splat(wheel.radius);
            const ellipsoid_result = ellipsoid(cache.items(), ground.materials, wheel.*, center, entry.side_axis, axis);
            push[wheel_index] = ellipsoid_result.push;
            wheel.contacted_count = 0;
            if (ground.car.simulation_type == 0) {
                wheel.outermost_contacted = if (0 > wheel.rest_position[0]) 2 else 0;
                const side = splat(wheel.width) * @as(V4, entry.side_axis);
                const near = rayCast(cache.items(), start[wheel_index] + side, end[wheel_index] + side);
                const far = rayCast(cache.items(), start[wheel_index] - side, end[wheel_index] - side);
                wheel.contacted = .{ if (near) |near_hit| near_hit.material else ellipsoid_result.material, hit.material, if (far) |far_hit| far_hit.material else none };
                wheel.contacted_count = 3;
            }
        }

        const ellipsoid_factor = if (facing >= 0.9397) 1 else (facing * 1.0641694) * (facing * 1.0641694); // past 20 deg a rise climbs slower
        const material = ground.materials[hit.material];
        setContactSurface(ground, wheel, wheel_index, hit.material);
        wheel.has_geometry = true;
        wheel.has_material = true;
        wheel.metal = std.mem.eql(u8, &material.code, "MET*");
        wheel.surface_normal = normal;
        var bump = entry.bump_offset[0];
        if (end_frame) {
            const floor = entry.bump_offset[0] - dt * ground.car.speed * 0.1736482;
            bump = math.maxss(bumpOffset(material, start[wheel_index], ground.car.bump_scale), floor);
            entry.bump_offset[1] = bump;
        }
        var height = entry.height_if_on_ground - material.depth - wheel.radius_modifier;
        entry.height_before_noise = travel(wheel.*, height);
        height = height + bump;
        entry.height_if_on_ground = height;
        const was = travel(wheel.*, old[wheel_index]);
        if (height >= wheel.minimum_height and old[wheel_index] >= wheel.minimum_height and @abs(dot4(push[wheel_index], entry.side_axis)) / wheel.width >= 0.25) {
            // pushed sideways: the contact rises no faster than the wheel moves into the side
            const velocity = velocityAt(body, start[wheel_index] - @as(V4, body.rows[3]));
            if ((height - was) / dt > @abs(dot4(entry.side_axis, velocity)) * 0.5) {
                const climb = dot4(up, velocity);
                const limit = (if (0 > climb) 0.2 * dt - climb * dt else 0.2 * dt) + was;
                if (height > limit) height = limit;
                entry.height_if_on_ground = height;
            }
        }
        if (1 > ellipsoid_factor and height - was > 0) entry.height_if_on_ground = was + (height - was) * ellipsoid_factor;
    }

    for (data[0..count], wheels[0..count]) |*entry, wheel| entry.ground_normal = bend(wheel.surface_normal, entry.spring_axis_world);
}

// clamped to the wheel travel, NaN gives the bottom
fn travel(wheel: Wheel, height: f32) f32 {
    return if (height > wheel.maximum_height) wheel.maximum_height else math.maxss(height, wheel.minimum_height);
}

// the normal bent toward the axis while it is more than 80 deg off
fn bend(normal: V4, axis: V4) V4 {
    var bent = normal;
    while (0.173 > dot4(axis, bent)) {
        const step = bent + splat(0.05) * axis;
        const squares = step * step;
        bent = body_model.normalize4(step, (squares[0] + squares[1]) + (squares[2] + squares[3]));
    }
    return bent;
}

// SSE minps/maxps: a unless b is smaller/larger
fn minps(first: V4, second: V4) V4 {
    return @select(f32, first < second, first, second);
}

fn maxps(first: V4, second: V4) V4 {
    return @select(f32, first > second, first, second);
}

fn point(vector: @Vector(3, f32)) V4 {
    return .{ vector[0], vector[1], vector[2], 1 };
}

// a vector in the game's lanes: x left, y up, z forward
fn gameLanes(vector: V4) V4 {
    return .{ vector[0], vector[2], -vector[1], vector[3] };
}

// 0xe0ab10 getTrianglesFromStaticCQTCs, on the mesh: the triangles testTriangleWithAABB passes, in mesh order
pub fn gather(track: *const mesh.Mesh, low: V4, high: V4, cache: *Cache) void {
    if (!std.math.isFinite(@reduce(.Add, low + high))) return; // the mesh grid takes no NaN; the game's case is unchecked
    const half = (high - low) * splat(0.5);
    const center = half + low;
    const margin: @Vector(3, f32) = @splat(0.01); // the mesh's own box test only narrows the candidates
    var near: [512]u32 = undefined;
    const low_xyz: @Vector(3, f32) = .{ low[0], low[1], low[2] };
    const high_xyz: @Vector(3, f32) = .{ high[0], high[1], high[2] };
    for (track.faces(low_xyz - margin, high_xyz + margin, &near)) |face_index| {
        const face = track.triangles[face_index];
        const corners: [3][4]f32 = .{ point(face.corners[0]), point(face.corners[1]), point(face.corners[2]) };
        if (!boxOverlaps(center, half, .{ corners[0], corners[1], corners[2] })) continue;
        if (cache.count == capacity) return;
        cache.buffer[cache.count] = .{ .vertices = corners, .material = face.material };
        cache.count += 1;
    }
}

// 0xdf6140 PhysicsCollisionFunctions::testTriangleWithAABB: separating axes, the box's own three first. Worked in the
// game's lanes (x, z, -y), so its axes come in its order; the answer has no frame
pub fn boxOverlaps(box_center: V4, box_half: V4, triangle: [3]V4) bool {
    const center = gameLanes(box_center);
    const half: V4 = .{ box_half[0], box_half[2], box_half[1], box_half[3] };
    const first_corner = gameLanes(triangle[0]) - center;
    const second_corner = gameLanes(triangle[1]) - center;
    const third_corner = gameLanes(triangle[2]) - center;
    inline for (.{ 1, 0, 2 }) |axis_index| {
        const low = math.minss(third_corner[axis_index], math.minss(second_corner[axis_index], first_corner[axis_index]));
        const high = math.maxss(third_corner[axis_index], math.maxss(second_corner[axis_index], first_corner[axis_index]));
        if (low > half[axis_index] or 0 - half[axis_index] > high) return false;
    }
    const unscaled_normal = body_model.cross(first_corner - second_corner, first_corner - third_corner);
    const squares = unscaled_normal * unscaled_normal;
    const unit_normal = body_model.normalize4(unscaled_normal, (squares[0] + squares[2]) + (squares[1] + squares[3]));
    const distance = dot4(first_corner, unit_normal);
    const extent = (@abs(unit_normal[0]) * half[0] + @abs(unit_normal[1]) * half[1]) + @abs(unit_normal[2]) * half[2];
    if (distance > extent or -extent > distance) return false;

    const half_x, const half_y, const half_z = .{ half[0], half[1], half[2] };
    var edge = second_corner - first_corner;
    if (separated(third_corner[1] * edge[2] - third_corner[2] * edge[1], first_corner[1] * edge[2] - first_corner[2] * edge[1], @abs(edge[2]) * half_y + @abs(edge[1]) * half_z)) return false;
    if (separated((0 - edge[2]) * third_corner[0] + third_corner[2] * edge[0], first_corner[0] * (0 - edge[2]) + first_corner[2] * edge[0], @abs(edge[0]) * half_z + @abs(edge[2]) * half_x)) return false;
    if (separated(second_corner[0] * edge[1] - second_corner[1] * edge[0], edge[1] * third_corner[0] - edge[0] * third_corner[1], @abs(edge[1]) * half_x + @abs(edge[0]) * half_y)) return false;
    edge = third_corner - second_corner;
    if (separated(third_corner[1] * edge[2] - third_corner[2] * edge[1], first_corner[1] * edge[2] - first_corner[2] * edge[1], @abs(edge[1]) * half_z + @abs(edge[2]) * half_y)) return false;
    if (separated((0 - edge[2]) * third_corner[0] + third_corner[2] * edge[0], first_corner[0] * (0 - edge[2]) + first_corner[2] * edge[0], @abs(edge[0]) * half_z + @abs(edge[2]) * half_x)) return false;
    if (separated(second_corner[0] * edge[1] - edge[0] * second_corner[1], first_corner[0] * edge[1] - first_corner[1] * edge[0], @abs(edge[1]) * half_x + @abs(edge[0]) * half_y)) return false;
    edge = first_corner - third_corner;
    if (separated(second_corner[1] * edge[2] - second_corner[2] * edge[1], first_corner[1] * edge[2] - first_corner[2] * edge[1], half_z * @abs(edge[1]) + half_y * @abs(edge[2]))) return false;
    if (separated(second_corner[2] * edge[0] + (0 - edge[2]) * second_corner[0], first_corner[2] * edge[0] + first_corner[0] * (0 - edge[2]), @abs(edge[2]) * half_x + half_z * @abs(edge[0]))) return false;
    return !separated(second_corner[0] * edge[1] - second_corner[1] * edge[0], edge[1] * third_corner[0] - edge[0] * third_corner[1], half_x * @abs(edge[1]) + @abs(edge[0]) * half_y);
}

// the projections p, q of the triangle on an edge axis miss -rad..rad; p, q in the game's compare order
fn separated(first: f32, second: f32, radius: f32) bool {
    const low, const high = if (first > second) .{ second, first } else .{ first, second };
    return low > radius or -radius > high;
}

// 0xdeca20: two-sided Moller-Trumbore over 4 lanes, the fraction of ray at the hit
fn hitFraction(origin: V4, ray: V4, triangle: [3]V4) ?f32 {
    const corner: V4 = triangle[0];
    const edge_first = @as(V4, triangle[1]) - corner;
    const edge_second = @as(V4, triangle[2]) - corner;
    const ray_cross = body_model.cross(ray, edge_second);
    const determinant = dot4(ray_cross, edge_first);
    if (determinant > -1e-6 and 1e-6 > determinant) return null;
    const inverse = 1 / determinant;
    const offset = origin - corner;
    const first_weight = dot4(ray_cross, offset) * inverse;
    if (-1e-6 > first_weight or first_weight > just_past_one) return null;
    const offset_cross = body_model.cross(offset, edge_first);
    const second_weight = dot4(ray, offset_cross) * inverse;
    if (-1e-6 > second_weight or second_weight + first_weight > just_past_one) return null;
    const fraction = inverse * dot4(edge_second, offset_cross);
    if (-1e-6 > fraction or fraction > just_past_one) return null;
    return fraction;
}

const just_past_one: f32 = 0x1.000010p0; // 0x272f9e0

// 0xdfdda0 TriangleCache::rayCast: the nearest hit from start to end, the first triangle on a tie
pub fn rayCast(triangles: []const Triangle, start: V4, end: V4) ?Hit {
    const ray = end - start;
    var best: f32 = 1e38;
    var best_index: ?usize = null;
    for (triangles, 0..) |triangle, index| {
        const fraction = hitFraction(start, ray, .{ triangle.vertices[0], triangle.vertices[1], triangle.vertices[2] }) orelse continue;
        if (best > fraction) {
            best = fraction;
            best_index = index;
        }
    }
    const triangle = triangles[best_index orelse return null];
    const corner: V4 = triangle.vertices[0];
    const unscaled_normal = body_model.cross(@as(V4, triangle.vertices[1]) - corner, @as(V4, triangle.vertices[2]) - corner);
    const squares = unscaled_normal * unscaled_normal;
    return .{ .fraction = best, .normal = body_model.normalize4(unscaled_normal, (squares[0] + squares[1]) + (squares[2] + squares[3])), .material = triangle.material };
}

pub const Push = extern struct { depth: f32 = 0, push: [4]f32 = .{ 0, 0, 0, 0 }, normal: [4]f32 = .{ 0, 0, 0, 0 }, material: u16 = none };

// 0xf355a0 SuspensionSystem::ellipsoidWheelCollision: the tyre as an ellipsoid about center against the triangles
// whose material asks for it; the deepest along the suspension axis wins (the first on a tie). side: the wheel's
// side axis, axis: the suspension axis. push = depth along the normal less that along the axis
pub fn ellipsoid(triangles: []const Triangle, materials: [*]const Material, wheel: Wheel, center: V4, side: V4, axis: V4) Push {
    var result: Push = .{};
    for (triangles) |triangle| {
        if (!materials[triangle.material].ellipsoid) continue;
        const corners = [3]V4{ triangle.vertices[0], triangle.vertices[1], triangle.vertices[2] };
        const unscaled_normal = body_model.cross(corners[1] - corners[0], corners[2] - corners[0]);
        const squares = unscaled_normal * unscaled_normal;
        const unit_normal = body_model.normalize4(unscaled_normal, (squares[0] + squares[1]) + (squares[2] + squares[3]));
        var closest = center - splat(dot4(unit_normal, center) - dot4(corners[0], unit_normal)) * unit_normal; // center in the plane, then into the triangle
        for (0..3) |edge_index| {
            const start_corner = corners[edge_index];
            const edge = corners[(edge_index + 1) % 3] - start_corner;
            const unscaled_inward = body_model.cross(edge, unit_normal);
            const inward_squares = unscaled_inward * unscaled_inward;
            const inward = body_model.normalize4(unscaled_inward, (inward_squares[0] + inward_squares[1]) + (inward_squares[2] + inward_squares[3]));
            const relative = closest - start_corner;
            const out_of_edge = dot4(inward, relative);
            if (!(out_of_edge > 0)) continue;
            if (0 > dot4(edge, relative)) {
                closest = start_corner;
            } else if (0 > dot4(edge, edge - relative)) {
                closest = edge + start_corner;
            } else {
                closest = closest - inward * splat(out_of_edge);
            }
        }
        const difference = center - closest;
        const difference_squares = difference * difference;
        const distance = @sqrt((difference_squares[0] + difference_squares[1]) + (difference_squares[2] + difference_squares[3]));
        if (0.0001 > distance or distance > wheel.maximum_radius) continue;
        var direction = difference / splat(distance);
        const cosine = @abs(dot4(side, direction));
        const reach = if (cosine > wheel.critical_cosine) wheel.width / cosine else wheel.radius / @sqrt(1 - cosine * cosine);
        const depth = reach - distance;
        if (0 > depth) continue;
        var along = dot4(direction, axis) * depth;
        if (0 > along) {
            along = reach - along;
            direction = -direction;
        }
        if (!(along > result.depth)) continue;
        result = .{ .depth = along, .push = splat(depth) * direction - axis * splat(along), .normal = direction, .material = triangle.material };
    }
    return result;
}

// 0xf7a880 RigidBody::calculateVelocityAtRelativePosition
pub fn velocityAt(body: body_model.RigidBody, offset: V4) V4 {
    return body_model.cross(body.angular_velocity, offset) + @as(V4, body.velocity);
}

// 0xf34430 SuspensionSystem::getBumpOffsetForSurface: value noise on a 256 x 256 lattice over x, -y in wavelengths,
// the lattice values hashed from square roots
pub fn bumpOffset(material: Material, position: V4, scale: f32) f32 {
    const lattice_x: u32 = @bitCast(math.truncate(position[0] / material.bumps_wavelength * 256));
    const lattice_z: u32 = @bitCast(math.truncate(-position[1] / material.bumps_wavelength * 256)); // the game's z
    const fraction_x, const cell_x = .{ lattice_x & 0xff, lattice_x >> 8 & 0xff };
    const fraction_z, const cell_z = .{ lattice_z & 0xff, lattice_z >> 8 & 0xff };
    const next_cell_x = (cell_x + 1) & 0xff;
    const next_cell_z = (cell_z + 1) & 0xff;
    const near_x = (lattice(next_cell_x << 8 | cell_z) * fraction_x + lattice(cell_x << 8 | cell_z) * (256 - fraction_x)) >> 8;
    const far_x = (lattice(next_cell_x << 8 | next_cell_z) * fraction_x + lattice(cell_x << 8 | next_cell_z) * (256 - fraction_x)) >> 8;
    const cell_value: i32 = @bitCast((far_x * fraction_z + near_x * (256 - fraction_z)) >> 8);
    return @as(f32, @floatFromInt(cell_value - 128)) * material.bumps_magnitude * 0.0078125 * scale;
}

fn lattice(index: u32) u32 {
    const root = @sqrt(@as(f32, @floatFromInt(index)) + 2.158833);
    return @as(u32, @bitCast(math.truncate(root * 987345.6))) & 0xff;
}

// 0xf59230 Wheel::setContactSurface: the surface under the wheel becomes the target, blended toward at
// |target - current| per unit rate; from the air it applies at once. Also the tyre's graphs for it
fn setContactSurface(ground: Ground, wheel: *Wheel, wheel_index: usize, material_index: u16) void {
    if (wheel.contact_surface == material_index) return;
    if (material_index == none) {
        wheel.surface = std.mem.zeroes(suspension.Surface);
        wheel.surface_target = wheel.surface;
        tyre.setActiveSurface(&wheel.tyre, &wheel.set_target, &wheel.set_rate, ground.compound(wheel_index), 0);
        wheel.contact_surface = none;
        wheel.contact = false;
        wheel.ground_effect = 0;
        return;
    }
    const simulation = ground.materials[material_index].simulation;
    wheel.surface_target = simulation;
    tyre.setActiveSurface(&wheel.tyre, &wheel.set_target, &wheel.set_rate, ground.compound(wheel_index), simulation.tyre_code);
    if (wheel.contact_surface == none) {
        wheel.surface_rate = std.mem.zeroes(suspension.Surface);
        wheel.surface = simulation;
    } else {
        const rate: *[10]f32 = @ptrCast(&wheel.surface_rate);
        for (rate, @as(*const [10]f32, @ptrCast(&wheel.surface_target)), @as(*const [10]f32, @ptrCast(&wheel.surface))) |*rate_entry, target, current| rate_entry.* = @abs(target - current);
    }
    wheel.contact_surface = material_index;
    wheel.contact = true;
    wheel.ground_effect = simulation.resists_torque_factor;
}
