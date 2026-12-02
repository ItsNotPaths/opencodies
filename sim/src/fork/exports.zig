// the fork parts in the C ABI: not game correct (fork/)
const contact = @import("../world/contact.zig");
const solver = @import("../world/solver.zig");
const sim_model = @import("../sim.zig");
const Sim = sim_model.Sim;

var hits: [solver.max_hits]solver.Hit = undefined; // of the last sim_collide_cars
var hit_count: usize = 0;

// one car per Sim; the world (world/exports.zig) holds a match's cars itself
// after each car's sim_step: D3 cars with a hull push each other apart; other cars take no part. false: more cars
// than contact.max_bodies, a null or repeated car, or dt out of (0, sim max_dt]
pub export fn sim_collide_cars(sims: ?[*]const ?*Sim, count: u32, dt: f32) bool {
    const given = (sims orelse return false)[0..count];
    if (count > contact.max_bodies or !sim_model.validDt(dt)) return false;
    for (given, 0..) |sim, sim_index| {
        const car = sim orelse return false;
        for (given[0..sim_index]) |earlier| if (earlier == car) return false;
    }
    var list: [contact.max_bodies]contact.Body = undefined;
    var index: [contact.max_bodies]u32 = undefined; // into sims
    var car_count: usize = 0;
    for (given, 0..) |maybe_sim, sim_index| {
        const sim = maybe_sim.?; // checked above
        const d3 = switch (sim.game) {
            .d3 => |*d3| d3,
            .dr1, .fh => continue,
        };
        const hull = sim.car.hull orelse continue;
        list[car_count] = .{ .rigid = sim.car.rigid(), .hull = hull, .state = &d3.body };
        index[car_count] = @intCast(sim_index);
        car_count += 1;
    }
    var found: [contact.max_pairs]contact.Pair = undefined;
    const pairs = contact.collide(list[0..car_count], &found, dt);
    const out = solver.solve(list[0..car_count], pairs, dt, &hits);
    for (out) |*hit| {
        hit.first = index[hit.first];
        hit.second = index[hit.second];
    }
    hit_count = out.len;
    return true;
}

// the hits of the last sim_collide_cars, at most limit, and how many in count; first < second index its sims
pub export fn sim_hits(out: ?[*]solver.Hit, limit: u32, count: ?*u32) bool {
    const list = out orelse return false;
    const written = count orelse return false;
    const taken = @min(hit_count, limit);
    @memcpy(list[0..taken], hits[0..taken]);
    written.* = @intCast(taken);
    return true;
}
