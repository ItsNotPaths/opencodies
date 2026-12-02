// the fork parts in the C ABI: not game correct (fork/)
const contact = @import("../world/contact.zig");
const solver = @import("../world/solver.zig");
const Sim = @import("../sim.zig").Sim;

var hits: [solver.max_hits]solver.Hit = undefined; // of the last sim_collide_cars
var hit_count: usize = 0;

// (hole world-abi :tags world :sev missing-system :needs (world-statics dr1-hull-on-world)) cars by Sim pointer, D3 only: no world handle, slots, world_step or one snapshot
// after each car's sim_step: D3 cars with a hull push each other apart; other cars take no part
pub export fn sim_collide_cars(sims: [*]const *Sim, count: u32, dt: f32) void {
    var list: [contact.max_bodies]contact.Body = undefined;
    var index: [contact.max_bodies]u32 = undefined; // into sims
    var car_count: usize = 0;
    for (sims[0..@min(count, contact.max_bodies)], 0..) |sim, sim_index| {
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
}

// the hits of the last sim_collide_cars, at most max; a < b index its sims
pub export fn sim_hits(out: [*]solver.Hit, limit: u32) u32 {
    const count = @min(hit_count, limit);
    @memcpy(out[0..count], hits[0..count]);
    return @intCast(count);
}
