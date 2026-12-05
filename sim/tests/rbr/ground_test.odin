package tests

import "core:testing"
import sim "../../rbr"

@(test)
ground_hit_reads_both_surfaces_and_the_blend :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	triangle := sim.Ground_Triangle {
		corners = {{0, 0, 0}, {10, 0, 0}, {0, 10, 0}},
		maps    = {0, 1},
		uvs     = {{{0, 0}, {0.5, 0.5}}, {{1, 0}, {0.5, 0.5}}, {{0, 1}, {0.5, 0.5}}},
		blends  = {0, 1, 0},
	}
	maps: [2]sim.Surface_Map
	for cell in 0 ..< len(maps[0]) do maps[0][cell] = u8(cell % sim.SURFACE_MAP_SIDE) // a cell names its column
	maps[1] = 20
	ground := []sim.Ground_Triangle{triangle}
	level := sim.Level{ground = ground, ground_grid = sim.build_ground_grid(ground, context.temp_allocator), surface_maps = maps[:]}

	// at (5, 2): half of corner 1, a fifth of corner 2
	hit, found := sim.ground_hit(level, {5, 2, 1}, {0, 0, -1}, 2)
	testing.expect(test, found)
	testing.expect_value(test, hit.distance, 1)
	testing.expect_value(test, hit.normal, [3]f32{0, 0, 1})
	testing.expect_value(test, hit.surfaces, [2]u8{8, 20}) // u 0.5 on map A: column 8
	testing.expect_value(test, hit.blend, 0.5)

	_, outside := sim.ground_hit(level, {50, 50, 1}, {0, 0, -1}, 2)
	testing.expect(test, !outside)
	empty := sim.Level{ground_grid = sim.build_ground_grid(nil, context.temp_allocator)}
	_, on_nothing := sim.ground_hit(empty, {0, 0, 1}, {0, 0, -1}, 2)
	testing.expect(test, !on_nothing)
}

// The grid only skips triangles a search cannot meet: it finds what testing each triangle on its own finds.
@(test)
ground_grid_finds_what_every_triangle_finds :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	seed: u32 = 12345
	next :: proc(seed: ^u32, low, high: f32) -> f32 {
		seed^ = seed^ * 1664525 + 1013904223
		return low + (high - low) * f32(seed^ >> 8) / f32(1 << 24)
	}
	triangles := make([]sim.Ground_Triangle, 800, context.temp_allocator)
	for &triangle, index in triangles {
		centre := [3]f32{next(&seed, -60, 60), next(&seed, -60, 60), next(&seed, -3, 3)}
		for &corner in triangle.corners do corner = centre + {next(&seed, -6, 6), next(&seed, -6, 6), next(&seed, -1, 1)}
		triangle.maps = {u16(index % 2), 0}
	}
	maps: [2]sim.Surface_Map
	maps[1] = 1
	level := sim.Level{ground = triangles, ground_grid = sim.build_ground_grid(triangles, context.temp_allocator), surface_maps = maps[:]}

	hits := 0
	for _ in 0 ..< 400 {
		start := [3]f32{next(&seed, -55, 55), next(&seed, -55, 55), 5}
		direction := [3]f32{next(&seed, -0.3, 0.3), next(&seed, -0.3, 0.3), -1}
		hit, found := sim.ground_hit(level, start, direction, 10)
		nearest: Maybe(sim.Ground_Hit)
		for &triangle in triangles {
			alone := []sim.Ground_Triangle{triangle}
			single := sim.Level{ground = alone, ground_grid = sim.build_ground_grid(alone, context.temp_allocator), surface_maps = maps[:]}
			if each, each_found := sim.ground_hit(single, start, direction, 10); each_found {
				if best, has := nearest.?; !has || each.distance < best.distance do nearest = each
			}
		}
		best, has_best := nearest.?
		testing.expect_value(test, found, has_best)
		if found && has_best {
			testing.expect_value(test, hit.distance, best.distance)
			testing.expect_value(test, hit.surfaces, best.surfaces)
		}
		if found do hits += 1
	}
	testing.expectf(test, hits > 150, "%d hits", hits) // the searches meet the ground often enough to mean something
}
