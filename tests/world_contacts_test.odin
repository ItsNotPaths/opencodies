package tests

import "core:testing"
import importer "../import"
import sim "../sim"

// A cast in the world reads the ground triangle it struck, though one with no area before it stays out of the world.
@(test)
a_world_cast_reads_the_surface_of_the_triangle_it_struck :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	ground := [?]sim.Ground_Triangle {
		{corners = {{0, 0, 0}, {1, 1, 0}, {2, 2, 0}}}, // a line: no area
		{corners = {{-200, -200, 0}, {200, -200, 0}, {200, 200, 0}}, maps = {0, 0}},
		{corners = {{-200, -200, 0}, {200, 200, 0}, {-200, 200, 0}}, maps = {1, 1}},
	}
	maps := make([]sim.Surface_Map, 2, context.temp_allocator)
	for &cell in maps[1] do cell = 1
	materials := [2]sim.Material{{kind = .Gravel, response = sim.Bounce{}}, {kind = .Tarmac, response = sim.Bounce{}}}
	level := sim.Level{ground = ground[:], ground_grid = sim.build_ground_grid(ground[:], context.temp_allocator), surface_maps = maps, materials = materials[:]}
	hull, problem := importer.import_hull({cube_hull()}, {0, 0, 0}, context.temp_allocator)
	testing.expect_value(test, problem, "")
	car := sim.Car{body = {inverse_mass = 1.0 / 1000, inverse_inertia = matrix[3, 3]f32{0.001, 0, 0, 0, 0.001, 0, 0, 0, 0.001}}, hull = hull}
	link, started := sim.start_world(car, level, sim.Body_State{position = {0, 0, 50}, orientation = 1}, context.temp_allocator)
	testing.expect(test, started)
	if !started do return
	defer sim.end_world(link, context.temp_allocator)
	for check in ([2]struct {
			x, y:    f32,
			surface: u8,
		}{{50, -100, 0}, {-50, 100, 1}}) {
		hit, velocity, found := sim.world_cast(level, link, {check.x, check.y, 1}, {check.x, check.y, -1})
		testing.expect(test, found)
		testing.expectf(test, hit.surfaces == {check.surface, check.surface}, "at %v, %v: surfaces %v", check.x, check.y, hit.surfaces)
		testing.expect(test, abs(hit.fraction - 0.5) < 1e-5 && velocity == {})
	}
	_, _, under := sim.world_cast(level, link, {50, -100, -1}, {50, -100, 1})
	testing.expect(test, !under) // the ground's back
}
