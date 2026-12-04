package tests

import "core:slice"
import "core:strings"
import "core:testing"
import importer "../import"
import sim "../sim"

// A 2 m cube as the .sgc holds it: corner i at x, y, z = bits 0, 1, 2 of i in the car frame, stored with y and z
// swapped; each face wound out; every corner on uv 0 but those of the last face, on uv 1. Maps 1 and 2 wide.
cube_hull :: proc() -> (node: importer.Car_Node) {
	points := make([][3]f32, 8, context.temp_allocator)
	for &point, index in points {
		car := [3]f32{index & 1 != 0 ? 1 : -1, index & 2 != 0 ? 1 : -1, index & 4 != 0 ? 1 : -1}
		point = {car.x, car.z, car.y}
	}
	triangles := make([dynamic][3]u32, context.temp_allocator)
	for axis in 0 ..< 3 {
		for side in ([2]u32{0, 1}) {
			across, along := (axis + 1) % 3, (axis + 2) % 3
			corner :: proc(axis, across, along: int, side, one, two: u32) -> u32 {return side << u32(axis) | one << u32(across) | two << u32(along)}
			quad := [4]u32{corner(axis, across, along, side, 0, 0), corner(axis, across, along, side, 1, 0), corner(axis, across, along, side, 1, 1), corner(axis, across, along, side, 0, 1)}
			if side == 0 do quad = {quad[0], quad[3], quad[2], quad[1]}
			append(&triangles, [3]u32{quad[0], quad[1], quad[2]}, [3]u32{quad[0], quad[2], quad[3]})
		}
	}
	corners := make([][3]u32, len(triangles), context.temp_allocator)
	corners[len(corners) - 1] = {1, 1, 1}
	node.name = "c_e_body"
	node.object_offset = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}
	node.transform = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0.5, 2, 0, 1}} // render y is the car's z
	node.hull = importer.Car_Hull {
		points    = points,
		triangles = triangles[:],
		surface   = importer.Hull_Surface{uvs = slice.clone([][2]f32{{0.5, 0.5}, {1.26, -0.0149}}, context.temp_allocator), corners = corners},
		zone_maps = [2]importer.Zone_Map{{"coll.tga", 1, slice.clone([]u8{9}, context.temp_allocator)}, {"coll2.tga", 2, slice.clone([]u8{1, 2, 3, 4}, context.temp_allocator)}},
	}
	return
}

@(test)
hull_imports_as_the_exe_built_it :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	node := cube_hull()
	hull, problem := importer.import_hull({node}, {0, 0, 1}, context.temp_allocator)
	if !testing.expect_value(test, problem, "") do return
	// moved by the node in render space, y and z swapped, less the centre of gravity
	testing.expect_value(test, hull.points[7], [3]f32{1.5, 1, 2})
	testing.expect_value(test, hull.points[0], [3]f32{-0.5, -1, 0})
	// 18 edges; the six diagonals across flat faces are no edge
	testing.expect_value(test, len(hull.edges), 12)
	for edge in hull.edges {
		first, second := hull.triangles[edge.triangles[0]], hull.triangles[edge.triangles[1]]
		testing.expectf(test, runs(first, edge.points[0], edge.points[1]) && runs(second, edge.points[1], edge.points[0]), "edge %v", edge)
	}
	zones, has_zones := hull.zones.?
	if !testing.expect(test, has_zones) do return
	last := hull.triangles[len(hull.triangles) - 1]
	// 1.26 and -0.0149 times 255, toward zero, low byte: past the map's edges they wrap
	testing.expect_value(test, zones.point_uvs[last[0]], [2]u8{65, 253})
	for point in 0 ..< 8 {
		if point == int(last[0]) || point == int(last[1]) || point == int(last[2]) do continue
		testing.expect_value(test, zones.point_uvs[point], [2]u8{127, 127})
	}
	testing.expect_value(test, zones.part_map.width, 2)
}

// The exe skipped such hulls: they would not collide.
@(test)
hull_refuses_what_the_exe_skipped :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	cases := []struct {
		name:     string,
		change:   proc(hull: ^importer.Car_Hull),
		expected: string,
	} {
		{"inside out", proc(hull: ^importer.Car_Hull) {for &triangle in hull.triangles do triangle = {triangle[0], triangle[2], triangle[1]}}, "not convex"},
		{"a face missing", proc(hull: ^importer.Car_Hull) {hull.triangles = hull.triangles[:len(hull.triangles) - 1]}, "open"},
		{"two faces alike", proc(hull: ^importer.Car_Hull) {hull.triangles[1] = hull.triangles[0]}, "same way"},
		{"no area", proc(hull: ^importer.Car_Hull) {hull.triangles[0] = {0, 0, 1}}, "no area"},
		{"31 points", proc(hull: ^importer.Car_Hull) {hull.points = make([][3]f32, 31, context.temp_allocator)}, "room"},
	}
	for item in cases {
		node := cube_hull()
		hull := node.hull.?
		item.change(&hull)
		node.hull = hull
		_, problem := importer.import_hull({node}, {}, context.temp_allocator)
		testing.expectf(test, strings.contains(problem, item.expected), "%s gave %q", item.name, problem)
	}
}

@(private = "file")
runs :: proc(triangle: [3]u8, from, to: u8) -> bool {
	for side in 0 ..< 3 do if triangle[side] == from && triangle[(side + 1) % 3] == to do return true
	return false
}

hulls_equal :: proc(left, right: sim.Hull) -> bool {
	if !slice.equal(left.points, right.points) || !slice.equal(left.triangles, right.triangles) || !slice.equal(left.edges, right.edges) do return false
	left_zones, left_has := left.zones.?
	right_zones, right_has := right.zones.?
	if left_has != right_has do return false
	if !left_has do return true
	zone_maps_equal :: proc(left, right: sim.Zone_Map) -> bool {return left.width == right.width && slice.equal(left.cells, right.cells)}
	if !zone_maps_equal(left_zones.body_map, right_zones.body_map) || !zone_maps_equal(left_zones.part_map, right_zones.part_map) do return false
	return slice.equal(left_zones.point_uvs, right_zones.point_uvs) && slice.equal(left_zones.triangle_uvs, right_zones.triangle_uvs) && slice.equal(left_zones.edge_uvs, right_zones.edge_uvs)
}

// The cube centred on the car's centre: every face on uv 127/256 of each map, but the last face (on top, where y > x),
// on (65, 253)/256.
@(test)
hit_takes_the_zones_of_the_face_it_struck :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	hull, problem := importer.import_hull({cube_hull()}, {0.5, 0, 2}, context.temp_allocator)
	if !testing.expect_value(test, problem, "") do return
	part, body := sim.hull_zones_at(hull, {1, 0.3, 0.2})
	testing.expect_value(test, part, 1)
	testing.expect_value(test, body, 9)
	part, body = sim.hull_zones_at(hull, {-0.5, 0.5, 1})
	testing.expect_value(test, part, 3) // the part map's second row, first column
	testing.expect_value(test, body, 9)
	part, body = sim.hull_zones_at(hull, {0, 0, 0})
	// no face met: zone 0, as the cells no part is painted in
	testing.expect_value(test, part, 0)
	testing.expect_value(test, body, 0)
}
