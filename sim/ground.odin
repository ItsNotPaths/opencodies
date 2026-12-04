package sim

import "core:math"
import "core:math/linalg"

SURFACE_MAP_SIDE :: 16
GROUND_CELL_SIZE :: 8 // m, a grid cell's side seen from above

// (hole ground :tags (physics level) :sev unchecked :needs (surface)) the wheel's ground search: the nearest triangle, both surfaces from its maps at the hit and the blend between them, as the original's query gave the wheel; the grid is our own, the original's tree a faster way to the same triangles. Not yet checked against the original.

// A triangle of the stage's ground, corners in metres, wound so (b - a) x (c - a) points out of the ground. Where a wheel touches it, each of its two surface maps
// names a surface, and its corners' blends mix the two.
Ground_Triangle :: struct {
	corners: [3][3]f32,
	maps:    [2]u16, // into Level.surface_maps: A, B
	uvs:     [3][2][2]f32, // per corner, on map A, then on map B: u, v from 0 to 1
	blends:  [3]f32, // per corner, from A's surface (0) to B's (1)
}

// Cells over a triangle's uv square, row by row down v, each an index into Level.materials.
Surface_Map :: [SURFACE_MAP_SIDE * SURFACE_MAP_SIDE]u8

// Things by the cells of a grid seen from above, so a search tests only those near it: the ground's triangles,
// the props.
Box_Grid :: struct {
	origin:        [2]f32, // the low corner of cell 0
	columns, rows: int,
	starts:        []u32, // per cell, where its entries begin; one more at the end
	entries:       []u32, // into what the grid files
}

Ground_Hit :: struct {
	distance: f32, // m along the search
	normal:   [3]f32, // unit, facing the search's start
	surfaces: [2]u8, // into Level.materials: A's and B's at the hit
	blend:    f32, // from A to B
}

// Each triangle goes in every cell its box seen from above overlaps.
build_ground_grid :: proc(triangles: []Ground_Triangle, allocator := context.allocator) -> Box_Grid {
	boxes := make([][2][2]f32, len(triangles), context.temp_allocator)
	for triangle, index in triangles do boxes[index] = triangle_box(triangle)
	return build_box_grid(boxes, allocator)
}

// Each box seen from above goes in every cell it overlaps; an entry is the box's index.
build_box_grid :: proc(boxes: [][2][2]f32, allocator := context.allocator) -> (grid: Box_Grid) {
	if len(boxes) == 0 {
		grid.starts = make([]u32, 1, allocator)
		return
	}
	low, high := boxes[0][0], boxes[0][1]
	for box in boxes do low, high = linalg.min(low, box[0]), linalg.max(high, box[1])
	grid.origin = low
	grid.columns = int((high.x - low.x) / GROUND_CELL_SIZE) + 1
	grid.rows = int((high.y - low.y) / GROUND_CELL_SIZE) + 1
	grid.starts = make([]u32, grid.columns * grid.rows + 1, allocator)
	for box in boxes {
		first, last, _ := grid_cells(grid, box)
		for row in first.y ..= last.y do for column in first.x ..= last.x do grid.starts[row * grid.columns + column + 1] += 1
	}
	for cell in 1 ..< len(grid.starts) do grid.starts[cell] += grid.starts[cell - 1]
	grid.entries = make([]u32, grid.starts[len(grid.starts) - 1], allocator)
	filled := make([]u32, grid.columns * grid.rows, context.temp_allocator)
	for box, index in boxes {
		first, last, _ := grid_cells(grid, box)
		for row in first.y ..= last.y {
			for column in first.x ..= last.x {
				cell := row * grid.columns + column
				grid.entries[grid.starts[cell] + filled[cell]] = u32(index)
				filled[cell] += 1
			}
		}
	}
	return
}

// The nearest triangle a line from start along direction meets within length; both faces count.
ground_hit :: proc(level: Level, start, direction: [3]f32, length: f32) -> (nearest: Ground_Hit, found: bool) {
	grid := level.ground_grid
	finish := start + direction * length
	first, last, overlaps := grid_cells(grid, {linalg.min(start.xy, finish.xy), linalg.max(start.xy, finish.xy)})
	if !overlaps do return
	nearest.distance = length
	for row in first.y ..= last.y {
		for column in first.x ..= last.x {
			cell := row * grid.columns + column
			for index in grid.entries[grid.starts[cell]:grid.starts[cell + 1]] {
				triangle := level.ground[index]
				a, b, c := triangle.corners[0], triangle.corners[1], triangle.corners[2]
				edge_one, edge_two := b - a, c - a
				across := linalg.cross(direction, edge_two)
				determinant := linalg.dot(edge_one, across)
				if abs(determinant) < 1e-9 do continue
				offset := start - a
				u := linalg.dot(offset, across) / determinant
				if u < 0 || u > 1 do continue
				turned := linalg.cross(offset, edge_one)
				v := linalg.dot(direction, turned) / determinant
				if v < 0 || u + v > 1 do continue
				distance := linalg.dot(edge_two, turned) / determinant
				if distance < 0 || distance >= nearest.distance do continue
				normal := linalg.normalize(linalg.cross(edge_one, edge_two))
				if linalg.dot(normal, direction) > 0 do normal = -normal
				weights := [3]f32{1 - u - v, u, v}
				nearest = {
					distance = distance,
					normal   = normal,
					surfaces = {surface_at(level, triangle, 0, weights), surface_at(level, triangle, 1, weights)},
					blend    = linalg.dot(weights, triangle.blends),
				}
				found = true
			}
		}
	}
	return
}

// Where a segment or a point meets the ground's front side.
Ground_Cast :: struct {
	fraction: f32, // along the segment; 0 for a point
	point:    [3]f32, // on the face
	normal:   [3]f32, // unit, out of the ground
	surfaces: [2]u8, // into Level.materials: A's and B's
	blend:    f32, // from A to B
}

// The nearest face a segment from start to end goes in through, front side only. The original took the first face it
// tested, not the nearest.
ground_cast :: proc(level: Level, start, end: [3]f32) -> (nearest: Ground_Cast, found: bool) {
	grid := level.ground_grid
	first, last, overlaps := grid_cells(grid, {linalg.min(start.xy, end.xy), linalg.max(start.xy, end.xy)})
	if !overlaps do return
	direction := end - start
	nearest.fraction = 1
	for row in first.y ..= last.y {
		for column in first.x ..= last.x {
			cell := row * grid.columns + column
			for index in grid.entries[grid.starts[cell]:grid.starts[cell + 1]] {
				triangle := level.ground[index]
				fraction, weights := cast_through(triangle.corners, start, direction) or_continue
				if fraction > nearest.fraction || (found && fraction == nearest.fraction) do continue
				nearest = {fraction, start + direction * fraction, face_normal(triangle.corners), {surface_at(level, triangle, 0, weights), surface_at(level, triangle, 1, weights)}, linalg.dot(weights, triangle.blends)}
				found = true
			}
		}
	}
	return
}

// Where a segment from start along direction goes in through a triangle's front: how far along, and the corners'
// weights at the point.
cast_through :: proc(corners: [3][3]f32, start, direction: [3]f32) -> (fraction: f32, weights: [3]f32, hit: bool) {
	a := corners[0]
	edge_one, edge_two := corners[1] - a, corners[2] - a
	across := linalg.cross(direction, edge_two)
	determinant := linalg.dot(edge_one, across)
	if determinant < 1e-6 do return // parallel, or running out through the back
	offset := start - a
	u := linalg.dot(offset, across)
	if u < 0 || u > determinant do return
	turned := linalg.cross(offset, edge_one)
	v := linalg.dot(direction, turned)
	if v < 0 || u + v > determinant do return
	fraction = linalg.dot(edge_two, turned) / determinant
	if fraction < 0 do return
	return fraction, {1 - (u + v) / determinant, u / determinant, v / determinant}, true
}

face_normal :: proc(corners: [3][3]f32) -> [3]f32 {
	return linalg.normalize(linalg.cross(corners[1] - corners[0], corners[2] - corners[0]))
}

POINT_LEAST_DEPTH :: 1e-5 // m under a face before a point counts as under it
POINT_MOST_DEPTH :: 0.5 // m; deeper, the face is taken for another layer of ground

// The face a point sits shallowest under, with the point moved up onto it.
point_under_ground :: proc(level: Level, point: [3]f32) -> (nearest: Ground_Cast, found: bool) {
	grid := level.ground_grid
	first, last, overlaps := grid_cells(grid, {point.xy, point.xy})
	if !overlaps do return
	shallowest := f32(POINT_MOST_DEPTH)
	for row in first.y ..= last.y {
		for column in first.x ..= last.x {
			cell := row * grid.columns + column
			for index in grid.entries[grid.starts[cell]:grid.starts[cell + 1]] {
				triangle := level.ground[index]
				a, b, c := triangle.corners[0], triangle.corners[1], triangle.corners[2]
				normal := linalg.cross(b - a, c - a)
				length := linalg.length(normal)
				if length == 0 do continue
				normal /= length
				depth := -linalg.dot(normal, point - a)
				if depth < POINT_LEAST_DEPTH || depth > shallowest do continue
				on_face := point + depth * normal
				weights := [3]f32{linalg.dot(linalg.cross(c - b, on_face - b), normal), linalg.dot(linalg.cross(a - c, on_face - c), normal), linalg.dot(linalg.cross(b - a, on_face - a), normal)} / length
				if weights.x < 0 || weights.y < 0 || weights.z < 0 do continue
				shallowest = depth
				nearest = {0, on_face, normal, {surface_at(level, triangle, 0, weights), surface_at(level, triangle, 1, weights)}, linalg.dot(weights, triangle.blends)}
				found = true
			}
		}
	}
	return
}

// The material a contact meets: B's surface from half way along the blend.
ground_material :: proc(level: Level, hit: Ground_Cast) -> Material {
	return level.materials[hit.surfaces[hit.blend >= 0.5 ? 1 : 0]]
}

// A triangle's surfaces and blend at a point on it; a point a hair off it is held to its edges.
ground_surfaces_at :: proc(level: Level, triangle: Ground_Triangle, point: [3]f32) -> (surfaces: [2]u8, blend: f32) {
	weights := triangle_weights(triangle.corners, point)
	return {surface_at(level, triangle, 0, weights), surface_at(level, triangle, 1, weights)}, linalg.dot(weights, triangle.blends)
}

// Each corner's share of a point in the triangle's plane, held in the triangle.
@(private = "file")
triangle_weights :: proc(corners: [3][3]f32, point: [3]f32) -> [3]f32 {
	edge_one, edge_two, offset := corners[1] - corners[0], corners[2] - corners[0], point - corners[0]
	one_one, one_two, two_two := linalg.dot(edge_one, edge_one), linalg.dot(edge_one, edge_two), linalg.dot(edge_two, edge_two)
	offset_one, offset_two := linalg.dot(offset, edge_one), linalg.dot(offset, edge_two)
	determinant := one_one * two_two - one_two * one_two
	first := (two_two * offset_one - one_two * offset_two) / determinant
	second := (one_one * offset_two - one_two * offset_one) / determinant
	weights := linalg.clamp([3]f32{1 - first - second, first, second}, 0, 1)
	return weights / (weights.x + weights.y + weights.z)
}

// The cell of the map under the corners' uvs blended by the weights, clamped to the map.
@(private = "file")
surface_at :: proc(level: Level, triangle: Ground_Triangle, map_index: int, weights: [3]f32) -> u8 {
	uv: [2]f32
	for corner in 0 ..< 3 do uv += weights[corner] * triangle.uvs[corner][map_index]
	column := clamp(int(SURFACE_MAP_SIDE * uv.x), 0, SURFACE_MAP_SIDE - 1)
	row := clamp(int(SURFACE_MAP_SIDE * uv.y), 0, SURFACE_MAP_SIDE - 1)
	return level.surface_maps[triangle.maps[map_index]][row * SURFACE_MAP_SIDE + column]
}

@(private = "file")
triangle_box :: proc(triangle: Ground_Triangle) -> [2][2]f32 {
	low := linalg.min(triangle.corners[0].xy, linalg.min(triangle.corners[1].xy, triangle.corners[2].xy))
	high := linalg.max(triangle.corners[0].xy, linalg.max(triangle.corners[1].xy, triangle.corners[2].xy))
	return {low, high}
}

// The cells a box seen from above overlaps, clamped to the grid; false when it misses the grid.
grid_cells :: proc(grid: Box_Grid, box: [2][2]f32) -> (first, last: [2]int, overlaps: bool) {
	if grid.columns == 0 do return
	low := (box[0] - grid.origin) / GROUND_CELL_SIZE
	high := (box[1] - grid.origin) / GROUND_CELL_SIZE
	if high.x < 0 || high.y < 0 || low.x >= f32(grid.columns) || low.y >= f32(grid.rows) do return
	first = {max(int(math.floor(low.x)), 0), max(int(math.floor(low.y)), 0)}
	last = {min(int(high.x), grid.columns - 1), min(int(high.y), grid.rows - 1)}
	return first, last, true
}
