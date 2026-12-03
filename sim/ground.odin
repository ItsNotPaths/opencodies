package sim

import "core:math"
import "core:math/linalg"

SURFACE_MAP_SIDE :: 16
GROUND_CELL_SIZE :: 8 // m, a grid cell's side seen from above

// (hole ground :tags (physics level) :sev unchecked :needs (surface)) the wheel's ground search: the nearest triangle, both surfaces from its maps at the hit and the blend between them, as the original's query gave the wheel; the grid is our own, the original's tree a faster way to the same triangles. Not yet checked against the original.

// A triangle of the stage's ground, corners in metres. Where a wheel touches it, each of its two surface maps
// names a surface, and its corners' blends mix the two.
Ground_Triangle :: struct {
	corners: [3][3]f32,
	maps:    [2]u16, // into Level.surface_maps: A, B
	uvs:     [3][2][2]f32, // per corner, on map A, then on map B: u, v from 0 to 1
	blends:  [3]f32, // per corner, from A's surface (0) to B's (1)
}

// Cells over a triangle's uv square, row by row down v, each an index into Level.materials.
Surface_Map :: [SURFACE_MAP_SIDE * SURFACE_MAP_SIDE]u8

// The ground's triangles by the cells of a grid seen from above, so a search tests only those near it.
Ground_Grid :: struct {
	origin:        [2]f32, // the low corner of cell 0
	columns, rows: int,
	starts:        []u32, // per cell, where its triangles begin; one more at the end
	triangles:     []u32, // into Level.ground
}

Ground_Hit :: struct {
	distance: f32, // m along the search
	normal:   [3]f32, // unit, facing the search's start
	surfaces: [2]u8, // into Level.materials: A's and B's at the hit
	blend:    f32, // from A to B
}

// Each triangle goes in every cell its box seen from above overlaps.
build_ground_grid :: proc(triangles: []Ground_Triangle, allocator := context.allocator) -> (grid: Ground_Grid) {
	if len(triangles) == 0 {
		grid.starts = make([]u32, 1, allocator)
		return
	}
	low, high := triangles[0].corners[0].xy, triangles[0].corners[0].xy
	for triangle in triangles do for corner in triangle.corners do low, high = linalg.min(low, corner.xy), linalg.max(high, corner.xy)
	grid.origin = low
	grid.columns = int((high.x - low.x) / GROUND_CELL_SIZE) + 1
	grid.rows = int((high.y - low.y) / GROUND_CELL_SIZE) + 1
	grid.starts = make([]u32, grid.columns * grid.rows + 1, allocator)
	for triangle in triangles {
		first, last, _ := grid_cells(grid, triangle_box(triangle))
		for row in first.y ..= last.y do for column in first.x ..= last.x do grid.starts[row * grid.columns + column + 1] += 1
	}
	for cell in 1 ..< len(grid.starts) do grid.starts[cell] += grid.starts[cell - 1]
	grid.triangles = make([]u32, grid.starts[len(grid.starts) - 1], allocator)
	filled := make([]u32, grid.columns * grid.rows, context.temp_allocator)
	for triangle, index in triangles {
		first, last, _ := grid_cells(grid, triangle_box(triangle))
		for row in first.y ..= last.y {
			for column in first.x ..= last.x {
				cell := row * grid.columns + column
				grid.triangles[grid.starts[cell] + filled[cell]] = u32(index)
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
			for index in grid.triangles[grid.starts[cell]:grid.starts[cell + 1]] {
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
@(private = "file")
grid_cells :: proc(grid: Ground_Grid, box: [2][2]f32) -> (first, last: [2]int, overlaps: bool) {
	if grid.columns == 0 do return
	low := (box[0] - grid.origin) / GROUND_CELL_SIZE
	high := (box[1] - grid.origin) / GROUND_CELL_SIZE
	if high.x < 0 || high.y < 0 || low.x >= f32(grid.columns) || low.y >= f32(grid.rows) do return
	first = {max(int(math.floor(low.x)), 0), max(int(math.floor(low.y)), 0)}
	last = {min(int(high.x), grid.columns - 1), min(int(high.y), grid.rows - 1)}
	return first, last, true
}
