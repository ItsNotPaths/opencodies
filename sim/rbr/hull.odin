package sim

import "core:math/linalg"

// The exe's room for a hull: points, faces and edges.
MOST_HULL_POINTS :: 30
MOST_HULL_TRIANGLES :: 56
MOST_HULL_EDGES :: 84

HULL_EDGE_ANGLE :: 0.17453293 // rad, faces meeting flatter than this share no edge

// A convex collision hull in its body's frame. Each face winds so (b - a) x (c - a) points out.
Hull :: struct {
	points:    [][3]f32,
	triangles: [][3]u8, // point indexes
	edges:     []Hull_Edge, // where two faces meet at 10 degrees or more; flatter seams are no edge
	zones:     Maybe(Hull_Zones),
}

Hull_Edge :: struct {
	points:    [2]u8,
	triangles: [2]u8, // the one running it from points[0] to points[1], then the one running it back
}

// Where the hull samples its two damage zone maps; uvs are 256ths of a map's side. The body map's zones are the ones
// the model's dents name (1 to 31); the part map's run past them to the mechanical parts.
Hull_Zones :: struct {
	body_map:     Zone_Map, // coll.tga, the coarse one: the zone a hit dents and whose reaches it sets off
	part_map:     Zone_Map, // coll2.tga, the fine one: the zone whose parts a hit sets off
	point_uvs:    [][2]u8, // per point
	triangle_uvs: [][3][2]u8, // per corner
	edge_uvs:     [][2][2]u8, // per end
}

// Zone numbers, a byte a cell, row by row down v.
Zone_Map :: struct {
	width: int,
	cells: []u8, // width * width
}

HIT_ZONE_REACH :: 10.0 // m out from the centre of gravity the zone ray starts
HIT_ZONE_OVERSHOOT :: 1.01 // of the ray: a face this little past the centre still counts

// The hull's two zones at a point, car frame: the face a ray from far out through the point to the centre of gravity
// goes in through, sampled on the part map for the part struck and the body map for the body around it. A ray that
// meets no face, or a hull with no maps, gives zone 0, the cells no part is painted in, as in the original. The
// original took the first face that met the ray, which on a convex hull is the nearest.
hull_zones_at :: proc(hull: Hull, point: [3]f32) -> (part_zone, body_zone: u8) {
	zones, has_zones := hull.zones.?
	if !has_zones do return
	length := linalg.length(point)
	if length <= 0.001 do return
	start := point * (HIT_ZONE_REACH / length)
	direction := -start
	nearest := f32(HIT_ZONE_OVERSHOOT)
	uv: [2]f32
	found := false
	for triangle, index in hull.triangles {
		a := hull.points[triangle[0]]
		edge_one, edge_two := hull.points[triangle[1]] - a, hull.points[triangle[2]] - a
		across := linalg.cross(direction, edge_two)
		determinant := linalg.dot(edge_one, across)
		if abs(determinant) < 1e-9 do continue
		offset := start - a
		u := linalg.dot(offset, across) / determinant
		if u < 0 || u > 1 do continue
		turned := linalg.cross(offset, edge_one)
		v := linalg.dot(direction, turned) / determinant
		if v < 0 || u + v > 1 do continue
		fraction := linalg.dot(edge_two, turned) / determinant
		if fraction <= 0 || fraction >= nearest do continue
		nearest, found = fraction, true
		corners := zones.triangle_uvs[index]
		weights := [3]f32{1 - u - v, u, v}
		uv = {}
		for corner in 0 ..< 3 do uv += weights[corner] * [2]f32{f32(corners[corner].x), f32(corners[corner].y)}
		uv /= 256
	}
	if !found do return
	return zone_cell(zones.part_map, uv), zone_cell(zones.body_map, uv)
}

@(private = "file")
zone_cell :: proc(zone_map: Zone_Map, uv: [2]f32) -> u8 {
	column := clamp(int(f32(zone_map.width) * uv.x), 0, zone_map.width - 1)
	row := clamp(int(f32(zone_map.width) * uv.y), 0, zone_map.width - 1)
	return zone_map.cells[row * zone_map.width + column]
}
