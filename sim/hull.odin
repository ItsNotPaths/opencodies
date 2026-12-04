package sim

// The exe's room for a hull: points, faces and edges.
MOST_HULL_POINTS :: 30
MOST_HULL_TRIANGLES :: 56
MOST_HULL_EDGES :: 84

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

// Where the hull samples its two damage zone maps; uvs are 256ths of a map's side.
Hull_Zones :: struct {
	maps:         [2]Zone_Map, // coarse, then fine
	point_uvs:    [][2]u8, // per point
	triangle_uvs: [][3][2]u8, // per corner
	edge_uvs:     [][2][2]u8, // per end
}

// Zone numbers, a byte a cell, row by row down v.
Zone_Map :: struct {
	width: int,
	cells: []u8, // width * width
}
