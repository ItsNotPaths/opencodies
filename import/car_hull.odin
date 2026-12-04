package main

import "core:math"
import "core:math/linalg"
import "../sim"

// The exe's room for a hull: points, faces and edges.
MOST_HULL_POINTS :: 30
MOST_HULL_TRIANGLES :: 56
MOST_HULL_EDGES :: 84
HULL_EDGE_ANGLE :: 0.17453293 // rad, faces meeting flatter than this share no edge
HULL_POINT_OUTSIDE :: 0.1 // m a point of a convex hull may stand in front of one of its faces

// The body's hull (c_e_body) in the car frame. The game moved its points by the node's own offset and transform
// only, swapped y and z, then took off the centre of gravity. The exe skipped a hull that was too big, open or not
// convex, so those are refused.
import_hull :: proc(nodes: []Car_Node, centre_of_gravity: [3]f32, allocator := context.allocator) -> (hull: sim.Hull, problem: string) {
	for node in nodes {
		data := node.hull.? or_continue
		if node.name == "c_e_body" do return build_hull(node, data, centre_of_gravity, allocator)
	}
	return {}, "no c_e_body hull"
}

@(private = "file")
Pairing :: struct {
	edge:    sim.Hull_Edge,
	paired:  bool,
	corners: [2]int, // of points[0] and points[1] in the first triangle
}

@(private = "file")
build_hull :: proc(node: Car_Node, data: Car_Hull, centre_of_gravity: [3]f32, allocator := context.allocator) -> (hull: sim.Hull, problem: string) {
	if len(data.points) > MOST_HULL_POINTS || len(data.triangles) > MOST_HULL_TRIANGLES do return {}, "c_e_body: more points or faces than the exe had room for"
	hull.points = make([][3]f32, len(data.points), allocator)
	for point, index in data.points {
		placed := through(through(point, node.object_offset), node.transform)
		hull.points[index] = [3]f32{placed.x, placed.z, placed.y} - centre_of_gravity
	}
	hull.triangles = make([][3]u8, len(data.triangles), allocator)
	for triangle, index in data.triangles do hull.triangles[index] = {u8(triangle[0]), u8(triangle[1]), u8(triangle[2])}

	normals := make([][3]f32, len(hull.triangles), context.temp_allocator)
	for triangle, index in hull.triangles {
		corner := hull.points[triangle[0]]
		normal := linalg.cross(hull.points[triangle[1]] - corner, hull.points[triangle[2]] - corner)
		if linalg.length(normal) < 1e-9 do return {}, "c_e_body: a face with no area"
		normals[index] = linalg.normalize(normal)
		for point in hull.points do if linalg.dot(normals[index], point - corner) > HULL_POINT_OUTSIDE do return {}, "c_e_body: not convex, or wound inside out"
	}

	// one entry per edge, in the order first met, triangle by triangle and side by side
	pairings := make([dynamic]Pairing, context.temp_allocator)
	for triangle, index in hull.triangles {
		sides: for side in 0 ..< 3 {
			first, second := triangle[side], triangle[(side + 1) % 3]
			for &pairing in pairings {
				if pairing.edge.points == {first, second} do return {}, "c_e_body: two faces run an edge the same way"
				if pairing.edge.points != {second, first} do continue
				if pairing.paired do return {}, "c_e_body: an edge of more than two faces"
				pairing.edge.triangles[1] = u8(index)
				pairing.paired = true
				continue sides
			}
			if len(pairings) == MOST_HULL_EDGES do return {}, "c_e_body: more edges than the exe had room for"
			append(&pairings, Pairing{edge = {{first, second}, {u8(index), 0}}, corners = {side, (side + 1) % 3}})
		}
	}
	for pairing in pairings do if !pairing.paired do return {}, "c_e_body: open"

	flattest := math.cos(f64(HULL_EDGE_ANGLE))
	kept := make([dynamic]Pairing, context.temp_allocator)
	for pairing in pairings {
		faces := pairing.edge.triangles
		if f64(linalg.dot(normals[faces[0]], normals[faces[1]])) <= flattest do append(&kept, pairing)
	}
	hull.edges = make([]sim.Hull_Edge, len(kept), allocator)
	for pairing, index in kept do hull.edges[index] = pairing.edge

	surface, has_surface := data.surface.?
	maps, has_maps := data.zone_maps.?
	if !has_surface || !has_maps do return hull, ""
	coarse, has_coarse := maps[0].cells.?
	fine, has_fine := maps[1].cells.?
	if !has_coarse || !has_fine do return hull, ""
	zones := sim.Hull_Zones {
		maps         = {{maps[0].width, clone_bytes(coarse, allocator)}, {maps[1].width, clone_bytes(fine, allocator)}},
		point_uvs    = make([][2]u8, len(hull.points), allocator),
		triangle_uvs = make([][3][2]u8, len(hull.triangles), allocator),
		edge_uvs     = make([][2][2]u8, len(hull.edges), allocator),
	}
	for corners, index in surface.corners {
		for uv_index, corner in corners {
			uv := uv_bytes(surface.uvs[uv_index])
			zones.triangle_uvs[index][corner] = uv
			zones.point_uvs[data.triangles[index][corner]] = uv // the last face to use a point gives its uv
		}
	}
	for pairing, index in kept do for end in 0 ..< 2 do zones.edge_uvs[index][end] = zones.triangle_uvs[pairing.edge.triangles[0]][pairing.corners[end]]
	hull.zones = zones
	return hull, ""
}

// A point through a transform in the row vector form.
@(private = "file")
through :: proc(point: [3]f32, rows: [4][4]f32) -> [3]f32 {
	return (point.x * rows[0] + point.y * rows[1] + point.z * rows[2] + rows[3]).xyz
}

// The game cut a uv to a byte as 255 times it, toward zero, keeping the low byte: uvs past the edges wrap round.
@(private = "file")
uv_bytes :: proc(uv: [2]f32) -> [2]u8 {
	return {u8(int(f64(uv.x) * 255)), u8(int(f64(uv.y) * 255))}
}

@(private = "file")
clone_bytes :: proc(bytes: []u8, allocator := context.allocator) -> []u8 {
	copy_of := make([]u8, len(bytes), allocator)
	copy(copy_of, bytes)
	return copy_of
}
