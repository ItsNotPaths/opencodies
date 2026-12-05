package sim

import "core:math/linalg"
import "core:slice"

// The corners' convex hull as the sim's hull: its faces, and its edges where faces meet at HULL_EDGE_ANGLE or more.
convex_hull :: proc(corners: [][3]f32, allocator := context.allocator) -> (hull: Hull, problem: string) {
	if len(corners) > MOST_HULL_POINTS do return {}, "more corners than a hull holds"
	faces := convex_faces(corners, context.temp_allocator)
	if len(faces) == 0 do return {}, "corners that hold no volume"
	if len(faces) > MOST_HULL_TRIANGLES do return {}, "more faces than a hull holds"
	hull.points = make([][3]f32, len(corners), allocator)
	copy(hull.points, corners)
	hull.triangles = make([][3]u8, len(faces), allocator)
	for face, index in faces do hull.triangles[index] = {u8(face[0]), u8(face[1]), u8(face[2])}
	normal :: proc(points: [][3]f32, face: [3]u8) -> [3]f32 {
		a := points[face[0]]
		return linalg.normalize(linalg.cross(points[face[1]] - a, points[face[2]] - a))
	}
	edges := make([dynamic]Hull_Edge, allocator)
	for face, index in hull.triangles {
		for side in 0 ..< 3 {
			from, to := face[side], face[(side + 1) % 3]
			for other, other_index in hull.triangles {
				if other_index <= index do continue
				for other_side in 0 ..< 3 {
					if other[other_side] != to || other[(other_side + 1) % 3] != from do continue
					if linalg.dot(normal(hull.points, face), normal(hull.points, other)) > linalg.cos(f32(HULL_EDGE_ANGLE)) do continue
					append(&edges, Hull_Edge{{from, to}, {u8(index), u8(other_index)}})
				}
			}
		}
	}
	if len(edges) > MOST_HULL_EDGES do return {}, "more edges than a hull holds"
	hull.edges = edges[:]
	return
}

// The outer faces of the points' convex hull, each a triple of indexes wound so (b - a) x (c - a) points out; a
// flat side is fanned from one corner. None when the points span no volume.
convex_faces :: proc(points: [][3]f32, allocator := context.allocator) -> [][3]int {
	faces := make([dynamic][3]int, allocator)
	if len(points) < 4 do return faces[:]
	low, high := points[0], points[0]
	for point in points do low, high = linalg.min(low, point), linalg.max(high, point)
	tolerance := 1e-4 * linalg.length(high - low)
	sides := make([dynamic][4]f32, context.temp_allocator) // normal, offset
	on_side := make([dynamic]int, context.temp_allocator)
	for first in 0 ..< len(points) {
		for second in first + 1 ..< len(points) {
			for third in second + 1 ..< len(points) {
				normal := linalg.cross(points[second] - points[first], points[third] - points[first])
				length := linalg.length(normal)
				if length <= tolerance * tolerance do continue
				normal /= length
				offset := linalg.dot(normal, points[first])
				above, below := false, false
				for point in points {
					height := linalg.dot(normal, point) - offset
					above ||= height > tolerance
					below ||= height < -tolerance
				}
				if above == below do continue // points on both sides, or none off the plane
				if above do normal, offset = -normal, -offset
				seen := false
				for side in sides do seen ||= linalg.dot(side.xyz, normal) > 1 - 1e-5 && abs(side.w - offset) <= tolerance
				if seen do continue
				append(&sides, [4]f32{normal.x, normal.y, normal.z, offset})
				clear(&on_side)
				for point, index in points do if abs(linalg.dot(normal, point) - offset) <= tolerance do append(&on_side, index)
				fan_side(&faces, points, on_side[:], normal)
			}
		}
	}
	return faces[:]
}

// The side's outline round its normal anticlockwise (a monotone chain in the side's plane), then fanned; points
// inside the outline or along its edges are left out.
@(private = "file")
fan_side :: proc(faces: ^[dynamic][3]int, points: [][3]f32, corners: []int, normal: [3]f32) {
	across := linalg.normalize(points[corners[1]] - points[corners[0]])
	up := linalg.cross(normal, across)
	Flat :: struct {
		at:    [2]f32,
		index: int,
	}
	flat := make([]Flat, len(corners), context.temp_allocator)
	for corner, slot in corners do flat[slot] = {{linalg.dot(points[corner], across), linalg.dot(points[corner], up)}, corner}
	slice.sort_by(flat, proc(left, right: Flat) -> bool {
		return left.at.x < right.at.x || (left.at.x == right.at.x && left.at.y < right.at.y)
	})
	turns_left :: proc(a, b, c: [2]f32) -> bool {
		return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x) > 0
	}
	outline := make([dynamic]Flat, context.temp_allocator)
	for pass in 0 ..< 2 {
		start := len(outline)
		for slot in 0 ..< len(flat) {
			point := flat[pass == 0 ? slot : len(flat) - 1 - slot]
			for len(outline) - start >= 2 && !turns_left(outline[len(outline) - 2].at, outline[len(outline) - 1].at, point.at) do pop(&outline)
			append(&outline, point)
		}
		pop(&outline) // the last of each half is the first of the other
	}
	for slot in 1 ..< len(outline) - 1 do append(faces, [3]int{outline[0].index, outline[slot].index, outline[slot + 1].index})
}
