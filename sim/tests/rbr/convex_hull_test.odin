package tests

import "core:math/linalg"
import "core:testing"
import sim "../../rbr"

// A metre cube centred on its origin.
CUBE_CORNERS := [?][3]f32{{-0.5, -0.5, -0.5}, {0.5, -0.5, -0.5}, {-0.5, 0.5, -0.5}, {0.5, 0.5, -0.5}, {-0.5, -0.5, 0.5}, {0.5, -0.5, 0.5}, {-0.5, 0.5, 0.5}, {0.5, 0.5, 0.5}}

// A 2 m cube as a car's hull, moved by offset from the centre of gravity.
cube_hull :: proc(test: ^testing.T, offset: [3]f32) -> sim.Hull {
	corners: [8][3]f32
	for &corner, index in corners do corner = 2 * CUBE_CORNERS[index] + offset
	hull, problem := sim.convex_hull(corners[:], context.temp_allocator)
	testing.expect_value(test, problem, "")
	return hull
}

@(test)
convex_faces_wrap_the_points :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	// a cube with a point inside and one in the middle of a side: neither is a corner
	points := [][3]f32{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}, {0, 0, 1}, {1, 0, 1}, {0, 1, 1}, {1, 1, 1}, {0.5, 0.5, 0.5}, {0.5, 0.5, 1}}
	faces := sim.convex_faces(points, context.temp_allocator)
	testing.expect_value(test, len(faces), 12)
	area: f32
	for face in faces {
		a, b, c := points[face[0]], points[face[1]], points[face[2]]
		normal := linalg.cross(b - a, c - a)
		area += linalg.length(normal) / 2
		testing.expect(test, linalg.dot(normal, a - {0.5, 0.5, 0.5}) > 0) // wound out
		for corner in face do testing.expect(test, corner < 8)
	}
	testing.expect(test, abs(area - 6) < 1e-4)

	flat := [][3]f32{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}}
	testing.expect_value(test, len(sim.convex_faces(flat, context.temp_allocator)), 0)
	testing.expect_value(test, len(sim.convex_faces(points[:3], context.temp_allocator)), 0)
	same := [][3]f32{{1, 1, 1}, {1, 1, 1}, {1, 1, 1}, {1, 1, 1}}
	testing.expect_value(test, len(sim.convex_faces(same, context.temp_allocator)), 0)
}
