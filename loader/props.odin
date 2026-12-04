package loader

import "core:fmt"
import "core:math/linalg"
import "core:slice"
import "../dataset"
import sim "../sim"

// Props that never move (trees, posts, rocks) join the ground: each shape's convex hull at every placement, every
// face on one surface. The hull meets them as it meets the ground, the wheels too. Props that move are not loaded yet.
Fixed_Props :: struct {
	triangles:    [dynamic]sim.Ground_Triangle,
	materials:    [dynamic]sim.Material,
	surface_maps: [dynamic]sim.Surface_Map,
}

add_fixed_props :: proc(props: ^Fixed_Props, collision: dataset.Stage_Prop_Collision, bodies: dataset.Prop_Body_Table, table: dataset.Material_Table) -> string {
	map_of_surface := make(map[string]u16, context.temp_allocator)
	for shape in collision.shapes {
		motion, known := body_motion(bodies, shape.body)
		if !known do return fmt.tprintf("prop %s: no body %s", shape.name, shape.body)
		if _, fixed := motion.(dataset.Fixed_Prop); !fixed do continue
		solid, has_solid := shape.solid.?
		if !has_solid do continue
		surface_map, mapped := map_of_surface[solid.surface]
		if !mapped {
			material, named := material_by_name(table, solid.surface)
			if !named do return fmt.tprintf("prop %s: surface %s is not in the materials", shape.name, solid.surface)
			if len(props.materials) > int(max(u8)) do return "more surfaces than a map cell names"
			append(&props.materials, material)
			whole: sim.Surface_Map
			slice.fill(whole[:], u8(len(props.materials) - 1))
			append(&props.surface_maps, whole)
			surface_map = u16(len(props.surface_maps) - 1)
			map_of_surface[solid.surface] = surface_map
		}
		faces := convex_faces(solid.corners, context.temp_allocator)
		for placement in shape.placements {
			// a mirroring scale turns the faces inside out
			mirrored := placement.scale.x * placement.scale.y * placement.scale.z < 0
			for face in faces {
				triangle := sim.Ground_Triangle{maps = {surface_map, surface_map}}
				for corner, slot in face {
					at := mirrored ? 2 - slot : slot
					triangle.corners[at] = placement.position + linalg.quaternion_mul_vector3(placement.rotation, placement.scale * solid.corners[corner])
				}
				append(&props.triangles, triangle)
			}
		}
	}
	return ""
}

// Props that move: each shape a hull of one surface, each placement a prop resting where the stage put it, filed by
// its rest place. A prop's surface takes a material index past the ground's.
Moving_Props :: struct {
	shapes: [dynamic]sim.Prop_Shape,
	bodies: [dynamic]sim.Prop_Body,
	props:  [dynamic]sim.Level_Prop,
}

add_moving_props :: proc(props: ^Moving_Props, materials: ^[dynamic]sim.Material, collision: dataset.Stage_Prop_Collision, bodies: dataset.Prop_Body_Table, table: dataset.Material_Table, allocator := context.allocator) -> string {
	body_of_name := make(map[string]int, context.temp_allocator)
	material_of_surface := make(map[string]u8, context.temp_allocator)
	for shape in collision.shapes {
		motion, known := body_motion(bodies, shape.body)
		if !known do return fmt.tprintf("prop %s: no body %s", shape.name, shape.body)
		free := motion.(dataset.Free_Prop) or_continue
		solid := shape.solid.? or_continue
		body, has_body := body_of_name[shape.body]
		if !has_body {
			kind := sim.Prop_Body {
				body = {inverse_mass = free.inverse_mass, inverse_inertia = matrix[3, 3]f32{free.inverse_inertia.x, 0, 0, 0, free.inverse_inertia.y, 0, 0, 0, free.inverse_inertia.z}},
				wheels_pass = body_wheels_pass(bodies, shape.body),
			}
			if sleep, sleeps := free.sleep.?; sleeps do kind.sleep = sim.Prop_Sleep{sleep.delay, sleep.speed, sleep.angular_speed}
			if free.inverse_mass <= 0 do return fmt.tprintf("prop body %s: moves without a mass", shape.name)
			append(&props.bodies, kind)
			body = len(props.bodies) - 1
			body_of_name[shape.body] = body
		}
		material, has_material := material_of_surface[solid.surface]
		if !has_material {
			found, named := material_by_name(table, solid.surface)
			if !named do return fmt.tprintf("prop %s: surface %s is not in the materials", shape.name, solid.surface)
			if len(materials) > int(max(u8)) do return "more surfaces than a map cell names"
			append(materials, found)
			material = u8(len(materials) - 1)
			material_of_surface[solid.surface] = material
		}
		hull, hull_problem := prop_hull(solid.corners, allocator)
		if hull_problem != "" do return fmt.tprintf("prop %s: %s", shape.name, hull_problem)
		append(&props.shapes, sim.Prop_Shape{hull, material})
		for placement in shape.placements {
			if placement.scale.x * placement.scale.y * placement.scale.z <= 0 do return fmt.tprintf("prop %s: a moving prop mirrored or flat", shape.name)
			reach: f32
			for corner in solid.corners do reach = max(reach, linalg.length(placement.scale * corner))
			rest := sim.Body_Pose{placement.position, placement.rotation}
			append(&props.props, sim.Level_Prop{len(props.shapes) - 1, body, rest, placement.scale, placement.handle, reach})
		}
	}
	return ""
}

// Each placement of a soft part, in the stage's frame: a box turned and scaled with its placement, a sphere moved
// but not scaled, as in the original. Only props that never move have one.
add_soft_volumes :: proc(volumes: ^[dynamic]sim.Soft_Volume, collision: dataset.Stage_Prop_Collision, bodies: dataset.Prop_Body_Table) -> string {
	for shape in collision.shapes {
		soft := shape.soft.? or_continue
		motion, known := body_motion(bodies, shape.body)
		if !known do return fmt.tprintf("prop %s: no body %s", shape.name, shape.body)
		if _, fixed := motion.(dataset.Fixed_Prop); !fixed do return fmt.tprintf("prop %s: a soft part on a prop that moves", shape.name)
		for placement in shape.placements {
			turn := placement.rotation
			volume := sim.Soft_Volume{spectators = soft.asks_reset}
			switch part in soft.shape {
			case dataset.Soft_Box:
				box := sim.Soft_Box{centre = placement.position + linalg.quaternion_mul_vector3(turn, placement.scale * part.centre)}
				for &axis, index in box.axes {
					unit: [3]f32
					unit[index] = 1
					axis = linalg.quaternion_mul_vector3(turn, unit)
					box.half_sizes[index] = part.half_sizes[index] * abs(placement.scale[index])
				}
				volume.shape = box
			case dataset.Soft_Sphere:
				volume.shape = sim.Soft_Sphere{placement.position + linalg.quaternion_mul_vector3(turn, placement.scale * part.centre), part.radius}
			case:
				return fmt.tprintf("prop %s: a soft part of no shape", shape.name)
			}
			append(volumes, volume)
		}
	}
	return ""
}

PROP_EDGE_ANGLE :: 0.17453293 // rad, faces meeting flatter than this share no edge, as on the car's hull

// The corners' convex hull as the sim's hull: its faces, and its edges where faces meet at PROP_EDGE_ANGLE or more.
prop_hull :: proc(corners: [][3]f32, allocator := context.allocator) -> (hull: sim.Hull, problem: string) {
	if len(corners) > sim.MOST_HULL_POINTS do return {}, "more corners than a hull holds"
	faces := convex_faces(corners, context.temp_allocator)
	if len(faces) == 0 do return {}, "corners that hold no volume"
	if len(faces) > sim.MOST_HULL_TRIANGLES do return {}, "more faces than a hull holds"
	hull.points = make([][3]f32, len(corners), allocator)
	copy(hull.points, corners)
	hull.triangles = make([][3]u8, len(faces), allocator)
	for face, index in faces do hull.triangles[index] = {u8(face[0]), u8(face[1]), u8(face[2])}
	normal :: proc(points: [][3]f32, face: [3]u8) -> [3]f32 {
		a := points[face[0]]
		return linalg.normalize(linalg.cross(points[face[1]] - a, points[face[2]] - a))
	}
	edges := make([dynamic]sim.Hull_Edge, allocator)
	for face, index in hull.triangles {
		for side in 0 ..< 3 {
			from, to := face[side], face[(side + 1) % 3]
			for other, other_index in hull.triangles {
				if other_index <= index do continue
				for other_side in 0 ..< 3 {
					if other[other_side] != to || other[(other_side + 1) % 3] != from do continue
					if linalg.dot(normal(hull.points, face), normal(hull.points, other)) > linalg.cos(f32(PROP_EDGE_ANGLE)) do continue
					append(&edges, sim.Hull_Edge{{from, to}, {u8(index), u8(other_index)}})
				}
			}
		}
	}
	if len(edges) > sim.MOST_HULL_EDGES do return {}, "more edges than a hull holds"
	hull.edges = edges[:]
	return
}

@(private = "file")
body_wheels_pass :: proc(bodies: dataset.Prop_Body_Table, name: string) -> bool {
	for entry in bodies.bodies do if entry.name == name do return entry.body.wheels_pass
	return false
}

@(private = "file")
body_motion :: proc(bodies: dataset.Prop_Body_Table, name: string) -> (dataset.Prop_Motion, bool) {
	for entry in bodies.bodies do if entry.name == name do return entry.body.motion, true
	return nil, false
}

material_by_name :: proc(table: dataset.Material_Table, name: string) -> (sim.Material, bool) {
	for entry in table.materials do if entry.name == name do return entry.material, true
	return {}, false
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
