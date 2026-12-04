// rbr-levelgen <out.glb>: a test ground as one standard glb level (docs/scene.md): strips of each kind of surface, a
// ramp to jump, a banked turn, washboard, a wall to hit, props of every body and a road around it all.
package levelgen

import "core:encoding/json"
import "core:fmt"
import "core:math"
import "core:math/linalg"
import "core:os"
import "../dataset"
import importer "../import"
import "../import/gltf"

// The road: a loop of two straights along y at x = -120 (driven -y) and x = 120 (driven +y), joined by half circles
// of radius 120 about (0, -150) and (0, 150); open just before its start, so its ends never meet.
STRAIGHT_X :: 120
STRAIGHT_END :: 150
TURN_RADIUS :: 120
ROAD_KEY_SPACING :: 25 // m between the route's keys
// The south turn's ring: banked by up to BANK_ANGLE at its middle, flat where it meets the straights.
RING_INNER :: 108
RING_OUTER :: 132
BANK_ANGLE :: 15 * math.RAD_PER_DEG
RING_LIFT :: 0.01 // m over the ground, against two faces at one height
TILE :: 25 // m, the ground's squares

Level_Writer :: struct {
	level:       gltf.Gltf,
	material_of: map[string]int,
	scene:       gltf.Scene,
	mesh_of:     map[string]int, // a prop's mesh, by its body
}

// Triangles in the sim's frame (metres, Z up).
Triangles :: [dynamic][3][3]f32

main :: proc() {
	if len(os.args) != 2 {
		fmt.eprintln("usage: rbr-levelgen <out.glb>")
		os.exit(2)
	}
	writer: Level_Writer
	add_ground(&writer)
	add_washboard(&writer)
	add_ramp(&writer)
	add_banked_turn(&writer)
	add_wall(&writer)
	add_props(&writer)
	add_route(&writer)
	append(&writer.level.scenes, writer.scene)
	bytes, error := gltf.encode_glb(&writer.level)
	if error != nil {
		fmt.eprintln("rbr-levelgen:", error)
		os.exit(1)
	}
	if !importer.write_file_whole(os.args[1], bytes) {
		fmt.eprintfln("rbr-levelgen: %s will not write", os.args[1])
		os.exit(1)
	}
	fmt.println(os.args[1])
}

// The flat field in squares: tarmac by the west straight, gravel by the east, grass past the north turn, dirt past the
// south one, snow on gravel in the middle.
add_ground :: proc(writer: ^Level_Writer) {
	surfaces := [?]string{"Tarmac_Fine_Clean", "Gravel_Medium_Shallow", "Grass_Medium", "Dirt_Hard", "SnowOnGravel_Medium"}
	tiles: [len(surfaces)]Triangles
	for row in -14 ..< 14 {
		for column in -12 ..< 12 {
			low := [2]f32{f32(column), f32(row)} * TILE
			centre := low + TILE / 2
			kind := centre.x < 0 ? 0 : 1
			if centre.y > STRAIGHT_END do kind = 2
			if centre.y < -STRAIGHT_END do kind = 3
			if abs(centre.x) < 50 && abs(centre.y) < 50 do kind = 4
			add_up(&tiles[kind], {low.x, low.y, 0}, {low.x + TILE, low.y, 0}, {low.x + TILE, low.y + TILE, 0}, {low.x, low.y + TILE, 0})
		}
	}
	for surface, kind in surfaces do add_node(writer, fmt.tprintf("ground %s", surface), surface_mesh(writer, surface, tiles[kind][:]), {}, 0, 1)
}

// 40 m of corrugations 1 m apart and up to 8 cm high across the east straight, a node of its own.
add_washboard :: proc(writer: ^Level_Writer) {
	rows := make(Triangles, context.temp_allocator)
	height :: proc(along: f32) -> f32 {return RING_LIFT + 0.04 * (1 - math.cos(2 * math.PI * along))}
	for step in 0 ..< 160 {
		from, to := f32(step) * 0.25 - 20, f32(step + 1) * 0.25 - 20
		add_up(&rows, {-8, from, height(from)}, {8, from, height(from)}, {8, to, height(to)}, {-8, to, height(to)})
	}
	add_node(writer, "washboard", surface_mesh(writer, "Gravel_Coarse_Shallow", rows[:]), {STRAIGHT_X, -90, 0}, 0, 1)
}

// A wedge 14 m long rising to 1.4 m, its end a sheer drop: a jump on the east straight.
add_ramp :: proc(writer: ^Level_Writer) {
	faces := make(Triangles, context.temp_allocator)
	low_left, low_right := [3]f32{-4, -7, 0}, [3]f32{4, -7, 0}
	top_left, top_right := [3]f32{-4, 7, 1.4}, [3]f32{4, 7, 1.4}
	foot_left, foot_right := [3]f32{-4, 7, 0}, [3]f32{4, 7, 0}
	add_up(&faces, low_left, low_right, top_right, top_left)
	add_facing(&faces, {foot_left, foot_right, top_right}, {0, 1, 0})
	add_facing(&faces, {foot_left, top_right, top_left}, {0, 1, 0})
	add_facing(&faces, {low_left, foot_left, top_left}, {-1, 0, 0})
	add_facing(&faces, {low_right, foot_right, top_right}, {1, 0, 0})
	add_node(writer, "ramp", surface_mesh(writer, "Tarmac_Medium_Clean", faces[:]), {STRAIGHT_X, 0, 0}, 0, 1)
}

// The south half circle as a ring banked up to its outside, the bank growing from none where the straights meet it
// to the most at its middle; a wall down from its outer edge.
add_banked_turn :: proc(writer: ^Level_Writer) {
	faces := make(Triangles, context.temp_allocator)
	steps :: 72
	rings :: 6
	for step in 0 ..< steps {
		for ring in 0 ..< rings {
			corners: [4][3]f32
			for corner, slot in ([4][2]int{{step, ring}, {step + 1, ring}, {step + 1, ring + 1}, {step, ring + 1}}) {
				corners[slot] = ring_point(corner[0], steps, RING_INNER + f32(corner[1]) * (RING_OUTER - RING_INNER) / rings)
			}
			add_up(&faces, corners[0], corners[1], corners[2], corners[3])
		}
		top_from, top_to := ring_point(step, steps, RING_OUTER), ring_point(step + 1, steps, RING_OUTER)
		out := linalg.normalize(top_from - {0, -STRAIGHT_END, top_from.z})
		add_facing(&faces, {{top_from.x, top_from.y, 0}, {top_to.x, top_to.y, 0}, top_to}, out)
		add_facing(&faces, {{top_from.x, top_from.y, 0}, top_to, top_from}, out)
	}
	add_node(writer, "banked turn", surface_mesh(writer, "Tarmac_Coarse_Clean", faces[:]), {}, 0, 1)
}

// A point of the south ring, step of steps round from the west straight, radius out from the turn's centre.
ring_point :: proc(step, steps: int, radius: f32) -> [3]f32 {
	angle := math.PI * (1 + f32(step) / f32(steps))
	return {radius * math.cos(angle), -STRAIGHT_END + radius * math.sin(angle), ring_height(angle, radius)}
}

ring_height :: proc(angle, radius: f32) -> f32 {
	return RING_LIFT + math.tan(f32(BANK_ANGLE)) * (radius - RING_INNER) * math.sin(angle - math.PI)
}

// A rock wall 20 m long and 2 m high in the infield, turned 30 degrees: something to drive into.
add_wall :: proc(writer: ^Level_Writer) {
	faces := make(Triangles, context.temp_allocator)
	add_box(&faces, {}, {10, 0.3, 1})
	add_node(writer, "wall", surface_mesh(writer, "Rock_Large", faces[:]), {-70, 0, 1}, math.PI / 6, 1)
}

// Every body once or more: a cone slalom on the west straight, banners and signs by the start, concrete pigs along the
// east straight, logs by the ramp's landing, a fence round the north turn, poles and trees in the infield.
add_props :: proc(writer: ^Level_Writer) {
	for cone in 0 ..< 9 {
		side: f32 = cone % 2 == 0 ? 2.5 : -2.5
		add_prop(writer, "TRAFFIC_CONE", {-STRAIGHT_X + side, 80 - 15 * f32(cone), 0.25}, 0)
	}
	for banner in 0 ..< 4 do add_prop(writer, "BANNER_FENCE", {-STRAIGHT_X + 8, 110 + 3 * f32(banner), 0.5}, math.PI / 2)
	for sign in 0 ..< 3 do add_prop(writer, "STREET_SIGN", {-STRAIGHT_X - 8, 100 + 10 * f32(sign), 1.1}, 0)
	for pig in 0 ..< 6 do add_prop(writer, "PIG", {STRAIGHT_X + 7, 20 + 8 * f32(pig), 0.4}, math.PI / 2)
	for log in 0 ..< 3 do add_prop(writer, "LOG", {STRAIGHT_X + 12, 30 + 1.5 * f32(log), 0.2}, 0)
	// the fence: poles every 3 m round the outside of the north turn's middle, a bar between each two
	angle_step := 3.0 / (TURN_RADIUS + 15)
	pole_count := int(math.PI / 2 / angle_step)
	for pole in 0 ..= pole_count {
		angle := f32(math.PI / 4) + f32(pole) * f32(angle_step)
		at := fence_point(angle)
		add_prop(writer, "WOODEN_FENCE_POLE", {at.x, at.y, 0.6}, 0)
		if pole == pole_count do continue
		next := fence_point(angle + f32(angle_step))
		middle := (at + next) / 2
		add_prop(writer, "WOODEN_FENCE_BAR", {middle.x, middle.y, 0.9}, math.atan2(next.y - at.y, next.x - at.x))
	}
	for pole in 0 ..< 4 do add_prop(writer, "LOG_POLE", {-20 + 10 * f32(pole), 80, 1.5}, 0)
	for tree in 0 ..< 12 do add_prop(writer, "GENERIC", {-30 + 12 * f32(tree % 6), -30 + 60 * f32(tree / 6), 2.5}, 0)
}

fence_point :: proc(angle: f32) -> [2]f32 {
	return {(TURN_RADIUS + 15) * math.cos(angle), STRAIGHT_END + (TURN_RADIUS + 15) * math.sin(angle)}
}

// A node of the body at its centre, turned about up; its mesh made once per body.
add_prop :: proc(writer: ^Level_Writer, body: string, centre: [3]f32, turn: f32) {
	mesh, made := writer.mesh_of[body]
	if !made {
		faces := make(Triangles, context.temp_allocator)
		surface := "Rock_Small"
		switch body {
		case "TRAFFIC_CONE":
			add_frustum(&faces, 0.18, 0.04, 0.5)
		case "PIG":
			add_box(&faces, {}, {1, 0.3, 0.4})
		case "BANNER_FENCE":
			add_box(&faces, {}, {1.25, 0.04, 0.5})
			surface = "Metal_Pole"
		case "STREET_SIGN":
			add_box(&faces, {}, {0.3, 0.04, 1.1})
			surface = "Metal_Pole"
		case "LOG":
			add_log(&faces, 0.2, 4)
			surface = "Trunk_Small"
		case "WOODEN_FENCE_POLE":
			add_box(&faces, {}, {0.075, 0.075, 0.6})
			surface = "Trunk_Small"
		case "WOODEN_FENCE_BAR":
			add_box(&faces, {}, {1.5, 0.04, 0.06})
			surface = "Trunk_Small"
		case "LOG_POLE":
			add_box(&faces, {}, {0.15, 0.15, 1.5})
			surface = "Trunk_Medium"
		case "GENERIC":
			add_box(&faces, {}, {0.25, 0.25, 2.5})
			surface = "Tree_Medium"
		}
		mesh = surface_mesh(writer, surface, faces[:])
		writer.mesh_of[body] = mesh
	}
	node := add_node(writer, body, mesh, centre, turn, 1)
	rbr := make(json.Object)
	rbr["prop"] = json.String(body)
	extras := make(json.Object)
	extras["rbr"] = rbr
	writer.level.nodes[node].extras = extras
}

// The road's keys about ROAD_KEY_SPACING apart, each tangent through its neighbours, as a CUBICSPLINE translation
// animation keyed by metres along it; the start 20 m in, the finish 20 m short, splits at its thirds.
add_route :: proc(writer: ^Level_Writer) {
	points := make([dynamic][3]f32, context.temp_allocator)
	straight_keys := 2 * STRAIGHT_END / ROAD_KEY_SPACING
	turn_length: f32 = math.PI * TURN_RADIUS
	turn_keys := int(turn_length / ROAD_KEY_SPACING)
	for key in 0 ..< straight_keys do append(&points, [3]f32{-STRAIGHT_X, STRAIGHT_END - f32(key) * ROAD_KEY_SPACING, 0})
	for key in 0 ..< turn_keys {
		angle := math.PI * (1 + f32(key) / f32(turn_keys))
		append(&points, [3]f32{TURN_RADIUS * math.cos(angle), -STRAIGHT_END + TURN_RADIUS * math.sin(angle), ring_height(angle, TURN_RADIUS)})
	}
	for key in 0 ..< straight_keys do append(&points, [3]f32{STRAIGHT_X, -STRAIGHT_END + f32(key) * ROAD_KEY_SPACING, 0})
	for key in 0 ..< turn_keys - 1 {
		angle := math.PI * f32(key) / f32(turn_keys)
		append(&points, [3]f32{TURN_RADIUS * math.cos(angle), STRAIGHT_END + TURN_RADIUS * math.sin(angle), 0})
	}
	key_count := len(points)
	directions := make([][3]f32, key_count, context.temp_allocator)
	for &direction, key in directions {
		before, after := max(key - 1, 0), min(key + 1, key_count - 1)
		direction = (points[after] - points[before]) / f32(after - before)
	}
	times := make([]f32, key_count, context.temp_allocator)
	for key in 1 ..< key_count do times[key] = times[key - 1] + hermite_length(points[key - 1], directions[key - 1], points[key], directions[key])
	values := make([][3]f32, 3 * key_count, context.temp_allocator)
	for key in 0 ..< key_count {
		if key > 0 do values[3 * key] = dataset.sim_to_gltf(directions[key]) / (times[key] - times[key - 1])
		values[3 * key + 1] = dataset.sim_to_gltf(points[key])
		if key + 1 < key_count do values[3 * key + 2] = dataset.sim_to_gltf(directions[key]) / (times[key + 1] - times[key])
	}
	length := times[key_count - 1]
	node := add_node(writer, "road", nil, {}, 0, 1)
	lines := make(json.Object)
	lines["start"], lines["finish"] = json.Float(20), json.Float(f64(length) - 20)
	splits := make(json.Array, 2)
	splits[0], splits[1] = json.Float(f64(length) / 3), json.Float(f64(length) * 2 / 3)
	lines["splits"] = splits
	rbr := make(json.Object)
	rbr["route"] = lines
	extras := make(json.Object)
	extras["rbr"] = rbr
	writer.level.nodes[node].extras = extras
	gltf.add_translation_animation(&writer.level, "road", node, times, values, "CUBICSPLINE")
}

// A Hermite segment's length, summed over short chords.
hermite_length :: proc(from, from_direction, to, to_direction: [3]f32) -> f32 {
	length: f32
	last := from
	for step in 1 ..= 64 {
		along := f32(step) / 64
		squared, cubed := along * along, along * along * along
		point := (2 * cubed - 3 * squared + 1) * from + (cubed - 2 * squared + along) * from_direction + (-2 * cubed + 3 * squared) * to + (cubed - squared) * to_direction
		length += linalg.distance(point, last)
		last = point
	}
	return length
}

// A node in the scene at the sim's position, turned about up, scaled along the sim's axes.
add_node :: proc(writer: ^Level_Writer, name: string, mesh: Maybe(int), position: [3]f32, turn: f32, scale: [3]f32) -> int {
	// the sim's up is glTF's y; a turn about one is the same turn about the other
	node := gltf.Node {
		name        = name,
		mesh        = mesh,
		translation = dataset.sim_to_gltf(position),
		rotation    = [4]f32{0, math.sin(turn / 2), 0, math.cos(turn / 2)},
		scale       = [3]f32{scale.x, scale.z, scale.y},
	}
	append(&writer.level.nodes, node)
	append(&writer.scene.nodes, len(writer.level.nodes) - 1)
	return len(writer.level.nodes) - 1
}

// One mesh of one primitive on the surface, its triangles in glTF's frame.
surface_mesh :: proc(writer: ^Level_Writer, surface: string, triangles: [][3][3]f32) -> int {
	positions := make([][3]f32, 3 * len(triangles), context.temp_allocator)
	for triangle, index in triangles do for corner, slot in triangle do positions[3 * index + slot] = dataset.sim_to_gltf(corner)
	attributes := make(map[string]int)
	attributes["POSITION"] = gltf.add_positions(&writer.level, positions)
	mesh: gltf.Mesh
	append(&mesh.primitives, gltf.Primitive{attributes = attributes, material = surface_material(writer, surface)})
	append(&writer.level.meshes, mesh)
	return len(writer.level.meshes) - 1
}

// A material named for the surface's base name, coloured so a viewer tells the surfaces apart.
surface_material :: proc(writer: ^Level_Writer, surface: string) -> int {
	if material, made := writer.material_of[surface]; made do return material
	material := gltf.Material{name = surface}
	hash: u32 = 2166136261
	for letter in transmute([]u8)surface do hash = (hash ~ u32(letter)) * 16777619
	material.pbrMetallicRoughness.baseColorFactor = [4]f32{0.3 + 0.5 * f32(hash & 255) / 255, 0.3 + 0.5 * f32(hash >> 8 & 255) / 255, 0.3 + 0.5 * f32(hash >> 16 & 255) / 255, 1}
	append(&writer.level.materials, material)
	writer.material_of[surface] = len(writer.level.materials) - 1
	return writer.material_of[surface]
}

// A quad as two triangles facing up.
add_up :: proc(faces: ^Triangles, a, b, c, d: [3]f32) {
	add_facing(faces, {a, b, c}, {0, 0, 1})
	add_facing(faces, {a, c, d}, {0, 0, 1})
}

// The triangle wound so it faces the way out.
add_facing :: proc(faces: ^Triangles, corners: [3][3]f32, out: [3]f32) {
	normal := linalg.cross(corners[1] - corners[0], corners[2] - corners[0])
	append(faces, linalg.dot(normal, out) >= 0 ? corners : [3][3]f32{corners[0], corners[2], corners[1]})
}

// A box about its centre, every face out.
add_box :: proc(faces: ^Triangles, centre, half: [3]f32) {
	corner :: proc(centre, half: [3]f32, bits: int) -> [3]f32 {
		return centre + half * [3]f32{bits & 1 != 0 ? 1 : -1, bits & 2 != 0 ? 1 : -1, bits & 4 != 0 ? 1 : -1}
	}
	for axis in 0 ..< 3 {
		for side in 0 ..< 2 {
			out: [3]f32
			out[axis] = side == 0 ? -1 : 1
			// the four corners with this axis's bit at this side, in turn round the face
			others := [2]int{(axis + 1) % 3, (axis + 2) % 3}
			base := side << uint(axis)
			round := [4]int{base, base | 1 << uint(others[0]), base | 1 << uint(others[0]) | 1 << uint(others[1]), base | 1 << uint(others[1])}
			add_facing(faces, {corner(centre, half, round[0]), corner(centre, half, round[1]), corner(centre, half, round[2])}, out)
			add_facing(faces, {corner(centre, half, round[0]), corner(centre, half, round[2]), corner(centre, half, round[3])}, out)
		}
	}
}

// A square frustum about its centre: a cone's shape.
add_frustum :: proc(faces: ^Triangles, bottom_half, top_half, height: f32) {
	bottom, top: [4][3]f32
	for slot in 0 ..< 4 {
		x: f32 = slot == 1 || slot == 2 ? 1 : -1
		y: f32 = slot >= 2 ? 1 : -1
		bottom[slot] = {x * bottom_half, y * bottom_half, -height / 2}
		top[slot] = {x * top_half, y * top_half, height / 2}
	}
	add_facing(faces, {bottom[0], bottom[1], bottom[2]}, {0, 0, -1})
	add_facing(faces, {bottom[0], bottom[2], bottom[3]}, {0, 0, -1})
	add_up(faces, top[0], top[1], top[2], top[3])
	for slot in 0 ..< 4 {
		next := (slot + 1) % 4
		out := linalg.normalize((bottom[slot] + bottom[next]) * [3]f32{1, 1, 0})
		add_facing(faces, {bottom[slot], bottom[next], top[next]}, out)
		add_facing(faces, {bottom[slot], top[next], top[slot]}, out)
	}
}

// An eight sided log lying along x about its centre.
add_log :: proc(faces: ^Triangles, radius, length: f32) {
	ring :: proc(radius, x: f32, side: int) -> [3]f32 {
		angle := f32(side) * math.PI / 4
		return {x, radius * math.cos(angle), radius * math.sin(angle)}
	}
	for side in 0 ..< 8 {
		near_from, near_to := ring(radius, -length / 2, side), ring(radius, -length / 2, side + 1)
		far_from, far_to := ring(radius, length / 2, side), ring(radius, length / 2, side + 1)
		out := (near_from + near_to) * [3]f32{0, 1, 1}
		add_facing(faces, {near_from, near_to, far_to}, out)
		add_facing(faces, {near_from, far_to, far_from}, out)
		add_facing(faces, {{-length / 2, 0, 0}, near_from, near_to}, {-1, 0, 0})
		add_facing(faces, {{length / 2, 0, 0}, far_from, far_to}, {1, 0, 0})
	}
}
