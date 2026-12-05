package tests

import "core:fmt"
import "core:math/linalg"
import "core:os"
import "core:slice"
import "core:strings"
import "core:testing"
import "../dataset"
import importer "../import"
import "../import/gltf"
import loader "../loader"
import sim "../sim"

@(test)
loader_reads_back_the_exported_ground :: proc(test: ^testing.T) {
	context.allocator = context.temp_allocator
	defer free_all(context.temp_allocator)
	data := sample_ground_glb()
	ground, problem := loader.read_ground(data, 2)
	testing.expect_value(test, problem, "")
	testing.expect_value(test, len(ground), 2)
	if len(ground) != 2 do return
	original := sample_stage_triangles()
	for &triangle, index in ground {
		// the export turns each triangle over for glTF's front face; the same corners come back
		for corner in original[index].corners do testing.expect(test, slice.contains(triangle.corners[:], corner))
		testing.expect_value(test, triangle.maps, [2]u16{u16(original[index].maps[0]), u16(original[index].maps[1])})
	}
	at, _ := slice.linear_search(ground[0].corners[:], original[0].corners[1])
	if at >= 0 {
		testing.expect_value(test, ground[0].blends[at], f32(31) / 31)
		testing.expect_value(test, ground[0].uvs[at], [2][2]f32{{f32(2) / 15, f32(3) / 15}, {f32(4) / 15, f32(5) / 15}})
	}
}

@(test)
loader_refuses_broken_ground :: proc(test: ^testing.T) {
	context.allocator = context.temp_allocator
	defer free_all(context.temp_allocator)
	good := sample_ground_glb()
	_, short := loader.read_ground(good[:40], 2)
	testing.expect(test, short != "")
	_, past_maps := loader.read_ground(good, 1) // map index 1 with one map
	testing.expect(test, past_maps != "")

	cases := [?]struct {
		name:  string,
		patch: proc(scene: ^gltf.Gltf),
	} {
		{"positions as bytes", proc(scene: ^gltf.Gltf) {scene.accessors[0].componentType = gltf.UNSIGNED_BYTE}},
		{"an accessor past its view", proc(scene: ^gltf.Gltf) {scene.accessors[1].count += 1}},
		{"a view past the binary", proc(scene: ^gltf.Gltf) {scene.bufferViews[2].byteLength += 64}},
		{"part of a triangle", proc(scene: ^gltf.Gltf) {
				scene.accessors[0].count -= 1
				scene.accessors[1].count -= 1
				scene.accessors[2].count -= 1
			}},
		{"no uvs", proc(scene: ^gltf.Gltf) {delete_key(&scene.meshes[0].primitives[0].attributes, "_SURFACE_UV")}},
	}
	for item in cases {
		scene := importer.ground_gltf(sample_stage_triangles())
		item.patch(scene)
		data, _ := gltf.encode_glb(scene)
		_, problem := loader.read_ground(data, 2)
		testing.expectf(test, problem != "", "%s was read", item.name)
	}
}

@(test)
level_loads_the_asked_surfaces_and_route :: proc(test: ^testing.T) {
	context.allocator = context.temp_allocator
	defer free_all(context.temp_allocator)
	folder := fmt.tprintf("/dev/shm/rbr-level-test-%d", os.get_pid())
	defer os.remove_all(folder)
	testing.expect(test, os.make_directory_all(folder) == nil)

	table := dataset.Material_Table{{{"Gravel", {kind = .Gravel, response = sim.Bounce{}}}, {"Snow", {kind = .Snow, response = sim.Bounce{}}}}}
	write_form(test, folder, "materials.forms", table)
	maps := [2]dataset.Surface_Map{{16, 16, make([]u8, 256)}, {16, 16, make([]u8, 256)}}
	slice.fill(maps[1].surfaces, 1)
	dry := dataset.Stage_Surface_Set{"x standard dry new", .Dry, .New, {maps[0], maps[0]}}
	wet := dataset.Stage_Surface_Set{"x standard wet worn", .Wet, .Worn, {maps[1], maps[1]}}
	write_form(test, folder, "surfaces.forms", dataset.Stage_Surfaces{{"Gravel", "Snow"}, {dry, wet}})
	splits := make([]f32, 20)
	for &split, index in splits do split = f32(10 * index)
	spline := []sim.Route_Point{{position = {0, 0, 0}}, {position = {0, 10, 0}, distance = 10}}
	write_form(test, folder, "route.forms", dataset.Stage_Route{spline = spline, finish = 900, splits = splits})
	glb := sample_ground_glb()
	testing.expect(test, os.write_entire_file_from_bytes(fmt.tprintf("%s/collision.glb", folder), glb) == nil)
	materials := fmt.tprintf("%s/materials.forms", folder)
	bodies := fmt.tprintf("%s/prop_bodies.forms", folder)
	write_form(test, folder, "prop_bodies.forms", dataset.Prop_Body_Table{{{"GENERIC", {motion = dataset.Fixed_Prop{}}}, {"TRAFFIC_CONE", {motion = dataset.Free_Prop{inverse_mass = 0.3}}}}})
	// a 1 m post standing at (20, 0), twice as tall as its shape, and a cone that moves: only the post joins the ground
	cube := [][3]f32{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}, {0, 0, 1}, {1, 0, 1}, {0, 1, 1}, {1, 1, 1}}
	// a second post mirrored across x: from 39 to 40
	post := dataset.Prop_Shape{name = "POST", body = "GENERIC", solid = dataset.Solid_Part{"Gravel", cube}, placements = {{position = {20, 0, 0}, scale = {1, 1, 2}, rotation = 1}, {position = {40, 0, 0}, scale = {-1, 1, 2}, rotation = 1}}}
	cone := dataset.Prop_Shape{name = "CONE", body = "TRAFFIC_CONE", solid = dataset.Solid_Part{"Gravel", cube}, placements = {{position = {30, 0, 0}, scale = 1, rotation = 1}}}
	write_form(test, folder, "prop_collision.forms", dataset.Stage_Prop_Collision{{post, cone}})

	level, error := loader.load_level(folder, materials, bodies, .Wet, .Worn)
	testing.expect_value(test, error.problem, "")
	testing.expect_value(test, len(level.materials), 4) // the post's Gravel and the cone's get their own
	testing.expect_value(test, len(level.props), 1)
	if len(level.props) == 1 do testing.expect_value(test, level.props[0].rest.position, [3]f32{30, 0, 0})
	top, on_post := sim.ground_hit(level, {20.5, 0.5, 5}, {0, 0, -1}, 10)
	testing.expect(test, on_post && abs(top.distance - 3) < 1e-4)
	_, on_cone := sim.ground_hit(level, {30.5, 0.5, 5}, {0, 0, -1}, 4.5)
	testing.expect(test, !on_cone)
	side, into_post := sim.ground_cast(level, {19, 0.5, 1}, {21, 0.5, 1})
	testing.expect(test, into_post && abs(side.fraction - 0.5) < 1e-4)
	testing.expect_value(test, side.normal, [3]f32{-1, 0, 0})
	mirrored_side, into_mirrored := sim.ground_cast(level, {38, 0.5, 1}, {40.5, 0.5, 1})
	testing.expect(test, into_mirrored && abs(mirrored_side.fraction - 0.4) < 1e-4)
	if len(level.materials) == 2 do testing.expect_value(test, level.materials[1].kind, sim.Surface_Kind.Snow)
	testing.expect_value(test, level.lines.start, 0) // none in the file: the clock's 0 m
	testing.expect_value(test, level.lines.finish, 900)
	testing.expect_value(test, level.lines.split_count, sim.MAX_SPLITS)
	hit, found := sim.ground_hit(level, {-1, 1, 5}, {0, 0, -1}, 10)
	testing.expect(test, found)
	testing.expect_value(test, hit.surfaces, [2]u8{1, 1}) // the wet worn maps name Snow

	_, no_set := loader.load_level(folder, materials, bodies, .Damp, .New)
	testing.expect(test, strings.contains(no_set.problem, "no Damp New"))
	write_form(test, folder, "materials.forms", dataset.Material_Table{table.materials[:1]})
	_, no_material := loader.load_level(folder, materials, bodies, .Wet, .Worn)
	testing.expect(test, strings.contains(no_material.problem, "Snow is not in"))
}

// Two triangles in the stage's frame: one flat at the origin, one beside it on map 1.
@(private = "file")
sample_stage_triangles :: proc() -> []importer.Stage_Triangle {
	triangles := make([]importer.Stage_Triangle, 2)
	triangles[0] = {corners = {{0, 0, 0}, {-4, 0, 0}, {0, 4, 0}}, maps = {0, 1}}
	triangles[0].weights[1] = {31, 7}
	triangles[0].uvs[1] = {2, 3, 4, 5}
	triangles[1] = {corners = {{10, 0, 1}, {12, 0, 1}, {10, 2, 2}}, maps = {1, 1}}
	return triangles
}

@(private = "file")
sample_ground_glb :: proc() -> []u8 {
	data, _ := gltf.encode_glb(importer.ground_gltf(sample_stage_triangles()))
	return data
}

@(private = "file")
write_form :: proc(test: ^testing.T, folder, name: string, value: any) {
	builder := strings.builder_make()
	importer.write_forms(&builder, value)
	testing.expect(test, os.write_entire_file_from_bytes(fmt.tprintf("%s/%s", folder, name), builder.buf[:]) == nil)
}

@(test)
convex_faces_wrap_the_points :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	// a cube with a point inside and one in the middle of a side: neither is a corner
	points := [][3]f32{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}, {0, 0, 1}, {1, 0, 1}, {0, 1, 1}, {1, 1, 1}, {0.5, 0.5, 0.5}, {0.5, 0.5, 1}}
	faces := loader.convex_faces(points, context.temp_allocator)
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
	testing.expect_value(test, len(loader.convex_faces(flat, context.temp_allocator)), 0)
	testing.expect_value(test, len(loader.convex_faces(points[:3], context.temp_allocator)), 0)
	same := [][3]f32{{1, 1, 1}, {1, 1, 1}, {1, 1, 1}, {1, 1, 1}}
	testing.expect_value(test, len(loader.convex_faces(same, context.temp_allocator)), 0)
}
