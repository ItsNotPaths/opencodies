#+feature dynamic-literals
package tests

import "core:slice"
import "core:testing"
import importer "../import"

@(test)
texture_renames_read_pairs_and_refuse_broken_files :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	good := []u8{2, 0, 0, 0, 'a', 0, 'b', 0, 'c', 0, 'd', 0}
	renames, error := importer.read_texture_renames(good, context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.None)
	testing.expect_value(test, renames["a"], "b")
	testing.expect_value(test, renames["c"], "d")

	cases := [?]struct {
		name:   string,
		data:   []u8,
		expect: importer.Read_Error,
	} {
		{"empty", {}, .Bad_Layout},
		{"value with no end", {1, 0, 0, 0, 'a', 0, 'b'}, .Bad_Layout},
		{"fewer pairs than counted", {3, 0, 0, 0, 'a', 0, 'b', 0}, .Bad_Layout},
		{"bytes after the pairs", {1, 0, 0, 0, 'a', 0, 'b', 0, 'x'}, .Bad_Layout},
		{"count past any", {0xff, 0xff, 0xff, 0xff}, .Too_Large},
	}
	for item in cases {
		_, case_error := importer.read_texture_renames(item.data, context.temp_allocator)
		testing.expectf(test, case_error == item.expect, "%s: %v", item.name, case_error)
	}
}

@(test)
stage_textures_resolve_as_the_game_looked_them_up :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	lists, error := importer.read_stage_texture_lists(STAGE_INI, "track-23_O", context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.None)
	if error != .None do return
	testing.expect_value(test, lists.stage, "track-23_o")
	testing.expect_value(test, lists.diffuse[1].stem, "br_superbowl_3.tga_0")
	testing.expect(test, lists.diffuse[0].ground && !lists.diffuse[1].ground)

	renames := map[string]string {
		"track-23_o_textures\\damp\\br_superbowl_3.tga_0.dds" = "track-23_e_textures\\damp\\br_superbowl_3.tga_0.dds",
		"track-23_o_textures\\dry\\normal\\specular.dds"     = "track-23_o_textures\\dry\\new\\specular.dds",
	}
	defer delete(renames)

	// a ground texture has a folder per wear; another only per wetness, here taken from the sibling stage
	ground := importer.diffuse_candidates(lists, renames, 0, .Dry, .Worn, context.temp_allocator)
	testing.expect(test, slice.equal(ground, []string{"track-23_o/dry/worn/road.dds"}))
	borrowed := importer.diffuse_candidates(lists, renames, 1, .Damp, .New, context.temp_allocator)
	testing.expect(test, slice.equal(borrowed, []string{"track-23_e/damp/br_superbowl_3.tga_0.dds"}))
	testing.expect_value(test, len(importer.diffuse_candidates(lists, renames, 2, .Dry, .New, context.temp_allocator)), 0)

	// specular: the wear folder first (renamed here), then the wetness folder
	specular := importer.specular_candidates(lists, renames, 0, .Dry, .Normal, context.temp_allocator)
	testing.expect(test, slice.equal(specular, []string{"track-23_o/dry/new/specular.dds", "track-23_o/dry/specular.dds"}))

	shadow, has_shadow := importer.shadow_path(lists, 0, context.temp_allocator)
	testing.expect(test, has_shadow && shadow == "track-23_o/shadow_0.dds")
	_, has_none := importer.shadow_path(lists, 1, context.temp_allocator)
	testing.expect(test, !has_none)
}

@(test)
stage_textures_drop_a_rename_out_of_the_archives :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	lists, _ := importer.read_stage_texture_lists(STAGE_INI, "track-23_O", context.temp_allocator)
	renames := map[string]string {
		"track-23_o_textures\\wet\\road.dds"         = "track-23_o_textures\\..\\..\\secret.dds",
		"track-23_o_textures\\wet\\new\\road.dds"    = "elsewhere\\road.dds",
	}
	defer delete(renames)
	testing.expect_value(test, len(importer.diffuse_candidates(lists, renames, 0, .Wet, .New, context.temp_allocator)), 0)
	escaped := importer.specular_candidates(lists, renames, 0, .Wet, .New, context.temp_allocator)
	testing.expect(test, slice.equal(escaped, []string{"track-23_o/wet/new/specular.dds", "track-23_o/wet/specular.dds"}))
	traversal := importer.Stage_Texture_Lists{stage = "track-23_o", diffuse = {{stem = "road", ground = false}}}
	testing.expect_value(test, len(importer.diffuse_candidates(traversal, renames, 0, .Wet, .Worn, context.temp_allocator)), 0)
}

@(test)
stage_texture_lists_refuse_missing_entries :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	_, no_info := importer.read_stage_texture_lists("[Other]\nA=1\n", "track-1_O", context.temp_allocator)
	testing.expect_value(test, no_info, importer.Read_Error.Missing)
	_, gap := importer.read_stage_texture_lists("[TextureInfo]\nNumTextures=2\nTexture0=a.dds\nTexture2=b.dds\n", "track-1_O", context.temp_allocator)
	testing.expect_value(test, gap, importer.Read_Error.Missing)
	_, bad_count := importer.read_stage_texture_lists("[TextureInfo]\nNumTextures=-1\n", "track-1_O", context.temp_allocator)
	testing.expect_value(test, bad_count, importer.Read_Error.Bad_Layout)
	_, huge_count := importer.read_stage_texture_lists("[TextureInfo]\nNumTextures=99999999999\n", "track-1_O", context.temp_allocator)
	testing.expect_value(test, huge_count, importer.Read_Error.Bad_Layout)
}

@(private = "file")
STAGE_INI :: `[TextureInfo]
NumTextures=2
Texture0=Road.tga
Texture1=MAPS\BRITISH\TEXTURES\STANDARD\BR_SUPERBOWL_3.tga_0.tga
NumShadowTextures=1
ShadowTexture0=shadow_0.dat
NumSpecularTextures=1
SpecularTexture0=Specular.tga
[Road.tga]
IsGroundTexture=true
[MAPS\BRITISH\TEXTURES\STANDARD\BR_SUPERBOWL_3.tga_0.tga]
IsGroundTexture=false
`
