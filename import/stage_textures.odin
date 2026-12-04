package main

import "core:encoding/ini"
import "core:fmt"
import "core:strconv"
import "core:strings"
import "../dataset"

TEXTURE_MOST_RENAMES :: 1 << 16

// A stage's texture lists from its .ini, by the numbers its meshes use.
Stage_Texture_Lists :: struct {
	stage:    string, // the archive stem, lowercased: track-10_o
	diffuse:  []Diffuse_Texture, // TextureN
	specular: []string, // SpecularTextureN, stems
	shadow:   []string, // ShadowTextureN, file names as written
}

Diffuse_Texture :: struct {
	stem:    string, // the name without folders or its last extension, lowercased
	ground:  bool, // ground textures come in one folder per wear, the others only per wetness
	opacity: bool, // flagged OneBitOpacity or OpacityMap: its alpha cuts the surface
}

// Maps/TextureFilenameMap.dat: a count, then pairs of NUL ended paths. A request that is a key loads the value
// instead: a set the stage lacks, or another stage's archive.
read_texture_renames :: proc(data: []u8, allocator := context.allocator) -> (renames: map[string]string, error: Read_Error) {
	if !inside(data, 0, 4) do return nil, .Bad_Layout
	count := int(word32(data, 0))
	if count > TEXTURE_MOST_RENAMES do return nil, .Too_Large
	renames = make(map[string]string, count, allocator)
	at := 4
	for _ in 0 ..< count {
		key := take_text(data, &at) or_return
		value := take_text(data, &at) or_return
		renames[strings.clone(key, allocator)] = strings.clone(value, allocator)
	}
	if at != len(data) do return nil, .Bad_Layout
	return renames, .None
}

read_stage_texture_lists :: proc(text: string, stage: string, allocator := context.allocator) -> (lists: Stage_Texture_Lists, error: Read_Error) {
	sections, allocation_error := ini.load_map_from_string(text, context.temp_allocator)
	if allocation_error != nil do return {}, .Too_Large
	info, has_info := sections["TextureInfo"]
	if !has_info do return {}, .Missing
	lists.stage = strings.to_lower(stage, allocator)

	names := numbered_list(info, "NumTextures", "Texture") or_return
	lists.diffuse = make([]Diffuse_Texture, len(names), allocator)
	for name, number in names {
		section := sections[name]
		lists.diffuse[number] = {texture_stem(name, allocator), section["IsGroundTexture"] == "true", section["OneBitOpacity"] == "true" || section["OpacityMap"] == "true"}
	}
	specular := numbered_list(info, "NumSpecularTextures", "SpecularTexture") or_return
	lists.specular = make([]string, len(specular), allocator)
	for name, number in specular do lists.specular[number] = texture_stem(name, allocator)
	shadow := numbered_list(info, "NumShadowTextures", "ShadowTexture") or_return
	lists.shadow = make([]string, len(shadow), allocator)
	for name, number in shadow do lists.shadow[number] = strings.to_lower(name, allocator)
	return lists, .None
}

// Paths under textures/ the game would have loaded for a texture number, best first. A number past the list
// gives none.
diffuse_candidates :: proc(lists: Stage_Texture_Lists, renames: map[string]string, number: int, wetness: dataset.Wetness, wear: dataset.Wear, allocator := context.allocator) -> []string {
	if number < 0 || number >= len(lists.diffuse) do return nil
	texture := lists.diffuse[number]
	request := texture.ground ? set_request(lists.stage, wetness, wear, texture.stem) : wetness_request(lists.stage, wetness, texture.stem)
	return export_paths({request}, renames, allocator)
}

specular_candidates :: proc(lists: Stage_Texture_Lists, renames: map[string]string, number: int, wetness: dataset.Wetness, wear: dataset.Wear, allocator := context.allocator) -> []string {
	if number < 0 || number >= len(lists.specular) do return nil
	stem := lists.specular[number]
	return export_paths({set_request(lists.stage, wetness, wear, stem), wetness_request(lists.stage, wetness, stem)}, renames, allocator)
}

// A shadow map is read as written from the stage's own archive, and exported as DDS.
shadow_path :: proc(lists: Stage_Texture_Lists, number: int, allocator := context.allocator) -> (string, bool) {
	if number < 0 || number >= len(lists.shadow) do return "", false
	name := lists.shadow[number]
	if !strings.has_suffix(name, ".dat") do return "", false
	return fmt.aprintf("%s/%s.dds", lists.stage, strings.trim_suffix(name, ".dat"), allocator = allocator), true
}

@(private = "file")
numbered_list :: proc(info: map[string]string, count_key, prefix: string) -> ([]string, Read_Error) {
	count_text, has_count := info[count_key]
	if !has_count do return nil, .None
	count, parsed := strconv.parse_int(count_text, 10)
	if !parsed || count < 0 do return nil, .Bad_Layout
	if count > len(info) do return nil, .Bad_Layout
	names := make([]string, count, context.temp_allocator)
	for &name, number in names {
		value, found := info[fmt.tprintf("%s%d", prefix, number)]
		if !found do return nil, .Missing
		name = value
	}
	return names, .None
}

// "MAPS\BRITISH\BR_SUPERBOWL_3.tga_0.tga" -> "br_superbowl_3.tga_0"
@(private = "file")
texture_stem :: proc(name: string, allocator := context.allocator) -> string {
	base := name[strings.last_index_any(name, "\\/") + 1:]
	if dot := strings.last_index_byte(base, '.'); dot >= 0 do base = base[:dot]
	return strings.to_lower(base, allocator)
}

@(private = "file")
WETNESS_FOLDERS := [dataset.Wetness]string {
	.Dry  = "dry",
	.Damp = "damp",
	.Wet  = "wet",
}

@(private = "file")
WEAR_FOLDERS := [dataset.Wear]string {
	.New    = "new",
	.Normal = "normal",
	.Worn   = "worn",
}

@(private = "file")
set_request :: proc(stage: string, wetness: dataset.Wetness, wear: dataset.Wear, stem: string) -> string {
	return fmt.tprintf("%s_textures\\%s\\%s\\%s.dds", stage, WETNESS_FOLDERS[wetness], WEAR_FOLDERS[wear], stem)
}

@(private = "file")
wetness_request :: proc(stage: string, wetness: dataset.Wetness, stem: string) -> string {
	return fmt.tprintf("%s_textures\\%s\\%s.dds", stage, WETNESS_FOLDERS[wetness], stem)
}

// Each request through the renames, then from the archive's own path (track-23_e_textures\dry\x.dds) to the
// exported one (track-23_e/dry/x.dds). A value outside any stage archive is dropped.
@(private = "file")
export_paths :: proc(requests: []string, renames: map[string]string, allocator := context.allocator) -> []string {
	paths := make([dynamic]string, 0, len(requests), allocator)
	for request in requests {
		path := renames[request] or_else request
		slash := strings.index_byte(path, '\\')
		if slash < 0 || !strings.has_suffix(path[:slash], "_textures") || strings.contains(path, "..") do continue
		owner := strings.trim_suffix(path[:slash], "_textures")
		rest, _ := strings.replace_all(path[slash + 1:], "\\", "/", context.temp_allocator)
		append(&paths, fmt.aprintf("%s/%s", owner, rest, allocator = allocator))
	}
	return paths[:]
}

@(private = "file")
take_text :: proc(data: []u8, at: ^int) -> (string, Read_Error) {
	end := at^
	for end < len(data) && data[end] != 0 do end += 1
	if end >= len(data) do return "", .Bad_Layout
	text := string(data[at^:end])
	at^ = end + 1
	return text, .None
}
