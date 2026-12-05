package main

import "base:runtime"
import "core:os"
import "core:strings"

DDS_MOST_BYTES :: RBZ_MOST_ENTRY_BYTES

// Loose texture folders beside the cars' and the owner each goes under.
TEXTURE_FOLDERS :: [?]struct {
	source, owner: string,
}{{"Textures", "common"}, {"Generic", "generic"}, {"SGS/textures", "sgs"}}

// (hole texture-export :tags asset :sev unchecked :needs (rbz-reader)) every texture the game has to textures/<owner>/ as DDS, paths lowercased: a DDS bytes as stored, a TGA and a stage's shadow_N.dat converted; a car's owner is its name in CARS, a stage's its archive name (Maps/<stage>_textures.rbz), keeping the set folders (dry/new) inside it. Symlinks are not followed.
export_textures :: proc(game_directory, output_directory: string) -> Export_Error {
	textures := path_join(output_directory, "textures")
	cars := CARS
	for folder, index in CAR_FOLDERS {
		copy_texture_folder(path_join(game_directory, "Cars", folder, "textures"), path_join(textures, cars[index])) or_return
	}
	for folder in TEXTURE_FOLDERS {
		copy_texture_folder(path_join(game_directory, folder.source), path_join(textures, folder.owner)) or_return
	}
	maps := path_join(game_directory, "Maps")
	entries, error := os.read_all_directory_by_path(maps, context.temp_allocator)
	if error != nil do return .Bad_Input
	for entry in entries {
		name := strings.to_lower(entry.name, context.temp_allocator)
		if entry.type != .Regular || !strings.has_suffix(name, "_textures.rbz") do continue
		owner := strings.trim_suffix(name, "_textures.rbz")
		copy_dds_archive(entry.fullpath, path_join(textures, owner)) or_return
	}
	return .None
}

@(private = "file")
copy_texture_folder :: proc(source, target: string) -> Export_Error {
	entries, error := os.read_all_directory_by_path(source, context.temp_allocator)
	if error != nil do return .Bad_Input
	for entry in entries {
		runtime.DEFAULT_TEMP_ALLOCATOR_TEMP_GUARD()
		name := strings.to_lower(entry.name, context.temp_allocator)
		#partial switch entry.type {
		case .Directory:
			copy_texture_folder(entry.fullpath, path_join(target, name)) or_return
		case .Regular:
			is_dds, is_tga := strings.has_suffix(name, ".dds"), strings.has_suffix(name, ".tga")
			if !is_dds && !is_tga do continue
			data, read_error := read_file_capped(entry.fullpath, DDS_MOST_BYTES, context.temp_allocator)
			if read_error != .None do return .Bad_Input
			if is_dds {
				write_texture(path_join(target, name), data) or_return
				continue
			}
			converted, convert_error := tga_to_dds(data, context.temp_allocator)
			if convert_error != .None do return .Bad_Input
			write_texture(path_join(target, strings.concatenate({strings.trim_suffix(name, ".tga"), ".dds"}, context.temp_allocator)), converted) or_return
		}
	}
	return .None
}

// The archive's own top folder (track-10_O_textures/) is dropped.
@(private = "file")
copy_dds_archive :: proc(path, target: string) -> Export_Error {
	runtime.DEFAULT_TEMP_ALLOCATOR_TEMP_GUARD()
	archive, error := read_rbz(path, context.temp_allocator)
	if error != .None do return .Bad_Input
	for entry in archive {
		name := strings.to_lower(entry.name, context.temp_allocator)
		slash := strings.index_byte(name, '/')
		inside := name[slash + 1:]
		if strings.has_suffix(name, ".dds") {
			write_texture(path_join(target, inside), entry.data) or_return
		} else if strings.has_prefix(inside, "shadow_") && strings.has_suffix(inside, ".dat") {
			converted, convert_error := shadow_to_dds(entry.data, context.temp_allocator)
			if convert_error != .None do return .Bad_Input
			write_texture(path_join(target, strings.concatenate({strings.trim_suffix(inside, ".dat"), ".dds"}, context.temp_allocator)), converted) or_return
		}
	}
	return .None
}

@(private = "file")
write_texture :: proc(path: string, data: []u8) -> Export_Error {
	if !make_folder(os.dir(path)) do return .Write_Failed
	return write_file_whole(path, data) ? .None : .Write_Failed
}
