package main

import "base:runtime"
import "core:os"
import "core:strings"

DDS_MOST_BYTES :: RBZ_MOST_ENTRY_BYTES

// Loose texture folders beside the cars' and the owner each goes under.
TEXTURE_FOLDERS :: [?]struct {
	source, owner: string,
}{{"Textures", "common"}, {"Generic", "generic"}, {"SGS/textures", "sgs"}}

// (hole texture-export :tags asset :sev unchecked :needs (rbz-reader)) every DDS the game has to textures/<owner>/, bytes as stored, paths lowercased; a car's owner is its name in CARS, a stage's its archive name (Maps/<stage>_textures.rbz), keeping the set folders (dry/new) inside it. Symlinks are not followed.
export_textures :: proc(game_directory, output_directory: string) -> Export_Error {
	textures := path_join(output_directory, "textures")
	cars := CARS
	for folder, index in CAR_FOLDERS {
		copy_dds_folder(path_join(game_directory, "Cars", folder, "textures"), path_join(textures, cars[index])) or_return
	}
	for folder in TEXTURE_FOLDERS {
		copy_dds_folder(path_join(game_directory, folder.source), path_join(textures, folder.owner)) or_return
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
copy_dds_folder :: proc(source, target: string) -> Export_Error {
	entries, error := os.read_all_directory_by_path(source, context.temp_allocator)
	if error != nil do return .Bad_Input
	for entry in entries {
		runtime.DEFAULT_TEMP_ALLOCATOR_TEMP_GUARD()
		name := strings.to_lower(entry.name, context.temp_allocator)
		#partial switch entry.type {
		case .Directory:
			copy_dds_folder(entry.fullpath, path_join(target, name)) or_return
		case .Regular:
			if !strings.has_suffix(name, ".dds") do continue
			data, read_error := read_file_capped(entry.fullpath, DDS_MOST_BYTES, context.temp_allocator)
			if read_error != .None do return .Bad_Input
			write_texture(path_join(target, name), data) or_return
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
		if !strings.has_suffix(name, ".dds") do continue
		slash := strings.index_byte(name, '/')
		write_texture(path_join(target, name[slash + 1:]), entry.data) or_return
	}
	return .None
}

@(private = "file")
write_texture :: proc(path: string, data: []u8) -> Export_Error {
	if !make_folder(os.dir(path)) do return .Write_Failed
	return write_file_whole(path, data) ? .None : .Write_Failed
}
