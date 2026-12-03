// rbr-import <game directory> <output directory>: the game's files to the asset files and level of docs/scene.md.
package main

import "core:fmt"
import "core:os"

Export_Error :: enum {
	None,
	Not_Built,
	Bad_Input,
	Write_Failed,
}

Export :: struct {
	name:      string,
	procedure: proc(game_directory, output_directory: string) -> Export_Error,
}

EXPORTS :: [?]Export {
	{"textures", export_textures},
	{"car models", export_car_models},
	{"stage models", export_stage_models},
	{"levels", export_levels},
	{"car physics", export_car_physics},
}

main :: proc() {
	if len(os.args) != 3 {
		fmt.eprintln("usage: rbr-import <game directory> <output directory>")
		os.exit(2)
	}
	game_directory, output_directory := os.args[1], os.args[2]
	failed := false
	for export in EXPORTS {
		error := export.procedure(game_directory, output_directory)
		fmt.printfln("%s: %v", export.name, error)
		failed ||= error != .None
	}
	if failed do os.exit(1)
}

// (hole texture-export :tags asset :sev missing-system :needs (rbz-reader)) copy each car's and stage's DDS to textures/<owner>/, bytes as stored.
export_textures :: proc(game_directory, output_directory: string) -> Export_Error {
	return .Not_Built
}

// (hole car-model-export :tags asset :sev missing-system :needs (glb-writer)) Cars/<car>/<car>.sgc to cars/<car>.glb with the node names of docs/scene.md.
export_car_models :: proc(game_directory, output_directory: string) -> Export_Error {
	return .Not_Built
}

// (hole stage-model-export :tags asset :sev missing-system :needs (glb-writer)) Maps/<stage>.lbs and .trk to stages/<stage>/<piece>.glb and index.json; the split is not known yet.
export_stage_models :: proc(game_directory, output_directory: string) -> Export_Error {
	return .Not_Built
}

// (hole level-export :tags level :sev missing-system :needs (glb-writer)) Maps/<stage>.col, .mat and .dls to stages/<stage>/collision.glb with surface codes and markers.
export_levels :: proc(game_directory, output_directory: string) -> Export_Error {
	return .Not_Built
}

// (hole car-physics-import :tags physics :sev missing-system :needs (rbz-reader lsp-reader car-dataset)) physics.rbz Physics/<car>/*.lsp to the sim's car dataset, written as clean forms files (kind, then :key value) read with libforms: cars/<car>/car.forms holds the shared values, each surface file (gravel, snow, tarmac) pulls them in with (from "car.forms" :kind) and sets only what differs, the default setup folded in; fields take our sim's names in kebab-case and SI units (mass not InverseMass, rad/s not rpm), and a value kept from an oddity in the data carries a ; comment; vendored to vendor/forms by download-deps.sh at a pinned commit, as cornucopia does.
export_car_physics :: proc(game_directory, output_directory: string) -> Export_Error {
	return .Not_Built
}
