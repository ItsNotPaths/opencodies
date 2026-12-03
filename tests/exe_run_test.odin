package tests

import "core:encoding/endian"
import "core:os"
import "core:testing"
import importer "../import"

game_exe :: proc() -> ^importer.Exe_Run {
	data, error := os.read_entire_file_from_path("game/RichardBurnsRally_SSE.exe", context.temp_allocator)
	if error != nil do return nil
	run, load_error := importer.load_exe(data, context.temp_allocator)
	if load_error != .None do return nil
	return run
}

f32_at :: proc(block: []u8, at: int) -> f32 {
	value, _ := endian.get_f32(block[at:], .Little)
	return value
}

@(test)
exe_runs_the_engine_constructor :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	run := game_exe()
	if run == nil do return
	defer importer.close_exe(run)
	found := importer.find_pattern(run, "6a ff 68 ?? ?? ?? ?? 64 a1 00 00 00 00 50 64 89 25 00 00 00 00 83 ec 0c 53 55 56 57 8b f1 68 ??", context.temp_allocator)
	testing.expect_value(test, len(found), 1)
	if len(found) != 1 do return
	def, error := importer.run_constructor(run, found[0], 0x2870)
	testing.expectf(test, error == .None, "%v %s at %x reaching %x", error, run.failed_import, run.stopped_at, run.unreached)
	if error != .None do return
	testing.expect_value(test, f32_at(def, 0x2708), 0.19)
	testing.expect_value(test, f32_at(def, 0x2650), 0.0005)
}

@(test)
exe_load_refuses_broken_headers :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	original, error := os.read_entire_file_from_path("game/RichardBurnsRally_SSE.exe", context.temp_allocator)
	if error != nil do return
	header := int(endian.get_u32(original[0x3c:], .Little) or_else 0)
	optional := header + 24
	first_section := optional + int(endian.get_u16(original[header + 20:], .Little) or_else 0)
	Change :: struct {
		at:       int,
		value:    u32,
		expected: importer.Exe_Error,
	}
	changes := []Change {
		{0x3c, 0x7fff_fff0, .Bad_Layout}, // the PE header past the end
		{header + 4, 0x8664, .Not_Exe}, // not i386
		{header + 6, 1000, .Too_Large}, // sections
		{optional + 28, 0x6000_0000, .Bad_Layout}, // the image over the run's heap
		{optional + 56, 0x7fff_0000, .Bad_Layout}, // the image size
		{first_section + 20, 0x7fff_0000, .Bad_Layout}, // a section's bytes past the end
	}
	for change, index in changes {
		data := make([]u8, len(original), context.temp_allocator)
		copy(data, original)
		if change.at == header + 4 || change.at == header + 6 {
			endian.put_u16(data[change.at:], .Little, u16(change.value))
		} else {
			endian.put_u32(data[change.at:], .Little, change.value)
		}
		run, load_error := importer.load_exe(data, context.temp_allocator)
		if run != nil do importer.close_exe(run)
		testing.expectf(test, load_error == change.expected, "case %d: %v", index, load_error)
	}
	for size in ([]int{0, 2, 0x40, header + 8}) {
		run, load_error := importer.load_exe(original[:size], context.temp_allocator)
		if run != nil do importer.close_exe(run)
		testing.expectf(test, load_error != .None, "a %d byte file loaded", size)
	}
}
