package tests

import "core:bytes"
import "core:encoding/endian"
import "core:hash"
import "core:mem"
import "core:strings"
import "core:testing"
import importer "../import"

Zip_Member :: struct {
	name:     string,
	data:     []u8, // as stored in the archive
	size:     int, // unpacked
	checksum: u32,
	method:   u16,
	flags:    u16,
}

stored :: proc(name: string, data: []u8) -> Zip_Member {
	return {name = name, data = data, size = len(data), checksum = hash.crc32(data)}
}

// "hello hello hello", raw deflate
HELLO_PACKED := []u8{0xcb, 0x48, 0xcd, 0xc9, 0xc9, 0x57, 0xc8, 0x40, 0x90, 0x00}
HELLO_CHECKSUM :: 3858335872

// 4 MiB of zeros, raw deflate: 15 bytes, 4063 zeros, 2 bytes
zero_bomb :: proc() -> []u8 {
	packed := make([]u8, 15 + 4063 + 2, context.temp_allocator)
	copy(packed, []u8{0xed, 0xc1, 0x01, 0x01, 0x00, 0x00, 0x00, 0x82, 0x20, 0xff, 0xaf, 0x6e, 0x48, 0x40, 0x01})
	copy(packed[15 + 4063:], []u8{0x7c, 0x1b})
	return packed
}

build_zip :: proc(members: []Zip_Member) -> []u8 {
	archive, central: bytes.Buffer
	bytes.buffer_init_allocator(&archive, 0, 0, context.temp_allocator)
	bytes.buffer_init_allocator(&central, 0, 0, context.temp_allocator)
	for member in members {
		offset := bytes.buffer_length(&archive)
		put32(&archive, 0x04034b50)
		put16(&archive, 20, member.flags, member.method, 0, 0)
		put32(&archive, member.checksum, u32(len(member.data)), u32(member.size))
		put16(&archive, u16(len(member.name)), 0)
		bytes.buffer_write_string(&archive, member.name)
		bytes.buffer_write(&archive, member.data)

		put32(&central, 0x02014b50)
		put16(&central, 20, 20, member.flags, member.method, 0, 0)
		put32(&central, member.checksum, u32(len(member.data)), u32(member.size))
		put16(&central, u16(len(member.name)), 0, 0, 0, 0)
		put32(&central, 0, u32(offset))
		bytes.buffer_write_string(&central, member.name)
	}
	central_offset := bytes.buffer_length(&archive)
	bytes.buffer_write(&archive, bytes.buffer_to_bytes(&central))
	put32(&archive, 0x06054b50)
	put16(&archive, 0, 0, u16(len(members)), u16(len(members)))
	put32(&archive, u32(bytes.buffer_length(&central)), u32(central_offset))
	put16(&archive, 0)
	return bytes.buffer_to_bytes(&archive)
}

put16 :: proc(buffer: ^bytes.Buffer, values: ..u16) {
	for value in values {
		word: [2]u8
		endian.put_u16(word[:], .Little, value)
		bytes.buffer_write(buffer, word[:])
	}
}

put32 :: proc(buffer: ^bytes.Buffer, values: ..u32) {
	for value in values {
		word: [4]u8
		endian.put_u32(word[:], .Little, value)
		bytes.buffer_write(buffer, word[:])
	}
}

@(test)
rbz_reads_stored_and_deflated :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	members := []Zip_Member {
		{name = "Physics/", size = 0},
		stored("Physics/a.lsp", transmute([]u8)string("((\"A\"))")),
		{name = "Physics/b.lsp", data = HELLO_PACKED, size = 17, checksum = HELLO_CHECKSUM, method = 8},
	}
	entries, error := importer.parse_rbz(build_zip(members), context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.None)
	testing.expect_value(test, len(entries), 2)
	testing.expect_value(test, entries[0].name, "Physics/a.lsp")
	testing.expect_value(test, string(entries[1].data), "hello hello hello")
}

@(test)
rbz_reads_the_game_archive :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	entries, error := importer.read_rbz("game/physics.rbz", context.temp_allocator)
	if error == .Missing do return // no game copy here
	testing.expect_value(test, error, importer.Read_Error.None)
	files := 0
	for entry in entries {
		if !strings.has_suffix(entry.name, ".lsp") do continue
		files += 1
		_, lsp_error := importer.read_lsp(string(entry.data), context.temp_allocator)
		testing.expectf(test, lsp_error == .None, "%s: %v", entry.name, lsp_error)
	}
	testing.expect(test, files > 80)
}

@(test)
rbz_refuses_broken_archives :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	good := build_zip([]Zip_Member{stored("a.lsp", transmute([]u8)string("abc"))})
	cases := []struct {
		data:     []u8,
		expected: importer.Read_Error,
	} {
		{nil, .Bad_Archive},
		{good[:len(good) - 1], .Bad_Archive},
		{good[:len(good) / 2], .Bad_Archive},
		{good[30:], .Bad_Archive},
	}
	for item, index in cases {
		_, error := importer.parse_rbz(item.data, context.temp_allocator)
		testing.expectf(test, error == item.expected, "case %d: %v", index, error)
	}
}

@(test)
rbz_refuses_bad_members :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	data := transmute([]u8)string("abc")
	bad_checksum := stored("a.lsp", data)
	bad_checksum.checksum += 1
	encrypted := stored("a.lsp", data)
	encrypted.flags = 1
	unknown_method := stored("a.lsp", data)
	unknown_method.method = 12
	zip64 := stored("a.lsp", data)
	zip64.size = 0xffffffff
	short := stored("a.lsp", data)
	short.size = 2
	cases := []struct {
		member:   Zip_Member,
		expected: importer.Read_Error,
	} {
		{bad_checksum, .Bad_Checksum},
		{encrypted, .Unsupported},
		{unknown_method, .Unsupported},
		{zip64, .Unsupported},
		{short, .Bad_Archive},
		{{name = "a.lsp", data = HELLO_PACKED, size = 5, checksum = HELLO_CHECKSUM, method = 8}, .Bad_Archive},
		{{name = "a.lsp", data = HELLO_PACKED[:4], size = 17, checksum = HELLO_CHECKSUM, method = 8}, .Bad_Archive},
	}
	for item, index in cases {
		_, error := importer.parse_rbz(build_zip([]Zip_Member{item.member}), context.temp_allocator)
		testing.expectf(test, error == item.expected, "case %d: %v", index, error)
	}
}

@(test)
rbz_names_stay_inside :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	data := transmute([]u8)string("abc")
	for name in ([]string{"../a.lsp", "Physics/../../a", "/etc/passwd", "C:a", "a\\b", "a//b", "./a", "a/./b", "a\x00b", ""}) {
		_, error := importer.parse_rbz(build_zip([]Zip_Member{stored(name, data)}), context.temp_allocator)
		testing.expectf(test, error == .Unsafe_Name, "%q: %v", name, error)
	}
}

@(test)
rbz_bomb_stops_at_its_size :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracking: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracking, context.allocator)
	defer mem.tracking_allocator_destroy(&tracking)
	archive := build_zip([]Zip_Member{{name = "a.lsp", data = zero_bomb(), size = 16, checksum = 0, method = 8}})
	context.allocator = mem.tracking_allocator(&tracking)
	_, error := importer.parse_rbz(archive)
	testing.expect_value(test, error, importer.Read_Error.Bad_Archive)
	testing.expectf(test, tracking.peak_memory_allocated < 3 << 20, "peak %d", tracking.peak_memory_allocated)
}
