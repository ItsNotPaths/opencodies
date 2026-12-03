package main

import "base:runtime"
import "core:bytes"
import "core:compress"
import "core:compress/zlib"
import "core:encoding/endian"
import "core:hash"
import "core:os"
import "core:strings"

Rbz_Entry :: struct {
	name: string,
	data: []u8,
}

Read_Error :: enum {
	None,
	Not_Built,
	Missing,
	Bad_Archive,
	Unsupported, // zip64, encrypted, or packed other than stored and deflate
	Unsafe_Name,
	Bad_Checksum,
	Too_Large,
	Too_Deep,
	Unclosed_List,
	Unclosed_Text,
}

RBZ_MOST_BYTES :: 64 << 20
RBZ_MOST_ENTRY_BYTES :: 16 << 20
RBZ_MOST_ENTRIES :: 4096

// .rbz is a plain zip (stored and deflate). Folders are left out.
// (hole rbz-reader :tags asset :sev unchecked) archive, entry count and entry size capped; inflate cannot outgrow the size the archive gives; names stay inside.
read_rbz :: proc(path: string, allocator := context.allocator) -> ([]Rbz_Entry, Read_Error) {
	data, error := read_file_capped(path, RBZ_MOST_BYTES, context.temp_allocator)
	if error != .None do return nil, error
	return parse_rbz(data, allocator)
}

// A regular file of at most `most` bytes; it may not grow past that while it is read.
read_file_capped :: proc(path: string, most: int, allocator := context.allocator) -> ([]u8, Read_Error) {
	file, open_error := os.open(path)
	if open_error != nil do return nil, .Missing
	defer os.close(file)
	information, information_error := os.fstat(file, context.temp_allocator)
	if information_error != nil || information.type != .Regular do return nil, .Missing
	if information.size > i64(most) do return nil, .Too_Large
	data := make([]u8, information.size + 1, allocator)
	length, read_error := os.read_full(file, data)
	if read_error != nil && read_error != .EOF && read_error != .Unexpected_EOF do return nil, .Missing
	if length > int(information.size) do return nil, .Too_Large
	return data[:length], .None
}

ZIP_END :: 0x06054b50
ZIP_CENTRAL :: 0x02014b50
ZIP_LOCAL :: 0x04034b50
ZIP_END_BYTES :: 22
ZIP_CENTRAL_BYTES :: 46
ZIP_LOCAL_BYTES :: 30

parse_rbz :: proc(data: []u8, allocator := context.allocator) -> ([]Rbz_Entry, Read_Error) {
	if len(data) > RBZ_MOST_BYTES do return nil, .Too_Large
	end, found := zip_end(data)
	if !found do return nil, .Bad_Archive
	count := int(word16(data, end + 10))
	position := int(word32(data, end + 16))
	if word16(data, end + 4) != 0 || word16(data, end + 6) != 0 || word16(data, end + 8) != u16(count) do return nil, .Unsupported
	if count == 0xffff || position == 0xffffffff do return nil, .Unsupported
	if count > RBZ_MOST_ENTRIES do return nil, .Too_Large
	entries := make([dynamic]Rbz_Entry, allocator)
	for _ in 0 ..< count {
		if !inside(data, position, ZIP_CENTRAL_BYTES) || word32(data, position) != ZIP_CENTRAL do return nil, .Bad_Archive
		flags, method := word16(data, position + 8), word16(data, position + 10)
		checksum := word32(data, position + 16)
		packed_size, size := int(word32(data, position + 20)), int(word32(data, position + 24))
		name_length := int(word16(data, position + 28))
		skip := name_length + int(word16(data, position + 30)) + int(word16(data, position + 32))
		local := int(word32(data, position + 42))
		if !inside(data, position + ZIP_CENTRAL_BYTES, skip) do return nil, .Bad_Archive
		name := string(data[position + ZIP_CENTRAL_BYTES:][:name_length])
		position += ZIP_CENTRAL_BYTES + skip

		if flags & 1 != 0 || packed_size == 0xffffffff || size == 0xffffffff || local == 0xffffffff do return nil, .Unsupported
		if strings.has_suffix(name, "/") && size == 0 do continue
		if !safe_name(name) do return nil, .Unsafe_Name
		if size > RBZ_MOST_ENTRY_BYTES do return nil, .Too_Large

		if !inside(data, local, ZIP_LOCAL_BYTES) || word32(data, local) != ZIP_LOCAL do return nil, .Bad_Archive
		start := local + ZIP_LOCAL_BYTES + int(word16(data, local + 26)) + int(word16(data, local + 28))
		if !inside(data, start, packed_size) do return nil, .Bad_Archive
		packed := data[start:][:packed_size]

		contents: []u8
		switch method {
		case 0:
			if packed_size != size do return nil, .Bad_Archive
			contents = make([]u8, size, allocator)
			copy(contents, packed)
		case 8:
			error: Read_Error
			contents, error = inflate_capped(packed, size, allocator)
			if error != .None do return nil, error
		case:
			return nil, .Unsupported
		}
		if hash.crc32(contents) != checksum do return nil, .Bad_Checksum
		append(&entries, Rbz_Entry{strings.clone(name, allocator), contents})
	}
	return entries[:], .None
}

// The end record, searched back over the longest comment it may carry; its comment must end the data.
@(private = "file")
zip_end :: proc(data: []u8) -> (int, bool) {
	if len(data) < ZIP_END_BYTES do return 0, false
	lowest := max(0, len(data) - ZIP_END_BYTES - 0xffff)
	for end := len(data) - ZIP_END_BYTES; end >= lowest; end -= 1 {
		if word32(data, end) == ZIP_END && end + ZIP_END_BYTES + int(word16(data, end + 20)) == len(data) do return end, true
	}
	return 0, false
}

// A path inside the archive: relative, forward slashes, no "." or ".." parts, no empty parts, no NUL.
@(private = "file")
safe_name :: proc(name: string) -> bool {
	if name == "" || strings.contains_any(name, "\\:\x00") do return false
	rest := name
	for part in strings.split_iterator(&rest, "/") {
		if part == "" || part == "." || part == ".." do return false
	}
	return true
}

// Deflate into a buffer that may not grow past the size the archive gave, so a bomb stops early.
@(private = "file")
inflate_capped :: proc(packed: []u8, size: int, allocator: runtime.Allocator) -> ([]u8, Read_Error) {
	// inflate grows on the byte that fills the buffer, and starts from its own minimum
	limit := max(size + 1, compress.COMPRESS_OUTPUT_ALLOCATE_MIN, 512)
	capped := Capped_Allocator{allocator, limit}
	output: bytes.Buffer
	bytes.buffer_init_allocator(&output, 0, 0, runtime.Allocator{capped_allocator, &capped})
	if zlib.inflate_from_byte_array_raw(packed, &output, expected_output_size = size + 1) != nil {
		bytes.buffer_destroy(&output)
		return nil, .Bad_Archive
	}
	if bytes.buffer_length(&output) != size {
		bytes.buffer_destroy(&output)
		return nil, .Bad_Archive
	}
	contents := make([]u8, size, allocator)
	copy(contents, bytes.buffer_to_bytes(&output))
	bytes.buffer_destroy(&output)
	return contents, .None
}

@(private = "file")
Capped_Allocator :: struct {
	backing: runtime.Allocator,
	limit:   int,
}

@(private = "file")
capped_allocator :: proc(
	allocator_data: rawptr,
	mode: runtime.Allocator_Mode,
	size, alignment: int,
	old_memory: rawptr,
	old_size: int,
	location := #caller_location,
) -> ([]byte, runtime.Allocator_Error) {
	capped := (^Capped_Allocator)(allocator_data)
	if size > capped.limit do return nil, .Out_Of_Memory
	return capped.backing.procedure(capped.backing.data, mode, size, alignment, old_memory, old_size, location)
}

@(private = "file")
inside :: proc(data: []u8, start, length: int) -> bool {
	return start >= 0 && length >= 0 && start <= len(data) && length <= len(data) - start
}

@(private = "file")
word16 :: proc(data: []u8, at: int) -> u16 {
	value, _ := endian.get_u16(data[at:], .Little)
	return value
}

@(private = "file")
word32 :: proc(data: []u8, at: int) -> u32 {
	value, _ := endian.get_u32(data[at:], .Little)
	return value
}
