package main

import "core:strings"

MOST_NAME_BYTES :: 256

// A read position in a file the game wrote; a read past the end fails the cursor and every read after it.
Cursor :: struct {
	data:   []u8,
	at:     int,
	end:    int,
	failed: bool,
}

fits :: proc(cursor: ^Cursor, count, least_bytes: int) -> bool {
	return !cursor.failed && count >= 0 && count <= (cursor.end - cursor.at) / least_bytes
}

take_bytes :: proc(cursor: ^Cursor, count: int) -> []u8 {
	if cursor.failed || count < 0 || !inside(cursor.data[:cursor.end], cursor.at, count) {
		cursor.failed = true
		return nil
	}
	bytes := cursor.data[cursor.at:][:count]
	cursor.at += count
	return bytes
}

take_u32 :: proc(cursor: ^Cursor) -> u32 {
	bytes := take_bytes(cursor, 4)
	return cursor.failed ? 0 : word32(bytes, 0)
}

take_u8 :: proc(cursor: ^Cursor) -> u8 {
	bytes := take_bytes(cursor, 1)
	return cursor.failed ? 0 : bytes[0]
}

take_f32 :: proc(cursor: ^Cursor) -> f32 {
	return transmute(f32)take_u32(cursor)
}

take_vector :: proc(cursor: ^Cursor) -> (vector: [3]f32) {
	for &axis in vector do axis = take_f32(cursor)
	return
}

take_transform :: proc(cursor: ^Cursor) -> (transform: [4][4]f32) {
	for &row in transform do for &cell in row do cell = transmute(f32)take_u32(cursor)
	return
}

take_name :: proc(cursor: ^Cursor, allocator := context.allocator) -> string {
	end := cursor.at
	for end < cursor.end && end - cursor.at < MOST_NAME_BYTES && cursor.data[end] != 0 do end += 1
	if end >= cursor.end || cursor.data[end] != 0 {
		cursor.failed = true
		return ""
	}
	name := strings.clone(string(cursor.data[cursor.at:end]), allocator)
	cursor.at = end + 1
	return name
}
