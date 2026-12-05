package main

import "core:encoding/endian"
import "core:image/tga"

Convert_Error :: enum {
	None,
	Bad_Image,
	Too_Large,
}

DDS_HEADER_BYTES :: 128

// A TGA as an uncompressed 32 bit DDS (A8R8G8B8: bytes B, G, R, A), rows top down, no mipmaps.
// Grey becomes R = G = B, as D3D sampled the game's grey TGA; a missing alpha is 255.
tga_to_dds :: proc(data: []u8, allocator := context.allocator) -> ([]u8, Convert_Error) {
	information, information_error := tga.load_from_bytes(data, {.info}, context.temp_allocator)
	if information_error != nil do return nil, .Bad_Image
	if information.width * information.height * 4 > DDS_MOST_BYTES - DDS_HEADER_BYTES do return nil, .Too_Large
	picture, error := tga.load_from_bytes(data, {.alpha_add_if_missing}, context.temp_allocator)
	if error != nil || picture.channels != 4 || picture.depth != 8 do return nil, .Bad_Image

	pixels := picture.pixels.buf[:]
	output := make([]u8, DDS_HEADER_BYTES + len(pixels), allocator)
	write_dds_header(output, picture.width, picture.height, ARGB_8888)
	for index := 0; index < len(pixels); index += 4 {
		target := output[DDS_HEADER_BYTES + index:]
		target[0], target[1], target[2], target[3] = pixels[index + 2], pixels[index + 1], pixels[index], pixels[index + 3]
	}
	return output, .None
}

// A stage's shadow map (shadow_N.dat: u32 width, u32 height, then one byte a pixel, rows top down) as an
// L8 DDS. The game made it an L8 texture as is: 255 lit, 178 full shadow, 0 where no geometry samples.
shadow_to_dds :: proc(data: []u8, allocator := context.allocator) -> ([]u8, Convert_Error) {
	if len(data) < 8 do return nil, .Bad_Image
	width, height := int(endian.unchecked_get_u32le(data)), int(endian.unchecked_get_u32le(data[4:]))
	if width == 0 || height == 0 || width > DDS_MOST_BYTES || height > DDS_MOST_BYTES do return nil, .Bad_Image
	if width * height > DDS_MOST_BYTES - DDS_HEADER_BYTES do return nil, .Too_Large
	if 8 + width * height != len(data) do return nil, .Bad_Image

	output := make([]u8, DDS_HEADER_BYTES + width * height, allocator)
	write_dds_header(output, width, height, LUMINANCE_8)
	copy(output[DDS_HEADER_BYTES:], data[8:])
	return output, .None
}

@(private = "file")
Pixel_Format :: struct {
	flags, bits, bytes_per_pixel: u32,
	masks:                        [4]u32,
}

@(private = "file")
ARGB_8888 :: Pixel_Format{0x41, 32, 4, {0x00ff0000, 0x0000ff00, 0x000000ff, 0xff000000}} // DDPF_RGB | DDPF_ALPHAPIXELS

@(private = "file")
LUMINANCE_8 :: Pixel_Format{0x20000, 8, 1, {0xff, 0, 0, 0}} // DDPF_LUMINANCE

@(private = "file")
write_dds_header :: proc(output: []u8, width, height: int, format: Pixel_Format) {
	DDSD_CAPS_HEIGHT_WIDTH_PITCH_PIXELFORMAT :: 0x100f
	DDSCAPS_TEXTURE :: 0x1000
	copy(output, "DDS ")
	fields := [?]struct {
		offset: int,
		value:  u32,
	} {
		{4, 124}, // header size
		{8, DDSD_CAPS_HEIGHT_WIDTH_PITCH_PIXELFORMAT},
		{12, u32(height)},
		{16, u32(width)},
		{20, u32(width) * format.bytes_per_pixel}, // row pitch
		{76, 32}, // pixel format size
		{80, format.flags},
		{88, format.bits},
		{92, format.masks[0]}, // red (or luminance) mask
		{96, format.masks[1]},
		{100, format.masks[2]},
		{104, format.masks[3]},
		{108, DDSCAPS_TEXTURE},
	}
	for field in fields do endian.unchecked_put_u32le(output[field.offset:], field.value)
}
