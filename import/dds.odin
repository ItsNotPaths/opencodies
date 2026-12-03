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
	write_dds_header(output, picture.width, picture.height)
	for index := 0; index < len(pixels); index += 4 {
		target := output[DDS_HEADER_BYTES + index:]
		target[0], target[1], target[2], target[3] = pixels[index + 2], pixels[index + 1], pixels[index], pixels[index + 3]
	}
	return output, .None
}

@(private = "file")
write_dds_header :: proc(output: []u8, width, height: int) {
	DDSD_CAPS_HEIGHT_WIDTH_PITCH_PIXELFORMAT :: 0x100f
	DDPF_RGB_ALPHAPIXELS :: 0x41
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
		{20, u32(width * 4)}, // row pitch
		{76, 32}, // pixel format size
		{80, DDPF_RGB_ALPHAPIXELS},
		{88, 32}, // bits per pixel
		{92, 0x00ff0000}, // red mask
		{96, 0x0000ff00},
		{100, 0x000000ff},
		{104, 0xff000000},
		{108, DDSCAPS_TEXTURE},
	}
	for field in fields do endian.unchecked_put_u32le(output[field.offset:], field.value)
}
