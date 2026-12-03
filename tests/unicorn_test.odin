package tests

import "core:testing"
import unicorn "../import/unicorn"

// 32 bit code with SSE runs: 1.5 * 2.0 stored back, and a plain integer add.
@(test)
unicorn_runs_32_bit_sse :: proc(test: ^testing.T) {
	engine: ^unicorn.Engine
	testing.expect_value(test, unicorn.open(unicorn.ARCH_X86, unicorn.MODE_32, &engine), unicorn.OK)
	defer unicorn.close(engine)
	testing.expect_value(test, unicorn.mem_map(engine, 0x1000, 0x2000, unicorn.PROT_ALL), unicorn.OK)
	code := []u8 {
		0xf3, 0x0f, 0x10, 0x05, 0x00, 0x20, 0x00, 0x00, // movss xmm0, [0x2000]
		0xf3, 0x0f, 0x59, 0x05, 0x04, 0x20, 0x00, 0x00, // mulss xmm0, [0x2004]
		0xf3, 0x0f, 0x11, 0x05, 0x08, 0x20, 0x00, 0x00, // movss [0x2008], xmm0
		0xb8, 0x34, 0x12, 0x00, 0x00, // mov eax, 0x1234
		0x40, // inc eax
	}
	numbers := [2]f32{1.5, 2.0}
	unicorn.mem_write(engine, 0x1000, raw_data(code), u64(len(code)))
	unicorn.mem_write(engine, 0x2000, &numbers, size_of(numbers))
	testing.expect_value(test, unicorn.emu_start(engine, 0x1000, 0x1000 + u64(len(code)), 0, 0), unicorn.OK)
	product: f32
	register: u32
	unicorn.mem_read(engine, 0x2008, &product, size_of(product))
	unicorn.reg_read(engine, .EAX, &register)
	testing.expect_value(test, product, 3)
	testing.expect_value(test, register, 0x1235)
}
