package main

import "base:runtime"
import "core:encoding/endian"
import "core:strings"
import unicorn "unicorn"

// (hole harness :tags (physics base) :sev missing-system) run one exe function on a set-up struct and compare it with our port; every unchecked unit waits on it
// The player's exe mapped at its own base in Unicorn, so one of its constructors can run as it did in the game.
// Its imports go to stubs: the few C runtime calls the constructors make are answered here; any other stops the
// run and names itself.
Exe_Run :: struct {
	engine:         ^unicorn.Engine,
	image:          []u8, // laid out as mapped, for pattern searches
	base:           u32,
	imports:        [dynamic]string, // stub i stands for imports[i]
	heap_next:      u32,
	failure:        Exe_Error, // what a hook stopped the run for
	failed_import:  string,
	stopped_at:     u32, // the instruction a failed run stopped on
	unreached:      u32, // the unmapped address it reached for
	allocator:      runtime.Allocator,
}

Exe_Error :: enum {
	None,
	Not_Exe, // no PE32 i386 image
	Too_Large,
	Bad_Layout, // headers or sections outside the file, or over the run's own regions
	Engine_Failed,
	Unknown_Import, // a call the stubs do not answer
	Out_Of_Heap,
	Bad_Access, // the code reached unmapped memory
	Too_Long, // past the instruction cap
}

EXE_MOST_BYTES :: 64 << 20
EXE_MOST_SECTIONS :: 96
EXE_MOST_IMPORTS :: 4096
RUN_MOST_INSTRUCTIONS :: 20_000_000

// the run's own regions, above any image this loads
HEAP_BASE :: 0x6000_0000
HEAP_SIZE :: 64 << 20
STACK_BASE :: 0x7e00_0000
STACK_SIZE :: 1 << 20
STUB_BASE :: 0x7f00_0000 // 16 bytes an import, then the stop address
STUB_SIZE :: 0x1_0000
STOP_ADDRESS :: STUB_BASE + STUB_SIZE - 16
THREAD_BASE :: 0x7f10_0000 // what fs points at
GDT_BASE :: 0x7f20_0000
PAGE :: 0x1000

load_exe :: proc(data: []u8, allocator := context.allocator) -> (run: ^Exe_Run, error: Exe_Error) {
	if len(data) > EXE_MOST_BYTES do return nil, .Too_Large
	header := int(read32(data, 0x3c) or_return)
	if (read16(data, 0) or_return) != 0x5a4d || (read32(data, header) or_return) != 0x4550 do return nil, .Not_Exe
	coff := header + 4
	if (read16(data, coff) or_return) != 0x14c do return nil, .Not_Exe
	section_count := int(read16(data, coff + 2) or_return)
	optional := coff + 20
	optional_size := int(read16(data, coff + 16) or_return)
	if (read16(data, optional) or_return) != 0x10b do return nil, .Not_Exe
	if section_count > EXE_MOST_SECTIONS do return nil, .Too_Large
	base := read32(data, optional + 28) or_return
	image_size := read32(data, optional + 56) or_return
	headers_size := read32(data, optional + 60) or_return
	if base % PAGE != 0 || image_size > EXE_MOST_BYTES || u64(base) + u64(image_size) > HEAP_BASE do return nil, .Bad_Layout
	if headers_size > image_size || int(headers_size) > len(data) do return nil, .Bad_Layout

	run = new(Exe_Run, allocator)
	run.allocator = allocator
	run.base = base
	run.imports = make([dynamic]string, allocator)
	run.image = make([]u8, image_size, allocator)
	copy(run.image, data[:headers_size])
	sections := optional + optional_size
	for index in 0 ..< section_count {
		section := sections + 40 * index
		virtual_address := read32(data, section + 12) or_return
		raw_size := read32(data, section + 16) or_return
		raw_offset := read32(data, section + 20) or_return
		if u64(raw_offset) + u64(raw_size) > u64(len(data)) do return run, .Bad_Layout
		size := min(raw_size, image_size - min(virtual_address, image_size))
		if virtual_address > image_size do return run, .Bad_Layout
		copy(run.image[virtual_address:][:size], data[raw_offset:][:size])
	}
	stub_imports(run, optional + 104) or_return // the import directory, data directory 1
	start_engine(run) or_return
	return run, .None
}

close_exe :: proc(run: ^Exe_Run) {
	if run.engine != nil do unicorn.close(run.engine)
	run.engine = nil
}

// Each import's address slot points at its own stub, which the code hook answers.
@(private = "file")
stub_imports :: proc(run: ^Exe_Run, directory: int) -> Exe_Error {
	table := read32(run.image, directory) or_return
	for descriptor := int(table); ; descriptor += 20 {
		names := int(read32(run.image, descriptor) or_return)
		library_name := read32(run.image, descriptor + 12) or_return
		slots := int(read32(run.image, descriptor + 16) or_return)
		if library_name == 0 do break
		if names == 0 do names = slots
		for slot := 0; ; slot += 4 {
			entry := read32(run.image, names + slot) or_return
			if entry == 0 do break
			if len(run.imports) == EXE_MOST_IMPORTS do return .Too_Large
			name := entry & 0x8000_0000 != 0 ? "(ordinal)" : text_at(run.image, int(entry) + 2) or_return
			append(&run.imports, name)
			write32(run.image, slots + slot, STUB_BASE + 16 * u32(len(run.imports) - 1)) or_return
		}
	}
	return .None
}

@(private = "file")
start_engine :: proc(run: ^Exe_Run) -> Exe_Error {
	if unicorn.open(unicorn.ARCH_X86, unicorn.MODE_32, &run.engine) != unicorn.OK do return .Engine_Failed
	regions := [?]struct {
		base, size: u64,
	}{{u64(run.base), u64(len(run.image))}, {0, u64(run.base)}, {HEAP_BASE, HEAP_SIZE}, {STACK_BASE, STACK_SIZE}, {STUB_BASE, STUB_SIZE}, {THREAD_BASE, PAGE}, {GDT_BASE, PAGE}}
	// below the image, zeros: the game objects a constructor reads through are not built, so a read through
	// their null pointers finds zero, as flags never set
	for region in regions {
		if region.size == 0 do continue
		size := (region.size + PAGE - 1) / PAGE * PAGE
		if unicorn.mem_map(run.engine, region.base, size, unicorn.PROT_ALL) != unicorn.OK do return .Engine_Failed
	}
	if unicorn.mem_write(run.engine, u64(run.base), raw_data(run.image), u64(len(run.image))) != unicorn.OK do return .Engine_Failed

	// flat 32 bit data and stack; fs on the thread block, where the code's exception frames chain from
	data_segment := [8]u8{0xff, 0xff, 0, 0, 0, 0x92, 0xcf, 0}
	segment_with_base := data_segment
	thread := u32(THREAD_BASE)
	segment_with_base[2], segment_with_base[3], segment_with_base[4], segment_with_base[7] = u8(thread), u8(thread >> 8), u8(thread >> 16), u8(thread >> 24)
	gdt: [3][8]u8
	gdt[1], gdt[2] = data_segment, segment_with_base
	unicorn.mem_write(run.engine, GDT_BASE, &gdt, size_of(gdt))
	table := unicorn.Table_Register{base = GDT_BASE, limit = size_of(gdt) - 1}
	unicorn.reg_write(run.engine, .GDTR, &table)
	flat, fs := u32(1 << 3), u32(2 << 3)
	if unicorn.reg_write(run.engine, .SS, &flat) != unicorn.OK do return .Engine_Failed
	if unicorn.reg_write(run.engine, .DS, &flat) != unicorn.OK do return .Engine_Failed
	if unicorn.reg_write(run.engine, .FS, &fs) != unicorn.OK do return .Engine_Failed
	end_of_chain := u32(0xffff_ffff)
	unicorn.mem_write(run.engine, THREAD_BASE, &end_of_chain, 4)

	hook: unicorn.Hook
	if unicorn.hook_add(run.engine, &hook, unicorn.HOOK_CODE, rawptr(answer_stub), run, STUB_BASE, STUB_BASE + STUB_SIZE - 1) != unicorn.OK do return .Engine_Failed
	if unicorn.hook_add(run.engine, &hook, unicorn.HOOK_MEM_UNMAPPED, rawptr(note_unmapped), run, 1, 0) != unicorn.OK do return .Engine_Failed
	return .None
}

// A thiscall constructor on a fresh, zeroed block of the given size, run to its return; the block as it left it.
run_constructor :: proc(run: ^Exe_Run, address: u32, size: u32) -> ([]u8, Exe_Error) {
	this := allocate(run, size)
	if this == 0 do return nil, .Out_Of_Heap
	if error := run_method(run, address, this); error != .None do return nil, error
	return read_memory(run, this, size, run.allocator)
}

// A fresh, zeroed block on the run's heap, for methods that build into one object in turn.
new_block :: proc(run: ^Exe_Run, size: u32) -> (u32, Exe_Error) {
	this := allocate(run, size)
	return this, this == 0 ? .Out_Of_Heap : .None
}

// A thiscall method with no arguments on this, run to its return.
run_method :: proc(run: ^Exe_Run, address: u32, this: u32) -> Exe_Error {
	this := this
	stack := u32(STACK_BASE + STACK_SIZE - 64)
	stop := u32(STOP_ADDRESS)
	unicorn.mem_write(run.engine, u64(stack), &stop, 4)
	unicorn.reg_write(run.engine, .ESP, &stack)
	unicorn.reg_write(run.engine, .ECX, &this)
	run.failure = .None
	result := unicorn.emu_start(run.engine, u64(address), STOP_ADDRESS, 0, RUN_MOST_INSTRUCTIONS)
	unicorn.reg_read(run.engine, .EIP, &run.stopped_at)
	if run.failure != .None do return run.failure
	if result != unicorn.OK do return .Bad_Access
	if run.stopped_at != STOP_ADDRESS do return .Too_Long
	return .None
}

// A zeroed block from the run's heap; 0 when it is spent.
@(private = "file")
allocate :: proc(run: ^Exe_Run, size: u32) -> u32 {
	start := (run.heap_next + 15) &~ 15
	if u64(start) + u64(size) > HEAP_SIZE do return 0
	run.heap_next = start + size
	return HEAP_BASE + start // the heap is fresh, so already zero
}

// The C runtime calls the constructors make. cdecl: the caller pops; each returns to the address on the stack.
@(private = "file")
answer_stub :: proc "c" (engine: ^unicorn.Engine, address: u64, size: u32, data: rawptr) {
	run := (^Exe_Run)(data)
	context = runtime.default_context()
	if address == STOP_ADDRESS do return
	index := int((address - STUB_BASE) / 16)
	if address % 16 != 0 || index >= len(run.imports) {
		stop_run(run, .Bad_Access, "")
		return
	}
	stack: u32
	unicorn.reg_read(engine, .ESP, &stack)
	arguments: [2]u32
	unicorn.mem_read(engine, u64(stack + 4), &arguments, size_of(arguments))
	result: u32
	switch run.imports[index] {
	case "??2@YAPAXI@Z", "malloc": // operator new, malloc
		result = allocate(run, arguments[0])
		if result == 0 {
			stop_run(run, .Out_Of_Heap, run.imports[index])
			return
		}
	case "??3@YAXPAX@Z", "free": // operator delete, free: the heap is not reused
	case:
		stop_run(run, .Unknown_Import, run.imports[index])
		return
	}
	back: u32
	unicorn.mem_read(engine, u64(stack), &back, 4)
	stack += 4
	unicorn.reg_write(engine, .EAX, &result)
	unicorn.reg_write(engine, .ESP, &stack)
	unicorn.reg_write(engine, .EIP, &back)
}

@(private = "file")
note_unmapped :: proc "c" (engine: ^unicorn.Engine, kind: i32, address: u64, size: i32, value: i64, data: rawptr) -> bool {
	(^Exe_Run)(data).unreached = u32(address)
	return false
}

@(private = "file")
stop_run :: proc(run: ^Exe_Run, failure: Exe_Error, import_name: string) {
	run.failure = failure
	run.failed_import = import_name
	unicorn.emu_stop(run.engine)
}

// Where a pattern ("6a ff ?? 64") occurs in the image, as addresses; ?? is any byte.
find_pattern :: proc(run: ^Exe_Run, pattern: string, allocator := context.allocator) -> []u32 {
	words := strings.fields(pattern, context.temp_allocator)
	found := make([dynamic]u32, allocator)
	outer: for start in 0 ..= len(run.image) - len(words) {
		for word, index in words {
			if word == "??" do continue
			value := u8(hex_digit(word[0]) << 4 | hex_digit(word[1]))
			if run.image[start + index] != value do continue outer
		}
		append(&found, run.base + u32(start))
	}
	return found[:]
}

@(private = "file")
hex_digit :: proc(character: u8) -> u8 {
	switch character {
	case '0' ..= '9':
		return character - '0'
	case 'a' ..= 'f':
		return character - 'a' + 10
	}
	return character - 'A' + 10
}

@(private = "file")
read16 :: proc(data: []u8, at: int) -> (u16, Exe_Error) {
	if at < 0 || at > len(data) - 2 do return 0, .Bad_Layout
	value, _ := endian.get_u16(data[at:], .Little)
	return value, .None
}

@(private = "file")
read32 :: proc(data: []u8, at: int) -> (u32, Exe_Error) {
	if at < 0 || at > len(data) - 4 do return 0, .Bad_Layout
	value, _ := endian.get_u32(data[at:], .Little)
	return value, .None
}

@(private = "file")
write32 :: proc(data: []u8, at: int, value: u32) -> Exe_Error {
	if at < 0 || at > len(data) - 4 do return .Bad_Layout
	endian.put_u32(data[at:], .Little, value)
	return .None
}

// a NUL ended name inside the image, at most 256 bytes
@(private = "file")
text_at :: proc(data: []u8, at: int) -> (string, Exe_Error) {
	if at < 0 || at >= len(data) do return "", .Bad_Layout
	rest := data[at:][:min(256, len(data) - at)]
	end := 0
	for end < len(rest) && rest[end] != 0 do end += 1
	if end == len(rest) do return "", .Bad_Layout
	return string(rest[:end]), .None
}

// The f32 a code operand points at: the operand is the absolute address of a constant in the image.
pool_f32 :: proc(run: ^Exe_Run, operand: u32) -> (value: f32, error: Exe_Error) {
	address := read32(run.image, int(operand) - int(run.base)) or_return
	bits := read32(run.image, int(address) - int(run.base)) or_return
	return transmute(f32)bits, .None
}

// The run's memory after it ran, where a constructor left blocks it built on the heap.
read_memory :: proc(run: ^Exe_Run, address: u32, size: u32, allocator := context.allocator) -> ([]u8, Exe_Error) {
	if size > HEAP_SIZE do return nil, .Too_Large
	block := make([]u8, size, allocator)
	if unicorn.mem_read(run.engine, u64(address), raw_data(block), u64(size)) != unicorn.OK do return nil, .Bad_Access
	return block, .None
}

// A 32 bit value in the code itself, as an instruction's immediate.
code_u32 :: proc(run: ^Exe_Run, address: u32) -> (u32, Exe_Error) {
	return read32(run.image, int(address) - int(run.base))
}
