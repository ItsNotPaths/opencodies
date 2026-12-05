// Binding for the vendored Unicorn 2.1.4, x86 only (download-deps.sh, build.sh). Only what the importer uses.
package unicorn

foreign import library {"../../vendor/unicorn/build/libunicorn.a", "system:pthread", "system:m"}

Engine :: struct {}
Hook :: distinct uintptr

Error :: distinct i32
OK :: Error(0)

ARCH_X86 :: 4
MODE_32 :: 4
PROT_ALL :: 7

HOOK_INTR :: 1 << 0
HOOK_CODE :: 1 << 2
HOOK_MEM_UNMAPPED :: 1 << 4 | 1 << 5 | 1 << 6
HOOK_INSN_INVALID :: 1 << 14

Register :: enum i32 {
	CS   = 11,
	DS   = 17,
	EAX  = 19,
	EBP  = 20,
	EBX  = 21,
	ECX  = 22,
	EDI  = 23,
	EDX  = 24,
	EIP  = 26,
	ESI  = 29,
	ESP  = 30,
	FS   = 32,
	SS   = 49,
	GDTR = 243,
}

// a descriptor table register
Table_Register :: struct {
	selector: u16,
	base:     u64,
	limit:    u32,
	flags:    u32,
}

Code_Hook :: #type proc "c" (engine: ^Engine, address: u64, size: u32, data: rawptr)
Memory_Hook :: #type proc "c" (engine: ^Engine, kind: i32, address: u64, size: i32, value: i64, data: rawptr) -> bool
Interrupt_Hook :: #type proc "c" (engine: ^Engine, number: u32, data: rawptr)

@(default_calling_convention = "c", link_prefix = "uc_")
foreign library {
	open :: proc(arch: i32, mode: i32, engine: ^^Engine) -> Error ---
	close :: proc(engine: ^Engine) -> Error ---
	strerror :: proc(code: Error) -> cstring ---
	mem_map :: proc(engine: ^Engine, address: u64, size: u64, permissions: u32) -> Error ---
	mem_write :: proc(engine: ^Engine, address: u64, bytes: rawptr, size: u64) -> Error ---
	mem_read :: proc(engine: ^Engine, address: u64, bytes: rawptr, size: u64) -> Error ---
	reg_write :: proc(engine: ^Engine, register: Register, value: rawptr) -> Error ---
	reg_read :: proc(engine: ^Engine, register: Register, value: rawptr) -> Error ---
	emu_start :: proc(engine: ^Engine, begin, until, timeout: u64, count: uint) -> Error ---
	emu_stop :: proc(engine: ^Engine) -> Error ---
	hook_add :: proc(engine: ^Engine, hook: ^Hook, kind: i32, callback: rawptr, data: rawptr, begin, end: u64, #c_vararg arguments: ..any) -> Error ---
	hook_del :: proc(engine: ^Engine, hook: Hook) -> Error ---
}
