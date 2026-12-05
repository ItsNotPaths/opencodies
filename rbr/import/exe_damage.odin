package main

import sim "../sim"

DAMAGE_TABLES_PATTERN :: "56 57 c7 01 ?? ?? ?? ?? 8d 81 8c 00 00 00 be 40 00 00 00 33 d2 89 50 fc 89 10 05 88 00 00 00 4e"
DAMAGE_GROUPS_PATTERN :: "83 ec 08 53 55 56 57 8b f9 89 7c 24 10 8d 87 88 00 00 00 b9 40 00 00 00 eb 06 8d 9b 00 00 00 00"
DAMAGE_ADD_PATTERN :: "8b 81 80 00 00 00 83 f8 04 0f 83 ?? ?? ?? ?? 8b 54 24 04 83 fa 1d 0f 8d ?? ?? ?? ?? 83 fa 1c 53"
DAMAGE_TABLES_SIZE :: 0x4000
DAMAGE_GROUPS :: 64
DAMAGE_CODES :: 29

// The original's damage table, built by code: the zones with their defaults and graph, then each zone's group of
// entries. An entry names its effect by the function that applies it; the adding function's jump table gives
// each function's code.
extract_damage :: proc(run: ^Exe_Run, table: ^sim.Damage_Table, reader: ^Field_Reader) {
	codes := effect_codes(run, reader)
	if codes == nil do return
	this, error := new_block(run, DAMAGE_TABLES_SIZE)
	if error != .None {
		report(reader, "the damage tables: %v", error)
		return
	}
	for pattern in ([]string{DAMAGE_TABLES_PATTERN, DAMAGE_GROUPS_PATTERN}) {
		address, found := found_once(run, reader, pattern)
		if !found do return
		if run_error := run_method(run, address, this); run_error != .None {
			report(reader, "a damage builder: %v %s at %x reaching %x", run_error, run.failed_import, run.stopped_at, run.unreached)
			return
		}
	}
	block, read_error := read_memory(run, this, DAMAGE_TABLES_SIZE, context.temp_allocator)
	if read_error != .None {
		report(reader, "the damage tables: %v", read_error)
		return
	}
	for &zone, index in table[:DAMAGE_GROUPS] {
		group := 8 + 0x88 * index
		for slot in 0 ..< min(int(block_u32(block, group + 0x80)), 4) {
			at := group + 0x20 * slot
			code, known := codes[block_u32(block, at)]
			if !known {
				report(reader, "group %d: an entry with no code", index)
				continue
			}
			entry, modelled := damage_entry(reader, code, block_f32(block, at + 0x10), block_f32(block, at + 0x14), int(block_u32(block, at + 0x18)))
			if !modelled do continue
			zone.entries[zone.entry_count] = entry
			zone.entry_count += 1
		}
		record := 0x2208 + 0x58 * index
		zone.fire_share = block_f32(block, record)
		zone.dent_scale = block_f32(block, record + 8)
		zone.spread_count = zone_links(reader, block, record + 0x18, zone.spreads[:])
		zone.reach_count = zone_links(reader, block, record + 0x38, zone.reaches[:])
	}
	// zone 0 is the cells no part is painted in, and a hit that met no face; the original never set off its group or
	// dented it, but still ran its fire check and its reaches
	table[0].entry_count = 0
	table[0].dent_scale = 0
}

// What an entry's code does in the sim. Codes the sim does not model (the gearbox, a wheel's drive coming off, the
// lamp set no model has a mesh for, flags nothing read, empty ones) are left out; each entry drew a random scatter, so
// the ones kept may see different draws than in the original, with the same spread.
// The game kept a window's crack as flags it drew from: four for the windscreen, a half each by even and odd, and one
// for each other window, the rear one cracking whole. Its lamps came in sets by code, each naming the switch boxes
// light, brake or reverse with a side: the front set from lf, the others from lb.
@(private = "file")
damage_entry :: proc(reader: ^Field_Reader, code: int, threshold, gain: f32, index: int) -> (entry: sim.Damage_Entry, modelled: bool) {
	entry = {threshold = threshold, gain = gain}
	switch code {
	case 0:
		entry.effect = .Radiator_Hole
	case 1:
		entry.effect = .Gears
	case 3:
		entry.effect = .Intake_Leak
	case 25:
		entry.effect = .Oil_Line_Leak
	case 11:
		entry.effect = .Starter
	case 13:
		entry.effect = .Brakes
	case 14:
		entry.effect = .Oil_Pump
	case 15:
		entry.effect = .Coolant_Circuit
	case 16:
		entry.effect = .Clutch
	case 10:
		if index >= len(sim.Corner) do return entry, bad_index(reader, code, index)
		entry.effect, entry.target = .Corner_Side, sim.Corner(index)
	case 7, 8:
		if index >= len(sim.Hinged_Part) do return entry, bad_index(reader, code, index)
		part := sim.Hinged_Part(index)
		entry.target = part
		// the bonnet's latch gives only to mechanical damage
		entry.effect = code == 7 ? .Hinge : part == .Bonnet ? .Hard_Latch : .Latch
	case 27:
		if index >= len(sim.Mounted_Part) do return entry, bad_index(reader, code, index)
		entry.effect, entry.target = .Mount, sim.Mounted_Part(index)
	case 5:
		if index >= 4 do return entry, bad_index(reader, code, index)
		entry.effect, entry.target = .Hard_Crack, sim.Window_Crack{.Windscreen, {.Left = index % 2 == 0, .Right = index % 2 == 1}}
	case 6:
		if index >= len(sim.Window) - 1 do return entry, bad_index(reader, code, index)
		window := sim.Window(index + 1)
		entry.effect, entry.target = .Crack, sim.Window_Crack{window, {.Left = true, .Right = window == .Rear}}
	case 20, 21, 28, 22:
		if index >= 3 do return entry, bad_index(reader, code, index)
		lamps: [3]sim.Lamp
		switch code {
		case 20:
			lamps = {.Light_Left_Front, .Light_Right_Front, .Light_Left_Back}
		case 21:
			lamps = {.Light_Left_Back, .Light_Right_Back, .Light_Middle_Back}
		case 28:
			lamps = {.Brake_Left_Back, .Brake_Right_Back, .Brake_Middle_Back}
		case 22:
			lamps = {.Reverse_Left_Back, .Reverse_Right_Back, .Reverse_Middle_Back}
		}
		entry.effect, entry.target = .Lamp_Break, lamps[index]
	case:
		return entry, false
	}
	return entry, true
}

@(private = "file")
bad_index :: proc(reader: ^Field_Reader, code, index: int) -> bool {
	report(reader, "damage code %d names part %d", code, index)
	return false
}

// A zone's list of four {weight, id} slots, filled from the front; id 0 is an empty slot.
@(private = "file")
zone_links :: proc(reader: ^Field_Reader, block: []u8, at: int, links: []sim.Damage_Link) -> (count: int) {
	for slot in 0 ..< 4 {
		id := block_u32(block, at + 8 * slot + 4)
		if id == 0 do break
		if count == len(links) || id > 255 {
			report(reader, "a zone list past %d links, or zone %d", len(links), id)
			return
		}
		links[count] = {u8(id), block_f32(block, at + 8 * slot)}
		count += 1
	}
	return
}

// Function to code, from the adding function's jump table: case c sets the function with mov edx, imm32.
@(private = "file")
effect_codes :: proc(run: ^Exe_Run, reader: ^Field_Reader) -> map[u32]int {
	adder, found := found_once(run, reader, DAMAGE_ADD_PATTERN)
	if !found do return nil
	offset := int(adder - run.base)
	jump := -1
	for at in offset ..< min(offset + 0x100, len(run.image) - 7) {
		if run.image[at] == 0xff && run.image[at + 1] == 0x24 && run.image[at + 2] == 0x95 {
			jump = at
			break
		}
	}
	if jump < 0 {
		report(reader, "no jump table in the damage adder")
		return nil
	}
	table, error := code_u32(run, run.base + u32(jump) + 3)
	codes := make(map[u32]int, context.temp_allocator)
	for code in 0 ..< DAMAGE_CODES {
		target, target_error := code_u32(run, table + u32(4 * code))
		at := int(target) - int(run.base)
		if error != .None || target_error != .None || at < 0 || at + 5 > len(run.image) || run.image[at] != 0xba do continue
		function, _ := code_u32(run, target + 1)
		codes[function] = code
	}
	if len(codes) == 0 do report(reader, "the damage adder's jump table named no functions")
	return codes
}
