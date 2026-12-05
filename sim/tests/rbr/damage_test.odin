package tests

import "core:testing"
import sim "../../rbr"

Damaged :: struct {
	engine:     sim.Engine_Health,
	drivetrain: sim.Drivetrain_Health,
	corners:    [sim.Corner]sim.Corner_Damage,
	hinges:     [sim.Hinged_Part]sim.Hinge_State,
	mounts:     [sim.Mounted_Part]sim.Mount_State,
}

sound_car :: proc() -> Damaged {
	return {engine = HEALTHY, drivetrain = SOUND_DRIVETRAIN}
}

targets_of :: proc(damaged: ^Damaged) -> sim.Damage_Targets {
	return {
		engine = &damaged.engine,
		drivetrain = &damaged.drivetrain,
		corners = &damaged.corners,
		hinges = &damaged.hinges,
		mounts = &damaged.mounts,
	}
}

// zone 6: the radiator and the brakes; zone 7: the starter; zone 8: the gears; zone 1: the body around it, reaching zone 6 at 0.5 and denting 2 and 3 a little
damage_table :: proc() -> ^sim.Damage_Table {
	table := new(sim.Damage_Table)
	table[6] = {
		entries = {0 = {effect = .Radiator_Hole, threshold = 2000, gain = 0.0002}, 1 = {effect = .Brakes, threshold = 3000}},
		entry_count = 2,
	}
	table[7] = {entries = {0 = {effect = .Starter, threshold = 100}}, entry_count = 1}
	table[8] = {entries = {0 = {effect = .Gears, threshold = 1000, gain = 0.0001}}, entry_count = 1}
	table[1] = {
		reaches = {0 = {zone = 6, weight = 0.5}},
		reach_count = 1,
		spreads = {0 = {zone = 2, weight = 0.2}, 1 = {zone = 3, weight = 0.1}},
		spread_count = 2,
		dent_scale = 0.0005,
		fire_share = 1,
	}
	return table
}

// One hit on a fresh damage state at a setting.
hit_at_setting :: proc(table: ^sim.Damage_Table, mode: sim.Damage_Mode, damaged: ^Damaged, part_zone, body_zone: u8, impulse: f32) -> sim.Damage_State {
	state := sim.rest_damage(mode)
	sim.report_hit(table^, &state, targets_of(damaged), part_zone, body_zone, impulse)
	return state
}

@(test)
damage_off_does_nothing :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	car := sound_car()
	state := hit_at_setting(table, .Off, &car, 6, 1, 50000)
	testing.expect_value(test, car, sound_car())
	testing.expect_value(test, state.dents[1], 0)
}

@(test)
hit_past_the_threshold_sets_off_the_part :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	car := sound_car()
	hit_at_setting(table, .Full, &car, 6, 0, 1500)
	testing.expect_value(test, car, sound_car())

	hit_at_setting(table, .Full, &car, 6, 0, 2500)
	testing.expect(test, car.engine.radiator_hole > 0 && car.engine.radiator_hole < 0.2)
	testing.expect(test, car.drivetrain.brakes)
	hit_at_setting(table, .Full, &car, 6, 0, 4000)
	testing.expect(test, !car.drivetrain.brakes)
}

@(test)
light_damage_spares_the_mechanicals :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	car := sound_car()
	hit_at_setting(table, .Light, &car, 6, 0, 50000)
	hit_at_setting(table, .Light, &car, 7, 0, 50000)
	testing.expect_value(test, car.engine.radiator_hole, 0)
	testing.expect(test, car.drivetrain.starter)
	testing.expect(test, !car.drivetrain.brakes)
}

@(test)
radiator_hole_has_a_most_per_setting :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	medium, full := sound_car(), sound_car()
	hit_at_setting(table, .Medium, &medium, 6, 0, 50000)
	hit_at_setting(table, .Full, &full, 6, 0, 50000)
	testing.expect_value(test, medium.engine.radiator_hole, 0.6)
	testing.expect_value(test, full.engine.radiator_hole, 0.9)
}

@(test)
body_zone_reaches_other_parts_and_dents_its_neighbours :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	car := sound_car()
	// half of 4900 reaches zone 6: past its radiator threshold, short of its brakes
	state := hit_at_setting(table, .Full, &car, 0, 1, 4900)
	testing.expect(test, car.engine.radiator_hole > 0)
	testing.expect(test, car.drivetrain.brakes)
	testing.expect_value(test, state.dents[1], 1)
	testing.expect(test, abs(state.dents[2] - 0.2 * 0.0005 * 4900) < 1e-6)
	testing.expect(test, abs(state.dents[3] - 0.1 * 0.0005 * 4900) < 1e-6)
}

@(test)
hard_hit_sets_the_engine_on_fire :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	medium, full := sound_car(), sound_car()
	hit_at_setting(table, .Medium, &medium, 0, 1, 20000)
	hit_at_setting(table, .Full, &full, 0, 1, 20000)
	testing.expect(test, medium.engine.cylinders[0].spark && medium.drivetrain.starter)
	for cylinder in full.engine.cylinders do testing.expect(test, !cylinder.spark)
	testing.expect(test, !full.drivetrain.starter)
}

@(test)
gears_wear_down_to_a_least_per_setting :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	medium, full := sound_car(), sound_car()
	hit_at_setting(table, .Medium, &medium, 8, 0, 50000)
	hit_at_setting(table, .Full, &full, 8, 0, 50000)
	testing.expect_value(test, medium.drivetrain.gears, 0.4)
	testing.expect_value(test, full.drivetrain.gears, 0)
}

// A hit on cells no part is painted in still runs the fire check, with zone 0's share.
@(test)
unpainted_hit_can_still_set_the_engine_on_fire :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	table[0].fire_share = 0.5
	glancing, hard := sound_car(), sound_car()
	hit_at_setting(table, .Full, &glancing, 0, 0, 20000)
	hit_at_setting(table, .Full, &hard, 0, 0, 23000)
	testing.expect(test, glancing.engine.cylinders[0].spark)
	for cylinder in hard.engine.cylinders do testing.expect(test, !cylinder.spark)
}

@(test)
engine_fire_puts_the_lamps_out :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	car := sound_car()
	testing.expect(test, !hit_at_setting(table, .Full, &car, 0, 1, 10000).lamps_dead)
	testing.expect(test, hit_at_setting(table, .Full, &car, 0, 1, 12000).lamps_dead)
}

// zone 20: the windscreen's left half and the rear window; zone 21: the left headlight
@(private = "file")
glass_table :: proc() -> ^sim.Damage_Table {
	table := new(sim.Damage_Table)
	table[20] = {
		entries = {
			0 = {effect = .Hard_Crack, threshold = 100, target = sim.Window_Crack{.Windscreen, {.Left = true, .Right = false}}},
			1 = {effect = .Crack, threshold = 10, target = sim.Window_Crack{.Rear, {.Left = true, .Right = true}}},
		},
		entry_count = 2,
	}
	table[21] = {entries = {0 = {effect = .Lamp_Break, threshold = 50, target = sim.Lamp.Light_Left_Front}}, entry_count = 1}
	return table
}

@(test)
hits_crack_windows_and_break_lamps :: proc(test: ^testing.T) {
	table := glass_table()
	defer free(table)
	car := sound_car()
	full := hit_at_setting(table, .Full, &car, 20, 0, 1000)
	testing.expect_value(test, full.cracks[.Windscreen], bit_set[sim.Crack_Half]{.Left})
	testing.expect_value(test, full.cracks[.Rear], bit_set[sim.Crack_Half]{.Left, .Right})
	testing.expect_value(test, full.cracks[.Left_Front], bit_set[sim.Crack_Half]{})
	// the windscreen cracks only to mechanical damage; light damage scales 1000 to 200, still past the rear's 10
	light := hit_at_setting(table, .Light, &car, 20, 0, 1000)
	testing.expect_value(test, light.cracks[.Windscreen], bit_set[sim.Crack_Half]{})
	testing.expect_value(test, light.cracks[.Rear], bit_set[sim.Crack_Half]{.Left, .Right})
	lamp := hit_at_setting(table, .Full, &car, 21, 0, 100)
	testing.expect_value(test, lamp.broken_lamps, bit_set[sim.Lamp]{.Light_Left_Front})
	glancing := hit_at_setting(table, .Full, &car, 21, 0, 40)
	testing.expect_value(test, glancing.broken_lamps, bit_set[sim.Lamp]{})
}
