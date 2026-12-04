package sim

import "core:math"
import "core:math/linalg"

// (hole tyre :tags (physics chassis) :sev unchecked :needs (math surface)) ported in full; not yet checked against the original; ledger: ledger/tyre.txt

// the axis every load curve is sampled on, N
TYRE_LOAD_AXIS :: [8]f32{0, 2000, 3000, 4000, 5000, 6000, 9000, 20000}

// The tyre as the car files give it.
// The seven tyres a stage picks from: dry, intermediate or wet on tarmac and gravel, one for snow.
Tyre_Type :: enum {
	Tarmac_Dry,
	Tarmac_Intermediate,
	Tarmac_Wet,
	Gravel_Dry,
	Gravel_Intermediate,
	Gravel_Wet,
	Snow,
}

Tyre_Set :: [Tyre_Type]Tyre

Tyre :: struct {
	cornering_stiffness:   [8]f32, // N per rad, over load
	traction_stiffness:    [8]f32, // N per unit slip ratio, over load
	cornering_grip:        [8]f32, // factor on the surface friction, over load
	traction_grip:         [8]f32,
	cornering_peak_slip:   [8]f32, // rad, over load
	traction_peak_slip:    [8]f32, // slip ratio, over load
	reference_friction:    f32, // 1 in every shipped car
	lateral_stiffness:     f32, // N/m, the carcass holding the patch sideways
	torsional_stiffness:   f32, // N m/rad, the carcass holding the patch from turning about the axle
	pressure_stiffness:    [4]f32, // factor on both carcass stiffnesses and the slip stiffness, over pressure
	rubber_grip:           [8]f32, // factor on grip, over rubber temperature
	rubber_wear:           [8]f32, // wear rate, over rubber temperature
	surface_grip:          [Surface_Kind]f32, // the tyre's grip on each kind of surface, dry
	wet_slope:             [Surface_Kind]f32, // change in grip per unit of wetness away from what the tyre is for
	worn_grip:             [Surface_Kind]f32, // grip of a fully worn tread, as a factor
	wetness_design:        f32, // 0 dry tyre, 1 full wet
	worn_wet_grip:         f32, // grip of a fully worn tread on a wet road, as a factor
	tread_width:           f32, // m
	carcass_radius:        f32, // m
	carcass_width:         f32, // m
	carcass_thickness:     f32, // m
	tread_depth:           f32, // m, new
	tread_coverage:        f32, // share of the patch that is tread, the rest groove
	tread_elasticity:      f32, // Pa
	vertical_stiffness:    f32, // N/m, the carcass's own, besides the air
	pressure_ratio:        f32, // share of the air pressure the patch carries
	full_deflection:       f32, // m of sideways patch deflection that counts as full, for the plough
	hub_offset:            f32, // m the hub sits out along the axle from the strut's hub point
	// m, the same 0.315 for every tyre in the original, apart from the patch's own radius; the importer fills it
	rolling_radius:        f32,
	tread_rubber:          Thermal_Mass, // one of the eight tread zones
	carcass:               Thermal_Mass,
	rim:                   Thermal_Mass,
}

// a lump the tyre's heat model moves heat in and out of
Thermal_Mass :: struct {
	mass:          f32, // kg
	specific_heat: f32, // J/(kg K)
	coupling:      f32, // how well it passes heat on, as a factor
}

TYRE_TEMPERATURE_AXIS :: [8]f32{273, 323, 353, 383, 403, 418, 453, 523} // K
TYRE_PRESSURE_AXIS :: [4]f32{0, 150000, 300000, 500000} // Pa
CONTACT_PRESSURE_AXIS :: [6]f32{50000, 80000, 100000, 130000, 150000, 200000} // Pa
// how fast a hot tread loses heat to the road, by how hard it presses on it
ROAD_COOLING :: [6]f32{0.5, 0.8, 0.93, 1.05, 1.1, 1.2}
// (hole world-tunables :tags (physics world) :sev tune :needs (level-load)) move to the stage's weather
ROAD_TEMPERATURE :: 303.0 // K; the air is cooler, a road in the sun warmer
AIR_TEMPERATURE :: 298.15 // K

// One direction of the tyre's slip curve at the current load.
Slip_Curve :: struct {
	stiffness:  f32, // N per unit slip
	peak_grip:  f32, // friction coefficient at the peak
	slide_grip: f32, // friction coefficient once sliding
	peak_slip:  f32,
	end_slip:   f32, // where the falloff reaches slide grip
}

// how the falloff past the peak eases from peak grip to slide grip, over 0 to 1 of the way to the end slip
FALLOFF :: [11]f32{1, 0.99, 0.96, 0.87, 0.7, 0.5, 0.35, 0.2, 0.1, 0.05, 0}

Curve_Point :: struct {
	grip:      f32, // friction coefficient
	trail:     f32, // share of the half patch length the force acts behind the centre
	slip_used: f32, // 0 to 1 up to the peak, 1 to 2 in the falloff, 2 sliding
}

// The grip at one slip. trail_start and trail_peak are the trail at zero slip and at the peak.
sample_slip_curve :: proc(curve: Slip_Curve, slip, load, trail_start, trail_peak: f32) -> Curve_Point {
	// the start slope, in units of peak grip per peak slip, is held to 1.2 to 3.6. Past 3 the cubic rises a
	// little over the peak before it settles, as in the original.
	least := 1.2 * curve.peak_grip * load / curve.stiffness
	peak_slip := clamp(curve.peak_slip, least, 3 * least)
	if slip < peak_slip {
		along := slip / peak_slip
		slope := peak_slip / (curve.peak_grip * load) * curve.stiffness
		shape := ((3 - 2 * slope) + (slope - 2) * along) * along * along + slope * along
		return {grip = shape * curve.peak_grip, trail = (1 - along) * trail_start + along * trail_peak, slip_used = along}
	}
	if slip < curve.end_slip {
		past := (slip - peak_slip) / (curve.end_slip - peak_slip)
		falloff := sample_uniform(FALLOFF, past)
		grip := (curve.peak_grip - curve.slide_grip) * falloff + curve.slide_grip
		return {grip = grip, trail = falloff * trail_peak, slip_used = 1 + past}
	}
	return {grip = curve.slide_grip, trail = 0, slip_used = 2}
}

// a table over 0 to 1 at even steps, lerped between them
@(private = "file")
sample_uniform :: proc(table: [$Count]f32, position: f32) -> f32 {
	scaled := position * (Count - 1)
	index := min(int(scaled), Count - 2)
	fraction := scaled - f32(index)
	return fraction * table[index + 1] + (1 - fraction) * table[index]
}

// The tyre's contact frame: forward along the road under the wheel, lateral across it.
Tyre_Frame :: struct {
	lateral:        [3]f32,
	forward:        [3]f32,
	normal:         [3]f32,
	camber:         f32, // minus the sine of the camber angle
	camber_cosine:  f32,
}

// The frame from the ground normal and the wheel's axle; none when the wheel lies on its side.
contact_frame :: proc(normal, axle: [3]f32) -> (frame: Tyre_Frame, upright: bool) {
	forward := linalg.cross(normal, axle)
	length := linalg.length(forward)
	if length <= 0.1 do return
	frame.forward = forward / length
	frame.lateral = linalg.cross(frame.forward, normal)
	frame.normal = normal
	frame.camber = -linalg.dot(normal, axle)
	frame.camber_cosine = linalg.dot(frame.lateral, axle)
	return frame, true
}

// The contact patch's motion, in the tyre's contact frame.
Tyre_Motion :: struct {
	lateral:    f32, // m/s
	forward:    f32, // m/s
	speed:      f32, // m/s, along the road
	spin:       f32, // rad/s, negative when rolling forward
	camber:     f32, // minus the sine of the camber angle
	axle_speed: f32, // m/s, along the axle
}

tyre_motion :: proc(frame: Tyre_Frame, velocity, axle: [3]f32, spin: f32) -> Tyre_Motion {
	lateral := linalg.dot(frame.lateral, velocity)
	forward := linalg.dot(frame.forward, velocity)
	return {
		lateral = lateral,
		forward = forward,
		speed = math.sqrt(forward * forward + lateral * lateral),
		spin = spin,
		camber = frame.camber,
		axle_speed = linalg.dot(axle, velocity),
	}
}

// What the contact patch holds this step.
Tyre_Contact :: struct {
	load:             f32, // N
	static_friction:  f32, // of the surface, after grip and sinking
	kinetic_friction: f32,
	stiffness_factor: f32, // from the tyre pressure
	sink:             f32, // m into soft ground
	patch_length:       f32, // m
	plough:             f32, // N, soil pushed aside by a tyre sliding sideways through it
	radius:             f32, // m, rolling
	hub_height:         f32, // m above the ground
	rolling_resistance: f32, // of the surface
	water:              f32, // of the surface, 0 dry to 1
	pressure:           f32, // Pa, the tread on the road
	tread_area:         f32, // m2 of tread on the road
	zone:               int, // which of the eight tread zones touches, by wheel angle
}

// The two directions' slip curves at this contact.
Tyre_Grip :: struct {
	lateral: Slip_Curve,
	forward: Slip_Curve,
}

// The slide grip of each direction is shared out by how the patch slides; the peak grip is not. The forward slide
// grip uses the cornering curve, as in the original: sliding rubber grips about the same any way it slides.
grip_at_load :: proc(tyre: Tyre, contact: Tyre_Contact, motion: Tyre_Motion) -> Tyre_Grip {
	sideways_share, forward_share := slip_shares(motion, contact.radius)
	cornering := sample_curve(TYRE_LOAD_AXIS, tyre.cornering_grip, contact.load)
	traction := sample_curve(TYRE_LOAD_AXIS, tyre.traction_grip, contact.load)
	static := contact.static_friction * tyre.reference_friction
	kinetic := contact.kinetic_friction * tyre.reference_friction
	lateral_peak_slip := sample_curve(TYRE_LOAD_AXIS, tyre.cornering_peak_slip, contact.load)
	forward_peak_slip := sample_curve(TYRE_LOAD_AXIS, tyre.traction_peak_slip, contact.load)
	return {
		lateral = {
			stiffness = sample_curve(TYRE_LOAD_AXIS, tyre.cornering_stiffness, contact.load) * contact.stiffness_factor,
			peak_grip = cornering * static,
			slide_grip = cornering * kinetic * sideways_share,
			peak_slip = lateral_peak_slip,
			end_slip = min(3 * lateral_peak_slip, 1),
		},
		forward = {
			stiffness = sample_curve(TYRE_LOAD_AXIS, tyre.traction_stiffness, contact.load) * contact.stiffness_factor,
			peak_grip = traction * static,
			slide_grip = cornering * kinetic * forward_share,
			peak_slip = forward_peak_slip,
			end_slip = min(3 * forward_peak_slip, 1),
		},
	}
}

// how the patch's slip velocity splits between sideways and forward; even when it barely slips
@(private = "file")
slip_shares :: proc(motion: Tyre_Motion, radius: f32) -> (sideways, forward: f32) {
	slide_forward := motion.forward + radius * motion.spin
	length := math.sqrt(motion.lateral * motion.lateral + slide_forward * slide_forward)
	if length <= 0.001 do return 1, 1
	return abs(motion.lateral) / length, abs(slide_forward) / length
}

Tyre_Slip :: struct {
	force:     [2]f32, // N, lateral and forward
	trail:     f32, // m, behind the patch centre
	slip_used: [2]f32, // lateral and forward, as Curve_Point.slip_used
}

// The slip model: forces from slip angle and slip ratio on the two slip curves, sharing one friction circle.
// Runs only once the patch moves at 1 m/s or more, so speed is never 0 here.
slip_forces :: proc(grip: Tyre_Grip, contact: Tyre_Contact, motion: Tyre_Motion) -> Tyre_Slip {
	lateral, forward := grip.lateral, grip.forward
	slip_angle := clamp(motion.lateral / motion.speed - 0.1 * motion.camber, -1, 1)
	slip_ratio: f32 = 0
	if abs(motion.forward) > 0.001 do slip_ratio = -contact.radius * motion.spin / motion.forward - 1
	travel: f32 = motion.forward < 0 ? -1 : 1

	// braking falls off to slide grip at a locked wheel, whatever the curve's own end slip
	braking_end: f32 = 1
	forward_end := slip_ratio < 0 ? braking_end : forward.end_slip

	// each direction's slip, as a share of the way to its peak and end, shares one circle: the further one
	// direction slips, the less peak the other keeps and the sooner it peaks
	used_sideways := slip_used(abs(slip_angle), lateral.peak_slip, lateral.end_slip)
	used_forward := slip_used(abs(slip_ratio), forward.peak_slip, forward_end)
	combined := math.sqrt(used_sideways * used_sideways + used_forward * used_forward)
	if combined > 0.01 {
		share_sideways, share_forward := used_sideways / combined, used_forward / combined
		lateral.peak_grip = max(lateral.peak_grip * share_sideways, lateral.slide_grip)
		lateral.peak_slip = lateral.end_slip - (lateral.end_slip - lateral.peak_slip) * share_sideways
		forward.peak_grip = max(forward.peak_grip * share_forward, forward.slide_grip)
		forward.peak_slip = forward.end_slip - (forward.end_slip - forward.peak_slip) * share_forward
	}
	forward.end_slip = forward_end

	// sinking into soft ground moves the force back and flattens the trail: full at 3 cm
	soft := clamp(contact.sink * 33.333336, 0, 1)
	trail_start := 0.33333334 - 0.083333336 * soft
	trail_peak := 0.05 - 0.15 * soft

	sideways := sample_slip_curve(lateral, abs(slip_angle), contact.load, trail_start, trail_peak)
	ahead := sample_slip_curve(forward, abs(slip_ratio), contact.load, trail_start, trail_peak)
	return {
		force = {-side_of(slip_angle) * sideways.grip * contact.load, side_of(slip_ratio) * ahead.grip * travel * contact.load},
		trail = 0.5 * contact.patch_length * sideways.trail,
		slip_used = {sideways.slip_used, ahead.slip_used},
	}
}

@(private = "file")
slip_used :: proc(slip, peak_slip, end_slip: f32) -> f32 {
	if slip < peak_slip do return slip / peak_slip
	if slip < end_slip do return 1 + (slip - peak_slip) / (end_slip - peak_slip)
	return 2
}

@(private = "file")
side_of :: proc(value: f32) -> f32 {
	return value < 0 ? -1 : 1
}

// What the tyre keeps between steps.
Tyre_State :: struct {
	deflection:          [2]f32, // the patch held by the carcass: m sideways, rad about the axle
	sliding:             bool, // the stopped patch has broken away
	in_contact:          bool, // touched the ground last step
	held_forward:        [3]f32, // the road direction a stopped tyre keeps
	tread_temperature:   [8]f32, // K, one per zone around the tyre
	carcass_temperature: f32, // K
	rim_temperature:     f32, // K
	wear:                [8]f32, // 0 new to 1 bald, one per zone
	air:                 Gas, // the air inside: its pressure sets the stiffness
	cooling_turn:        u32, // which zone cools this step, in turn
	soil_bottomed:       bool, // the soil under the tread is pressed down to the hard ground; kept as the next step's guess
	floor_on_soil:       bool, // the groove floor between the tread blocks presses on the soil too
}

// What the tyre gives the wheel, in its contact frame.
Tyre_Output :: struct {
	force:        [3]f32, // N: lateral, forward, normal
	torque:       [3]f32, // N m: about lateral, forward, normal
	spin_torque:    f32, // N m on the wheel's spin: the patch's twist and rolling resistance
	rolling_torque: f32, // N m, the rolling resistance part of it
	hold_torque:    f32, // N m the standing patch resists the wheel turning with, for the drivetrain's brakes
	slip_used:      f32, // largest of the slip shares, 0 to 2, for wear
	thrown_soil:    f32, // m2/s the spinning tread throws up out of soft ground, which dirties the car
}

// N m of hold per N of load on a standing patch
PATCH_HOLD :: 0.1

// The patch's forces this step. Below 1 m/s the static model holds the car, above 2 m/s the slip model drives it,
// blended between.
tyre_forces :: proc(tyre: Tyre, state: ^Tyre_State, frame: Tyre_Frame, motion: Tyre_Motion, contact: Tyre_Contact, step: f32) -> Tyre_Output {
	slipping := clamp(motion.speed - 1, 0, 1)
	holding := 1 - slipping
	lateral_stiffness := tyre.lateral_stiffness * contact.stiffness_factor
	ease := clamp((motion.speed - 10) / 10, 0, 1)
	torsional_stiffness := tyre.torsional_stiffness * contact.stiffness_factor * (0.9 * ease + 0.1)
	spin_slip := -motion.forward / contact.radius - motion.spin

	// the patch is carried along the axle, rolls back off a cambered wheel, and twists by the spin slip
	camber_radius: f32 = abs(frame.camber) < 1e-4 ? 1e7 : contact.hub_height / frame.camber
	roll_off := (1 - math.cos(motion.forward / camber_radius * step)) * camber_radius
	state.deflection.x += motion.axle_speed * step - roll_off * (1 - frame.camber_cosine)
	state.deflection.y -= spin_slip * step

	slip_target, held_target: [2]f32
	slip_used, held_used: f32
	trail: f32
	if slipping > 0 {
		slip := slip_forces(grip_at_load(tyre, contact, motion), contact, motion)
		slip_target.x = limit_deflection(contact.plough + slip.force.x, frame.camber_cosine * lateral_stiffness, state.deflection.x)
		slip_target.y = limit_deflection(contact.radius * slip.force.y, torsional_stiffness, state.deflection.y)
		slip_used = max(slip.slip_used.x, slip.slip_used.y)
		trail = slip.trail
	}
	if holding > 0 {
		held_target, held_used = stick_or_slip(state, contact, lateral_stiffness, torsional_stiffness)
	} else {
		state.sliding = false
	}
	state.deflection = holding * held_target + slipping * slip_target

	lateral := -state.deflection.x * lateral_stiffness * frame.camber_cosine
	twist := -state.deflection.y * torsional_stiffness
	forward := twist / contact.radius
	if holding > 0 {
		if sign_of(lateral) == sign_of(motion.lateral) {
			lateral *= clamp(1 - 5 * spin_slip * spin_slip, 0.6, 1) * holding + slipping
		}
		if sign_of(twist) != sign_of(spin_slip) {
			ease_off := 1 / (1 + 10 * abs(spin_slip)) * holding + slipping
			forward *= ease_off
			twist *= ease_off
		}
	}
	yaw := hold_heading(state, frame, motion, contact, holding, step)
	about_normal := sign_of(motion.forward) * trail * slipping * lateral - slipping * state.deflection.x * forward + yaw
	rolling := -0.5 * contact.patch_length * contact.rolling_resistance * contact.load * slipping * sign_of(motion.spin)
	state.in_contact = true
	return {
		force = {lateral, forward, contact.load},
		torque = {twist, -contact.radius * frame.camber_cosine * lateral + contact.radius * frame.camber * contact.load, about_normal},
		spin_torque = twist + rolling,
		rolling_torque = rolling,
		hold_torque = PATCH_HOLD * contact.load * holding,
		slip_used = slipping * slip_used + holding * held_used,
	}
}

// A tyre off the ground lets its patch go.
lift_tyre :: proc(state: ^Tyre_State) {
	state.deflection = 0
	state.in_contact = false
}

// The slip force the patch's spring may carry: kept while its pull is no stronger and the same way, trimmed to
// the force when it pulls harder, let go when it pulls the other way.
@(private = "file")
limit_deflection :: proc(force, stiffness, deflection: f32) -> f32 {
	pull := -stiffness * deflection
	if force <= 0 {
		if force <= pull do return pull > 0 ? 0 : deflection
	} else {
		if force >= pull do return pull >= 0 ? deflection : 0
	}
	return stiffness > 0.001 ? -force / stiffness : 0
}

// The stopped patch is a spring: it sticks until it pulls harder than load times static grip, then slides at
// kinetic grip until it pulls less than that. The original had the two limits the other way round, so between
// them the patch could change state every step.
@(private = "file")
stick_or_slip :: proc(state: ^Tyre_State, contact: Tyre_Contact, lateral_stiffness, torsional_stiffness: f32) -> (target: [2]f32, slip_used: f32) {
	pull := [2]f32{-lateral_stiffness * state.deflection.x, -torsional_stiffness * state.deflection.y / contact.radius}
	size := pull.x * pull.x + pull.y * pull.y
	limit := contact.load * (state.sliding ? contact.kinetic_friction : contact.static_friction)
	if size <= limit * limit {
		state.sliding = false
		return state.deflection, 0
	}
	scale: f32 = 0
	if size > 1e-5 && contact.load > 0.001 do scale = min(contact.load * contact.kinetic_friction / math.sqrt(size), 1)
	state.sliding = true
	return state.deflection * scale, 2
}

// A stopped tyre keeps the road direction it had, and twists back to it with a yaw torque, up to what the load
// and grip allow. Moving lets it go. The original only let go of a twist one way; both ways here.
@(private = "file")
hold_heading :: proc(state: ^Tyre_State, frame: Tyre_Frame, motion: Tyre_Motion, contact: Tyre_Contact, holding, step: f32) -> f32 {
	if holding == 0 || !state.in_contact {
		state.held_forward = frame.forward
		return 0
	}
	off_road := linalg.dot(state.held_forward, frame.normal)
	if abs(off_road) > 0.005 {
		state.held_forward -= frame.normal * off_road
		length := linalg.length(state.held_forward)
		if length <= 0.1 {
			state.held_forward = frame.forward
			return 0
		}
		state.held_forward /= length
	}
	twist := linalg.dot(frame.lateral, state.held_forward)
	limit := clamp(contact.load * contact.kinetic_friction * 2.222e-5, 0, 0.3) * holding
	let_go := (clamp(abs(motion.speed), 0.3, 100) - 0.3) * step
	moved := false
	if let_go > 0 && twist != 0 {
		twist = abs(twist) <= let_go ? 0 : twist - sign_of(twist) * let_go
		moved = true
	}
	if abs(twist) > limit {
		twist = sign_of(twist) * limit
		moved = true
	}
	if moved do state.held_forward = frame.forward * math.sqrt(1 - twist * twist) + frame.lateral * twist
	return -900 * twist
}

@(private = "file")
sign_of :: proc(value: f32) -> f32 {
	if value > 0 do return 1
	if value < 0 do return -1
	return 0
}

// The tyre's grip on one kind of surface: wetness away from what the tyre is made for and tread wear take some away.
surface_grip :: proc(tyre: Tyre, kind: Surface_Kind, water, wear: f32) -> f32 {
	grip := tyre.surface_grip[kind] + tyre.wet_slope[kind] * abs(tyre.wetness_design - water)
	return grip * ((tyre.worn_grip[kind] - 1) * wear + 1)
}

// How much of the surface's grip the rubber gives at its temperature, mostly the touching zone's; a worn tread
// gives less on a wet road. Static and kinetic grip each take this once: the original took it twice on static
// grip and never on kinetic, so a cold tyre lost peak grip squared and slid as well as a warm one.
rubber_grip :: proc(tyre: Tyre, state: Tyre_State, zone: int, water: f32) -> f32 {
	tread := sample_curve(TYRE_TEMPERATURE_AXIS, tyre.rubber_grip, state.tread_temperature[zone])
	carcass := sample_curve(TYRE_TEMPERATURE_AXIS, tyre.rubber_grip, state.carcass_temperature)
	grip := 0.6 * tread + 0.4 * carcass
	if water > 0 do grip *= (tyre.worn_wet_grip - 1) * water * state.wear[zone] + 1
	return grip
}

// the air pressure's factor on the tyre's stiffnesses
pressure_stiffness :: proc(tyre: Tyre, state: Tyre_State) -> f32 {
	return sample_curve(TYRE_PRESSURE_AXIS, tyre.pressure_stiffness, state.air.pressure)
}

// The work of slipping heats the touching tread zone, the carcass and the rim; the tread loses heat to the road
// and wears while it slides past its peak.
heat_and_wear :: proc(tyre: Tyre, state: ^Tyre_State, motion: Tyre_Motion, contact: Tyre_Contact, output: Tyre_Output, step: f32) {
	slip_speed := motion.forward + contact.radius * motion.spin
	zone := contact.zone
	tread := state.tread_temperature[zone]

	// wear only past the peak and while sliding faster than 0.63 m/s; on the temperature before this step's heat
	sliding := motion.lateral * motion.lateral + slip_speed * slip_speed
	if sliding > 0.4 {
		rate := contact.pressure * clamp(output.slip_used - 1, 0, 1) * sample_curve(TYRE_TEMPERATURE_AXIS, tyre.rubber_wear, tread)
		state.wear[zone] = min(state.wear[zone] + rate * math.sqrt(sliding) * step * 1.8e-8, 1)
	}

	power := abs(motion.lateral * output.force.x) + abs(output.force.y * slip_speed) + 0.5 * abs(output.rolling_torque * motion.spin)
	energy := power * step
	patch := 0.7 * energy
	to_carcass := 0.1 * patch
	// a hot or wet tread passes less of its heat on; the rest goes into the road
	wet := 3 * contact.water
	hot := clamp(((state.carcass_temperature + tread) * 0.5 - 273.15 - 60) * 0.0125, 0, 1)
	kept := 1 / ((wet + 2) / tyre.tread_rubber.coupling + 1)
	road_cooling := (wet + 1) * (hot * 4500 + 1500) * sample_curve(CONTACT_PRESSURE_AXIS, ROAD_COOLING, contact.pressure)
	to_road := (tread - ROAD_TEMPERATURE) * road_cooling * contact.tread_area

	tread_heat := (1 - 0.6 * hot) * kept * (patch - to_carcass) + 0.2 * to_carcass - to_road * step
	add_heat(&state.tread_temperature[zone], tyre.tread_rubber, tread_heat)
	add_heat(&state.carcass_temperature, tyre.carcass, 0.8 * to_carcass + 0.6 * (energy - patch))
	add_heat(&state.rim_temperature, tyre.rim, 0.4 * (energy - patch))
}

// Every step, touching or not: the rim warms the carcass, the air inside and the air outside; one tread zone in
// turn trades heat with the carcass and cools in the air, eight steps' worth at once.
cool_tyre :: proc(tyre: Tyre, state: ^Tyre_State, speed, step: f32) {
	side_area := tyre.tread_width * tyre.carcass_radius * 2 * math.PI
	to_carcass := (state.rim_temperature - state.carcass_temperature) * 100 * tyre.carcass.coupling * side_area
	to_inside := (state.rim_temperature - state.air.temperature) * 30 * 0.54
	to_outside := (state.rim_temperature - AIR_TEMPERATURE) * 20 * 0.54
	add_heat(&state.carcass_temperature, tyre.carcass, to_carcass * step)
	add_heat(&state.rim_temperature, tyre.rim, (-to_carcass - to_inside - to_outside) * step)
	// a fixed heat capacity of about a kilogram of air, as in the original. Its tyre holds 1.57 litres, about 4 g of
	// air at running pressure: heated by its true capacity it would climb hundreds of kelvin a second, so this
	// stands in for a tyre sized volume of air
	heat_gas(&state.air, to_inside * step, 742.857, AIR_GAS_CONSTANT)

	zone := state.cooling_turn & 7
	turn_step := 8 * step
	tread := state.tread_temperature[zone]
	breeze := min(speed * 0.1, 1) * 0.5 + 1
	to_air := (tread - AIR_TEMPERATURE) * breeze * 30 * 0.0562
	from_carcass := (state.carcass_temperature - tread) * 1000 * tyre.tread_rubber.coupling * 0.0562
	add_heat(&state.tread_temperature[zone], tyre.tread_rubber, (from_carcass - to_air) * turn_step)
	add_heat(&state.carcass_temperature, tyre.carcass, -from_carcass * turn_step)
	state.cooling_turn += 1
}

@(private = "file")
add_heat :: proc(temperature: ^f32, lump: Thermal_Mass, heat: f32) {
	temperature^ += heat / (lump.mass * lump.specific_heat)
}

// What the wheel knows where the tyre meets the ground.
Tyre_Touch :: struct {
	normal:      [3]f32, // of the ground
	axle:        [3]f32,
	velocity:    [3]f32, // m/s, of the contact point
	spin:        f32, // rad/s
	hub_height:  f32, // m above the ground
	wheel_angle: f32, // rad, within one turn either way
}

// which of the eight tread zones touches the road, by the wheel's turn
tread_zone :: proc(wheel_angle: f32) -> int {
	return int((wheel_angle + 20 * math.PI) * (4 / math.PI)) & 7
}

// One step of the tyre on the ground, in the original's order: contact patch and load, the motion, the plough,
// grip from the ground and the rubber's temperature, then the forces, heat and wear. A tyre off the ground lets its
// patch go and gives nothing.
update_tyre :: proc(tyre: Tyre, state: ^Tyre_State, ground: Ground, touch: Tyre_Touch, step: f32) -> (output: Tyre_Output, touching: bool) {
	frame, upright := contact_frame(touch.normal, touch.axle)
	zone := tread_zone(touch.wheel_angle)
	patch, pressed := contact_patch(tyre, state, ground, touch.hub_height, zone)
	if !upright || !pressed {
		lift_tyre(state)
		return
	}
	motion := tyre_motion(frame, touch.velocity, touch.axle, touch.spin)

	// soil pushed aside: across the patch while the carcass stands straight, more into the load as it leans over
	deflected := min(1, abs(state.deflection.x) / tyre.full_deflection)
	plough := -motion.lateral * ground.soil_density * abs(motion.lateral) * patch.length * patch.sink
	into_load := 1 - (1 - deflected) * frame.camber_cosine
	load := patch.load + abs(plough) * into_load

	// grip from the soil's top when barely sunk, the hard ground when sunk through; the rubber's temperature
	// then scales both once
	// the original left the share unclamped, past 1 or under 0 after a forced fourth solve
	through: f32 = patch.on_soil ? clamp(patch.sink / ground.soil_thickness, 0, 1) : 1
	grip := rubber_grip(tyre, state^, zone, ground.water)
	contact := Tyre_Contact {
		load               = load,
		static_friction    = (ground.soil_static_friction * (1 - through) + ground.static_friction * through) * grip,
		kinetic_friction   = (ground.soil_kinetic_friction * (1 - through) + ground.kinetic_friction * through) * grip,
		stiffness_factor   = pressure_stiffness(tyre, state^),
		sink               = patch.sink,
		patch_length       = patch.length,
		plough             = (1 - into_load) * plough,
		radius             = tyre.rolling_radius,
		hub_height         = touch.hub_height,
		rolling_resistance = ground.rolling_resistance,
		water              = ground.water,
		pressure           = (abs(plough) * into_load + patch.tread_force) / patch.tread_area,
		tread_area         = patch.tread_area,
		zone               = zone,
	}
	output = tyre_forces(tyre, state, frame, motion, contact, step)
	heat_and_wear(tyre, state, motion, contact, output, step)
	// only while the tread runs against the ground's way: wheelspin, not braking; the width the tread has sunk, the
	// groove floor's sink where the tread does not cover
	slip_speed := motion.forward + contact.radius * motion.spin
	if slip_speed * motion.forward < 0 {
		width := ((patch.sink - patch.floor_sink) * tyre.tread_coverage + patch.floor_sink) * tyre.carcass_width
		output.thrown_soil = abs(slip_speed) * width
	}
	return output, true
}

// The patch the tyre presses on the ground, and how the compression shares out between the carcass, the tread
// rubber and the soil.
Tyre_Patch :: struct {
	load:        f32, // N, the carcass force
	tread_force: f32, // N, through the tread rubber
	sink:        f32, // m, the soil under the tread
	floor_sink:  f32, // m, the soil under the groove floor
	length:      f32, // m
	tread_area:  f32, // m2
	on_soil:     bool, // soft ground, where the soil cases apply
}

contact_patch :: proc(tyre: Tyre, state: ^Tyre_State, ground: Ground, hub_height: f32, zone: int) -> (patch: Tyre_Patch, pressed: bool) {
	tread_left := (1 - state.wear[zone]) * tyre.tread_depth
	outer := tyre.carcass_radius + tread_left
	compression := outer - hub_height
	if compression < 1e-4 do return
	half := math.sqrt((2 * outer - compression) * compression)
	area := 2 * half * tyre.carcass_width
	patch.length = 2 * half
	patch.tread_area = tyre.tread_coverage * area

	// the carcass is an air spring whose force grows with the patch: a quadratic in its deflection, fitted to the
	// patch's half length and slope at full compression. The first term of the linear part carries an extra
	// factor of the compression, so it does not share units with the second (the fit asks for hub / half there).
	// Kept as read: the cars' vertical stiffness was tuned against it, and the fit as meant is about a third
	// stiffer.
	carried := tyre.pressure_ratio * state.air.pressure * tyre.carcass_width * 2
	bend := (compression * hub_height / half - half) / (compression * compression)
	carcass := Carcass {
		square = bend * carried,
		linear = (compression * hub_height / half - 2 * bend * compression) * carried + tyre.vertical_stiffness,
	}
	rubber := tyre.tread_elasticity * patch.tread_area / (tyre.carcass_thickness + tread_left)

	soft := ground.sink_factor > 1e-10 && ground.soil_thickness > 0 && area / ground.sink_factor < 5e6
	if !soft {
		deflection := smaller_root(carcass.square, carcass.linear + rubber, rubber * compression)
		patch.load = carcass_force(carcass, deflection)
		patch.tread_force = patch.load
		state.soil_bottomed, state.floor_on_soil = true, false
		return patch, true
	}
	patch.on_soil = true
	sink_patch(&patch, state, carcass, rubber, ground, area, compression, compression - tread_left)
	return patch, true
}

@(private = "file")
Carcass :: struct {
	square: f32, // N/m2, negative
	linear: f32, // N/m
}

@(private = "file")
carcass_force :: proc(carcass: Carcass, deflection: f32) -> f32 {
	return (carcass.square * deflection + carcass.linear) * deflection
}

// the smaller root of square x^2 + linear x - constant = 0; square is negative. A case with no real root solves
// to the turning point, where the original took the root of a negative number.
@(private = "file")
smaller_root :: proc(square, linear, constant: f32) -> f32 {
	half := 0.5 * linear / square
	return -half - math.sqrt(max(half * half + constant / square, 0))
}

// The four soil cases: the soil under the tread gives way or is pressed through to the hard ground, and the
// groove floor is clear of the soil or presses on it too. The last step's case is tried first; a case whose
// assumption fails hands over to the case its result points to, at most four solves a step, the fourth kept
// whatever it gives, as in the original.
@(private = "file")
sink_patch :: proc(patch: ^Tyre_Patch, state: ^Tyre_State, carcass: Carcass, rubber: f32, ground: Ground, area, compression, floor_depth: f32) {
	thickness := ground.soil_thickness
	tread_soil := patch.tread_area / ground.sink_factor
	floor_soil := (area - patch.tread_area) / ground.sink_factor
	in_series := 1 / (1 / tread_soil + 1 / rubber)
	bottomed, floor_down := state.soil_bottomed, state.floor_on_soil
	for solve in 1 ..= 4 {
		floor_linear := floor_down ? floor_soil : 0
		floor_constant := floor_down ? floor_soil * floor_depth : 0
		deflection: f32
		holds: bool
		next_bottomed, next_floor_down: bool
		if bottomed {
			deflection = smaller_root(carcass.square, carcass.linear + rubber + floor_linear, rubber * (compression - thickness) + floor_constant)
			patch.tread_force = rubber * (compression - thickness - deflection)
			patch.sink = thickness
			next_bottomed = patch.tread_force > -1e-5
		} else {
			deflection = smaller_root(carcass.square, carcass.linear + in_series + floor_linear, in_series * compression + floor_constant)
			patch.tread_force = in_series * (compression - deflection)
			patch.sink = compression - deflection - patch.tread_force / rubber
			next_bottomed = patch.sink - thickness > 1e-5
		}
		floor_gap := floor_depth - deflection
		next_floor_down = floor_down ? floor_gap > -1e-5 : floor_gap > 1e-5
		holds = next_bottomed == bottomed && next_floor_down == floor_down
		if holds || solve == 4 {
			patch.floor_sink = floor_down ? floor_gap : 0
			patch.load = floor_down ? carcass_force(carcass, deflection) : patch.tread_force
			state.soil_bottomed, state.floor_on_soil = bottomed, floor_down
			return
		}
		bottomed, floor_down = next_bottomed, next_floor_down
	}
}
