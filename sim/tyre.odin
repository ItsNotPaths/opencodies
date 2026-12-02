package sim

import "core:math"

// (hole tyre :tags (physics chassis) :sev unchecked :needs (math surface)) slip curve and combined slip ported; curve inputs from the contact, the two regimes, stick and slip, force, heat, wear, pressure and the soil model still to port; ledger: ledger/tyre.txt

// the axis every load curve is sampled on, N
TYRE_LOAD_AXIS :: [8]f32{0, 2000, 3000, 4000, 5000, 6000, 9000, 20000}

// The tyre as the car files give it.
Tyre :: struct {
	cornering_stiffness:   [8]f32, // N per rad, over load
	traction_stiffness:    [8]f32, // N per unit slip ratio, over load
	cornering_grip:        [8]f32, // factor on the surface friction, over load
	traction_grip:         [8]f32,
	cornering_peak_slip:   [8]f32, // rad, over load
	traction_peak_slip:    [8]f32, // slip ratio, over load
	reference_friction:    f32, // 1 in every shipped car
}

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

// The contact patch's motion, in the tyre's contact frame.
Tyre_Motion :: struct {
	lateral: f32, // m/s
	forward: f32, // m/s
	speed:   f32, // m/s, of the whole contact velocity
	spin:    f32, // rad/s, negative when rolling forward
	camber:  f32, // minus the sine of the camber angle
}

// What the contact patch holds this step.
Tyre_Contact :: struct {
	load:             f32, // N
	static_friction:  f32, // of the surface, after grip and sinking
	kinetic_friction: f32,
	stiffness_factor: f32, // from the tyre pressure
	sink:             f32, // m into soft ground
	patch_length:     f32, // m
	radius:           f32, // m, rolling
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
