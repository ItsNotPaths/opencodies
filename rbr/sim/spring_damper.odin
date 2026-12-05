package sim

// (hole spring-damper :tags (physics chassis) :sev unchecked :needs (math)) spring, helper spring, rubbers, damping and damper wear, ported; not yet checked against the original; ledger: ledger/spring_damper.txt

// One corner's spring and damper. Travel grows toward extension; speed is positive when extending.
Spring_Damper :: struct {
	spring_length:         f32, // m
	spring_stiffness:      f32, // N/m
	helper_minimum_length: f32, // m
	helper_length:         f32, // m
	helper_stiffness:      f32, // N/m
	platform_height:       f32, // m; the rubbers are measured from the strut platform, the springs are not
	inner_bump_rubber:     f32, // m, compressed past this the bump rubber pushes
	outer_bump_rubber:     f32, // m, extended past this the droop stop pulls
	bump_rubber_stiffness: f32, // N/m
	droop_stiffness:       f32, // N/m
	rubber_damping:        f32, // N s/m
	bump_damping:          f32, // N s/m, compressing
	rebound_damping:       f32, // N s/m, extending
	fast_bump:             Maybe(Fast_Damping),
	fast_rebound:          Maybe(Fast_Damping),
}

// above break_speed the damper changes to this slope, with no jump in force
Fast_Damping :: struct {
	break_speed: f32, // m/s
	damping:     f32, // N s/m
}

// how worn the damper is, 0 new to 1 worn out; only a repair brings it back
Damper_Wear :: f32

// The suspension's push on the wheel along the strut: force, plus damping applied as -damping * speed, which
// the wheel integrates implicitly. bump_load is what wears the damper.
Suspension_Force :: struct {
	force:     f32, // N
	damping:   f32, // N s/m
	bump_load: f32, // N, rubber push plus damper force
}

suspension_force :: proc(setup: Spring_Damper, wear: Damper_Wear, travel, speed: f32) -> Suspension_Force {
	// the main spring, until the helper spring's preload is the stiffer: then both in series
	spring := setup.spring_stiffness * (setup.spring_length - (travel - setup.helper_minimum_length))
	helper_preload := (setup.helper_length - setup.helper_minimum_length) * setup.helper_stiffness
	if helper_preload > spring {
		series := setup.spring_stiffness * setup.helper_stiffness / (setup.spring_stiffness + setup.helper_stiffness)
		spring = series * (setup.helper_length + setup.spring_length - travel)
	}

	// the rubbers: going in they damp at 0.3, coming out at full, never more than their own push
	platform := travel + setup.platform_height
	rubber, rubber_damping: f32
	if platform < setup.inner_bump_rubber {
		rubber = (setup.inner_bump_rubber - platform) * setup.bump_rubber_stiffness
		rubber_damping = speed < 0 ? 0.3 * setup.rubber_damping : min(setup.rubber_damping, rubber / speed)
	} else if platform > setup.outer_bump_rubber {
		rubber = (setup.outer_bump_rubber - platform) * setup.droop_stiffness
		rubber_damping = speed > 0 ? 0.3 * setup.rubber_damping : setup.rubber_damping
		if speed < 0 && setup.rubber_damping * speed <= rubber do rubber_damping = rubber / speed
	}

	bump, rebound, fast_bump := damped_rates(setup, wear)
	damping := speed < 0 ? bump : rebound
	knee: f32
	if speed < 0 {
		if fast, has := setup.fast_bump.?; has && speed < -fast.break_speed {
			knee = (fast_bump - bump) * -fast.break_speed
			damping = fast_bump
		}
	} else if fast, has := setup.fast_rebound.?; has && speed > fast.break_speed {
		knee = (fast.damping - rebound) * fast.break_speed
		damping = fast.damping
	}

	return {
		force = spring + rubber + knee,
		damping = damping + rubber_damping,
		bump_load = max(rubber, 0) + knee - damping * speed,
	}
}

// damping after wear: slow bump loses most, at least 400 N s/m stays. Fast rebound does not wear, as in the
// original; no car sets it.
damped_rates :: proc(setup: Spring_Damper, wear: Damper_Wear) -> (bump, rebound, fast_bump: f32) {
	bump = max((1 - 0.7 * wear) * setup.bump_damping, 400)
	rebound = (1 - 0.3 * wear) * setup.rebound_damping
	if fast, has := setup.fast_bump.?; has do fast_bump = (1 - 0.8 * wear) * fast.damping
	return
}

// Bottoming out past 27 kN, scaled by the damage setting's sensitivity, wears the damper for good, once per step.
// The original scaled the load for the test but not for the amount, so at sensitivity 0.5 the first hard hit
// wore the damper out at once; both use the scaled load here.
wear_damper :: proc(wear: ^Damper_Wear, bump_load, sensitivity: f32) {
	load := sensitivity * bump_load
	if load <= 27000 do return
	excess := (load - 27000) / 18000
	wear^ = clamp(wear^ + excess * excess, 0, 1)
}
