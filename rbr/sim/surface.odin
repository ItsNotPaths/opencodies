package sim

import "core:math"

// (hole surface :tags (physics base) :sev unchecked :needs (math)) the material record, bumps and the ground a tyre sees; ported, not yet checked against the original. Level load maps surface codes to materials: an unknown code is a load error or an explicit stand-in, never a silent fallback; ledger: ledger/surface.txt

// One surface type, as the level's surface codes name them.
Material :: struct {
	kind:                  Surface_Kind,
	ground_offset:         f32, // m, the hard ground above the polygon; below it when negative
	static_friction:       f32, // hard ground
	kinetic_friction:      f32,
	soil_static_friction:  f32, // on the soil's top
	soil_kinetic_friction: f32,
	sink_factor:           f32, // m of sink per Pa of pressure
	soil_density:          f32, // kg/m3
	soil_thickness:        f32, // m of soft soil over the hard ground
	bumps:                 Maybe(Bumps),
	water:                 f32, // 0 dry to 1
	rolling_resistance:    f32,
	impact_friction_slow:  f32, // what a hit body meets: slow values for gentle contact, fast from 20 m/s of
	impact_friction_fast:  f32, // closing speed, blended between
	response:              Material_Response,
}

Material_Response :: union #no_nil {
	Bounce,
	Give,
}

// a solid surface: hits bounce off it
Bounce :: struct {
	restitution_slow: f32,
	restitution_fast: f32,
}

// a surface the car passes through, such as brush: a soft spring holds it back, it never bounces it. The
// original kept these two values in the restitution fields and told the cases apart by a flag.
Give :: struct {
	stiffness:   f32, // N/m
	force_limit: f32, // N
}

// The ground is not only its polygons: each surface lays a fixed field of sine bumps over the world, a few
// millimetres on tarmac up to 2 cm on grass. The original called the wavelength BumpFrequency and took 0 for
// no bumps.
Bumps :: struct {
	amplitude:  f32, // m
	wavelength: f32, // m
}

// the bumps' height at a horizontal position; fixed in the world, so every machine sees the same ground
bump_height :: proc(bumps: Bumps, position: [2]f32) -> f32 {
	wave := 2 * math.PI / bumps.wavelength
	return bumps.amplitude * (math.sin(wave * position.y) + math.sin(wave * position.x))
}

// what a surface is, for the tyre's per-kind grip, wetness and wear numbers
Surface_Kind :: enum u8 {
	Rough,
	Gravel,
	Tarmac,
	Snow,
	Dirt,
	Grass,
}

// What the ground under a tyre gives it, once the wheel has blended the two surfaces it touches.
Ground :: struct {
	static_friction:       f32, // hard ground
	kinetic_friction:      f32,
	soil_static_friction:  f32, // on the soil's top
	soil_kinetic_friction: f32,
	sink_factor:           f32, // m of sink per Pa of pressure; next to none on hard ground
	soil_thickness:        f32, // m of soft soil over the hard ground
	soil_density:          f32, // kg/m3
	water:                 f32, // 0 dry to 1
	rolling_resistance:    f32,
}
