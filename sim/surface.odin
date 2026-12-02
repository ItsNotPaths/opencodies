package sim

// (hole surface :tags (physics base) :sev missing-system :needs (math)) the rest of the material record: grip, soil, sinking, bumps, water, rolling resistance; fields are named once the wheel and tyre readings show how each is used. Level load maps surface codes to materials: an unknown code is a load error or an explicit stand-in, never a silent fallback; ledger: ledger/surface.txt

// What a surface does to a body that hits it. Slow values apply to gentle contact, fast values from 20 m/s of
// closing speed, blended between.
Material :: struct {
	impact_friction_slow: f32,
	impact_friction_fast: f32,
	response:             Material_Response,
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
