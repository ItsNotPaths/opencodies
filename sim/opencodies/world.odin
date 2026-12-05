// opencodies' world through its C ABI (vendor/opencodies, sim/src/world/exports.zig): the level, the props and the car's
// hull meet there. Every call checks its pointers and slots; false: nothing changed.
package opencodies

foreign import world_library "../../vendor/opencodies/sim/zig-out/lib/libsim.a"

World :: struct {}

// a body's pose and motion; axes are its rows in the world: left, back, up
State :: struct {
	position:         [3]f32,
	axes:             [3][3]f32,
	velocity:         [3]f32,
	angular_velocity: [3]f32, // world frame
}

// a car's controls; only the world's own D3 and DR1 cars read them
Input :: struct {
	steer:     f32,
	throttle:  f32,
	brake:     f32,
	gear:      i32,
	clutch:    f32,
	handbrake: bool,
}

// a convex shape's corners in the body frame
Piece :: struct {
	corners:      [^][3]f32,
	corner_count: u32,
}

Free_Body :: struct {
	mass:        f32, // kg
	inertia:     [3]f32, // body frame diagonal, kg m2
	margin:      f32, // m the shape reaches past its corners
	friction:    f32, // a contact's is the geometric mean of its two sides'
	softness:    f32, // N s/m, the normal impulse per m of depth a contact may give
	crush_speed: f32, // m/s closing past which it gives way and slides; infinite: rigid
	pieces:      [^]Piece,
	piece_count: u32,
}

Level_Triangle :: struct {
	corners: [3][3]f32,
	surface: u32, // into the surfaces given with it
}

Level_Surface :: struct {
	friction: f32,
	softness: f32, // N s/m; infinite: rigid
}

Settle :: enum u32 {
	Never = 0, // delay, speed and spin are not read
	After = 1,
}

// a kind of prop: its body, when a woken one sleeps again, and whether casts stand on it
Prop_Model :: struct {
	body:   Free_Body,
	settle: Settle,
	delay:  f32, // s
	speed:  f32, // m/s
	spin:   f32, // rad/s
	ground: bool, // false: the wheels go through it
}

Prop_Placement :: struct {
	model:    u32, // into the models given with it
	position: [3]f32,
	axes:     [3][3]f32,
}

Cast_On :: enum u32 {
	Level = 0, // index: the triangle, as given
	Slot  = 1,
	Prop  = 2, // a sleeping one
}

Cast :: struct {
	fraction: f32, // along the segment
	point:    [3]f32,
	normal:   [3]f32, // out of the face
	velocity: [3]f32, // the face's, at point
	on:       Cast_On,
	index:    u32,
}

// two slots the last step pushed apart; normal: the way out for first
Hit :: struct {
	first:   u32,
	second:  u32,
	impulse: f32, // N s
	speed:   f32, // m/s closing
	point:   [3]f32,
	normal:  [3]f32,
}

// a slot's body the last step pushed off the level; normal: the way out for it
Level_Hit :: struct {
	slot:    u32,
	impulse: f32, // N s
	speed:   f32, // m/s closing
	point:   [3]f32,
	normal:  [3]f32,
}

Kind :: enum u32 {
	Car   = 0,
	Free  = 1,
	Level = 2,
	Prop  = 3,
}

#assert(size_of(State) == 72 && size_of(Input) == 24 && size_of(Piece) == 16 && size_of(Free_Body) == 48)
#assert(size_of(Level_Triangle) == 40 && size_of(Prop_Model) == 72 && size_of(Prop_Placement) == 52)
#assert(size_of(Cast) == 48 && size_of(Hit) == 40 && size_of(Level_Hit) == 36)

@(default_calling_convention = "c")
foreign world_library {
	world_create :: proc(slot_count: u32) -> ^World ---
	world_destroy :: proc(world: ^World) ---
	world_set_triangles :: proc(world: ^World, triangles: [^]Level_Triangle, count: u32, surfaces: [^]Level_Surface, surface_count: u32) -> bool ---
	world_set_props :: proc(world: ^World, models: [^]Prop_Model, model_count: u32, placements: [^]Prop_Placement, count: u32) -> bool ---
	world_set_kinds_meet :: proc(world: ^World, first, second: Kind, meet: bool) -> bool ---
	world_add_hosted_car :: proc(world: ^World, slot: u32, body: ^Free_Body, pose: ^State) -> bool ---
	world_set_hosted_state :: proc(world: ^World, slot: u32, state: ^State) -> bool ---
	world_step :: proc(world: ^World, inputs: [^]Input, count: u32, step: f32) -> bool ---
	world_get_state :: proc(world: ^World, slot: u32, out: ^State) -> bool ---
	world_get_prop_state :: proc(world: ^World, index: u32, out: ^State) -> bool ---
	world_slot_prop :: proc(world: ^World, slot: u32, index: ^u32) -> bool ---
	world_cast_for_slot :: proc(world: ^World, slot: u32, from, to: ^[3]f32, out: ^Cast, found: ^bool) -> bool ---
	world_hits :: proc(world: ^World, out: [^]Hit, limit: u32, count: ^u32) -> bool ---
	world_level_hits :: proc(world: ^World, out: [^]Level_Hit, limit: u32, count: ^u32) -> bool ---
}
