// The files rbr-import writes and the loader reads: their forms, and the frame their glbs use.
package dataset

import sim "../sim"

// materials.forms: every surface the game defined, by the name the stages' surfaces.forms use.
Material_Table :: struct {
	materials: []Named_Material,
}
Named_Material :: struct {
	name:     string,
	material: sim.Material,
}

// stages/<stage>/surfaces.forms: the surface maps of each wetness and wear, as indexes into the stage's names.
// The last map of each set is all Undefined.
Stage_Surfaces :: struct {
	names: []string, // the game's surface names
	sets:  []Stage_Surface_Set,
}
Stage_Surface_Set :: struct {
	name:    string,
	wetness: Wetness,
	wear:    Wear,
	maps:    []Surface_Map,
}
Surface_Map :: struct {
	width, height: int,
	surfaces:      []u8, // into names, row by row
}
Wetness :: enum {
	Dry,
	Damp,
	Wet,
}
Wear :: enum {
	New,
	Normal,
	Worn,
}

// stages/<stage>/props.forms: where each interactive object (sign, flag, fence) stands, in glTF's frame. The host
// puts a node of props/<kind>.glb at each, and the physics moves it with the stage's .trk instance of that id.
Stage_Props :: struct {
	placements: []Prop_Placement,
}
Prop_Placement :: struct {
	id:        u32,
	kind:      string, // props/<kind>.glb
	transform: [16]f32, // column major, as a glTF node's matrix; scale included
}

// prop_bodies.forms: how each kind of stage prop moves, by the name the stages' prop_collision.forms give.
Prop_Body_Table :: struct {
	bodies: []Named_Prop_Body,
}
Named_Prop_Body :: struct {
	name: string,
	body: Prop_Body,
}
Prop_Body :: struct {
	motion:      Prop_Motion,
	wheels_pass: bool, // a wheel goes through it, as through a cone
}
Fixed_Prop :: struct {} // never moves: a tree, a post
Free_Prop :: struct {
	inverse_mass:    f32, // 1/kg
	inverse_inertia: [3]f32, // body frame diagonal, 1/(kg m2)
	sleep:           Maybe(Prop_Sleep),
}
Prop_Motion :: union {
	Fixed_Prop,
	Free_Prop,
}
// it sleeps once both speeds stay under these for the delay while it rests on something fixed
Prop_Sleep :: struct {
	delay:         f32, // s
	speed:         f32, // m/s
	angular_speed: f32, // rad/s
}

// stages/<stage>/prop_collision.forms: the stage's props as bodies, in the stage's frame (metres, Z up) as the sim
// takes it. Each shape is shared by its placements; a placement turns and scales it about its own origin.
Stage_Prop_Collision :: struct {
	shapes: []Prop_Shape,
}
Prop_Shape :: struct {
	name:       string, // the game's, to find it by
	body:       string, // into prop_bodies.forms
	solid:      Maybe(Solid_Part),
	soft:       Maybe(Soft_Volume),
	placements: []Prop_Body_Placement,
}
// what a hit meets: the convex hull of the corners
Solid_Part :: struct {
	surface: string, // materials.forms
	corners: [][3]f32,
}
// pushes the car out softly, never solid; nothing else meets it
Soft_Volume :: struct {
	shape:      Soft_Shape,
	asks_reset: bool, // the car touching it asks for a respawn: the spectator areas
}
Soft_Box :: struct {
	centre:     [3]f32,
	half_sizes: [3]f32,
}
Soft_Sphere :: struct {
	centre: [3]f32,
	radius: f32, // the placement's scale does not reach it, as in the original
}
Soft_Shape :: union {
	Soft_Box,
	Soft_Sphere,
}
Prop_Body_Placement :: struct {
	handle:   u32, // the props.forms placement of a prop that moves, by its id
	position: [3]f32,
	scale:    [3]f32,
	rotation: quaternion128,
}

// stages/<stage>/route.forms, in the stage's frame (metres, Z up) as the sim takes it.
Stage_Route :: struct {
	spline:      []sim.Route_Point,
	start:       Maybe(f32), // m along the spline
	finish:      Maybe(f32),
	splits:      []f32,
	brake_walls: []sim.Brake_Wall_Quad,
}

// The sim's frame (Z up, a car's front at -Y) and glTF's (Y up, a car's front at +Z): turned, not mirrored.
sim_to_gltf :: proc(position: [3]f32) -> [3]f32 {
	return {position.x, position.z, -position.y}
}

gltf_to_sim :: proc(position: [3]f32) -> [3]f32 {
	return {position.x, -position.z, position.y}
}
