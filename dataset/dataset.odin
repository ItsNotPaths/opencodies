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
