// The frame scene (docs/scene.md): one block of plain data a presenter sends each frame. Offsets are from the start
// of the block. Fields are only added at the end of a struct; each *_size says how long the sender's struct is.
package scene

VERSION :: 1
NAME_LENGTH :: 64

Vector3 :: [3]f32
Quaternion :: [4]f32 // x, y, z, w, as glTF
Color :: [3]f32 // linear

Transform :: struct {
	translation: Vector3,
	rotation:    Quaternion,
	scale:       Vector3,
}

Camera :: struct {
	transform:              Transform, // looks down its -Z
	vertical_field_of_view: f32, // radians
	near_distance:          f32,
	far_distance:           f32,
}

Light_Kind :: enum u32 {
	Directional,
	Point,
	Spot,
}

Range_Kind :: enum u32 {
	Unlimited,
	Limited,
}

Light :: struct {
	kind:             Light_Kind,
	color:            Color,
	intensity:        f32, // lux for directional, candela for point and spot
	transform:        Transform, // shines down its -Z
	range_kind:       Range_Kind,
	range:            f32, // metres
	inner_cone_angle: f32, // spot, radians
	outer_cone_angle: f32,
}

Fog_Kind :: enum u32 {
	None,
	Linear,
}

Fog :: struct {
	kind:  Fog_Kind,
	color: Color,
	start: f32, // metres from the camera
	end:   f32,
}

Variant_Kind :: enum u32 {
	Asset_Default,
	Named, // KHR_materials_variants index
}

Pose_Kind :: enum u32 {
	Rest,
	Bones, // one Transform per joint of the glb's first skin, in joint order
}

Clip_Kind :: enum u32 {
	None,
	Playing,
}

Node_Class :: enum u32 {
	Gameplay,
	Scenery,
}

Node_Flag :: enum u32 {
	Billboard,
	No_Shadow,
	No_Blend, // this frame is a snap, not a move
}

Node_Flags :: bit_set[Node_Flag;u32]

Node :: struct {
	identifier:      [NAME_LENGTH]u8, // matches the node across frames; NUL padded
	asset:           u32,
	transform:       Transform,
	variant_kind:    Variant_Kind,
	variant:         u32,
	pose_kind:       Pose_Kind,
	bone_count:      u32,
	bone_offset:     u32,
	clip_kind:       Clip_Kind,
	clip:            u32, // glb animation index
	clip_time:       f32, // seconds
	override_count:  u32,
	override_offset: u32,
	flags:           Node_Flags,
	class:           Node_Class,
}

Visibility_Kind :: enum u32 {
	Asset_Default,
	Shown,
	Hidden,
}

Placement_Kind :: enum u32 {
	Asset_Default,
	Local, // the override's transform, under the part's glb parent
}

Part_Override :: struct {
	part:            [NAME_LENGTH]u8, // glb node name; NUL padded
	visibility_kind: Visibility_Kind,
	placement_kind:  Placement_Kind,
	transform:       Transform,
}

Scene :: struct {
	version:         u32,
	scene_size:      u32,
	light_size:      u32,
	node_size:       u32,
	override_size:   u32,
	transform_size:  u32,
	camera:          Camera,
	ambient:         Color,
	fog:             Fog,
	light_count:     u32,
	light_offset:    u32,
	node_count:      u32,
	node_offset:     u32,
	override_count:  u32,
	override_offset: u32,
	bone_count:      u32,
	bone_offset:     u32,
}

set_sizes :: proc(scene: ^Scene) {
	scene.version = VERSION
	scene.scene_size = size_of(Scene)
	scene.light_size = size_of(Light)
	scene.node_size = size_of(Node)
	scene.override_size = size_of(Part_Override)
	scene.transform_size = size_of(Transform)
}
