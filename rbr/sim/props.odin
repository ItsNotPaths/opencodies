package sim

// (hole prop-bodies :tags (physics world) :sev missing-system :needs (car-hull level-load)) props that move: cones, signs, fences, logs, concrete pigs, as opencodies' world holds them (world_contacts.odin): each rests where the stage put it, static to the car, until a hit wakes it into a slot; awake it falls, meets the ground, the car and the other props, and sleeps again by its body's rule where it settled. The wheels ride on props as on the ground, all but cones and signs (the original's wheel dropped those hits). Not yet: a prop that falls off the level keeps its slot (the world has no lost rule); a hit on a prop that found no slot does no damage (the world's prop-hits). The original's own pass is archived at f4cc706

// How a kind of prop moves.
Prop_Body :: struct {
	body:        Body,
	sleep:       Maybe(Prop_Sleep),
	wheels_pass: bool, // a wheel goes through it, as through a cone
}

// It sleeps once both speeds stay under these for the delay while it rests on the ground.
Prop_Sleep :: struct {
	delay:         f32, // s
	speed:         f32, // m/s
	angular_speed: f32, // rad/s
}

// A prop's shape in its own frame, unscaled: a convex hull of one surface.
Prop_Shape :: struct {
	hull:     Hull,
	material: u8, // into Level.materials
}

// A prop where the stage puts it.
Level_Prop :: struct {
	shape:  int, // into Level.prop_shapes
	body:   int, // into Level.prop_bodies
	rest:   Body_Pose,
	scale:  [3]f32, // never mirrored
	handle: u32, // the render object that moves with it
}
