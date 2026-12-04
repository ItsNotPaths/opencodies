// The car sim: no files, no game values. The host hands it a car and a level as plain data.
package sim

// (hole car-dataset :tags (physics base) :sev unchecked) the car's values, which rbr-import writes and the loader reads; the fields follow the step. Engines are their own data files that a car names, held by value. The files carry comments where an imported value keeps an original oddity (the MG ZR's front diff never unlocked, so it imports as locked; it only slipped with one front wheel held by its brake). Control unit: shift points in rpm become rad/s, a 0 point becomes none. The damage table, the engine's values (all but its volumetric efficiency, turbo or not, and rev limit) and the tyres' heat masses are the same for every car and live only in the exe: the importer finds them in the player's exe by pattern. Tyres are their own file of seven types (tarmac, gravel dry, intermediate, wet; snow); the stage's pick goes on all four wheels. The hull and other body points import in the car frame, centred on the centre of gravity, shifted once; the original shifted the shared shape in place on each car's first step; ledger: ledger/dataset.txt
// One car, as its data files give it.
Car :: struct {
	body:              Body,
	drag_area:         f32, // m2, drag coefficient times frontal area
	front_anti_roll:   f32, // N/m, the front bar's stiffness
	rear_anti_roll:    f32,
	steering:          Steering,
	wheels:            [Corner]Wheel,
	drivetrain:        Drivetrain,
	control_unit:      Control_Unit,
	engine:            Engine, // its own file, which the car names
	damage:            Damage_Table,
	hinges:            [Hinged_Part]Hinge,
	mounts:            [Mounted_Part][3]f32, // m, car frame, from the centre of gravity
	centre_of_gravity: [3]f32, // m, in the vehicle frame the files and the model share: the car frame's origin. Only a host reads it, to place the model
	hull:              Hull, // the body's, in the car frame
}

Controls :: struct {
	steering:  f32, // -1 left .. 1 right
	throttle:  f32, // 0 .. 1
	brake:     f32,
	handbrake: f32,
	clutch:    f32,
	gear:      Gear_Change,
}

// The stage as plain data the host keeps.
Level :: struct {
	ground:       []Ground_Triangle,
	ground_grid:  Box_Grid, // build_ground_grid of ground
	surface_maps: []Surface_Map,
	materials:    []Material, // by the surface maps' cells
	route_spline: []Route_Point, // the road's centre line
	lines:        Stage_Lines,
	brake_walls:  []Brake_Wall_Quad,
	prop_shapes:  []Prop_Shape,
	prop_bodies:  []Prop_Body,
	props:        []Level_Prop, // the ones that move; fixed props are part of the ground
	prop_grid:    Box_Grid, // the props by their rest places
	soft_volumes: []Soft_Volume,
	soft_grid:    Box_Grid,
}

Sim :: struct {
	car:       Car,
	tyre:      Tyre, // the stage's pick, on all four wheels
	assists:   Assists,
	car_state: Car_State,
	level:     Level,
	props:     Prop_World, // start_props of the level
	contacts:  Contacts, // who meets the hull and moves the props: set_contacts
	world:     Maybe(World_Link), // start_world of the car and level, for the world's contacts
	clock: Stage_Clock,
	tick:  Tick,
	time:  f64, // s on the world clock
	shift: Gear_Change, // pressed, waiting for the next step to take it
}

// What the host hears from the sim; it decides what follows.
Barrier_Crossed :: struct {
	quad: int, // into Level.brake_walls, a wall the car's centre went out past
}
Penetration_Entered :: struct {
	quad: int, // into Level.brake_walls
}
Spectator_Area_Entered :: struct {
	volume: int, // into Level.soft_volumes
}
Event :: union {
	Barrier_Crossed,
	Penetration_Entered,
	Spectator_Area_Entered,
}

MOST_EVENTS :: 3 * MOST_STEPS // each step reports at most one of each
Events :: struct {
	list:  [MOST_EVENTS]Event,
	count: int,
}

report :: proc(events: ^Events, event: Event) {
	if events.count == MOST_EVENTS do return
	events.list[events.count] = event
	events.count += 1
}

STEP_TIME :: 0.007 // s, RBR's MaxTimeStep, about 143 steps a second
MOST_STEPS :: 20 // a longer frame drops the time past them; the original had no cap and could fall ever further behind
TICK_SLACK :: 0.0002 // s, a smaller carry is dropped

Tick :: struct {
	ahead: f64, // s stepped past the frame time so far; negative when behind
}

// Fixed steps for a frame of this many seconds, rounded to the nearest step; the difference carries to the next frame.
steps_for_frame :: proc(tick: ^Tick, frame_time: f64) -> int {
	if frame_time <= 0 do return 0
	count := int((frame_time + 0.5 * STEP_TIME - tick.ahead) / STEP_TIME)
	if count > MOST_STEPS {
		tick.ahead = 0
		return MOST_STEPS
	}
	tick.ahead += f64(count) * STEP_TIME - frame_time
	if abs(tick.ahead) < TICK_SLACK do tick.ahead = 0
	return count
}

// (hole car-step :tags (physics world) :sev missing-system :needs (car-dataset level-load car collision damage stage)) the car does not move. Order per step: every body's pre-step; forces for all (the wheels hand theirs to the car, which the original did one step late), then each body integrates and runs its units; collision every 4th step over 4 steps' time, rewinding the bodies to each contact's time, impulses, then contact springs and push out, then the latch; the stage tick and respawn waits every step. Outputs for the dashboard, sound and replay: engine speed, gear, road speed, boost, coolant temperature, oil level, brakes, battery volts, engine running, steering feedback, distance driven (speed times step; the original summed speed per step with no step), stage time; lamps follow from the controls; ledger: ledger/step.txt
step :: proc(sim: ^Sim, controls: Controls, delta_time: f32) -> (events: Events) {
	count := steps_for_frame(&sim.tick, f64(delta_time)) // once: a range bound is evaluated every pass
	// a shift is one press, not a held control: one step takes it, even from a frame too short for a step
	if _, kept := controls.gear.(Keep_Gear); !kept do sim.shift = controls.gear
	for _ in 0 ..< count {
		stepped := controls
		stepped.gear = sim.shift
		sim.shift = Keep_Gear{}
		step_once(sim, stepped, &events)
	}
	return
}

// One fixed step. The original's: the car, then the props, which it meets after its own pass against the ground. The
// world's: the car, with the world's solve of the ground and the props inside its step.
step_once :: proc(sim: ^Sim, controls: Controls, events: ^Events) {
	switch sim.contacts {
	case .Original:
		step_car(sim.car, sim.tyre, sim.level, sim.props, sim.assists, &sim.car_state, controls, STEP_TIME, events)
		if sim.car_state.steps % COLLISION_EVERY == 0 do collide_car_with_props(sim.car, sim.level, &sim.props, &sim.car_state)
		step_props(sim.level, &sim.props, STEP_TIME)
	case .World:
		step_car(sim.car, sim.tyre, sim.level, &sim.world.?, sim.assists, &sim.car_state, controls, STEP_TIME, events)
	}
	sim.time += STEP_TIME
}
