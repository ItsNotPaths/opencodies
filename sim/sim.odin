// The car sim: no files, no game values. The host hands it a car and a level as plain data.
package sim

// (hole car-dataset :tags (physics base) :sev unchecked) the car's values, which rbr-import writes and the loader reads; the fields follow the step. Engines are their own data files that a car names, held by value. The files carry comments where an imported value keeps an original oddity (the MG ZR's front diff never unlocked, so it imports as locked; it only slipped with one front wheel held by its brake). Control unit: shift points in rpm become rad/s, a 0 point becomes none. The damage table, the engine's values (all but its volumetric efficiency, turbo or not, and rev limit) and the tyres' heat masses are the same for every car and live only in the exe: the importer finds them in the player's exe by pattern. Tyres are their own file of seven types (tarmac, gravel dry, intermediate, wet; snow); the stage's pick goes on all four wheels. The hull and other body points import in the car frame, centred on the centre of gravity, shifted once; the original shifted the shared shape in place on each car's first step; ledger: ledger/dataset.txt
// One car, as its data files give it.
Car :: struct {
	body:            Body,
	drag_area:       f32, // m2, drag coefficient times frontal area
	front_anti_roll: f32, // N/m, the front bar's stiffness
	rear_anti_roll:  f32,
	steering:        Steering,
	wheels:          [Corner]Wheel,
	drivetrain:      Drivetrain,
	control_unit:    Control_Unit,
	engine:          Engine, // its own file, which the car names
	damage:          Damage_Table,
	hinges:          [Hinged_Part]Hinge,
	mounts:          [Mounted_Part][3]f32, // m, car frame, from the centre of gravity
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
	ground_grid:  Ground_Grid, // build_ground_grid of ground
	surface_maps: []Surface_Map,
	materials:    []Material, // by the surface maps' cells
	route_spline: []Route_Point, // the road's centre line
	lines:        Stage_Lines,
	brake_walls:  []Brake_Wall_Quad,
}

Sim :: struct {
	car:       Car,
	tyre:      Tyre, // the stage's pick, on all four wheels
	assists:   Assists,
	car_state: Car_State,
	level:     Level,
	clock: Stage_Clock,
	tick:  Tick,
	time:  f64, // s on the world clock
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

// (hole level-load :tags (physics level) :sev missing-system) the host builds the level: stages/<stage>/collision.glb, plain triangles with a material each, and the route, lines and brake wall quads beside it; a flat area stands in. A reset box (box id 200 in the original) asks for a respawn. The route spline has at least 2 points, the stage at most 16 splits; brake walls come as a flat list of quads, the original's 2D box tree only decided which of two overlapping quads won.

// (hole car-step :tags (physics world) :sev missing-system :needs (car-dataset level-load car collision damage stage)) the car does not move. Order per step: every body's pre-step; forces for all (the wheels hand theirs to the car, which the original did one step late), then each body integrates and runs its units; collision every 4th step over 4 steps' time, rewinding the bodies to each contact's time, impulses, then contact springs and push out, then the latch; the stage tick and respawn waits every step. Outputs for the dashboard, sound and replay: engine speed, gear, road speed, boost, coolant temperature, oil level, brakes, battery volts, engine running, steering feedback, distance driven (speed times step; the original summed speed per step with no step), stage time; lamps follow from the controls; ledger: ledger/step.txt
step :: proc(sim: ^Sim, controls: Controls, delta_time: f32) {
	for _ in 0 ..< steps_for_frame(&sim.tick, f64(delta_time)) {
		step_car(sim.car, sim.tyre, sim.level, sim.assists, &sim.car_state, controls, STEP_TIME)
		sim.time += STEP_TIME
	}
}
