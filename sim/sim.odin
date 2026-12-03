// The car sim: no files, no game values. The host hands it a car and a level as plain data.
package sim

// (hole car-dataset :tags (physics base) :sev missing-system) the car's values; the fields follow the step. Engines are their own data files that a car names, held by value. The files carry comments where an imported value keeps an original oddity (the MG ZR's front diff never unlocked, so it imports as locked; it only slipped with one front wheel held by its brake). Control unit: shift points in rpm become rad/s, a 0 point becomes none. The hull and other body points import in the car frame, centred on the centre of gravity, shifted once; the original shifted the shared shape in place on each car's first step; ledger: ledger/dataset.txt
Car :: struct {}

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
	driveline:   []Driveline_Point, // the route spline the road follows
	lines:       Stage_Lines,
	brake_walls: []Brake_Wall_Quad,
}

Sim :: struct {
	car:   Car,
	level: Level,
	clock: Stage_Clock,
}

// (hole level-load :tags (physics level) :sev missing-system) no level; corners in metres, one surface code per triangle. A reset box (box id 200 in the original) asks for a respawn. The driveline has at least 2 points, the stage at most 16 splits; brake walls come as a flat list of quads, the original's 2D box tree only decided which of two overlapping quads won.
load_level :: proc(sim: ^Sim, corners: [][3][3]f32, codes: [][4]u8) -> bool {
	return false
}

// (hole car-step :tags (physics world) :sev missing-system :needs (car-dataset level-load car collision damage stage)) the car does not move: fixed tick, step order, collision passes. Outputs for the dashboard, sound and replay: engine speed, gear, road speed, boost, coolant temperature, oil level, brakes, battery volts, engine running, steering feedback, distance driven (speed times step; the original summed speed per step with no step), stage time; lamps follow from the controls; ledger: ledger/step.txt
step :: proc(sim: ^Sim, controls: Controls, delta_time: f32) {
}
