// The car sim: no files, no game values. The host hands it a car and a level as plain data.
package sim

// (hole car-dataset :tags physics :sev missing-system) the car's values; the fields follow the step.
Car :: struct {}

Controls :: struct {
	steering:  f32, // -1 left .. 1 right
	throttle:  f32, // 0 .. 1
	brake:     f32,
	handbrake: f32,
	clutch:    f32,
	gear:      i32,
}

Sim :: struct {
	car: Car,
}

// (hole level-load :tags (physics level) :sev missing-system) no level; corners in metres, one surface code per triangle.
load_level :: proc(sim: ^Sim, corners: [][3][3]f32, codes: [][4]u8) -> bool {
	return false
}

// (hole car-step :tags physics :sev missing-system :needs (car-dataset level-load)) the car does not move.
step :: proc(sim: ^Sim, controls: Controls, delta_time: f32) {
}
