package sim

import "core:math/linalg"

// (hole soft-volumes :tags (physics world) :sev unchecked :needs (level-load prop-bodies)) the stage's soft boxes and spheres (snow walls, bushes, the spectator areas) against the car's probe box every step, at most 8 touches. A box pushes the car out along the line from its centre, up to SOFT_PUSH by the probe's half sizes and the overlap; a sphere has no weight, so no push; every touch also pushes from the touch toward the car's centre by its distance. A spectator area the car enters is reported and the host decides (the original froze the car and put it back on the road after 0.5 s). guess: the probe box is the hull's bounding box; a box touch is at the probe's centre and its fraction the overlap over the probe's width along the least axis; both forces act through the car's centre

SOFT_PUSH :: 5000 // N at full weight
SOFT_CENTRING :: 50 // N per m from the car's centre to the touch
SOFT_CENTRING_REACH :: 10 // m, farther counts as this
MOST_SOFT_TOUCHES :: 8 // per step

// A volume only the car meets, and only softly.
Soft_Volume :: struct {
	shape:      Soft_Shape,
	spectators: bool, // a spectator area: entering it is reported
}

Soft_Box :: struct {
	centre:     [3]f32, // world
	axes:       [3][3]f32, // unit, world
	half_sizes: [3]f32, // m along each axis
}
Soft_Sphere :: struct {
	centre: [3]f32,
	radius: f32,
}
Soft_Shape :: union #no_nil {
	Soft_Box,
	Soft_Sphere,
}

// The volume seen from above, as far as it reaches.
soft_volume_box :: proc(volume: Soft_Volume) -> [2][2]f32 {
	switch shape in volume.shape {
	case Soft_Box:
		reach := box_reach_from_above(shape)
		return {shape.centre.xy - reach, shape.centre.xy + reach}
	case Soft_Sphere:
		return {shape.centre.xy - shape.radius, shape.centre.xy + shape.radius}
	}
	return {}
}

// The push of the soft volumes the car's probe box touches; a spectator area it enters is reported.
soft_push :: proc(car: Car, level: Level, state: ^Car_State, events: ^Events) -> (force: [3]f32) {
	if len(level.soft_volumes) == 0 || len(car.hull.points) == 0 do return
	probe := probe_box(car.hull, pose_of(state.body))
	reach := box_reach_from_above(probe)
	search := [2][2]f32{probe.centre.xy - reach, probe.centre.xy + reach}
	grid := level.soft_grid
	first, last, overlaps := grid_cells(grid, search)
	entered: Maybe(int)
	in_spectator_area := false
	touches := 0
	cells: for row in first.y ..= last.y {
		if !overlaps do break
		for column in first.x ..= last.x {
			cell := row * grid.columns + column
			for entry in grid.entries[grid.starts[cell]:grid.starts[cell + 1]] {
				if touches == MOST_SOFT_TOUCHES do break cells
				volume := level.soft_volumes[entry]
				if !first_cell(grid, soft_volume_box(volume), first, row, column) do continue
				touch := soft_touch(probe, volume.shape) or_continue
				touches += 1
				force += clamp(0.5 * touch.weight, 0, 1) * SOFT_PUSH * touch.direction
				reach := touch.point - state.body.position
				distance := linalg.length(reach)
				if distance > 1e-4 do force -= SOFT_CENTRING * min(distance, SOFT_CENTRING_REACH) * clamp(5 * touch.fraction, 0, 1) * reach / distance
				if !volume.spectators do continue
				in_spectator_area = true
				if entered == nil do entered = int(entry)
			}
		}
	}
	if volume, has := entered.?; has && !state.in_spectator_area do report(events, Spectator_Area_Entered{volume})
	state.in_spectator_area = in_spectator_area
	return
}

// The hull's bounding box in the car frame, placed.
@(private = "file")
probe_box :: proc(hull: Hull, pose: Body_Pose) -> Soft_Box {
	low, high := hull.points[0], hull.points[0]
	for point in hull.points do low, high = linalg.min(low, point), linalg.max(high, point)
	return {
		centre = place(pose, 0.5 * (low + high)),
		axes = {
			linalg.quaternion_mul_vector3(pose.orientation, [3]f32{1, 0, 0}),
			linalg.quaternion_mul_vector3(pose.orientation, [3]f32{0, 1, 0}),
			linalg.quaternion_mul_vector3(pose.orientation, [3]f32{0, 0, 1}),
		},
		half_sizes = 0.5 * (high - low),
	}
}

@(private = "file")
Soft_Touch :: struct {
	point:     [3]f32, // world
	direction: [3]f32, // unit, the way out
	fraction:  f32, // how far in, 0 to 1
	weight:    f32, // of the push
}

@(private = "file")
soft_touch :: proc(probe: Soft_Box, shape: Soft_Shape) -> (touch: Soft_Touch, touches: bool) {
	switch volume in shape {
	case Soft_Box:
		touch.fraction = box_overlap(probe, volume) or_return
		touch.point = probe.centre
		touch.direction = unit_or_up(touch.point - volume.centre)
		touch.weight = 4 * probe.half_sizes.x * probe.half_sizes.y * probe.half_sizes.z * touch.fraction
	case Soft_Sphere:
		// in the probe's axes: the deepest axis gives the fraction, the farthest the touch on the probe's side
		farthest := 0
		at: [3]f32
		for axis, index in probe.axes {
			at[index] = linalg.dot(volume.centre - probe.centre, axis)
			room := probe.half_sizes[index] + volume.radius
			if abs(at[index]) >= room do return
			touch.fraction = max(touch.fraction, 1 - abs(at[index]) / room)
			if abs(at[index]) > abs(at[farthest]) do farthest = index
		}
		touch.point = probe.centre + (at[farthest] < 0 ? -1 : 1) * probe.half_sizes[farthest] * probe.axes[farthest]
		touch.direction = unit_or_up(touch.point - volume.centre)
	}
	return touch, true
}

@(private = "file")
unit_or_up :: proc(direction: [3]f32) -> [3]f32 {
	length := linalg.length(direction)
	return length > 1e-6 ? direction / length : {0, 0, 1}
}

// Separating axes: both boxes' faces, then the crossings of their axes unless two of them run parallel. The least
// overlap over the probe's width along it.
@(private = "file")
box_overlap :: proc(probe, other: Soft_Box) -> (fraction: f32, touches: bool) {
	least, width := max(f32), f32(0)
	try :: proc(probe, other: Soft_Box, axis: [3]f32, least, width: ^f32) -> (apart: bool) {
		probe_reach, other_reach := reach_along(probe, axis), reach_along(other, axis)
		overlap := probe_reach + other_reach - abs(linalg.dot(other.centre - probe.centre, axis))
		if overlap <= 0 do return true
		if overlap < least^ do least^, width^ = overlap, 2 * probe_reach
		return false
	}
	for axis in probe.axes do if try(probe, other, axis, &least, &width) do return
	for axis in other.axes do if try(probe, other, axis, &least, &width) do return
	parallel := false
	for one in probe.axes do for two in other.axes do parallel ||= abs(linalg.dot(one, two)) > 0.999999
	if !parallel {
		for one in probe.axes do for two in other.axes do if try(probe, other, linalg.normalize(linalg.cross(one, two)), &least, &width) do return
	}
	return clamp(least / width, 0, 1), true
}

@(private = "file")
reach_along :: proc(box: Soft_Box, axis: [3]f32) -> (reach: f32) {
	for direction, index in box.axes do reach += box.half_sizes[index] * abs(linalg.dot(direction, axis))
	return
}

@(private = "file")
box_reach_from_above :: proc(box: Soft_Box) -> (reach: [2]f32) {
	for direction, index in box.axes do reach += box.half_sizes[index] * linalg.abs(direction.xy)
	return
}
