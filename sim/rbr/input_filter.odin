package sim

import "core:math"
import "core:math/linalg"

// (hole input-filter-import :tags (physics vehicle) :sev tune :needs (car-dataset)) the importer writes these from the install's PC_InputFilter.ini; the hosts hold the defaults until then
// The game's shaping of a pad or keyboard before the car sees it; a wheel goes straight through.
Steering_Filter :: struct {
	parabolic:  bool, // guess: sign kept, input squared, before the speed fade
	speed_fade: f32, // share of lock taken away at fade_speed and above
	fade_speed: f32, // m/s
	rates:      Maybe(Steering_Rates),
}

Steering_Rates :: struct {
	rise: f32, // per s, away from centre
	fall: f32, // per s, back toward centre
}

STICK_FILTER :: Steering_Filter{parabolic = true, speed_fade = 0.5, fade_speed = 27}
BUTTON_FILTER :: Steering_Filter{speed_fade = 0.5, fade_speed = 27, rates = Steering_Rates{rise = 3, fall = 5}}

// m/s, the forward speed the fade reads: nothing when reversing, and less the more the car slides, nothing past 60 degrees
filter_speed :: proc(body: Body_State) -> f32 {
	local := linalg.quaternion_mul_vector3(linalg.quaternion_inverse(body.orientation), body.velocity)
	level := [3]f32{local.x, local.y, 0}
	length := linalg.length(level)
	if length <= 0.01 do return 0
	direction := level / length
	if direction.y >= 0 do return 0 // forward is -y
	slide := clamp(abs(direction.x) / math.sin(f32(math.PI / 3)), 0, 1)
	return linalg.length(body.velocity) * (1 - slide)
}

// The steering the car gets this frame, from what the driver holds and what the filter gave last frame.
filter_steering :: proc(filter: Steering_Filter, held: f32, last: f32, speed: f32, step: f32) -> f32 {
	wanted := filter.parabolic ? held * abs(held) : held
	fade := speed < filter.fade_speed ? filter.speed_fade * speed / filter.fade_speed : filter.speed_fade
	wanted = clamp(wanted * (1 - fade), -1, 1)
	rates, limited := filter.rates.?
	if !limited do return wanted
	away := abs(wanted) > abs(last) && wanted * last >= 0
	limit := (away ? rates.rise : rates.fall) * step
	return last + clamp(wanted - last, -limit, limit)
}
