// the ABI Input as the DR1 driver controls (CAR_CONTROLS), written before each updateAll
const sim = @import("../sim.zig");
const car = @import("car.zig");
const controls = @import("controls.zig");

const neutral: i32 = 9; // the DR1 request for neutral; 0 asks for nothing

// the outputs (adjusted steering, auto and final clutch) and the gear up/down flags stay the step's
pub fn apply(state: *car.State, input: sim.Input) void {
    controls.setFlag(state, .ignition, false); // a stalled engine starts on the throttle (controls.update)
    controls.set(state, .throttle, input.throttle);
    controls.set(state, .brake, input.brake);
    controls.set(state, .steering, input.steer); // both games: + turns left
    controls.set(state, .manual_clutch, input.clutch);
    controls.set(state, .handbrake, if (input.handbrake) 1 else 0);
    state.controls[@backingInt(controls.Control.gear)] = @bitCast(request(state.transmission, input.gear));
}

// the ABI gear (1..top, 10 reverse, else neutral) as a DR1 request; none while the box is in it
fn request(transmission: car.Transmission, gear: i32) i32 {
    const want: i32 = if (gear == 10 or gear >= 1 and gear <= transmission.top_gear) gear else 0;
    if (want == transmission.gear) return 0;
    return if (want == 0) neutral else want;
}
