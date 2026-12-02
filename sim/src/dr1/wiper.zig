// the windscreen wiper (car+0x5b4): visual, but its noise draws from the car's generator, which the engine shares
const math = @import("math.zig");
const engine = @import("engine.zig");

// class Wiper
pub const Wiper = extern struct {
    visual_offset: f32, // m_sweepVisualOffset: the phase of this wiper
    position: f32, // m_sweepPos 0..2: out and back
    rate: f32, // m_sweepRate, 0 while holding
    time_at_rate: f32, // m_sweepTimeAtThisRate
    hold_time: f32, // > 0: stop at each end for this long
    sweep_time: f32, // 0: never sweeps
    noise: f32, // m_noisePosition
    noise_target: f32,
    noise_time: f32, // m_noiseTimeTillTargetChange
    forward: bool, // m_sweepForward
    only_when_moving: bool, // m_onlySweepsWhenCarMoving: from rest only above 4 m/s
};

// 0xf6f210 Wiper::update
pub fn update(wiper: *Wiper, random: *u32, dt: f32, speed: f32) void {
    wiper.noise_time = wiper.noise_time - @abs(dt);
    if (0 > wiper.noise_time) {
        const speed_ratio = speed / 40;
        const noise_scale = if (speed_ratio > 1) 1 else math.maxss(speed_ratio, 0);
        wiper.noise_target = (@as(f32, @floatFromInt(engine.random(random) & 0xff)) - 127.5) * noise_scale * 3.9215687e-05;
        wiper.noise_time = @as(f32, @floatFromInt(engine.random(random) & 0xff)) * 0.09 / 255 + 0.01;
    }
    const blend_input = @abs(dt) * 15;
    const blend: f32 = if (blend_input > 1) 1 else if (0 < blend_input) blend_input else 0;
    wiper.noise = blend * (wiper.noise_target - wiper.noise) + wiper.noise;
    var phase = wiper.visual_offset + wiper.position;
    if (phase > 2) phase = phase - 2;
    if (phase > 1) phase = 2 - phase;
    var offset = wiper.noise + phase;
    var pace: f32 = undefined; // of the sweep rate: slow at the ends
    if (offset > 1) {
        offset = 0;
        pace = held(wiper.*, offset);
    } else if (offset > 0) {
        if (offset > 0.5) offset = 1 - offset;
        pace = held(wiper.*, offset);
    } else {
        pace = if (wiper.hold_time > 0) held(wiper.*, 0) else 0.1;
    }
    wiper.forward = 1 >= wiper.position;
    const position = pace * wiper.rate * dt + wiper.position;
    wiper.position = position;
    const elapsed = wiper.time_at_rate + dt;
    wiper.time_at_rate = if (elapsed < 0) 0 else elapsed;
    if (wiper.rate == 0) {
        if (wiper.time_at_rate > wiper.hold_time and wiper.sweep_time != 0 and (!wiper.only_when_moving or speed > 4)) {
            wiper.time_at_rate = 0;
            wiper.rate = 1 / wiper.sweep_time;
        }
        return;
    }
    if (!(position >= 2) and !(0 > position)) return;
    wiper.time_at_rate = 0;
    if (wiper.hold_time > 0 or wiper.sweep_time == 0) {
        wiper.position = 0;
        wiper.rate = 0;
        return;
    }
    wiper.rate = 1 / wiper.sweep_time;
    wiper.position = if (position >= 2) position - 2 else position + 2;
}

// the pace near an end: distance from the nearest end (with a hold, also limited by the position)
fn held(wiper: Wiper, distance: f32) f32 {
    var limited = distance;
    if (wiper.hold_time > 0) limited = math.minss(2 - wiper.position, math.minss(wiper.position, distance));
    const pace_raw = @sqrt(limited * 4) * 0.9 + 0.1;
    return if (pace_raw > 1) 1 else if (0 < pace_raw) pace_raw else 0;
}
