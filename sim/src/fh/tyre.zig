// Tyre friction: curve tables against normalized slip at two loads, combined by the length of the slip vector.
// FH2 CTireFrictionCurves::CalcPhysicsFromInit 0x82e0d1a8, CCarDynamics::CalcCombinedLongitudinalLateralFriction 0x82e2a168.
const std = @import("std");

pub const samples = 100;

// one direction (lateral or longitudinal) as the car data holds it
pub const Curves = extern struct {
    maximum_slip: f32, // slip of the last sample: rad (lateral) or slip ratio (longitudinal)
    loads: [2]f32, // N, the load of each curve
    load_cap: f32, // N, the load stops counting here (or at the peak of load x friction, if lower)
    scale: [2]f32, // friction coefficient of each curve
    shape: [2][samples]f32, // friction over scale, sample i at slip i * max_slip / (samples - 1)
};

// the curves ready for lookup
pub const Table = extern struct {
    light: f32,
    heavy: f32,
    load_clamp: f32,
    load_step: f32,
    slip_step: f32,
    slip_end: f32,
    peak_slip: [2]f32, // slip of the highest sample
    peak: [2]f32,
    friction: [2][samples]f32,
    arcade: [2][samples]f32, // never falls by more than 1e-5 per sample
};

pub fn table(curves: Curves) Table {
    var result: Table = undefined;
    result.light = curves.loads[0];
    result.heavy = curves.loads[1];
    result.load_step = result.heavy - result.light;
    result.slip_end = curves.maximum_slip;
    result.slip_step = curves.maximum_slip / (samples - 1);
    for (0..2) |curve_index| {
        var best: usize = 0;
        var peak: f32 = 0;
        for (0..samples) |sample_index| {
            const sample_friction = curves.shape[curve_index][sample_index] * curves.scale[curve_index];
            result.friction[curve_index][sample_index] = sample_friction;
            if (sample_friction > peak) {
                peak = sample_friction;
                best = sample_index;
            }
        }
        result.arcade[curve_index][0] = result.friction[curve_index][0];
        for (1..samples) |sample_index| result.arcade[curve_index][sample_index] = @max(result.friction[curve_index][sample_index], result.arcade[curve_index][sample_index - 1] - 1e-5);
        result.peak[curve_index] = peak;
        result.peak_slip[curve_index] = @as(f32, @floatFromInt(best)) * result.slip_step;
    }
    result.load_clamp = curves.load_cap;
    // with friction linear in load, load x friction peaks at -a / 2b
    const scale_light = curves.scale[0];
    const scale_heavy = curves.scale[1];
    if (result.light < result.heavy and scale_heavy < scale_light) {
        const load_span = result.heavy - result.light;
        const at_peak = (-scale_light - (scale_light * result.light - scale_heavy * result.light) / load_span) * (load_span / ((scale_heavy - scale_light) * 2));
        result.load_clamp = @min(at_peak, curves.load_cap);
    }
    return result;
}

// the clamped load and the share of the heavy curve
const Blend = struct { fraction: f32, load: f32 };

fn blend(lookup: Table, load: f32) Blend {
    const clamped_load = std.math.clamp(load, @min(lookup.light, lookup.load_clamp), @max(lookup.light, lookup.load_clamp));
    return .{ .fraction = (clamped_load - lookup.light) / lookup.load_step, .load = clamped_load };
}

fn lerp(from: f32, to: f32, fraction: f32) f32 {
    return (to - from) * fraction + from;
}

// friction at slip for the curve, sim and arcade samples blended by arcade
fn sample(lookup: Table, curve_index: usize, slip: f32, arcade: f32) f32 {
    const clamped_slip = std.math.clamp(slip, 0, lookup.slip_end);
    const sample_index = @min(@as(usize, @intFromFloat(clamped_slip / lookup.slip_step)), samples - 2);
    const fraction = (clamped_slip - @as(f32, @floatFromInt(sample_index)) * lookup.slip_step) / lookup.slip_step;
    const sim = lerp(lookup.friction[curve_index][sample_index], lookup.friction[curve_index][sample_index + 1], fraction);
    const arcade_value = lerp(lookup.arcade[curve_index][sample_index], lookup.arcade[curve_index][sample_index + 1], fraction);
    return lerp(sim, arcade_value, arcade);
}

fn coefficient(lookup: Table, share: Blend, slip: f32, arcade: f32) f32 {
    return lerp(sample(lookup, 0, slip, arcade), sample(lookup, 1, slip, arcade), share.fraction);
}

fn atLoad(values: [2]f32, share: Blend) f32 {
    return lerp(values[0], values[1], share.fraction);
}

// the surface under the tyre
pub const Surface = extern struct {
    friction: f32 = 1, // not read here: the caller puts it in Grip
    off_road: f32 = 0, // 0..1, blends the peak slip angle toward peak_slip_angle
    peak_slip_angle: f32 = 0.20944, // rad
    rear_grip: f32 = 1,
    minimum_arcade: f32 = 0,
    handbrake_grip: f32 = 1,
};

pub const Grip = extern struct {
    longitudinal: f32 = 1, // all friction scales of the wheel times the surface friction
    lateral: f32 = 1,
    arcade: f32 = 0, // 0 sim curves .. 1 arcade curves
    lateral_arcade: f32 = 0,
};

// rear lateral grip falls with the slip angle unless the front steers against it
pub const RearSlide = extern struct {
    minimum_scale: f32,
    slip: [2]f32, // normalized slip angle: min_scale below the first, 1 past the second
    steer: [2]f32, // rad: the scale returns to 1 between these
};

pub const Out = extern struct {
    longitudinal: f32, // N along the forward tangent, against the slip
    lateral: f32,
    slip_ratio: f32,
    slip_angle: f32, // rad; this and the two below have the sign of the force, against the slip
    norm_slip_ratio: f32,
    norm_slip_angle: f32,
    combined: f32, // length of the normalized slip
    longitudinal_coefficient: f32,
    lateral_coefficient: f32,
    longitudinal_maximum: f32, // N at the peak
    lateral_maximum: f32,
};

pub const Wheel = struct {
    rear: bool,
    handbrake: bool,
    rear_slide: ?RearSlide = null,
};

// velocity_long, velocity_lat: contact velocity on the ground; velocity_slip: velocity_long minus the tread speed
pub fn friction(lateral: Table, longitudinal: Table, wheel: Wheel, surface: Surface, grip: Grip, load: f32, velocity_longitudinal: f32, velocity_lateral: f32, velocity_slip: f32, steer: f32, handbrake: f32, speed: f32) Out {
    const sign = struct {
        fn of(value: f32) f32 {
            return if (value < 0) 1 else -1;
        }
    }.of;
    const speed_longitudinal = @abs(velocity_longitudinal);
    const speed_lateral = @abs(velocity_lateral);
    const speed_slip = @abs(velocity_slip);
    const blend_longitudinal = blend(longitudinal, load);
    const blend_lateral = blend(lateral, load);
    const peak_slip_ratio = atLoad(longitudinal.peak_slip, blend_longitudinal);
    const peak_slip_angle = atLoad(lateral.peak_slip, blend_lateral);
    const surface_peak = (surface.peak_slip_angle / peak_slip_angle - 1) * surface.off_road + 1;
    const peak_slip_angle_here = surface_peak * peak_slip_angle;
    const slip_ratio = speed_slip / @max(speed_longitudinal, 6);
    const norm_slip_ratio = slip_ratio / (surface_peak * peak_slip_ratio);

    // below 0.7 m/s the slip angle turns linear in the side speed, blended in up to 1 m/s
    const speed_squared = speed_longitudinal * speed_longitudinal + speed_lateral * speed_lateral;
    const linear = speed_lateral / 0.7;
    const norm_slip_angle = if (speed_squared > 1)
        std.math.atan2(speed_lateral, speed_longitudinal) / peak_slip_angle_here
    else if (speed_squared < 0.49)
        linear
    else
        (std.math.atan2(speed_lateral, speed_longitudinal) / peak_slip_angle_here - linear) * (@sqrt(speed_squared) - 0.7) / 0.3 + linear;

    const combined = @max(@sqrt(norm_slip_angle * norm_slip_angle + norm_slip_ratio * norm_slip_ratio), 1e-4);
    const curve_longitudinal = coefficient(longitudinal, blend_longitudinal, combined * peak_slip_ratio, @max(grip.arcade, surface.minimum_arcade));
    const curve_lateral = coefficient(lateral, blend_lateral, combined * peak_slip_angle, @max(grip.lateral_arcade, surface.minimum_arcade));
    var force_longitudinal = curve_longitudinal * (norm_slip_ratio / combined) * blend_longitudinal.load * sign(velocity_slip) * grip.longitudinal;
    var force_lateral = curve_lateral * (norm_slip_angle / combined) * blend_lateral.load * sign(velocity_lateral) * grip.lateral;

    if (wheel.rear) {
        if (wheel.rear_slide) |slide| force_lateral *= rearSlide(slide, norm_slip_angle, @abs(steer));
        force_longitudinal *= surface.rear_grip;
        force_lateral *= surface.rear_grip;
    }
    if (wheel.handbrake) {
        const ramp = std.math.clamp((speed - 10) * 0.1, 0, 1);
        const handbrake_scale = 1 - ramp * (1 - surface.handbrake_grip) * handbrake;
        force_longitudinal *= handbrake_scale;
        force_lateral *= handbrake_scale;
    }
    return .{
        .longitudinal = force_longitudinal,
        .lateral = force_lateral,
        .slip_ratio = slip_ratio,
        .slip_angle = norm_slip_angle * peak_slip_angle_here * sign(velocity_lateral),
        .norm_slip_ratio = norm_slip_ratio * sign(velocity_slip),
        .norm_slip_angle = norm_slip_angle * sign(velocity_lateral),
        .combined = combined,
        .longitudinal_coefficient = curve_longitudinal,
        .lateral_coefficient = curve_lateral,
        .longitudinal_maximum = atLoad(longitudinal.peak, blend_longitudinal) * blend_longitudinal.load * grip.longitudinal,
        .lateral_maximum = atLoad(lateral.peak, blend_lateral) * blend_lateral.load * grip.lateral,
    };
}

fn rearSlide(slide: RearSlide, norm_slip_angle: f32, steer: f32) f32 {
    const slip_low = @min(slide.slip[0], slide.slip[1]);
    const slip_high = @max(slide.slip[0], slide.slip[1]);
    const steer_low = @min(slide.steer[0], slide.steer[1]);
    const steer_high = @max(slide.steer[0], slide.steer[1]);
    const slip_magnitude = @abs(norm_slip_angle);
    const by_slip = if (slip_magnitude <= slip_low) slide.minimum_scale else if (slip_magnitude < slip_high) lerp(slide.minimum_scale, 1, (slip_magnitude - slip_low) / (slip_high - slip_low)) else 1;
    const by_steer: f32 = if (steer <= steer_low) 0 else if (steer < steer_high) (steer - steer_low) / (steer_high - steer_low) else 1;
    return lerp(by_slip, 1, by_steer);
}
