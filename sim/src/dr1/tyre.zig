const math = @import("math.zig");

// SGraphData: one force curve of a tyre compound, x = slip, y = force over the static wheel load;
// _1 at load ratio 1, _4 at load ratio 4
pub const Graph = extern struct {
    peak_x1: f32,
    peak_x4: f32,
    peak_y1: f32,
    peak_y4: f32, // 0: the peak scales with the caller's load exponent
    end_y1: f32, // sliding level
    shape_1: f32,
    shape_4: f32,
    preshape_1: f32, // > 0: a linear-then-quadratic rise below the peak
    preshape_4: f32,
};

// RuntimeLoadGraph: the curve at one load, F(x) = (x b + a x^p) / (c x^p + 1) past the peak
pub const LoadGraph = extern struct {
    numerator_power: f32,
    numerator_linear: f32,
    denominator_power: f32,
    exponent: f32,
    peak_x: f32,
    peak_y: f32,
    preshape: f32,
    gradient: f32,
};

// GraphSet: the curves of the tyre on the active surface (Tyre+0x18 is the current set)
pub const GraphSet = extern struct {
    longitudinal: Graph,
    lateral: Graph,
    aligning: Graph,
    camber: f32, // camber thrust coefficient
    grip_by_weight: f32, // load exponent
};

// SSurfaceData: a compound's graphs on one surface (RuntimeTyre+0x28, 0x7c each)
pub const SubTyre = extern struct {
    surface: u32, // m_tyreCode
    lateral: Graph,
    longitudinal: Graph,
    aligning: Graph,
    grip_by_weight: f32,
    camber: f32,
    rolling_resistance: f32,

    fn set(sub_tyre: SubTyre) GraphSet {
        return .{ .longitudinal = sub_tyre.longitudinal, .lateral = sub_tyre.lateral, .aligning = sub_tyre.aligning, .camber = sub_tyre.camber, .grip_by_weight = sub_tyre.grip_by_weight };
    }
};

const default_graph: Graph = .{ .peak_x1 = 0.2, .peak_x4 = 0.2, .peak_y1 = 0, .peak_y4 = 0, .end_y1 = 0, .shape_1 = 2, .shape_4 = 2, .preshape_1 = 0, .preshape_4 = 0 };
const default_set: GraphSet = .{ .longitudinal = default_graph, .lateral = default_graph, .aligning = default_graph, .camber = 0, .grip_by_weight = 0.7 };

// 0xf58be0 Tyre::setActiveSurface: the compound's graphs for the surface become the target, blended toward at
// |target - current| per unit rate; from no surface they apply at once. Surface 0 resets all three sets, an
// unknown one changes nothing. target, rate: Tyre+0x8c, +0x100
pub fn setActiveSurface(tyre: *Tyre, target: *GraphSet, rate: *GraphSet, compound: []const SubTyre, surface: u32) void {
    if (tyre.surface == surface) return;
    if (surface == 0) {
        tyre.set = default_set;
        target.* = default_set;
        rate.* = default_set;
        tyre.surface = 0;
        tyre.has_record = false;
        tyre.rolling_resistance = 0;
        return;
    }
    const found = for (compound) |entry| {
        if (entry.surface == surface) break entry;
    } else return;
    target.* = found.set();
    if (tyre.surface == 0) {
        tyre.set = target.*;
        rate.* = default_set;
    } else {
        const rate_values: *[29]f32 = @ptrCast(rate);
        for (rate_values, @as(*const [29]f32, @ptrCast(target)), @as(*const [29]f32, @ptrCast(&tyre.set))) |*result, target_value, current_value| result.* = @abs(target_value - current_value);
    }
    tyre.surface = surface;
    tyre.has_record = true;
    tyre.rolling_resistance = found.rolling_resistance;
}

// the Tyre outputs of calculateForces_v2 (Tyre+0x18c..)
pub const Forces = extern struct {
    longitudinal: f32 = 0,
    lateral: f32 = 0, // camber thrust included
    camber: f32 = 0,
    mixed_lateral_scale: f32 = 1, // lateral force over the pure lateral curve
    slip_ratio_used: f32 = 0, // slip ratio over the pure longitudinal curve: how far into it the tyre works
    slip_angle_used: f32 = 0,
};

const ln4: f32 = 0x1.62e430p0; // 0x27361f8, f32(ln 4)
const half_pi: f32 = 0x1.921fb6p0;
const pi: f32 = 0x1.921fb6p1;

// 0xf56f90 Tyre::createLoadGraph: the curve at the load ratio, peak and sliding level scaled by load_ratio^exponent
pub fn loadGraph(graph: Graph, exponent: f32, load_ratio: f32) LoadGraph {
    if (!(@as(f64, load_ratio) > 0.0001) or !(graph.peak_y1 > 0)) {
        return .{ .numerator_power = 0, .numerator_linear = 0, .denominator_power = 0, .exponent = 1, .peak_x = graph.peak_x1, .peak_y = 0, .preshape = 0, .gradient = 0 };
    }
    const fraction = blend(load_ratio);
    const shape = (graph.shape_4 - graph.shape_1) * fraction + graph.shape_1;
    const preshape = (graph.preshape_4 - graph.preshape_1) * fraction + graph.preshape_1;
    const peak_x = fraction * (graph.peak_x4 - graph.peak_x1) + graph.peak_x1;
    const clamped_load = if (load_ratio > 4) 4 else if (0 < load_ratio) load_ratio else 0;
    const sliding = graph.end_y1 * math.pow(clamped_load, exponent);
    const peak_exponent = if (graph.peak_y4 != 0) math.log(graph.peak_y4 / graph.peak_y1) / ln4 else exponent;
    const peak_y = graph.peak_y1 * math.pow(clamped_load, peak_exponent);
    const peak_power = math.pow(peak_x, shape);

    // a, b, c: F(peak_x) = peak_y, F'(peak_x) = 0, F(inf) = sliding
    const rise_coefficient = (((1 - shape * peak_power / peak_x) / ((shape - 1) * peak_power)) * peak_power + 1) * peak_y / (peak_x - peak_power);
    const rest = peak_y - peak_x * rise_coefficient;
    const determinant = 1 / (-peak_y * peak_power - peak_power * -sliding);
    const power_numerator = ((-peak_y * peak_power) * (sliding - rise_coefficient) - -sliding * rest) * determinant;
    const power_denominator = determinant * (rest - (sliding - rise_coefficient) * peak_power);
    return .{
        .numerator_power = power_numerator,
        .numerator_linear = rise_coefficient,
        .denominator_power = power_denominator,
        .exponent = shape,
        .peak_x = peak_x,
        .peak_y = peak_y,
        .preshape = preshape,
        .gradient = if (preshape > 0) (peak_y + peak_y) / peak_x / (1 + preshape) else rise_coefficient,
    };
}

// (load_ratio - 1)/3 clamped to 0..1: 0 at load ratio 1, 1 at 4
fn blend(load_ratio: f32) f32 {
    const fraction = (load_ratio - 1) / 3;
    if (fraction > 1) return 1;
    return if (fraction > 0) fraction else 0; // maxss: NaN gives 0
}

// 0xf57330 Tyre::sampleGraph: force at the slip
pub fn sample(graph: LoadGraph, slip: f32) f32 {
    if (graph.preshape > 0 and graph.peak_x > slip) {
        const scaled_slip = slip / graph.peak_x;
        const half = (1 - graph.preshape) * 0.5;
        const slope = graph.peak_y / (graph.preshape + half);
        const quadratic = (scaled_slip - graph.preshape) / (half + half);
        const linear = scaled_slip * slope;
        return if (quadratic > 0) linear - quadratic * quadratic * (slope - graph.peak_y) else linear;
    }
    const slip_power = math.pow(slip, graph.exponent);
    return (slip * graph.numerator_linear + graph.numerator_power * slip_power) / (slip_power * graph.denominator_power + 1);
}

// one tyre (W+0x1c0) as the force code sees it
pub const Tyre = extern struct {
    set: GraphSet, // +0x18 m_currentSet
    surface: u32, // +0x8 m_activeSurfaceID, 0: no force
    has_record: bool, // +0x10 m_activeSurface not null
    rolling_resistance: f32, // the active SSurfaceData's
    legacy: bool, // RuntimeTyre::m_useLegacyHack
    slip: Slip, // +0x174
    slip_speed: f32, // +0x184 m_forwardVelocityForSlipRatio: the wheel speed of the last slip ratio
    slip_window: f32, // +0x188 the slip ratio clamp
    forces: Forces, // +0x18c
    skid: [2]f32, // +0x1a0 longitudinal, lateral
    patch_forward: f32, // +0x1b0 m_contactPatchForwardSpeed
    patch_side: f32, // +0x1b4
    wheel_forward: f32, // +0x1b8 m_contactWheelForwardSpeed
    effective_camber: f32, // +0x1bc

    // 0xf5f7d0 Tyre::calculateSlipRatio: clamped to a window that opens with speed; at a crawl it
    // averages with the last value, and it is 0 when the wheel speed changes sign
    pub fn setSlipRatio(tyre: *Tyre, wheel_forward: f32, patch_forward: f32, patch_side: f32) void {
        const wheel_speed = @abs(wheel_forward);
        const window_input = ((@abs(patch_side) + math.maxss(wheel_speed, @abs(patch_forward))) - 0.05) / 3.95;
        const window: f32, const floor: f32 = if (window_input > 1) .{ 1, -1 } else if (window_input > 0) .{ window_input, -window_input } else .{ 0, -0.0 };
        const last = tyre.slip_speed;
        tyre.slip_speed = wheel_forward;
        tyre.slip_window = window;
        const raw_ratio = (wheel_forward - patch_forward) / (if (0.05 < wheel_speed) wheel_speed else 0.05);
        const clamped_ratio = if (raw_ratio > window) window else math.maxss(raw_ratio, floor);
        tyre.slip.ratio = if (0 >= last * wheel_forward) 0 else if (wheel_speed > 0.05) clamped_ratio else (clamped_ratio + tyre.slip.ratio) * 0.5;
        tyre.slip.braking = 0 < tyre.slip.ratio * wheel_forward;
    }

    // 0xf5f900 Tyre::calculateSlipAngle: folded into -pi/2..pi/2, 0 below 0.1 m/s
    pub fn setSlipAngle(tyre: *Tyre, wheel_forward: f32, wheel_side: f32) void {
        if (!(wheel_side * wheel_side + wheel_forward * wheel_forward > 0.01)) {
            tyre.slip.angle = 0;
            return;
        }
        const angle = math.atan2(wheel_side, wheel_forward);
        tyre.slip.angle = if (!(-half_pi <= angle)) -pi - angle else if (half_pi < angle) pi - angle else angle;
    }

    // 0xf5f6f0 Tyre::getPeakSlipRatio: blends by the load itself, clamped to 1..4
    pub fn peakSlipRatio(tyre: Tyre, load: f32) f32 {
        if (!tyre.has_record) return 0.1;
        const graph = tyre.set.longitudinal;
        return (graph.peak_x4 - graph.peak_x1) * clampLoad1(load) + graph.peak_x1;
    }

    // 0xf5f750 Tyre::getPeakSlipAngle: the game blends peak_x1 with itself, so this is peak_x1
    pub fn peakSlipAngle(tyre: Tyre, load: f32) f32 {
        if (!tyre.has_record) return 0.1;
        const peak_slip = tyre.set.lateral.peak_x1;
        return (peak_slip - peak_slip) * clampLoad1(load) + peak_slip;
    }

    // 0xf67000 Tyre::calcSkidSlipRatio
    pub fn skidSlipRatio(tyre: Tyre, min_speed: f32) f32 {
        const raw_ratio = (tyre.wheel_forward - tyre.patch_forward) / math.maxss(@abs(tyre.wheel_forward), min_speed);
        return if (raw_ratio > 1) 1 else math.maxss(raw_ratio, -1);
    }

    // 0xf67050 Tyre::calcSkidSlipAngle
    pub fn skidSlipAngle(tyre: Tyre, min_speed: f32) f32 {
        return math.atan2(@abs(tyre.patch_side), math.maxss(@abs(tyre.wheel_forward), @abs(min_speed))) * math.sign(tyre.slip.angle);
    }

    // 0xf66c70 Tyre::calculateSkidding: how far past the peak slips the tyre works, for sound and marks
    pub fn setSkidding(tyre: *Tyre, wheel_forward: f32, patch_forward_relative: f32, load: f32) void {
        if (!(load > 0)) {
            tyre.skid = .{ 0, 0 };
            return;
        }
        const wheel_speed = @abs(tyre.wheel_forward);
        const speed = if (4 < wheel_speed) wheel_speed else 4;
        const angle = @abs(math.sign(tyre.slip.angle) * math.atan2(@abs(tyre.patch_side), speed));
        var peak: f32 = 0.1;
        if (!tyre.has_record) {
            const excess = angle - 0.1;
            tyre.skid[1] = if (excess > 0) excess else 0;
        } else {
            const peak_slip = tyre.set.lateral.peak_x1;
            const excess = angle - (peak_slip + clampLoad1(load) * (peak_slip - peak_slip));
            tyre.skid[1] = if (0 < excess) excess else 0;
            const graph = tyre.set.longitudinal;
            peak = clampLoad1(load) * (graph.peak_x4 - graph.peak_x1) + graph.peak_x1;
        }
        const limit = (peak + 1) * wheel_forward;
        const direction: f32 = if (0 < patch_forward_relative) (if (limit <= patch_forward_relative) 1 else -1) else if (patch_forward_relative < 0) (if (patch_forward_relative <= limit) 1 else -1) else -1;
        const raw_ratio = (tyre.wheel_forward - tyre.patch_forward) / speed;
        const over = (if (raw_ratio <= 1 and -1 < raw_ratio) @abs(raw_ratio) else 1) - peak;
        tyre.skid[0] = math.maxss(over, 0) * direction;
    }
};

// 0xf5f9a0 Tyre::calculateSlipDirection: the unit (forward, side) slip of the patch, (1, 0) when still
pub fn slipDirection(wheel_forward: f32, patch_forward_relative: f32, patch_side_relative: f32) [2]f32 {
    const forward_slip = wheel_forward - patch_forward_relative;
    const squared = patch_side_relative * patch_side_relative + forward_slip * forward_slip;
    if (!(0.001 < squared)) return .{ 1, 0 };
    const inverse = 1 / @sqrt(squared);
    return .{ forward_slip * inverse, patch_side_relative * inverse };
}

// clamped to 1..4, NaN gives 1
fn clampLoad1(load: f32) f32 {
    return if (4 < load) 4 else math.maxss(load, 1);
}

// Tyre+0x174..: the slip the force code reads
pub const Slip = extern struct {
    ratio: f32,
    angle: f32, // rad
    direction: [2]f32, // normalised (ratio, tan angle), for the legacy hack
    braking: bool, // the longitudinal curve is read at ratio/(ratio+1)
};

// 0xf608c0 Tyre::calculateForces_v2: friction ellipse. One curve, blended between the lateral and the
// longitudinal one by the slip direction, gives the force size; the ellipse of the two pure curves its direction.
// load_ratio: the load ratio; camber: the caller's camber input [likely]
pub fn ellipse(set: GraphSet, surface: u32, slip: Slip, load_ratio: f32, camber: f32) Forces {
    const ratio = @abs(slip.ratio);
    const angle = @abs(slip.angle);
    const clamped_load = clampLoad(load_ratio);
    const angle_scaled = angle / half_pi;
    const exponent = set.grip_by_weight;
    const along = squaredCos(math.atan2(angle_scaled, ratio)); // 1 for pure longitudinal slip
    const mixed = mix(set.lateral, 1 - along, set.longitudinal, along);
    if (!(@as(f64, clamped_load) > 0.0001) or !(mixed.peak_y1 > 0)) return .{};
    const combined = loadGraph(mixed, exponent, clamped_load);
    if (surface == 0 or !(load_ratio > 0.01) or !(combined.peak_y > 0.01)) return .{};
    const longitudinal_curve = loadGraph(set.longitudinal, exponent, clamped_load);
    const lateral_curve = loadGraph(set.lateral, exponent, clamped_load);

    const size = sample(combined, clampUnit(@sqrt(angle_scaled * angle_scaled + ratio * ratio)));
    const ellipse_radius = @sqrt((angle_scaled / lateral_curve.peak_x) * (angle_scaled / lateral_curve.peak_x) + (ratio / longitudinal_curve.peak_x) * (ratio / longitudinal_curve.peak_x));
    var shape: f32 = 1;
    if (0x1.921fb6p2 > ellipse_radius) {
        const gradient_ratio = lateral_curve.gradient / (longitudinal_curve.gradient * half_pi);
        shape = (gradient_ratio + 1) * 0.5 - 0.5 * (1 - gradient_ratio) * math.cos(ellipse_radius * 0.5);
    }
    const side = shape * math.tan(angle);
    const slip_length = @sqrt(side * side + ratio * ratio);
    const force_longitudinal = if (slip_length > 0) size * ratio / slip_length else 0;
    const force_lateral = if (slip_length > 0) side * size / slip_length else 0;
    return finish(set, slip, force_longitudinal, force_lateral, sample(longitudinal_curve, ratio), sample(lateral_curve, angle_scaled), clamped_load, camber);
}

// 0xf5fa40 Tyre::calculateForces_v1: similarity method, each pure curve scaled down by the other slip.
// Below 0.01 rad or 0.01 slip ratio the curve gradients stand in for the forces.
pub fn similarity(set: GraphSet, surface: u32, slip: Slip, legacy: bool, load_ratio: f32, camber: f32) Forces {
    const ratio = @abs(slip.ratio);
    const angle = @abs(slip.angle);
    const clamped_load = clampLoad(load_ratio);
    const longitudinal_curve = loadGraph(set.longitudinal, set.grip_by_weight, clamped_load);
    const lateral_curve = loadGraph(set.lateral, set.grip_by_weight, clamped_load);
    if (surface == 0 or !(load_ratio > 0.01) or !(longitudinal_curve.peak_y > 0.01) or !(lateral_curve.peak_y > 0.01)) return .{};
    const pure_longitudinal = sample(longitudinal_curve, if (slip.braking) ratio / (ratio + 1) else ratio);
    const pure_lateral = sample(lateral_curve, angle / half_pi);

    const longitudinal_squared = pure_longitudinal * pure_longitudinal;
    const lateral_squared = pure_lateral * pure_lateral;
    const lateral_gradient = lateral_curve.gradient / half_pi;
    const lateral_gradient_squared = lateral_gradient * lateral_gradient;
    const longitudinal_gradient_squared = longitudinal_curve.gradient * longitudinal_curve.gradient;
    const ratio_squared = ratio * ratio;
    const tangent = math.tan(angle);
    const tangent_squared = tangent * tangent;
    const small_angle = 0.01 > angle;
    const small_ratio = 0.01 > ratio;
    const longitudinal_term = if (small_angle) (if (small_ratio) longitudinal_gradient_squared else longitudinal_squared) else if (small_ratio) longitudinal_gradient_squared * tangent_squared else longitudinal_squared * tangent_squared;
    const lateral_term = if (small_angle) (if (small_ratio) lateral_gradient_squared else lateral_gradient_squared * ratio_squared) else if (small_ratio) lateral_squared else lateral_squared * ratio_squared;
    const scale_longitudinal = pure_longitudinal / @sqrt(longitudinal_term / lateral_term + 1);
    const scale_lateral = pure_lateral / @sqrt(lateral_term / longitudinal_term + 1);

    const slack = (1 - ratio) * (1 - ratio);
    const weight = if (longitudinal_curve.preshape > 0) 1 else slack;
    const cosine = math.cos(angle);
    const longitudinal_factor = if (small_ratio) @sqrt(weight * cosine * cosine * longitudinal_gradient_squared / lateral_gradient_squared + 1) else @sqrt(weight * cosine * cosine * longitudinal_squared / (ratio_squared * lateral_gradient_squared) + 1);
    const lateral_factor = if (small_angle) @sqrt(slack * lateral_gradient_squared / longitudinal_gradient_squared + 1) else @sqrt(slack * lateral_squared / (longitudinal_gradient_squared * tangent_squared) + 1);
    var force_longitudinal = scale_longitudinal * longitudinal_factor;
    var force_lateral = lateral_factor * scale_lateral;
    if (legacy) { // RuntimeTyre::m_useLegacyHack: the total along the slip direction
        const total = @sqrt(force_lateral * force_lateral + force_longitudinal * force_longitudinal);
        force_longitudinal = @abs(slip.direction[0]) * total;
        force_lateral = @abs(slip.direction[1]) * total;
    }
    return finish(set, slip, force_longitudinal, force_lateral, pure_longitudinal, pure_lateral, clamped_load, camber);
}

// signs, how far into the pure curves the tyre works, camber thrust
fn finish(set: GraphSet, slip: Slip, force_longitudinal: f32, force_lateral: f32, pure_longitudinal: f32, pure_lateral: f32, clamped_load: f32, camber: f32) Forces {
    var result: Forces = .{ .longitudinal = math.sign(slip.ratio) * force_longitudinal, .lateral = force_lateral * math.sign(slip.angle) };
    result.slip_ratio_used = if (pure_longitudinal > 1e-6) @abs(result.longitudinal) * slip.ratio / pure_longitudinal else 0;
    if (pure_lateral > 1e-6) {
        result.slip_angle_used = slip.angle * @abs(result.lateral) / pure_lateral;
        result.mixed_lateral_scale = @abs(result.lateral) / pure_lateral;
    }
    result.camber = math.pow(clamped_load, set.grip_by_weight) * (camber * set.camber);
    result.lateral = result.camber + result.lateral;
    if (0 > slip.angle * result.lateral) result.lateral = 0; // camber thrust never turns the force against the slip
    return result;
}

fn clampLoad(load_ratio: f32) f32 {
    return if (load_ratio > 4) 4 else if (0 < load_ratio) load_ratio else 0;
}

// cos^2 clamped to 0..1, NaN gives 0
fn squaredCos(angle: f32) f32 {
    const cosine = math.cos(angle);
    const cosine_squared = cosine * cosine;
    if (cosine_squared > 1) return 1;
    return if (cosine_squared > 0) cosine_squared else 0;
}

fn clampUnit(value: f32) f32 {
    if (value > 1) return 1;
    return if (value > 0) value else 0; // maxss: NaN gives 0
}

fn mix(first: Graph, first_weight: f32, second: Graph, second_weight: f32) Graph {
    var result: Graph = undefined;
    inline for (@typeInfo(Graph).@"struct".field_names) |name| @field(result, name) = @field(first, name) * first_weight + @field(second, name) * second_weight;
    return result;
}
