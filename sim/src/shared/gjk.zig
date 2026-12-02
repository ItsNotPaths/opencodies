const vec = @import("vec.zig");

const V3 = vec.V3;
const D3 = @Vector(3, f64); // the large track triangles need the precision

fn dot(left: D3, right: D3) f64 {
    return @reduce(.Add, left * right);
}

fn splat(value: f64) D3 {
    return @splat(value);
}

pub const Closest = struct { a: V3, b: V3, distance: f32 }; // a in the first set's hull, b in the second's

const Vertex = struct { w: D3, a: D3, b: D3 }; // w = a - b, a point of the Minkowski difference
const Simplex = struct { v: [4]Vertex = undefined, len: usize = 0 };
const Nearest = struct { point: D3, weights: [4]f64, keep: Simplex };

const max_iterations = 32;

// GJK: the closest points of the convex hulls of two point sets; distance 0 when they overlap
pub fn closest(set_a: []const V3, set_b: []const V3) Closest {
    var simplex: Simplex = .{};
    simplex.v[0] = support(set_a, set_b, @floatCast(set_b[0] - set_a[0]));
    simplex.len = 1;
    var near = nearest(simplex);
    for (0..max_iterations) |_| {
        const direction = near.point;
        const closest_squared = dot(direction, direction);
        if (closest_squared < 1e-12 or near.keep.len == 4) break; // the origin inside a tetrahedron: overlap
        const support_point = support(set_a, set_b, -direction);
        if (closest_squared - dot(direction, support_point.w) <= 1e-6 * closest_squared or known(near.keep, support_point.w)) break;
        simplex = near.keep;
        simplex.v[simplex.len] = support_point;
        simplex.len += 1;
        near = nearest(simplex);
    }
    var first_point = splat(0);
    var second_point = splat(0);
    for (near.keep.v[0..near.keep.len], near.weights[0..near.keep.len]) |vertex, weight| {
        first_point += vertex.a * splat(weight);
        second_point += vertex.b * splat(weight);
    }
    const distance = if (near.keep.len == 4) 0 else @sqrt(dot(near.point, near.point));
    return .{ .a = @floatCast(first_point), .b = @floatCast(second_point), .distance = @floatCast(distance) };
}

fn support(set_a: []const V3, set_b: []const V3, direction: D3) Vertex {
    const first = farthest(set_a, direction);
    const second = farthest(set_b, -direction);
    return .{ .w = first - second, .a = first, .b = second };
}

fn farthest(set: []const V3, direction: D3) D3 {
    var best: D3 = @floatCast(set[0]);
    for (set[1..]) |source| {
        const point: D3 = @floatCast(source);
        if (dot(point, direction) > dot(best, direction)) best = point;
    }
    return best;
}

fn known(simplex: Simplex, point: D3) bool {
    for (simplex.v[0..simplex.len]) |vertex| if (@reduce(.And, vertex.w == point)) return true;
    return false;
}

// the point of the simplex nearest the origin: the best sub-simplex whose affine projection lies inside it
fn nearest(simplex: Simplex) Nearest {
    var best: ?Nearest = null;
    for (1..@as(usize, 1) << @intCast(simplex.len)) |mask| {
        var subset: Simplex = .{};
        for (simplex.v[0..simplex.len], 0..) |vertex, index| if (mask >> @intCast(index) & 1 == 1) {
            subset.v[subset.len] = vertex;
            subset.len += 1;
        };
        const weights = project(subset) orelse continue;
        var point = splat(0);
        for (subset.v[0..subset.len], weights[0..subset.len]) |vertex, weight| point += vertex.w * splat(weight);
        if (best == null or dot(point, point) < dot(best.?.point, best.?.point))
            best = .{ .point = point, .weights = weights, .keep = subset };
    }
    return best.?;
}

// barycentric weights of the origin's projection on the affine hull, null outside the simplex or degenerate
fn project(simplex: Simplex) ?[4]f64 {
    var weights: [4]f64 = .{ 1, 0, 0, 0 };
    if (simplex.len == 1) return weights;
    const first_point = simplex.v[0].w;
    var edges: [3]D3 = undefined;
    for (edges[0 .. simplex.len - 1], simplex.v[1..simplex.len]) |*edge, vertex| edge.* = vertex.w - first_point;
    const edge_count = simplex.len - 1;
    var gram: [3][3]f64 = undefined;
    var right_side: [3]f64 = undefined;
    for (0..edge_count) |row_index| {
        for (0..edge_count) |column_index| gram[row_index][column_index] = dot(edges[row_index], edges[column_index]);
        right_side[row_index] = -dot(edges[row_index], first_point);
    }
    const solution = solve(gram, right_side, edge_count) orelse return null;
    weights[0] = 1;
    for (solution[0..edge_count], 1..) |value, row_index| {
        weights[row_index] = value;
        weights[0] -= value;
    }
    for (weights[0..simplex.len]) |weight| if (weight <= 0) return null;
    return weights;
}

// g x = r for the leading k x k block (Cramer's rule)
fn solve(gram: [3][3]f64, right_side: [3]f64, size: usize) ?[3]f64 {
    var matrix = gram;
    for (size..3) |index| {
        matrix[index] = .{ 0, 0, 0 };
        matrix[index][index] = 1;
        for (0..size) |column_index| matrix[column_index][index] = 0;
    }
    const determinant = det3(matrix);
    if (@abs(determinant) <= 1e-12 * matrix[0][0] * matrix[1][1] * matrix[2][2]) return null; // flat, relative to the edge lengths
    var solution: [3]f64 = undefined;
    for (0..3) |column| {
        var column_matrix = matrix;
        for (0..3) |index| column_matrix[index][column] = if (index < size) right_side[index] else 0;
        solution[column] = det3(column_matrix) / determinant;
    }
    return solution;
}

fn det3(matrix: [3][3]f64) f64 {
    return matrix[0][0] * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1]) - matrix[0][1] * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0]) +
        matrix[0][2] * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0]);
}
