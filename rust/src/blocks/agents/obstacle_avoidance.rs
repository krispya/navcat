use crate::geometry::distance_pt_seg_sqr_2d;
use crate::math::{Vec3, normalize, sub};

const MAX_PATTERN_DIVISIONS: usize = 32;
const MAX_PATTERN_RINGS: usize = 4;
const MAX_PATTERN: usize = MAX_PATTERN_DIVISIONS * MAX_PATTERN_RINGS + 1;

/// How to choose a velocity that avoids obstacles. A velocity gets a penalty for each of these, and the one with the
/// lowest penalty is used.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ObstacleAvoidanceParams {
    /// where to look for velocities, from 0 (any direction) to 1 (near the desired velocity)
    pub velocity_bias: f64,
    /// the penalty for being different from the desired velocity
    pub desired_velocity_weight: f64,
    /// the penalty for being different from the current velocity
    pub current_velocity_weight: f64,
    /// the penalty for passing on the wrong side
    pub side_weight: f64,
    /// the penalty for hitting something soon
    pub impact_time_weight: f64,
    /// how far to look ahead, in seconds
    pub horizon_time: f64,
    /// the samples per axis, for [`ObstacleAvoidance::sample_grid`]
    pub grid_size: usize,
    /// the samples per ring, up to 32, for [`ObstacleAvoidance::sample_adaptive`]
    pub adaptive_divisions: usize,
    /// up to 4
    pub adaptive_rings: usize,
    /// how often to repeat the search around the best sample, each time half as wide
    pub adaptive_depth: usize,
}

impl Default for ObstacleAvoidanceParams {
    fn default() -> Self {
        Self {
            velocity_bias: 0.4,
            desired_velocity_weight: 2.0,
            current_velocity_weight: 0.75,
            side_weight: 0.75,
            impact_time_weight: 2.5,
            horizon_time: 2.5,
            grid_size: 33,
            adaptive_divisions: 7,
            adaptive_rings: 2,
            adaptive_depth: 5,
        }
    }
}

/// A moving circle in the xz plane.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Body {
    pub position: Vec3,
    pub velocity: Vec3,
    pub desired_velocity: Vec3,
    pub radius: f64,
}

const LANES: usize = 4;

/// Bodies, as seen from the agent. They are processed in groups, so that the compiler can use SIMD instructions.
#[derive(Clone, Copy, Debug)]
struct Circles {
    velocity: [[f64; LANES]; 2],
    /// to the center
    offset: [[f64; LANES]; 2],
    /// the squared distance between the outlines, less than 0 when they overlap
    gap: [f64; LANES],
    /// the direction to the center
    direction: [[f64; LANES]; 2],
    /// the side to pass on
    side: [[f64; LANES]; 2],
}

impl Circles {
    /// Unused lanes are never hit and have no side.
    const EMPTY: Self = Self {
        velocity: [[0.0; LANES]; 2],
        offset: [[0.0; LANES]; 2],
        gap: [f64::INFINITY; LANES],
        direction: [[0.0; LANES]; 2],
        side: [[0.0; LANES]; 2],
    };

    /// When the first of them is hit, or infinity. `velocity` is relative to a circle that doesn't move.
    #[inline(always)]
    fn impact(&self, velocity: [f64; 2]) -> f64 {
        let mut times = [f64::INFINITY; LANES];
        for (i, time) in times.iter_mut().enumerate() {
            let (x, z) = (velocity[0] - self.velocity[0][i], velocity[1] - self.velocity[1][i]);
            let a = x * x + z * z;
            let b = x * self.offset[0][i] + z * self.offset[1][i];
            let d = b * b - a * self.gap[i];
            let inverse_a = 1.0 / a;
            let root = d.sqrt();
            let enter = (b - root) * inverse_a;
            let leave = (b + root) * inverse_a;
            // They may already overlap.
            let enter = if (enter < 0.0) & (leave > 0.0) { -enter * 0.5 } else { enter };
            *time = if (a >= 0.0001) & (d >= 0.0) & (enter >= 0.0) { enter } else { f64::INFINITY };
        }
        times.into_iter().fold(f64::INFINITY, f64::min)
    }

    /// Adds up how much a velocity goes to the wrong side of each, from 0 to 1.
    #[inline(always)]
    fn add_sides(&self, velocity: [f64; 2], mut sum: f64) -> f64 {
        let mut sides = [0.0; LANES];
        for (i, side) in sides.iter_mut().enumerate() {
            let (x, z) = (velocity[0] - self.velocity[0][i], velocity[1] - self.velocity[1][i]);
            let ahead = (self.direction[0][i] * x + self.direction[1][i] * z) * 0.5 + 0.5;
            let beside = (self.side[0][i] * x + self.side[1][i] * z) * 2.0;
            *side = ahead.min(beside).clamp(0.0, 1.0);
        }
        for side in sides {
            sum += side;
        }
        sum
    }
}

/// A wall, as seen from the agent.
#[derive(Clone, Copy, Debug)]
struct Segment {
    direction: [f64; 2],
    /// from its start to the agent
    offset: [f64; 2],
    /// the agent is right next to it
    touches: bool,
}

/// The angle between two samples on a ring, which is the same for every agent with as many samples per ring.
#[derive(Clone, Copy, Debug, Default)]
struct Turn {
    divisions: usize,
    /// the cosine and sine of the angle
    whole: [f64; 2],
    /// of half the angle
    half: [f64; 2],
}

/// Finds a velocity close to the desired one that doesn't lead into obstacles.
#[derive(Clone, Debug, Default)]
pub struct ObstacleAvoidance {
    bodies: Vec<Body>,
    walls: Vec<[Vec3; 2]>,
    circles: Vec<Circles>,
    segments: Vec<Segment>,
    turn: Turn,
    /// where the samples of `sample_adaptive` are, around the center and for a radius of 1
    pattern: Vec<[f64; 2]>,
}

#[inline(always)]
fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

#[inline(always)]
fn cross(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

#[inline(always)]
fn xz(v: Vec3) -> [f64; 2] {
    [v[0], v[2]]
}

/// The agent's side of a search, and the best velocity so far.
struct Sampler<'a> {
    circles: &'a [Circles],
    circle_count: f64,
    segments: &'a [Segment],
    params: &'a ObstacleAvoidanceParams,
    velocity: [f64; 2],
    desired_velocity: [f64; 2],
    inverse_max_speed: f64,
    inverse_horizon_time: f64,
    max_speed_sqr: f64,
    lowest_penalty: f64,
    best: [f64; 2],
}

impl Sampler<'_> {
    /// Uses a velocity when its penalty is lower than that of the best one.
    #[inline(always)]
    fn sample(&mut self, candidate: [f64; 2]) {
        if dot(candidate, candidate) > self.max_speed_sqr {
            return;
        }
        let penalty = self.penalty(candidate);
        if penalty < self.lowest_penalty {
            self.lowest_penalty = penalty;
            self.best = candidate;
        }
    }

    #[inline(always)]
    fn penalty(&self, candidate: [f64; 2]) -> f64 {
        let params = self.params;
        let difference = |other: [f64; 2]| {
            let (dx, dz) = (other[0] - candidate[0], other[1] - candidate[1]);
            (dx * dx + dz * dz).sqrt() * self.inverse_max_speed
        };
        let desired_penalty = params.desired_velocity_weight * difference(self.desired_velocity);
        let current_penalty = params.current_velocity_weight * difference(self.velocity);

        // Hitting something before this makes the penalty too high.
        let left = self.lowest_penalty - desired_penalty - current_penalty;
        let earliest = (params.impact_time_weight / left - 0.1) * params.horizon_time;
        if earliest - params.horizon_time > -f64::EPSILON {
            return f64::INFINITY;
        }

        let mut impact = params.horizon_time;
        for segment in self.segments {
            let time = if segment.touches {
                let normal = [-segment.direction[1], segment.direction[0]];
                if dot(normal, candidate) < 0.0 {
                    continue;
                }
                0.0
            } else {
                let d = cross(candidate, segment.direction);
                if d.abs() < 1e-6 {
                    continue;
                }
                let d = 1.0 / d;
                let time = cross(segment.direction, segment.offset) * d;
                let along = cross(candidate, segment.offset) * d;
                if !(0.0..=1.0).contains(&time) || !(0.0..=1.0).contains(&along) {
                    continue;
                }
                time
            };
            // Walls can be approached more than agents.
            impact = impact.min(time * 2.0);
        }
        if impact < earliest {
            return f64::INFINITY;
        }

        // Assume that the other agent does half of the work ("reciprocal velocity obstacles").
        let velocity = [candidate[0] * 2.0 - self.velocity[0], candidate[1] * 2.0 - self.velocity[1]];
        for circles in self.circles {
            impact = impact.min(circles.impact(velocity));
            if impact < earliest {
                return f64::INFINITY;
            }
        }
        let mut side = self.circles.iter().fold(0.0, |sum, circles| circles.add_sides(velocity, sum));
        if self.circle_count > 0.0 {
            side /= self.circle_count;
        }

        let side_penalty = params.side_weight * side;
        let impact_penalty = params.impact_time_weight * (1.0 / (0.1 + impact * self.inverse_horizon_time));
        desired_penalty + current_penalty + side_penalty + impact_penalty
    }
}

impl ObstacleAvoidance {
    pub fn new() -> Self {
        Self::default()
    }

    /// Removes all obstacles.
    pub fn clear(&mut self) {
        self.bodies.clear();
        self.walls.clear();
    }

    pub fn add_body(&mut self, body: Body) {
        self.bodies.push(body);
    }

    pub fn add_wall(&mut self, start: Vec3, end: Vec3) {
        self.walls.push([start, end]);
    }

    fn prepare<'a>(&'a mut self, agent: &Body, max_speed: f64, params: &'a ObstacleAvoidanceParams) -> Sampler<'a> {
        self.circles.clear();
        for bodies in self.bodies.chunks(LANES) {
            let mut circles = Circles::EMPTY;
            for (i, body) in bodies.iter().enumerate() {
                let direction = xz(normalize(sub(body.position, agent.position)));
                let relative = xz(sub(body.desired_velocity, agent.desired_velocity));
                let turn = relative[0] * direction[1] - direction[0] * relative[1];
                let side = if turn < 0.01 { [-direction[1], direction[0]] } else { [direction[1], -direction[0]] };
                let offset = [body.position[0] - agent.position[0], body.position[2] - agent.position[2]];
                let velocity = xz(body.velocity);
                let radius = agent.radius + body.radius;
                circles.gap[i] = dot(offset, offset) - radius * radius;
                for axis in 0..2 {
                    circles.velocity[axis][i] = velocity[axis];
                    circles.offset[axis][i] = offset[axis];
                    circles.direction[axis][i] = direction[axis];
                    circles.side[axis][i] = side[axis];
                }
            }
            self.circles.push(circles);
        }
        self.segments.clear();
        self.segments.extend(self.walls.iter().map(|&[start, end]| Segment {
            direction: xz(sub(end, start)),
            offset: xz(sub(agent.position, start)),
            touches: distance_pt_seg_sqr_2d(agent.position, start, end).0 < 0.01 * 0.01,
        }));
        Sampler {
            circles: &self.circles,
            circle_count: self.bodies.len() as f64,
            segments: &self.segments,
            params,
            velocity: xz(agent.velocity),
            desired_velocity: xz(agent.desired_velocity),
            inverse_max_speed: if max_speed > 0.0 { 1.0 / max_speed } else { f64::MAX },
            inverse_horizon_time: 1.0 / params.horizon_time,
            max_speed_sqr: 0.0,
            lowest_penalty: f64::MAX,
            best: [0.0; 2],
        }
    }

    /// Tries velocities on a regular grid.
    pub fn sample_grid(&mut self, agent: &Body, max_speed: f64, params: &ObstacleAvoidanceParams) -> Vec3 {
        let mut sampler = self.prepare(agent, max_speed, params);
        let center = sampler.desired_velocity.map(|v| v * params.velocity_bias);
        let steps = params.grid_size as f64 - 1.0;
        let step = (max_speed * 2.0 * (1.0 - params.velocity_bias)) / steps;
        let half = steps * step * 0.5;
        let limit = max_speed + step / 2.0;
        sampler.max_speed_sqr = limit * limit;
        for z in 0..params.grid_size {
            for x in 0..params.grid_size {
                sampler.sample([center[0] + x as f64 * step - half, center[1] + z as f64 * step - half]);
            }
        }
        [sampler.best[0], 0.0, sampler.best[1]]
    }

    /// Tries velocities on rings, and then looks closer around the best one. Needs fewer samples than a grid.
    pub fn sample_adaptive(&mut self, agent: &Body, max_speed: f64, params: &ObstacleAvoidanceParams) -> Vec3 {
        let mut pattern = std::mem::take(&mut self.pattern);
        build_pattern(&mut pattern, &mut self.turn, xz(agent.desired_velocity), params);
        let mut sampler = self.prepare(agent, max_speed, params);
        let limit = max_speed + 0.001;
        sampler.max_speed_sqr = limit * limit;

        let mut center = sampler.desired_velocity.map(|v| v * params.velocity_bias);
        let mut radius = max_speed * (1.0 - params.velocity_bias);
        for _ in 0..params.adaptive_depth {
            sampler.lowest_penalty = f64::MAX;
            sampler.best = [0.0; 2];
            for offset in &pattern {
                sampler.sample([center[0] + offset[0] * radius, center[1] + offset[1] * radius]);
            }
            center = sampler.best;
            radius *= 0.5;
        }
        self.pattern = pattern;
        [center[0], 0.0, center[1]]
    }
}

/// Places points on rings around the origin, lined up with a direction.
fn build_pattern(pattern: &mut Vec<[f64; 2]>, turn: &mut Turn, direction: [f64; 2], params: &ObstacleAvoidanceParams) {
    let divisions = params.adaptive_divisions.clamp(1, MAX_PATTERN_DIVISIONS);
    let rings = params.adaptive_rings.clamp(1, MAX_PATTERN_RINGS);
    if divisions != turn.divisions {
        let angle = (1.0 / divisions as f64) * std::f64::consts::PI * 2.0;
        *turn = Turn { divisions, whole: [angle.cos(), angle.sin()], half: [(angle * 0.5).cos(), (angle * 0.5).sin()] };
    }
    let ([cos, sin], [half_cos, half_sin]) = (turn.whole, turn.half);

    let length = dot(direction, direction).sqrt();
    let direction = if length == 0.0 {
        direction
    } else {
        let inverse = 1.0 / length;
        direction.map(|v| v * inverse)
    };

    // TypeScript keeps the pattern in a Float32Array.
    let round = |v: [f64; 2]| v.map(|v| v as f32 as f64);
    let right = |v: [f64; 2]| round([v[0] * cos + v[1] * sin, -v[0] * sin + v[1] * cos]);
    let left = |v: [f64; 2]| round([v[0] * cos - v[1] * sin, v[0] * sin + v[1] * cos]);

    // The first point stays at the center.
    pattern.clear();
    pattern.reserve(MAX_PATTERN);
    pattern.push([0.0; 2]);
    let mut add = |point: [f64; 2]| {
        pattern.push(point);
        point
    };
    for ring in 0..rings {
        let radius = (rings - ring) as f64 / rings as f64;
        let start = if ring % 2 == 0 {
            direction
        } else {
            [direction[0] * half_cos - direction[1] * half_sin, direction[0] * half_sin + direction[1] * half_cos]
        };
        let start = add(round(start.map(|v| v * radius)));
        let mut ends = [start; 2];
        for _ in (1..divisions - 1).step_by(2) {
            ends = [add(right(ends[0])), add(left(ends[1]))];
        }
        if divisions.is_multiple_of(2) {
            add(left(ends[1]));
        }
    }
}
