use super::local_boundary::LocalBoundary;
use super::obstacle_avoidance::{Body, ObstacleAvoidance, ObstacleAvoidanceParams};
use super::path_corridor::PathCorridor;
use crate::math::{Vec3, add, distance, is_finite, length, lerp, normalize, scale, scale_and_add, sub};
use crate::query::{
    NavMesh, NavMeshQuery, NodePath, NodeRef, PathPoint, QueryFilter, RaycastResult, SlicedSearch, SlicedStatus,
    SurfaceMove, WallSegment,
};

/// Obstacle avoidance considers this many agents, the nearest ones.
const MAX_AVOIDED: usize = 32;
const MAX_CORNERS: usize = 3;
/// How many nodes of a corridor are checked for changes to the nav mesh.
const CHECK_LOOK_AHEAD: usize = 10;
/// Agents that can't reach their target try again after this many seconds.
const REPLAN_DELAY: f64 = 1.0;
/// Seconds between two attempts to find a shorter path nearby.
const OPTIMIZE_TOPOLOGY_DELAY: f64 = 0.5;
/// Seconds to cross an off-mesh connection.
const CROSSING_DURATION: f64 = 0.5;
const COLLISION_ITERATIONS: usize = 4;
const COLLISION_RESOLVE_FACTOR: f64 = 0.7;

/// Identifies an agent in a [`Crowd`]. Ids aren't reused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct AgentId(u32);

/// How an agent moves. Distances and speeds are in world units and seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AgentParams {
    pub radius: f64,
    pub height: f64,
    pub max_acceleration: f64,
    pub max_speed: f64,
    /// how far to look for other agents and walls
    pub collision_query_range: f64,
    /// How far to look for shortcuts. 30 times the radius when there is no value.
    pub path_optimization_range: Option<f64>,
    /// how strongly `separate` keeps agents apart
    pub separation_weight: f64,
    /// start turning before reaching a corner
    pub anticipate_turns: bool,
    /// steer around other agents and walls
    pub avoid_obstacles: bool,
    /// keep a distance from other agents
    pub separate: bool,
    /// take shortcuts to corners that can be seen
    pub optimize_visibility: bool,
    /// look for shorter paths nearby from time to time
    pub optimize_topology: bool,
    pub obstacle_avoidance: ObstacleAvoidanceParams,
    /// Cross off-mesh connections in a straight line. Otherwise the agent waits in [`AgentState::OffMesh`] until
    /// [`Crowd::complete_off_mesh_connection`] is called.
    pub auto_traverse_off_mesh_connections: bool,
}

impl Default for AgentParams {
    fn default() -> Self {
        Self {
            radius: 0.3,
            height: 1.8,
            max_acceleration: 8.0,
            max_speed: 3.5,
            collision_query_range: 3.0,
            path_optimization_range: None,
            separation_weight: 2.0,
            anticipate_turns: true,
            avoid_obstacles: true,
            separate: true,
            optimize_visibility: true,
            optimize_topology: true,
            obstacle_avoidance: ObstacleAvoidanceParams::default(),
            auto_traverse_off_mesh_connections: true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AgentState {
    /// not on the nav mesh
    Invalid,
    Walking,
    /// crossing an off-mesh connection
    OffMesh,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TargetState {
    /// nowhere to go
    None,
    /// moves with a given velocity
    Velocity,
    /// has a new target, the next update looks for a path
    Requested,
    /// follows the start of the path while the rest is being computed
    WaitingForPath,
    /// follows the path
    Following,
    /// there is no path
    Failed,
}

/// An agent crossing an off-mesh connection.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crossing {
    /// seconds since the start
    pub time: f64,
    pub start: Vec3,
    pub end: Vec3,
    pub connection: NodeRef,
}

/// The agents around an agent are a range in [`Crowd::neighbours`].
#[derive(Clone, Copy, Debug)]
struct Neighbour {
    index: u32,
    distance_sqr: f64,
}

#[derive(Clone, Debug)]
pub struct Agent<F> {
    id: AgentId,
    pub params: AgentParams,
    state: AgentState,
    position: Vec3,
    velocity: Vec3,
    desired_velocity: Vec3,
    /// after avoiding obstacles
    new_velocity: Vec3,

    target_state: TargetState,
    target_ref: NodeRef,
    /// the position to go to, or the velocity
    target: Vec3,
    /// the target didn't change, only the path to it
    is_replan: bool,
    is_partial: bool,
    /// seconds since the path was requested or found
    path_time: f64,
    optimize_time: f64,

    corridor: PathCorridor,
    corners: Vec<PathPoint>,
    boundary: LocalBoundary,
    neighbours: (u32, u32),
    crossing: Option<Crossing>,
    filter: F,
    /// where the search for the rest of the path starts, while waiting for it
    search_start: (NodeRef, Vec3),
    /// The search for the rest of the path, in the [`SearchPool`]. An agent takes one when it is its turn.
    search: Option<u32>,
}

/// The searches for the rest of a long path. They keep a lot of memory, so agents take turns: an agent takes one when
/// its search starts, and gives it back when it stops waiting for the path.
#[derive(Clone, Debug, Default)]
struct SearchPool {
    searches: Vec<SlicedSearch>,
    unused: Vec<u32>,
}

impl SearchPool {
    fn take(&mut self) -> u32 {
        self.unused.pop().unwrap_or_else(|| {
            self.searches.push(SlicedSearch::default());
            self.searches.len() as u32 - 1
        })
    }

    fn release(&mut self, search: &mut Option<u32>) {
        self.unused.extend(search.take());
    }
}

/// What queries write to, kept for the next one to avoid allocations.
#[derive(Clone, Debug, Default)]
struct Scratch {
    query: NavMeshQuery,
    /// For searches that are done within an update: the first look for a path, and looking for a shorter one.
    search: SlicedSearch,
    path: NodePath,
    merged: Vec<NodeRef>,
    moved: SurfaceMove,
    ray: RaycastResult,
    nearby: Vec<NodeRef>,
    walls: Vec<WallSegment>,
}

impl<F: QueryFilter> Agent<F> {
    pub fn id(&self) -> AgentId {
        self.id
    }

    pub fn state(&self) -> AgentState {
        self.state
    }

    pub fn position(&self) -> Vec3 {
        self.position
    }

    pub fn velocity(&self) -> Vec3 {
        self.velocity
    }

    /// The velocity for following the path, before avoiding obstacles.
    pub fn desired_velocity(&self) -> Vec3 {
        self.desired_velocity
    }

    pub fn target_state(&self) -> TargetState {
        self.target_state
    }

    /// Whether the target can't be reached. The agent goes as near as possible.
    pub fn is_path_partial(&self) -> bool {
        self.is_partial
    }

    pub fn corridor(&self) -> &PathCorridor {
        &self.corridor
    }

    /// The next corners on the path.
    pub fn corners(&self) -> &[PathPoint] {
        &self.corners
    }

    /// The walls nearby.
    pub fn boundary(&self) -> &LocalBoundary {
        &self.boundary
    }

    /// The off-mesh connection the agent is crossing.
    pub fn crossing(&self) -> Option<&Crossing> {
        self.crossing.as_ref()
    }

    pub fn filter(&self) -> &F {
        &self.filter
    }

    /// Whether the agent is within `threshold` of the end of its path.
    pub fn is_at_target(&self, threshold: f64) -> bool {
        let end = match self.corners.last() {
            Some(corner) => corner.is_end.then_some(corner.position),
            // Corners that are too close are left out, so there are none right at the end of the path.
            None => self.is_walking().then_some(self.corridor.target()),
        };
        self.target_state == TargetState::Following && end.is_some_and(|end| distance(self.position, end) <= threshold)
    }

    fn is_walking(&self) -> bool {
        self.state == AgentState::Walking
    }

    fn follows_path(&self) -> bool {
        !matches!(self.target_state, TargetState::None | TargetState::Velocity)
    }

    /// Changes what the agent does about its target. An agent that no longer waits for a path gives its search back.
    fn enter(&mut self, state: TargetState, pool: &mut SearchPool) {
        self.target_state = state;
        if state != TargetState::WaitingForPath {
            pool.release(&mut self.search);
        }
    }

    fn request(&mut self, pool: &mut SearchPool, target_ref: NodeRef, target: Vec3, is_replan: bool) {
        self.target_ref = target_ref;
        self.target = target;
        self.is_replan = is_replan;
        self.enter(TargetState::Requested, pool);
    }

    /// Finds a new place or path after the nav mesh changed.
    fn check_path(&mut self, pool: &mut SearchPool, nav_mesh: &NavMesh, half_extents: Vec3, delta_time: f64) {
        if !self.is_walking() {
            return;
        }
        self.path_time += delta_time;
        let mut replan = false;

        if !nav_mesh.is_valid(self.corridor.first()) {
            self.boundary.reset();
            let Some(nearest) = nav_mesh.find_nearest_poly(self.position, half_extents, &self.filter) else {
                self.state = AgentState::Invalid;
                self.corridor.reset(NodeRef::INVALID, self.position);
                return;
            };
            self.corridor.fix_start(nearest.node_ref, nearest.position);
            self.position = nearest.position;
            replan = true;
        }
        if !self.follows_path() {
            return;
        }

        let filter = &self.filter;
        if self.target_state != TargetState::Failed
            && !(nav_mesh.is_valid(self.target_ref) && filter.passes(nav_mesh, self.target_ref))
        {
            let Some(nearest) = nav_mesh.find_nearest_poly(self.target, half_extents, filter) else {
                self.enter(TargetState::None, pool);
                self.target_ref = NodeRef::INVALID;
                self.corridor.reset(NodeRef::INVALID, self.position);
                return;
            };
            self.target_ref = nearest.node_ref;
            self.target = nearest.position;
            replan = true;
        }

        replan |= !self.corridor.is_valid(nav_mesh, CHECK_LOOK_AHEAD, filter);
        replan |= self.target_state == TargetState::Following
            && self.path_time > REPLAN_DELAY
            && self.corridor.path().len() < CHECK_LOOK_AHEAD
            && self.corridor.last() != self.target_ref;
        if replan {
            self.request(pool, self.target_ref, self.target, true);
        }
    }

    /// Looks for a path for a moment, and starts to follow what was found. When that isn't all of it, the agent waits
    /// for a longer search from the end of the path so far.
    fn start_path(&mut self, scratch: &mut Scratch, nav_mesh: &NavMesh, iterations: usize) {
        let Scratch { search, path: found, .. } = scratch;
        let filter = &self.filter;
        let first = self.corridor.first();
        search.start(nav_mesh, first, self.target_ref, self.position, self.target, false);
        search.update(nav_mesh, filter, iterations);
        // Without a path, there are no nodes.
        if self.is_replan {
            search.finish_partial_into(found, nav_mesh, filter, self.corridor.path());
        } else {
            search.finish_into(found, nav_mesh, filter);
        }

        let path = &mut found.nodes;
        trim_connections(path);
        let is_complete = path.last() == Some(&self.target_ref);
        let mut target = self.target;
        if !is_complete {
            let nearest = path.last().and_then(|&last| nav_mesh.closest_point_on_poly(last, target));
            target = nearest.as_ref().map_or(self.position, |nearest| nearest.position);
            if nearest.is_none() {
                path.clear();
                path.push(first);
            }
        }
        self.corridor.copy_path(target, path);
        self.boundary.reset();
        self.is_partial = false;

        let last = self.corridor.last();
        if is_complete {
            self.target_state = TargetState::Following;
            self.path_time = 0.0;
        } else if nav_mesh.is_valid(last) && nav_mesh.is_valid(self.target_ref) && is_finite(self.target) {
            // The search starts when it is the turn of this agent, see `continue_path`.
            self.search_start = (last, target);
            self.target_state = TargetState::WaitingForPath;
        } else {
            self.target_state = TargetState::Failed;
            self.path_time = 0.0;
        }
    }

    /// Continues the longer search. Returns how many iterations it took.
    fn continue_path(
        &mut self,
        scratch: &mut Scratch,
        pool: &mut SearchPool,
        nav_mesh: &NavMesh,
        iterations: usize,
    ) -> usize {
        if iterations == 0 {
            return 0;
        }
        let index = self.search.unwrap_or_else(|| {
            let index = pool.take();
            let (start_ref, start) = self.search_start;
            pool.searches[index as usize].start(nav_mesh, start_ref, self.target_ref, start, self.target, false);
            index
        });
        self.search = Some(index);
        let search = &mut pool.searches[index as usize];
        let used = search.update(nav_mesh, &self.filter, iterations);
        match search.status() {
            SlicedStatus::NotStarted | SlicedStatus::InProgress => return used,
            SlicedStatus::Failed => {
                self.path_time = 0.0;
                self.is_partial = false;
                self.enter(TargetState::Failed, pool);
                return used;
            }
            SlicedStatus::Complete => self.is_partial = false,
            SlicedStatus::Partial => self.is_partial = true,
        }
        let Scratch { path: found, merged, .. } = scratch;
        if search.finish_into(found, nav_mesh, &self.filter) && self.extend_path(&mut found.nodes, merged, nav_mesh) {
            self.boundary.reset();
            self.path_time = 0.0;
            self.enter(TargetState::Following, pool);
        } else {
            // Without a way to use the path, try again.
            self.enter(TargetState::Requested, pool);
        }
        used
    }

    /// Adds the path that was found to the end of the corridor. In the meantime, the agent moved along it.
    fn extend_path(&mut self, found: &mut Vec<NodeRef>, merged: &mut Vec<NodeRef>, nav_mesh: &NavMesh) -> bool {
        trim_connections(found);
        let path = self.corridor.path();
        if found.first() != Some(&self.corridor.last()) {
            return false;
        }
        merged.clear();
        merged.extend_from_slice(&path[..path.len() - 1]);
        merged.extend_from_slice(found);
        if path.len() > 1 {
            remove_trackbacks(merged);
        }

        let mut target = self.target;
        if let Some(&last) = merged.last()
            && last != self.target_ref
        {
            let Some(nearest) = nav_mesh.closest_point_on_poly(last, target) else { return false };
            target = nearest.position;
        }
        self.corridor.copy_path(target, merged);
        true
    }

    fn update_boundary(&mut self, scratch: &mut Scratch, nav_mesh: &NavMesh) {
        if !self.is_walking() {
            return;
        }
        let filter = &self.filter;
        let range = self.params.collision_query_range;
        if distance(self.position, self.boundary.center()) > range * 0.25 || !self.boundary.is_valid(nav_mesh, filter) {
            let Scratch { query, nearby, walls, .. } = scratch;
            let first = self.corridor.first();
            self.boundary.update_with(query, nearby, walls, nav_mesh, first, self.position, range, filter);
        }
    }

    fn update_corners(&mut self, scratch: &mut Scratch, nav_mesh: &NavMesh) {
        self.corners.clear();
        self.desired_velocity = [0.0; 3];
        if !self.is_walking() || !self.follows_path() {
            return;
        }
        self.corridor.find_corners_into(&mut self.corners, nav_mesh, MAX_CORNERS);
        if self.params.optimize_visibility
            && let Some(next) = self.corners.get(1).or(self.corners.first())
        {
            let range = self.params.path_optimization_range.unwrap_or(self.params.radius * 30.0);
            self.corridor.optimize_visibility_with(&mut scratch.ray, nav_mesh, next.position, range, &self.filter);
        }
    }

    fn enter_off_mesh_connection(&mut self, nav_mesh: &NavMesh) {
        if !self.is_walking() || !self.follows_path() {
            return;
        }
        let Some(corner) = self.corners.last().filter(|corner| corner.is_off_mesh_start()) else { return };
        let radius = self.params.radius * 2.25;
        let (dx, dz) = (corner.position[0] - self.position[0], corner.position[2] - self.position[2]);
        if dx * dx + dz * dz >= radius * radius {
            return;
        }
        let Some(connection) = corner.node_ref else { return };
        if let Some(crossing) = self.corridor.move_over_off_mesh_connection(nav_mesh, connection) {
            self.state = AgentState::OffMesh;
            self.crossing = Some(Crossing { time: 0.0, start: self.position, end: crossing.end, connection });
        }
    }

    fn cross_off_mesh_connection(&mut self, delta_time: f64) {
        let Some(crossing) = &mut self.crossing else { return };
        if !self.params.auto_traverse_off_mesh_connections {
            return;
        }
        crossing.time += delta_time;
        if crossing.time >= CROSSING_DURATION {
            self.finish_crossing();
            return;
        }
        self.position = lerp(crossing.start, crossing.end, crossing.time / CROSSING_DURATION);
        self.velocity = [0.0; 3];
        self.desired_velocity = [0.0; 3];
    }

    fn finish_crossing(&mut self) -> bool {
        let Some(crossing) = self.crossing.take() else { return false };
        self.position = crossing.end;
        self.velocity = [0.0; 3];
        self.desired_velocity = [0.0; 3];
        self.state = AgentState::Walking;
        true
    }

    /// The velocity for following the path.
    fn steer(&self) -> Vec3 {
        let Some(first) = self.corners.first() else { return [0.0; 3] };
        let flat = |v: Vec3| [v[0], 0.0, v[2]];
        let mut direction = flat(sub(first.position, self.position));
        if self.params.anticipate_turns {
            let second = self.corners.get(1).unwrap_or(first);
            let mut next = flat(sub(second.position, self.position));
            let (first_length, next_length) = (length(direction), length(next));
            if next_length > 0.001 {
                next = scale(next, 1.0 / next_length);
            }
            direction = [direction[0] - next[0] * first_length * 0.5, 0.0, direction[2] - next[2] * first_length * 0.5];
        }

        // Slow down at the end of the path.
        let slow_down_radius = self.params.radius * 2.0;
        let to_end = self.corners.last().filter(|end| end.is_end).map_or(slow_down_radius, |end| {
            let (dx, dz) = (self.position[0] - end.position[0], self.position[2] - end.position[2]);
            slow_down_radius.min((dx * dx + dz * dz).sqrt())
        });
        scale(scale(normalize(direction), self.params.max_speed), to_end / slow_down_radius)
    }

    /// Changes a velocity to keep a distance from other agents.
    fn separate(&self, mut velocity: Vec3, neighbours: &[Neighbour], bodies: &[Body]) -> Vec3 {
        let range = self.params.collision_query_range;
        let inverse_range = 1.0 / range;
        let mut push = [0.0; 3];
        let mut count = 0.0;
        for neighbour in neighbours {
            let mut difference = sub(self.position, bodies[neighbour.index as usize].position);
            difference[1] = 0.0;
            let distance_sqr = difference[0] * difference[0] + difference[2] * difference[2];
            if distance_sqr < 0.00001 || distance_sqr > range * range {
                continue;
            }
            let distance = distance_sqr.sqrt();
            let relative = distance * inverse_range;
            let weight = self.params.separation_weight * (1.0 - relative * relative);
            push = scale_and_add(push, difference, weight / distance);
            count += 1.0;
        }
        if count > 0.0 {
            velocity = scale_and_add(velocity, push, 1.0 / count);
            let speed_sqr = velocity[0] * velocity[0] + velocity[1] * velocity[1] + velocity[2] * velocity[2];
            let max_sqr = self.params.max_speed * self.params.max_speed;
            if speed_sqr > max_sqr && speed_sqr > 0.0 {
                velocity = scale(velocity, (max_sqr / speed_sqr).sqrt());
            }
        }
        velocity
    }

    fn integrate(&mut self, delta_time: f64) {
        let max_change = self.params.max_acceleration * delta_time;
        let mut change = sub(self.new_velocity, self.velocity);
        let size = length(change);
        if size > max_change {
            change = scale(change, max_change / size);
        }
        self.velocity = add(self.velocity, change);
        if length(self.velocity) > 0.0001 {
            self.position = scale_and_add(self.position, self.velocity, delta_time);
        } else {
            self.velocity = [0.0; 3];
        }
    }

    /// Moves the agent back onto the nav mesh.
    fn update_corridor(&mut self, scratch: &mut Scratch, nav_mesh: &NavMesh) {
        let Scratch { query, moved, .. } = scratch;
        self.corridor.move_position_with(query, moved, nav_mesh, self.position, &self.filter);
        self.position = self.corridor.position();
        if !self.follows_path() {
            self.corridor.reset(self.corridor.first(), self.position);
        }
    }
}

/// A path that doesn't reach its target can end on an off-mesh connection, but there is nowhere to stand on those.
fn trim_connections(path: &mut Vec<NodeRef>) {
    while path.len() > 1 && path.last().is_some_and(|last| !last.is_poly()) {
        path.pop();
    }
}

/// Removes steps back to the node before.
fn remove_trackbacks(path: &mut Vec<NodeRef>) {
    let mut i = 1;
    while i + 1 < path.len() {
        if path[i - 1] == path[i + 1] {
            path.drain(i - 1..=i);
            i = i.max(2) - 1;
        } else {
            i += 1;
        }
    }
}

/// An agent in the grid used to find neighbours.
#[derive(Clone, Copy, Debug)]
struct GridEntry {
    cell: u64,
    index: u32,
    position: Vec3,
    height: f64,
}

/// Agents that move on a nav mesh and avoid each other.
///
/// Every agent has its own filter, which decides where it can go.
#[derive(Clone, Debug)]
pub struct Crowd<F> {
    /// Ordered by id. Internally, agents are referred to by their index.
    agents: Vec<Agent<F>>,
    next_id: u32,
    placement_half_extents: Vec3,
    /// How many nodes all path searches together can visit in an update.
    pub max_iterations_per_update: usize,
    /// How many nodes the path search of an agent can visit in an update.
    pub max_iterations_per_agent: usize,
    /// How many nodes to visit right after a target was set. Long paths take several updates, but agents already start
    /// moving with what was found.
    pub quick_search_iterations: usize,

    searches: SearchPool,
    // Kept for the next update to avoid allocations.
    scratch: Scratch,
    avoidance: ObstacleAvoidance,
    neighbours: Vec<Neighbour>,
    grid: Vec<GridEntry>,
    /// a copy of the part of the agents that others need
    bodies: Vec<Body>,
    displacements: Vec<Vec3>,
    waiting: Vec<u32>,
}

impl<F: QueryFilter> Crowd<F> {
    /// Agents are placed on the nav mesh if they are at most `max_agent_radius` away from it.
    pub fn new(max_agent_radius: f64) -> Self {
        Self {
            agents: Vec::new(),
            next_id: 0,
            placement_half_extents: [max_agent_radius; 3],
            max_iterations_per_update: 600,
            max_iterations_per_agent: 200,
            quick_search_iterations: 20,
            searches: SearchPool::default(),
            scratch: Scratch::default(),
            avoidance: ObstacleAvoidance::new(),
            neighbours: Vec::new(),
            grid: Vec::new(),
            bodies: Vec::new(),
            displacements: Vec::new(),
            waiting: Vec::new(),
        }
    }

    /// Adds an agent. When there is no nav mesh at its position, its state is [`AgentState::Invalid`].
    pub fn add_agent(&mut self, nav_mesh: &NavMesh, position: Vec3, params: AgentParams, filter: F) -> AgentId {
        let id = AgentId(self.next_id);
        self.next_id += 1;
        let nearest = nav_mesh.find_nearest_poly(position, self.placement_half_extents, &filter);
        let state = if nearest.is_some() { AgentState::Walking } else { AgentState::Invalid };
        let (node_ref, position) =
            nearest.map_or((NodeRef::INVALID, position), |found| (found.node_ref, found.position));
        self.agents.push(Agent {
            id,
            params,
            state,
            position,
            velocity: [0.0; 3],
            desired_velocity: [0.0; 3],
            new_velocity: [0.0; 3],
            target_state: TargetState::None,
            target_ref: NodeRef::INVALID,
            target: [0.0; 3],
            is_replan: false,
            is_partial: false,
            path_time: 0.0,
            optimize_time: 0.0,
            corridor: PathCorridor::new(node_ref, position),
            corners: Vec::new(),
            boundary: LocalBoundary::default(),
            neighbours: (0, 0),
            crossing: None,
            filter,
            search_start: (NodeRef::INVALID, [0.0; 3]),
            search: None,
        });
        id
    }

    /// Returns whether the agent existed.
    pub fn remove_agent(&mut self, id: AgentId) -> bool {
        let Some(index) = self.index(id) else { return false };
        let mut agent = self.agents.remove(index);
        self.searches.release(&mut agent.search);
        // The indices of the others changed, so what is known about who is near whom is of no use.
        self.neighbours.clear();
        true
    }

    fn index(&self, id: AgentId) -> Option<usize> {
        self.agents.binary_search_by_key(&id, |agent| agent.id).ok()
    }

    pub fn agent(&self, id: AgentId) -> Option<&Agent<F>> {
        self.index(id).map(|index| &self.agents[index])
    }

    pub fn agent_mut(&mut self, id: AgentId) -> Option<&mut Agent<F>> {
        self.index(id).map(|index| &mut self.agents[index])
    }

    /// All agents, in the order they were added.
    pub fn agents(&self) -> &[Agent<F>] {
        &self.agents
    }

    /// The agents that were near an agent in the last update.
    pub fn neighbours(&self, id: AgentId) -> impl Iterator<Item = &Agent<F>> {
        let (start, end) = self.agent(id).map_or((0, 0), |agent| agent.neighbours);
        // There are none after an agent was removed, until the next update.
        let neighbours = self.neighbours.get(start as usize..end as usize).unwrap_or_default();
        neighbours.iter().map(|neighbour| &self.agents[neighbour.index as usize])
    }

    /// Sends an agent to a position on the nav mesh. Returns whether the agent exists.
    pub fn request_move_target(&mut self, id: AgentId, target_ref: NodeRef, target: Vec3) -> bool {
        let Some(index) = self.index(id) else { return false };
        let agent = &mut self.agents[index];
        agent.request(&mut self.searches, target_ref, target, false);
        agent.is_partial = false;
        agent.path_time = 0.0;
        true
    }

    /// Moves an agent with a velocity, without a target. Returns whether the agent exists.
    pub fn request_move_velocity(&mut self, id: AgentId, velocity: Vec3) -> bool {
        let Some(index) = self.index(id) else { return false };
        let agent = &mut self.agents[index];
        agent.target = velocity;
        agent.enter(TargetState::Velocity, &mut self.searches);
        agent.target_ref = NodeRef::INVALID;
        true
    }

    /// Stops an agent. Returns whether the agent exists.
    pub fn reset_move_target(&mut self, id: AgentId) -> bool {
        let Some(index) = self.index(id) else { return false };
        let agent = &mut self.agents[index];
        agent.target_ref = NodeRef::INVALID;
        agent.target = [0.0; 3];
        agent.desired_velocity = [0.0; 3];
        agent.enter(TargetState::None, &mut self.searches);
        agent.is_partial = false;
        true
    }

    /// Puts an agent on the other side of the off-mesh connection it is crossing. For agents that don't
    /// [cross by themselves](AgentParams::auto_traverse_off_mesh_connections). Returns whether it was crossing one.
    pub fn complete_off_mesh_connection(&mut self, id: AgentId) -> bool {
        self.agent_mut(id).is_some_and(Agent::finish_crossing)
    }

    /// Moves all agents.
    pub fn update(&mut self, nav_mesh: &NavMesh, delta_time: f64) {
        for agent in &mut self.agents {
            agent.check_path(&mut self.searches, nav_mesh, self.placement_half_extents, delta_time);
        }
        self.optimize_topology(nav_mesh, delta_time);
        self.find_paths(nav_mesh, delta_time);
        self.find_neighbours();
        for agent in &mut self.agents {
            agent.update_boundary(&mut self.scratch, nav_mesh);
            agent.update_corners(&mut self.scratch, nav_mesh);
            agent.enter_off_mesh_connection(nav_mesh);
        }
        self.steer();
        self.avoid_obstacles();
        for agent in self.agents.iter_mut().filter(|agent| agent.is_walking()) {
            agent.integrate(delta_time);
        }
        self.resolve_collisions();
        for agent in &mut self.agents {
            if agent.is_walking() {
                agent.update_corridor(&mut self.scratch, nav_mesh);
            }
            agent.cross_off_mesh_connection(delta_time);
        }
    }

    /// Optimizes the path of the agent that waited the longest.
    fn optimize_topology(&mut self, nav_mesh: &NavMesh, delta_time: f64) {
        let mut longest: Option<&mut Agent<F>> = None;
        for agent in &mut self.agents {
            if !agent.is_walking() || !agent.follows_path() || !agent.params.optimize_topology {
                continue;
            }
            agent.optimize_time += delta_time;
            if agent.optimize_time >= OPTIMIZE_TOPOLOGY_DELAY
                && longest.as_ref().is_none_or(|longest| agent.optimize_time > longest.optimize_time)
            {
                longest = Some(agent);
            }
        }
        if let Some(agent) = longest {
            let Scratch { search, path, .. } = &mut self.scratch;
            agent.corridor.optimize_topology_with(search, path, nav_mesh, &agent.filter);
            agent.optimize_time = 0.0;
        }
    }

    fn find_paths(&mut self, nav_mesh: &NavMesh, delta_time: f64) {
        self.waiting.clear();
        for (index, agent) in self.agents.iter_mut().enumerate() {
            if agent.target_state == TargetState::WaitingForPath {
                agent.path_time += delta_time;
            } else if agent.target_state == TargetState::Requested && agent.state != AgentState::Invalid {
                agent.start_path(&mut self.scratch, nav_mesh, self.quick_search_iterations);
            }
            if agent.target_state == TargetState::WaitingForPath {
                self.waiting.push(index as u32);
            }
        }

        // Agents that waited the longest go first.
        let agents = &mut self.agents;
        let time = |index: u32| agents[index as usize].path_time;
        self.waiting.sort_by(|&a, &b| time(b).total_cmp(&time(a)));
        let mut remaining = self.max_iterations_per_update;
        for &index in &self.waiting {
            if remaining == 0 {
                break;
            }
            let iterations = remaining.min(self.max_iterations_per_agent);
            let agent = &mut agents[index as usize];
            remaining -= agent.continue_path(&mut self.scratch, &mut self.searches, nav_mesh, iterations);
        }
    }

    fn find_neighbours(&mut self) {
        self.neighbours.clear();
        self.grid.clear();
        let mut min = [f64::INFINITY; 2];
        let mut max = [f64::NEG_INFINITY; 2];
        let mut cell_size = 0f64;
        for (index, agent) in self.agents.iter_mut().enumerate() {
            agent.neighbours = (0, 0);
            if !agent.is_walking() {
                continue;
            }
            let position = agent.position;
            min = [min[0].min(position[0]), min[1].min(position[2])];
            max = [max[0].max(position[0]), max[1].max(position[2])];
            cell_size = cell_size.max(agent.params.collision_query_range);
            self.grid.push(GridEntry { cell: 0, index: index as u32, position, height: agent.params.height });
        }
        if cell_size < 0.01 {
            return;
        }

        // The cells are as large as the largest range, so everything in range is in the cells around an agent.
        let width = ((max[0] - min[0]) / cell_size).ceil() as u64 + 1;
        let cell = |position: Vec3| {
            let x = ((position[0] - min[0]) / cell_size) as u64;
            let z = ((position[2] - min[1]) / cell_size) as u64;
            (x, z)
        };
        for entry in &mut self.grid {
            let (x, z) = cell(entry.position);
            entry.cell = z * width + x;
        }
        self.grid.sort_unstable_by_key(|entry| (entry.cell, entry.index));

        // The agents are visited in the order of the grid, so the start of each row of cells around them only moves forward.
        let grid = &self.grid[..];
        let mut row_starts = [0; 3];
        for &GridEntry { index, position, height, .. } in grid {
            let agent = &mut self.agents[index as usize];
            let range = agent.params.collision_query_range;
            let start = self.neighbours.len() as u32;
            let (x, z) = cell(position);
            for (row, row_start) in row_starts.iter_mut().enumerate() {
                let Some(z) = (z + row as u64).checked_sub(1) else { continue };
                let first = z * width + x.saturating_sub(1);
                let last = z * width + (x + 1).min(width - 1);
                while grid.get(*row_start).is_some_and(|entry| entry.cell < first) {
                    *row_start += 1;
                }
                for other in grid[*row_start..].iter().take_while(|other| other.cell <= last) {
                    let offset = sub(position, other.position);
                    let distance_sqr = offset[0] * offset[0] + offset[1] * offset[1] + offset[2] * offset[2];
                    if distance_sqr < range * range
                        && other.index != index
                        // Skip agents above or below, for example on another floor.
                        && offset[1].abs() < (height + other.height) / 2.0
                    {
                        self.neighbours.push(Neighbour { index: other.index, distance_sqr });
                    }
                }
            }
            agent.neighbours = (start, self.neighbours.len() as u32);
        }
    }

    fn steer(&mut self) {
        self.bodies.clear();
        self.bodies.extend(self.agents.iter().map(|agent| Body {
            position: agent.position,
            velocity: agent.velocity,
            desired_velocity: agent.desired_velocity,
            radius: agent.params.radius,
        }));
        for (index, agent) in self.agents.iter_mut().enumerate() {
            let velocity = if agent.target_state == TargetState::Velocity {
                agent.target
            } else {
                let velocity = agent.steer();
                let (start, end) = agent.neighbours;
                if agent.params.separate && start != end {
                    agent.separate(velocity, &self.neighbours[start as usize..end as usize], &self.bodies)
                } else {
                    velocity
                }
            };
            agent.desired_velocity = velocity;
            self.bodies[index].desired_velocity = velocity;
        }
    }

    fn avoid_obstacles(&mut self) {
        for (agent, body) in self.agents.iter_mut().zip(&self.bodies) {
            agent.new_velocity = agent.desired_velocity;
            if !agent.is_walking() || !agent.params.avoid_obstacles {
                continue;
            }
            let avoidance = &mut self.avoidance;
            avoidance.clear();
            let (start, end) = agent.neighbours;
            let neighbours = &mut self.neighbours[start as usize..end as usize];
            if neighbours.len() > MAX_AVOIDED {
                neighbours.sort_by(|a, b| a.distance_sqr.total_cmp(&b.distance_sqr));
            }
            for neighbour in neighbours.iter().take(MAX_AVOIDED) {
                avoidance.add_body(self.bodies[neighbour.index as usize]);
            }
            for wall in agent.boundary.segments() {
                // Only walls that face the agent.
                let (p, a, b) = (agent.position, wall.start, wall.end);
                if (p[0] - a[0]) * (b[2] - a[2]) - (p[2] - a[2]) * (b[0] - a[0]) >= 0.0 {
                    avoidance.add_wall(a, b);
                }
            }
            agent.new_velocity =
                avoidance.sample_adaptive(body, agent.params.max_speed, &agent.params.obstacle_avoidance);
        }
    }

    /// Pushes overlapping agents apart.
    fn resolve_collisions(&mut self) {
        for (body, agent) in self.bodies.iter_mut().zip(&self.agents) {
            body.position = agent.position;
        }
        self.displacements.clear();
        self.displacements.resize(self.agents.len(), [0.0; 3]);
        for _ in 0..COLLISION_ITERATIONS {
            for (index, agent) in self.agents.iter().enumerate() {
                let body = &self.bodies[index];
                let mut displacement = [0.0; 3];
                let mut count = 0.0;
                // Agents that just entered an off-mesh connection push others, but aren't pushed.
                let (start, end) = if agent.is_walking() { agent.neighbours } else { (0, 0) };
                for neighbour in &self.neighbours[start as usize..end as usize] {
                    let other = &self.bodies[neighbour.index as usize];
                    let mut difference = sub(body.position, other.position);
                    difference[1] = 0.0;
                    let distance_sqr = difference[0] * difference[0] + difference[2] * difference[2];
                    let radius = body.radius + other.radius;
                    if distance_sqr > radius * radius {
                        continue;
                    }
                    let distance = distance_sqr.sqrt();
                    let push = if distance < 0.0001 {
                        // On top of each other. Step to different sides.
                        let [x, _, z] = agent.desired_velocity;
                        difference = if index as u32 > neighbour.index { [-z, 0.0, x] } else { [z, 0.0, -x] };
                        0.01
                    } else {
                        (1.0 / distance) * ((radius - distance) * 0.5) * COLLISION_RESOLVE_FACTOR
                    };
                    displacement = scale_and_add(displacement, difference, push);
                    count += 1.0;
                }
                if count > 0.0 {
                    displacement = scale(displacement, 1.0 / count);
                }
                self.displacements[index] = displacement;
            }
            for (body, displacement) in self.bodies.iter_mut().zip(&self.displacements) {
                body.position = add(body.position, *displacement);
            }
        }
        for (body, agent) in self.bodies.iter().zip(&mut self.agents) {
            agent.position = body.position;
        }
    }
}
