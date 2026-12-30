import { type Entity, Not, R, Self, system, type World } from 'koota';
import { type Vec3, vec3 } from 'math';
import { closestOnPoly, createNearestPoly, findNearestPoly } from '../../nav-mesh/closest';
import { isPoly, isValid } from '../../nav-mesh/nav-mesh';
import { NO_REF, nodeRow, polyRow } from '../../nav-mesh/nodes';
import { NavMesh } from '../../nav-mesh/traits';
import { canEnter } from '../../nav-mesh/traversal';
import { queryActions } from '../../query/actions';
import { Failed, InProgress, Unreachable } from '../../query/traits';
import { copyRefs, isFiniteVec3, pushRef, type RefList } from '../../shared/lists';
import { firstOf, fixStart, isPathValid, lastOf, optimizePath, resetPath } from '../corridor';
import {
    Agent,
    AgentOrder,
    Corridor,
    Crowd,
    CrowdScratch,
    Following,
    Idle,
    Locomotion,
    Lost,
    Motion,
    Navigation,
    OffNavMesh,
    PathFilter,
    Requested,
    Steered,
    Target,
    Waiting,
    Walking,
    Walls,
} from '../traits';

/** How many nodes of a corridor are checked for changes to the nav mesh. */
const CHECK_LOOK_AHEAD = 10;
/** Agents that can't reach their target try again after this many seconds. */
const REPLAN_DELAY = 1;
/** Seconds between two attempts to find a shorter path nearby. */
const OPTIMIZE_TOPOLOGY_DELAY = 0.5;

const position = vec3.create();
const target = vec3.create();
const corridorEnd = vec3.create();
const nearest = createNearestPoly();

/** Finds a new place or path for agents after the nav mesh changed. */
export const checkPaths = system((world, dt: number) => {
    const navMesh = world.get(NavMesh)!;
    const { maxAgentRadius } = world.get(Crowd)!;
    const halfExtents = vec3.fromValues(maxAgentRadius, maxAgentRadius, maxAgentRadius);
    world
        .query(Walking, Target, Corridor, R(PathFilter), Motion, Walls, Self)
        .each((goal, corridor, filter, motion, walls, agent) => {
            const { path } = corridor;
            goal.pathTime += dt;
            let isReplan = false;
            if (nodeRow(navMesh, firstOf(path)) === -1) {
                walls.count = 0;
                walls.polyCount = 0;
                motion.position.read(position);
                if (!findNearestPoly(nearest, world, position, halfExtents, filter)) {
                    Locomotion.enter(agent, OffNavMesh);
                    corridor.position.write(position);
                    corridor.target.write(position);
                    resetPath(path, NO_REF);
                    return;
                }
                fixStart(path, nearest.ref);
                corridor.position.write(nearest.position);
                motion.position.write(nearest.position);
                isReplan = true;
            }
            if (agent.has(Idle) || agent.has(Steered)) return;

            const goalRow = nodeRow(navMesh, goal.ref);
            const canEnterGoal =
                goalRow !== -1 && canEnter(navMesh, goalRow, filter.includeFlags, filter.excludeFlags, filter.passes);
            if (!agent.has(Lost) && !canEnterGoal) {
                goal.position.read(target);
                if (!findNearestPoly(nearest, world, target, halfExtents, filter)) {
                    Navigation.enter(agent, Idle);
                    goal.ref = NO_REF;
                    motion.position.read(position);
                    corridor.position.write(position);
                    corridor.target.write(position);
                    resetPath(path, NO_REF);
                    return;
                }
                goal.ref = nearest.ref;
                goal.position.write(nearest.position);
                isReplan = true;
            }

            if (!isPathValid(navMesh, path, CHECK_LOOK_AHEAD, filter)) isReplan = true;
            const endsEarly = path.length < CHECK_LOOK_AHEAD && lastOf(path) !== goal.ref;
            if (agent.has(Following) && endsEarly && goal.pathTime > REPLAN_DELAY) isReplan = true;
            if (isReplan) Navigation.enter(agent, Requested({ isReplan: true }));
        });
});

/** Optimizes the path of the agent that waited the longest. */
export const optimizeTopology = system((world, dt: number) => {
    let longest: Entity | null = null;
    let longestTime = 0;
    let longestOrder = 0;
    world
        .query(Walking, Not(Idle), Not(Steered), Target, R(Agent), R(AgentOrder), Self)
        .each((goal, { optimizeTopology }, { order }, agent) => {
            if (!optimizeTopology) return;
            goal.optimizeTime += dt;
            const time = goal.optimizeTime;
            if (time < OPTIMIZE_TOPOLOGY_DELAY) return;
            if (longest === null || time > longestTime || (time === longestTime && order < longestOrder)) {
                longest = agent;
                longestTime = time;
                longestOrder = order;
            }
        });
    if (longest === null) return;
    const agent = longest as Entity;
    const { position: start, target: end, path } = agent.get(Corridor)!;
    optimizePath(world, world.get(CrowdScratch)!, path, start as Vec3, end as Vec3, agent.get(PathFilter)!);
    agent.set(Target, { optimizeTime: 0 });
});

/** Looks for the paths of agents with a new target, and continues the longer searches. */
export const findPaths = system((world, dt: number) => {
    world.query(Target, Waiting).each((goal) => {
        goal.pathTime += dt;
    });
    // Searches change the state of the agents, which a walk would hold back. So these are loops over lists.
    for (const agent of world.query(Target, Requested, Not(OffNavMesh)).toArray()) startPath(world, agent);
    // Agents that waited the longest go first.
    const waiting = world.query(Target, Waiting).toArray().sort(byTurn);
    const { maxIterationsPerAgent, maxIterationsPerUpdate } = world.get(Crowd)!;
    let remaining = maxIterationsPerUpdate;
    for (const agent of waiting) {
        if (remaining === 0) break;
        remaining -= continuePath(world, agent, Math.min(remaining, maxIterationsPerAgent));
    }
});

function byTurn(a: Entity, b: Entity): number {
    return b.get(Target)!.pathTime - a.get(Target)!.pathTime || a.get(AgentOrder)!.order - b.get(AgentOrder)!.order;
}

/** Looks for a path for a moment, and starts to follow what was found. If there is more to find, the agent waits for it. */
function startPath(world: World, agent: Entity) {
    const { startSlicedSearch, updateSlicedSearch, finishSlicedSearch, finishPartialSearch } = queryActions(world);
    const navMesh = world.get(NavMesh)!;
    const { quickSearchIterations } = world.get(Crowd)!;
    const { search, path: found } = world.get(CrowdScratch)!;
    const { isReplan } = agent.get(Requested)!;
    const { ref: endRef, position: end } = agent.get(Target)!;
    const { position: start } = agent.get(Motion)!;
    const { path } = agent.get(Corridor)!;
    const first = firstOf(path);
    startSlicedSearch(search, first, endRef, start as Vec3, end as Vec3, agent.get(PathFilter)!);
    updateSlicedSearch(search, quickSearchIterations);
    if (isReplan) finishPartialSearch(found, search, path);
    else finishSlicedSearch(found, search);

    const { nodes } = found;
    trimConnections(world, nodes);
    const last = lastOf(nodes);
    const isComplete = last === endRef && nodes.length > 0;
    if (isComplete) {
        vec3.copy(corridorEnd, end as Vec3);
    } else {
        const poly = nodes.length === 0 ? -1 : polyRow(navMesh, last);
        if (poly === -1) {
            vec3.copy(corridorEnd, start as Vec3);
            resetPath(nodes, first);
        } else {
            closestOnPoly(navMesh, corridorEnd, poly, end as Vec3);
        }
    }
    copyRefs(path, nodes);
    agent.set(Corridor, { target: corridorEnd });
    agent.set(Walls, { count: 0, polyCount: 0 });
    agent.set(Target, { isPartial: false });

    if (isComplete) {
        agent.set(Target, { pathTime: 0 });
        Navigation.enter(agent, Following);
        return;
    }
    if (isValid(world, lastOf(path)) && isValid(world, endRef) && isFiniteVec3(end as Vec3)) {
        Navigation.enter(agent, Waiting({ startRef: lastOf(path), start: vec3.clone(corridorEnd), isReplan }));
        return;
    }
    agent.set(Target, { pathTime: 0 });
    Navigation.enter(agent, Lost);
}

/** Continues the search from the end of the path so far. Returns how many iterations it took. */
function continuePath(world: World, agent: Entity, iterations: number): number {
    if (iterations === 0) return 0;
    const { takeSlicedSearch, startSlicedSearch, updateSlicedSearch, finishSlicedSearch } = queryActions(world);
    const { startRef, start, isReplan, search: started } = agent.get(Waiting)!;
    const { ref: endRef, position: end } = agent.get(Target)!;
    const search = started ?? takeSlicedSearch();
    if (started === null) {
        agent.set(Waiting, { search });
        startSlicedSearch(search, startRef, endRef, start as Vec3, end as Vec3, agent.get(PathFilter)!);
    }
    const used = updateSlicedSearch(search, iterations);
    if (search.has(InProgress)) return used;

    // Leaving `Waiting` gives the search back, see `releasePathSearches`.
    if (search.has(Failed)) {
        agent.set(Target, { pathTime: 0, isPartial: false });
        Navigation.enter(agent, Lost);
        return used;
    }
    const { path: found } = world.get(CrowdScratch)!;
    agent.set(Target, { isPartial: search.has(Unreachable) });
    if (finishSlicedSearch(found, search) && extendPath(world, agent, end as Vec3, endRef)) {
        agent.set(Target, { pathTime: 0 });
        agent.set(Walls, { count: 0, polyCount: 0 });
        Navigation.enter(agent, Following);
    } else {
        // Without a way to use the path, try again.
        Navigation.enter(agent, Requested({ isReplan }));
    }
    return used;
}

/** Searches keep a lot of memory, so agents take turns. This gives them back, also when an agent is destroyed. */
export function releasePathSearches(world: World) {
    world.onRemove(Waiting, (agent) => {
        const { search } = agent.get(Waiting)!;
        if (search !== null) queryActions(world).releaseSlicedSearch(search);
    });
}

/** Adds the path that was found to the end of a corridor. In the meantime, the agent moved along it. */
function extendPath(world: World, agent: Entity, end: Vec3, endRef: number): boolean {
    const navMesh = world.get(NavMesh)!;
    const { path: found, merged } = world.get(CrowdScratch)!;
    const { nodes } = found;
    const { path } = agent.get(Corridor)!;
    trimConnections(world, nodes);
    if (lastOf(path) !== nodes.refs[0]) return false;
    copyRefs(merged, path);
    merged.length--;
    for (let i = 0; i < nodes.length; i++) pushRef(merged, nodes.refs[i]);
    if (path.length > 1) removeTrackbacks(merged);

    const last = lastOf(merged);
    if (last === endRef) {
        vec3.copy(corridorEnd, end);
    } else {
        const poly = polyRow(navMesh, last);
        if (poly === -1) return false;
        closestOnPoly(navMesh, corridorEnd, poly, end);
    }
    agent.set(Corridor, { target: corridorEnd });
    copyRefs(path, merged);
    return true;
}

/** A path that doesn't reach its target can end on an off-mesh connection, but there is nowhere to stand on those. */
function trimConnections(world: World, path: RefList) {
    while (path.length > 1 && isValid(world, lastOf(path)) && !isPoly(world, lastOf(path))) path.length--;
}

/** Removes steps back to the node before. */
function removeTrackbacks(path: RefList) {
    const { refs } = path;
    let i = 1;
    while (i + 1 < path.length) {
        if (refs[i - 1] === refs[i + 1]) {
            refs.copyWithin(i - 1, i + 1, path.length);
            path.length -= 2;
            i = Math.max(i, 2) - 1;
        } else {
            i++;
        }
    }
}
