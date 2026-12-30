// Looking for the path of an agent, and what the agent does with the result.

import type { Entity, World } from 'koota';
import { type Vec3, vec3 } from 'math';
import { Motion } from '../agents/traits';
import { closestOnPoly } from '../nav-mesh/closest';
import { isPoly, isValid, polyRow } from '../nav-mesh/nodes';
import { NavMesh } from '../nav-mesh/traits';
import { queryActions } from '../query/actions';
import { Failed, InProgress, Unreachable } from '../query/traits';
import { isFiniteVec3 } from '../shared/geometry';
import { copyRefs, pushRef, type RefList } from '../shared/lists';
import { firstOf, lastOf, resetPath } from './corridor';
import { takeQuickSearch } from './scratch';
import {
    Corridor,
    Crowd,
    CrowdScratch,
    Following,
    Lost,
    Navigation,
    PathFilter,
    Requested,
    Target,
    Waiting,
    Walls,
} from './traits';

const corridorEnd = vec3.create();

/** Looks for a path for a moment, and starts to follow what was found. If there is more to find, the agent waits for it. */
export function startPath(world: World, agent: Entity) {
    const { startSlicedSearch, updateSlicedSearch, finishSlicedSearch, finishPartialSearch } = queryActions(world);
    const navMesh = world.get(NavMesh)!;
    const { quickSearchIterations } = world.get(Crowd)!;
    const search = takeQuickSearch(world);
    const { path: found } = world.get(CrowdScratch)!;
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
export function continuePath(world: World, agent: Entity, iterations: number): number {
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

    // Leaving `Waiting` gives the search back, see `subscribePathSearches`.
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
export function subscribePathSearches(world: World) {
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
