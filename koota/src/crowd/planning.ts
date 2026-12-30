// Looking for the path of an agent, and what the agent does with the result.

import type { Entity, World } from 'koota';
import { type Vec3, vec3 } from 'math';
import { closestOnPoly } from '../nav-mesh/closest';
import { isPoly, isValid, NO_REF, polyRow } from '../nav-mesh/nodes';
import { queryActions } from '../query/actions';
import { createNodePath } from '../query/node-path';
import { Failed, InProgress, PathFilter, Unreachable } from '../query/traits';
import { isFiniteVec3 } from '../shared/geometry';
import { copyRefs, createRefList, pushRef, type RefList } from '../shared/lists';
import { firstOf, lastOf, resetPath } from './corridor';
import { takeQuickSearch } from './quick-search';
import { Corridor, Crowd, Following, Lost, Motion, Navigation, Requested, Target, Waiting, Walls } from './traits';

// The path that a search found, and what the corridor of an agent becomes with it.
const found = createNodePath();
const merged = createRefList();

const corridorEnd = vec3.create();

/** Looks for a path for a moment, and starts to follow what was found. If there is more to find, the agent waits for it. */
export function startPath(world: World, agent: Entity) {
    const { startSlicedSearch, updateSlicedSearch, finishSlicedSearch, finishPartialSearch } = queryActions(world);
    const { quickSearchIterations } = world.get(Crowd)!;
    const search = takeQuickSearch(world);
    const { isReplan } = agent.get(Requested)!;
    const { ref: endRef, position: end } = agent.get(Target)!;
    const { position: start } = agent.get(Motion)!;
    const { path } = agent.get(Corridor)!;
    const first = firstOf(path);
    startSlicedSearch(search, first, endRef, start, end, agent.get(PathFilter)!);
    updateSlicedSearch(search, quickSearchIterations);
    if (isReplan) finishPartialSearch(found, search, path);
    else finishSlicedSearch(found, search);

    const { nodes } = found;
    trimConnections(world, nodes);
    const last = lastOf(nodes);
    const isComplete = last === endRef && nodes.length > 0;
    if (isComplete) {
        vec3.copy(corridorEnd, end);
    } else {
        const poly = nodes.length === 0 ? -1 : polyRow(world, last);
        if (poly === -1) {
            vec3.copy(corridorEnd, start);
            resetPath(nodes, first);
        } else {
            closestOnPoly(world, corridorEnd, poly, end);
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
    if (isValid(world, lastOf(path)) && isValid(world, endRef) && isFiniteVec3(end)) {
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
    const search = started === NO_REF ? takeSlicedSearch() : (started as Entity);
    if (started === NO_REF) {
        agent.set(Waiting, { search });
        startSlicedSearch(search, startRef, endRef, start, end, agent.get(PathFilter)!);
    }
    const used = updateSlicedSearch(search, iterations);
    if (search.has(InProgress)) return used;

    // Leaving `Waiting` gives the search back, see `subscribePathSearches`.
    if (search.has(Failed)) {
        agent.set(Target, { pathTime: 0, isPartial: false });
        Navigation.enter(agent, Lost);
        return used;
    }
    agent.set(Target, { isPartial: search.has(Unreachable) });
    if (finishSlicedSearch(found, search) && extendPath(world, agent, end, endRef)) {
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
        if (search !== NO_REF) queryActions(world).releaseSlicedSearch(search as Entity);
    });
}

/** Adds the path that was found to the end of a corridor. In the meantime, the agent moved along it. */
function extendPath(world: World, agent: Entity, end: Vec3, endRef: number): boolean {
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
        const poly = polyRow(world, last);
        if (poly === -1) return false;
        closestOnPoly(world, corridorEnd, poly, end);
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
