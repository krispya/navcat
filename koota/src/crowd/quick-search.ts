import type { Entity, World } from 'koota';
import { queryActions } from '../query/actions';
import { QuickSearch } from './traits';

/** The search for paths that are looked for right away. Searches keep a lot of memory, so a world has none until an agent needs it. */
export function takeQuickSearch(world: World): Entity {
    const search = world.queryFirst(QuickSearch);
    if (search !== undefined) return search;
    const taken = queryActions(world).takeSlicedSearch();
    taken.add(QuickSearch);
    return taken;
}
