// Lists as tables of Koota: every element is an entity with the same traits, and nothing else has those traits.
//
// So all elements are rows of one table, in the order they were spawned. They are never destroyed one by one, which would move
// the last row to the gap, so the index of an element is its row. A list that gets shorter keeps its entities for the next time,
// and the trait of whatever owns the list says how many are in use.

import { type Columns, type ConfigurableTrait, type Entity, Row, type Trait, type World } from 'koota';

/** The columns of a trait that is in a single table. Spawning more rows can replace them. */
export function columnsOf<T extends Trait>(world: World, trait: T): Columns<T> {
    return world.query(trait).tables()[0][0] as Columns<T>;
}

/** The entities of a trait that is in a single table, by row. This is the same array after spawning more. */
export function entitiesOf(world: World, trait: Trait): readonly Entity[] {
    return world.query(trait).tables()[0][1].entities;
}

/** Looks up the row of an entity in the table of a trait. This is the same object after spawning more. */
export function rowsByEntity(world: World, trait: Trait) {
    return world.query(trait).select(Row);
}

export type RowsByEntity = ReturnType<typeof rowsByEntity>;

/** The columns of a trait, with space for at least `count` rows. */
export function reserveColumns<T extends Trait>(world: World, count: number, trait: T): Columns<T> {
    reserveRows(world, count, trait);
    return columnsOf(world, trait);
}

/** How many rows a trait has. */
export function rowsOf(world: World, trait: Trait): number {
    return world.query(trait).length;
}

/**
 * Spawns entities with `traits` until there are at least `count`. Returns whether it did, and then the columns can be new ones.
 *
 * At least doubles the rows, so that a list that grows bit by bit doesn't get new columns every time. The columns can have more
 * space than there are rows, but only the rows are kept.
 */
export function reserveRows(world: World, count: number, ...traits: Trait[]): boolean {
    const rows = world.query(traits[0]).length;
    if (rows >= count) return false;
    const end = Math.max(count, rows * 2);
    for (let i = rows; i < end; i++) world.spawn(...(traits as ConfigurableTrait[]));
    return true;
}

/** The columns of each trait in a list. */
type ColumnsOfEach<T extends readonly Trait[]> = { [I in keyof T]: Columns<T[I]> };

/** A factory that a maker called, and the loops it got. */
type Dependency = { factory: (world: World) => unknown; loops: unknown };

/** What the maker that is running got from other factories so far, or `null` while no maker runs. */
let used: Dependency[] | null = null;

/**
 * Wraps a function that makes loops over the columns of `traits`, so that they are made once per world, and again when the
 * columns were replaced. The function gets the world after the columns.
 *
 * A maker can use the loops of others: `const { loop } = otherLoops(world)`. Its loops are then made again when those were.
 *
 * V8 compiles a loop for the exact arrays it closes over, but only while there is one closure of it. With several copies of the
 * function, the first few sets of columns get one each. The `tableLoops` plugin in the `vite` folder writes the copies. The
 * loops get the number of their copy as `copy`, and the plugin turns a call of a loop from a query into one call per copy.
 */
export function overTables<const T extends readonly Trait[], Loops>(
    traits: T,
    ...makers: ((...columns: [...ColumnsOfEach<T>, world: World]) => Loops)[]
): (world: World) => Loops {
    /** the loops of each world, the first column of each trait they were made for, and the loops of others they use */
    const made = new WeakMap<World, { loops: Loops; arrays: unknown[]; dependencies: Dependency[] }>();
    /** the name of the first field of each trait */
    const fields = traits.map((trait) => Object.keys(trait.schema)[0]);
    let copies = 0;

    /** The loops that were made last, when they are still for the columns of the world. */
    function current(world: World): Loops | undefined {
        const last = made.get(world);
        if (last === undefined) return undefined;
        for (let i = 0; i < traits.length; i++) {
            if ((columnsOf(world, traits[i]) as Record<string, unknown>)[fields[i]] !== last.arrays[i]) return undefined;
        }
        // Asking for them here is not a use by the maker that is running.
        const outer = used;
        used = null;
        let isCurrent = true;
        for (const { factory, loops } of last.dependencies) isCurrent &&= factory(world) === loops;
        used = outer;
        return isCurrent ? last.loops : undefined;
    }

    function make(world: World): Loops {
        const columns = traits.map((trait) => columnsOf(world, trait)) as Record<string, unknown>[];
        const outer = used;
        const dependencies: Dependency[] = [];
        used = dependencies;
        let loops: Loops;
        try {
            const copy = Math.min(copies++, makers.length - 1);
            loops = makers[copy](...(columns as ColumnsOfEach<T>), world);
            // For the calls that the plugin writes once per copy.
            if (typeof loops === 'object' && loops !== null) (loops as { copy?: number }).copy = copy;
        } finally {
            used = outer;
        }
        made.set(world, { loops, arrays: columns.map((column, i) => column[fields[i]]), dependencies });
        return loops;
    }

    const factory = (world: World): Loops => {
        const loops = current(world) ?? make(world);
        used?.push({ factory, loops });
        return loops;
    };
    return factory;
}

/**
 * Calls a loop, so that V8 keeps the loop a function of its own.
 *
 * The first compiler of V8 puts a small function into the code of its caller, where it loses the code that was compiled for
 * its arrays. A caller that runs once per build stays with that compiler for a long time. V8 can't do that here, because
 * this one call calls many different functions.
 *
 * For the loops that run for a row of cells or more per call. One call per row lets V8 compile a loop like any other function,
 * which a loop that only runs once per build doesn't get.
 */
export function run<Args extends number[], Result>(loop: (...args: Args) => Result, ...args: Args): Result;
// Without a rest parameter, which would make an array for every call.
export function run(loop: (...args: number[]) => unknown, a: number, b: number, c: number, d: number, e: number, f: number) {
    return loop(a, b, c, d, e, f);
}

// V8 has to see two different functions here before the first loop becomes hot. It starts to keep track of the calls after
// a function has run for a while, so two calls would not count.
const first = () => 0;
const second = () => 1;
for (let i = 0; i < 512; i++) run(i & 1 ? first : second);
