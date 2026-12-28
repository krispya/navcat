// Two kinds of tables, and loops over their columns.
//
// A list is a table that the world owns: `world.add(Cells)`, and then `world.get(Cells)!` has `count`, `columns` and `resize`. A list
// that gets shorter keeps its memory for the next time.
//
// Nodes, tiles and searches have an identity, and others refer to them, so they are entities. All nodes have the same traits, and
// nothing else has those, so they are rows of one table in the order they were spawned. They are never destroyed one by one, which
// would move the last row to the gap, so the index of a node is its row.

import {
    type Columns,
    type ConfigurableTrait,
    type Entity,
    type ResizableTable,
    Row,
    type Trait,
    type TraitRecord,
    type World,
} from 'koota';

/** The columns of a trait: of the table it holds, or of the entities that have it. */
export type ColumnsOf<T extends Trait> = TraitRecord<T> extends ResizableTable<infer C> ? C : Columns<T>;

/**
 * Makes sure that a table has at least `count` rows, for tables that have space for more than is in use. Returns whether it got
 * more, and then it can have new arrays. At least doubles the rows, so that this doesn't happen every time.
 */
export function reserve(table: ResizableTable, count: number): boolean {
    if (table.count >= count) return false;
    table.resize(Math.max(count, table.count * 2));
    return true;
}

/**
 * The columns of a trait: of the table that the world has as this trait, or of the entities with it, which are in a single table. This
 * is the same object after adding more rows, which can replace the arrays in it.
 */
export function columnsOf<T extends Trait>(world: World, trait: T): ColumnsOf<T> {
    // A trait that is a table has a function that makes it, and one of entities has fields.
    if (typeof trait.schema === 'function') return (world.get(trait) as ResizableTable).columns as ColumnsOf<T>;
    return world.query(trait).tables()[0].table.columns as ColumnsOf<T>;
}

/** The entities of a trait that is in a single table, by row. This is the same array after spawning more. */
export function entitiesOf(world: World, trait: Trait): readonly Entity[] {
    return world.query(trait).tables()[0].archetype.entities;
}

/** Looks up the row of an entity in the table of a trait. This is the same object after spawning more. */
export function rowsByEntity(world: World, trait: Trait) {
    return world.query(trait).select(Row);
}

export type RowsByEntity = ReturnType<typeof rowsByEntity>;

/**
 * Spawns entities with `traits` until there are at least `count`. Returns whether it did, and then the columns can have new arrays.
 *
 * At least doubles them, so that they don't get new arrays every time. There can be space for more than there are entities, but
 * only what entities have is kept.
 */
export function reserveEntities(world: World, count: number, ...traits: Trait[]): boolean {
    const rows = world.query(traits[0]).length;
    if (rows >= count) return false;
    const end = Math.max(count, rows * 2);
    for (let i = rows; i < end; i++) world.spawn(...(traits as ConfigurableTrait[]));
    return true;
}

/** The columns of each trait in a list. */
type ColumnsOfEach<T extends readonly Trait[]> = { [I in keyof T]: ColumnsOf<T[I]> };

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
    /** the name of the first field of each trait, which the first maker finds out */
    let fields: string[] = [];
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
        fields = columns.map((column) => Object.keys(column)[0]);
        const outer = used;
        const dependencies: Dependency[] = [];
        used = dependencies;
        let loops: Loops;
        try {
            const copy = Math.min(copies++, makers.length - 1);
            loops = makers[copy](...(columns as unknown as ColumnsOfEach<T>), world);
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
