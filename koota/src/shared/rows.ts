// Rows of plain arrays, for data that a build works on. Nothing here is in a world: a step takes rows and fills them.

type TypedArray = Uint8ArrayConstructor | Uint16ArrayConstructor | Int32ArrayConstructor | Float64ArrayConstructor;

export const u8 = Uint8Array;
export const u16 = Uint16Array;
export const i32 = Int32Array;
export const f64 = Float64Array;

/** A column of numbers, a column with several numbers per row, or a function that makes the value of a row. */
type Field = TypedArray | readonly [TypedArray, number] | (() => unknown);

type Column<F> = F extends readonly [infer T extends TypedArray, number]
    ? InstanceType<T>
    : F extends TypedArray
      ? InstanceType<F>
      : F extends () => infer V
        ? V[]
        : never;

type Fields = Record<string, Field>;

/**
 * Rows with a column per field. `count` is how many there are, and a column can be longer than that. Growing replaces the arrays
 * of `columns`, so read those again after `resize` or `reserve`.
 */
export type Rows<S extends Fields = Fields> = {
    count: number;
    /** how many rows the columns of numbers have space for */
    capacity: number;
    readonly columns: { [K in keyof S]: Column<S[K]> };
    readonly fields: S;
};

const isTyped = (field: Field): field is TypedArray => 'BYTES_PER_ELEMENT' in field;
const typeOf = (field: Field) => (Array.isArray(field) ? (field[0] as TypedArray) : isTyped(field) ? field : null);
const strideOf = (field: Field): number => (Array.isArray(field) ? field[1] : 1);

/** V8 reads the arrays of an object with a class of its own faster than those of an object literal that got its fields one by one. */
class Columns {}

/** Makes rows without any memory. `{ min: u16, neighbours: [i32, 4], members: (): number[] => [] }` */
export function createRows<const S extends Fields>(fields: S): Rows<S> {
    const columns = new Columns() as Record<string, unknown>;
    for (const key in fields) {
        const type = typeOf(fields[key]);
        columns[key] = type ? new type(0) : [];
    }
    return { count: 0, capacity: 0, columns, fields } as Rows<S>;
}

const PAGE = 4096;
const CACHE_LINE = 64;

/**
 * Gives the columns of numbers space for `capacity` rows, in one block of memory.
 *
 * A loop that reads and writes several columns row by row runs several times slower when they start at the same place of a page
 * of memory, which arrays of one size often do. So each large column starts a different number of cache lines into its page.
 * They share a block because only then the distance between them is known.
 */
function grow(rows: Rows, capacity: number) {
    const { columns, fields } = rows;
    const starts: number[] = [];
    let end = 0;
    let large = 0;
    for (const key in fields) {
        const type = typeOf(fields[key]);
        if (type === null) continue;
        const bytes = capacity * strideOf(fields[key]) * type.BYTES_PER_ELEMENT;
        let start = Math.ceil(end / 8) * 8;
        if (bytes >= PAGE) {
            const place = (large++ * CACHE_LINE) % PAGE;
            start += (place - (start % PAGE) + PAGE) % PAGE;
        }
        starts.push(start);
        end = start + bytes;
    }
    const buffer = new ArrayBuffer(end);
    let i = 0;
    for (const key in fields) {
        const field = fields[key];
        const type = typeOf(field);
        if (type === null) continue;
        const grown = new type(buffer, starts[i++], capacity * strideOf(field));
        grown.set(columns[key] as InstanceType<TypedArray>);
        (columns as Record<string, unknown>)[key] = grown;
    }
    rows.capacity = capacity;
}

/** Sets how many rows there are. New rows hold zeros, or what the function of their field returns. */
export function resize(rows: Rows, count: number) {
    const { columns, fields, count: before } = rows;
    if (count === before) return;
    if (count > rows.capacity) grow(rows, Math.max(4, rows.capacity * 2, count));
    for (const key in fields) {
        const field = fields[key];
        const column = columns[key];
        if (typeOf(field) === null) {
            const values = column as unknown[];
            values.length = Math.min(count, before);
            for (let row = before; row < count; row++) values.push((field as () => unknown)());
        } else if (count > before) {
            const stride = strideOf(field);
            (column as InstanceType<TypedArray>).fill(0, before * stride, count * stride);
        }
    }
    rows.count = count;
}

/**
 * Grows rows to hold at least `count`, doubling to leave space for later writes. Returns true if they grew and their arrays may have
 * changed.
 */
export function reserve(rows: Rows, count: number): boolean {
    if (rows.count >= count) return false;
    resize(rows, Math.max(count, rows.count * 2));
    return true;
}
