// The rows of tables whose data belongs to entities.
//
// Koota moves the last row of a table to the gap when an entity is destroyed. Here others point to the rows, like a link to the polygon
// it leads to, so rows stay where they are and get used again. The entity is what the rest of an app holds on to, and it knows
// its row.

/** Which rows are in use. */
export type RowUse = {
    /** how many rows were ever used. There are only gaps where something was removed. */
    count: number;
    /** 1 plus the row that was released last, or 0 */
    unused: number;
};

export function createRowUse(): RowUse {
    return { count: 0, unused: 0 };
}

/**
 * Takes the row that was released last, or a new one. There has to be space for it. `nextUnused` is a column with 1 plus the row that was
 * released before this one, or 0.
 */
export function takeRow(use: RowUse, nextUnused: Int32Array): number {
    if (use.unused === 0) return use.count++;
    const row = use.unused - 1;
    use.unused = nextUnused[row];
    return row;
}

export function releaseRow(use: RowUse, nextUnused: Int32Array, row: number) {
    nextUnused[row] = use.unused;
    use.unused = row + 1;
}
