// The same system in different shapes, to see which one V8 turns into the best machine code: speed agents up and move them, like
// `integrate` in src/agents/systems.ts.
//
// Runs with `node koota/bench/walk.mjs [agents]`.

import * as koota from 'koota';
import { createWorld, f64, i32, R, system, trait, type World } from 'koota';

const State = trait({ state: i32(1) }).setStorage('table');
const Limits = trait({ maxAcceleration: f64(8), maxSpeed: f64(3.5) }).setStorage('table');
const Motion = trait({
    position: f64([0, 0, 0]),
    velocity: f64([0, 0, 0]),
    newVelocity: f64([0, 0, 0]),
}).setStorage('table');

/** Koota's cursors: every access reads the column and the row from an object. */
const each = system((world, dt: number) => {
    world.query(R(State), R(Limits), Motion).each(({ state }, { maxAcceleration }, { position, velocity, newVelocity }) => {
        if (state !== 1) return;
        const maxChange = maxAcceleration * dt;
        let x = newVelocity.$0 - velocity.$0;
        let y = newVelocity.$1 - velocity.$1;
        let z = newVelocity.$2 - velocity.$2;
        const change = Math.sqrt(x * x + y * y + z * z);
        const scale = change > maxChange ? maxChange / change : 1;
        x = velocity.$0 + x * scale;
        y = velocity.$1 + y * scale;
        z = velocity.$2 + z * scale;
        position.$0 += x * dt;
        position.$1 += y * dt;
        position.$2 += z * dt;
        velocity.$0 = x;
        velocity.$1 = y;
        velocity.$2 = z;
    });
});

/** The same with every field read once, like the loop below. */
const eachOnce = system((world, dt: number) => {
    world.query(R(State), R(Limits), Motion).each(({ state }, { maxAcceleration }, { position, velocity, newVelocity }) => {
        if (state !== 1) return;
        const maxChange = maxAcceleration * dt;
        const velocityX = velocity.$0;
        const velocityY = velocity.$1;
        const velocityZ = velocity.$2;
        let x = newVelocity.$0 - velocityX;
        let y = newVelocity.$1 - velocityY;
        let z = newVelocity.$2 - velocityZ;
        const change = Math.sqrt(x * x + y * y + z * z);
        const scale = change > maxChange ? maxChange / change : 1;
        x = velocityX + x * scale;
        y = velocityY + y * scale;
        z = velocityZ + z * scale;
        position.$0 += x * dt;
        position.$1 += y * dt;
        position.$2 += z * dt;
        velocity.$0 = x;
        velocity.$1 = y;
        velocity.$2 = z;
    });
});

/** The callback as a loop over columns. This is what a compiler could make of it. */
const LOOP = `
    for (let row = 0; row < count; row = (row + 1) | 0) {
        if (state[row] !== 1) continue;
        const i = (row * 3) | 0;
        const maxChange = maxAcceleration[row] * dt;
        const velocityX = velocity[i];
        const velocityY = velocity[(i + 1) | 0];
        const velocityZ = velocity[(i + 2) | 0];
        let x = newVelocity[i] - velocityX;
        let y = newVelocity[(i + 1) | 0] - velocityY;
        let z = newVelocity[(i + 2) | 0] - velocityZ;
        const change = Math.sqrt(x * x + y * y + z * z);
        const scale = change > maxChange ? maxChange / change : 1;
        x = velocityX + x * scale;
        y = velocityY + y * scale;
        z = velocityZ + z * scale;
        position[i] += x * dt;
        position[(i + 1) | 0] += y * dt;
        position[(i + 2) | 0] += z * dt;
        velocity[i] = x;
        velocity[(i + 1) | 0] = y;
        velocity[(i + 2) | 0] = z;
    }`;
const COLUMNS = 'state, maxAcceleration, position, velocity, newVelocity';

type Column = ArrayLike<number>;
type Loop = (count: number, dt: number, ...columns: Column[]) => void;

/** Columns in local variables. V8 checks their type and loads their address for every row. */
const runLocals: Loop = new Function('count', 'dt', COLUMNS, LOOP) as Loop;

/** Columns that are read once before the loop, so that V8 moves the checks out of it. */
const runTouched: Loop = new Function(
    'count',
    'dt',
    COLUMNS,
    `if (count === 0) return; state[0]; maxAcceleration[0]; position[0]; velocity[0]; newVelocity[0]; ${LOOP}`,
) as Loop;

const createLoopSystem = (getLoop: (columns: Column[]) => Loop) =>
    system((world: World, dt: number) => {
        for (const { table } of world.query(R(State), R(Limits), Motion).tables()) {
            const [{ state }, { maxAcceleration }, motion] = table.columns;
            const columns = [state, maxAcceleration, motion.position, motion.velocity, motion.newVelocity];
            getLoop(columns)(table.count, dt, ...columns);
        }
    });

/** Columns as constants of a function that is compiled for them. V8 builds their addresses and lengths into the code. */
const createConstants = (hasNewSource: boolean) => {
    let compiled: Column[] = [];
    let loop: Loop;
    let made = 0;
    return createLoopSystem((columns) => {
        // Koota replaces a column with a larger one when a table grows. (There is only one table here.)
        if (columns.some((column, i) => column !== compiled[i])) {
            compiled = columns;
            const names = COLUMNS.split(', ');
            const constants = names.map((name, i) => `const ${name} = columns[${i}];`).join(' ');
            // V8 keeps one function for the same source text, and only compiles for the columns of the first one. A
            // number in the text makes every one a function of its own.
            const mark = hasNewSource ? `/* ${made++} */` : '';
            loop = new Function('columns', `${constants} return function walk(count, dt) { ${mark} ${LOOP} };`)(columns);
        }
        return loop;
    });
};

const shapes: Record<string, (world: World, dt: number) => void> = {
    'cursors (each)': each,
    'cursors (each), fields read once': eachOnce,
    'columns in local variables': createLoopSystem(() => runLocals),
    'columns read once before the loop': createLoopSystem(() => runTouched),
    'columns as constants': createConstants(false),
    'columns as constants, new source each time': createConstants(true),
};

const count = Number(process.argv[3] ?? 1000);
const run = shapes[process.argv[2]];
/** With several batches, the system runs while the table still grows, so that its columns are replaced under it. */
const batches = Number(process.env.BATCHES ?? 1);
// Only in a Koota with the setting: room for this many rows from the start, so that a table that grows keeps its columns.
if (process.env.RESERVE) (koota as { setTableReserve?: (rows: number) => void }).setTableReserve?.(Number(process.env.RESERVE));
const world = createWorld();
for (let i = 0; i < count; i++) {
    const velocity = [Math.sin(i), 0, Math.cos(i)];
    const newVelocity = [Math.cos(i * 3), 0, Math.sin(i * 3)];
    world.spawn(State, Limits, Motion({ velocity, newVelocity } as object));
    if (batches > 1 && (i + 1) % Math.ceil(count / batches) === 0) run(world, 1 / 60);
}
const steps = Math.ceil(2e6 / count);
const times: number[] = [];
for (let round = 0; round < 40; round++) {
    const start = performance.now();
    for (let i = 0; i < steps; i++) run(world, 1 / 60);
    times.push(((performance.now() - start) * 1e6) / (steps * count));
}
times.sort((a, b) => a - b);
let check = 0;
for (const { table } of world.query(R(Motion)).tables()) {
    for (let i = 0; i < table.count * 3; i++) check += table.columns.position[i];
}
console.log(`${process.argv[2].padEnd(36)} ${times[times.length >> 1].toFixed(2)} ns per agent   check ${check.toFixed(6)}`);
