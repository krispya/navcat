// Runs the same benchmarks in TypeScript and Rust, one after the other, and prints a table. Uses every benchmark when
// there is no filter.
//
// With --wasm, also runs the Rust benchmarks as WebAssembly in V8.
//
//   node rust/benches/run.mjs [filter] [--json results.json] [--repeat times] [--quick] [--wasm]

import { writeFileSync } from 'node:fs';
import { formatTime, parseArgs, runInTurns, runRust, runTypeScript, runWasmRust } from './runners.mjs';

const { filter, jsonPath, repeat, quick, wasm: withWasm } = parseArgs();
const runs = [() => runTypeScript(filter, quick), () => runRust(filter, quick)];
if (withWasm) runs.push(() => runWasmRust(filter, quick));
const [ts, rust, wasm] = await runInTurns(repeat, runs);

let different = 0;
const rows = [];
for (const [name, result] of rust) {
    // Threads are only an option in Rust: compare with the same work on one thread.
    const other = ts.get(name) ?? ts.get(name.replace(', all cores', ''));
    if (!other && name !== 'edit/world/incremental') throw new Error(`${name} is missing in TypeScript`);
    const inV8 = wasm?.get(name);
    if (wasm && !inV8) throw new Error(`${name} is missing in WebAssembly`);
    // The original TypeScript generator only supports full builds.
    const reference = other ?? rust.get('edit/world/full');
    const same = (!reference || reference.check === result.check) && (!inV8 || inV8.check === result.check);
    if (!same) different++;
    rows.push({
        name,
        ts: other?.ns ?? null,
        rust: result.ns,
        wasm: inV8?.ns,
        speedup: other ? other.ns / result.ns : null,
        same,
    });
}
for (const name of ts.keys()) if (!rust.has(name)) throw new Error(`${name} is missing in Rust`);

const extra = withWasm ? ' Rust as WebAssembly | relative to Rust |' : '';
console.log(
    `| benchmark | TypeScript | Rust | speedup |${extra}\n| --- | ---: | ---: | ---: |${withWasm ? ' ---: | ---: |' : ''}`,
);
for (const row of rows) {
    const note = row.same ? '' : ' (different result!)';
    const inV8 = withWasm ? ` ${formatTime(row.wasm)} | ${(row.wasm / row.rust).toFixed(2)}x |` : '';
    const speedup = row.speedup === null ? '—' : `${row.speedup.toFixed(1)}x`;
    console.log(
        `| ${row.name}${note} | ${row.ts === null ? '—' : formatTime(row.ts)} | ${formatTime(row.rust)} | ${speedup} |${inV8}`,
    );
}
if (jsonPath) writeFileSync(jsonPath, `${JSON.stringify(rows, null, 2)}\n`);
if (different > 0) {
    console.error(`${different} benchmarks have different results`);
    process.exitCode = 1;
}
