// Runs the same benchmarks in navcat, Rust with and without SIMD, and the Koota port, one after the other, and prints a table.
// Uses every benchmark when there is no filter. V8 doesn't use SIMD, so the scalar build shows how much of the difference
// comes from that. With --wasm, also runs the Rust benchmarks as WebAssembly, which is Rust in the same V8.
//
//   node koota/bench/run.mjs [filter] [--json results.json] [--repeat times] [--quick] [--wasm]

import { writeFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import {
    formatTime,
    parseArgs,
    run,
    runInTurns,
    runRust,
    runScalarRust,
    runTypeScript,
    runWasmRust,
    withTemporaryFolder,
} from '../../rust/benches/runners.mjs';
import { buildBenchmark } from './build.mjs';

const { filter, jsonPath, repeat, quick, wasm: withWasm } = parseArgs();
const [ts, rust, scalar, koota, wasm] = await withTemporaryFolder(async (dir) => {
    const bundle = await buildBenchmark(dir);
    const runs = [
        () => runTypeScript(filter, quick),
        () => runRust(filter, quick),
        () => runScalarRust(filter, quick),
        () => run(process.execPath, [bundle, filter], fileURLToPath(new URL('../', import.meta.url)), quick),
    ];
    if (withWasm) runs.push(() => runWasmRust(filter, quick));
    return runInTurns(repeat, runs);
});

let different = 0;
const rows = [];
for (const [name, result] of koota) {
    const others = [ts.get(name), rust.get(name), scalar.get(name)];
    if (wasm) others.push(wasm.get(name));
    for (const other of others) if (!other) throw new Error(`${name} is missing in one of the implementations`);
    const same = others.every((other) => other.check === result.check);
    if (!same) different++;
    const row = { name, ts: others[0].ns, rust: others[1].ns, scalar: others[2].ns, koota: result.ns, same };
    if (wasm) row.wasm = others[3].ns;
    rows.push(row);
}
for (const name of ts.keys()) if (!koota.has(name)) throw new Error(`${name} is missing in the Koota port`);

const header =
    '| benchmark | navcat | Rust | Rust without SIMD | Koota | faster than navcat | time relative to Rust | without SIMD |';
console.log(header + (withWasm ? ' Rust as WebAssembly | relative to Rust |' : ''));
console.log(`| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |${withWasm ? ' ---: | ---: |' : ''}`);
for (const { name, ts, rust, scalar, koota, wasm, same } of rows) {
    const times = [ts, rust, scalar, koota].map(formatTime).join(' | ');
    const ratios = [(ts / koota).toFixed(1), (koota / rust).toFixed(2), (koota / scalar).toFixed(2)]
        .map((x) => `${x}x`)
        .join(' | ');
    const inV8 = withWasm ? ` ${formatTime(wasm)} | ${(wasm / rust).toFixed(2)}x |` : '';
    console.log(`| ${name}${same ? '' : ' (different result!)'} | ${times} | ${ratios} |${inV8}`);
}
if (jsonPath) writeFileSync(jsonPath, `${JSON.stringify(rows, null, 2)}\n`);
if (different > 0) {
    console.error(`${different} benchmarks have different results`);
    process.exitCode = 1;
}
