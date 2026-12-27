// Runs the benchmarks of compare.rs, built for `wasm32-wasip1`, in V8. Used by `runWasmRust` in runners.mjs.
//
//   node rust/benches/wasi.mjs <compare.wasm> [filter]

import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { WASI } from 'node:wasi';

const [file, filter = ''] = process.argv.slice(2);
// The benchmarks read the scenes of the tests, by the path they had when they were compiled.
const root = fileURLToPath(new URL('../../', import.meta.url)).replace(/\/$/, '');
const wasi = new WASI({
    version: 'preview1',
    args: ['compare', filter],
    env: { BENCH_QUICK: process.env.BENCH_QUICK ?? '0', NAVCAT_REUSE: process.env.NAVCAT_REUSE ?? '0' },
    preopens: { [root]: root },
});
const module = new WebAssembly.Module(readFileSync(file));
wasi.start(new WebAssembly.Instance(module, wasi.getImportObject()));
