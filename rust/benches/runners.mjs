// Runs the benchmarks of one implementation, and returns the results by name. Used by run.mjs and ../../koota/bench/run.mjs.

import { execFileSync } from 'node:child_process';
import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
import { build } from 'esbuild';

const root = fileURLToPath(new URL('../../', import.meta.url));

/** Reads `[filter] [--json results.json] [--repeat times] [--quick] [--wasm]` from the command line. */
export function parseArgs() {
    const args = process.argv.slice(2);
    const jsonIndex = args.indexOf('--json');
    const [, jsonPath] = jsonIndex === -1 ? [] : args.splice(jsonIndex, 2);
    const repeatIndex = args.indexOf('--repeat');
    const [, repeat = 1] = repeatIndex === -1 ? [] : args.splice(repeatIndex, 2);
    const quick = args.includes('--quick');
    const wasm = args.includes('--wasm');
    return { filter: args.find((arg) => !arg.startsWith('--')) ?? '', jsonPath, repeat: Number(repeat), quick, wasm };
}

/**
 * Calls each of the functions that run benchmarks in turn, `repeat` times, and keeps the fastest result of every benchmark.
 * That leaves out the times when another program was busy.
 */
export async function runInTurns(repeat, runs) {
    const fastest = runs.map(() => new Map());
    for (let i = 0; i < repeat; i++) {
        for (const [k, run] of runs.entries()) {
            for (const [name, result] of await run()) {
                const before = fastest[k].get(name);
                if (before && before.check !== result.check) throw new Error(`${name} has a different result every time`);
                if (!before || result.ns < before.ns) fastest[k].set(name, result);
            }
        }
    }
    return fastest;
}

/** Runs a program that prints a line of JSON per benchmark. */
export function run(command, args, cwd, quick, variables = {}) {
    const env = { ...process.env, BENCH_QUICK: quick ? '1' : '0', ...variables };
    const stdout = execFileSync(command, args, { cwd, env, encoding: 'utf8', stdio: ['ignore', 'pipe', 'inherit'] });
    const lines = stdout.split('\n').filter((line) => line.startsWith('{'));
    return new Map(lines.map((line) => JSON.parse(line)).map((result) => [result.name, result]));
}

/** Calls `f` with a new folder, and deletes it afterwards. */
export async function withTemporaryFolder(f) {
    const dir = mkdtempSync(join(tmpdir(), 'navcat-bench-'));
    try {
        return await f(dir);
    } finally {
        rmSync(dir, { recursive: true });
    }
}

export function runTypeScript(filter, quick) {
    // Bundled like in an app. Running the sources with tsx would be slower, because it keeps the names of functions.
    return withTemporaryFolder(async (dir) => {
        const outfile = join(dir, 'compare.mjs');
        await build({
            entryPoints: [join(root, 'rust/benches/compare.ts')],
            outfile,
            bundle: true,
            platform: 'node',
            format: 'esm',
            target: 'es2022',
            alias: { navcat: join(root, 'src/index.ts'), 'navcat/blocks': join(root, 'blocks/index.ts') },
            define: { 'import.meta.url': JSON.stringify(pathToFileURL(join(root, 'rust/tests/parity/scenes.ts')).href) },
        });
        return run(process.execPath, [outfile, filter], root, quick);
    });
}

export function runRust(filter, quick) {
    return run('cargo', ['bench', '--quiet', '--bench', 'compare', '--', filter], join(root, 'rust'), quick);
}

/** Like `runRust`, with a build in which the compiler doesn't turn loops into SIMD instructions. */
export function runScalarRust(filter, quick) {
    const target = join(process.env.CARGO_TARGET_DIR ?? join(root, 'rust/target'), 'scalar');
    const args = ['bench', '--quiet', '--target-dir', target, '--bench', 'compare', '--', filter];
    return run('cargo', args, join(root, 'rust'), quick, { RUSTFLAGS: '-C no-vectorize-loops -C no-vectorize-slp' });
}

/**
 * Like `runRust`, with the same benchmarks as WebAssembly in V8, which is what Rust is on the web. Needs
 * `rustup target add wasm32-wasip1`. There are no threads there, so builds on all cores use one.
 */
export function runWasmRust(filter, quick) {
    const args = ['bench', '--quiet', '--no-run', '--bench', 'compare', '--target', 'wasm32-wasip1'];
    const cwd = join(root, 'rust');
    const built = execFileSync('cargo', [...args, '--message-format', 'json'], { cwd, encoding: 'utf8' });
    const lines = built.split('\n').filter((line) => line.startsWith('{'));
    const module = lines.map((line) => JSON.parse(line)).find((message) => message.executable)?.executable;
    if (!module) throw new Error('cargo did not build the benchmarks for wasm32-wasip1');
    return run(process.execPath, ['--no-warnings', join(root, 'rust/benches/wasi.mjs'), module, filter], root, quick);
}

export function formatTime(ns) {
    const [value, unit] = ns < 1e3 ? [ns, 'ns'] : ns < 1e6 ? [ns / 1e3, 'µs'] : [ns / 1e6, 'ms'];
    return `${value >= 100 ? value.toFixed(0) : value.toPrecision(3)} ${unit}`;
}
