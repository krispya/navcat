// Bundles the benchmark like an app: a production build with the Koota optimizer.

import { fileURLToPath, pathToFileURL } from 'node:url';
import { koota as kootaPlugin } from 'koota/vite';
import inlineFunctions from 'unplugin-inline-functions/vite';
import { build } from 'vite';
import { constantFunctions } from '../vite/constant-functions.ts';
import { inlineConstants } from '../vite/inline-constants.ts';
import { tableLoops } from '../vite/table-loops.ts';
import { wrapIndices } from '../vite/wrap-indices.ts';

const path = (relative) => fileURLToPath(new URL(relative, import.meta.url));

// KOOTA=<folder of a Koota build> uses that build and its plugin. COLUMNS=0 turns off the walks that the plugin writes as loops over
// columns, to see what they do. LOOPS=1 turns on the loops that are compiled for their arrays while the app runs, in a build of Koota
// that has them. PLAIN=1 leaves out `tableLoops`, which writes the copies for `overTables`, and WRAP=0 leaves out `wrapIndices`, which
// rewrites the counters of loops.
const clone = process.env.KOOTA;
const koota = clone ? (await import(`${clone}/vite.js`)).koota : kootaPlugin;

/**
 * `optimize: false` leaves out the Koota optimizer, to see what it does. `name` is a file in this folder. Returns the path of the
 * bundle.
 */
export async function buildBenchmark(outDir, { optimize = true, name = 'compare' } = {}) {
    await build({
        root: path('../'),
        configFile: false,
        logLevel: 'error',
        plugins: [
            // The loops are called through `run`, so they don't have to stay small enough for V8 to inline them.
            inlineFunctions({ include: ['src/**/*.ts'], cwd: path('../'), budget: false, cache: false }),
            process.env.PLAIN !== '1' && tableLoops((file) => file.startsWith(path('../src/')), { holders: ['loopsOf'] }),
            process.env.WRAP !== '0' && wrapIndices((file) => file.startsWith(path('../src/'))),
            koota({ optimize: optimize && { columns: process.env.COLUMNS !== '0', loops: process.env.LOOPS === '1' } }),
            ...(process.env.CONSTANTS === '0' ? [] : [inlineConstants(), constantFunctions()]),
        ],
        resolve: clone ? { alias: { koota: `${clone}/index.js` } } : {},
        define: {
            // The scenes load a file relative to their own source.
            'import.meta.url': JSON.stringify(pathToFileURL(path('../../rust/tests/parity/scenes.ts')).href),
            'process.env.NODE_ENV': '"production"',
        },
        build: {
            outDir,
            emptyOutDir: false,
            target: 'es2023',
            minify: false,
            lib: { entry: `bench/${name}.ts`, formats: ['es'], fileName: () => `${name}.mjs` },
            rolldownOptions: {
                external: [/^node:/],
                // V8 only treats top-level variables as constants when they are declared with `const`.
                output: { topLevelVar: false },
            },
        },
    });
    return `${outDir}/${name}.mjs`;
}
