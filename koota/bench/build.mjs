// Bundles the benchmark like an app: a production build with the Koota optimizer.

import { fileURLToPath, pathToFileURL } from 'node:url';
import { koota as kootaPlugin } from 'koota/vite';
import inlineFunctions from 'unplugin-inline-functions/vite';
import { build } from 'vite';
import { constantFunctions } from '../vite/constant-functions.ts';
import { inlineConstants } from '../vite/inline-constants.ts';
import { wrapIndices } from '../vite/wrap-indices.ts';

const path = (relative) => fileURLToPath(new URL(relative, import.meta.url));

// KOOTA=<folder> selects a Koota build and its optimizer. COLUMNS=0 disables compiled column walks.
// WRAP=0 leaves loop counters unchanged.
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
            inlineFunctions({ include: ['src/**/*.ts'], cwd: path('../'), budget: false, cache: false }),
            process.env.WRAP !== '0' && wrapIndices((file) => file.startsWith(path('../src/'))),
            koota({ optimize: optimize && { columns: process.env.COLUMNS !== '0' } }),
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
