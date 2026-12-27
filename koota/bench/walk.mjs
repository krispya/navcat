// Compares the shapes in walk.ts, each in its own process so that they don't affect each other's machine code.
//
//   node koota/bench/walk.mjs [agents]

import { execFileSync } from 'node:child_process';
import { mkdtempSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { buildBenchmark } from './build.mjs';

const bundle = await buildBenchmark(mkdtempSync(join(tmpdir(), 'navcat-koota-')), { name: 'walk' });
const shapes = [
    'cursors (each)',
    'cursors (each), fields read once',
    'columns in local variables',
    'columns read once before the loop',
    'columns as constants',
    'columns as constants, new source each time',
];
for (const shape of shapes) execFileSync(process.execPath, [bundle, shape, process.argv[2] ?? '1000'], { stdio: 'inherit' });
