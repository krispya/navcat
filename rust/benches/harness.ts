// Measures the benchmarks in compare.ts and in ../../koota/bench/compare.ts. Prints a line of JSON per benchmark, with a
// checksum of the results to show that every implementation did the same work.

export const only = process.argv[2] ?? '';
export const quick = process.env.BENCH_QUICK === '1';
export const WARMUP = quick ? 50 : 500;
/** `BENCH_MS` is for profiling */
export const MEASURE = Number(process.env.BENCH_MS) || (quick ? 100 : 700);
/** samples run for at least this long, so that they include garbage collection */
const SAMPLE = quick ? 2 : 10;

export const median = (values: number[]) => values.sort((a, b) => a - b)[values.length >> 1];

export const print = (name: string, ms: number, check: number) => {
    const bits = new BigUint64Array(new Float64Array([check]).buffer)[0];
    console.log(JSON.stringify({ name, ns: ms * 1e6, check: bits.toString(16) }));
};

/** `run` does `count` operations and returns a checksum */
export const bench = (name: string, count: number, run: () => number) => {
    if (!name.includes(only)) return;
    const check = run();
    let runs = 0;
    const warmupStart = performance.now();
    while (runs < (quick ? 1 : 3) || performance.now() - warmupStart < WARMUP) {
        run();
        runs++;
    }
    const perSample = Math.ceil(SAMPLE / ((performance.now() - warmupStart) / runs));
    const samples: number[] = [];
    const start = performance.now();
    while (samples.length < (quick ? 1 : 5) || performance.now() - start < MEASURE) {
        const sampleStart = performance.now();
        for (let i = 0; i < perSample; i++) sink += run();
        samples.push((performance.now() - sampleStart) / perSample / count);
    }
    print(name, median(samples), check);
};
let sink = 0;
