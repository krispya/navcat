import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { expect } from 'vitest';

// The digests that `rust/tests/parity/record.ts` recorded from the TypeScript implementation. The Rust port has to match
// them too.
const golden = new Map(
    readFileSync(new URL('../../rust/tests/parity/golden.txt', import.meta.url), 'utf8')
        .trim()
        .split('\n')
        .map((line) => {
            const [name, count, digest] = line.split(' ');
            return [name, `${count} ${digest}`];
        }),
);

/** Set this to a directory to write the raw values of every section, to find out what differs. */
const dumpDir = process.env.PARITY_DUMP;
if (dumpDir) mkdirSync(`${dumpDir}/koota`, { recursive: true });

function digest(values: number[]): string {
    const floats = new Float64Array(values.length);
    // Adding zero turns -0 into 0.
    for (let i = 0; i < values.length; i++) floats[i] = values[i] + 0;
    const words = new Uint32Array(floats.buffer);
    let a = 0x811c9dc5 | 0;
    let b = 0x1b873593 | 0;
    for (let i = 0; i < words.length; i++) {
        a = Math.imul(a ^ words[i], 0x01000193);
        a = (a << 13) | (a >>> 19);
        b = Math.imul((b + words[i]) | 0, 0x5bd1e995);
        b ^= b >>> 15;
    }
    const hex = (v: number) => (v >>> 0).toString(16).padStart(8, '0');
    return hex(a) + hex(b);
}

/** Collects the values of every section of a scenario, and compares them with the recorded digests. */
export class Sections {
    private values = new Map<string, number[]>();

    at(section: string): number[] {
        let values = this.values.get(section);
        if (!values) {
            values = [];
            this.values.set(section, values);
        }
        return values;
    }

    add(section: string, ...values: number[]) {
        const target = this.at(section);
        for (const value of values) target.push(value);
    }

    addAll(section: string, values: ArrayLike<number>, length = values.length) {
        const target = this.at(section);
        for (let i = 0; i < length; i++) target.push(values[i]);
    }

    /** Compares everything, and checks that no section is missing. */
    check(scenario: string, ignore: (section: string) => boolean = () => false) {
        const differences: string[] = [];
        for (const [section, values] of this.values) {
            const name = `${scenario}/${section}`;
            const expected = golden.get(name);
            const actual = `${values.length} ${digest(values)}`;
            if (expected !== actual) differences.push(`${name}: ${actual}, expected ${expected}`);
            if (dumpDir)
                writeFileSync(`${dumpDir}/koota/${name.replaceAll('/', '.')}`, `${values.map((v) => v + 0).join('\n')}\n`);
        }
        for (const name of golden.keys()) {
            const section = name.slice(scenario.length + 1);
            if (name.startsWith(`${scenario}/`) && !this.values.has(section) && !ignore(section)) {
                differences.push(`${name}: not checked`);
            }
        }
        expect(differences).toEqual([]);
        expect(this.values.size).toBeGreaterThan(0);
    }
}
