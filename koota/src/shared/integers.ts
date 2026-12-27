// V8 has an instruction for `Math.min` and `Math.max` of floating-point numbers. For integers it makes a branch, which is slow
// when it is hard to predict which one is smaller. These use the sign of the difference instead. When it is easy to predict, or
// when each result is needed for the next one, `Math.min` and `Math.max` are faster.
//
// Only for whole numbers with a difference that fits in 32 bits.

export function minInt(a: number, b: number): number {
    const difference = (a - b) | 0;
    return (b + (difference & (difference >> 31))) | 0;
}

export function maxInt(a: number, b: number): number {
    const difference = (a - b) | 0;
    return (a - (difference & (difference >> 31))) | 0;
}

/**
 * A whole number that fits in 32 bits.
 *
 * The `wrapIndices` plugin in the `vite` folder makes V8 treat a parameter or a variable of this type as an integer from the
 * start: `function f(count: int)` begins with `count = count | 0`. Otherwise V8 checks again that it is one at every use
 * inside a loop. So the value has to be a whole number.
 */
export type int = number;
