/**
 * Marks a step of a build: a function with loops of its own that something calls once in a while, like once per tile.
 *
 * V8 copies a small function into its caller when it compiles the caller. A caller that runs that rarely only gets the quick
 * compiler, and a loop that was copied into it stays at that level: a filter over spans took 4.5 ns per span instead of 0.7.
 * Steps are all called from one place here, which V8 doesn't copy through, so each is compiled by itself and in full.
 */
export function step<F extends (...args: never[]) => unknown>(run: F): F {
    return ((...args: never[]) => run(...args)) as F;
}
