import { system, type World } from 'koota';
import { BuildLog, BuildTime } from './traits';

/** Forgets the logs and times of earlier builds. */
export const clearLogs = system((world) => {
    world.query(BuildLog).destroyAll();
    world.query(BuildTime).destroyAll();
});

export function warn(world: World, message: string) {
    world.spawn(BuildLog({ level: 'warning', message }));
}

export function logError(world: World, message: string) {
    world.spawn(BuildLog({ level: 'error', message }));
}

/** Runs `f` and records how long it took. */
export function recordTime<T>(world: World, name: string, f: () => T): T {
    const start = performance.now();
    const result = f();
    world.spawn(BuildTime({ name, ms: performance.now() - start }));
    return result;
}
