import { createActions } from 'koota';
import { BuildLog, BuildTime } from './traits';

/** What to do with the log of a build. */
export const buildLogActions = createActions((world) => ({
    /** Forgets the logs and times of earlier builds. */
    clearLogs() {
        world.query(BuildLog).destroy('all');
        world.query(BuildTime).destroy('all');
    },

    warn(message: string) {
        world.spawn(BuildLog({ level: 'warning', message }));
    },

    logError(message: string) {
        world.spawn(BuildLog({ level: 'error', message }));
    },

    /** Runs `f` and records how long it took. */
    recordTime<T>(name: string, f: () => T): T {
        const start = performance.now();
        const result = f();
        world.spawn(BuildTime({ name, ms: performance.now() - start }));
        return result;
    },
}));

/** What a step of a build reports to. */
export type BuildLogger = ReturnType<typeof buildLogActions>;
