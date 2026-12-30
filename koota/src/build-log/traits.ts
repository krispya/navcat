import { trait } from 'koota';

/** Something that went wrong in a build. */
export const BuildLog = trait<{ level: 'info' | 'warning' | 'error'; message: string }>({
    level: 'info',
    message: '',
});

/** How long a part of a build took. */
export const BuildTime = trait({ name: '', ms: 0 });
