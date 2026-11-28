#ifndef TUNGSTEN_APP_H
#define TUNGSTEN_APP_H

/*
 * Application lifecycle and main loop.
 *
 *   STARTING  loaded, waiting for the user to click and for audio to
 *             actually run (browser); native skips this state.
 *   RUNNING   simulation and camera advance.
 *   PAUSED    tab hidden or window minimized: nothing advances, the
 *             audio is paused, held inputs are released. On resume the
 *             clock restarts, so the hidden time is never simulated.
 *
 * Returns the process exit code. In the browser it returns right after
 * initialization; the browser then drives the frames.
 */
int app_run(void);

#endif
