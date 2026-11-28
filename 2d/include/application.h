#ifndef APPLICATION_H
#define APPLICATION_H

/*
 * Initializes every subsystem, runs the main loop and shuts down.
 * Returns the process exit code.
 *
 * On Emscripten the browser owns the loop, so this call does not
 * return after a successful initialization.
 */
int application_run(void);

#endif
