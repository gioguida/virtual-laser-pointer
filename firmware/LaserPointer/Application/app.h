/*
 * app.h -- Public entry points called from CubeMX-generated Core/Src/main.c.
 *
 * Isolates all user application logic from CubeMX generated code (D12, R8):
 * main() invokes app_init() once after peripheral setup and calls app_loop()
 * repeatedly inside its while(1) loop.
 */

#ifndef APP_H
#define APP_H

/* Initialize profiling, serial link, buttons, IMU, filters, and calibration. */
void app_init(void);

/* Execute one sample-paced iteration of the firmware finite state machine. */
void app_loop(void);

#endif /* APP_H */
