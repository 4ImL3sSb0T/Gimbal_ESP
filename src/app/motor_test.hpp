#pragma once

/**
 * App-layer axis-0 FOC bring-up test (detailed logs).
 * Skips axis 1. Uses motor_service_init_axes(0x01).
 * Blocks until sequence finishes; shell stays available after.
 */
void app_motor_test_run(void);
