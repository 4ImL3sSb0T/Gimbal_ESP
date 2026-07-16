#pragma once

/**
 * App-layer axis-0 closed-loop FOC test only (velocity ±, angle step).
 * Requires foc_ready after init. Skips open-loop and idle sample.
 */
void app_motor_test_run(void);
