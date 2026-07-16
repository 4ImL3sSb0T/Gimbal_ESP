#pragma once

/**
 * App-layer standalone dual-FOC motor bring-up test.
 * Does not start IMU / gimbal / network. Uses motor_service only.
 *
 * Sequence (conservative targets for 2804):
 *   1) init + FOC task
 *   2) dump both axes
 *   3) per-axis: open-loop velocity jog (always)
 *   4) per-axis: closed-loop velocity if foc_ready
 *   5) disable all, final dump
 *
 * Blocks the calling task until finished (or init fails).
 * Shell remains usable if CLI was started before this call.
 */
void app_motor_test_run(void);
