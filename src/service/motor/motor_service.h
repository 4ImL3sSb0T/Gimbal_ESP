#pragma once

#include "service/tools/common_def.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Axis index: 0 and 1 for dual FOC */
typedef enum {
    MOTOR_AXIS_0 = 0,
    MOTOR_AXIS_1 = 1,
} motor_axis_t;

typedef enum {
    MOTOR_MODE_DISABLED = 0,
    MOTOR_MODE_TORQUE_VOLTAGE, /**< target = A when phase R is set, else V */
    MOTOR_MODE_VELOCITY,       /**< target = rad/s */
    MOTOR_MODE_ANGLE,          /**< target = rad (shaft) */
    MOTOR_MODE_VELOCITY_OPENLOOP,
    MOTOR_MODE_ANGLE_OPENLOOP,
} motor_control_mode_t;

typedef struct {
    float angle_rad;      /**< shaft angle [rad] */
    float velocity_rad_s; /**< shaft velocity [rad/s] */
    float target;         /**< last commanded target (mode-dependent unit) */
    bool enabled;
    bool foc_ready;
} motor_axis_status_t;

/**
 * Initialize selected axes (drivers, AS5600, motors, initFOC).
 * @param axis_mask bit0 = axis0, bit1 = axis1 (e.g. 0x01 = axis0 only, 0x03 = both)
 * On hardware missing: returns EXIT_HW_FAILURE and leaves service disabled.
 */
exit_code_t motor_service_init_axes(uint32_t axis_mask);

/** Same as motor_service_init_axes(0x03) — both axes. */
exit_code_t motor_service_init(void);

/** Start 1 kHz FOC task (core 1). Call after successful init. */
exit_code_t motor_service_start(void);

exit_code_t motor_service_deinit(void);

bool motor_service_is_ready(void);

exit_code_t motor_service_set_mode(motor_axis_t axis, motor_control_mode_t mode);
exit_code_t motor_service_set_target(motor_axis_t axis, float target);
exit_code_t motor_service_enable(motor_axis_t axis, bool enable);
exit_code_t motor_service_get_status(motor_axis_t axis, motor_axis_status_t *out);

#ifdef __cplusplus
}
#endif
