/*
 * Shell helpers for dual FOC bring-up (CLI layer → motor service).
 *
 *   motor status
 *   motor enable <0|1> <0|1>
 *   motor mode <0|1> <disabled|torque|vel|angle|vel_ol|angle_ol>
 *   motor target <0|1> <float>
 */

#include <stdlib.h>
#include <string.h>

#include "service/cli/shell.h"
#include "service/cli/log/log.h"
#include "service/motor/motor_service.h"

static motor_control_mode_t parse_mode(const char *s)
{
    if (!s) {
        return MOTOR_MODE_DISABLED;
    }
    if (strcmp(s, "torque") == 0) {
        return MOTOR_MODE_TORQUE_VOLTAGE;
    }
    if (strcmp(s, "vel") == 0 || strcmp(s, "velocity") == 0) {
        return MOTOR_MODE_VELOCITY;
    }
    if (strcmp(s, "angle") == 0 || strcmp(s, "pos") == 0) {
        return MOTOR_MODE_ANGLE;
    }
    if (strcmp(s, "vel_ol") == 0) {
        return MOTOR_MODE_VELOCITY_OPENLOOP;
    }
    if (strcmp(s, "angle_ol") == 0) {
        return MOTOR_MODE_ANGLE_OPENLOOP;
    }
    return MOTOR_MODE_DISABLED;
}

static const char *mode_name(motor_control_mode_t m)
{
    switch (m) {
    case MOTOR_MODE_TORQUE_VOLTAGE: return "torque";
    case MOTOR_MODE_VELOCITY: return "vel";
    case MOTOR_MODE_ANGLE: return "angle";
    case MOTOR_MODE_VELOCITY_OPENLOOP: return "vel_ol";
    case MOTOR_MODE_ANGLE_OPENLOOP: return "angle_ol";
    default: return "disabled";
    }
}

static void print_axis(motor_axis_t axis)
{
    motor_axis_status_t st;
    if (motor_service_get_status(axis, &st) != EXIT_OK) {
        logPrintln("axis%d: status read fail", (int)axis);
        return;
    }
    logPrintln("axis%d: en=%d foc=%d ang=%.3f rad vel=%.3f rad/s tgt=%.3f",
               (int)axis,
               st.enabled ? 1 : 0,
               st.foc_ready ? 1 : 0,
               st.angle_rad,
               st.velocity_rad_s,
               st.target);
}

static int motor_cmd(int argc, char *argv[])
{
    if (!motor_service_is_ready()) {
        logPrintln("motor service not ready");
        return -1;
    }

    if (argc < 2) {
        logPrintln("usage:");
        logPrintln("  motor status");
        logPrintln("  motor enable <axis 0|1> <0|1>");
        logPrintln("  motor mode <axis> <disabled|torque|vel|angle|vel_ol|angle_ol>");
        logPrintln("  motor target <axis> <value>");
        return 0;
    }

    if (strcmp(argv[1], "status") == 0) {
        print_axis(MOTOR_AXIS_0);
        print_axis(MOTOR_AXIS_1);
        return 0;
    }

    if (argc < 4) {
        logPrintln("need more args (see: motor)");
        return -1;
    }

    const int axis_i = atoi(argv[2]);
    if (axis_i != 0 && axis_i != 1) {
        logPrintln("axis must be 0 or 1");
        return -1;
    }
    const motor_axis_t axis = (axis_i == 0) ? MOTOR_AXIS_0 : MOTOR_AXIS_1;

    if (strcmp(argv[1], "enable") == 0) {
        const bool en = atoi(argv[3]) != 0;
        exit_code_t r = motor_service_enable(axis, en);
        logPrintln("enable axis%d -> %d (%s)", axis_i, en ? 1 : 0, error_code_name(r));
        return (r == EXIT_OK) ? 0 : -1;
    }

    if (strcmp(argv[1], "mode") == 0) {
        motor_control_mode_t mode = parse_mode(argv[3]);
        exit_code_t r = motor_service_set_mode(axis, mode);
        logPrintln("mode axis%d -> %s (%s)", axis_i, mode_name(mode), error_code_name(r));
        return (r == EXIT_OK) ? 0 : -1;
    }

    if (strcmp(argv[1], "target") == 0) {
        const float t = strtof(argv[3], NULL);
        exit_code_t r = motor_service_set_target(axis, t);
        logPrintln("target axis%d -> %.4f (%s)", axis_i, t, error_code_name(r));
        return (r == EXIT_OK) ? 0 : -1;
    }

    logPrintln("unknown subcmd: %s", argv[1]);
    return -1;
}

SHELL_EXPORT_CMD(
SHELL_CMD_PERMISSION(0)|SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN)|SHELL_CMD_DISABLE_RETURN,
motor, motor_cmd, dual FOC control: status|enable|mode|target);
