/*
 * Shell: servo control
 *
 *   servo status
 *   servo angle <deg>
 *   servo max <180|270>
 *   servo pulse <us>
 */

#include <stdlib.h>
#include <string.h>

#include "service/cli/shell.h"
#include "service/cli/log/log.h"
#include "service/servo/servo_service.h"

int servo_cmd(int argc, char *argv[])
{
    if (!servo_service_is_ready()) {
        logPrintln("servo service not ready");
        return -1;
    }

    if (argc < 2) {
        logPrintln("usage:");
        logPrintln("  servo status");
        logPrintln("  servo angle <deg>");
        logPrintln("  servo max <180|270>");
        logPrintln("  servo pulse <us>");
        return 0;
    }

    if (strcmp(argv[1], "status") == 0) {
        logPrintln("servo: angle=%.1f deg max=%.0f pulse=%u us",
                   (double)servo_service_get_angle(),
                   (double)servo_service_get_max_angle(),
                   (unsigned)servo_service_get_pulse_us());
        return 0;
    }

    if (strcmp(argv[1], "angle") == 0) {
        if (argc < 3) {
            logPrintln("servo angle <deg>");
            return -1;
        }
        const float deg = strtof(argv[2], NULL);
        exit_code_t r = servo_service_set_angle(deg);
        logPrintln("angle -> %.1f (%s)", (double)servo_service_get_angle(), error_code_name(r));
        return (r == EXIT_OK) ? 0 : -1;
    }

    if (strcmp(argv[1], "max") == 0) {
        if (argc < 3) {
            logPrintln("servo max <180|270>");
            return -1;
        }
        const float m = strtof(argv[2], NULL);
        exit_code_t r = servo_service_set_max_angle(m);
        logPrintln("max -> %.0f (%s)", (double)servo_service_get_max_angle(), error_code_name(r));
        return (r == EXIT_OK) ? 0 : -1;
    }

    if (strcmp(argv[1], "pulse") == 0) {
        if (argc < 3) {
            logPrintln("servo pulse <us>");
            return -1;
        }
        const uint32_t us = (uint32_t)strtoul(argv[2], NULL, 10);
        exit_code_t r = servo_service_set_pulse_us(us);
        logPrintln("pulse -> %u us angle=%.1f (%s)",
                   (unsigned)servo_service_get_pulse_us(),
                   (double)servo_service_get_angle(),
                   error_code_name(r));
        return (r == EXIT_OK) ? 0 : -1;
    }

    logPrintln("unknown subcmd: %s", argv[1]);
    return -1;
}

SHELL_EXPORT_CMD(
SHELL_CMD_PERMISSION(0)|SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN)|SHELL_CMD_DISABLE_RETURN,
servo, servo_cmd, servo: status|angle|max|pulse);
