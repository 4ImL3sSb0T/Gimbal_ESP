/*
 * Shell: electromagnet control
 *
 *   magnet status
 *   magnet grab
 *   magnet release
 *   magnet duty <0-100>
 *   magnet demag <ms> [duty 0-100]
 */

#include <stdlib.h>
#include <string.h>

#include "service/cli/shell.h"
#include "service/cli/log/log.h"
#include "service/electromagnet/electromagnet_service.h"

static const char *state_name(magnet_state_t s)
{
    switch (s) {
    case MAGNET_STATE_HOLDING: return "holding";
    case MAGNET_STATE_DEMAG: return "demag";
    default: return "idle";
    }
}

int magnet_cmd(int argc, char *argv[])
{
    if (!electromagnet_service_is_ready()) {
        logPrintln("magnet service not ready");
        return -1;
    }

    if (argc < 2) {
        logPrintln("usage:");
        logPrintln("  magnet status");
        logPrintln("  magnet grab");
        logPrintln("  magnet release");
        logPrintln("  magnet duty <0-100>");
        logPrintln("  magnet demag <ms> [duty]");
        return 0;
    }

    if (strcmp(argv[1], "status") == 0) {
        uint32_t demag_ms = 0;
        uint8_t demag_duty = 0;
        electromagnet_service_get_demag_params(&demag_ms, &demag_duty);
        logPrintln("magnet: state=%s hold=%u%% demag=%ums@%u%%",
                   state_name(electromagnet_service_get_state()),
                   (unsigned)electromagnet_service_get_hold_duty(),
                   (unsigned)demag_ms, (unsigned)demag_duty);
        return 0;
    }

    if (strcmp(argv[1], "grab") == 0) {
        exit_code_t r = electromagnet_service_grab();
        logPrintln("grab (%s)", error_code_name(r));
        return (r == EXIT_OK) ? 0 : -1;
    }

    if (strcmp(argv[1], "release") == 0) {
        exit_code_t r = electromagnet_service_release();
        logPrintln("release (%s)", error_code_name(r));
        return (r == EXIT_OK) ? 0 : -1;
    }

    if (strcmp(argv[1], "duty") == 0) {
        if (argc < 3) {
            logPrintln("magnet duty <0-100>");
            return -1;
        }
        const int d = atoi(argv[2]);
        if (d < 0 || d > 100) {
            logPrintln("duty must be 0..100");
            return -1;
        }
        exit_code_t r = electromagnet_service_set_hold_duty((uint8_t)d);
        logPrintln("hold duty -> %d (%s)", d, error_code_name(r));
        return (r == EXIT_OK) ? 0 : -1;
    }

    if (strcmp(argv[1], "demag") == 0) {
        if (argc < 3) {
            logPrintln("magnet demag <ms> [duty]");
            return -1;
        }
        const uint32_t ms = (uint32_t)strtoul(argv[2], NULL, 10);
        uint32_t old_ms = 0;
        uint8_t duty = 0;
        electromagnet_service_get_demag_params(&old_ms, &duty);
        if (argc >= 4) {
            const int d = atoi(argv[3]);
            if (d < 0 || d > 100) {
                logPrintln("demag duty must be 0..100");
                return -1;
            }
            duty = (uint8_t)d;
        }
        exit_code_t r = electromagnet_service_set_demag_params(ms, duty);
        logPrintln("demag -> %ums@%u%% (%s)", (unsigned)ms, (unsigned)duty, error_code_name(r));
        return (r == EXIT_OK) ? 0 : -1;
    }

    logPrintln("unknown subcmd: %s", argv[1]);
    return -1;
}

SHELL_EXPORT_CMD(
SHELL_CMD_PERMISSION(0)|SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN)|SHELL_CMD_DISABLE_RETURN,
magnet, magnet_cmd, electromagnet: status|grab|release|duty|demag);
