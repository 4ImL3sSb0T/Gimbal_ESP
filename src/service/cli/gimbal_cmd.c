/*
 * Shell: gimbal control
 *
 *   gimbal status
 *   gimbal mode <off|manual|lock|follow>
 *   gimbal set <pitch_deg> <axis1_deg>
 *   gimbal nudge <d_pitch_deg> <d_axis1_deg>
 *   gimbal level
 *   gimbal center
 *   att              — IMU attitude
 */

#include <stdlib.h>
#include <string.h>

#include "service/cli/shell.h"
#include "service/cli/log/log.h"
#include "service/gimbal/gimbal_service.h"
#include "service/imu/imu_service.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

static float deg2rad(float d)
{
    return d * (M_PI / 180.0f);
}

static float rad2deg(float r)
{
    return r * (180.0f / M_PI);
}

static const char *mode_name(gimbal_mode_t m)
{
    switch (m) {
    case GIMBAL_MODE_MANUAL: return "manual";
    case GIMBAL_MODE_LOCK: return "lock";
    case GIMBAL_MODE_FOLLOW: return "follow";
    default: return "off";
    }
}

static gimbal_mode_t parse_mode(const char *s)
{
    if (!s) {
        return GIMBAL_MODE_OFF;
    }
    if (strcmp(s, "manual") == 0) {
        return GIMBAL_MODE_MANUAL;
    }
    if (strcmp(s, "lock") == 0) {
        return GIMBAL_MODE_LOCK;
    }
    if (strcmp(s, "follow") == 0) {
        return GIMBAL_MODE_FOLLOW;
    }
    return GIMBAL_MODE_OFF;
}

static int cmd_gimbal(int argc, char *argv[])
{
    if (!gimbal_service_is_ready()) {
        logPrintln("gimbal not ready");
        return -1;
    }

    if (argc < 2) {
        logPrintln("usage:");
        logPrintln("  gimbal status");
        logPrintln("  gimbal mode <off|manual|lock|follow>");
        logPrintln("  gimbal set <pitch_deg> <axis1_deg>");
        logPrintln("  gimbal nudge <dp_deg> <d1_deg>");
        logPrintln("  gimbal level | center");
        return 0;
    }

    if (strcmp(argv[1], "status") == 0) {
        gimbal_status_t st;
        if (gimbal_service_get_status(&st) != EXIT_OK) {
            logPrintln("status fail");
            return -1;
        }
        logPrintln("mode=%s armed=%d imu=%d",
                   mode_name(st.mode), st.motors_armed ? 1 : 0, st.imu_ok ? 1 : 0);
        logPrintln("att  pitch=%.2f° axis1=%.2f°",
                   rad2deg(st.att_pitch_rad), rad2deg(st.att_axis1_rad));
        logPrintln("sp   pitch=%.2f° axis1=%.2f°",
                   rad2deg(st.sp_pitch_rad), rad2deg(st.sp_axis1_rad));
        logPrintln("joint pitch=%.2f° axis1=%.2f°",
                   rad2deg(st.joint_pitch_rad), rad2deg(st.joint_axis1_rad));
        return 0;
    }

    if (strcmp(argv[1], "mode") == 0) {
        if (argc < 3) {
            logPrintln("gimbal mode <off|manual|lock|follow>");
            return -1;
        }
        exit_code_t r = gimbal_service_set_mode(parse_mode(argv[2]));
        logPrintln("mode -> %s (%s)", argv[2], error_code_name(r));
        return (r == EXIT_OK) ? 0 : -1;
    }

    if (strcmp(argv[1], "set") == 0) {
        if (argc < 4) {
            logPrintln("gimbal set <pitch_deg> <axis1_deg>");
            return -1;
        }
        gimbal_setpoint_t sp = {
            .pitch_rad = deg2rad(strtof(argv[2], NULL)),
            .axis1_rad = deg2rad(strtof(argv[3], NULL)),
        };
        exit_code_t r = gimbal_service_set_setpoint(&sp);
        logPrintln("setpoint pitch=%.2f axis1=%.2f (%s)",
                   strtof(argv[2], NULL), strtof(argv[3], NULL), error_code_name(r));
        return (r == EXIT_OK) ? 0 : -1;
    }

    if (strcmp(argv[1], "nudge") == 0) {
        if (argc < 4) {
            logPrintln("gimbal nudge <dp_deg> <d1_deg>");
            return -1;
        }
        exit_code_t r = gimbal_service_nudge(
            deg2rad(strtof(argv[2], NULL)),
            deg2rad(strtof(argv[3], NULL)));
        logPrintln("nudge (%s)", error_code_name(r));
        return (r == EXIT_OK) ? 0 : -1;
    }

    if (strcmp(argv[1], "level") == 0) {
        exit_code_t r = gimbal_service_level_here();
        logPrintln("level here (%s)", error_code_name(r));
        return (r == EXIT_OK) ? 0 : -1;
    }

    if (strcmp(argv[1], "center") == 0) {
        exit_code_t r = gimbal_service_center();
        logPrintln("center (%s)", error_code_name(r));
        return (r == EXIT_OK) ? 0 : -1;
    }

    logPrintln("unknown: %s", argv[1]);
    return -1;
}

static int cmd_att(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if (!imu_service_is_ok()) {
        logPrintln("imu not ready");
        return -1;
    }
    imu_attitude_t a;
    if (imu_service_get_attitude(&a) != EXIT_OK || !a.valid) {
        logPrintln("attitude invalid");
        return -1;
    }
    logPrintln("roll=%.2f° pitch=%.2f° yaw=%.2f°  gyro=[%.2f %.2f %.2f] rad/s  t=%u",
               rad2deg(a.roll_rad), rad2deg(a.pitch_rad), rad2deg(a.yaw_rad),
               a.gyro_x, a.gyro_y, a.gyro_z, (unsigned)a.timestamp_ms);
    return 0;
}

SHELL_EXPORT_CMD(
SHELL_CMD_PERMISSION(0)|SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN)|SHELL_CMD_DISABLE_RETURN,
gimbal, cmd_gimbal, gimbal: status|mode|set|nudge|level|center);

SHELL_EXPORT_CMD(
SHELL_CMD_PERMISSION(0)|SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN)|SHELL_CMD_DISABLE_RETURN,
att, cmd_att, show IMU attitude);
