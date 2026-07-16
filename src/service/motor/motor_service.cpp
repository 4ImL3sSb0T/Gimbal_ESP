/*
 * Service: dual BLDC FOC — 2804 (7 pp) + AS5600 (I2C) x 2 via esp_simplefoc.
 *
 * Layering:
 *   bsp/motor/motor_pins.hpp  — GPIO / I2C / MCPWM board map
 *   service/motor/...         — FOC orchestration, product params, public API
 */

#include "service/motor/motor_service.h"
#include "service/motor/motor_params.hpp"
#include "bsp/motor/motor_pins.hpp"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_simplefoc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <atomic>
#include <cmath>
#include <cinttypes>
#include <new>

static const char *TAG = "MOTOR";

namespace {

struct AxisRuntime {
    BLDCDriver3PWM *driver = nullptr;
    AS5600 *sensor = nullptr;
    BLDCMotor *motor = nullptr;
    motor_control_mode_t mode = MOTOR_MODE_DISABLED;
    float target = 0.0f;
    bool enable_request = false;
    bool foc_ready = false;
};

AxisRuntime s_axis[motor_params::kAxisCount];
std::atomic<bool> s_ready{false};
std::atomic<bool> s_task_run{false};
TaskHandle_t s_task = nullptr;
SemaphoreHandle_t s_lock = nullptr;

/** FOC task holds the mutex during loopFOC (I2C). API must wait longer than one cycle. */
static constexpr TickType_t kApiLockTicks = pdMS_TO_TICKS(300);
static constexpr TickType_t kFocLockTicks = pdMS_TO_TICKS(2);

bool valid_axis(motor_axis_t axis)
{
    return axis == MOTOR_AXIS_0 || axis == MOTOR_AXIS_1;
}

bool axis_alive(motor_axis_t axis)
{
    return valid_axis(axis) && s_axis[axis].motor != nullptr;
}

void apply_mode(AxisRuntime &ax, motor_control_mode_t mode)
{
    if (!ax.motor) {
        return;
    }
    ax.mode = mode;
    switch (mode) {
    case MOTOR_MODE_TORQUE_VOLTAGE:
        ax.motor->controller = MotionControlType::torque;
        break;
    case MOTOR_MODE_VELOCITY:
        ax.motor->controller = MotionControlType::velocity;
        break;
    case MOTOR_MODE_ANGLE:
        ax.motor->controller = MotionControlType::angle;
        break;
    case MOTOR_MODE_VELOCITY_OPENLOOP:
        ax.motor->controller = MotionControlType::velocity_openloop;
        break;
    case MOTOR_MODE_ANGLE_OPENLOOP:
        ax.motor->controller = MotionControlType::angle_openloop;
        break;
    case MOTOR_MODE_DISABLED:
    default:
        ax.motor->controller = MotionControlType::torque;
        ax.target = 0.0f;
        break;
    }
}

void configure_motor_defaults(BLDCMotor &motor)
{
    motor.voltage_limit = motor_params::kVoltageLimit;
    motor.velocity_limit = motor_params::kVelocityLimitRadS;
    motor.current_limit = motor_params::kCurrentLimitA;
    motor.voltage_sensor_align = motor_params::kVoltageSensorAlign;
    motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
    motor.torque_controller = TorqueControlType::voltage;

    /*
     * Closed-loop twitch checklist (2804 + AS5600):
     *  - I too large → torque buzz / hunting
     *  - LPF_velocity too small → noisy dθ/dt from I2C encoder
     *  - output_ramp huge → voltage steps feel like jerks
     *  - P_angle too large → position hold oscillation
     */
    motor.PID_velocity.P = motor_params::kVelPidP;
    motor.PID_velocity.I = motor_params::kVelPidI;
    motor.PID_velocity.D = motor_params::kVelPidD;
    motor.PID_velocity.output_ramp = motor_params::kVelPidRamp;
    motor.PID_velocity.limit = motor_params::kVoltageLimit;
    motor.LPF_velocity.Tf = motor_params::kVelocityFilterTf;

    motor.P_angle.P = motor_params::kAngleP;
    motor.P_angle.I = 0.0f;
    motor.P_angle.D = 0.0f;
    motor.P_angle.output_ramp = motor_params::kVelocityLimitRadS; // limit rad/s command slew
    motor.P_angle.limit = motor_params::kVelocityLimitRadS;
}

bool create_axis(int idx,
                 int pwm_a, int pwm_b, int pwm_c, int enable_pin, int mcpwm_group,
                 i2c_port_t i2c_port, gpio_num_t sda, gpio_num_t scl)
{
    AxisRuntime &ax = s_axis[idx];
    const int64_t t0 = esp_timer_get_time();

    ESP_LOGI(TAG, "axis%d: --- create begin ---", idx);
    ESP_LOGI(TAG, "axis%d: pins PWM=%d/%d/%d EN=%d MCPWM_grp=%d I2C_port=%d SDA=%d SCL=%d",
             idx, pwm_a, pwm_b, pwm_c, enable_pin, mcpwm_group,
             static_cast<int>(i2c_port), static_cast<int>(sda), static_cast<int>(scl));
    ESP_LOGI(TAG, "axis%d: params pp=%d Rs=%.2f Ls=%.3fmH KV=%.0f Vbus=%.1f Vlim=%.1f Valign=%.1f",
             idx,
             motor_params::kPolePairs,
             motor_params::kPhaseResistanceOhm,
             motor_params::kPhaseInductanceH * 1000.0f,
             motor_params::kKvRpmPerVolt,
             motor_params::kVoltageSupply,
             motor_params::kVoltageLimit,
             motor_params::kVoltageSensorAlign);

    ESP_LOGI(TAG, "axis%d: [1/7] allocate driver/sensor/motor", idx);
    ax.driver = new (std::nothrow) BLDCDriver3PWM(pwm_a, pwm_b, pwm_c, enable_pin);
    // AS5600 ctor: (i2c_port, scl_io, sda_io)
    ax.sensor = new (std::nothrow) AS5600(i2c_port, scl, sda);
    ax.motor = new (std::nothrow) BLDCMotor(motor_params::kPolePairs,
                                            motor_params::kPhaseResistanceOhm,
                                            motor_params::kKvRpmPerVolt,
                                            motor_params::kPhaseInductanceH);
    if (!ax.driver || !ax.sensor || !ax.motor) {
        ESP_LOGE(TAG, "axis%d: alloc failed (drv=%p sens=%p mot=%p)",
                 idx, static_cast<void *>(ax.driver),
                 static_cast<void *>(ax.sensor), static_cast<void *>(ax.motor));
        return false;
    }

    ESP_LOGI(TAG, "axis%d: [2/7] AS5600 I2C init (addr 0x36 @400kHz) ...", idx);
    ax.sensor->init();
    {
        const float ang = ax.sensor->getSensorAngle();
        ESP_LOGI(TAG, "axis%d: AS5600 first sample angle=%.4f rad (%.2f deg)%s",
                 idx, ang, ang * 57.2957795f,
                 (ang < 0.0f) ? " [READ FAIL]" : "");
    }

    ax.driver->voltage_power_supply = motor_params::kVoltageSupply;
    ax.driver->voltage_limit = motor_params::kVoltageLimit;
    ESP_LOGI(TAG, "axis%d: [3/7] MCPWM driver init group=%d ...", idx, mcpwm_group);
#ifdef CONFIG_SOC_MCPWM_SUPPORTED
    if (ax.driver->init(mcpwm_group) != 1) {
        ESP_LOGE(TAG, "axis%d: MCPWM driver init failed (group=%d)", idx, mcpwm_group);
        return false;
    }
#else
    (void)mcpwm_group;
    if (ax.driver->init() != 1) {
        ESP_LOGE(TAG, "axis%d: driver init failed", idx);
        return false;
    }
#endif
    ESP_LOGI(TAG, "axis%d: MCPWM driver OK", idx);

    ESP_LOGI(TAG, "axis%d: [4/7] link sensor+driver, apply defaults", idx);
    ax.motor->linkSensor(ax.sensor);
    ax.motor->linkDriver(ax.driver);
    configure_motor_defaults(*ax.motor);

    ESP_LOGI(TAG, "axis%d: [5/7] BLDCMotor::init() ...", idx);
    ax.motor->init();
    ESP_LOGI(TAG, "axis%d: BLDCMotor::init done", idx);

    ESP_LOGW(TAG, "axis%d: [6/7] initFOC() alignment — motor may twitch; wait (need 12V + free shaft) ...",
             idx);
    const int64_t t_foc = esp_timer_get_time();
    const int foc_ok = ax.motor->initFOC();
    const float foc_ms = static_cast<float>(esp_timer_get_time() - t_foc) / 1000.0f;
    if (foc_ok == 0) {
        ESP_LOGW(TAG, "axis%d: initFOC FAIL (ret=0) after %.0f ms — check wiring/encoder/supply",
                 idx, foc_ms);
        ax.foc_ready = false;
    } else {
        ax.foc_ready = true;
        ESP_LOGI(TAG, "axis%d: initFOC OK in %.0f ms  zero_electric_angle=%.4f rad  sensor_dir=%d",
                 idx, foc_ms, ax.motor->zero_electric_angle,
                 static_cast<int>(ax.motor->sensor_direction));
    }

    ESP_LOGI(TAG, "axis%d: [7/7] disable motor, leave mode=DISABLED", idx);
    apply_mode(ax, MOTOR_MODE_DISABLED);
    ax.motor->disable();
    ax.enable_request = false;
    ax.target = 0.0f;

    const float total_ms = static_cast<float>(esp_timer_get_time() - t0) / 1000.0f;
    ESP_LOGI(TAG, "axis%d: --- create done in %.0f ms (foc_ready=%d) ---",
             idx, total_ms, ax.foc_ready ? 1 : 0);
    return true;
}

/** Free a heap object whose type is polymorphic but lacks a virtual dtor
 *  (SimpleFOC / AS5600). Call concrete destructor then release storage. */
template <typename T>
void destroy_heap(T *&ptr)
{
    if (!ptr) {
        return;
    }
    ptr->~T();
    ::operator delete(ptr);
    ptr = nullptr;
}

void destroy_axis(AxisRuntime &ax)
{
    if (ax.motor) {
        ax.motor->disable();
    }
    if (ax.driver) {
        ax.driver->deinit();
    }
    if (ax.sensor) {
        ax.sensor->deinit();
    }
    destroy_heap(ax.motor);
    destroy_heap(ax.sensor);
    destroy_heap(ax.driver);
    ax.foc_ready = false;
}

bool is_openloop_mode(motor_control_mode_t mode)
{
    return mode == MOTOR_MODE_VELOCITY_OPENLOOP || mode == MOTOR_MODE_ANGLE_OPENLOOP;
}

void foc_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "FOC task start (period=%ums core=%d)",
             static_cast<unsigned>(motor_params::kFocLoopPeriodMs),
             motor_params::kFocTaskCore);

    TickType_t last = xTaskGetTickCount();
    while (s_task_run.load()) {
        /* Per-axis critical sections so get_status can slip in between axes. */
        for (int i = 0; i < motor_params::kAxisCount; ++i) {
            if (xSemaphoreTake(s_lock, kFocLockTicks) != pdTRUE) {
                continue;
            }
            AxisRuntime &ax = s_axis[i];
            if (!ax.motor) {
                xSemaphoreGive(s_lock);
                continue;
            }
            if (!ax.foc_ready && !is_openloop_mode(ax.mode)) {
                xSemaphoreGive(s_lock);
                continue;
            }
            if (!ax.enable_request || ax.mode == MOTOR_MODE_DISABLED) {
                if (ax.foc_ready) {
                    ax.motor->loopFOC();
                }
                ax.motor->move(0.0f);
            } else {
                if (ax.foc_ready) {
                    ax.motor->loopFOC();
                }
                ax.motor->move(ax.target);
            }
            xSemaphoreGive(s_lock);
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(motor_params::kFocLoopPeriodMs));
    }

    s_task = nullptr;
    vTaskDelete(nullptr);
}

}  // namespace

extern "C" exit_code_t motor_service_init_axes(uint32_t axis_mask)
{
    if (s_ready.load()) {
        return EXIT_ALREADY_INITIALIZED;
    }
    if ((axis_mask & 0x3u) == 0) {
        ESP_LOGE(TAG, "init_axes: empty mask");
        return EXIT_INVALID_PARAM;
    }

    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) {
            return EXIT_NO_MEMORY;
        }
    }

    ESP_LOGI(TAG,
             "init FOC mask=0x%02" PRIx32 " 2804 pp=%d Rs=%.2f Ls=%.3fmH KV=%.0f Vbus=%.1f Vlim=%.1f",
             axis_mask,
             motor_params::kPolePairs,
             motor_params::kPhaseResistanceOhm,
             motor_params::kPhaseInductanceH * 1000.0f,
             motor_params::kKvRpmPerVolt,
             motor_params::kVoltageSupply,
             motor_params::kVoltageLimit);

    if (axis_mask & 0x01u) {
        const bool ok0 = create_axis(0,
                                     motor_pins::kAxis0PwmA, motor_pins::kAxis0PwmB, motor_pins::kAxis0PwmC,
                                     motor_pins::kAxis0Enable, motor_pins::kAxis0McpwmGroup,
                                     motor_pins::kAxis0I2cPort, motor_pins::kAxis0EncSda, motor_pins::kAxis0EncScl);
        if (!ok0) {
            destroy_axis(s_axis[0]);
            ESP_LOGE(TAG, "axis0 init failed");
            return EXIT_HW_FAILURE;
        }
    } else {
        ESP_LOGI(TAG, "axis0: skipped (not in mask)");
    }

    if (axis_mask & 0x02u) {
        const bool ok1 = create_axis(1,
                                     motor_pins::kAxis1PwmA, motor_pins::kAxis1PwmB, motor_pins::kAxis1PwmC,
                                     motor_pins::kAxis1Enable, motor_pins::kAxis1McpwmGroup,
                                     motor_pins::kAxis1I2cPort, motor_pins::kAxis1EncSda, motor_pins::kAxis1EncScl);
        if (!ok1) {
            destroy_axis(s_axis[1]);
            destroy_axis(s_axis[0]);
            ESP_LOGE(TAG, "axis1 init failed");
            return EXIT_HW_FAILURE;
        }
    } else {
        ESP_LOGI(TAG, "axis1: skipped (not in mask)");
    }

    s_ready.store(true);
    ESP_LOGI(TAG, "init done (foc_ready: ax0=%d ax1=%d)",
             s_axis[0].foc_ready ? 1 : 0, s_axis[1].foc_ready ? 1 : 0);
    return EXIT_OK;
}

extern "C" exit_code_t motor_service_init(void)
{
    return motor_service_init_axes(0x03u);
}

extern "C" exit_code_t motor_service_start(void)
{
    if (!s_ready.load()) {
        return EXIT_NOT_INITIALIZED;
    }
    if (s_task) {
        return EXIT_ALREADY_INITIALIZED;
    }

    s_task_run.store(true);
    BaseType_t ret = xTaskCreatePinnedToCore(
        foc_task,
        "foc_dual",
        motor_params::kFocTaskStack,
        nullptr,
        motor_params::kFocTaskPrio,
        &s_task,
        motor_params::kFocTaskCore);
    if (ret != pdPASS) {
        s_task_run.store(false);
        s_task = nullptr;
        return EXIT_FAIL;
    }
    return EXIT_OK;
}

extern "C" exit_code_t motor_service_deinit(void)
{
    s_task_run.store(false);
    for (int i = 0; i < 50 && s_task; ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
    destroy_axis(s_axis[1]);
    destroy_axis(s_axis[0]);
    s_ready.store(false);
    if (s_lock) {
        xSemaphoreGive(s_lock);
    }
    return EXIT_OK;
}

extern "C" bool motor_service_is_ready(void)
{
    return s_ready.load();
}

extern "C" exit_code_t motor_service_set_mode(motor_axis_t axis, motor_control_mode_t mode)
{
    if (!axis_alive(axis) || !s_ready.load()) {
        return EXIT_INVALID_PARAM;
    }
    if (xSemaphoreTake(s_lock, kApiLockTicks) != pdTRUE) {
        return EXIT_TIMEOUT;
    }
    apply_mode(s_axis[axis], mode);
    xSemaphoreGive(s_lock);
    return EXIT_OK;
}

extern "C" exit_code_t motor_service_set_target(motor_axis_t axis, float target)
{
    if (!axis_alive(axis) || !s_ready.load()) {
        return EXIT_INVALID_PARAM;
    }
    if (xSemaphoreTake(s_lock, kApiLockTicks) != pdTRUE) {
        return EXIT_TIMEOUT;
    }
    s_axis[axis].target = target;
    xSemaphoreGive(s_lock);
    return EXIT_OK;
}

extern "C" exit_code_t motor_service_enable(motor_axis_t axis, bool enable)
{
    if (!axis_alive(axis) || !s_ready.load()) {
        return EXIT_INVALID_PARAM;
    }
    if (xSemaphoreTake(s_lock, kApiLockTicks) != pdTRUE) {
        return EXIT_TIMEOUT;
    }
    AxisRuntime &ax = s_axis[axis];
    ax.enable_request = enable;
    if (ax.motor) {
        if (enable) {
            ax.motor->enable();
        } else {
            ax.motor->disable();
            ax.target = 0.0f;
        }
    }
    xSemaphoreGive(s_lock);
    return EXIT_OK;
}

extern "C" exit_code_t motor_service_get_status(motor_axis_t axis, motor_axis_status_t *out)
{
    if (!axis_alive(axis) || !out || !s_ready.load()) {
        return EXIT_INVALID_PARAM;
    }
    if (xSemaphoreTake(s_lock, kApiLockTicks) != pdTRUE) {
        return EXIT_TIMEOUT;
    }
    AxisRuntime &ax = s_axis[axis];
    out->enabled = ax.enable_request;
    out->foc_ready = ax.foc_ready;
    out->target = ax.target;
    if (ax.motor) {
        out->angle_rad = ax.motor->shaft_angle;
        out->velocity_rad_s = ax.motor->shaft_velocity;
    } else {
        out->angle_rad = 0.0f;
        out->velocity_rad_s = 0.0f;
    }
    xSemaphoreGive(s_lock);
    return EXIT_OK;
}
