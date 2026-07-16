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
#include "esp_simplefoc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <atomic>
#include <cmath>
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

bool valid_axis(motor_axis_t axis)
{
    return axis == MOTOR_AXIS_0 || axis == MOTOR_AXIS_1;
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

    motor.PID_velocity.P = 0.2f;
    motor.PID_velocity.I = 2.0f;
    motor.PID_velocity.D = 0.0f;
    motor.PID_velocity.output_ramp = 1000.0f;
    motor.LPF_velocity.Tf = motor_params::kVelocityFilterTf;

    motor.P_angle.P = 10.0f;
    motor.P_angle.I = 0.0f;
    motor.P_angle.D = 0.0f;
}

bool create_axis(int idx,
                 int pwm_a, int pwm_b, int pwm_c, int enable_pin, int mcpwm_group,
                 i2c_port_t i2c_port, gpio_num_t sda, gpio_num_t scl)
{
    AxisRuntime &ax = s_axis[idx];

    ax.driver = new (std::nothrow) BLDCDriver3PWM(pwm_a, pwm_b, pwm_c, enable_pin);
    // AS5600 ctor: (i2c_port, scl_io, sda_io)
    ax.sensor = new (std::nothrow) AS5600(i2c_port, scl, sda);
    ax.motor = new (std::nothrow) BLDCMotor(motor_params::kPolePairs,
                                            motor_params::kPhaseResistanceOhm,
                                            motor_params::kKvRpmPerVolt,
                                            motor_params::kPhaseInductanceH);
    if (!ax.driver || !ax.sensor || !ax.motor) {
        ESP_LOGE(TAG, "axis%d: alloc failed", idx);
        return false;
    }

    ax.sensor->init();

    ax.driver->voltage_power_supply = motor_params::kVoltageSupply;
    ax.driver->voltage_limit = motor_params::kVoltageLimit;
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

    ax.motor->linkSensor(ax.sensor);
    ax.motor->linkDriver(ax.driver);
    configure_motor_defaults(*ax.motor);

    ax.motor->init();
    const int foc_ok = ax.motor->initFOC();
    if (foc_ok == 0) {
        ESP_LOGW(TAG, "axis%d: initFOC returned 0 (alignment weak/fail) — check wiring/encoder", idx);
        ax.foc_ready = false;
    } else {
        ax.foc_ready = true;
        ESP_LOGI(TAG, "axis%d: FOC ready zero_electric_angle=%.3f", idx, ax.motor->zero_electric_angle);
    }

    apply_mode(ax, MOTOR_MODE_DISABLED);
    ax.motor->disable();
    ax.enable_request = false;
    ax.target = 0.0f;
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
        if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(2)) == pdTRUE) {
            for (int i = 0; i < motor_params::kAxisCount; ++i) {
                AxisRuntime &ax = s_axis[i];
                if (!ax.motor) {
                    continue;
                }
                if (!ax.foc_ready && !is_openloop_mode(ax.mode)) {
                    continue;
                }
                if (!ax.enable_request || ax.mode == MOTOR_MODE_DISABLED) {
                    if (ax.foc_ready) {
                        ax.motor->loopFOC();
                    }
                    ax.motor->move(0.0f);
                    continue;
                }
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

extern "C" exit_code_t motor_service_init(void)
{
    if (s_ready.load()) {
        return EXIT_ALREADY_INITIALIZED;
    }

    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) {
            return EXIT_NO_MEMORY;
        }
    }

    ESP_LOGI(TAG,
             "init dual FOC: 2804 pp=%d Rs=%.2f Ls=%.3fmH KV=%.0f Vbus=%.1f Vlim=%.1f",
             motor_params::kPolePairs,
             motor_params::kPhaseResistanceOhm,
             motor_params::kPhaseInductanceH * 1000.0f,
             motor_params::kKvRpmPerVolt,
             motor_params::kVoltageSupply,
             motor_params::kVoltageLimit);

    const bool ok0 = create_axis(0,
                                 motor_pins::kAxis0PwmA, motor_pins::kAxis0PwmB, motor_pins::kAxis0PwmC,
                                 motor_pins::kAxis0Enable, motor_pins::kAxis0McpwmGroup,
                                 motor_pins::kAxis0I2cPort, motor_pins::kAxis0EncSda, motor_pins::kAxis0EncScl);
    if (!ok0) {
        destroy_axis(s_axis[0]);
        ESP_LOGE(TAG, "axis0 init failed");
        return EXIT_HW_FAILURE;
    }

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

    s_ready.store(true);
    ESP_LOGI(TAG, "both axes constructed (foc_ready: %d, %d)",
             s_axis[0].foc_ready ? 1 : 0, s_axis[1].foc_ready ? 1 : 0);
    return EXIT_OK;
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
    if (!valid_axis(axis) || !s_ready.load()) {
        return EXIT_INVALID_PARAM;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        return EXIT_TIMEOUT;
    }
    apply_mode(s_axis[axis], mode);
    xSemaphoreGive(s_lock);
    return EXIT_OK;
}

extern "C" exit_code_t motor_service_set_target(motor_axis_t axis, float target)
{
    if (!valid_axis(axis) || !s_ready.load()) {
        return EXIT_INVALID_PARAM;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        return EXIT_TIMEOUT;
    }
    s_axis[axis].target = target;
    xSemaphoreGive(s_lock);
    return EXIT_OK;
}

extern "C" exit_code_t motor_service_enable(motor_axis_t axis, bool enable)
{
    if (!valid_axis(axis) || !s_ready.load()) {
        return EXIT_INVALID_PARAM;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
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
    if (!valid_axis(axis) || !out || !s_ready.load()) {
        return EXIT_INVALID_PARAM;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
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
