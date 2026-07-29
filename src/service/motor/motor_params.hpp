/*
 * Service: 2804 gimbal BLDC electrical / control constants (product layer).
 * Dual identical motors (axis 0 / axis 1).
 */
#pragma once

#include <cstdint>

namespace motor_params {

/** 12N14P → electrical pole pairs */
inline constexpr int kPolePairs = 7;

/** Phase resistance Rs [Ohm] (line-to-neutral equivalent used by SimpleFOC) */
inline constexpr float kPhaseResistanceOhm = 2.3f;

/** Phase inductance Ls [H] */
inline constexpr float kPhaseInductanceH = 0.86e-3f;

/** Winding (terminal) resistance for reference [Ohm] — not used by FOC directly */
inline constexpr float kWindingResistanceOhm = 5.1f;

/** Motor velocity constant [rpm/V] */
inline constexpr float kKvRpmPerVolt = 220.0f;

/**
 * Back-EMF constant from vendor table [V / (rad/s)].
 * SimpleFOC uses KV in constructor; Ke kept for documentation / custom torque models.
 */
inline constexpr float kKeVoltPerRadS = 0.0434f;

/** Flux linkage [Wb] */
inline constexpr float kFluxWb = 0.0035f;

/** Approx. stall / rated torque from table [N·m] */
inline constexpr float kTorqueNm = 0.03f;

/** Bus supply (nominal 12 V pack in 7.4–16 V range) */
inline constexpr float kVoltageSupply = 12.0f;

/**
 * Driver output voltage ceiling [V] (q-axis when using voltage torque).
 * Opened to full bus for bring-up / max authority (was 2.5 V conservative).
 * Note: high V + aggressive PID can twitch / buzz; lower again if unstable.
 */
inline constexpr float kVoltageLimit = kVoltageSupply;

/** Sensor alignment voltage during initFOC [V] — keep low for 0.5 A class motor */
inline constexpr float kVoltageSensorAlign = 1.2f;

/**
 * Continuous / peak current targets [A] (no shunt yet — used when R is set).
 * Limits opened for max authority; without current sense this is a software cap only.
 */
inline constexpr float kCurrentRatedA = 0.5f;
inline constexpr float kCurrentLimitA = 2.0f;  // was 0.6 A
inline constexpr float kCurrentMaxA = 2.0f;    // was 1.0 A

/**
 * Motion limits / filters — gimbal wants high bandwidth.
 * AS5600 velocity is dθ/dt @ FOC rate; use light LPF only (noise vs lag trade-off).
 * fc ≈ 1/(2π·Tf): 0.005 → ~32 Hz (SimpleFOC default); 0.08 was ~2 Hz (too heavy for gimbal).
 * Velocity ceiling opened (~KV*Vbus ≈ 220 rpm/V * 12 V → ~276 rad/s theoretical).
 */
inline constexpr float kVelocityLimitRadS = 300.0f;  // was 10 (~95 rpm); effectively unclipped
inline constexpr float kVelocityFilterTf = 0.003f;   // light filter — prioritize response

/** Velocity PID (SimpleFOC: output is voltage [V] in voltage-torque mode) */
inline constexpr float kVelPidP = 0.04f;   // was 0.2
inline constexpr float kVelPidI = 0.14f;    // was 2.0 — high I is the usual twitch cause
inline constexpr float kVelPidD = 0.0f;
inline constexpr float kVelPidRamp = 50.0f; // V/s slew limit (was 1000 — far too snappy)

/** Angle P controller (cascades into velocity target) */
inline constexpr float kAngleP = 4.0f;     // was 10 — lower = less hunting at hold

/** FOC loop task */
inline constexpr uint32_t kFocLoopPeriodMs = 1;  // needs CONFIG_FREERTOS_HZ=1000
inline constexpr uint32_t kFocTaskStack = 8192;
inline constexpr unsigned kFocTaskPrio = 6;
inline constexpr int kFocTaskCore = 1;  // pin away from WiFi on core 0 when possible

/** Axis count */
inline constexpr int kAxisCount = 2;

}  // namespace motor_params
