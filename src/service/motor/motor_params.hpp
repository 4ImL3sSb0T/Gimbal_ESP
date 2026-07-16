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
 * Gimbal tip: too high + aggressive PID → twitch / buzz.
 * Raise slowly after motion is smooth (I_max * Rs ≈ 2A * 2.3Ω ≈ 4.6V hard cap).
 */
inline constexpr float kVoltageLimit = 2.5f;

/** Sensor alignment voltage during initFOC [V] — keep low for 0.5 A class motor */
inline constexpr float kVoltageSensorAlign = 1.2f;

/** Continuous / peak current targets [A] (no shunt yet — used when R is set) */
inline constexpr float kCurrentRatedA = 0.5f;
inline constexpr float kCurrentLimitA = 0.6f;
inline constexpr float kCurrentMaxA = 1.0f;

/**
 * Motion limits / filters — gimbal wants high bandwidth.
 * AS5600 velocity is dθ/dt @ FOC rate; use light LPF only (noise vs lag trade-off).
 * fc ≈ 1/(2π·Tf): 0.005 → ~32 Hz (SimpleFOC default); 0.08 was ~2 Hz (too heavy for gimbal).
 */
inline constexpr float kVelocityLimitRadS = 10.0f;   // ~95 rpm mech
inline constexpr float kVelocityFilterTf = 0.003f;   // light filter — prioritize response

/** Velocity PID (SimpleFOC: output is voltage [V] in voltage-torque mode) */
inline constexpr float kVelPidP = 0.08f;   // was 0.2
inline constexpr float kVelPidI = 0.4f;    // was 2.0 — high I is the usual twitch cause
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
