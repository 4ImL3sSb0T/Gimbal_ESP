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
 * Driver output voltage ceiling [V].
 * Rough safe bound without current sense: I_max * Rs ≈ 2 A * 2.3 Ω ≈ 4.6 V.
 * Start conservative; raise after thermal / scope checks.
 */
inline constexpr float kVoltageLimit = 4.0f;

/** Sensor alignment voltage during initFOC [V] — keep low for 0.5 A class motor */
inline constexpr float kVoltageSensorAlign = 1.5f;

/** Continuous / peak current targets [A] (no shunt yet — used when R is set) */
inline constexpr float kCurrentRatedA = 0.5f;
inline constexpr float kCurrentLimitA = 1.0f;
inline constexpr float kCurrentMaxA = 2.0f;

/** Motion limits for first bring-up */
inline constexpr float kVelocityLimitRadS = 20.0f;  // ~190 rpm mech
inline constexpr float kVelocityFilterTf = 0.02f;

/** FOC loop task */
inline constexpr uint32_t kFocLoopPeriodMs = 1;  // needs CONFIG_FREERTOS_HZ=1000
inline constexpr uint32_t kFocTaskStack = 8192;
inline constexpr unsigned kFocTaskPrio = 6;
inline constexpr int kFocTaskCore = 1;  // pin away from WiFi on core 0 when possible

/** Axis count */
inline constexpr int kAxisCount = 2;

}  // namespace motor_params
