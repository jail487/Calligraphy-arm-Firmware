#include "homing_calibration.h"
#include "hardware_io.h"
#include "nidec_motor_driver.h"
#include "motor_config.h"
#include "robot_config.h"
#include "trajectory_planner.h"
#include "safety_manager.h"

// ==========================================================
// 歸零校正變數定義
// ==========================================================
volatile bool robot_homing_active = true;
volatile bool robot_homing_done = false;
volatile bool homing_joint1_done = false;
volatile bool homing_joint2_done = false;
volatile bool homing_joint3_done = false;
volatile bool homing_trigger_pin10 = false;
volatile bool homing_trigger_pin11 = false;
volatile bool homing_trigger_pin12 = false;
volatile bool bypass_homing = false; // 設為 false 啟用實體微動開關自動歸零校正流程

// 微動開關校正角度直接使用 homing_calibration.h / robot_config.h 定義之 SSoT 巨集

// 歸零搜尋轉速 (Joint RPM，調慢為 12 RPM 確保平穩安全觸發)
volatile int32_t home_search_rpm_m1 = 12;
volatile int32_t home_search_rpm_m2 = 12;
volatile int32_t home_search_rpm_m3 = 12;

const uint32_t homing_timeout_ms = 30000U;
const float homing_max_travel_deg = 270.0f;

#if (ACTUATOR_HARDWARE_OUTPUT_ENABLED != 0)
static uint32_t homing_start_ms = 0;
static float homing_start_theta1 = 0.0f;
static float homing_start_theta2 = 0.0f;
static float homing_start_theta3 = 0.0f;
// Provisional thresholds; require mechanical verification before powered use.
static constexpr uint32_t HOMING_SWITCH_DEBOUNCE_MS = 10U;
static constexpr uint32_t HOMING_STALL_TIMEOUT_MS = 1500U;
static constexpr float HOMING_PROGRESS_DEG = 0.1f;
static bool switch_pending[3] = {false, false, false};
static uint32_t switch_since_ms[3] = {0U, 0U, 0U};
static float progress_anchor_deg[3] = {0.0f, 0.0f, 0.0f};
static uint32_t progress_since_ms[3] = {0U, 0U, 0U};
// Runtime press/release debounce prevents repeated recalibration while held.
static bool runtime_latched[3] = {false, false, false};
static bool runtime_pending[3] = {false, false, false};
static uint32_t runtime_since_ms[3] = {0U, 0U, 0U};
// The standby motion remains in HOMING; only the third motor is driven.
static bool standby_active = false;
static bool standby_settling = false;
static bool standby_wait_still = false;
static uint32_t standby_still_ms = 0U;
static bool standby_switch_released = false;
static uint32_t standby_started_ms = 0U;
static uint32_t standby_progress_ms = 0U;
static uint32_t standby_settle_ms = 0U;
static float standby_best_deg = 0.0f;
static constexpr int32_t STANDBY_RPM = -3; // joint RPM = -18 deg/s, away from J3 home
static constexpr uint32_t STANDBY_TIMEOUT_MS = 30000U;
static constexpr uint32_t STANDBY_SETTLE_MS = 200U;
// The mechanical cam releases just after five degrees of back-off on the
// actual assembly; allow additional travel while moving away from home.
static constexpr float STANDBY_SWITCH_RELEASE_MAX_DEG = 10.0f;

static bool Homing_RefreshFeedback(void) {
  Motor_t *motors[3] = {&motor_joint_13pin, &motor_joint_13pin_2, &motor_joint_13pin_3};
  for (unsigned i = 0; i < 3; ++i) {
    Motor_Update(motors[i]);
    if (!std::isfinite(Motor_GetAngle(motors[i])) || !std::isfinite(Motor_GetVelocity(motors[i]))) {
      RobotSafety_TriggerFault(ROBOT_FAULT_HOMING_FEEDBACK);
      return false;
    }
  }
  return true;
}
#endif

// ==========================================================
// API 實作
// ==========================================================
static void Homing_AcceptSwitch(uint16_t gpio_pin) {
  if (gpio_pin == JOINT1_HOME_PIN || gpio_pin == 0) {
    if (!homing_joint1_done) {
      Motor_Stop(&motor_joint_13pin);
      Motor_CalibrateAngle(&motor_joint_13pin, HOME_THETA1_DEG);
      robot_state.real_theta1 = HOME_THETA1_DEG;
      robot_state.pid_output_rpm1 = 0.0f;
      homing_joint1_done = true;
#if (ACTUATOR_HARDWARE_OUTPUT_ENABLED != 0)
      runtime_latched[0] = true;
      runtime_pending[0] = false;
#endif
    }
  }
  if (gpio_pin == JOINT2_HOME_PIN || gpio_pin == 0) {
    if (!homing_joint2_done) {
      Motor_Stop(&motor_joint_13pin_2);
      Motor_CalibrateAngle(&motor_joint_13pin_2, HOME_THETA2_DEG);
      robot_state.real_theta2 = HOME_THETA2_DEG;
      robot_state.pid_output_rpm2 = 0.0f;
      homing_joint2_done = true;
#if (ACTUATOR_HARDWARE_OUTPUT_ENABLED != 0)
      runtime_latched[1] = true;
      runtime_pending[1] = false;
#endif
    }
  }
  if (gpio_pin == JOINT3_HOME_PIN || gpio_pin == 0) {
    if (!homing_joint3_done) {
      Motor_Stop(&motor_joint_13pin_3);
      Motor_CalibrateAngle(&motor_joint_13pin_3, HOME_THETA3_DEG);
      robot_state.real_theta3 = HOME_THETA3_DEG;
      robot_state.pid_output_rpm3 = 0.0f;
      homing_joint3_done = true;
#if (ACTUATOR_HARDWARE_OUTPUT_ENABLED != 0)
      runtime_latched[2] = true;
      runtime_pending[2] = false;
#endif
    }
  }

  if (homing_joint1_done && homing_joint2_done && homing_joint3_done) {
#if (ACTUATOR_HARDWARE_OUTPUT_ENABLED != 0)
    if (!bypass_homing) {
      Motor_Stop(&motor_joint_13pin);
      Motor_Stop(&motor_joint_13pin_2);
      Motor_Stop(&motor_joint_13pin_3);
      standby_active = true;
      standby_settling = false;
      standby_wait_still = true;
      standby_still_ms = 0U;
      standby_switch_released = false;
      standby_started_ms = standby_progress_ms = HW_GetMonotonicTimeMs();
      standby_best_deg = HOME_THETA3_DEG;
      return;
    }
#endif
    robot_homing_active = false;
    robot_homing_done = true;
    Motor_Stop(&motor_joint_13pin);
    Motor_Stop(&motor_joint_13pin_2);
    Motor_Stop(&motor_joint_13pin_3);

    // The first-homed axes may have drifted while waiting for other switches.
    // Seed derivatives from their current feedback, not nominal home angles.
    joint1_pid.reset(Motor_GetAngle(&motor_joint_13pin));
    joint2_pid.reset(Motor_GetAngle(&motor_joint_13pin_2));
    joint3_pid.reset(Motor_GetAngle(&motor_joint_13pin_3));

    RobotSafety_HomingComplete();
  }
}

extern "C" void Robot_ProcessRuntimeHomeSwitches(void) {
#if (ACTUATOR_HARDWARE_OUTPUT_ENABLED != 0)
  const RobotSafetyState_t state = RobotSafety_GetState();
  if ((state != ROBOT_STATE_READY && state != ROBOT_STATE_RUNNING) || !robot_homing_done) return;
  Motor_t *motors[3] = {&motor_joint_13pin, &motor_joint_13pin_2, &motor_joint_13pin_3};
  PositionController *controllers[3] = {&joint1_pid, &joint2_pid, &joint3_pid};
  const float home_deg[3] = {HOME_THETA1_DEG, HOME_THETA2_DEG, HOME_THETA3_DEG};
  volatile float *positions[3] = {&robot_state.real_theta1, &robot_state.real_theta2, &robot_state.real_theta3};
  const uint32_t now = HW_GetMonotonicTimeMs();
  for (unsigned i = 0; i < 3; ++i) {
    const bool pressed = HW_IsHomeSwitchTriggered((HardwareJoint_e)i);
    if (pressed == runtime_latched[i]) {
      runtime_pending[i] = false;
      continue;
    }
    if (!runtime_pending[i]) {
      runtime_pending[i] = true;
      runtime_since_ms[i] = now;
      continue;
    }
    if ((uint32_t)(now - runtime_since_ms[i]) < HOMING_SWITCH_DEBOUNCE_MS) continue;
    if (pressed) {
      // Do not change the angle if the encoder is invalid. The motion guard
      // independently fails closed if an enabled axis loses its feedback.
      if (!std::isfinite(Motor_GetAngle(motors[i])) || !std::isfinite(Motor_GetVelocity(motors[i]))) continue;
      Motor_CalibrateAngle(motors[i], home_deg[i]);
      *positions[i] = home_deg[i];
      controllers[i]->reset(home_deg[i]);
    }
    runtime_latched[i] = pressed;
    runtime_pending[i] = false;
  }
#endif
}

extern "C" bool Robot_IsHomeDirectionBlocked(uint8_t axis) {
  if (axis >= 3U) return true;
  if (HW_IsHomeSwitchTriggered((HardwareJoint_e)axis)) return true;
#if (ACTUATOR_HARDWARE_OUTPUT_ENABLED != 0)
  // Keep the direction interlock through switch bounce until release has
  // been stable, while still allowing motion away from the switch.
  return runtime_latched[axis] || runtime_pending[axis];
#else
  return false;
#endif
}

extern "C" void Robot_HandleHomeSwitch(uint16_t gpio_pin) {
  // Latch a candidate, stop its axis immediately, then accept only after a
  // stable pressed level has been observed by Robot_Homing_Tick.
#if (ACTUATOR_HARDWARE_OUTPUT_ENABLED != 0)
  const RobotSafetyState_t state = RobotSafety_GetState();
  if ((state == ROBOT_STATE_READY || state == ROBOT_STATE_RUNNING) && robot_homing_done) {
    const uint16_t pins[3] = {JOINT1_HOME_PIN, JOINT2_HOME_PIN, JOINT3_HOME_PIN};
    for (unsigned i = 0; i < 3; ++i) {
      if (gpio_pin == pins[i] && !runtime_latched[i]) {
        runtime_pending[i] = true;
        runtime_since_ms[i] = HW_GetMonotonicTimeMs();
        break;
      }
    }
    return;
  }
#endif
  if (RobotSafety_GetState() != ROBOT_STATE_HOMING || !robot_homing_active || robot_homing_done) return;
#if (ACTUATOR_HARDWARE_OUTPUT_ENABLED != 0)
  if (gpio_pin == 0U) {
    if (bypass_homing || (homing_joint1_done && homing_joint2_done && homing_joint3_done)) {
      if (!Homing_RefreshFeedback()) return;
      Homing_AcceptSwitch(0U);
    }
    return;
  }
  const uint16_t pins[3] = {JOINT1_HOME_PIN, JOINT2_HOME_PIN, JOINT3_HOME_PIN};
  Motor_t *motors[3] = {&motor_joint_13pin, &motor_joint_13pin_2, &motor_joint_13pin_3};
  const bool done[3] = {homing_joint1_done, homing_joint2_done, homing_joint3_done};
  for (unsigned i = 0; i < 3; ++i) {
    if (gpio_pin == pins[i] && !done[i]) {
      Motor_Stop(motors[i]);
      // A fresh edge restarts debounce even if the contact bounced between
      // task polls; a single stable low level is accepted in the tick path.
      switch_pending[i] = true;
      switch_since_ms[i] = HW_GetMonotonicTimeMs();
      return;
    }
  }
#else
  (void)gpio_pin;
#endif
}

extern "C" bool Robot_IsHomingActive(void) {
#if (ACTUATOR_HARDWARE_OUTPUT_ENABLED == 0)
  return false;
#else
  if (bypass_homing) {
    return false;
  }
  return robot_homing_active && RobotSafety_GetState() == ROBOT_STATE_HOMING;
#endif
}

extern "C" bool Robot_IsHomingDone(void) { return robot_homing_done; }

extern "C" void Robot_HomingStart(void) {
#if (ACTUATOR_HARDWARE_OUTPUT_ENABLED == 0)
  homing_joint1_done = false;
  homing_joint2_done = false;
  homing_joint3_done = false;
  robot_homing_active = false;
  robot_homing_done = false;
  return;
#else
  standby_active = false;
  standby_settling = false;
  standby_wait_still = false;
  if (!Homing_RefreshFeedback()) return;
  robot_state.real_theta1 = Motor_GetAngle(&motor_joint_13pin);
  robot_state.real_theta2 = Motor_GetAngle(&motor_joint_13pin_2);
  robot_state.real_theta3 = Motor_GetAngle(&motor_joint_13pin_3);
  if (bypass_homing) {
    // Preserve the existing bypass calibration while completing it exactly
    // once, during HOMING, rather than replaying completion in later ticks.
    homing_joint1_done = false;
    homing_joint2_done = false;
    homing_joint3_done = false;
    robot_homing_active = true;
    robot_homing_done = false;
    Robot_HandleHomeSwitch(0);
    return;
  }

  homing_start_ms = HW_GetMonotonicTimeMs();
  homing_start_theta1 = robot_state.real_theta1;
  homing_start_theta2 = robot_state.real_theta2;
  homing_start_theta3 = robot_state.real_theta3;
  for (unsigned i = 0; i < 3; ++i) {
    switch_pending[i] = false;
    switch_since_ms[i] = 0U;
    progress_since_ms[i] = homing_start_ms;
  }
  progress_anchor_deg[0] = homing_start_theta1;
  progress_anchor_deg[1] = homing_start_theta2;
  progress_anchor_deg[2] = homing_start_theta3;
  
  // 恢復三軸 (J1, J2, J3) 開機同時歸零搜尋
  homing_joint1_done = false;
  homing_joint2_done = false;
  homing_joint3_done = false;
  robot_homing_active = true;
  robot_homing_done = false;
#endif
}

static inline void HomingGate_MotorStart(Motor_t* motor, int32_t rpm) {
  if (RobotSafety_CanHomingDrive()) {
    Motor_Start(motor);
    Motor_SetSpeed(motor, rpm);
  } else {
    Motor_Stop(motor);
  }
}

extern "C" void Robot_Homing_Tick(void) {
#if (ACTUATOR_HARDWARE_OUTPUT_ENABLED == 0)
  return;
#else
  if (RobotSafety_GetState() != ROBOT_STATE_HOMING || !robot_homing_active) return;
  if (standby_active) {
    const uint32_t now = HW_GetMonotonicTimeMs();
    Motor_Update(&motor_joint_13pin_3);
    const float position = Motor_GetAngle(&motor_joint_13pin_3);
    const float velocity = Motor_GetVelocity(&motor_joint_13pin_3);
    robot_state.real_theta3 = position;
    robot_state.real_rpm3 = velocity;
    const bool pressed = HW_IsHomeSwitchTriggered(HW_JOINT_3);
    if (!pressed) standby_switch_released = true;
    // Encoder speed is filtered, so homing's 12 RPM reading persists briefly
    // after the switch stops the axis. Wait for it to settle before applying
    // standby speed checks or starting the reverse motion.
    if (standby_wait_still) {
      Motor_Stop(&motor_joint_13pin_3);
      if (!std::isfinite(position) || !std::isfinite(velocity) ||
          (uint32_t)(now - standby_started_ms) > 2000U) {
        standby_active = false;
        RobotSafety_TriggerFault(ROBOT_FAULT_HOMING_FEEDBACK);
        return;
      }
      if (std::fabs(velocity) >= 0.2f) standby_still_ms = 0U;
      else if (standby_still_ms == 0U) standby_still_ms = now;
      else if ((uint32_t)(now - standby_still_ms) >= 100U) {
        standby_wait_still = false;
        standby_best_deg = position;
        standby_progress_ms = now;
      }
      return;
    }
    if (!std::isfinite(position) || !std::isfinite(velocity) ||
        std::fabs(velocity) > 10.0f || home_search_rpm_m3 <= 0 ||
        position > HOME_THETA3_DEG + 1.0f ||
        position < HOME_STANDBY_THETA3_DEG - HOME_STANDBY_TOLERANCE_DEG ||
        (standby_switch_released && pressed) ||
        (!standby_switch_released && position < HOME_THETA3_DEG - STANDBY_SWITCH_RELEASE_MAX_DEG) ||
        (uint32_t)(now - standby_started_ms) > STANDBY_TIMEOUT_MS) {
      standby_active = false;
      RobotSafety_TriggerFault(ROBOT_FAULT_HOMING_FEEDBACK);
      return;
    }
    if (position <= HOME_STANDBY_THETA3_DEG + HOME_STANDBY_TOLERANCE_DEG) {
      Motor_Stop(&motor_joint_13pin_3);
      if (!standby_settling) { standby_settling = true; standby_settle_ms = now; }
      if ((uint32_t)(now - standby_settle_ms) >= STANDBY_SETTLE_MS && std::fabs(velocity) < 0.2f) {
        standby_active = false;
        robot_homing_active = false;
        robot_homing_done = true;
        joint1_pid.reset(Motor_GetAngle(&motor_joint_13pin));
        joint2_pid.reset(Motor_GetAngle(&motor_joint_13pin_2));
        joint3_pid.reset(position);
        RobotSafety_HomingComplete();
      }
      return;
    }
    // Once stopped at the target, never drive again automatically if it drifts.
    if (standby_settling) {
      RobotSafety_TriggerFault(ROBOT_FAULT_HOMING_FEEDBACK);
      return;
    }
    if (position < standby_best_deg - HOMING_PROGRESS_DEG) {
      standby_best_deg = position;
      standby_progress_ms = now;
    } else if ((uint32_t)(now - standby_progress_ms) >= HOMING_STALL_TIMEOUT_MS ||
               position > standby_best_deg + 1.0f) {
      standby_active = false;
      RobotSafety_TriggerFault(ROBOT_FAULT_HOMING_FEEDBACK);
      return;
    }
    HomingGate_MotorStart(&motor_joint_13pin_3, STANDBY_RPM);
    return;
  }
  if (robot_homing_done || bypass_homing) {
    if (bypass_homing) {
       Robot_HandleHomeSwitch(0); // 假觸發以完成剩餘重置動作
    }
    return;
  }

  if (HW_GetMonotonicTimeMs() - homing_start_ms > homing_timeout_ms) {
    robot_homing_active = false;
    RobotSafety_TriggerFault(ROBOT_FAULT_HOMING_TIMEOUT);
    return;
  }
  
  // 先讀取編碼器，讓 Live Expressions 與回授保持更新
  Motor_Update(&motor_joint_13pin);
  Motor_Update(&motor_joint_13pin_2);
  Motor_Update(&motor_joint_13pin_3);

  robot_state.real_theta1 = Motor_GetAngle(&motor_joint_13pin);
  robot_state.real_theta2 = Motor_GetAngle(&motor_joint_13pin_2);
  robot_state.real_theta3 = Motor_GetAngle(&motor_joint_13pin_3);

  if (std::fabs(robot_state.real_theta1 - homing_start_theta1) > homing_max_travel_deg ||
      std::fabs(robot_state.real_theta2 - homing_start_theta2) > homing_max_travel_deg ||
      std::fabs(robot_state.real_theta3 - homing_start_theta3) > homing_max_travel_deg) {
    RobotSafety_TriggerFault(ROBOT_FAULT_HOMING_TRAVEL_LIMIT);
    return;
  }

  robot_state.real_rpm1 = Motor_GetVelocity(&motor_joint_13pin);
  robot_state.real_rpm2 = Motor_GetVelocity(&motor_joint_13pin_2);
  robot_state.real_rpm3 = Motor_GetVelocity(&motor_joint_13pin_3);

  const float position[3] = {robot_state.real_theta1, robot_state.real_theta2, robot_state.real_theta3};
  const float velocity[3] = {robot_state.real_rpm1, robot_state.real_rpm2, robot_state.real_rpm3};
  const uint16_t pins[3] = {JOINT1_HOME_PIN, JOINT2_HOME_PIN, JOINT3_HOME_PIN};
  Motor_t *motors[3] = {&motor_joint_13pin, &motor_joint_13pin_2, &motor_joint_13pin_3};
  for (unsigned i = 0; i < 3; ++i) {
    if (!std::isfinite(position[i]) || !std::isfinite(velocity[i]) ||
        !std::isfinite(progress_anchor_deg[i])) {
      RobotSafety_TriggerFault(ROBOT_FAULT_HOMING_FEEDBACK);
      return;
    }
    const bool done = i == 0 ? homing_joint1_done : i == 1 ? homing_joint2_done : homing_joint3_done;
    if (done) continue;
    const bool pressed = HW_IsHomeSwitchTriggered((HardwareJoint_e)i);
    if (pressed && !switch_pending[i]) Robot_HandleHomeSwitch(pins[i]);
    const uint32_t now_ms = HW_GetMonotonicTimeMs();
    if (switch_pending[i]) {
      Motor_Stop(motors[i]);
      progress_anchor_deg[i] = position[i];
      progress_since_ms[i] = now_ms;
      if (!pressed) {
        switch_pending[i] = false;
      } else if ((uint32_t)(now_ms - switch_since_ms[i]) >= HOMING_SWITCH_DEBOUNCE_MS) {
        switch_pending[i] = false;
        Homing_AcceptSwitch(pins[i]);
        if (robot_homing_done) return;
      }
      continue;
    }
    if (std::fabs(position[i] - progress_anchor_deg[i]) >= HOMING_PROGRESS_DEG) {
      progress_anchor_deg[i] = position[i];
      progress_since_ms[i] = now_ms;
    } else if ((uint32_t)(now_ms - progress_since_ms[i]) >= HOMING_STALL_TIMEOUT_MS) {
      RobotSafety_TriggerFault(ROBOT_FAULT_HOMING_FEEDBACK);
      return;
    }
  }

  // 換算成關節角速度 (deg/s) = RPM * 360 / 60 / 減速比 (114.0f) = RPM * 6.0f / 114.0f
  robot_state.real_vel1 = robot_state.real_rpm1 * 6.0f;
  robot_state.real_vel2 = robot_state.real_rpm2 * 6.0f;
  robot_state.real_vel3 = robot_state.real_rpm3 * 6.0f;

  if (homing_joint1_done && homing_joint2_done && homing_joint3_done) {
    Robot_HandleHomeSwitch(0); // 若三軸皆已完成（可能由中斷觸發），呼叫以收尾
  }

  // 如果開關已經被壓住，即使沒有邊沿中斷，也直接做校正
  // 只讓尚未校正完成的軸持續慢速移動，已校正完成的軸則完全關閉 (Pull Enable Low)
  if (!homing_joint1_done && !switch_pending[0]) {
    HomingGate_MotorStart(&motor_joint_13pin, home_search_rpm_m1);
  } else {
    Motor_Stop(&motor_joint_13pin);
  }

  if (!homing_joint2_done && !switch_pending[1]) {
    HomingGate_MotorStart(&motor_joint_13pin_2, home_search_rpm_m2);
  } else {
    Motor_Stop(&motor_joint_13pin_2);
  }

  if (!homing_joint3_done && !switch_pending[2]) {
    HomingGate_MotorStart(&motor_joint_13pin_3, home_search_rpm_m3);
  } else {
    Motor_Stop(&motor_joint_13pin_3);
  }

  robot_state.real_rpm1 = Motor_GetVelocity(&motor_joint_13pin);
  robot_state.real_rpm2 = Motor_GetVelocity(&motor_joint_13pin_2);
  robot_state.real_rpm3 = Motor_GetVelocity(&motor_joint_13pin_3);
#endif
}
