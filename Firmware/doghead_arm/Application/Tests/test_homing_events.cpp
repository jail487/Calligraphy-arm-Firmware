#include <cmath>
#include <cstdio>
#include "nidec_motor_driver.h"
#include "motor_config.h"
#include "homing_calibration.h"
#include "hardware_io.h"
#include "safety_manager.h"

Motor_t motor_joint_13pin = {};
Motor_t motor_joint_13pin_2 = {};
Motor_t motor_joint_13pin_3 = {};
RobotState_t robot_state = {};
PositionController joint1_pid(0, 0, 1, 0, 0, 1000);
PositionController joint2_pid(0, 0, 1, 0, 0, 1000);
PositionController joint3_pid(0, 0, 1, 0, 0, 1000);

static RobotSafetyState_t safety = ROBOT_STATE_HOMING;
static int stops = 0, calibrations = 0, completions = 0;
static int axis_calibrations[3] = {0, 0, 0};
static float feedback[] = {90.0f, 150.0f, 45.0f};
static float velocity[] = {0.0f, 0.0f, 0.0f};
static uint32_t now_ms = 0, switches = 0;
static int axis_starts[3] = {0, 0, 0};
static RobotFaultCode_t fault = ROBOT_FAULT_NONE;
extern "C" {
RobotSafetyState_t RobotSafety_GetState(void) { return safety; }
bool RobotSafety_CanHomingDrive(void) { return safety == ROBOT_STATE_HOMING; }
void RobotSafety_HomingComplete(void) { ++completions; safety = ROBOT_STATE_READY; }
void RobotSafety_TriggerFault(RobotFaultCode_t value) { fault = value; safety = ROBOT_STATE_FAULT; }
void Motor_Stop(Motor_t *) { ++stops; }
void Motor_Start(Motor_t *m) { ++axis_starts[m == &motor_joint_13pin ? 0 : m == &motor_joint_13pin_2 ? 1 : 2]; }
void Motor_SetSpeed(Motor_t *, int32_t) {}
void Motor_CalibrateAngle(Motor_t *m, float) {
  ++calibrations;
  ++axis_calibrations[m == &motor_joint_13pin ? 0 : m == &motor_joint_13pin_2 ? 1 : 2];
}
void Motor_Update(Motor_t *) {}
float Motor_GetAngle(Motor_t *m) {
  if (m == &motor_joint_13pin) return feedback[0];
  if (m == &motor_joint_13pin_2) return feedback[1];
  return feedback[2];
}
float Motor_GetVelocity(Motor_t *m) { return velocity[m == &motor_joint_13pin ? 0 : m == &motor_joint_13pin_2 ? 1 : 2]; }
bool HW_IsHomeSwitchTriggered(HardwareJoint_e axis) { return (switches & (1U << axis)) != 0; }
uint32_t HW_GetMonotonicTimeMs(void) { return now_ms; }
}

static int failed = 0;
#define CHECK(test) do { if (!(test)) { std::printf("FAIL line %d: %s\n", __LINE__, #test); ++failed; } } while (0)

int main() {
  // Once RUNNING, a real switch event must not reset PID or stop other axes.
  safety = ROBOT_STATE_RUNNING;
  robot_homing_active = false; robot_homing_done = true;
  homing_joint1_done = homing_joint2_done = homing_joint3_done = true;
  joint1_pid.reset(90.0f);
  Robot_HandleHomeSwitch(JOINT2_HOME_PIN);
  Robot_HandleHomeSwitch(0);
  CHECK(stops == 0 && calibrations == 0 && completions == 0);
  CHECK(std::fabs(joint1_pid.update(90, 0, 0, 90, 0.001f)) < 0.001f);

  // A transient switch stops only that axis immediately and does not home it.
  safety = ROBOT_STATE_HOMING;
  bypass_homing = false;
  robot_state.real_theta1 = feedback[0]; robot_state.real_theta2 = feedback[1]; robot_state.real_theta3 = feedback[2];
  Robot_HomingStart();
  switches = 1U;
  const int before_hit_stops = stops;
  Robot_HandleHomeSwitch(JOINT1_HOME_PIN);
  CHECK(stops == before_hit_stops + 1 && calibrations == 0);
  now_ms = 5;
  Robot_Homing_Tick();
  CHECK(axis_starts[0] == 0 && calibrations == 0);
  switches = 0;
  now_ms = 6;
  Robot_Homing_Tick();
  CHECK(calibrations == 0);
  switches = 1U;
  Robot_HandleHomeSwitch(JOINT1_HOME_PIN);
  Robot_HandleHomeSwitch(JOINT1_HOME_PIN);
  now_ms = 12;
  Robot_HandleHomeSwitch(JOINT1_HOME_PIN);
  now_ms = 15;
  Robot_Homing_Tick();
  CHECK(calibrations == 0);
  now_ms = 22;
  Robot_Homing_Tick();
  CHECK(calibrations == 1 && completions == 0);
  switches |= 2U;
  Robot_HandleHomeSwitch(JOINT2_HOME_PIN);
  now_ms += 10;
  Robot_Homing_Tick();
  CHECK(calibrations == 2 && completions == 0);
  switches |= 4U;
  Robot_HandleHomeSwitch(JOINT3_HOME_PIN);
  feedback[2] = HOME_THETA3_DEG;
  now_ms += 10;
  Robot_Homing_Tick();
  CHECK(calibrations == 3 && completions == 0 && safety == ROBOT_STATE_HOMING);
  CHECK(HOME_THETA3_DEG == 225.0f && robot_state.real_theta3 == 225.0f);
  const int j1_before_standby = axis_starts[0], j2_before_standby = axis_starts[1];
  now_ms += 1; Robot_Homing_Tick();
  now_ms += 100; Robot_Homing_Tick();
  switches &= ~4U;
  for (int deg = 220; deg >= 90; deg -= 5) {
    feedback[2] = (float)deg;
    now_ms += 500;
    Robot_Homing_Tick();
    CHECK(safety == ROBOT_STATE_HOMING);
  }
  now_ms += 200;
  Robot_Homing_Tick();
  CHECK(calibrations == 3 && completions == 1 && safety == ROBOT_STATE_READY);
  CHECK(robot_state.real_theta3 == 90.0f && axis_starts[0] == j1_before_standby && axis_starts[1] == j2_before_standby);
  CHECK(std::fabs(joint1_pid.update(90, 0, 0, 90, 0.001f)) < 0.001f);
  CHECK(std::fabs(joint2_pid.update(150, 0, 0, 150, 0.001f)) < 0.001f);
  CHECK(std::fabs(joint3_pid.update(90, 0, 0, 90, 0.001f)) < 0.001f);
  const int prior_stops = stops;
  Robot_HandleHomeSwitch(JOINT2_HOME_PIN);
  Robot_HandleHomeSwitch(0);
  CHECK(calibrations == 3 && completions == 1 && stops == prior_stops);

  // Release all switches, then re-press only J2 during normal operation.
  // Other axes and PID histories must not be recalibrated or stopped.
  safety = ROBOT_STATE_RUNNING;
  switches = 0U;
  Robot_ProcessRuntimeHomeSwitches();
  CHECK(Robot_IsHomeDirectionBlocked(1));
  now_ms += 10;
  Robot_ProcessRuntimeHomeSwitches();
  CHECK(!Robot_IsHomeDirectionBlocked(1));
  robot_state.real_theta1 = 90.0f; robot_state.real_theta2 = 150.0f; robot_state.real_theta3 = 45.0f;
  joint1_pid.reset(90.0f); joint3_pid.reset(45.0f);
  const int runtime_stops = stops;
  const int j1_calibrations = axis_calibrations[0], j2_calibrations = axis_calibrations[1];
  const int j3_calibrations = axis_calibrations[2];
  switches = 2U;
  CHECK(Robot_IsHomeDirectionBlocked(1));
  CHECK(!Robot_IsHomeDirectionBlocked(0));
  Robot_HandleHomeSwitch(JOINT2_HOME_PIN);
  Robot_ProcessRuntimeHomeSwitches();
  now_ms += 9;
  Robot_ProcessRuntimeHomeSwitches();
  CHECK(axis_calibrations[1] == j2_calibrations);
  now_ms += 1;
  Robot_ProcessRuntimeHomeSwitches();
  CHECK(axis_calibrations[0] == j1_calibrations && axis_calibrations[1] == j2_calibrations + 1 &&
        axis_calibrations[2] == j3_calibrations);
  CHECK(robot_state.real_theta1 == 90.0f && robot_state.real_theta2 == HOME_THETA2_DEG &&
        robot_state.real_theta3 == 45.0f && stops == runtime_stops);
  CHECK(std::fabs(joint1_pid.update(90, 0, 0, 90, 0.001f)) < 0.001f);
  CHECK(std::fabs(joint3_pid.update(45, 0, 0, 45, 0.001f)) < 0.001f);
  now_ms += 20;
  Robot_ProcessRuntimeHomeSwitches();
  CHECK(axis_calibrations[1] == j2_calibrations + 1);
  switches = 0U;
  Robot_ProcessRuntimeHomeSwitches();
  CHECK(Robot_IsHomeDirectionBlocked(1));
  now_ms += 10;
  Robot_ProcessRuntimeHomeSwitches();
  CHECK(!Robot_IsHomeDirectionBlocked(1));

  // An unconditional fallback must not calibrate untouched axes.
  safety = ROBOT_STATE_HOMING;
  switches = 0;
  Robot_HomingStart();
  switches = 1U;
  Robot_HandleHomeSwitch(JOINT1_HOME_PIN);
  now_ms += 10;
  Robot_Homing_Tick();
  const int prior_calibrations = calibrations;
  Robot_HandleHomeSwitch(0);
  CHECK(calibrations == prior_calibrations && completions == 1);

  // Invalid or frozen encoder feedback faults before any further motor start.
  safety = ROBOT_STATE_HOMING;
  switches = 0;
  velocity[1] = NAN;
  Robot_HomingStart();
  const int starts_before_invalid = axis_starts[0] + axis_starts[1] + axis_starts[2];
  Robot_Homing_Tick();
  CHECK(safety == ROBOT_STATE_FAULT && fault == ROBOT_FAULT_HOMING_FEEDBACK);
  CHECK(axis_starts[0] + axis_starts[1] + axis_starts[2] == starts_before_invalid);
  const int calibrations_before_bypass_fault = calibrations;
  safety = ROBOT_STATE_HOMING;
  bypass_homing = true;
  Robot_HomingStart();
  CHECK(safety == ROBOT_STATE_FAULT && calibrations == calibrations_before_bypass_fault);
  bypass_homing = false;
  velocity[1] = 0.0f;
  safety = ROBOT_STATE_HOMING;
  Robot_HomingStart();
  now_ms += 1501;
  Robot_Homing_Tick();
  CHECK(safety == ROBOT_STATE_FAULT && fault == ROBOT_FAULT_HOMING_FEEDBACK);

  // Bypass still completes during HOMING, exactly once.
  safety = ROBOT_STATE_HOMING;
  bypass_homing = true;
  const int before_bypass = calibrations;
  Robot_HomingStart();
  CHECK(calibrations == before_bypass + 3 && completions == 2 && safety == ROBOT_STATE_READY);
  Robot_Homing_Tick();
  CHECK(calibrations == before_bypass + 3 && completions == 2);
  bypass_homing = false;
  auto enter_standby = [&]() {
    safety = ROBOT_STATE_HOMING;
    fault = ROBOT_FAULT_NONE;
    feedback[0] = HOME_THETA1_DEG; feedback[1] = HOME_THETA2_DEG; feedback[2] = HOME_THETA3_DEG;
    switches = 7U;
    Robot_HomingStart();
    Robot_Homing_Tick();
    now_ms += 10;
    Robot_Homing_Tick();
    CHECK(safety == ROBOT_STATE_HOMING && !robot_homing_done);
    now_ms += 1; Robot_Homing_Tick();
    now_ms += 100; Robot_Homing_Tick();
  };
  enter_standby();
  switches &= ~4U;
  now_ms += 1501;
  Robot_Homing_Tick();
  CHECK(safety == ROBOT_STATE_FAULT && fault == ROBOT_FAULT_HOMING_FEEDBACK);
  enter_standby();
  switches &= ~4U;
  feedback[2] = HOME_THETA3_DEG + 1.5f;
  Robot_Homing_Tick();
  CHECK(safety == ROBOT_STATE_FAULT && fault == ROBOT_FAULT_HOMING_FEEDBACK);
  enter_standby();
  feedback[2] = HOME_THETA3_DEG - 11.0f;
  Robot_Homing_Tick();
  CHECK(safety == ROBOT_STATE_FAULT && fault == ROBOT_FAULT_HOMING_FEEDBACK);
  std::printf("Homing event tests: %s\n", failed ? "FAILED" : "PASSED");
  return failed ? 1 : 0;
}
