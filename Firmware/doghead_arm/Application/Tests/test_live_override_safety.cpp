#include "safety_manager.h"
#include "motor_config.h"
#include "nidec_motor_driver.h"
#include <cassert>

Motor_t motor_joint_13pin = {};
Motor_t motor_joint_13pin_2 = {};
Motor_t motor_joint_13pin_3 = {};
volatile int32_t live_test_enable = 1;

extern "C" void Motor_Stop(Motor_t*) {}
extern "C" void RobotInterface_InvalidateCommand(void) {}
static uint32_t bound_session = 0;
extern "C" void RobotInterface_SetSessionId(uint32_t value) { bound_session = value; }
extern "C" void Robot_HomingStart(void) {}
static bool homing_done = false;
extern "C" bool Robot_IsHomingDone(void) { return homing_done; }

int main() {
    RobotSafety_Init();
    assert(!RobotSafety_CanArmSession());
    assert(!RobotSafety_TryBindSession(123));
    assert(!RobotSafety_CanDrive()); // live override cannot bypass HOMING
    RobotSafety_HomingComplete();
    assert(!RobotSafety_RequestRun());
    homing_done = true;
    assert(RobotSafety_RequestRun());
    assert(RobotSafety_TryBindSession(123) && bound_session == 123);
    assert(RobotSafety_CanDrive());
    // The callback's preliminary check may be preempted by a control fault.
    assert(RobotSafety_CanArmSession());
    RobotSafety_TriggerFault(ROBOT_FAULT_TRACKING);
    assert(!RobotSafety_CanDrive());
    assert(RobotSafety_GetFault() == ROBOT_FAULT_TRACKING);
    assert(!RobotSafety_CanArmSession());
    assert(!RobotSafety_TryBindSession(124) && bound_session == 123);
    assert(!RobotSafety_RequestHoming());
    assert(RobotSafety_GetFault() == ROBOT_FAULT_TRACKING);
    RobotSafety_ClearFault();
    assert(RobotSafety_CanArmSession());
    assert(RobotSafety_RequestHoming());
    assert(RobotSafety_GetState() == ROBOT_STATE_HOMING);
    assert(!RobotSafety_CanDrive());
    RobotSafety_TriggerEStop();
    assert(!RobotSafety_CanDrive());
    assert(!RobotSafety_TryBindSession(125) && bound_session == 123);
    return 0;
}
