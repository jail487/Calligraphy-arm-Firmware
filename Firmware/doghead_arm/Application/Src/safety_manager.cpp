#include "safety_manager.h"
#include "robot_config.h"
#include "motor_config.h"
#include "nidec_motor_driver.h"
#include "robot_interface.h"
#include "homing_calibration.h"
#ifndef HOST_TEST
#include "FreeRTOS.h"
#include "task.h"
#else
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#endif

static volatile RobotSafetyState_t safety_state = ROBOT_STATE_SAFE;
static volatile RobotFaultCode_t safety_fault = ROBOT_FAULT_NONE;

#ifndef HOST_TEST
// Latched before the fault handler disables PWM. Readable through SWD after
// the motor has stopped; a timer register snapshot is not a pin waveform.
volatile uint32_t g_j2_fault_snapshot[12] = {0};
static void CaptureJ2FaultSnapshot(RobotFaultCode_t fault) {
    g_j2_fault_snapshot[0] = 0x4A324449U;
    g_j2_fault_snapshot[1] = (uint32_t)fault;
    g_j2_fault_snapshot[2] = TIM3->CR1;
    g_j2_fault_snapshot[3] = TIM3->CCER;
    g_j2_fault_snapshot[4] = TIM3->CNT;
    g_j2_fault_snapshot[5] = TIM3->PSC;
    g_j2_fault_snapshot[6] = TIM3->ARR;
    g_j2_fault_snapshot[7] = TIM3->CCR1;
    g_j2_fault_snapshot[8] = GPIOB->MODER;
    g_j2_fault_snapshot[9] = GPIOB->AFR[0];
    g_j2_fault_snapshot[10] = (uint32_t)motor_joint_13pin_2.current_rpm_cmd;
    g_j2_fault_snapshot[11] = (uint32_t)motor_joint_13pin_2.is_enabled;
}
#endif

static void DisableAllMotors(void) {
    Motor_Stop(&motor_joint_13pin);
    Motor_Stop(&motor_joint_13pin_2);
    Motor_Stop(&motor_joint_13pin_3);
}

extern "C" void RobotSafety_Init(void) { 
    safety_fault = ROBOT_FAULT_NONE; 
#if (ACTUATOR_HARDWARE_OUTPUT_ENABLED != 0)
    safety_state = ROBOT_STATE_HOMING; 
#else
    safety_state = ROBOT_STATE_SAFE;
#endif
    DisableAllMotors(); 
}

extern "C" RobotSafetyState_t RobotSafety_GetState(void) { 
    return safety_state; 
}

extern "C" RobotFaultCode_t RobotSafety_GetFault(void) { 
    return safety_fault; 
}

extern volatile int32_t live_test_enable;

extern "C" bool RobotSafety_CanDrive(void) { 
    if (ACTUATOR_HARDWARE_OUTPUT_ENABLED == 0) return false;
    if (safety_state == ROBOT_STATE_FAULT || safety_state == ROBOT_STATE_ESTOP ||
        safety_state == ROBOT_STATE_HOMING) return false;
#if (MOTOR_VELOCITY_TEST_ENABLED != 0)
    if (live_test_enable == 1) return Robot_IsHomingDone();
#endif
    return safety_state == ROBOT_STATE_RUNNING; 
}

extern "C" bool RobotSafety_CanHomingDrive(void) {
    return ACTUATOR_HARDWARE_OUTPUT_ENABLED != 0 &&
           safety_state == ROBOT_STATE_HOMING;
}

extern "C" bool RobotSafety_CanExecute(void) {
    return safety_state == ROBOT_STATE_SAFE ||
           safety_state == ROBOT_STATE_READY ||
           safety_state == ROBOT_STATE_RUNNING;
}

extern "C" bool RobotSafety_IsFaulted(void) { 
    return safety_state == ROBOT_STATE_FAULT || safety_state == ROBOT_STATE_ESTOP; 
}

extern "C" bool RobotSafety_CanArmSession(void) {
    return safety_state != ROBOT_STATE_FAULT && safety_state != ROBOT_STATE_ESTOP &&
           safety_state != ROBOT_STATE_HOMING;
}

extern "C" bool RobotSafety_TryBindSession(uint32_t session_id) {
    if (session_id == 0U) return false;
    taskENTER_CRITICAL();
    const bool allowed = RobotSafety_CanArmSession();
    if (allowed) RobotInterface_SetSessionId(session_id);
    taskEXIT_CRITICAL();
    return allowed;
}

extern "C" bool RobotSafety_RequestRun(void) {
    if (safety_state == ROBOT_STATE_FAULT || safety_state == ROBOT_STATE_ESTOP || safety_state == ROBOT_STATE_HOMING) {
        return false;
    }
#if (ACTUATOR_HARDWARE_OUTPUT_ENABLED != 0)
    // A cleared homing fault must not turn an uncalibrated SAFE state into
    // permission to drive with all direction-limit calibration flags unset.
    if (!Robot_IsHomingDone()) return false;
#endif
    safety_state = ROBOT_STATE_RUNNING;
    return true;
}

extern "C" void RobotSafety_Stop(void) {
    if (safety_state == ROBOT_STATE_RUNNING) safety_state = ROBOT_STATE_READY;
    DisableAllMotors();
    RobotInterface_InvalidateCommand();
}

extern "C" bool RobotSafety_RequestHoming(void) {
    if (safety_state == ROBOT_STATE_ESTOP) return false;
    // A tracking fault requires explicit inspection and fault clearing; a
    // homing command must not silently re-enable motion after a runaway.
    if (safety_state == ROBOT_STATE_FAULT &&
        (safety_fault == ROBOT_FAULT_TRACKING || safety_fault == ROBOT_FAULT_HOMING_FEEDBACK)) return false;
#if (ACTUATOR_HARDWARE_OUTPUT_ENABLED == 0)
    return false;
#else
    safety_fault = ROBOT_FAULT_NONE;
    safety_state = ROBOT_STATE_HOMING;
    DisableAllMotors();
    Robot_HomingStart();
    return true;
#endif
}

extern "C" void RobotSafety_HomingComplete(void) { 
    if (safety_state == ROBOT_STATE_HOMING) safety_state = ROBOT_STATE_READY; 
    DisableAllMotors(); 
}

extern "C" void RobotSafety_TriggerFault(RobotFaultCode_t fault) { 
    if (safety_state != ROBOT_STATE_ESTOP) { 
#ifndef HOST_TEST
        CaptureJ2FaultSnapshot(fault);
#endif
        safety_fault = fault; 
        safety_state = ROBOT_STATE_FAULT; 
        DisableAllMotors(); 
        RobotInterface_InvalidateCommand();
    } 
}

extern "C" void RobotSafety_TriggerEStop(void) { 
    safety_fault = ROBOT_FAULT_NONE; 
    safety_state = ROBOT_STATE_ESTOP; 
    DisableAllMotors(); 
    RobotInterface_InvalidateCommand();
}


extern "C" void RobotSafety_ClearFault(void) { 
    if (safety_state == ROBOT_STATE_FAULT) { 
        safety_fault = ROBOT_FAULT_NONE; 
        safety_state = ROBOT_STATE_SAFE; 
        DisableAllMotors(); 
    } 
}
