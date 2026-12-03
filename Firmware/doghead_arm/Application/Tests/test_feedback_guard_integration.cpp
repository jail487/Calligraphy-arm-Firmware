// Reuse the existing host hardware stubs and exercise the actual 1 kHz loop.
#define main unused_robot_interface_suite_main
#include "test_robot_interface.c"
#undef main
#include "robot_config.h"
#include <cassert>
extern volatile int32_t live_test_enable;
extern volatile int32_t live_test_rpm1;
extern "C" bool Robot_IsHomingDone(void) { return true; }

int main() {
    Robot_Init();
    RobotSafety_HomingComplete();
    RobotInterface_SetSessionId(50);
    g_host_mock_tick = 10000;
    robot_state.real_theta1 = 90.0f;
    robot_state.real_theta2 = 150.0f;
    robot_state.real_theta3 = 90.0f;
    robot_state.real_rpm1 = robot_state.real_rpm2 = robot_state.real_rpm3 = 0.0f;
    RobotCommand_t cmd = {};
    cmd.protocol_version = DOGHEAD_PROTOCOL_VERSION;
    cmd.session_id = 50;
    cmd.sequence = 1;
    cmd.valid_for_ms = 1000;
    cmd.control_mode = CONTROL_MODE_JOINT_PVA;
    cmd.joint_pva.enable_mask = 7;
    cmd.joint_pva.position_rad[0] = 90.0f * DEG_TO_RAD_F;
    cmd.joint_pva.position_rad[1] = 150.0f * DEG_TO_RAD_F;
    cmd.joint_pva.position_rad[2] = 90.0f * DEG_TO_RAD_F;
    assert(RobotInterface_ValidateAndSetCommand(&cmd, nullptr));
    Robot_Loop(0.001f);
    assert(RobotSafety_GetState() == ROBOT_STATE_RUNNING);
    // Axis 1 is commanded to hold, yet an unexpected high feedback speed must
    // fault all axes, even if the requested movement was on another axis.
    robot_state.real_rpm1 = 11.0f;
    Robot_Loop(0.001f);
    assert(RobotSafety_GetState() == ROBOT_STATE_FAULT);
    assert(RobotSafety_GetFault() == ROBOT_FAULT_TRACKING);
    cmd.sequence = 2;
    assert(!RobotInterface_ValidateAndSetCommand(&cmd, nullptr));
    RobotCommand_t out = {};
    assert(!RobotInterface_UpdateCommand(&out));
    assert(!motor_joint_13pin.is_enabled && !motor_joint_13pin_2.is_enabled &&
           !motor_joint_13pin_3.is_enabled);

    // The micro-ROS disable callback invokes this out-of-band abort directly.
    // It clears the command but must preserve the session sequence baseline.
    Robot_Init();
    RobotSafety_HomingComplete();
    RobotInterface_SetSessionId(52);
    cmd.session_id = 52;
    cmd.sequence = 100;
    assert(RobotInterface_ValidateAndSetCommand(&cmd, nullptr));
    Robot_ControlStateAbort();
    assert(!RobotInterface_UpdateCommand(&out));
    assert(g_has_accepted_sequence && g_last_accepted_sequence == 100);
    cmd.sequence = 99;
    assert(!RobotInterface_ValidateAndSetCommand(&cmd, nullptr));
    cmd.sequence = 101;
    assert(RobotInterface_ValidateAndSetCommand(&cmd, nullptr));

    // Default build rejects both direct and legacy velocity commands while
    // retaining the explicit motor-test disable as a valid stop command.
    Robot_Init();
    RobotSafety_HomingComplete();
    RobotInterface_SetSessionId(51);
    RobotCommand_t velocity = {};
    velocity.protocol_version = DOGHEAD_PROTOCOL_VERSION;
    velocity.session_id = 51;
    velocity.sequence = 1;
    velocity.valid_for_ms = 100;
    velocity.control_mode = CONTROL_MODE_MOTOR_VELOCITY_TEST;
    velocity.motor_test.axis = 0;
    velocity.motor_test.target_motor_rpm = 1.0f;
    velocity.motor_test.enable = true;
    CommandRejectionReason_t reason = CMD_REJECT_NONE;
    assert(!RobotInterface_ValidateAndSetCommand(&velocity, &reason));
    assert(reason == CMD_REJECT_MODE_DISABLED);
    velocity.motor_test.enable = false;
    assert(RobotInterface_ValidateAndSetCommand(&velocity, &reason));
    velocity.control_mode = CONTROL_MODE_DISABLED;
    velocity.sequence = 2;
    velocity.test_mode = 1;
    velocity.test_axis = 0;
    velocity.test_rpm = 1;
    assert(!RobotInterface_ValidateAndSetCommand(&velocity, &reason));
    assert(reason == CMD_REJECT_MODE_DISABLED);
    // A debugger variable cannot energize an axis in the default build.
    live_test_enable = 1;
    live_test_rpm1 = 1;
    assert(!RobotSafety_CanDrive());
    Robot_Loop(0.001f);
    assert(live_test_enable == 0);
    assert(!motor_joint_13pin.is_enabled && !motor_joint_13pin_2.is_enabled &&
           !motor_joint_13pin_3.is_enabled);
    return 0;
}
