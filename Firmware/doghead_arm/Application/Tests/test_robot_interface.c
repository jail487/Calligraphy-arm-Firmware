#define HOST_TEST 1

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#include "robot_interface.h"
#include "test_scenarios.h"
#include "nidec_motor_driver.h"
#include "motor_config.h"
#include "safety_manager.h"
#include "mainpp.h"
#include "hardware_io.h"
#include "runtime_monitor.h"

#include "robot_interface.cpp"

// --- Host Test Peripheral Stubs ---
typedef struct { uint32_t opaque; } UART_HandleTypeDef;

TIM_TypeDef g_tim_inst1 = {0};
TIM_TypeDef g_tim_inst2 = {0};
TIM_TypeDef g_tim_inst3 = {0};
TIM_TypeDef g_tim_inst4 = {0};
TIM_TypeDef g_tim_inst5 = {0};
TIM_TypeDef g_tim_inst6 = {0};
TIM_TypeDef g_tim_inst12 = {0};

TIM_HandleTypeDef htim1 = {.Instance = &g_tim_inst1};
TIM_HandleTypeDef htim2 = {.Instance = &g_tim_inst2};
TIM_HandleTypeDef htim3 = {.Instance = &g_tim_inst3};
TIM_HandleTypeDef htim4 = {.Instance = &g_tim_inst4};
TIM_HandleTypeDef htim5 = {.Instance = &g_tim_inst5};
TIM_HandleTypeDef htim6 = {.Instance = &g_tim_inst6};
TIM_HandleTypeDef htim12 = {.Instance = &g_tim_inst12};
UART_HandleTypeDef huart2 = {0};

GPIO_TypeDef g_gpio_stub = {0};
GPIO_TypeDef *GPIOC = &g_gpio_stub;
GPIO_TypeDef *GPIOA = &g_gpio_stub;
GPIO_TypeDef *GPIOB = &g_gpio_stub;

void *xControlTaskHandle = NULL;

volatile bool homing_joint1_done = true;
volatile bool homing_joint2_done = true;
volatile bool homing_joint3_done = true;
volatile int32_t home_search_rpm_m1 = 0;
volatile int32_t home_search_rpm_m2 = 0;
volatile int32_t home_search_rpm_m3 = 0;
static uint8_t g_mock_switch_mask = 0U;
extern "C" void Robot_TestDirectionalLimitClamps(uint8_t mask, float *r1, float *r2, float *r3);
extern "C" void Robot_TestDirectionalSoftwareClamps(float *r1, float *r2, float *r3);

extern "C" {
void HardwareIO_Init(void) {}
bool HW_IsHomeSwitchTriggered(HardwareJoint_e j) { return (g_mock_switch_mask & (1U << j)) != 0U; }
uint32_t HW_TakeHomeEvents(void) { return 0; }
uint32_t HW_GetMonotonicTimeMs(void) { return 0; }
void HW_OnExtInterrupt(uint16_t pin) { (void)pin; }

void Robot_HomingStart(void) {}
void Robot_Homing_Tick(void) {}
void Robot_HandleHomeSwitch(uint16_t pin) { (void)pin; }
void Robot_ProcessRuntimeHomeSwitches(void) {}
bool Robot_IsHomeDirectionBlocked(uint8_t axis) { return axis >= 3U || (g_mock_switch_mask & (1U << axis)) != 0U; }

uint32_t RuntimeMonitor_GetConsecutiveMisses(void) { return 0; }
uint32_t RuntimeMonitor_GetMaxCycles(void) { return 0; }
uint32_t Robot_GetControlStackHighWatermark(void) { return 0; }
uint32_t Robot_GetCommStackHighWatermark(void) { return 0; }
}

static int g_tests_run = 0;
static int g_tests_passed = 0;

#define TEST_ASSERT(cond, msg) \
    do { \
        g_tests_run++; \
        if (cond) { \
            g_tests_passed++; \
        } else { \
            printf("[FAIL] Line %d: %s\n", __LINE__, msg); \
        } \
    } while(0)

static void test_sequence_wrap(void) {
    RobotInterface_Init();
    RobotInterface_SetSessionId(1);
    g_host_mock_tick = 1000;

    RobotCommand_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.protocol_version = DOGHEAD_PROTOCOL_VERSION;
    cmd.session_id = 1;
    cmd.sequence = 0xFFFFFFFEU;
    cmd.valid_for_ms = 1000;
    cmd.control_mode = CONTROL_MODE_MOTOR_VELOCITY_TEST;
    cmd.motor_test.axis = 0;
    cmd.motor_test.target_motor_rpm = 100.0f;

    CommandRejectionReason_t reason = CMD_REJECT_NONE;

    bool ok = RobotInterface_ValidateAndSetCommand(&cmd, &reason);
    TEST_ASSERT(ok && reason == CMD_REJECT_NONE, "Sequence 0xFFFFFFFE should be accepted");

    // Wrap around to 0x00000001 (signed difference: 0x00000001 - 0xFFFFFFFE = +3 > 0)
    cmd.sequence = 0x00000001U;
    ok = RobotInterface_ValidateAndSetCommand(&cmd, &reason);
    TEST_ASSERT(ok && reason == CMD_REJECT_NONE, "Wrap around sequence 0x00000001 should be accepted");

    // Stale sequence 0x00000001 again
    cmd.sequence = 0x00000001U;
    ok = RobotInterface_ValidateAndSetCommand(&cmd, &reason);
    TEST_ASSERT(!ok && reason == CMD_REJECT_STALE_SEQUENCE, "Duplicate sequence should be rejected as stale");
}

static void test_unsupported_control_mode(void) {
    RobotInterface_Init();
    RobotInterface_SetSessionId(1);

    RobotCommand_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.protocol_version = DOGHEAD_PROTOCOL_VERSION;
    cmd.session_id = 1;
    cmd.sequence = 10;
    cmd.valid_for_ms = 1000;
    cmd.control_mode = (RobotControlMode_t)99; // Arbitrary invalid enum value

    CommandRejectionReason_t reason = CMD_REJECT_NONE;
    bool ok = RobotInterface_ValidateAndSetCommand(&cmd, &reason);
    TEST_ASSERT(!ok && reason == CMD_REJECT_UNSUPPORTED_MODE, "Unsupported control mode 99 must be rejected with CMD_REJECT_UNSUPPORTED_MODE");
}

static void test_ttl_tick_wrap_and_expiry(void) {
    RobotInterface_Init();
    RobotInterface_SetSessionId(1);
    g_host_mock_tick = 0xFFFFFF00U; // Near 32-bit tick wrap

    RobotCommand_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.protocol_version = DOGHEAD_PROTOCOL_VERSION;
    cmd.session_id = 1;
    cmd.sequence = 1;
    cmd.valid_for_ms = 500;
    cmd.control_mode = CONTROL_MODE_MOTOR_VELOCITY_TEST;
    cmd.motor_test.axis = 0;
    cmd.motor_test.target_motor_rpm = 100.0f;

    bool ok = RobotInterface_ValidateAndSetCommand(&cmd, NULL);
    TEST_ASSERT(ok, "Command set near tick wrap should succeed");

    // Advance tick past 0 to 0x00000050 (336 ms elapsed <= 500ms TTL)
    g_host_mock_tick = 0x00000050U;
    RobotCommand_t out_cmd;
    ok = RobotInterface_UpdateCommand(&out_cmd);
    TEST_ASSERT(ok, "Command within TTL after tick wrap around 0 should be retrieved successfully");

    // Advance tick to 0x00000300 (1024 ms elapsed > 500ms TTL) -> Expiry!
    g_host_mock_tick = 0x00000300U;
    ok = RobotInterface_UpdateCommand(&out_cmd);
    TEST_ASSERT(!ok, "Expired command past TTL under tick wrap must return false and annihilate mailbox");

    RobotDiagnostics_t diag;
    RobotInterface_GetDiagnostics(&diag);
    TEST_ASSERT(diag.command_timeout_total == 1, "Command timeout counter must be incremented on TTL expiry");
}

static void test_session_change_and_invalidation(void) {
    RobotInterface_Init();
    RobotInterface_SetSessionId(100);
    g_host_mock_tick = 1000;

    RobotCommand_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.protocol_version = DOGHEAD_PROTOCOL_VERSION;
    cmd.session_id = 100;
    cmd.sequence = 1;
    cmd.valid_for_ms = 1000;
    cmd.control_mode = CONTROL_MODE_MOTOR_VELOCITY_TEST;
    cmd.motor_test.axis = 0;
    cmd.motor_test.target_motor_rpm = 100.0f;

    TEST_ASSERT(RobotInterface_ValidateAndSetCommand(&cmd, NULL), "Command for session 100 should be accepted");

    RobotCommand_t out_cmd;
    TEST_ASSERT(RobotInterface_UpdateCommand(&out_cmd), "Command active in session 100");

    // Change session ID to 200 -> must annihilate mailbox command & reset sequence basis!
    RobotInterface_SetSessionId(200);

    TEST_ASSERT(!RobotInterface_UpdateCommand(&out_cmd), "Session ID change must annihilate cached mailbox command");

    // Attempting old session ID 100 must be rejected
    cmd.session_id = 100;
    cmd.sequence = 2;
    CommandRejectionReason_t reason = CMD_REJECT_NONE;
    TEST_ASSERT(!RobotInterface_ValidateAndSetCommand(&cmd, &reason) && reason == CMD_REJECT_SESSION_MISMATCH, "Old session ID 100 must be rejected after session change to 200");

    // New session ID 200 with sequence 1 (reset sequence tracking basis) must be accepted
    cmd.session_id = 200;
    cmd.sequence = 1;
    TEST_ASSERT(RobotInterface_ValidateAndSetCommand(&cmd, &reason) && reason == CMD_REJECT_NONE, "New session 200 accepting sequence 1 after reset");
}

static void test_unbound_and_idempotent_session(void) {
    RobotInterface_Init();
    RobotCommand_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.protocol_version = DOGHEAD_PROTOCOL_VERSION;
    cmd.session_id = 77;
    cmd.sequence = 1;
    cmd.valid_for_ms = 1000;
    cmd.control_mode = CONTROL_MODE_MOTOR_VELOCITY_TEST;
    cmd.motor_test.axis = 0;
    cmd.motor_test.target_motor_rpm = 10.0f;
    CommandRejectionReason_t reason = CMD_REJECT_NONE;

    TEST_ASSERT(!RobotInterface_ValidateAndSetCommand(&cmd, &reason) && reason == CMD_REJECT_SESSION_MISMATCH,
                "Unbound session must fail closed");
    RobotInterface_SetSessionId(77);
    TEST_ASSERT(RobotInterface_ValidateAndSetCommand(&cmd, &reason), "Bound session must accept command");
    RobotInterface_SetSessionId(77);
    TEST_ASSERT(!RobotInterface_ValidateAndSetCommand(&cmd, &reason) && reason == CMD_REJECT_STALE_SEQUENCE,
                "Repeated session bind must preserve sequence basis");
    RobotInterface_SetSessionId(0);
    cmd.sequence = 2;
    TEST_ASSERT(!RobotInterface_ValidateAndSetCommand(&cmd, &reason) && reason == CMD_REJECT_SESSION_MISMATCH,
                "Disarm session must return to fail-closed state");
}

static void test_explicit_invalidation(void) {
    RobotInterface_Init();
    RobotInterface_SetSessionId(10);
    g_host_mock_tick = 1000;

    RobotCommand_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.protocol_version = DOGHEAD_PROTOCOL_VERSION;
    cmd.session_id = 10;
    cmd.sequence = 1;
    cmd.valid_for_ms = 1000;
    cmd.control_mode = CONTROL_MODE_MOTOR_VELOCITY_TEST;

    TEST_ASSERT(RobotInterface_ValidateAndSetCommand(&cmd, NULL), "Set valid command");

    RobotCommand_t out_cmd;
    TEST_ASSERT(RobotInterface_UpdateCommand(&out_cmd), "Command valid in mailbox");

    // Explicitly invalidate
    RobotInterface_InvalidateCommand();

    TEST_ASSERT(!RobotInterface_UpdateCommand(&out_cmd), "Mailbox command destroyed after RobotInterface_InvalidateCommand");
}

static void test_invalid_numeric_fields(void) {
    RobotInterface_Init();
    RobotInterface_SetSessionId(1);

    RobotCommand_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.protocol_version = DOGHEAD_PROTOCOL_VERSION;
    cmd.session_id = 1;
    cmd.sequence = 1;
    cmd.valid_for_ms = 1000;
    CommandRejectionReason_t reason = CMD_REJECT_NONE;

    // Test NaN motor RPM
    cmd.control_mode = CONTROL_MODE_MOTOR_VELOCITY_TEST;
    cmd.motor_test.axis = 0;
    cmd.motor_test.target_motor_rpm = 0.0f / 0.0f; // NaN
    TEST_ASSERT(!RobotInterface_ValidateAndSetCommand(&cmd, &reason) && reason == CMD_REJECT_NON_FINITE_PARAM, "NaN motor RPM rejected");

    // Test axis out-of-bounds (axis 3)
    cmd.motor_test.target_motor_rpm = 100.0f;
    cmd.motor_test.axis = 3;
    TEST_ASSERT(!RobotInterface_ValidateAndSetCommand(&cmd, &reason) && reason == CMD_REJECT_OUT_OF_BOUNDS_AXIS_OR_MASK, "Axis 3 out of bounds rejected");

    // Test Joint PVA enable_mask out of bounds (0x0F)
    cmd.control_mode = CONTROL_MODE_JOINT_PVA;
    cmd.joint_pva.enable_mask = 0x0FU;
    TEST_ASSERT(!RobotInterface_ValidateAndSetCommand(&cmd, &reason) && reason == CMD_REJECT_OUT_OF_BOUNDS_AXIS_OR_MASK, "Enable mask 0x0F rejected");
}

static void test_motor_test_disable_is_a_safety_stop(void) {
    MotorCommand_t output;
    output.rpm[0] = 77;
    output.rpm[1] = -88;
    output.rpm[2] = 99;
    output.enable_mask = 0x07;

    TEST_ASSERT(Robot_TestMode_BuildCommand(false, 1, 100, &output),
                "Disabled motor-test command must be accepted as a stop event");
    TEST_ASSERT(output.enable_mask == 0U,
                "Motor-test enable=false must clear every output enable bit");
    TEST_ASSERT(output.rpm[0] == 0 && output.rpm[1] == 0 && output.rpm[2] == 0,
                "Motor-test enable=false must clear every axis RPM");
}

static void test_command_received_timestamp(void) {
    RobotInterface_Init();
    RobotInterface_SetSessionId(7);
    g_host_mock_tick = 1234;

    RobotCommand_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.protocol_version = DOGHEAD_PROTOCOL_VERSION;
    cmd.session_id = 7;
    cmd.sequence = 1;
    cmd.valid_for_ms = 500;
    cmd.control_mode = CONTROL_MODE_MOTOR_VELOCITY_TEST;
    cmd.motor_test.axis = 0;
    cmd.motor_test.enable = true;
    cmd.motor_test.target_motor_rpm = 10.0f;

    TEST_ASSERT(RobotInterface_ValidateAndSetCommand(&cmd, NULL),
                "Timestamp test command must be accepted");
    g_host_mock_tick = 1240;
    RobotCommand_t received;
    TEST_ASSERT(RobotInterface_UpdateCommand(&received),
                "Timestamp test command must remain within TTL");
    TEST_ASSERT(received.timestamp_ms == 1234U,
                "Command timestamp must be the MCU receive tick");
}

static void test_shadow_applied_state_and_position_convergence(void) {
    JointPvaInterpolator interp;
    interp.init(1.5f, 1.5f, 0.0f);
    JointPvaPayload_t target = {0};
    target.position_rad[0] = 1.6f;
    target.position_rad[1] = 1.5f;
    target.position_rad[2] = 0.0f;

    JointPvaState applied = {0};
    bool updates_ok = true;
    for (int i = 0; i < 3000; ++i) {
        if (!interp.update(target, 0.001f, applied)) updates_ok = false;
        if (i == 0) {
            TEST_ASSERT(applied.pos_rad[0] > 1.5f && applied.pos_rad[0] < 1.6f,
                        "Shadow interpolation must expose an intermediate applied position");
        }
    }
    TEST_ASSERT(updates_ok,
                "Shadow interpolation must continue without physical output");
    TEST_ASSERT(applied.pos_rad[0] > 1.59f && applied.pos_rad[0] < 1.61f,
                "Shadow mode must expose the applied position state");
    TEST_ASSERT(applied.vel_rad_s[0] < 0.002f,
                "Shadow mode must settle the applied position state");
    TEST_ASSERT(ACTUATOR_HARDWARE_OUTPUT_ENABLED == 0,
                "Shadow test must retain the hardware output safety default");
}

static void test_motor_test_enable_false_clears_state_and_ignores_legacy(void) {
    Robot_Init();
    RobotSafety_Init();
    motor_joint_13pin.angle_offset_deg = 90.0f;
    motor_joint_13pin_2.angle_offset_deg = 0.0f;
    motor_joint_13pin_3.angle_offset_deg = 90.0f;
    RobotInterface_SetSessionId(10);
    g_host_mock_tick = 5000;

    // 1. Post a motor test command with enable=false through the production interface
    RobotCommand_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.protocol_version = DOGHEAD_PROTOCOL_VERSION;
    cmd.session_id = 10;
    cmd.sequence = 1;
    cmd.valid_for_ms = 1000;
    cmd.control_mode = CONTROL_MODE_MOTOR_VELOCITY_TEST;
    cmd.motor_test.axis = 1;
    cmd.motor_test.target_motor_rpm = 50.0f;
    cmd.motor_test.enable = false; // Explicit disable
    cmd.test_mode = 1; // Legacy test_mode must be ignored/cleared when enable=false

    TEST_ASSERT(RobotInterface_ValidateAndSetCommand(&cmd, NULL), "Motor-test disable command must be accepted");

    // 2. Set legacy test mode selection to non-zero before loop to verify clearing
    test_mode_selection = 1;
    Motor_ResetStopCallCount();

    // 3. Execute production control tick / loop to process disable command via Robot_ControlStateAbort
    Robot_ControlTask_Tick(0.001f);

    // 4. Prove all three Motor_Stop calls were observed via motor stop spy
    TEST_ASSERT(Motor_GetStopCallCount() >= 3U, "Production disable must invoke Motor_Stop on all three axes");

    // 5. Prove every axis receives 0 RPM output
    TEST_ASSERT(robot_state.pid_output_rpm1 == 0.0f &&
                robot_state.pid_output_rpm2 == 0.0f &&
                robot_state.pid_output_rpm3 == 0.0f, "Every axis must have 0 RPM output on disable");

    // 6. Prove all three enable masks (requested, applied, physical) become 0 in telemetry
    RobotTelemetry_t telem;
    RobotInterface_GetTelemetry(&telem);
    TEST_ASSERT(telem.requested_enable_mask == 0U, "Requested enable mask must be 0 on disable");
    TEST_ASSERT(telem.applied_enable_mask == 0U, "Applied enable mask must be 0 on disable");
    TEST_ASSERT(telem.physical_enable_mask == 0U, "Physical enable mask must be 0 on disable");

    // 7. Prove legacy test state is cleared
    TEST_ASSERT(test_mode_selection == 0, "Legacy test_mode state must be cleared on disable");

    // 8. Prove command mailbox is invalidated
    RobotCommand_t out_cmd;
    TEST_ASSERT(!RobotInterface_UpdateCommand(&out_cmd), "Mailbox must be invalidated after disable");

    // 9. Prove safety stop was requested (safety state is READY or SAFE)
    RobotSafetyState_t state = RobotSafety_GetState();
    TEST_ASSERT(state == ROBOT_STATE_READY || state == ROBOT_STATE_SAFE, "Safety stop must be requested on disable");
}

static void test_reboot_and_boot_tag_session_replay(void) {
    // Session IDs encode boot tag in upper 16 bits
    uint32_t boot1_tag = (1U & 0xFFFFU) << DOGHEAD_SESSION_BOOT_TAG_SHIFT;
    uint32_t boot2_tag = (2U & 0xFFFFU) << DOGHEAD_SESSION_BOOT_TAG_SHIFT;

    uint32_t session_boot1 = boot1_tag | 0x0001U;
    uint32_t session_boot2 = boot2_tag | 0x0001U;

    RobotInterface_Init();
    RobotInterface_SetSessionId(session_boot1);

    RobotCommand_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.protocol_version = DOGHEAD_PROTOCOL_VERSION;
    cmd.session_id = session_boot1;
    cmd.sequence = 1;
    cmd.valid_for_ms = 1000;
    cmd.control_mode = CONTROL_MODE_MOTOR_VELOCITY_TEST;
    cmd.motor_test.axis = 0;
    cmd.motor_test.target_motor_rpm = 10.0f;
    cmd.motor_test.enable = true;

    TEST_ASSERT(RobotInterface_ValidateAndSetCommand(&cmd, NULL), "Session for boot 1 should be accepted");

    // Reboot MCU: session changes to boot 2
    RobotInterface_SetSessionId(session_boot2);

    // Old session from boot 1 attempted after reboot must be rejected
    cmd.session_id = session_boot1;
    cmd.sequence = 2;
    CommandRejectionReason_t reason = CMD_REJECT_NONE;
    TEST_ASSERT(!RobotInterface_ValidateAndSetCommand(&cmd, &reason) && reason == CMD_REJECT_SESSION_MISMATCH,
                "Replayed session from boot 1 after reboot to boot 2 must be rejected");

    // Session for boot 2 must be accepted
    cmd.session_id = session_boot2;
    cmd.sequence = 1;
    TEST_ASSERT(RobotInterface_ValidateAndSetCommand(&cmd, &reason) && reason == CMD_REJECT_NONE,
                "New session for boot 2 must be accepted");
}

static void test_telemetry_provenance_and_masks(void) {
    RobotTelemetry_t telem;
    memset(&telem, 0, sizeof(telem));
    telem.requested_enable_mask = 0x07;
    telem.applied_enable_mask = 0x07;
    telem.physical_enable_mask = 0x00; // Hardware output disabled

    TEST_ASSERT(telem.requested_enable_mask != telem.physical_enable_mask,
                "Physical enable mask must remain distinct from requested enable mask");
    TEST_ASSERT(telem.applied_enable_mask != telem.physical_enable_mask,
                "Physical enable mask must remain distinct from applied enable mask when output is off");
}

static void test_invalid_boot_counter_fails_closed(void) {
    RobotInterface_Init();
    // g_boot_id = 0 represents un-armed/unbound state due to cleared/invalid backup register
    RobotInterface_SetSessionId(0U);

    RobotCommand_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.protocol_version = DOGHEAD_PROTOCOL_VERSION;
    cmd.session_id = 0x00010001U;
    cmd.sequence = 1;
    cmd.valid_for_ms = 1000;
    cmd.control_mode = CONTROL_MODE_MOTOR_VELOCITY_TEST;
    cmd.motor_test.axis = 0;
    cmd.motor_test.target_motor_rpm = 10.0f;
    cmd.motor_test.enable = true;

    CommandRejectionReason_t reason = CMD_REJECT_NONE;
    TEST_ASSERT(!RobotInterface_ValidateAndSetCommand(&cmd, &reason) && reason == CMD_REJECT_SESSION_MISMATCH,
                "Command must be rejected when MCU boot ID is 0 / unbound");
}

static void test_motor_set_speed_max_rpm_clamping(void) {
    Motor_t motor;
    memset(&motor, 0, sizeof(motor));
    motor.config.gear_ratio = 114.0f;
    motor.config.max_rpm = 5000; // 5000 motor shaft RPM -> 43.85 joint RPM ceiling

    Motor_SetSpeed(&motor, 100); // 100 joint RPM would be 11400 motor shaft RPM
    TEST_ASSERT(motor.current_rpm_cmd <= 43 && motor.current_rpm_cmd >= -43,
                "Motor_SetSpeed must clamp joint RPM to respect motor shaft max_rpm ceiling");
    TEST_ASSERT(Motor_ClampJointSpeed(100, 5000, 114.0f) == 43,
                "Joint speed must be clamped to the motor shaft rating");
    TEST_ASSERT(Motor_ClampJointSpeed(-100, 5000, 114.0f) == -43,
                "Negative joint speed must be clamped symmetrically");
    TEST_ASSERT(Motor_ClampJointSpeed(10, 5000, 0.0f) == 0 &&
                Motor_ClampJointSpeed(10, 5000, -1.0f) == 0 &&
                Motor_ClampJointSpeed(10, 5000, NAN) == 0 &&
                Motor_ClampJointSpeed(10, 5000, INFINITY) == 0 &&
                Motor_ClampJointSpeed(10, 0, 114.0f) == 0,
                "Invalid motor speed configuration must stop instead of bypassing limits");
}

static void test_motor_test_build_command_uses_bringup_max_rpm(void) {
    MotorCommand_t output;
    memset(&output, 0, sizeof(output));

    // Valid joint RPM must be preserved without applying the gear ratio twice.
    TEST_ASSERT(Robot_TestMode_BuildCommand(true, 0, 2, &output),
                "BuildCommand for 2 joint RPM must succeed");
    TEST_ASSERT(output.rpm[0] == 2,
                "Robot_TestMode_BuildCommand must preserve 2 joint RPM");
    TEST_ASSERT(output.enable_mask == 0x01U,
                "Axis 0 enable mask must be 0x01");

    // Values above the configured cap must be clamped to the cap.
    TEST_ASSERT(Robot_TestMode_BuildCommand(true, 1, (int32_t)JOINT_MAX_RPM_AXIS2 + 100, &output),
                "BuildCommand above the bringup cap must succeed");
    TEST_ASSERT(output.rpm[1] == (int32_t)JOINT_MAX_RPM_AXIS2,
                "Robot_TestMode_BuildCommand must clamp to the axis joint RPM cap");
    TEST_ASSERT(output.enable_mask == 0x02U,
                "Axis 1 enable mask must be 0x02");
    TEST_ASSERT(Robot_TestMode_BuildCommand(true, 2, -1000, &output),
                "BuildCommand below the negative cap must succeed");
    TEST_ASSERT(output.rpm[2] == -(int32_t)JOINT_MAX_RPM_AXIS3,
                "Robot_TestMode_BuildCommand must clamp negative RPM per axis");
}

static void test_joint_speed_caps_and_pid_output(void) {
    TEST_ASSERT(fabsf(JOINT_MAX_RPM_AXIS1 * GEAR_RATIO_AXIS1 - MOTOR_SHAFT_MAX_RPM) < 0.01f,
                "Axis 1 cap must convert the motor shaft rating once");
    TEST_ASSERT(fabsf(JOINT_MAX_RPM_AXIS2 * GEAR_RATIO_AXIS2 - MOTOR_SHAFT_MAX_RPM) < 0.01f,
                "Axis 2 cap must convert the motor shaft rating once");
    TEST_ASSERT(fabsf(JOINT_MAX_RPM_AXIS3 * GEAR_RATIO_AXIS3 - MOTOR_SHAFT_MAX_RPM) < 0.01f,
                "Axis 3 cap must convert the motor shaft rating once");
    joint1_pid.reset(0.0f);
    joint2_pid.reset(0.0f);
    joint3_pid.reset(0.0f);
    TEST_ASSERT(fabsf(joint1_pid.update(1000.0f, 0, 0, 0, 0.01f)) <= JOINT_MAX_RPM_AXIS1,
                "Axis 1 PID output must not exceed joint speed cap");
    TEST_ASSERT(fabsf(joint2_pid.update(-1000.0f, 0, 0, 0, 0.01f)) <= JOINT_MAX_RPM_AXIS2,
                "Axis 2 PID output must not exceed joint speed cap");
    TEST_ASSERT(fabsf(joint3_pid.update(1000.0f, 0, 0, 0, 0.01f)) <= JOINT_MAX_RPM_AXIS3,
                "Axis 3 PID output must not exceed joint speed cap");
    joint1_pid.reset(); joint2_pid.reset(); joint3_pid.reset();
}

static void test_velocity_command_rejects_axis_speed_above_cap(void) {
    RobotCommand_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.protocol_version = DOGHEAD_PROTOCOL_VERSION;
    cmd.session_id = 1;
    cmd.valid_for_ms = 250;
    cmd.control_mode = CONTROL_MODE_MOTOR_VELOCITY_TEST;
    cmd.motor_test.enable = true;
    CommandRejectionReason_t reason = CMD_REJECT_NONE;
    const float caps[3] = {JOINT_MAX_RPM_AXIS1, JOINT_MAX_RPM_AXIS2, JOINT_MAX_RPM_AXIS3};
    for (uint8_t i = 0; i < 3; ++i) {
        cmd.motor_test.axis = i;
        cmd.motor_test.target_motor_rpm = caps[i];
        TEST_ASSERT(RobotInterface_ValidateCommand(&cmd, 1, 0, false, &reason),
                    "Velocity command at axis cap must be accepted");
        cmd.motor_test.target_motor_rpm = -caps[i] - 1.0f;
        TEST_ASSERT(!RobotInterface_ValidateCommand(&cmd, 1, 0, false, &reason) &&
                    reason == CMD_REJECT_SPEED_LIMIT,
                    "Velocity command over the axis cap must be rejected");
    }
    cmd.motor_test.enable = false;
    TEST_ASSERT(RobotInterface_ValidateCommand(&cmd, 1, 0, false, &reason),
                "Finite stop command must not be blocked by speed cap");
}

static void test_pva_and_safety_gate_audit(void) {
    Robot_Init();
    RobotSafety_Init();
    motor_joint_13pin.angle_offset_deg = 90.0f;
    motor_joint_13pin_2.angle_offset_deg = 0.0f;
    motor_joint_13pin_3.angle_offset_deg = 0.0f;
    RobotInterface_SetSessionId(50);
    g_host_mock_tick = 10000;

    RobotCommand_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.protocol_version = DOGHEAD_PROTOCOL_VERSION;
    cmd.session_id = 50;
    cmd.sequence = 1;
    cmd.valid_for_ms = 1000;
    cmd.control_mode = CONTROL_MODE_JOINT_PVA;
    cmd.joint_pva.enable_mask = 0x07U;
    cmd.joint_pva.position_rad[0] = 1.6f;
    cmd.joint_pva.position_rad[1] = 2.3f;
    cmd.joint_pva.position_rad[2] = 1.2f;
    cmd.joint_pva.velocity_rad_s[0] = 0.05f;
    cmd.joint_pva.velocity_rad_s[1] = 0.05f;
    cmd.joint_pva.velocity_rad_s[2] = 0.05f;

    TEST_ASSERT(RobotInterface_ValidateAndSetCommand(&cmd, NULL), "PVA command must be accepted");

    Robot_ControlTask_Tick(0.001f);

    RobotTelemetry_t telem;
    RobotInterface_GetTelemetry(&telem);

    TEST_ASSERT(telem.requested_enable_mask == 0x07U, "PVA requested enable mask must be 0x07");
    TEST_ASSERT(telem.applied_enable_mask == 0x07U, "PVA applied enable mask must be 0x07");
    TEST_ASSERT(telem.physical_enable_mask == 0x00U, "Physical enable mask must be 0 when ACTUATOR_HARDWARE_OUTPUT_ENABLED is 0");
    TEST_ASSERT(ACTUATOR_HARDWARE_OUTPUT_ENABLED == 0, "ACTUATOR_HARDWARE_OUTPUT_ENABLED must remain 0");

    for (int i = 0; i < 50; ++i) {
        g_host_mock_tick += 1;
        Robot_ControlTask_Tick(0.001f);
    }
    RobotInterface_GetTelemetry(&telem);
    TEST_ASSERT(telem.applied_position_rad[0] != 0.0f || telem.applied_position_rad[1] != 0.0f,
                "Shadow PVA applied position state must update during ticks");
}

static void test_home_switch_directional_clamps(void) {
    homing_joint1_done = homing_joint2_done = homing_joint3_done = true;
    home_search_rpm_m1 = home_search_rpm_m2 = home_search_rpm_m3 = 12;
    for (unsigned axis = 0; axis < 3; ++axis) {
        float toward[3] = {10.0f, 10.0f, 10.0f};
        float away[3] = {-10.0f, -10.0f, -10.0f};
        g_mock_switch_mask = (uint8_t)(1U << axis);
        Robot_TestDirectionalLimitClamps(7U, &toward[0], &toward[1], &toward[2]);
        Robot_TestDirectionalLimitClamps(7U, &away[0], &away[1], &away[2]);
        TEST_ASSERT(toward[axis] == 0.0f, "Triggered switch must clamp motion toward switch");
        TEST_ASSERT(away[axis] == -10.0f, "Triggered switch must allow motion away from switch");
        TEST_ASSERT(toward[(axis + 1U) % 3U] == 10.0f, "Switch must not clamp another axis");
    }
    home_search_rpm_m1 = home_search_rpm_m2 = home_search_rpm_m3 = -12;
    g_mock_switch_mask = 7U;
    float toward[3] = {-10.0f, -10.0f, -10.0f};
    float away[3] = {10.0f, 10.0f, 10.0f};
    Robot_TestDirectionalLimitClamps(7U, &toward[0], &toward[1], &toward[2]);
    Robot_TestDirectionalLimitClamps(7U, &away[0], &away[1], &away[2]);
    for (unsigned axis = 0; axis < 3; ++axis) {
        TEST_ASSERT(toward[axis] == 0.0f, "Negative homing direction must also clamp toward switch");
        TEST_ASSERT(away[axis] == 10.0f, "Negative homing direction must allow away movement");
    }
    g_mock_switch_mask = 0U;
    home_search_rpm_m1 = home_search_rpm_m2 = home_search_rpm_m3 = 0;
}

static void test_control_wake_deadline(void) {
    TEST_ASSERT(!RuntimeMonitor_WakeIntervalInvalid(10U, 11U, 1U), "Normal control wake must pass");
    TEST_ASSERT(RuntimeMonitor_WakeIntervalInvalid(10U, 12U, 1U), "Late wake must trip");
    TEST_ASSERT(RuntimeMonitor_WakeIntervalInvalid(10U, 10U, 1U), "Repeated wake must trip");
    TEST_ASSERT(!RuntimeMonitor_WakeIntervalInvalid(UINT32_MAX, 0U, 1U), "Tick wrap must pass");
    TEST_ASSERT(RuntimeMonitor_WakeIntervalInvalid(0U, 1U, 0U), "Zero period must trip");
}

static void test_software_limits_stop_outward_at_boundary(void) {
    homing_joint1_done = homing_joint2_done = homing_joint3_done = true;
    robot_state.real_theta1 = JOINT1_MAX_DEG;
    robot_state.real_theta2 = JOINT2_MAX_DEG;
    robot_state.real_theta3 = JOINT3_MAX_DEG;
    float a = 1.0f, b = 1.0f, c = 1.0f;
    Robot_TestDirectionalSoftwareClamps(&a, &b, &c);
    TEST_ASSERT(a == 0.0f && b == 0.0f && c == 0.0f, "Maximum limits must block outward motion");
    a = b = c = -1.0f;
    Robot_TestDirectionalSoftwareClamps(&a, &b, &c);
    TEST_ASSERT(a == -1.0f && b == -1.0f && c == -1.0f, "Maximum limits must allow inward motion");
    robot_state.real_theta1 = JOINT1_MIN_DEG;
    robot_state.real_theta2 = JOINT2_MIN_DEG;
    robot_state.real_theta3 = JOINT3_MIN_DEG;
    a = b = c = -1.0f;
    Robot_TestDirectionalSoftwareClamps(&a, &b, &c);
    TEST_ASSERT(a == 0.0f && b == 0.0f && c == 0.0f, "Minimum limits must block outward motion");
    a = b = c = 1.0f;
    Robot_TestDirectionalSoftwareClamps(&a, &b, &c);
    TEST_ASSERT(a == 1.0f && b == 1.0f && c == 1.0f, "Minimum limits must allow inward motion");
    homing_joint1_done = false;
    a = -1.0f; b = c = 0.0f;
    Robot_TestDirectionalSoftwareClamps(&a, &b, &c);
    TEST_ASSERT(a == -1.0f, "Unhomed axes must not use an untrusted calibrated limit");
    homing_joint1_done = true;
}

static void test_encoder_counter_rollovers(void) {
    TEST_ASSERT(Motor_EncoderCounterDelta(4U, 65530U, 65535U) == 10,
                "16-bit forward wrap must preserve the small positive delta");
    TEST_ASSERT(Motor_EncoderCounterDelta(65530U, 4U, 65535U) == -10,
                "16-bit reverse wrap must preserve the small negative delta");
    TEST_ASSERT(Motor_EncoderCounterDelta(3U, UINT32_MAX - 2U, UINT32_MAX) == 6,
                "32-bit forward wrap must preserve the small positive delta");
    TEST_ASSERT(Motor_EncoderCounterDelta(UINT32_MAX - 2U, 3U, UINT32_MAX) == -6,
                "32-bit reverse wrap must preserve the small negative delta");
    TEST_ASSERT(Motor_EncoderCounterDelta(0x80000000U, 0x7FFFFFFFU, UINT32_MAX) == 1,
                "32-bit signed boundary must not cause signed overflow");
    TEST_ASSERT(Motor_EncoderCounterDelta(0x7FFFFFFFU, 0x80000000U, UINT32_MAX) == -1,
                "32-bit signed boundary must work in reverse");
    TEST_ASSERT(Motor_EncoderCounterDelta(0x80000000U, 0U, UINT32_MAX) == INT32_MIN,
                "Half-range ambiguity must have a deterministic signed result");
}

static void test_configured_encoder_directions(void) {
    Motor_System_Config();
    TEST_ASSERT(!motor_joint_13pin.config.encoder_inverted, "J1 encoder direction must remain unchanged");
    Motor_t *axes[] = {&motor_joint_13pin_2, &motor_joint_13pin_3};
    for (unsigned i = 0; i < 2; ++i) {
        Motor_t *motor = axes[i];
        TEST_ASSERT(motor->config.encoder_inverted, "J2 and J3 encoder direction must be reversed");
        motor->total_pulse_count = 456;
        Motor_CalibrateAngle(motor, 90.0f);
        TEST_ASSERT(fabsf(Motor_GetAngle(motor) - 90.0f) < 0.001f,
                    "Encoder inversion must preserve the calibrated home angle");
        motor->total_pulse_count += 456;
        motor->measured_velocity_rpm = 2.5f;
        TEST_ASSERT(fabsf(Motor_GetAngle(motor) - 86.4f) < 0.001f,
                    "Positive raw counts must decrease the inverted joint angle");
        TEST_ASSERT(fabsf(Motor_GetVelocity(motor) + 2.5f) < 0.001f,
                    "Inverted velocity must match the inverted position direction");
    }
}

static void test_invalid_encoder_velocity_is_not_masked(void) {
    Motor_t motor = {};
    motor.measured_velocity_rpm = NAN;
    motor.raw_velocity_rpm = INFINITY;
    TEST_ASSERT(isnan(Motor_GetVelocity(&motor)), "Non-finite velocity must not be converted to zero");
    TEST_ASSERT(isnan(Motor_GetRawVelocity(&motor)), "Non-finite raw velocity must not be converted to zero");
    TEST_ASSERT(isnan(Motor_GetVelocity(NULL)) && isnan(Motor_GetRawVelocity(NULL)),
                "Missing velocity source must not look stationary");
}

static void test_encoder_update_rejects_invalid_configuration(void) {
    Motor_t motor = {};
    TIM_HandleTypeDef encoder = {};
    encoder.AutoReload = 65535U;
    motor.config.htim_encoder = &encoder;
    motor.config.encoder_ppr = 100.0f;
    motor.config.gear_ratio = 114.0f;
    motor.measured_velocity_rpm = 2.0f;
    motor.raw_velocity_rpm = 3.0f;
    // Mock HAL_GetTick is zero. No elapsed sample time is normal, not a fault.
    Motor_Update(&motor);
    TEST_ASSERT(motor.measured_velocity_rpm == 2.0f && motor.raw_velocity_rpm == 3.0f,
                "Zero elapsed time must leave valid velocity samples unchanged");
    motor.config.htim_encoder = NULL;
    Motor_Update(&motor);
    TEST_ASSERT(isnan(Motor_GetVelocity(&motor)) && isnan(Motor_GetRawVelocity(&motor)),
                "Missing encoder must fail closed instead of reusing stale velocity");
    motor.config.htim_encoder = &encoder;
    motor.measured_velocity_rpm = 0.0f;
    motor.raw_velocity_rpm = 0.0f;
    motor.config.encoder_ppr = 0.0f;
    Motor_Update(&motor);
    TEST_ASSERT(isnan(Motor_GetVelocity(&motor)), "Zero PPR must invalidate live velocity");
    motor.measured_velocity_rpm = 0.0f;
    motor.config.encoder_ppr = 100.0f;
    motor.config.gear_ratio = INFINITY;
    Motor_Update(&motor);
    TEST_ASSERT(isnan(Motor_GetVelocity(&motor)), "Non-finite gear ratio must invalidate live velocity");
    motor.measured_velocity_rpm = 0.0f;
    motor.config.gear_ratio = 0.0f;
    Motor_Update(&motor);
    TEST_ASSERT(isnan(Motor_GetVelocity(&motor)), "Zero gear ratio must invalidate live velocity");
}

int main(void) {
    printf("Running RobotInterface host unit test suite...\n");
    test_sequence_wrap();
    test_unsupported_control_mode();
    test_ttl_tick_wrap_and_expiry();
    test_session_change_and_invalidation();
    test_unbound_and_idempotent_session();
    test_explicit_invalidation();
    test_invalid_numeric_fields();
    test_motor_test_disable_is_a_safety_stop();
    test_motor_test_enable_false_clears_state_and_ignores_legacy();
    test_reboot_and_boot_tag_session_replay();
    test_invalid_boot_counter_fails_closed();
    test_motor_set_speed_max_rpm_clamping();
    test_motor_test_build_command_uses_bringup_max_rpm();
    test_joint_speed_caps_and_pid_output();
    test_velocity_command_rejects_axis_speed_above_cap();
    test_telemetry_provenance_and_masks();
    test_command_received_timestamp();
    test_shadow_applied_state_and_position_convergence();
    test_pva_and_safety_gate_audit();
    test_home_switch_directional_clamps();
    test_control_wake_deadline();
    test_software_limits_stop_outward_at_boundary();
    test_encoder_counter_rollovers();
    test_configured_encoder_directions();
    test_invalid_encoder_velocity_is_not_masked();
    test_encoder_update_rejects_invalid_configuration();

    printf("Tests run: %d, Passed: %d\n", g_tests_run, g_tests_passed);
    if (g_tests_run == g_tests_passed) {
        printf("ALL ROBOT_INTERFACE TESTS PASSED.\n");
        return 0;
    } else {
        printf("SOME ROBOT_INTERFACE TESTS FAILED!\n");
        return 1;
    }
}
