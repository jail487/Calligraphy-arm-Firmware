#include "robot_config.h"
#include "trajectory_planner.h"
#include "nidec_motor_driver.h"
#include "safety_manager.h"
#include <cmath>

// ==========================================================
// 全域控制與回授變數定義
// ==========================================================
RobotState_t robot_state = {0};

// ==========================================================
// C++ 類別實體定義
// ==========================================================
// 參數: (Kp, Ki, Kd, Kv_速度前饋, Ka_加速度前饋, max_rpm)
// 註解說明：
// PositionController output is joint RPM; motor rating is divided by the axis gear ratio.
PositionController joint1_pid(8.3f, 0.32f, 0.026f, 1.20f, 0.00f, JOINT_MAX_RPM_AXIS1);
PositionController joint2_pid(5.8f, 0.22f, 0.026f, 1.20f, 0.00f, JOINT_MAX_RPM_AXIS2);
PositionController joint3_pid(7.5f, 0.25f, 0.025f, 1.00f, 0.00f, JOINT_MAX_RPM_AXIS3);

// ==========================================================
// API 實作
// ==========================================================
extern "C" bool Robot_AreJointTargetsValid(float theta1_deg, float theta2_deg, float theta3_deg) {
    return std::isfinite(theta1_deg) && std::isfinite(theta2_deg) && std::isfinite(theta3_deg) &&
           theta1_deg >= JOINT1_MIN_DEG && theta1_deg <= JOINT1_MAX_DEG &&
           theta2_deg >= JOINT2_MIN_DEG && theta2_deg <= JOINT2_MAX_DEG &&
           theta3_deg >= JOINT3_MIN_DEG && theta3_deg <= JOINT3_MAX_DEG;
}

extern "C" void Robot_SetPidGains(uint8_t axis, float kp, float ki, float kd, float kv, float ka) {
    if (axis == 0 || axis == 10 || axis == 11) {
        joint1_pid.setGains(kp, ki, kd, kv, ka);
    }
    if (axis == 1 || axis == 10 || axis == 12) {
        joint2_pid.setGains(kp, ki, kd, kv, ka);
    }
    if (axis == 2 || axis == 10 || axis == 13) {
        joint3_pid.setGains(kp, ki, kd, kv, ka);
    }
}

