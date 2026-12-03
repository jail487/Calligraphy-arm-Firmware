/**
 * @file actuator_config.h
 * @brief Canonical Master Hardware Output Switch Configuration
 */

#ifndef ACTUATOR_CONFIG_H
#define ACTUATOR_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

// Direct velocity and debugger live-test outputs bypass position-control
// tracking and directional limits. Keep them disabled until independently
// validated with the actual hardware. Disabling a test remains a safe stop.
#ifndef MOTOR_VELOCITY_TEST_ENABLED
#define MOTOR_VELOCITY_TEST_ENABLED 0
#endif

// Normal firmware controls the physical motors, including startup homing.
// Builds for simulation or unpowered diagnostics may explicitly override this.
#ifndef ACTUATOR_HARDWARE_OUTPUT_ENABLED
#define ACTUATOR_HARDWARE_OUTPUT_ENABLED 1
#endif

#ifdef __cplusplus
}
#endif

#endif // ACTUATOR_CONFIG_H
