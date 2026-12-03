#include "nidec_motor_driver.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static unsigned starts;
static unsigned stops;
static unsigned starts_with_zero_compare;

bool RobotSafety_CanDrive(void) { return true; }
bool RobotSafety_CanHomingDrive(void) { return false; }

int HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel) {
  (void)channel;
  ++starts;
  if (timer->Compare == 0U) ++starts_with_zero_compare;
  return 0;
}

int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer, uint32_t channel) {
  (void)timer;
  (void)channel;
  ++stops;
  return 0;
}

void Motor_TestSetCompare(TIM_HandleTypeDef *timer, uint32_t channel, uint32_t value) {
  (void)channel;
  timer->Compare = value;
}

#define CHECK(condition) do { if (!(condition)) { \
  fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); return 1; \
} } while (0)

int main(void) {
  TIM_TypeDef registers = {0};
  TIM_HandleTypeDef timer = {0};
  timer.Instance = &registers;
  Motor_t motor = {0};
  motor.type = MOTOR_TYPE_FREQ_13PIN;
  motor.config.htim_pwm = &timer;
  motor.config.max_rpm = 5000;
  motor.config.gear_ratio = 114.0f;
  motor.config.motor_pulses_per_rev = 400.0f;
  Motor_Init(&motor);
  starts = stops = starts_with_zero_compare = 0;

  // A stale CCR must be cleared before enabling; zero never starts PWM.
  timer.Compare = 1234U;
  Motor_Start(&motor);
  CHECK(motor.is_enabled && timer.Compare == 0U && starts == 0U);
  Motor_Start(&motor);
  Motor_SetSpeed(&motor, 0);
  CHECK(starts == 0U && timer.Compare == 0U);

  Motor_SetSpeed(&motor, 2);
  CHECK(starts == 1U && timer.Compare > 0U && starts_with_zero_compare == 0U);
  Motor_SetSpeedPrecise(&motor, 0.5f);
  CHECK(timer.Compare > 0U && fabsf(motor.current_joint_rpm_precise - 0.5f) < 1e-6f);
  Motor_SetSpeedPrecise(&motor, -0.5f);
  CHECK(timer.Compare > 0U && fabsf(motor.current_joint_rpm_precise + 0.5f) < 1e-6f);
  Motor_SetSpeedPrecise(&motor, NAN);
  CHECK(timer.Compare == 0U && motor.current_joint_rpm_precise == 0.0f);
  motor.config.max_rpm = 0;
  Motor_SetSpeedPrecise(&motor, 0.5f);
  CHECK(timer.Compare == 0U && motor.current_joint_rpm_precise == 0.0f);
  motor.config.max_rpm = 5000;
  Motor_SetSpeedPrecise(&motor, 100.0f);
  CHECK(motor.current_joint_rpm_precise <= 5000.0f / 114.0f);
  Motor_SetSpeed(&motor, 2);
  uint32_t period_400 = (registers.PSC + 1U) * (registers.ARR + 1U);
  motor.config.motor_pulses_per_rev = 200.0f;
  Motor_SetSpeed(&motor, 2);
  CHECK((registers.PSC + 1U) * (registers.ARR + 1U) > period_400);  // 200 pulses/rev halves frequency.
  unsigned starts_before = starts;
  Motor_Start(&motor);
  CHECK(starts == starts_before);  // periodic enable must be idempotent
  Motor_Stop(&motor);
  CHECK(!motor.is_enabled && motor.current_rpm_cmd == 0 && motor.current_joint_rpm_precise == 0 && timer.Compare == 0U);
  Motor_Start(&motor);
  CHECK(starts == starts_before && timer.Compare == 0U);

  // Invalid frequency scaling fails closed and does not start PWM.
  motor.config.motor_pulses_per_rev = NAN;
  Motor_SetSpeed(&motor, 2);
  CHECK(starts == starts_before && timer.Compare == 0U);
  motor.config.motor_pulses_per_rev = 0.0f;
  Motor_SetSpeed(&motor, 2);
  CHECK(starts == starts_before && timer.Compare == 0U);
  motor.config.motor_pulses_per_rev = 1e30f;
  Motor_SetSpeed(&motor, 2);
  CHECK(starts == starts_before && timer.Compare == 0U);
  Motor_Stop(&motor);
  CHECK(stops > 0U);

  // 8-pin PWM retains its enable/brake path and does not inherit the 13-pin
  // rule that zero frequency leaves PWM disabled.
  Motor_t pwm_motor = {0};
  pwm_motor.type = MOTOR_TYPE_PWM_8PIN;
  pwm_motor.config.htim_pwm = &timer;
  pwm_motor.config.max_rpm = 5000;
  pwm_motor.config.gear_ratio = 114.0f;
  Motor_Init(&pwm_motor);
  starts_before = starts;
  Motor_Start(&pwm_motor);
  CHECK(pwm_motor.is_enabled && starts == starts_before + 1U);
  Motor_Start(&pwm_motor);
  CHECK(starts == starts_before + 1U);
  Motor_Stop(&pwm_motor);
  CHECK(!pwm_motor.is_enabled && pwm_motor.current_rpm_cmd == 0);
  puts("PASS: PWM start/stop ordering and frequency configuration");
  return 0;
}
