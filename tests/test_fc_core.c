#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../User/fc_core.h"

static fc_config_t default_cfg(void)
{
	fc_config_t cfg = {
		.madgwick_beta  = 0.1f,
		.pid_roll_kp    = 2.0f, .pid_roll_ki  = 0.0f, .pid_roll_kd  = 0.0f,
		.pid_pitch_kp   = 2.0f, .pid_pitch_ki = 0.0f, .pid_pitch_kd = 0.0f,
		.pid_yaw_kp     = 2.0f, .pid_yaw_ki   = 0.0f, .pid_yaw_kd   = 0.0f,
		.pid_rate_kp    = 1.0f, .pid_rate_ki  = 0.0f, .pid_rate_kd  = 0.0f,
	};
	return cfg;
}

static void test_disarmed_zero_output(void)
{
	fc_config_t cfg = default_cfg();
	fc_init(&cfg);

	imu_data_t imu = {{0,0,0},{0,0,9.8f},0};
	mag_data_t mag = {{1,0,0},0};
	cmd_t cmd = {0.0f, 0.0f, 0.0f, 0.5f, 0}; /* armed=0 */
	motor_cmd_t out;

	fc_update(&imu, &mag, &cmd, 0.002f, &out);
	for (int i = 0; i < 4; i++)
		assert(out.motor[i] == 0);
	printf("PASS: test_disarmed_zero_output\n");
}

static void test_armed_hover_equal_motors(void)
{
	fc_config_t cfg = default_cfg();
	fc_init(&cfg);

	imu_data_t imu = {{0,0,0},{0,0,9.8f},0};
	mag_data_t mag = {{1,0,0},0};
	cmd_t cmd = {0.0f, 0.0f, 0.0f, 0.5f, 1}; /* armed=1, 无姿态误差 */
	motor_cmd_t out;

	/* 收敛后四路应相等 */
	for (int i = 0; i < 200; i++)
		fc_update(&imu, &mag, &cmd, 0.002f, &out);

	assert(out.motor[0] == out.motor[1]);
	assert(out.motor[1] == out.motor[2]);
	assert(out.motor[2] == out.motor[3]);
	printf("PASS: test_armed_hover_equal_motors\n");
}

static void test_get_attitude_returns_data(void)
{
	fc_config_t cfg = default_cfg();
	fc_init(&cfg);

	imu_data_t imu = {{0,0,0},{0,0,9.8f},0};
	mag_data_t mag = {{1,0,0},0};
	cmd_t cmd = {0,0,0,0,0};
	motor_cmd_t out;

	for (int i = 0; i < 10; i++)
		fc_update(&imu, &mag, &cmd, 0.002f, &out);

	attitude_t att;
	fc_get_attitude(&att);
	/* 四元数模长应为1 */
	float norm = sqrtf(att.q[0]*att.q[0]+att.q[1]*att.q[1]
	                  +att.q[2]*att.q[2]+att.q[3]*att.q[3]);
	assert(fabsf(norm - 1.0f) < 1e-4f);
	printf("PASS: test_get_attitude_returns_data\n");
}

int main(void)
{
	test_disarmed_zero_output();
	test_armed_hover_equal_motors();
	test_get_attitude_returns_data();
	printf("All fc_core tests passed.\n");
	return 0;
}
