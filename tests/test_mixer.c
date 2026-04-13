#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../User/mixer.h"

static void test_hover(void)
{
	motor_cmd_t out;
	/* 纯油门，无姿态控制量 */
	mixer_update(0.5f, 0.0f, 0.0f, 0.0f, &out);
	/* 四路应相等，均为 500 */
	assert(out.motor[0] == 500);
	assert(out.motor[1] == 500);
	assert(out.motor[2] == 500);
	assert(out.motor[3] == 500);
	printf("PASS: test_hover\n");
}

static void test_disarmed_zero(void)
{
	motor_cmd_t out;
	mixer_update(1.0f, 1.0f, 1.0f, 1.0f, &out);
	/* 验证满油门+满控制量不超出 [0,1000] */
	for (int i = 0; i < 4; i++) {
		assert(out.motor[i] <= 1000);
		assert(out.motor[i] >= 0);
	}
	printf("PASS: test_clamp\n");
}

static void test_roll_differential(void)
{
	motor_cmd_t out;
	/* 正 roll 控制量：左侧电机应比右侧低 */
	mixer_update(0.5f, 0.1f, 0.0f, 0.0f, &out);
	/* M1(左前)<M2(右前), M4(左后)<M3(右后) */
	assert(out.motor[0] < out.motor[1]);
	assert(out.motor[3] < out.motor[2]);
	printf("PASS: test_roll_differential\n");
}

int main(void)
{
	test_hover();
	test_disarmed_zero();
	test_roll_differential();
	printf("All mixer tests passed.\n");
	return 0;
}
