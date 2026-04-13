#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../User/madgwick.h"

static void test_init_identity(void)
{
	madgwick_t mw;
	madgwick_init(&mw, 0.1f);
	/* 初始四元数应为单位四元数 [1,0,0,0] */
	assert(fabsf(mw.q[0] - 1.0f) < 1e-6f);
	assert(fabsf(mw.q[1]) < 1e-6f);
	assert(fabsf(mw.q[2]) < 1e-6f);
	assert(fabsf(mw.q[3]) < 1e-6f);
	printf("PASS: test_init_identity\n");
}

static void test_static_level(void)
{
	madgwick_t mw;
	madgwick_init(&mw, 0.1f);
	/* 静止水平放置：accel=[0,0,9.8], gyro=[0,0,0], 无磁力计 */
	float gyro[3]  = {0.0f, 0.0f, 0.0f};
	float accel[3] = {0.0f, 0.0f, 9.8f};
	/* 运行 200 步收敛 */
	for (int i = 0; i < 200; i++)
		madgwick_update_6dof(&mw, gyro, accel, 0.01f);
	float roll, pitch, yaw;
	madgwick_get_euler(&mw, &roll, &pitch, &yaw);
	/* 水平静止：roll≈0, pitch≈0 */
	assert(fabsf(roll)  < 0.01f);
	assert(fabsf(pitch) < 0.01f);
	printf("PASS: test_static_level\n");
}

static void test_quaternion_normalized(void)
{
	madgwick_t mw;
	madgwick_init(&mw, 0.1f);
	float gyro[3]  = {0.1f, 0.2f, 0.05f};
	float accel[3] = {0.1f, 0.0f, 9.8f};
	for (int i = 0; i < 50; i++)
		madgwick_update_6dof(&mw, gyro, accel, 0.01f);
	float norm = sqrtf(mw.q[0]*mw.q[0] + mw.q[1]*mw.q[1]
	                 + mw.q[2]*mw.q[2] + mw.q[3]*mw.q[3]);
	assert(fabsf(norm - 1.0f) < 1e-5f);
	printf("PASS: test_quaternion_normalized\n");
}

int main(void)
{
	test_init_identity();
	test_static_level();
	test_quaternion_normalized();
	printf("All Madgwick tests passed.\n");
	return 0;
}
