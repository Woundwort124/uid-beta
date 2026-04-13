#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../User/pid.h"

static void test_proportional_only(void)
{
	pid_t pid;
	pid_init(&pid, 2.0f, 0.0f, 0.0f, 100.0f);
	float out = pid_update(&pid, 5.0f, 0.0f, 0.01f);
	/* error=5, kp=2 → output=10 */
	assert(fabsf(out - 10.0f) < 1e-4f);
	printf("PASS: test_proportional_only\n");
}

static void test_integral_accumulates(void)
{
	pid_t pid;
	pid_init(&pid, 0.0f, 1.0f, 0.0f, 100.0f);
	pid_update(&pid, 1.0f, 0.0f, 0.01f); /* integral += 1*0.01 = 0.01 */
	float out = pid_update(&pid, 1.0f, 0.0f, 0.01f); /* integral = 0.02 */
	assert(fabsf(out - 0.02f) < 1e-4f);
	printf("PASS: test_integral_accumulates\n");
}

static void test_integral_clamp(void)
{
	pid_t pid;
	pid_init(&pid, 0.0f, 1.0f, 0.0f, 0.05f); /* imax=0.05 */
	for (int i = 0; i < 100; i++)
		pid_update(&pid, 1.0f, 0.0f, 0.01f);
	float out = pid_update(&pid, 1.0f, 0.0f, 0.01f);
	assert(fabsf(out) <= 0.05f + 1e-4f);
	printf("PASS: test_integral_clamp\n");
}

static void test_reset_clears_state(void)
{
	pid_t pid;
	pid_init(&pid, 0.0f, 1.0f, 0.0f, 100.0f);
	pid_update(&pid, 1.0f, 0.0f, 0.01f);
	pid_reset(&pid);
	float out = pid_update(&pid, 1.0f, 0.0f, 0.01f);
	assert(fabsf(out - 0.01f) < 1e-4f); /* 积分从零重新开始 */
	printf("PASS: test_reset_clears_state\n");
}

int main(void)
{
	test_proportional_only();
	test_integral_accumulates();
	test_integral_clamp();
	test_reset_clears_state();
	printf("All PID tests passed.\n");
	return 0;
}
