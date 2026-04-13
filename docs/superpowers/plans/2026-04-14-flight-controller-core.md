# Flight Controller Core Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use `superpowers:executing-plans` to implement this plan task-by-task. It will decide whether each batch should run in parallel or serial subagent mode and will pass only task-local context to each subagent. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 实现硬件无关的四旋翼飞控核心库，包含 Madgwick 姿态融合、级联 PID 和 X 型混控。

**Architecture:** 纯 C 算法库，无任何硬件依赖。外部调用 `fc_update()` 传入传感器数据和指令，得到电机输出值。内部由 Madgwick → 级联 PID → 混控三级流水线组成。

**Tech Stack:** C99, riscv-none-embed-gcc (目标), gcc (主机端测试)

---

## 文件结构

| 文件 | 职责 |
|------|------|
| `User/fc_types.h` | 所有共享数据结构：`imu_data_t`, `mag_data_t`, `cmd_t`, `attitude_t`, `motor_cmd_t`, `fc_config_t` |
| `User/madgwick.h` | Madgwick 状态结构体 + API 声明 |
| `User/madgwick.c` | Madgwick 6轴/9轴融合实现 |
| `User/pid.h` | PID 控制器结构体 + API 声明 |
| `User/pid.c` | 通用 PID 实现（带积分限幅） |
| `User/mixer.h` | 混控 API 声明 |
| `User/mixer.c` | X 型四旋翼混控实现 |
| `User/fc_core.h` | `fc_init()`, `fc_update()`, `fc_get_attitude()` 声明 |
| `User/fc_core.c` | 飞控主逻辑，串联以上三个模块 |
| `tests/test_pid.c` | PID 单元测试（主机端 gcc） |
| `tests/test_madgwick.c` | Madgwick 单元测试 |
| `tests/test_mixer.c` | 混控单元测试 |
| `tests/test_fc_core.c` | 集成测试 |

---

## Task 1: 数据类型定义（`fc_types.h`）

**Files:**
- Create: `User/fc_types.h`

- [ ] **Step 1: 创建 `fc_types.h`**

```c
#ifndef FC_TYPES_H
#define FC_TYPES_H

#include <stdint.h>

typedef struct {
	float gyro[3];        /* rad/s, [roll, pitch, yaw] */
	float accel[3];       /* m/s², [x, y, z] */
	uint32_t timestamp_us;
} imu_data_t;

typedef struct {
	float mag[3];         /* uT, [x, y, z] */
	uint8_t updated;      /* 1=本帧有新数据 */
} mag_data_t;

typedef struct {
	float roll_sp;        /* rad */
	float pitch_sp;       /* rad */
	float yaw_rate_sp;    /* rad/s */
	float throttle;       /* 0.0~1.0 */
	uint8_t armed;        /* 0=锁定, 1=解锁 */
} cmd_t;

typedef struct {
	float roll, pitch, yaw; /* 欧拉角, rad */
	float q[4];             /* 四元数 [w, x, y, z] */
} attitude_t;

typedef struct {
	uint16_t motor[4];    /* 归一化值 0~1000，M1=左前,M2=右前,M3=右后,M4=左后 */
} motor_cmd_t;

typedef struct {
	float madgwick_beta;
	float pid_roll_kp,  pid_roll_ki,  pid_roll_kd;
	float pid_pitch_kp, pid_pitch_ki, pid_pitch_kd;
	float pid_yaw_kp,   pid_yaw_ki,   pid_yaw_kd;
	float pid_rate_kp,  pid_rate_ki,  pid_rate_kd; /* 内环三轴共用 */
} fc_config_t;

#endif /* FC_TYPES_H */
```

- [ ] **Step 2: 提交**

```bash
git add User/fc_types.h
git commit -m "feat: add fc_types.h - shared data structures for FC core"
```

---

## Task 2: PID 控制器

**Files:**
- Create: `User/pid.h`
- Create: `User/pid.c`
- Create: `tests/test_pid.c`

- [ ] **Step 1: 创建 `tests/test_pid.c`（先写测试）**

```c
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
```

- [ ] **Step 2: 创建 `User/pid.h`**

```c
#ifndef PID_H
#define PID_H

typedef struct {
	float kp, ki, kd;
	float imax;       /* 积分限幅 */
	float integral;
	float prev_error;
} pid_t;

void  pid_init(pid_t *pid, float kp, float ki, float kd, float imax);
float pid_update(pid_t *pid, float error, float derivative, float dt);
void  pid_reset(pid_t *pid);

#endif /* PID_H */
```

- [ ] **Step 3: 创建 `User/pid.c`**

```c
#include "pid.h"

void pid_init(pid_t *pid, float kp, float ki, float kd, float imax)
{
	pid->kp = kp;
	pid->ki = ki;
	pid->kd = kd;
	pid->imax = imax;
	pid->integral = 0.0f;
	pid->prev_error = 0.0f;
}

float pid_update(pid_t *pid, float error, float derivative, float dt)
{
	pid->integral += error * dt;
	if (pid->integral >  pid->imax) pid->integral =  pid->imax;
	if (pid->integral < -pid->imax) pid->integral = -pid->imax;

	return pid->kp * error
	     + pid->ki * pid->integral
	     + pid->kd * derivative;
}

void pid_reset(pid_t *pid)
{
	pid->integral   = 0.0f;
	pid->prev_error = 0.0f;
}
```

- [ ] **Step 4: 运行测试，确认通过**

```bash
mkdir -p tests
gcc -o tests/test_pid tests/test_pid.c User/pid.c -lm -Wall && ./tests/test_pid
```

期望输出：
```
PASS: test_proportional_only
PASS: test_integral_accumulates
PASS: test_integral_clamp
PASS: test_reset_clears_state
All PID tests passed.
```

- [ ] **Step 5: 提交**

```bash
git add User/pid.h User/pid.c tests/test_pid.c
git commit -m "feat: add PID controller with integral clamp"
```

---

## Task 3: X 型混控（`mixer.c`）

**Files:**
- Create: `User/mixer.h`
- Create: `User/mixer.c`
- Create: `tests/test_mixer.c`

- [ ] **Step 1: 创建 `tests/test_mixer.c`**

```c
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
	/* armed=0 由 fc_core 保证输出为0，mixer 本身不处理 armed */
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
```

- [ ] **Step 2: 创建 `User/mixer.h`**

```c
#ifndef MIXER_H
#define MIXER_H

#include "fc_types.h"

/*
 * X型四旋翼混控
 * throttle: 0.0~1.0
 * roll/pitch/yaw: 归一化控制量，范围 -1.0~1.0
 * out->motor[]: 0~1000
 */
void mixer_update(float throttle, float roll, float pitch, float yaw,
                  motor_cmd_t *out);

#endif /* MIXER_H */
```

- [ ] **Step 3: 创建 `User/mixer.c`**

```c
#include "mixer.h"

static uint16_t clamp_motor(float v)
{
	if (v < 0.0f)    return 0;
	if (v > 1000.0f) return 1000;
	return (uint16_t)v;
}

void mixer_update(float throttle, float roll, float pitch, float yaw,
                  motor_cmd_t *out)
{
	float t = throttle * 1000.0f;
	float r = roll     * 500.0f;
	float p = pitch    * 500.0f;
	float y = yaw      * 500.0f;

	out->motor[0] = clamp_motor(t - r + p + y); /* M1 左前 */
	out->motor[1] = clamp_motor(t + r + p - y); /* M2 右前 */
	out->motor[2] = clamp_motor(t + r - p + y); /* M3 右后 */
	out->motor[3] = clamp_motor(t - r - p - y); /* M4 左后 */
}
```

- [ ] **Step 4: 运行测试**

```bash
gcc -o tests/test_mixer tests/test_mixer.c User/mixer.c -lm -Wall && ./tests/test_mixer
```

期望输出：
```
PASS: test_hover
PASS: test_clamp
PASS: test_roll_differential
All mixer tests passed.
```

- [ ] **Step 5: 提交**

```bash
git add User/mixer.h User/mixer.c tests/test_mixer.c
git commit -m "feat: add X-type quadrotor mixer with output clamp"
```

---

## Task 4: Madgwick 姿态融合

**Files:**
- Create: `User/madgwick.h`
- Create: `User/madgwick.c`
- Create: `tests/test_madgwick.c`

- [ ] **Step 1: 创建 `tests/test_madgwick.c`**

```c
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
```

- [ ] **Step 2: 创建 `User/madgwick.h`**

```c
#ifndef MADGWICK_H
#define MADGWICK_H

typedef struct {
	float q[4];   /* 四元数 [w, x, y, z] */
	float beta;   /* 融合增益 */
} madgwick_t;

void madgwick_init(madgwick_t *mw, float beta);

/* 6轴融合（无磁力计） */
void madgwick_update_6dof(madgwick_t *mw,
                          const float gyro[3],
                          const float accel[3],
                          float dt);

/* 9轴融合（含磁力计） */
void madgwick_update_9dof(madgwick_t *mw,
                          const float gyro[3],
                          const float accel[3],
                          const float mag[3],
                          float dt);

/* 四元数转欧拉角，单位 rad */
void madgwick_get_euler(const madgwick_t *mw,
                        float *roll, float *pitch, float *yaw);

#endif /* MADGWICK_H */
```

- [ ] **Step 3: 创建 `User/madgwick.c`**

```c
#include "madgwick.h"
#include <math.h>

void madgwick_init(madgwick_t *mw, float beta)
{
	mw->q[0] = 1.0f; mw->q[1] = 0.0f;
	mw->q[2] = 0.0f; mw->q[3] = 0.0f;
	mw->beta = beta;
}

static void normalize3(float v[3])
{
	float n = sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
	if (n < 1e-10f) return;
	v[0] /= n; v[1] /= n; v[2] /= n;
}

static void normalize4(float q[4])
{
	float n = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
	if (n < 1e-10f) return;
	q[0] /= n; q[1] /= n; q[2] /= n; q[3] /= n;
}

void madgwick_update_6dof(madgwick_t *mw,
                          const float gyro[3],
                          const float accel[3],
                          float dt)
{
	float q0=mw->q[0], q1=mw->q[1], q2=mw->q[2], q3=mw->q[3];
	float ax=accel[0], ay=accel[1], az=accel[2];
	float gx=gyro[0],  gy=gyro[1],  gz=gyro[2];

	float a[3] = {ax, ay, az};
	normalize3(a);
	ax=a[0]; ay=a[1]; az=a[2];

	/* 梯度下降步骤 */
	float f0 = 2.0f*(q1*q3 - q0*q2) - ax;
	float f1 = 2.0f*(q0*q1 + q2*q3) - ay;
	float f2 = 2.0f*(0.5f - q1*q1 - q2*q2) - az;

	float j00=-2.0f*q2, j01= 2.0f*q3, j02=-2.0f*q0, j03= 2.0f*q1;
	float j10= 2.0f*q1, j11= 2.0f*q0, j12= 2.0f*q3, j13= 2.0f*q2;
	float j20= 0.0f,    j21=-4.0f*q1, j22=-4.0f*q2, j23= 0.0f;

	float s0 = j00*f0 + j10*f1 + j20*f2;
	float s1 = j01*f0 + j11*f1 + j21*f2;
	float s2 = j02*f0 + j12*f1 + j22*f2;
	float s3 = j03*f0 + j13*f1 + j23*f2;
	float sn[4] = {s0,s1,s2,s3};
	normalize4(sn);

	float qdot0 = 0.5f*(-q1*gx - q2*gy - q3*gz) - mw->beta*sn[0];
	float qdot1 = 0.5f*( q0*gx + q2*gz - q3*gy) - mw->beta*sn[1];
	float qdot2 = 0.5f*( q0*gy - q1*gz + q3*gx) - mw->beta*sn[2];
	float qdot3 = 0.5f*( q0*gz + q1*gy - q2*gx) - mw->beta*sn[3];

	mw->q[0] = q0 + qdot0*dt;
	mw->q[1] = q1 + qdot1*dt;
	mw->q[2] = q2 + qdot2*dt;
	mw->q[3] = q3 + qdot3*dt;
	normalize4(mw->q);
}

void madgwick_update_9dof(madgwick_t *mw,
                          const float gyro[3],
                          const float accel[3],
                          const float mag[3],
                          float dt)
{
	float q0=mw->q[0], q1=mw->q[1], q2=mw->q[2], q3=mw->q[3];
	float ax=accel[0], ay=accel[1], az=accel[2];
	float mx=mag[0],   my=mag[1],   mz=mag[2];
	float gx=gyro[0],  gy=gyro[1],  gz=gyro[2];

	float a[3]={ax,ay,az}; normalize3(a); ax=a[0];ay=a[1];az=a[2];
	float m[3]={mx,my,mz}; normalize3(m); mx=m[0];my=m[1];mz=m[2];

	/* 参考磁场方向 */
	float hx = 2.0f*(mx*(0.5f-q2*q2-q3*q3)+my*(q1*q2-q0*q3)+mz*(q1*q3+q0*q2));
	float hy = 2.0f*(mx*(q1*q2+q0*q3)+my*(0.5f-q1*q1-q3*q3)+mz*(q2*q3-q0*q1));
	float bx = sqrtf(hx*hx+hy*hy);
	float bz = 2.0f*(mx*(q1*q3-q0*q2)+my*(q2*q3+q0*q1)+mz*(0.5f-q1*q1-q2*q2));

	float f0 = 2.0f*(q1*q3-q0*q2)-ax;
	float f1 = 2.0f*(q0*q1+q2*q3)-ay;
	float f2 = 2.0f*(0.5f-q1*q1-q2*q2)-az;
	float f3 = 2.0f*bx*(0.5f-q2*q2-q3*q3)+2.0f*bz*(q1*q3-q0*q2)-mx;
	float f4 = 2.0f*bx*(q1*q2-q0*q3)+2.0f*bz*(q0*q1+q2*q3)-my;
	float f5 = 2.0f*bx*(q0*q2+q1*q3)+2.0f*bz*(0.5f-q1*q1-q2*q2)-mz;
	(void)bz;

	float s0 = -2.0f*q2*f0+2.0f*q1*f1+(-2.0f*bz*q2)*f3+(-2.0f*bx*q3+2.0f*bz*q1)*f4+(2.0f*bx*q2)*f5;
	float s1 =  2.0f*q3*f0+2.0f*q0*f1-4.0f*q1*f2+(2.0f*bz*q3)*f3+(2.0f*bx*q2+2.0f*bz*q0)*f4+(2.0f*bx*q3-4.0f*bz*q1)*f5;
	float s2 = -2.0f*q0*f0+2.0f*q3*f1-4.0f*q2*f2+(-4.0f*bx*q2-2.0f*bz*q0)*f3+(2.0f*bx*q1+2.0f*bz*q3)*f4+(2.0f*bx*q0-4.0f*bz*q2)*f5;
	float s3 =  2.0f*q1*f0+2.0f*q2*f1+(-4.0f*bx*q3+2.0f*bz*q1)*f3+(-2.0f*bx*q0+2.0f*bz*q2)*f4+(2.0f*bx*q1)*f5;
	float sn[4]={s0,s1,s2,s3}; normalize4(sn);

	float qdot0 = 0.5f*(-q1*gx-q2*gy-q3*gz)-mw->beta*sn[0];
	float qdot1 = 0.5f*( q0*gx+q2*gz-q3*gy)-mw->beta*sn[1];
	float qdot2 = 0.5f*( q0*gy-q1*gz+q3*gx)-mw->beta*sn[2];
	float qdot3 = 0.5f*( q0*gz+q1*gy-q2*gx)-mw->beta*sn[3];

	mw->q[0]=q0+qdot0*dt; mw->q[1]=q1+qdot1*dt;
	mw->q[2]=q2+qdot2*dt; mw->q[3]=q3+qdot3*dt;
	normalize4(mw->q);
}

void madgwick_get_euler(const madgwick_t *mw,
                        float *roll, float *pitch, float *yaw)
{
	float q0=mw->q[0], q1=mw->q[1], q2=mw->q[2], q3=mw->q[3];
	*roll  = atan2f(2.0f*(q0*q1+q2*q3), 1.0f-2.0f*(q1*q1+q2*q2));
	*pitch = asinf( 2.0f*(q0*q2-q3*q1));
	*yaw   = atan2f(2.0f*(q0*q3+q1*q2), 1.0f-2.0f*(q2*q2+q3*q3));
}
```

- [ ] **Step 4: 运行测试**

```bash
gcc -o tests/test_madgwick tests/test_madgwick.c User/madgwick.c -lm -Wall && ./tests/test_madgwick
```

期望输出：
```
PASS: test_init_identity
PASS: test_static_level
PASS: test_quaternion_normalized
All Madgwick tests passed.
```

- [ ] **Step 5: 提交**

```bash
git add User/madgwick.h User/madgwick.c tests/test_madgwick.c
git commit -m "feat: add Madgwick 6DOF/9DOF attitude fusion"
```

---

## Task 5: 飞控核心（`fc_core.c`）

**Files:**
- Create: `User/fc_core.h`
- Create: `User/fc_core.c`
- Create: `tests/test_fc_core.c`

- [ ] **Step 1: 创建 `tests/test_fc_core.c`**

```c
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
```

- [ ] **Step 2: 创建 `User/fc_core.h`**

```c
#ifndef FC_CORE_H
#define FC_CORE_H

#include "fc_types.h"

void fc_init(const fc_config_t *cfg);
void fc_update(const imu_data_t *imu,
               const mag_data_t *mag,
               const cmd_t *cmd,
               float dt,
               motor_cmd_t *out);
void fc_get_attitude(attitude_t *att);

#endif /* FC_CORE_H */
```

- [ ] **Step 3: 创建 `User/fc_core.c`**

```c
#include "fc_core.h"
#include "madgwick.h"
#include "pid.h"
#include "mixer.h"

static madgwick_t s_mw;
static pid_t s_pid_roll, s_pid_pitch, s_pid_yaw;
static pid_t s_pid_roll_rate, s_pid_pitch_rate, s_pid_yaw_rate;
static attitude_t s_att;

void fc_init(const fc_config_t *cfg)
{
	madgwick_init(&s_mw, cfg->madgwick_beta);

	pid_init(&s_pid_roll,  cfg->pid_roll_kp,  cfg->pid_roll_ki,  cfg->pid_roll_kd,  1.0f);
	pid_init(&s_pid_pitch, cfg->pid_pitch_kp, cfg->pid_pitch_ki, cfg->pid_pitch_kd, 1.0f);
	pid_init(&s_pid_yaw,   cfg->pid_yaw_kp,   cfg->pid_yaw_ki,   cfg->pid_yaw_kd,   1.0f);

	pid_init(&s_pid_roll_rate,  cfg->pid_rate_kp, cfg->pid_rate_ki, cfg->pid_rate_kd, 1.0f);
	pid_init(&s_pid_pitch_rate, cfg->pid_rate_kp, cfg->pid_rate_ki, cfg->pid_rate_kd, 1.0f);
	pid_init(&s_pid_yaw_rate,   cfg->pid_rate_kp, cfg->pid_rate_ki, cfg->pid_rate_kd, 1.0f);
}

void fc_update(const imu_data_t *imu,
               const mag_data_t *mag,
               const cmd_t *cmd,
               float dt,
               motor_cmd_t *out)
{
	/* 1. 姿态融合 */
	if (mag->updated)
		madgwick_update_9dof(&s_mw, imu->gyro, imu->accel, mag->mag, dt);
	else
		madgwick_update_6dof(&s_mw, imu->gyro, imu->accel, dt);

	madgwick_get_euler(&s_mw, &s_att.roll, &s_att.pitch, &s_att.yaw);
	s_att.q[0]=s_mw.q[0]; s_att.q[1]=s_mw.q[1];
	s_att.q[2]=s_mw.q[2]; s_att.q[3]=s_mw.q[3];

	/* 2. 解锁检查 */
	if (!cmd->armed) {
		out->motor[0]=out->motor[1]=out->motor[2]=out->motor[3]=0;
		pid_reset(&s_pid_roll);  pid_reset(&s_pid_pitch);  pid_reset(&s_pid_yaw);
		pid_reset(&s_pid_roll_rate); pid_reset(&s_pid_pitch_rate); pid_reset(&s_pid_yaw_rate);
		return;
	}

	/* 3. 外环：角度 → 角速度设定点 */
	float roll_rate_sp  = pid_update(&s_pid_roll,  cmd->roll_sp  - s_att.roll,  0.0f, dt);
	float pitch_rate_sp = pid_update(&s_pid_pitch, cmd->pitch_sp - s_att.pitch, 0.0f, dt);
	float yaw_rate_sp   = cmd->yaw_rate_sp; /* 偏航直接给角速度设定点 */

	/* 4. 内环：角速度 → 控制量 */
	float roll_out  = pid_update(&s_pid_roll_rate,  roll_rate_sp  - imu->gyro[0], 0.0f, dt);
	float pitch_out = pid_update(&s_pid_pitch_rate, pitch_rate_sp - imu->gyro[1], 0.0f, dt);
	float yaw_out   = pid_update(&s_pid_yaw_rate,   yaw_rate_sp   - imu->gyro[2], 0.0f, dt);

	/* 5. 混控输出 */
	mixer_update(cmd->throttle, roll_out, pitch_out, yaw_out, out);
}

void fc_get_attitude(attitude_t *att)
{
	*att = s_att;
}
```

- [ ] **Step 4: 运行集成测试**

```bash
gcc -o tests/test_fc_core \
    tests/test_fc_core.c \
    User/fc_core.c User/madgwick.c User/pid.c User/mixer.c \
    -lm -Wall && ./tests/test_fc_core
```

期望输出：
```
PASS: test_disarmed_zero_output
PASS: test_armed_hover_equal_motors
PASS: test_get_attitude_returns_data
All fc_core tests passed.
```

- [ ] **Step 5: 提交**

```bash
git add User/fc_core.h User/fc_core.c tests/test_fc_core.c
git commit -m "feat: add fc_core - main flight controller update loop"
```

---

## Task 6: 运行全部测试并最终提交

**Files:** 无新文件

- [ ] **Step 1: 运行全部测试**

```bash
gcc -o tests/test_pid     tests/test_pid.c     User/pid.c                                              -lm -Wall && ./tests/test_pid
gcc -o tests/test_mixer   tests/test_mixer.c   User/mixer.c                                            -lm -Wall && ./tests/test_mixer
gcc -o tests/test_madgwick tests/test_madgwick.c User/madgwick.c                                       -lm -Wall && ./tests/test_madgwick
gcc -o tests/test_fc_core tests/test_fc_core.c User/fc_core.c User/madgwick.c User/pid.c User/mixer.c  -lm -Wall && ./tests/test_fc_core
```

期望：全部输出 `All * tests passed.`，无 warning。

- [ ] **Step 2: 提交**

```bash
git add tests/
git commit -m "test: verify all FC core unit and integration tests pass"
```
