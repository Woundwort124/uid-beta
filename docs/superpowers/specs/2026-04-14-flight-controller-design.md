# 飞控系统设计文档

**日期：** 2026-04-14
**平台：** CH32V307 (RISC-V rv32imac)
**RTOS：** FreeRTOS

---

## 1. 概述

为 CH32V307 设计一款硬件无关的四旋翼飞控核心库。飞控本身不包含任何驱动代码，只定义数据接口，由外部平台代码负责读取传感器、输出电机指令。飞控核心接收 IMU 和磁力计数据，通过 Madgwick 算法融合姿态，级联 PID 计算控制量，输出四路电机指令值。

**设计原则：飞控核心 = 纯算法，无硬件依赖，可在任何平台（包括 PC SITL）运行。**

---

## 2. 系统边界

```
┌─────────────────────────────────────────────────────────┐
│                    外部平台（硬件相关）                    │
│                                                         │
│  读 QMI8658A → imu_data_t ──────────────────────┐       │
│  读 QMC7983  → mag_data_t ──────────────────────┤       │
│  串口接收    → cmd_t      ──────────────────────┤       │
│                                                 ▼       │
│              ┌──────────────────────────────────────┐   │
│              │         飞控核心（硬件无关）            │   │
│              │                                      │   │
│              │  fc_update(imu, mag, cmd, dt)        │   │
│              │    → Madgwick 姿态融合                │   │
│              │    → 级联 PID                        │   │
│              │    → X型混控                         │   │
│              │    → motor_cmd_t                     │   │
│              └──────────────────┬───────────────────┘   │
│                                 │ motor_cmd_t            │
│  DSHOT300 输出 ←────────────────┘                       │
│  串口发送遥测  ←── attitude_t (fc_get_attitude())        │
└─────────────────────────────────────────────────────────┘
```

---

## 3. 飞控核心接口

### 3.1 数据类型（`fc_types.h`）

```c
/* IMU 原始数据，由外部填充 */
typedef struct {
    float gyro[3];        /* rad/s, XYZ */
    float accel[3];       /* m/s², XYZ */
    uint32_t timestamp_us;
} imu_data_t;

/* 磁力计数据，由外部填充 */
typedef struct {
    float mag[3];         /* uT, XYZ */
    uint8_t updated;      /* 1=本帧有新数据 */
} mag_data_t;

/* 上位机指令，由外部填充 */
typedef struct {
    float roll_sp;        /* rad */
    float pitch_sp;       /* rad */
    float yaw_rate_sp;    /* rad/s */
    float throttle;       /* 0.0~1.0 */
    uint8_t armed;        /* 0=锁定, 1=解锁 */
} cmd_t;

/* 姿态输出，供外部读取遥测 */
typedef struct {
    float roll, pitch, yaw;  /* 欧拉角, rad */
    float q[4];              /* 四元数 [w,x,y,z] */
} attitude_t;

/* 电机指令输出，由外部转换为 DSHOT/PWM */
typedef struct {
    uint16_t motor[4];    /* 归一化值 0~1000，外部映射到具体协议范围 */
} motor_cmd_t;
```

### 3.2 核心 API（`fc_core.h`）

```c
/* 初始化飞控，设置 Madgwick beta 和 PID 参数 */
void fc_init(const fc_config_t *cfg);

/* 每个控制周期调用一次，dt 单位秒 */
/* 输入：最新传感器数据和指令；输出：电机指令 */
void fc_update(const imu_data_t *imu,
               const mag_data_t *mag,
               const cmd_t *cmd,
               float dt,
               motor_cmd_t *out);

/* 读取当前姿态（供遥测使用） */
void fc_get_attitude(attitude_t *att);
```

### 3.3 配置参数（`fc_config_t`）

```c
typedef struct {
    float madgwick_beta;      /* 融合增益，默认 0.1 */
    float pid_roll_kp, pid_roll_ki, pid_roll_kd;
    float pid_pitch_kp, pid_pitch_ki, pid_pitch_kd;
    float pid_yaw_kp, pid_yaw_ki, pid_yaw_kd;
    float pid_rate_kp, pid_rate_ki, pid_rate_kd;  /* 内环共用 */
} fc_config_t;
```

---

## 4. 内部算法

### 4.1 Madgwick 姿态融合（`madgwick.c`）

- 每帧执行一次，dt 由调用方传入
- `mag.updated == 1` 时使用 9 轴融合，否则退化为 6 轴
- 内部维护四元数状态，输出转换为欧拉角

### 4.2 级联 PID（`pid.c` + `fc_core.c`）

外环（角度环）：
```
误差 = angle_sp - angle_measured
输出 = 角速度设定点（限幅后送内环）
```

内环（角速度环）：
```
误差 = gyro_sp - gyro_measured
输出 = 各轴控制量
```

### 4.3 X 型四旋翼混控（`mixer.c`）

```
M1(左前) = throttle + pitch - roll + yaw
M2(右前) = throttle + pitch + roll - yaw
M3(右后) = throttle - pitch + roll + yaw
M4(左后) = throttle - pitch - roll - yaw
```

输出限幅到 [0, 1000]，`armed == 0` 时强制输出 0。

---

## 5. 文件结构

```
User/
├── fc_types.h       ← 所有数据结构定义
├── fc_core.c/h      ← fc_init(), fc_update(), fc_get_attitude()
├── madgwick.c/h     ← Madgwick 9轴/6轴融合算法
├── pid.c/h          ← 通用 PID 控制器（无状态结构体）
└── mixer.c/h        ← X型四旋翼混控
```

外部平台代码（不属于飞控核心，由用户自行实现）：
```
User/
├── main.c           ← FreeRTOS 任务创建
├── imu_task.c       ← 读 QMI8658A → 调 fc_update()
├── comm_task.c      ← 串口收发，填 cmd_t，读 attitude_t
└── dshot.c          ← 将 motor_cmd_t 转为 DSHOT300 波形
```

---

## 6. 资源占用估算

飞控核心本身无任务，资源由外部平台决定。典型配置：

| 模块 | RAM 占用 |
|------|----------|
| Madgwick 状态（四元数） | 16 bytes |
| PID 状态（6个控制器） | ~144 bytes |
| 总计 | < 200 bytes |

飞控核心无动态内存分配，全部静态存储。
