# 飞控系统设计文档

**日期：** 2026-04-14
**平台：** CH32V307 (RISC-V rv32imac)
**RTOS：** FreeRTOS

---

## 1. 概述

为 CH32V307 设计一款四旋翼飞控，支持上位机通过 USART 串口发送控制指令，使用 QMI8658A IMU + QMC7983 磁力计进行姿态感知，Madgwick 算法融合姿态，级联 PID 控制，DSHOT300 协议驱动四路无刷电调。

---

## 2. 整体架构

采用 FreeRTOS 多任务分层架构，按实时性要求分配优先级，任务间通过 Queue 传递数据，无共享内存。

```
┌─────────────────────────────────────────────────────┐
│                   CH32V307 飞控                      │
│                                                     │
│  ┌──────────┐    ┌──────────┐    ┌───────────────┐  │
│  │ IMU Task │    │ MAG Task │    │  COMM Task    │  │
│  │  1kHz    │    │  100Hz   │    │  异步串口      │  │
│  │QMI8658A  │    │ QMC7983  │    │  USART + DMA  │  │
│  └────┬─────┘    └────┬─────┘    └──────┬────────┘  │
│       │ Queue         │ Queue           │ Queue     │
│  ┌────▼──────────────▼─────┐    ┌──────▼────────┐  │
│  │    AHRS Task (1kHz)     │    │  CMD Buffer   │  │
│  │  Madgwick 姿态融合       │◄───│  上位机指令    │  │
│  │  roll/pitch/yaw         │    └───────────────┘  │
│  └────────────┬────────────┘                        │
│               │ Queue                               │
│  ┌────────────▼────────────┐                        │
│  │    PID Task (500Hz)     │                        │
│  │  角速度环 + 角度环        │                        │
│  └────────────┬────────────┘                        │
│               │ Queue                               │
│  ┌────────────▼────────────┐                        │
│  │   DSHOT Task (500Hz)    │                        │
│  │  4路 DSHOT300 via TIM   │                        │
│  └─────────────────────────┘                        │
└─────────────────────────────────────────────────────┘
```

### 任务优先级

| 任务 | 优先级 | 频率 | 触发方式 |
|------|--------|------|----------|
| IMU Task | 6（最高） | 1kHz | QMI8658A DRDY 中断 → Semaphore |
| AHRS Task | 5 | 1kHz | IMU Queue 驱动 |
| PID Task | 4 | 500Hz | 定时器 Semaphore |
| DSHOT Task | 4 | 500Hz | PID Queue 驱动 |
| MAG Task | 3 | 100Hz | vTaskDelay |
| COMM Task | 2 | 异步 | USART DMA 中断 |

---

## 3. 数据结构与接口

任务间通过 FreeRTOS Queue 传递结构体，零共享内存。

```c
/* IMU 原始数据 */
typedef struct {
    float gyro[3];        /* rad/s, XYZ */
    float accel[3];       /* m/s², XYZ */
    uint32_t timestamp_us;
} imu_data_t;

/* 磁力计数据 */
typedef struct {
    float mag[3];         /* uT, XYZ */
} mag_data_t;

/* 姿态解算输出 */
typedef struct {
    float roll, pitch, yaw;  /* 欧拉角, rad */
    float q[4];              /* 四元数 */
} attitude_t;

/* 上位机指令 */
typedef struct {
    float roll_sp, pitch_sp, yaw_rate_sp;  /* 设定点, rad / rad/s */
    float throttle;                         /* 油门 0.0~1.0 */
    uint8_t armed;                          /* 解锁标志 */
} cmd_t;

/* PID 输出 → DSHOT */
typedef struct {
    uint16_t motor[4];    /* DSHOT 指令值 48~2047 */
} motor_cmd_t;
```

### Queue 配置

| Queue | 深度 | 说明 |
|-------|------|------|
| `q_imu` | 2 | IMU→AHRS |
| `q_mag` | 2 | MAG→AHRS |
| `q_attitude` | 2 | AHRS→PID |
| `q_cmd` | 4 | COMM→PID，允许缓冲 |
| `q_motor` | 2 | PID→DSHOT |

---

## 4. 关键模块实现

### 4.1 IMU 驱动（QMI8658A）

- 复用 `examples/IIC_Sensor/` 现有驱动
- 配置 ODR 1kHz，DRDY 引脚接 EXTI
- 中断里释放 Binary Semaphore 唤醒 IMU Task

### 4.2 Madgwick 姿态融合

- 每 1ms 执行一次，dt = 0.001s
- 磁力计 100Hz 更新，有新数据时融合，否则仅用 gyro+accel
- beta 参数初始值 0.1，可通过串口在线调参
- 输出四元数，转换欧拉角供 PID 使用

### 4.3 级联 PID

外环（角度环，500Hz）：
```
误差 = angle_sp - angle_measured
输出 = 角速度设定点
```

内环（角速度环，500Hz）：
```
误差 = gyro_sp - gyro_measured
输出 = 电机混控输入
```

四旋翼 X 型混控：
```
M1(左前) = throttle + pitch - roll + yaw
M2(右前) = throttle + pitch + roll - yaw
M3(右后) = throttle - pitch + roll + yaw
M4(左后) = throttle - pitch - roll - yaw
```

### 4.4 DSHOT300 输出

- 位率 300kbps，每帧 16bit（11bit 指令 + 1bit 遥测请求 + 4bit CRC）
- TIM1 CH1~CH4 + DMA 输出，4路电机并行，CPU 零占用
- 指令范围：48（最低油门）~ 2047（最高油门），0~47 为特殊指令

### 4.5 串口通信协议

帧格式：
```
[0xAA][0x55][LEN][TYPE][PAYLOAD...][CRC8]
```

| TYPE | 方向 | 内容 |
|------|------|------|
| 0x01 | 上行 | `cmd_t`（解锁/油门/姿态设定点） |
| 0x02 | 下行 | `attitude_t` + 电机指令（遥测，10Hz） |

- RX：USART DMA + 空闲中断接收
- TX：USART DMA 发送
- COMM Task 不阻塞控制环路

---

## 5. 文件结构

```
User/
├── main.c              ← 任务创建、系统初始化
├── fc_types.h          ← 所有共享数据结构
├── fc_queues.h         ← 全局 Queue 句柄声明
├── imu_task.c/h        ← QMI8658A 读取 + Semaphore 触发
├── mag_task.c/h        ← QMC7983 读取
├── ahrs_task.c/h       ← Madgwick 融合主循环
├── madgwick.c/h        ← 纯算法，无硬件依赖
├── pid_task.c/h        ← 级联 PID + 混控
├── pid.c/h             ← 通用 PID 控制器
├── dshot_task.c/h      ← DSHOT300 帧生成 + TIM/DMA 输出
└── comm_task.c/h       ← 串口帧收发 + 协议解析
```

---

## 6. 资源占用

| 任务 | 栈大小 |
|------|--------|
| IMU Task | 256 words |
| AHRS Task | 512 words |
| PID Task | 256 words |
| DSHOT Task | 256 words |
| MAG Task | 256 words |
| COMM Task | 512 words |
| **合计** | **~2048 words = 8KB** |

FreeRTOS heap 配置 12KB，8KB 任务栈 + Queue 开销，余量充足。

---

## 7. 硬件引脚分配

| 功能 | 外设 | 引脚 |
|------|------|------|
| QMI8658A | I2C1 | PB6(SCL) / PB7(SDA) |
| QMI8658A DRDY | EXTI | PB8 |
| QMC7983 | I2C1（共享） | PB6 / PB7 |
| DSHOT M1~M4 | TIM1 CH1~CH4 | PA8/PA9/PA10/PA11 |
| 上位机串口 | USART2 | PA2(TX) / PA3(RX) |
| Debug printf | USART1 | PA9(TX) |
