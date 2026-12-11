# 电控B组的结营项目

## 注意：电压不足时机械臂可能抽搐，损坏硬件

## 一.文件结构

```
AAA_FinalProject/
├── Core/                 CubeMX 生成
├── Drivers/              ST HAL
├── Middlewares/          USB Host 库（有 USER PATCH + XBOX 驱动）
├── User/                 ★ 自己写的代码全部放这里（CubeMX 不会碰）
│   ├── BSP/              P4：串口、时间、LED
│   │   ├── bsp_uart.c/.h
│   │   ├── bsp_i2c.c/.h
│   │   └── bsp_time.c/.h
│   ├── PAD/              P4：手柄抽象
│   │   ├── pad.h
│   │   └── pad_xinput.c
│   ├── CHASSIS/          P1：底盘控制
│   │   ├── chassis.c/.h
│   │   ├── drv_motor.c/.h
│   │   └── drv_encoder.c/.h
│   ├── SENSOR/           P2：循迹
│   │   ├── track.c/.h
│   │   ├── line_pid.c/.h
│   │   └── bsp_line.c/.h
│   ├── ARM/              P3：机械臂
│   │   ├── arm.c/.h
│   │   └── pca9685.c/.h
│   └── APP/              P4：模式机、调度
│       ├── app_main.c/.h
│       └── app_mode.c/.h
└── USB_HOST/             P4
```

**每个目录 = 一个人的地盘。** 别人只能 `#include` 它的头文件，不能进去改 `.c`。


## 二.引脚分配(括号内为User Label)

### 麦轮
FL:Front-Left  FR:Front-Right  RL:Rear-Left  RR:Rear-Right
###### 前左轮
PE0(FL_IN1) IN1    PE9(FL_PWM) PWM\
PE1(FL_IN2) IN2\
PA6 编码器A相\
PA7 编码器B相    TIM3
###### 前右轮
PE2(FR_IN1) IN1    PE11(FR_PWM) PWM\
PE3(FR_IN2) IN2\
PC6 编码器A相\
PC7 编码器B相    TIM8
###### 后左轮
PE4(RL_IN1) IN1    PE13(RL_PWM) PWM\
PE5(RL_IN2) IN2\
PB6 编码器A相\
PB7 编码器B相    TIM4
###### 后右轮
PE6(RR_IN1) IN1    PE14(RR_PWM) PWM\
PE7(RR_IN2) IN2\
PA0 编码器A相\
PA1 编码器B相    TIM2
### 舵机
PB8 I2C1_SCL\
PB9 I2C1_SDA\
PB5(SERVO_OE) PCA9685使能(默认高电平)
### 循迹
PB10 I2C2_SCL\
PB11 I2C2_SDA
### 急停按钮
PB15(ESTOP)
