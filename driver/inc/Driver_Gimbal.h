#ifndef __DRIVER_GIMBAL_H
#define __DRIVER_GIMBAL_H

#include "stm32f4xx.h"
#include "Driver_PID.h"

typedef enum {
    YAW_DJI_CAN,     // DJI 3508 / 6020 / 2006
    YAW_UNITREE_UART // 宇树 RS485 / UART 电机
} Yaw_Motor_Type_e;

typedef struct Yaw_Type Yaw_Type;
typedef struct Pitch_Type Pitch_Type;

// 声明角度控制结构体，解决不同电机方法使用参数不一致的问题
typedef struct {
    // MIT的5变量控制
    float pos_des; // 目标角度
    float vel_des; // 目标速度
    float tau_ff;  // 前馈力矩
    float kp;      // 刚度系数
    float kd;      // 阻尼系数
} Yaw_Command_t;

// 设置期望状态
typedef void (*Set_TargetYawFunc)(Yaw_Type *self, Yaw_Command_t *yaw_command);
// 读取关节当前角度 (统一输出 rad)
typedef float (*Get_AngleYawFunc)(Yaw_Type *self);
// 读取IMU当前yaw角度(rad)
typedef float (*Get_IMU_AngleFunc)(Yaw_Type *self);
// 读取关节当前转速 (统一输出 rad/s)
typedef float (*Get_SpeedYawFunc)(Yaw_Type *self);
// 读取IMU当前yaw角速度(rad/s)
typedef float (*Get_IMU_SpeedFunc)(Yaw_Type *self);
// 检查关节是否在线/正常
typedef uint8_t (*Is_OnlineYawFunc)(Yaw_Type *self);
// 打开/关闭关节输出
typedef void (*Input_EnableYawFunc)(Yaw_Type *self, uint8_t NewState);
// 给yaw_command置0
typedef void (*Yaw_Command_DeInitFunc)(Yaw_Type *self);


struct Yaw_Type{
    Yaw_Motor_Type_e type;  // 电机类型
    void            *motor; // 电机结构体指针

    PID_Type     *pos_pid;     // 位置PID
    PID_Type     *speed_pid;   // 速度PID

    PID_Type     *chassis_follow_pid;   //底盘跟随PID
    float         target_angle;         //期待目标角度
    Yaw_Command_t yaw_command;          // 电机控制结构体

    // 抽象控制接口 (方法多态绑定)
    // 设置期望状态
    void (*Set_Target)(Yaw_Type *self, Yaw_Command_t *yaw_command);
    // 读取关节当前角度 (统一输出 rad)
    float (*Get_Angle)(Yaw_Type *self);
    // 读取IMU当前yaw角度(rad)
    float (*Get_IMU_Angle)(Yaw_Type *self);
    // 读取关节当前转速 (统一输出 rad/s)
    float (*Get_Speed)(Yaw_Type *self);
    // 读取IMU当前yaw角速度(rad/s)
    float (*Get_IMU_Speed)(Yaw_Type *self);
    // 检查关节是否在线/正常
    uint8_t (*Is_Online)(Yaw_Type *self);
    // 打开/关闭关节输出
    void (*Input_Enable)(Yaw_Type *self, uint8_t NewState);
    // 给yaw_command置0
    void (*Yaw_Command_DeInit)(Yaw_Type *self);
};

float Get_Yaw_IMU_Angle(Yaw_Type *self);
float Get_Yaw_IMU_Speed(Yaw_Type *self);
void Yaw_Command_DeInit(Yaw_Type *self);
void Yaw_Init(Yaw_Type           *yaw,
              Yaw_Motor_Type_e    type,
              void               *motor,
              PID_Type           *pos_pid,
              PID_Type           *speed_pid,
              PID_Type           *chassis_follow_pid,
              Set_TargetYawFunc   Set_TargetYawFunccb,
              Get_AngleYawFunc    Get_AngleYawFunccb,
              Get_IMU_AngleFunc   Get_IMU_AngleFunccb,
              Get_SpeedYawFunc    Get_SpeedYawFunccb,
              Get_IMU_SpeedFunc   Get_IMU_SpeedFunccb,
              Is_OnlineYawFunc    Is_OnlineYawFunccb,
              Input_EnableYawFunc Input_EnableYawFunccb,
              Yaw_Command_DeInitFunc Yaw_Command_DeInitFunccb);

#endif
