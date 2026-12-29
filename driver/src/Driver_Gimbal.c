#include "Driver_Gimbal.h"
#include "handle.h"

float Get_Yaw_IMU_Angle(Yaw_Type *self){
    return (float) ((ProtocolData.boardC2A.gimbal_angle.yaw) / 180 * PI);
}

float Get_Yaw_IMU_Speed(Yaw_Type *self){
    return (float) ((ProtocolData.boardC2A.gimbal_angle.yaw_speed) / 180 * PI);
}

void Yaw_Command_DeInit(Yaw_Type *self){
    self->yaw_command.kd=0.0f;
    self->yaw_command.kp=0.0f;
    self->yaw_command.pos_des=0.0f;
    self->yaw_command.tau_ff=0.0f;
    self->yaw_command.vel_des=0.0f;
}

/**
 * @brief 初始化Yaw轴，绑定电机实例及相关控制接口
 * @param yaw Yaw轴结构体指针
 * @param type Yaw轴电机类型
 * @param motor 电机实例指针
 * @param *pos_pid yaw轴位置PID
 * @param *speed_pid yaw轴速度PID
 * @param *chassis_follow_pid 底盘跟随PID
 * @param Set_TargetYawFunccb 设置Yaw轴控制目标的回调函数
 * @param Get_AngleYawFunccb 获取电机反馈角度的回调函数
 * @param Get_IMU_AngleFunccb 获取IMU解算的Yaw角度的回调函数
 * @param Get_SpeedYawFunccb 获取电机反馈转速的回调函数
 * @param Get_IMU_SpeedFunccb 获取IMU测得的Yaw轴角速度的回调函数
 * @param Is_OnlineYawFunccb 检测电机在线状态的回调函数
 * @param Input_EnableYawFunccb 设置电机使能状态的回调函数
 * @param Yaw_Command_DeInitFunccb 给yaw_command置0
 * @return void
 */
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
              Yaw_Command_DeInitFunc Yaw_Command_DeInitFunccb) {
    yaw->type               = type;
    yaw->motor              = motor;
    yaw->pos_pid            = pos_pid;
    yaw->speed_pid          = speed_pid;
    yaw->target_angle       = 0.0f;
    yaw->chassis_follow_pid = chassis_follow_pid;
    yaw->Set_Target         = Set_TargetYawFunccb;
    yaw->Get_Angle          = Get_AngleYawFunccb;
    yaw->Get_IMU_Angle      = Get_IMU_AngleFunccb;
    yaw->Get_Speed          = Get_SpeedYawFunccb;
    yaw->Get_IMU_Speed      = Get_IMU_SpeedFunccb;
    yaw->Is_Online          = Is_OnlineYawFunccb;
    yaw->Input_Enable       = Input_EnableYawFunccb;
    yaw->Yaw_Command_DeInit = Yaw_Command_DeInitFunccb;
}

