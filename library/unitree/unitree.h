#ifndef __UNITREE_H
#define __UNITREE_H

#include "Driver_MecArm.h"
#include "Driver_Gimbal.h"
#include "FreeRTOS.h"

#define UNITREE_MAX_MOTORS_PER_BUS  16
#define UNITREE_BUFFER_SIZE         128
#define UNITREE_TIMEOUT_TICKS  pdMS_TO_TICKS(2) // 超时阈值：2ms

#pragma pack(push, 1)

/**
 * @brief 宇树8010电机下发控制数据包
 */
typedef struct {
    uint8_t  head[2];             // 帧头，例如 0xFE, 0xEE
    uint8_t  id             :4;   // 电机硬件 ID (0~14)
    uint8_t  mode           :3;   // 工作模式 (0: 阻尼/停止, 1: FOC闭环运控, 2: 校准)
    uint8_t                 :1;   // 占位 
    // 宇树的核心 5 参数阻抗控制模型:
    // T_output = tau_ff + Kp * (pos_des - pos_real) + Kd * (vel_des - vel_real)
    int16_t  target_torque;       // 前馈力矩 tau_ff (N·m)
    int16_t  target_speed;        // 期望角速度 vel_des (rad/s)
    int32_t  target_pos;          // 期望角度 pos_des (rad)
    int16_t  kp;                  // 关节刚度系数 Kp
    int16_t  kd;                  // 关节阻尼系数 Kd
    
    uint16_t crc16;               // CRC16 校验码
} Unitree_8010_SendFrame_t;

/**
 * @brief 宇树6014电机下发控制数据包
 */
typedef struct {          // 控制命令数据  共计20字节
    uint8_t  head[2];     // 数据包头	0xFE 0xEE 参与CRC
    uint8_t  id : 4;      // 电机ID		0~14  15表示向所有电机广播数据(此时无返回)
    uint8_t  status : 3;  // 工作模式	0.停机 1.FOC  2~7.保留
    uint8_t  timeout : 1; // 超时保护	0.关闭 1.开启（开启后超过1s未接到指令进入工作模式0）
    uint8_t  res;         // 保留
    int16_t  tor_des;     // 转子前馈扭矩  -32768~32767                    2560 = 1 Nm
    int16_t  spd_des;     // 转子目标速度  -32768~32767	                64/2π = 1 rad/s
    int32_t  pos_des;     // 转子目标位置  -2147483648~2147483647	        32768/2π = 1 rad
    int16_t  k_pos;       // 转子位置刚度  0~32767(-32768~-1保留)	12800 = 1 Nm/(rad/s)
    int16_t  k_spd;       // 转子速度刚度	0~32767(-32768~-1保留)	51200 = 1 Nm/(rad/s)
    uint32_t CRC32;       // CRC32-MPEG2   注意包含数据包头
} Unitree_6014_SendFrame_t;

/**
 * @brief 宇树8010电机反馈数据包
 */
typedef struct {
    uint8_t  head[2];               // 帧头
    uint8_t  id             :4;     // 电机 ID
    uint8_t  mode           :3;     // 当前运行模式
    uint8_t                 :1;     // 占位

    int16_t  torque;                // 当前实际输出力矩 (N·m)
    int16_t  speed;                 // 当前输出轴角速度 (rad/s)
    int32_t  pos;                   // 当前输出轴物理位置 (rad)
    
    int8_t   temperature;           // 电机温度 (℃)
    uint16_t error_code     :3;     // 故障状态字 (0为正常)
    uint16_t force          :12;    // 足端力
    uint16_t                 :1;     // 占位
    
    uint16_t crc16;                 // CRC16 校验码
} Unitree_8010_RecvFrame_t;

/**
 * @brief 宇树6014电机反馈数据包
 */
typedef struct {           // 返回数据  共计26字节
    uint8_t  head[2];      // 数据包头      0xFC 0xEE  不参与CRC
    uint8_t  id : 4;       // 电机ID       0~14  15保留
    uint8_t  status : 3;   // 工作模式	0.停机（上电默认值） 1.FOC  2~7.保留
    uint8_t  timeout : 1;  // 超时保护	0.没有超时  1.触发超时保护(需要控制位发0清除)
    int8_t   temp1;        // 驱动温度      -100~127(-128~-101保留)  1表示1℃
    uint8_t  temp2;        // 绕组温度      0~255    1表示1℃
    uint8_t  vol;          // 电机端电压    0~255    2表示1V
    int16_t  torque;       // 当前转子扭矩  -32768~32767	2560 = 1 Nm
    int16_t  speed;        // 当前转子速度  -32768~32767	64/2π = 1 rad/s
    int32_t  pos;          // 当前转子位置  -2147483648~2147483647   32768/2π = 1 rad
    uint32_t MError;       // MError错误:	0.正常 按位表示，详见表1，错误触发后status=0(停机)
    uint16_t RES1 : 13;    // 保留
    uint16_t MWarning : 3; // MWarning警告:   0.正常 按位表示，详见表2
    uint16_t RES2;         // 保留
    uint32_t CRC32;        // CRC32-MPEG2  注意不包含数据包头
} Unitree_6014_RecvFrame_t;

#pragma pack(pop)

typedef enum{
    Unitree_8010,
    Unitree_6014
}Unitree_Motor_e;

typedef struct {
    // 1. 静态参数与配置
    uint8_t  id;                // 电机 CAN/RS485 ID
    Unitree_Motor_e type;       // 电机型号
    int8_t   direction;         // 旋转方向极性 (1: 正向, -1: 反向)
    uint8_t  status;            // 电机目前是接收还是可发送状态(1:接收，0:发送)
    float    reduction_rate;    // 减速比 (如 6.33, 9.0)
    float    pos_offset;        // 关节零点偏移量 (rad)
    int8_t   inputEnabled;      // 输入启用
    
    // 2. 控制指令 (上层算法写入)
    struct {
        uint8_t mode;           // 模式控制
        float   target_angle;   // 关节期望角度 (rad)
        float   target_speed;   // 期望角速度 (rad/s)
        float   target_torque;  // 前馈力矩 (N·m)
        float   kp;             // 刚度增益
        float   kd;             // 阻尼增益
    } cmd;

    // 3. 状态反馈 (解包后更新)
    struct {
        float      angle;       // 经过零偏计算后的关节实际角度 (rad)
        float      speed;       // 关节实际角速度 (rad/s)
        float      torque;      // 关节实际输出力矩 (N·m)
        int8_t     temperature; // 温度(摄氏度)
        uint8_t	   temp2;       // 温度(6014的绕组温度)
        uint8_t    online;      // 在线标志位 (1: 在线, 0: 离线，2：故障)
        uint32_t   error_code;  // 错误代码，参见电机反馈【电机错误标识】
        TickType_t updated_at;  // 最后收到反馈的心跳时间戳 (用于看门狗)
    } state;

} Unitree_Motor_Type;

typedef struct {
    USART_TypeDef      *usart;                          // 绑定的物理串口 (如 USART6)
    uint32_t            deviceID;                       //USART的ID，方便使用自己维护的usart表
    Unitree_Motor_Type *motors[UNITREE_MAX_MOTORS_PER_BUS]; // 挂在该总线上的电机指针数组
    uint8_t             motor_count;                    // 当前挂载的电机数量
    uint8_t             polling_index;                  // 当前轮询到的电机序号
    
    // DMA 收发缓冲区
    uint8_t             tx_buf[UNITREE_BUFFER_SIZE];
    uint8_t             rx_buf[UNITREE_BUFFER_SIZE];
    
    // 状态控制
    volatile uint8_t    IsBusy;                         // 总线状态（1：繁忙，0：空闲）
    TickType_t          last_send_time;                 // 发送时间戳 (用于超时检测)
} Unitree_Bridge_Type;


unsigned short Get_CRC16_CCITT(unsigned char *pchMessage, unsigned int dwLength);
void Unitree_Motor_Init(Unitree_Motor_Type *motor,
                        Unitree_Motor_e type,
                        int8_t inputEnabled,
                        uint8_t id, 
                        float reduction_rate, 
                        int8_t dir, 
                        float zero_offset);
void Unitree_Bridge_Init(Unitree_Bridge_Type *bridge,
                         USART_TypeDef *usartx,uint32_t deviceID);
void Unitree_Bridge_Bind(Unitree_Bridge_Type *bridge,Unitree_Motor_Type *motor);
void Unitree_Receive(Unitree_Bridge_Type *bridge);
void Unitree_Circular_Send(Unitree_Bridge_Type *bridge,uint8_t safetymode);
void Unitree_Bridge_Send(Unitree_Bridge_Type *bridge,uint8_t safetymode);
uint8_t Unitree_Motor_Safety_Test(Unitree_Bridge_Type *bridge, uint8_t motor_id);

void Unitree_Set_Target(Arm_Joint_Type *self, Joint_Command_t *joint_command);
float Unitree_Get_Angle(Arm_Joint_Type *self);
float Unitree_Get_Speed(Arm_Joint_Type *self);
uint8_t Unitree_Is_Online(Arm_Joint_Type *self);
void Unitree_Input_Enable(Arm_Joint_Type *self, uint8_t NewState);

void Unitree_Set_Yaw_Target(Yaw_Type *self, Yaw_Command_t *yaw_command);
float Unitree_Get_Yaw_Angle(Yaw_Type *self);
float Unitree_Get_Yaw_Speed(Yaw_Type *self);
uint8_t Unitree_Is_Yaw_Online(Yaw_Type *self);
void Unitree_Input_Yaw_Enable(Yaw_Type *self, uint8_t NewState);
#endif
