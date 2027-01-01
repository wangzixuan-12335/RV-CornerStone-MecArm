#define __HANDLE_GLOBALS

#include "config.h"
#include "macro.h"
#include "handle.h"
#include "FreeRTOS.h"
#include "task.h"
#include "tasks.h"


int main(void) {
    /**
     * 这个项目是通通的机械臂的电控实现
     * 原来是6轴，这次比赛我们直接用了4轴，我代码尽量写了4轴的，但是改起来还是挺好改的
     */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    //初始化Delay
    Delay_Init(SystemCoreClock / 1000000U);
    //机械臂USART6
    BSP_USART6_Init(4000000,USART_IT_IDLE);
    //Vofa
    BSP_USART3_Init(500000,0);
    Vofa_Debug_Init(&vf_debug,3);
    //CAN总线
    BSP_CAN_Init();
    //遥控器
    BSP_DBUS_Init(&remoteBuffer);

    //====================================机械臂初始化=======================================
    //宇树电机桥初始化
    Unitree_Bridge_Init(&Unitree_Bridge,USART6,6);
    
    //6014关节0初始化
    //TODO:没有编码器校0 绑定6014 ID2
    Unitree_Motor_Init(&Unitree_MecArm_0,Unitree_6014,0,2,12.66f,1,0.0f);
    Unitree_Bridge_Bind(&Unitree_Bridge,&Unitree_MecArm_0);
    PID_Init(&Unitree_MecArm_0_PID,0.0f,0.00f,0.0f,0.0f,0.0f);

    //关节1,2
    //绑定6014 ID3
    //TODO:6014参数要重新整定，实在不行做额外重补
    Unitree_Motor_Init(&Unitree_MecArm_1,Unitree_6014,0,3,12.66f,1,4.22400236f);
    //绑定8010 ID1
    Unitree_Motor_Init(&Unitree_MecArm_2,Unitree_8010,0,1,6.33f,1,-2.5492413f);
    //宇树电机绑定宇树电机桥
    Unitree_Bridge_Bind(&Unitree_Bridge,&Unitree_MecArm_1);
    //TODO:要测试是不是这个PID让肩关节重力补偿效果很差
    PID_Init(&Unitree_MecArm_1_PID,0.0f,0.05f,0.0f,2.0f,2.0f);
    Unitree_Bridge_Bind(&Unitree_Bridge,&Unitree_MecArm_2);
    PID_Init(&Unitree_MecArm_2_PID,0.0f,0.02f,0.0f,2.5f,2.5f);

    //TODO:6020关节3初始化PID优化
    Motor_Init(&Motor6020_MecArm_3,GM6020,1,MOTOR_TYPE_GM6020,2.444444f,1,0);
    Motor_Set_Angle_Bias(&Motor6020_MecArm_3,38.9575272f);
    PID_Init(&Motor6020_MecArm_3_PosPID, 10.0f, 0.0f, 0.0f, 10.0f, 1.0f);
    PID_Init(&Motor6020_MecArm_3_SpeedPID, 300.0f, 100.0f, 0.0f, 16384.0f, 8000.0f);
    Bridge_Bind(&BridgeData,CAN2_BRIDGE,0x209,&Motor6020_MecArm_3);

    //PWM舵机PD12初始化
    BSP_PWM_Set_Port(&PWM_ArmEndServo,PWM_PD12);
    BSP_PWM_Init(&PWM_ArmEndServo,1680,1000,TIM_OCPolarity_Low);

    //关节0初始化
    Arm_Joint_Init(&Arm_Joint_0,
        JOINT_ACTUATOR_UNITREE_UART,
        &Unitree_MecArm_0,
        0.0f,0.0f,0.0f,0.0f,
        Unitree_Set_Target,
        Unitree_Get_Angle,
        Unitree_Get_Speed,
        Unitree_Is_Online,
    Unitree_Input_Enable);

    //关节1初始化
    Arm_Joint_Init(&Arm_Joint_1,
        JOINT_ACTUATOR_UNITREE_UART,
        &Unitree_MecArm_1,
        -1.59295785f,1.5306778f,0.0f,0.0f,
        Unitree_Set_Target,
        Unitree_Get_Angle,
        Unitree_Get_Speed,
        Unitree_Is_Online,
    Unitree_Input_Enable);

    //关节2初始化
    Arm_Joint_Init(&Arm_Joint_2,
        JOINT_ACTUATOR_UNITREE_UART,
        &Unitree_MecArm_2,
        -2.00117916f,2.69006801f,0.0f,0.0f,
        Unitree_Set_Target,
        Unitree_Get_Angle,
        Unitree_Get_Speed,
        Unitree_Is_Online,
    Unitree_Input_Enable);
    
    //关节3初始化
    Arm_Joint_Init(&Arm_Joint_3,
        JOINT_ACTUATOR_DJI_CAN,
        &Motor6020_MecArm_3,
        -1.65461532f,1.7253028135f,0.0f,0.0f,
        Motor6020_Set_Target
        ,Motor6020_Get_Angle
        ,Motor6020_Get_Speed
        ,Motor6020_Is_Online,
    Motor6020_Input_Enable);

    //TODO:is_enabled标志位还没实现
    MecArm_Init(&MecArm,
        &Arm_Joint_0,
        &Arm_Joint_1,
        &Arm_Joint_2,
        &Arm_Joint_3,
        Get_Tau_ff,
    4,ENABLE);
    
    MecArm_InitialPoint_Init(&MecArm,PI/2.0f,400.0f,0.0f,PI/2.0f);
    //=====================================底盘初始化====================================
    // LF
    Motor_Init(&Motor_3508_LF,C6X0,1,MOTOR_TYPE_M3508,15.76f,0,1);
    Motor_Init(&Motor_6020_LF,GM6020,-1,MOTOR_TYPE_GM6020,1.0f,1,1);
    Motor_Set_Angle_Bias(&Motor_6020_LF,-209.838867f);
    PID_Init(&PID_3508_LF_SPD, 35.0f, 0.08f, 0.0f, 4000.0f, 800.0f);
    PID_Init(&PID_6020_LF_POS, 2.0f, 0.0f, 0.0f, 60.0f, 0.0f);
    PID_Init(&PID_6020_LF_SPD, 55.0f, 0.12f, 0.0f, 4000.0f, 800.0f);
    Bridge_Bind(&BridgeData,CAN1_BRIDGE,0x201,&Motor_3508_LF);
    Bridge_Bind(&BridgeData,CAN2_BRIDGE,0x205,&Motor_6020_LF);

    // LB
    Motor_Init(&Motor_3508_LB,C6X0,1,MOTOR_TYPE_M3508,15.76f,0,1);
    Motor_Init(&Motor_6020_LB,GM6020,-1,MOTOR_TYPE_GM6020,1.0f,1,1);
    Motor_Set_Angle_Bias(&Motor_6020_LB,-299.838867f);
    PID_Init(&PID_3508_LB_SPD, 35.0f, 0.08f, 0.0f, 4000.0f, 800.0f);
    PID_Init(&PID_6020_LB_POS, 2.0f, 0.0f, 0.0f, 60.0f, 0.0f);
    PID_Init(&PID_6020_LB_SPD, 55.0f, 0.12f, 0.0f, 4000.0f, 800.0f);
    Bridge_Bind(&BridgeData,CAN1_BRIDGE,0x202,&Motor_3508_LB);
    Bridge_Bind(&BridgeData,CAN2_BRIDGE,0x206,&Motor_6020_LB);

    // RB
    Motor_Init(&Motor_3508_RB,C6X0,-1,MOTOR_TYPE_M3508,15.76f,0,1);
    Motor_Init(&Motor_6020_RB,GM6020,-1,MOTOR_TYPE_GM6020,1.0f,1,1);
    Motor_Set_Angle_Bias(&Motor_6020_RB,-331.391602f);
    PID_Init(&PID_3508_RB_SPD, 35.0f, 0.08f, 0.0f, 4000.0f, 800.0f);
    PID_Init(&PID_6020_RB_POS, 2.0f, 0.0f, 0.0f, 60.0f, 0.0f);
    PID_Init(&PID_6020_RB_SPD, 55.0f, 0.12f, 0.0f, 4000.0f, 800.0f);
    Bridge_Bind(&BridgeData,CAN1_BRIDGE,0x203,&Motor_3508_RB);
    Bridge_Bind(&BridgeData,CAN2_BRIDGE,0x207,&Motor_6020_RB);

    // RF
    Motor_Init(&Motor_3508_RF,C6X0,-1,MOTOR_TYPE_M3508,15.76f,0,1);
    Motor_Init(&Motor_6020_RF,GM6020,-1,MOTOR_TYPE_GM6020,1.0f,1,1);
    Motor_Set_Angle_Bias(&Motor_6020_RF,-303.134766f);
    PID_Init(&PID_3508_RF_SPD, 35.0f, 0.08f, 0.0f, 4000, 800);
    PID_Init(&PID_6020_RF_POS, 2.0f, 0.0f, 0.0f, 60.0f, 0.0f);
    PID_Init(&PID_6020_RF_SPD, 55.0f, 0.12f, 0.0f, 4000.0f, 800.0f);
    Bridge_Bind(&BridgeData,CAN1_BRIDGE,0x204,&Motor_3508_RF);
    Bridge_Bind(&BridgeData,CAN2_BRIDGE,0x208,&Motor_6020_RF);

    //底盘初始化&绑定电机
    Chassis_Init(&ChassisData);
    // 绑定LF
    ChassisData.MotionWheel[0]         = &Motor_3508_LF;
    ChassisData.SteerWheel[0]          = &Motor_6020_LF;
    ChassisData.MotionWheel_PID_SPD[0] = &PID_3508_LF_SPD;
    ChassisData.SteeerWheel_PID_POS[0] = &PID_6020_LF_POS;
    ChassisData.SteeerWheel_PID_SPD[0] = &PID_6020_LF_SPD;

    // 绑定LB
    ChassisData.MotionWheel[1]         = &Motor_3508_LB;
    ChassisData.SteerWheel[1]          = &Motor_6020_LB;
    ChassisData.MotionWheel_PID_SPD[1] = &PID_3508_LB_SPD;
    ChassisData.SteeerWheel_PID_POS[1] = &PID_6020_LB_POS;
    ChassisData.SteeerWheel_PID_SPD[1] = &PID_6020_LB_SPD;

    // 绑定RB
    ChassisData.MotionWheel[2]         = &Motor_3508_RB;
    ChassisData.SteerWheel[2]          = &Motor_6020_RB;
    ChassisData.MotionWheel_PID_SPD[2] = &PID_3508_RB_SPD;
    ChassisData.SteeerWheel_PID_POS[2] = &PID_6020_RB_POS;
    ChassisData.SteeerWheel_PID_SPD[2] = &PID_6020_RB_SPD;

    // 绑定RF
    ChassisData.MotionWheel[3]         = &Motor_3508_RF;
    ChassisData.SteerWheel[3]          = &Motor_6020_RF;
    ChassisData.MotionWheel_PID_SPD[3] = &PID_3508_RF_SPD;
    ChassisData.SteeerWheel_PID_POS[3] = &PID_6020_RF_POS;
    ChassisData.SteeerWheel_PID_SPD[3] = &PID_6020_RF_SPD;

    //=====================================云台初始化=====================================
    
    //YAW轴初始化
    //TODO:没有校0 
    //8010绑定ID0
    Unitree_Motor_Init(&Unitree_Motor_Yaw,Unitree_8010,1,0,6.33f,1,0.0f);
    PID_Init(&PID_Gimbal_YawAngle,2.0f, 0.0f, 0.0f, 0.5f, 0.0f);
    PID_Init(&PID_Gimbal_YawSpeed,0.5f, 0.0f, 0.0f, 0.5f, 0.0f);
    PID_Init(&PID_Chassis_Follow_Angle,2.0f, 0.0f, 0.0f, MAX_w_SPEED, 0.0f);
    Yaw_Init(&Gimbal_Yaw,
             YAW_UNITREE_UART,
             &Unitree_Motor_Yaw,
             &PID_Gimbal_YawAngle,
             &PID_Gimbal_YawSpeed,
             &PID_Chassis_Follow_Angle,
             Unitree_Set_Yaw_Target,
             Unitree_Get_Yaw_Angle,
             Get_Yaw_IMU_Angle,
             Unitree_Get_Yaw_Speed,
             Get_Yaw_IMU_Speed,
             Unitree_Is_Yaw_Online,
             Unitree_Input_Yaw_Enable,
             Yaw_Command_DeInit);
    Unitree_Bridge_Bind(&Unitree_Bridge,&Unitree_Motor_Yaw);

    //PITCH轴初始化
    Motor_Init(&Motor_Pitch,GM6020,1,MOTOR_TYPE_GM6020,1.0f,1,1);
    Motor_Set_Angle_Bias(&Motor_Pitch,0.0f);
    PID_Init(&PID_Gimbal_PitchAngle, 5.0f, 0.0f, 0.0f, 1.0f, 0.0f);
    PID_Init(&PID_Gimbal_PitchSpeed, 80.0f, 0.1f, 0.0f, 3000.0f, 1000.0f);
    Bridge_Bind(&BridgeData,CAN2_BRIDGE,0x20A,&Motor_Pitch);


    //====================================拨弹盘初始化===================================
    Motor_Init(&Motor_Stir,C6X0,1,MOTOR_TYPE_M3508,59.375f,1,1);
    PID_Init(&PID_StirSpeed, 50.0f, 0.10f, 0.0f, 8000.0f, 600.0f);
    Bridge_Bind(&BridgeData,CAN1_BRIDGE,0x205,&Motor_Stir);

    //===================================板间通信初始化===================================
    // 初始化以及绑定A2C板的通信（发送）
    Protocol_Init(&Node_BoardA2C,&ProtocolData);
    Bridge_Bind(&BridgeData,CAN1_BRIDGE,0x501,&Node_BoardA2C);
    // 初始化以及绑定C2A板的通信（接收）
    Protocol_Init(&Node_BoardC2A,&ProtocolData);
    Bridge_Bind(&BridgeData,CAN1_BRIDGE,0x502,&Node_BoardC2A);

    // 延时等待电机上电启动稳定
    delay_ms(1500);

    //创建底盘任务
    xTaskCreate(
        Task_Chassis,
        "Task_Chassis",
        256,
        NULL,
        6,
        &ChassisTask_Handler
    );

    //创建云台任务
    xTaskCreate(
        Task_Gimbal,
        "Task_Gimbal",
        256,
        NULL,
        6,
        &GimbalTask_Handler
    );

    //创建机械臂任务
    xTaskCreate(
        Task_MecArm,
        "Task_MecArm",
        256,
        NULL,
        5,
        &MecArmTask_Handler
    );

    //创建板间通信任务
    xTaskCreate(
        Task_BoardCom,
        "Task_BoardCom",
        256,
        NULL,
        5,
        &BoardComTask_Handler
    );
    
    //创建电机桥发送任务
    xTaskCreate(
        Task_BridgeMotorSend,
        "Task_BridgeMotorSend",
        256,
        NULL,
        5,
        &BridgeMotorSendTask_Handler
    );

    //创建遥控器控制模式任务
    xTaskCreate(
        Task_Control,
        "Task_Control",
        256,
        NULL,
        6,
        &ControlTask_Handler
    );

    //创建拨弹盘任务
    xTaskCreate(
        Task_Fire_Stir,
        "Task_Fire_Stir",
        256,
        NULL,
        6,
        &FireStirTask_Handler
    );

    vTaskStartScheduler();
    
    while (1){

    }
}
