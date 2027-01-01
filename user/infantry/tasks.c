/* @brief 任务*/
#include "tasks.h"
#include "config.h"
#include "macro.h"
#include "handle.h"
#include "math.h"

void Task_Chassis(void *Parameters){
    TickType_t       xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency    = pdMS_TO_TICKS(1);
    float Vx, Vy;
    while (1){
        //计算轮速（这里已经考虑了劣弧优化）
        Chassis_Calculate_Rotor_Speed(&ChassisData);
        
        //计算电流给到电机结构体内
        for (uint8_t i = 0; i < 4; i++){
            // 6020电机
            float target_angle               = ChassisData.steerAngle[i];
            float feedback_angle             = ChassisData.SteerWheel[i]->angle;
            float target_spd                 = PID_Calculate(ChassisData.SteeerWheel_PID_POS[i], target_angle, feedback_angle);
            float feedback_spd               = ChassisData.SteerWheel[i]->speed;
            ChassisData.SteerWheel[i]->input = (int16_t)(PID_Calculate(ChassisData.SteeerWheel_PID_SPD[i], target_spd, feedback_spd)* ChassisData.SteerWheel[i]->direction);
            

            // 3508电机
            target_spd                        = ChassisData.rotorSpeed[i];
            feedback_spd                      = ChassisData.MotionWheel[i]->speed;
            ChassisData.MotionWheel[i]->input = (int16_t)(PID_Calculate(ChassisData.MotionWheel_PID_SPD[i], target_spd, feedback_spd)* ChassisData.MotionWheel[i]->direction);
        }
        vf_debug.data[0] = ChassisData.steerAngle[0];
        vf_debug.data[1] = ChassisData.SteerWheel[0]->angle;
        
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
    
}

void Task_Gimbal(void *Parameters){
    TickType_t       xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency    = pdMS_TO_TICKS(1);
    while(1){
        /**
         * 首先肯定要分链接C板前后，前没有陀螺仪，后有陀螺仪
         * 没有陀螺仪我也想要转向，那么这个转向yaw是不需要动的，直接锁死yaw给底盘角速度，vx，vy
         * 有陀螺仪我拿陀螺仪数据，yaw转向底盘跟随，然后转换后发送给底盘的vx，vy，w
         */
        float Vx = 0.0f, Vy = 0.0f, w = 0.0f, pitch_motion = 0.0f;
        if(ControlMode == ROBOT_MODE_DRIVE){
            if(fabsf(remoteData.lx)>=50){
                Vy=(remoteData.lx)/660.0f*MAX_Y_SPEED;
            }
            if(fabsf(remoteData.ly)>=50){
                Vx=(remoteData.ly)/660.0f*MAX_X_SPEED;
            }
            if(fabsf(remoteData.rx)>=50){
                w=(remoteData.rx)/660.0f*MAX_w_SPEED;
            }
            if(fabsf(remoteData.ry)>=50){
                //决定pitch向上还是向下
                pitch_motion=remoteData.ry;
            }
        }else{
            Vx=0.0f;
            Vy=0.0f;
            w=0.0f;
            pitch_motion=0.0f;
        }
        //======================================YAW=======================================
        if(!BoardC_IsConnected){
            //C板未链接，没有陀螺仪
            
            //重置yaw_command，防止垃圾值
            Gimbal_Yaw.Yaw_Command_DeInit(&Gimbal_Yaw);
            Gimbal_Yaw.yaw_command.kp=0.01f;
            Gimbal_Yaw.yaw_command.kd=0.01f;
            Gimbal_Yaw.yaw_command.tau_ff=0.0f;
            Gimbal_Yaw.yaw_command.pos_des=0.0f;
            Gimbal_Yaw.yaw_command.vel_des=0.0f;
            //锁死yaw轴
            Gimbal_Yaw.Set_Target(&Gimbal_Yaw,&Gimbal_Yaw.yaw_command);
            ChassisData.vx=Vx;
            ChassisData.vy=Vy;
            ChassisData.vw=w;
        }else{
            if(!SwingMode){
                if (w > 0) {
                    Gimbal_Yaw.target_angle += 0.00087222222f;
                } else if (w < 0) {
                    Gimbal_Yaw.target_angle -= 0.00087222222f;
                }
                Gimbal_Yaw.Yaw_Command_DeInit(&Gimbal_Yaw);
                float target_angle            = Gimbal_Yaw.target_angle;
                float feedback_angle          = Gimbal_Yaw.Get_IMU_Angle(&Gimbal_Yaw);
                float target_speed            = PID_Calculate(Gimbal_Yaw.pos_pid, target_angle, feedback_angle);
                float feedback_speed          = Gimbal_Yaw.Get_IMU_Speed(&Gimbal_Yaw);
                Gimbal_Yaw.yaw_command.tau_ff = PID_Calculate(Gimbal_Yaw.speed_pid, target_speed, feedback_speed);
                Gimbal_Yaw.Set_Target(&Gimbal_Yaw, &Gimbal_Yaw.yaw_command);

                // 底盘运动转换和跟随
                //  底盘相对云台角度
                float phase_angle;
                float converse_Vx, converse_Vy, following_w;
                // 因为规定了电机逆时针为正，所以从云台转换底盘是要乘（-1）
                phase_angle = Gimbal_Yaw.Get_Angle(&Gimbal_Yaw) * (-1.0f);
                converse_Vx = Vx * cosf(phase_angle) + Vy * sinf(phase_angle);
                converse_Vy = -Vx * sinf(phase_angle) + Vy * cosf(phase_angle);
                following_w = PID_Calculate(Gimbal_Yaw.chassis_follow_pid,0.0f,phase_angle);

                ChassisData.vx=converse_Vx;
                ChassisData.vy=converse_Vy;
                ChassisData.vw=following_w;
            }
        }

        //=====================================PITCH轴======================================
        if(!BoardC_IsConnected){
            //没链接板子，锁死pitch等待抓夹
            float target_angle = 0.0f;
            float feedback_angle = Motor_Pitch.angle;
            float target_speed = PID_Calculate(&PID_Gimbal_PitchAngle,target_angle,feedback_angle);
            float feedback_speed = Motor_Pitch.speed;
            Motor_Pitch.input = PID_Calculate(&PID_Gimbal_PitchSpeed,target_speed,feedback_speed);
        }else{
            if(pitch_motion>0){
                Motor_Pitch_TargetAngle+=0.00087222222f;
            }else if(pitch_motion<0){
                Motor_Pitch_TargetAngle-=0.00087222222f;
            }
            float target_angle = Motor_Pitch_TargetAngle;
            float feedback_angle = ProtocolData.boardC2A.gimbal_angle.pitch;
            float target_speed = PID_Calculate(&PID_Gimbal_PitchAngle,target_angle,feedback_angle);
            float feedback_speed = ProtocolData.boardC2A.gimbal_angle.pitch_spd;
            Motor_Pitch.input = PID_Calculate(&PID_Gimbal_PitchSpeed,target_speed,feedback_speed);
        }

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void Task_MecArm(void *Parameters) {
    TickType_t       xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency    = pdMS_TO_TICKS(1);

    // 状态机状态
    MecArm_State_e state = COMMUNICATION_BUILD;
    
    // COMMUNICATION_BUILD获得的初始角
    float          communication_build_InitialAngle[4];
    // COMMUNICATION_BUILD关节通信成功标志位      
    uint8_t        Is_Joint0_online, Is_Joint1_online, Is_Joint2_online, Is_Joint3_online;

    // SOLW_MOVE终点目标角(根据初始化位姿解算所得)
    float          slow_move_TargetAngle[4];
    // SOLW_MOVE时步长
    uint32_t       slow_move_step[4]={0};
    // SOLW_MOVE时每步算出来要去的角度
    float          slow_move_angle[4];
    
    float          polartheta, r, z, pitch;

    typedef enum{
        GRIPPER_RELEASE = 0,  // 松开
        GRIPPER_CLAMP,        // 夹紧
    }Gripper_Mode_e;

    Gripper_Mode_e gripper_mode = 0;

    /**
     * TODO:状态机，通信-缓启动到initial角-遥控器控制
     * 0.状态机enum
     * 1.确保通信成功，然后拿所有关节初始角度，这个时候要注意，电机千万不能给目标角，inputenable标志位控制这个
     * 2.初始角度-initial角度解算出来的目标位置角（calculate方法要重构，使用一个句柄拿返回值，因为解算出来的角我是不一定直接去的），
     *      使用目标时间（步长）控制（这个功能要写新函数），所有都返回true就下一个阶段，
     *      （control方法也要重写状态机，去哪一个角可以依赖mecArm总结构体，
     *          但是如果直接包装成一个函数就把joint_command的灵活性牺牲了，
     *          把每个参数包装成一个函数，其实很多参数不是经常改的，加一个Init函数把确定不动的值初始化好,然后再给别的东西加函数)
     * 3.遥控器控制阶段，解算不出来就把控制目标换到上一次成功的值，还是要写个last状态,成功更新一切，失败就切到上一个状态
     */
    while (1) {
        switch (state) {
        case COMMUNICATION_BUILD:
                // 获取Joint是否Online
                Is_Joint0_online = Arm_Joint_0.Is_Online(&Arm_Joint_0);
                Is_Joint1_online = Arm_Joint_1.Is_Online(&Arm_Joint_1);
                Is_Joint2_online = Arm_Joint_2.Is_Online(&Arm_Joint_2);
                Is_Joint3_online = Arm_Joint_3.Is_Online(&Arm_Joint_3);
                if (Is_Joint0_online && Is_Joint1_online && Is_Joint2_online && Is_Joint3_online) {
                    for (uint8_t i = 0; i < MecArm.joint_count; i++) {
                        // 获取启动初始角度
                        communication_build_InitialAngle[i] = MecArm.joints[i]->Get_Angle(MecArm.joints[i]);
                        // 开启输出标志位
                        MecArm.joints[i]->Input_Enable(MecArm.joints[i], 1);
                    }
                    // 全部关节通信正常进入缓启动状态
                    state = SOLW_MOVE;
                }
                break;
        case SOLW_MOVE:
            // 获取初始启动目标
            polartheta = MecArm.target_point.polartheta;
            r          = MecArm.target_point.r;
            z          = MecArm.target_point.z;
            pitch      = MecArm.target_point.pitch;
            // 检测解算是否成功
            if (MecArm_Calculate(&MecArm, polartheta, r, z, pitch, slow_move_TargetAngle,NULL,1000) == 0) {
                break;
            }
            for (uint8_t i = 0; i < MecArm.joint_count; i++) {
                // 获取每次缓慢移动的目标角度
                slow_move_angle[i] = incrementTargetAngleByStep(
                    communication_build_InitialAngle[i], slow_move_TargetAngle[i], 
                    &(slow_move_step[i]), (uint32_t) (3.9f / 0.001f));

                // 只要不返回已到达就更新目标角度
                    if (slow_move_angle[i] != -1.0f) {
                    MecArm.joint_target_angle[i]=slow_move_angle[i];
                }

                // 生成针对SLOW_MOVE阶段的JointCommand
                JointCommand_SlowMove_Generate(&MecArm,i);
                // SetTarget
                MecArm.joints[i]->Set_Target(MecArm.joints[i],&(MecArm.joints[i]->joint_command));
            }
            // 全部到达就去下一个阶段
            if (slow_move_angle[0] == -1.0f && 
                slow_move_angle[1] == -1.0f && 
                slow_move_angle[2] == -1.0f && 
                slow_move_angle[3] == -1.0f) {
                    state = REMOTE_CONTROL;
            }
            break;
        case REMOTE_CONTROL:
            if(ControlMode == ROBOT_MODE_MECARM){
                if (remoteData.rx > 50) {
                    MecArm.target_point.polartheta -= 0.00087222222f;
                } else if (remoteData.rx < -50) {
                    MecArm.target_point.polartheta += 0.00087222222f;
                }
                if (remoteData.ry > 50) {
                    MecArm.target_point.pitch -= 0.000087222222f;
                } else if (remoteData.ry < -50) {
                    MecArm.target_point.pitch += 0.000087222222f;
                }
                if (remoteData.lx > 50) {
                    MecArm.target_point.r += 0.15f;
                } else if (remoteData.lx < -50) {
                    MecArm.target_point.r -= 0.15f;
                }

                if (remoteData.ly > 50) {
                    MecArm.target_point.z += 0.15f;
                } else if (remoteData.ly < -50) {
                    MecArm.target_point.z -= 0.15f;
                }
                
                if(remoteData.switchRight==1){
                    gripper_mode = GRIPPER_RELEASE;
                }else if(remoteData.switchRight==2){
                    gripper_mode = GRIPPER_CLAMP;
                }
            }
            polartheta = MecArm.target_point.polartheta;
            r          = MecArm.target_point.r;
            z          = MecArm.target_point.z;
            pitch      = MecArm.target_point.pitch;
            if(MecArm_Calculate(&MecArm, polartheta, r, z, pitch, 
                MecArm.joint_target_angle, MecArm.joint_target_speed, 1000) == 0){
                // 解算失败
                MecArm.target_point.polartheta=MecArm.target_point_last_success.polartheta;
                MecArm.target_point.r=MecArm.target_point_last_success.r;
                MecArm.target_point.z=MecArm.target_point_last_success.z;
                MecArm.target_point.pitch=MecArm.target_point_last_success.pitch;
            }else{
                // 解算成功
                MecArm.target_point_last_success.polartheta=polartheta;
                MecArm.target_point_last_success.r=r;
                MecArm.target_point_last_success.z=z;
                MecArm.target_point_last_success.pitch=pitch;
            }
            
            for (uint8_t i = 0; i < MecArm.joint_count; i++){
                JointCommand_RemoteControl_Generate(&MecArm,i);
                MecArm.joints[i]->Set_Target(MecArm.joints[i],&(MecArm.joints[i]->joint_command));
            }
            
            switch (gripper_mode)
            {
            case GRIPPER_RELEASE:{
                PWM_Set_Compare(&PWM_ArmEndServo,75);
                break;
            }
            case GRIPPER_CLAMP:{
                PWM_Set_Compare(&PWM_ArmEndServo,32);
                break;
            }
            default:
                break;
            }

            break;
        case DEBUG:
            break;
        default:
            break;
        }

        //=====================================Vofa debug发送=============================================
        // vf_debug.data[0] = MecArm.joint_target_angle[1];
        // vf_debug.data[1] = MecArm.joints[1]->Get_Angle(MecArm.joints[1]);
        // vf_debug.data[2] = MecArm.joint_target_angle[2];
        // vf_debug.data[3] = MecArm.joints[2]->Get_Angle(MecArm.joints[2]);
        

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void Task_BoardCom(void *Parameters){
    TickType_t       xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency    = pdMS_TO_TICKS(1000);

    while (1) {
        BoardC_IsConnected = ProtocolData.boardC2A.status_code;
        if(BoardC_IsConnected){
            ProtocolData.boardA2C.status_code=1;
            ProtocolData.boardA2C.motor_U_rpm=500;
            ProtocolData.boardA2C.motor_L_rpm=200;
            ProtocolData.boardA2C.motor_R_rpm=200;
            Bridge_Send_Protocol_Once(&Node_BoardA2C,0x0503);
        }

        // vf_debug.data[0]=ProtocolData.boardC2A.gimbal_angle.pitch;
        // vf_debug.data[1]=ProtocolData.boardC2A.gimbal_angle.yaw;
        // vf_debug.data[2]=ProtocolData.boardC2A.gimbal_angle.roll;

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
    
}

void Task_BridgeMotorSend(void *Parameters){
    TickType_t       xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency    = pdMS_TO_TICKS(2);

    while (1) {
        //=======================================电机发送==================================================
        Unitree_Bridge_Send(&Unitree_Bridge, SafetyMode);
        Bridge_Send_Motor(&BridgeData, SafetyMode);

        //=====================================vofa调试发送================================================
        Vofa_Debug_Send(3);

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
    
}

void Task_Control(void *Parameters){
    TickType_t       xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency    = pdMS_TO_TICKS(2);
    while(1){
        switch (remoteData.switchLeft){
            case 1:{
                SafetyMode  =  0;
                ControlMode = ROBOT_MODE_MECARM;
                break;
            }
            case 3:{
                SafetyMode  =  0;
                ControlMode = ROBOT_MODE_DRIVE;
                break;
            }
            case 2:{
                SafetyMode  =  1;
                ControlMode = ROBOT_MODE_SAFE;
                break;
            }
            default:
                break;
        }
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void Task_Fire_Stir(void *Parameters){
    TickType_t       xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency    = pdMS_TO_TICKS(1);
    float fire_stir_rpm = 120.0f;
    while (1){
        //先不使用角度环，直接转就完了
        if(ControlMode==ROBOT_MODE_DRIVE){
            if(remoteData.switchRight==1){
                Motor_Stir.input=PID_Calculate(&PID_StirSpeed,fire_stir_rpm,Motor_Stir.speed);
            }else{
                Motor_Stir.input=0;
            }
        }
        //不开波蛋轮就不给pid，小小防止卡弹
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}