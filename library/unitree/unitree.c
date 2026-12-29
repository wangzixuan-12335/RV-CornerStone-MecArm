#include "unitree.h"
#include "handle.h"

/**
 * 增加6014驱动支持(已完成，未测试)
 * 现在电机必须按照id递增，准备解决这个问题(新增的Untree_Bridge_Send解决了这个问题，老循环发送保留)
 */

static uint16_t min(uint16_t a,uint16_t b){
    if(a>b){
        return b;
    }else{
        return a;
    }
}

static uint16_t max(uint16_t a,uint16_t b){
    if(a<b){
        return b;
    }else{
        return a;
    }
}

static const uint16_t crc16_ccitt_table[256] = {
    0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf, 0x8c48, 0x9dc1, 0xaf5a, 0xbed3, 0xca6c, 0xdbe5, 0xe97e, 0xf8f7, 0x1081, 0x0108, 0x3393,
    0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e, 0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876, 0x2102, 0x308b, 0x0210, 0x1399, 0x6726, 0x76af,
    0x4434, 0x55bd, 0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5, 0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c, 0xbdcb,
    0xac42, 0x9ed9, 0x8f50, 0xfbef, 0xea66, 0xd8fd, 0xc974, 0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb, 0xce4c, 0xdfc5, 0xed5e, 0xfcd7,
    0x8868, 0x99e1, 0xab7a, 0xbaf3, 0x5285, 0x430c, 0x7197, 0x601e, 0x14a1, 0x0528, 0x37b3, 0x263a, 0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb,
    0xaa72, 0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9, 0xef4e, 0xfec7, 0xcc5c, 0xddd5, 0xa96a, 0xb8e3, 0x8a78, 0x9bf1, 0x7387, 0x620e,
    0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738, 0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70, 0x8408, 0x9581, 0xa71a, 0xb693, 0xc22c,
    0xd3a5, 0xe13e, 0xf0b7, 0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff, 0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036,
    0x18c1, 0x0948, 0x3bd3, 0x2a5a, 0x5ee5, 0x4f6c, 0x7df7, 0x6c7e, 0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5, 0x2942, 0x38cb, 0x0a50,
    0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd, 0xb58b, 0xa402, 0x9699, 0x8710, 0xf3af, 0xe226, 0xd0bd, 0xc134, 0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e,
    0x5cf5, 0x4d7c, 0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3, 0x4a44, 0x5bcd, 0x6956, 0x78df, 0x0c60, 0x1de9, 0x2f72, 0x3efb, 0xd68d,
    0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232, 0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a, 0xe70e, 0xf687, 0xc41c, 0xd595,
    0xa12a, 0xb0a3, 0x8238, 0x93b1, 0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9, 0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9,
    0x8330, 0x7bc7, 0x6a4e, 0x58d5, 0x495c, 0x3de3, 0x2c6a, 0x1ef1, 0x0f78};

/*
** Descriptions: CRC16 checksum function
** Input: Data to check,channel length, initialized checksum
** Output: CRC checksum
*/
unsigned short Get_CRC16_CCITT(unsigned char *pchMessage, unsigned int dwLength) {
    unsigned short wCRC = 0x0000;
    unsigned char  chData;
    if (pchMessage == 0) {
        return 0xFFFF;
    }
    while (dwLength--) {
        chData = *pchMessage++;
        (wCRC) = ((unsigned short) (wCRC) >> 8) ^ crc16_ccitt_table[((unsigned short) (wCRC) ^ (unsigned short) (chData)) & 0x00ff];
    }
    return wCRC;
}


static const uint32_t crc32_table[256] = {
    0x00000000, 0x04C11DB7, 0x09823B6E, 0x0D4326D9, 0x130476DC, 0x17C56B6B, 0x1A864DB2, 0x1E475005,
    0x2608EDB8, 0x22C9F00F, 0x2F8AD6D6, 0x2B4BCB61, 0x350C9B64, 0x31CD86D3, 0x3C8EA00A, 0x384FBDBD,
    0x4C11DB70, 0x48D0C6C7, 0x4593E01E, 0x4152FDA9, 0x5F15ADAC, 0x5BD4B01B, 0x569796C2, 0x52568B75,
    0x6A1936C8, 0x6ED82B7F, 0x639B0DA6, 0x675A1011, 0x791D4014, 0x7DDC5DA3, 0x709F7B7A, 0x745E66CD,
    0x9823B6E0, 0x9CE2AB57, 0x91A18D8E, 0x95609039, 0x8B27C03C, 0x8FE6DD8B, 0x82A5FB52, 0x8664E6E5,
    0xBE2B5B58, 0xBAEA46EF, 0xB7A96036, 0xB3687D81, 0xAD2F2D84, 0xA9EE3033, 0xA4AD16EA, 0xA06C0B5D,
    0xD4326D90, 0xD0F37027, 0xDDB056FE, 0xD9714B49, 0xC7361B4C, 0xC3F706FB, 0xCEB42022, 0xCA753D95,
    0xF23A8028, 0xF6FB9D9F, 0xFBB8BB46, 0xFF79A6F1, 0xE13EF6F4, 0xE5FFEB43, 0xE8BCCD9A, 0xEC7DD02D,
    0x34867077, 0x30476DC0, 0x3D044B19, 0x39C556AE, 0x278206AB, 0x23431B1C, 0x2E003DC5, 0x2AC12072,
    0x128E9DCF, 0x164F8078, 0x1B0CA6A1, 0x1FCDBB16, 0x018AEB13, 0x054BF6A4, 0x0808D07D, 0x0CC9CDCA,
    0x7897AB07, 0x7C56B6B0, 0x71159069, 0x75D48DDE, 0x6B93DDDB, 0x6F52C06C, 0x6211E6B5, 0x66D0FB02,
    0x5E9F46BF, 0x5A5E5B08, 0x571D7DD1, 0x53DC6066, 0x4D9B3063, 0x495A2DD4, 0x44190B0D, 0x40D816BA,
    0xACA5C697, 0xA864DB20, 0xA527FDF9, 0xA1E6E04E, 0xBFA1B04B, 0xBB60ADFC, 0xB6238B25, 0xB2E29692,
    0x8AAD2B2F, 0x8E6C3698, 0x832F1041, 0x87EE0DF6, 0x99A95DF3, 0x9D684044, 0x902B669D, 0x94EA7B2A,
    0xE0B41DE7, 0xE4750050, 0xE9362689, 0xEDF73B3E, 0xF3B06B3B, 0xF771768C, 0xFA325055, 0xFEF34DE2,
    0xC6BCF05F, 0xC27DEDE8, 0xCF3ECB31, 0xCBFFD686, 0xD5B88683, 0xD1799B34, 0xDC3ABDED, 0xD8FBA05A,
    0x690CE0EE, 0x6DCDFD59, 0x608EDB80, 0x644FC637, 0x7A089632, 0x7EC98B85, 0x738AAD5C, 0x774BB0EB,
    0x4F040D56, 0x4BC510E1, 0x46863638, 0x42472B8F, 0x5C007B8A, 0x58C1663D, 0x558240E4, 0x51435D53,
    0x251D3B9E, 0x21DC2629, 0x2C9F00F0, 0x285E1D47, 0x36194D42, 0x32D850F5, 0x3F9B762C, 0x3B5A6B9B,
    0x0315D626, 0x07D4CB91, 0x0A97ED48, 0x0E56F0FF, 0x1011A0FA, 0x14D0BD4D, 0x19939B94, 0x1D528623,
    0xF12F560E, 0xF5EE4BB9, 0xF8AD6D60, 0xFC6C70D7, 0xE22B20D2, 0xE6EA3D65, 0xEBA91BBC, 0xEF68060B,
    0xD727BBB6, 0xD3E6A601, 0xDEA580D8, 0xDA649D6F, 0xC423CD6A, 0xC0E2D0DD, 0xCDA1F604, 0xC960EBB3,
    0xBD3E8D7E, 0xB9FF90C9, 0xB4BCB610, 0xB07DABA7, 0xAE3AFBA2, 0xAAFBE615, 0xA7B8C0CC, 0xA379DD7B,
    0x9B3660C6, 0x9FF77D71, 0x92B45BA8, 0x9675461F, 0x8832161A, 0x8CF30BAD, 0x81B02D74, 0x857130C3,
    0x5D8A9099, 0x594B8D2E, 0x5408ABF7, 0x50C9B640, 0x4E8EE645, 0x4A4FFBF2, 0x470CDD2B, 0x43CDC09C,
    0x7B827D21, 0x7F436096, 0x7200464F, 0x76C15BF8, 0x68860BFD, 0x6C47164A, 0x61043093, 0x65C52D24,
    0x119B4BE9, 0x155A565E, 0x18197087, 0x1CD86D30, 0x029F3D35, 0x065E2082, 0x0B1D065B, 0x0FDC1BEC,
    0x3793A651, 0x3352BBE6, 0x3E119D3F, 0x3AD08088, 0x2497D08D, 0x2056CD3A, 0x2D15EBE3, 0x29D4F654,
    0xC5A92679, 0xC1683BCE, 0xCC2B1D17, 0xC8EA00A0, 0xD6AD50A5, 0xD26C4D12, 0xDF2F6BCB, 0xDBEE767C,
    0xE3A1CBC1, 0xE760D676, 0xEA23F0AF, 0xEEE2ED18, 0xF0A5BD1D, 0xF464A0AA, 0xF9278673, 0xFDE69BC4,
    0x89B8FD09, 0x8D79E0BE, 0x803AC667, 0x84FBDBD0, 0x9ABC8BD5, 0x9E7D9662, 0x933EB0BB, 0x97FFAD0C,
    0xAFB010B1, 0xAB710D06, 0xA6322BDF, 0xA2F33668, 0xBCB4666D, 0xB8757BDA, 0xB5365D03, 0xB1F740B4
};

static uint32_t Get_CRC32_MPEG2(const uint8_t* data, size_t len)
{
    uint32_t crc = 0xFFFFFFFF;
    size_t word_count = len / 4;

    for (size_t i = 0; i < word_count; ++i)
    { 
        uint8_t b0 = data[i * 4 + 3];
        uint8_t b1 = data[i * 4 + 2];
        uint8_t b2 = data[i * 4 + 1];
        uint8_t b3 = data[i * 4];

        crc = crc32_table[(crc >> 24) ^ b0] ^ (crc << 8);
        crc = crc32_table[(crc >> 24) ^ b1] ^ (crc << 8);
        crc = crc32_table[(crc >> 24) ^ b2] ^ (crc << 8);
        crc = crc32_table[(crc >> 24) ^ b3] ^ (crc << 8);
    }

    return crc;
}

/**
 * @brief 将浮点物理力矩 (N·m) 转换为电机协议所需的 int16_t 整数
 * @param motor 宇树电机结构体
 * @param tau_ff 前馈力矩 (单位: N·m, 范围 -127.99 ~ +127.99)
 * @return int16_t 写入串口发送帧的数据
 */
int16_t Torque_To_Raw(Unitree_Motor_Type *motor,float tau_ff)
{
    Unitree_Motor_e type = motor->type;
    int16_t ret;

    switch (type)
    {
    case Unitree_8010:
        // 1. 安全限幅：防止超出 2 字节 signed short 范围引起数据溢出/翻转
        if (tau_ff > 127.99f)  tau_ff = 127.99f;
        if (tau_ff < -127.99f) tau_ff = -127.99f;

        // 2. 乘 256 并强制类型转换为 signed short (int16_t)
        ret = (int16_t)(tau_ff * 256.0f * motor->direction / motor->reduction_rate);
        break;
    case Unitree_6014:
        // 1. 安全限幅：防止超出 2 字节 signed short 范围引起数据溢出/翻转
        if (tau_ff > 157.8f)  tau_ff = 157.8f;
        if (tau_ff < -157.8f) tau_ff = -157.8f;

        // 2. 乘 2560 并强制类型转换为 signed short (int16_t)
        ret = (int16_t)(tau_ff * 2560.0f * motor->direction / motor->reduction_rate);
        break;
    default:
        ret = 0;
        break;
    }

    return ret;
}

/**
 * @brief 期望电机速度转换设置值
 * @param motor 宇树电机结构体
 * @param w_des 期望电机速度(rad/s)
 * @return int16_t 写入串口发送帧的数据
 */
int16_t Speed_To_Raw(Unitree_Motor_Type *motor,float w_des){
    int16_t ret;
    Unitree_Motor_e type = motor->type;
    switch (type)
    {
    case Unitree_8010:
        if(w_des>126.9f)    w_des=126.9f;
        if(w_des<-126.9f)   w_des=-126.9f;
        ret = (int16_t)(w_des * 256.0f / 6.28318f * motor->direction * motor->reduction_rate);
        break;
    case Unitree_6014:
        if(w_des>255.0f)    w_des=255.0f;
        if(w_des<-255.0f)   w_des=-255.0f;
        ret = (int16_t)(w_des * 64.0f / 6.28318f * motor->direction * motor->reduction_rate);
        break;
    default:
        ret = 0;
        break;
    }
    return ret;
}

/**
 * @brief 关节刚度系数 Kp转换Raw值
 * @param motor 宇树电机结构体
 * @param Kp 期待的Kp
 * @return uint16_t 写入串口发送帧的数据
 */
int16_t Kp_To_Raw(Unitree_Motor_Type *motor,float Kp){
    Unitree_Motor_e type = motor->type;
    int16_t ret;
    
    switch (type)
    {
    case Unitree_8010:
        if(Kp<0.0f)    Kp=0.0f;
        if(Kp>25.599f)  Kp=25.599f;
        ret = (int16_t)(Kp*1280.0f);
        break;
    case Unitree_6014:
        if(Kp<0.0f)    Kp=0.0f;
        if(Kp>2.5599f)  Kp=2.5599f;
        ret = (int16_t)(Kp*12800.0f);
        break;
    default:
        ret = 0;
        break;
    }

    return ret;
}

/**
 * @brief 关节阻尼系数 Kd转换Raw值
 * @param motor 宇树电机结构体
 * @param Kd 期待的Kd
 * @return uint16_t 写入串口发送帧的数据
 */
int16_t Kd_To_Raw(Unitree_Motor_Type *motor,float Kd){
    Unitree_Motor_e type = motor->type;
    int16_t ret;

    switch (type)
    {
    case Unitree_8010:
        if(Kd<0.0f)    Kd=0.0f;
        if(Kd>25.599f)  Kd=25.599f;
        ret = (uint16_t)(Kd*1280.0f);
        break;
    case Unitree_6014:
        if(Kd<0.0f)    Kd=0.0f;
        if(Kd>0.639f)   Kd=0.639f;
        ret = (uint16_t)(Kd*51200.0f);
        break;
    default:
        ret = 0;
        break;
    }

    return ret;
}

/**
 * @brief 期望电机位置转换设置值
 * @param motor 宇树电机结构体
 * @param pos_des 期望电机位置(rad)
 * @return int32_t 写入串口发送帧的数据
 */
int32_t Pos_To_Raw(Unitree_Motor_Type *motor,float pos_des){
    int32_t ret;
    Unitree_Motor_e type = motor->type;
    // (目标关节角 + 关节端零偏) * 方向 * 减速比 = 电机端目标绝对弧度
    float motor_rad = (pos_des + motor->pos_offset) * motor->direction * motor->reduction_rate;
    switch (type)
    {
    case Unitree_8010:
        ret = (int32_t)(motor_rad / 6.28318f * 32768.0f);
        break;
    case Unitree_6014:
        ret = (int32_t)(motor_rad / 6.28318f * 32768.0f);
        break;
    default:
        ret = 0;
        break;
    }
    return ret;
}

/**
 * @brief 实际关节输出位置 (多圈累加)  RAW转连续角(rad)
 * @param motor 电机结构体指针
 * @param raw_pos 原始数据
 * @return float 连续角(rad)
 */
float Raw_To_Angle(Unitree_Motor_Type *motor,int32_t raw_pos){
    float real_pos;
    float ret;
    Unitree_Motor_e type = motor->type;
    switch (type)
    {
    case Unitree_8010:
        // 1. 原始值按满量程 32768 归一化, 乘 2π (6.28318) 得到电机轴原始角度 real_pos (rad)
        real_pos=(float)(raw_pos / 32768.0f * 6.28318f);
        // 电机端弧度 / (方向 * 减速比) - 关节端零偏 = 关节实际绝对弧度
        ret = (real_pos / (motor->direction * motor->reduction_rate)) - motor->pos_offset;
        break;
    case Unitree_6014:
        real_pos=(float)(raw_pos / 32768.0f * 6.28318f);
        ret = (real_pos / (motor->direction * motor->reduction_rate)) - motor->pos_offset;
        break;
    default:
        ret=0.0f;
        break;
    }
    return ret;
}

/**
 * @brief 实际关节输出速度  转速(rad/s)
 * @param motor 电机结构体指针
 * @param raw_speed 原始数据
 * @return float 转速(rad/s)
 */
float Raw_To_Speed(Unitree_Motor_Type *motor,int16_t raw_speed){
    float ret;
    float real_speed;
    Unitree_Motor_e type=motor->type;

    switch (type)
    {
    case Unitree_8010:
        real_speed = (float)(raw_speed / 256.0f * 6.28318f / motor->reduction_rate);
        ret = (float)(real_speed*motor->direction);
        break;
    case Unitree_6014:
        real_speed = (float)(raw_speed / 64.0f * 6.28318f / motor->reduction_rate);
        ret = (float)(real_speed*motor->direction);
        break;
    default:
        ret = 0.0f;
        break;
    }
    return ret;

}

/**
 * @brief 实际关节输出转矩  转矩(N·m)
 * @param motor 电机结构体指针
 * @param raw_torque 原始数据
 * @return 转矩(N·m)
 */
float Raw_To_Torque(Unitree_Motor_Type *motor,int16_t raw_torque){
    float real_torque;
    float ret;
    Unitree_Motor_e type = motor->type;

    switch (type)
    {
    case Unitree_8010:
        real_torque=(float)(raw_torque / 256.0f * motor->reduction_rate);
        ret = (real_torque*motor->direction);
        break;
    case Unitree_6014:
        real_torque=(float)(raw_torque / 2560.0f * motor->reduction_rate);
        ret = (real_torque*motor->direction);
        break;
    default:
        ret = 0.0f;
        break;
    }
    return ret;
}

/**
 * @brief  初始化单个宇树电机
 * @param  motor: 电机结构体指针
 * @param  type: 电机型号枚举
 * @param  inputEnabled 是否启用输出
 * @param  id: 电机硬件ID (0~14)
 * @param  reduction_rate: 外部减速比 (若电机输出轴直接接连杆则填 1.0f)
 * @param  dir: 旋转方向 (1 为正转, -1 为反转)
 * @param  zero_offset: 机械臂零位校准偏置 (rad)
 */
void Unitree_Motor_Init(Unitree_Motor_Type *motor,
                        Unitree_Motor_e type,
                        int8_t inputEnabled,
                        uint8_t id, 
                        float reduction_rate, 
                        int8_t dir, 
                        float zero_offset){
    
    //1.先进行默认配置
    motor->id=id;
    motor->type=type;
    motor->reduction_rate=reduction_rate;
    motor->direction=dir;
    motor->pos_offset=zero_offset;
    motor->inputEnabled=inputEnabled;
    motor->status=0;
    
    // 2. 初始安全控制量（上电默认进入阻尼模式，防止突然暴冲甩臂）
    motor->cmd.mode          = 0;              // 0: 阻尼模式 / 停止
    motor->cmd.target_angle  = 0.0f;           // 期望角度
    motor->cmd.target_speed  = 0.0f;           // 期望速度
    motor->cmd.target_torque = 0.0f;           // 前馈力矩
    motor->cmd.kp            = 0.0f;           // 上电初始刚度设为 0
    motor->cmd.kd            = 1.0f;           // 给少量阻尼 Kd，起到缓冲制动保护作用

    // 3. 反馈状态初始化
    motor->state.angle       = 0.0f;
    motor->state.speed       = 0.0f;
    motor->state.torque      = 0.0f;
    motor->state.temperature = 0;
    motor->state.online      = 0;              // 刚上电标记为离线，收到第一帧心跳后置 1
    motor->state.error_code  = 0;
    motor->state.updated_at  = 0;
}

/**
 * @brief Unitree通讯桥初始化
 * @param bridge   通讯桥变量
 * @param usartx    Usartx
 * @param deviceID  Usartx对应的x的值
 */
void Unitree_Bridge_Init(Unitree_Bridge_Type *bridge,
                         USART_TypeDef *usartx,uint32_t deviceID){
    BSP_DMA_Init(USARTx_Rx, bridge->rx_buf, UNITREE_BUFFER_SIZE);
    BSP_DMA_Init(USARTx_Tx, bridge->tx_buf, UNITREE_BUFFER_SIZE);
    bridge->usart=usartx;
    bridge->deviceID=deviceID;
    bridge->motor_count=0;
    bridge->polling_index=0;
    bridge->last_send_time=0;
    bridge->IsBusy=0;
}

/**
 * @brief Unitree电机绑定Unitree桥
 * @param bridge    通讯桥变量
 * @param motor     Unitree电机变量
 * @note 电机必须按顺序挂载 比如id必须是(0 1 2 3....) 不能(0 2 3 4....)
 * TODO: 会设计成电机槽，改成不必须按顺序挂载
 */
void Unitree_Bridge_Bind(Unitree_Bridge_Type *bridge,Unitree_Motor_Type *motor){
    bridge->motors[motor->id]=motor;
    bridge->motor_count++;
}

/**
 * @brief 解析宇树电机反馈帧 (小端字节序)
 * @param bridge 通讯桥变量 (用于更新电机在线状态)
 * @param Unitree_Motor_e 电机枚举类型
 * @param frame  解析结果输出结构体
 * @param data   原始接收字节流 (长度 >= sizeof(电机反馈结构体))
 * @note  调用前应先校验 CRC
 */
void Unitree_Unpack(Unitree_Bridge_Type *bridge,Unitree_Motor_e type, void *frame, uint8_t *data){
    
    switch (type)
    {
    case Unitree_8010:
        Unitree_8010_RecvFrame_t * frame_8010=(Unitree_8010_RecvFrame_t *)frame;
        memcpy(frame,data,sizeof(Unitree_8010_RecvFrame_t));
        
        //更新对应电机的状态 (心跳 + 反馈数据)
        if (bridge != NULL) {
            uint8_t id = frame_8010->id & 0x0F;
            // 先检查 ID 是否在已绑定范围内, 防止数组越界
            if (id < UNITREE_MAX_MOTORS_PER_BUS) {
                Unitree_Motor_Type *motor = bridge->motors[id];
                if (motor != NULL && motor->id == frame_8010->id) {
                    //置允许发送标志位
                    motor->status            = 0;
                    
                    //在线心跳
                    if(frame_8010->error_code==0){
                        motor->state.online = 1;
                    }else{
                        //电机返回错误码则给online置故障标志位
                        motor->state.online = 2;
                    }
                    motor->state.error_code = frame_8010->error_code;
                    motor->state.updated_at = xTaskGetTickCount();

                    //反馈数据 (考虑方向极性, 角度叠加零偏)
                    motor->state.angle       = Raw_To_Angle(motor,frame_8010->pos);
                    motor->state.speed       = Raw_To_Speed(motor,frame_8010->speed);
                    motor->state.torque      = Raw_To_Torque(motor,frame_8010->torque);
                    motor->state.temperature = frame_8010->temperature;
                }
            }
        }
        break;
    case Unitree_6014:
        Unitree_6014_RecvFrame_t *frame_6014=(Unitree_6014_RecvFrame_t *)frame;
        memcpy(frame_6014,data,sizeof(Unitree_6014_RecvFrame_t));

        //更新对应电机的状态 (心跳 + 反馈数据)
        if (bridge != NULL) {
            uint8_t id = frame_6014->id & 0x0F;
            // 先检查 ID 是否在已绑定范围内, 防止数组越界
            if (id < UNITREE_MAX_MOTORS_PER_BUS) {
                Unitree_Motor_Type *motor = bridge->motors[id];
                if (motor != NULL && motor->id == frame_6014->id) {
                    //置允许发送标志位
                    motor->status            = 0;
                    
                    //在线心跳
                    if(frame_6014->MError==0){
                        motor->state.online = 1;
                    }else{
                        //电机返回错误码则给online置故障标志位
                        motor->state.online = 2;
                    }
                    motor->state.error_code = frame_6014->MError;
                    motor->state.updated_at = xTaskGetTickCount();

                    //反馈数据 (考虑方向极性, 角度叠加零偏)
                    motor->state.angle       = Raw_To_Angle(motor,frame_6014->pos);
                    motor->state.speed       = Raw_To_Speed(motor,frame_6014->speed);
                    motor->state.torque      = Raw_To_Torque(motor,frame_6014->torque);
                    motor->state.temperature = frame_6014->temp1;
                    motor->state.temp2       = frame_6014->temp2;
                }
            }
        }
        break;
    default:
        break;
    }
    
}

/**
 * @brief 宇树电机接收处理 (IDLE 中断中调用)
 * @param bridge   通讯桥变量
 * @note  流程: 清 IDLE 标志 -> 停 DMA -> 帧头校验 -> CRC 校验 -> 解包 -> 重启 DMA
 */
void Unitree_Receive(Unitree_Bridge_Type *bridge) {
    uint32_t deviceID = bridge->deviceID;
    uint16_t received_length;
    uint8_t reply_received = 0;

    // Clear USART IDLE in the required SR, DR order.
    (void) USARTx->SR;
    (void) USARTx->DR;
    DMA_Disable(USARTx_Rx);
    while (DMA_GetCmdStatus(DMA_Get_Stream(USARTx_Rx)) != DISABLE) {
    }
    received_length = UNITREE_BUFFER_SIZE - DMA_Get_Data_Counter(USARTx_Rx);

    for (uint16_t offset = 0; offset + 2U < received_length; ) {
        uint8_t *data = &bridge->rx_buf[offset];
        uint16_t remaining = received_length - offset;
        uint8_t motor_id = data[2] & 0x0FU;
        Unitree_Motor_Type *motor = bridge->motors[motor_id];
        uint16_t frame_length = 0;

        if (data[1] == 0xEE && motor != NULL) {
            if (data[0] == 0xFD && motor->type == Unitree_8010 && remaining >= sizeof(Unitree_8010_RecvFrame_t)) {
                size_t crc_offset = offsetof(Unitree_8010_RecvFrame_t, crc16);
                uint16_t received_crc = (uint16_t) data[crc_offset] | ((uint16_t) data[crc_offset + 1U] << 8);
                if (Get_CRC16_CCITT(data, crc_offset) == received_crc) {
                    Unitree_8010_RecvFrame_t frame;
                    Unitree_Unpack(bridge, Unitree_8010, &frame, data);
                    frame_length = sizeof(frame);
                }
            } else if (data[0] == 0xFC && motor->type == Unitree_6014 && remaining >= sizeof(Unitree_6014_RecvFrame_t)) {
                size_t crc_offset = offsetof(Unitree_6014_RecvFrame_t, CRC32);
                const uint8_t *crc = &data[crc_offset];
                uint32_t received_crc = (uint32_t) crc[0] | ((uint32_t) crc[1] << 8) |
                                        ((uint32_t) crc[2] << 16) | ((uint32_t) crc[3] << 24);
                if (Get_CRC32_MPEG2(&data[2], crc_offset - 2U) == received_crc) {
                    Unitree_6014_RecvFrame_t frame;
                    Unitree_Unpack(bridge, Unitree_6014, &frame, data);
                    frame_length = sizeof(frame);
                }
            }
        }

        if (frame_length != 0 && motor_id == bridge->polling_index) {
            reply_received = 1;
        }
        offset += frame_length != 0 ? frame_length : 1U;
    }

    DMA_Enable(USARTx_Rx, UNITREE_BUFFER_SIZE);
    if (reply_received) {
        bridge->IsBusy = 0;
    }
}

/**
 * @brief 宇树总线看门狗：防止丢包导致总线死锁
 * @param bridge 通讯桥变量
 */
void Unitree_Bus_Watchdog(Unitree_Bridge_Type *bridge) {
    if (bridge->IsBusy == 0) {
        return; // 总线本来就是空闲的，无需处理
    }

    // 检查从发送到现在的等待时间是否超过阈值
    if ((xTaskGetTickCount() - bridge->last_send_time) > UNITREE_TIMEOUT_TICKS) {
        // 1. 强制释放总线，避免死锁
        bridge->IsBusy = 0;
    }
}

void Unitree_Motor_Watchdog(Unitree_Bridge_Type *bridge, uint8_t motorId){
    Unitree_Motor_Type *motor = bridge->motors[motorId];
    if(motor->status == 0){
        return;
    }
    TickType_t time_now = xTaskGetTickCount();
    if((time_now-motor->state.updated_at) > UNITREE_TIMEOUT_TICKS){
        // 1. 解除该电机的等待标志（允许下次继续发给它或跳过它）
        motor->status = 0;

        // 2. 统计连续丢帧或更新离线状态
        // 若距离最后一次收到有效帧超过 50ms，则判定电机离线
        if (time_now - motor->state.updated_at > pdMS_TO_TICKS(50)) {
            //给故障标志位
            motor->state.online = 2;
        }
    }
}

/**
 * @brief 生成电机17byte发送帧
 * @param *ptr 帧指针
 * @param *motor 电机指针
 */
void Unitree_Generate_SendFrame(void *ptr,Unitree_Motor_Type *motor){
    Unitree_Motor_e type = motor->type;
    
    switch (type)
    {
    case Unitree_8010:{
        //转换指针类型
        Unitree_8010_SendFrame_t *frame = (Unitree_8010_SendFrame_t *)ptr;
        //指针声明来自栈空间，必须全部初始化为0
        memset(frame, 0, sizeof(Unitree_8010_SendFrame_t));
        frame->head[0]=0xFE;
        frame->head[1]=0xEE;
        frame->id=(motor->id)&0x0F;
        frame->mode=motor->cmd.mode;
        frame->target_pos=Pos_To_Raw(motor,motor->cmd.target_angle);
        frame->target_speed=Speed_To_Raw(motor,motor->cmd.target_speed);
        frame->target_torque=Torque_To_Raw(motor,motor->cmd.target_torque);
        frame->kp=Kp_To_Raw(motor,motor->cmd.kp);
        frame->kd=Kd_To_Raw(motor,motor->cmd.kd);
        frame->crc16=Get_CRC16_CCITT((uint8_t *)frame,offsetof(Unitree_8010_SendFrame_t, crc16));
        break;
    }
    case Unitree_6014:{
        Unitree_6014_SendFrame_t *frame = (Unitree_6014_SendFrame_t *)ptr;
        memset(frame, 0, sizeof(Unitree_6014_SendFrame_t));
        frame->head[0]=0xFE;
        frame->head[1]=0xEE;
        frame->id=(motor->id)&0x0F;
        frame->status=motor->cmd.mode;
        frame->timeout=0;
        frame->tor_des=Torque_To_Raw(motor,motor->cmd.target_torque);
        frame->spd_des=Speed_To_Raw(motor,motor->cmd.target_speed);
        frame->pos_des=Pos_To_Raw(motor,motor->cmd.target_angle);
        frame->k_pos=Kp_To_Raw(motor,motor->cmd.kp);
        frame->k_spd=Kd_To_Raw(motor,motor->cmd.kd);
        frame->CRC32=Get_CRC32_MPEG2((uint8_t *)frame,offsetof(Unitree_6014_SendFrame_t, CRC32));
        break;
    }
    default:
        break;
    }

}

/**
 * @brief 单个电机发送函数
 * @param *bridge Unitree电机桥指针
 * @param motorId 电机ID
 * @return 是否发送成功
 */
uint8_t Unitree_Motor_Send(Unitree_Bridge_Type *bridge,uint8_t motorId,uint8_t safetymode){
    uint32_t deviceID=bridge->deviceID;
    Unitree_Motor_Type *motor=bridge->motors[motorId];
    uint8_t ret;

    if(motor->inputEnabled==0 || safetymode){
        //使用SafetyTest给所有motor标志置0
        Unitree_Motor_Safety_Test(bridge,motorId);
    }
    if (motor->state.online==2){
        //电机online==2则为故障
        return 2;
    }
    
    if(motor->status==1){
        return 0;
    }
    bridge->polling_index=motorId;
    motor->status=1;
    bridge->IsBusy=1;
    bridge->last_send_time = xTaskGetTickCount();
    DMA_Disable(USARTx_Tx);

    switch (motor->type)
    {
    case Unitree_8010:{
        ret = 1;
        Unitree_8010_SendFrame_t frame;
        Unitree_Generate_SendFrame(&frame,motor);
        memcpy(bridge->tx_buf,&frame,sizeof(Unitree_8010_SendFrame_t));
        DMA_Enable(USARTx_Tx,sizeof(Unitree_8010_SendFrame_t));
        break;
    }
    case Unitree_6014:{
        ret = 1;
        Unitree_6014_SendFrame_t frame;
        Unitree_Generate_SendFrame(&frame,motor);
        memcpy(bridge->tx_buf,&frame,sizeof(Unitree_6014_SendFrame_t));
        DMA_Enable(USARTx_Tx,sizeof(Unitree_6014_SendFrame_t));
        break;
    }
    default:
        //给bridge的忙碌标志位置0，防止死循环
        bridge->IsBusy=0;
        ret = 0;
        break;
    }
    return ret;
}

/**
 * @brief 电机桥循环发送(id需要连续)
 * @param *bridge Unitree电机桥指针
 */
void Unitree_Circular_Send(Unitree_Bridge_Type *bridge,uint8_t safetymode){
    Unitree_Bus_Watchdog(bridge);
    if (bridge->IsBusy == 1) {
        return; // 总线正忙，等待当前电机完成收发，不推进索引
    }
    uint8_t now_id=bridge->polling_index;
    now_id++;
    if(now_id>=bridge->motor_count){
        now_id=0;
    }
    Unitree_Motor_Watchdog(bridge,now_id);
    Unitree_Motor_Send(bridge,now_id,safetymode);
}

/**
 * @brief 电机一次性发送(id不需要连续)
 * @param *bridge Unitree电机桥指针
 */
void Unitree_Bridge_Send(Unitree_Bridge_Type *bridge,uint8_t safetymode){
    uint8_t id = 0;
    uint8_t motor_state;
    while (id < UNITREE_MAX_MOTORS_PER_BUS)
    {
        if (bridge->motors[id] == NULL){
            // 不存在的电机直接跳
            id++;
            continue;
        }
        // 先过看门狗，防止总线永远阻塞
        Unitree_Bus_Watchdog(bridge);
        if (bridge->IsBusy == 1) {
            continue; // 总线正忙，等待当前电机完成收发，不推进索引
        }
        Unitree_Motor_Watchdog(bridge,id);
        motor_state = Unitree_Motor_Send(bridge,id,safetymode);
        if(motor_state==1){
            //发送成功
            id++;
            continue;
        }else if(motor_state==2){
            //电机故障
            id++;
            continue;
        }
    }
    
}

/**
 * @brief  宇树8010电机安全单帧测试函数
 * @param  bridge: 通讯桥指针 (如 &Unitree_Bridge)
 * @param  motor_id: 测试电机的ID (0~14, 如 0 号电机)
 * @return uint8_t: 成功改写则为1
 */
uint8_t Unitree_Motor_Safety_Test(Unitree_Bridge_Type *bridge, uint8_t motor_id){
    if (bridge == NULL || motor_id >= UNITREE_MAX_MOTORS_PER_BUS) {
        return 0;
    }
    Unitree_Motor_Type *motor = bridge->motors[motor_id];
    if (motor == NULL) {
        return 0;
    }

    /* 设置极度安全的控制参数 (阻尼/停止模式，零力矩，零刚度) */
    motor->cmd.mode          = 0;     // 0: 阻尼模式 / 停止 (不输出驱动力矩，安全等级最高)
    motor->cmd.target_angle  = 0.0f;  // 期望角度 0
    motor->cmd.target_speed  = 0.0f;  // 期望速度 0
    motor->cmd.target_torque = 0.0f;  // 前馈力矩 0 N·m
    motor->cmd.kp            = 0.0f;  // 刚度 0 (完全不产生位置恢复力)
    motor->cmd.kd            = 0.0f;  // 阻尼 0 (纯自由读取状态，不阻碍转动)

    return 1;
}

//===================================机械臂成员函数=========================================
/**
 * @brief 宇树电机根据参数前往目标角度
 * @param *self 机械臂关节指针
 * @param *joint_command 电机指令结构体 
 * @return void
 */
void Unitree_Set_Target(Arm_Joint_Type *self, Joint_Command_t *joint_command){
    Unitree_Motor_Type* motor=(Unitree_Motor_Type*)(self->motor_handle);
    motor->cmd.mode=1;
    motor->cmd.target_angle=joint_command->pos_des;
    motor->cmd.target_speed=joint_command->vel_des;
    motor->cmd.target_torque=joint_command->tau_ff;
    motor->cmd.kp=joint_command->kp;
    motor->cmd.kd=joint_command->kd;
}

/**
 * @brief 宇树电机获取电机角度
 * @param *self 机械臂关节指针
 * @return float:返回电机当前角度(rad)
 */
float Unitree_Get_Angle(Arm_Joint_Type *self){
    Unitree_Motor_Type* motor=(Unitree_Motor_Type*)(self->motor_handle);
    return (float)motor->state.angle;
}

/**
 * @brief 宇树电机获取电机速度
 * @param *self 机械臂关节指针
 * @return float:返回电机当前速度(rad/s)
 */
float Unitree_Get_Speed(Arm_Joint_Type *self){
    Unitree_Motor_Type* motor=(Unitree_Motor_Type*)(self->motor_handle);
    return (float)motor->state.speed;
}

/**
 * @brief 宇树电机获取在线状态
 * @param *self 机械臂关节指针
 * @return uint8_t:返回电机在线状态(1:在线 或0:不在线)
 */
uint8_t Unitree_Is_Online(Arm_Joint_Type *self){
    Unitree_Motor_Type* motor=(Unitree_Motor_Type*)(self->motor_handle);
    if(motor->state.online==1){
        return 1;
    }else{
        return 0;
    }
}

/**
 * @brief 宇树电机打开/关闭输出
 * @param *self 机械臂关节指针
 * @param NewState 新标志位（0：关闭/1：开启）
 */
void Unitree_Input_Enable(Arm_Joint_Type *self, uint8_t NewState){
    Unitree_Motor_Type* motor=(Unitree_Motor_Type*)(self->motor_handle);
    motor->inputEnabled=NewState;
}

//==================================Yaw轴成员函数===================================
/**
 * @brief 宇树电机根据参数前往目标角度
 * @param *self Yaw轴结构体指针
 * @param *yaw_command 电机指令结构体 
 * @return void
 */
void Unitree_Set_Yaw_Target(Yaw_Type *self, Yaw_Command_t *yaw_command){
    Unitree_Motor_Type* motor=(Unitree_Motor_Type*)(self->motor);
    motor->cmd.mode=1;
    motor->cmd.target_angle=yaw_command->pos_des;
    motor->cmd.target_speed=yaw_command->vel_des;
    motor->cmd.target_torque=yaw_command->tau_ff;
    motor->cmd.kp=yaw_command->kp;
    motor->cmd.kd=yaw_command->kd;
}

/**
 * @brief 宇树电机获取电机角度
 * @param *self Yaw轴结构体指针
 * @return float:返回电机当前角度(rad)
 */
float Unitree_Get_Yaw_Angle(Yaw_Type *self){
    Unitree_Motor_Type* motor=(Unitree_Motor_Type*)(self->motor);
    return (float)motor->state.angle;
}

/**
 * @brief 宇树电机获取电机速度
 * @param *self Yaw轴结构体指针
 * @return float:返回电机当前速度(rad/s)
 */
float Unitree_Get_Yaw_Speed(Yaw_Type *self){
    Unitree_Motor_Type* motor=(Unitree_Motor_Type*)(self->motor);
    return (float)motor->state.speed;
}

/**
 * @brief 宇树电机获取在线状态
 * @param *self Yaw轴结构体指针
 * @return uint8_t:返回电机在线状态(1:在线 或0:不在线)
 */
uint8_t Unitree_Is_Yaw_Online(Yaw_Type *self){
    Unitree_Motor_Type* motor=(Unitree_Motor_Type*)(self->motor);
    if(motor->state.online==1){
        return 1;
    }else{
        return 0;
    }
}

/**
 * @brief 宇树电机打开/关闭输出
 * @param *self Yaw轴结构体指针
 * @param NewState 新标志位（0：关闭/1：开启）
 */
void Unitree_Input_Yaw_Enable(Yaw_Type *self, uint8_t NewState){
    Unitree_Motor_Type* motor=(Unitree_Motor_Type*)(self->motor);
    motor->inputEnabled=NewState;
}