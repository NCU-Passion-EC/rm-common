/*******************************************************************************
                      版权所有 (C), 2024-NCUROBOT
 *******************************************************************************
  文 件 名   : remote_data.c
  版 本 号   : V1.1
  作    者   :
  生成日期   : 2025.10.20
  最近修改   : 图传链路解包按《RoboMaster 2027 通信协议 V1.0.0》1.4.1 节重做
  功能描述   : DT7&DR16遥控与图传链路遥控
  函数列表   :
              1) DR16_Conversion        : 旧遥控器(串口)数据解码
              2) VT13_Conversion        : 图传链路数据解包（遥控帧 + 裁判系统帧混流）
              3) VT13_CustomCtrl_Decode : 0x0311 自定义终端控制信息按约定格式解析
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "remote_data.h"
#include "crc_check.h"
#include "string.h"

/* 内部宏定义 ----------------------------------------------------------------*/
#define VT13_HEAD_BYTE0   0xA9U   /* VT13 遥控帧：帧头第 1 字节 */
#define VT13_HEAD_BYTE1   0x53U   /* VT13 遥控帧：帧头第 2 字节 */
#define RM_HEAD_BYTE0     0xA5U   /* 裁判系统帧：帧头第 1 字节（0x0310/0x0311 也走这个帧头）*/

/* 内部函数声明 --------------------------------------------------------------*/
static int16_t VT13_ReadInt16LE(const uint8_t *p);
static int32_t VT13_ReadInt32LE(const uint8_t *p);
static void    VT13_DecodeRemoteFrame(const uint8_t *payload,
                                     VT13_Rx_Struct *Internal,
                                     Remote_Pack_t *Remote_pack);

/* 内部小工具 ----------------------------------------------------------------*/
/**
 * @brief  从字节流里按小端读一个 int16
 * @note   写成函数而不是 `p[0] | (p[1] << 8)` 内联，是为了：
 *         1) 避免 int16_t 目标被 int 表达式隐式截断的告警；
 *         2) 全模块只有一处字节序假设，将来换大端只改这里。
 */
static int16_t VT13_ReadInt16LE(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/**
 * @brief  从字节流里按小端读一个 int32
 * @note   必须先把每个字节转成 uint32_t 再左移。
 *         如果直接写 `p[3] << 24`，当 p[3] >= 0x80 时是在 int 上做有符号左移，
 *         属于未定义行为（UB），开 -O2 后可能被优化器算错。
 *         最后再显式转 int32_t，得到补码截断，正是我们要的负数表示。
 */
static int32_t VT13_ReadInt32LE(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] |
                     ((uint32_t)p[1] << 8) |
                     ((uint32_t)p[2] << 16) |
                     ((uint32_t)p[3] << 24));
}

/* 函数主体部分 --------------------------------------------------------------*/
/******************************************DT7&DR16遥控数据函数********************************************/
/**
 * @brief		遥控器数据解码函数(串口)
 * @param[in]  remote_buf：  指向数据接收数组的指针
 * @param[out]	Remote_pack： 指向存储遥控器数据结构体的指针
 * @retval		none
 */
void DR16_Conversion(uint8_t *remote_buf, Remote_Pack_t *Remote_pack)
{
    Remote_pack->rc.ch0 = (remote_buf[0] | (remote_buf[1] << 8)) & 0x07ff;                                //!< Channel 0
    Remote_pack->rc.ch1 = ((remote_buf[1] >> 3) | (remote_buf[2] << 5)) & 0x07ff;                         //!< Channel 1
    Remote_pack->rc.ch2 = ((remote_buf[2] >> 6) | (remote_buf[3] << 2) | (remote_buf[4] << 10)) & 0x07ff; //!< Channel 2
    Remote_pack->rc.ch3 = ((remote_buf[4] >> 1) | (remote_buf[5] << 7)) & 0x07ff;                         //!< Channel 3

    // 设置死区，因为有的遥杆在中间时不为1024，会偏差一点点
    if (Remote_pack->rc.ch0 - 1024 < 5 && Remote_pack->rc.ch0 - 1024 > -5)
        Remote_pack->rc.ch0 = 1024;
    if (Remote_pack->rc.ch1 - 1024 < 5 && Remote_pack->rc.ch1 - 1024 > -5)
        Remote_pack->rc.ch1 = 1024;
    if (Remote_pack->rc.ch2 - 1024 < 5 && Remote_pack->rc.ch2 - 1024 > -5)
        Remote_pack->rc.ch2 = 1024;
    if (Remote_pack->rc.ch3 - 1024 < 5 && Remote_pack->rc.ch3 - 1024 > -5)
        Remote_pack->rc.ch3 = 1024;

    Remote_pack->rc.s1 = ((remote_buf[5] >> 4) & 0x000C) >> 2; //!< Switch left
    Remote_pack->rc.s2 = ((remote_buf[5] >> 4) & 0x0003);      //!< Switch right

    Remote_pack->mouse.x = remote_buf[6] | (remote_buf[7] << 8);   //!< Mouse X axis
    Remote_pack->mouse.y = remote_buf[8] | (remote_buf[9] << 8);   //!< Mouse Y axis
    Remote_pack->mouse.z = remote_buf[10] | (remote_buf[11] << 8); //!< Mouse Z axis

    Remote_pack->mouse.press_l = remote_buf[12]; //!< Mouse Left Is Press
    Remote_pack->mouse.press_r = remote_buf[13]; //!< Mouse Right Is Press

    Remote_pack->key.v = remote_buf[14] | (remote_buf[15] << 8); //!< KeyBoard value

    // 标准化，范围变为-1~1
    Remote_pack->rc.std_ch0 = (Remote_pack->rc.ch0 - 1024) / 660.0f;
    Remote_pack->rc.std_ch1 = (Remote_pack->rc.ch1 - 1024) / 660.0f;
    Remote_pack->rc.std_ch2 = (Remote_pack->rc.ch2 - 1024) / 660.0f;
    Remote_pack->rc.std_ch3 = (Remote_pack->rc.ch3 - 1024) / 660.0f;
}

/******************************************图传链路遥控数据函数********************************************/
/**
 * @brief  VT13 遥控帧（0xA9 0x53，21 字节定长）的载荷解码
 * @param  payload       指向帧内第 3 个字节，即 19 字节的载荷首地址
 *                       （帧结构：0xA9 0x53 + 载荷 17 字节 + CRC16 2 字节）
 * @param  Internal 保留一份原始载荷，方便上层排查链路问题
 * @param  Remote_pack   解码结果
 * @note   帧内没有长度字段，所以调用前必须已经确认「后面至少有 21 字节且 CRC16 通过」。
 *
 *         载荷逐字节布局（从测试的组帧代码反推，已与实物对照）：
 *           [0..5]   ch0~ch3 各 11 bit + CNS 开关 / 中间按钮 / 左上按钮
 *           [6..7]   右上按钮 / 左上拨轮 11 bit / 右上扳机
 *           [8..13]  鼠标 x/y/z，各 int16 小端
 *           [14]     鼠标左/右/中键
 *           [15..16] 键盘 16 位位图
 *           [17..18] CRC16，低字节在前
 */
static void VT13_DecodeRemoteFrame(const uint8_t *payload,
                                  VT13_Rx_Struct *Internal,
                                  Remote_Pack_t *Remote_pack)
{
    /* 原始载荷留档：new_rc_data[0..18] 与 payload[0..18] 一一对应 */
    memcpy(Internal->new_rc_data, payload, VT13_RX_LEN - 2U);

    Remote_pack->crc_16 = (uint16_t)(payload[17] | (payload[18] << 8));

    /* ---- 4 个摇杆通道：各 11 bit，按位从流里拼出来 ---- */
    Remote_pack->rc.ch0 = (int16_t)((payload[0] | (payload[1] << 8)) & 0x07FF);                                           //!< Channel 0
    Remote_pack->rc.ch1 = (int16_t)(((payload[1] >> 3) | (payload[2] << 5)) & 0x07FF);                                    //!< Channel 1
    Remote_pack->rc.ch2 = (int16_t)(((payload[2] >> 6) | (payload[3] << 2) | (payload[4] << 10)) & 0x07FF);               //!< Channel 2
    Remote_pack->rc.ch3 = (int16_t)(((payload[4] >> 1) | (payload[5] << 7)) & 0x07FF);                                    //!< Channel 3

    // 设置死区，因为有的遥杆在中间时不为1024，会偏差一点点
    if (Remote_pack->rc.ch0 - 1024 < 5 && Remote_pack->rc.ch0 - 1024 > -5)
        Remote_pack->rc.ch0 = 1024;
    if (Remote_pack->rc.ch1 - 1024 < 5 && Remote_pack->rc.ch1 - 1024 > -5)
        Remote_pack->rc.ch1 = 1024;
    if (Remote_pack->rc.ch2 - 1024 < 5 && Remote_pack->rc.ch2 - 1024 > -5)
        Remote_pack->rc.ch2 = 1024;
    if (Remote_pack->rc.ch3 - 1024 < 5 && Remote_pack->rc.ch3 - 1024 > -5)
        Remote_pack->rc.ch3 = 1024;

    // 标准化，范围变为-1~1
    Remote_pack->rc.std_ch0 = (Remote_pack->rc.ch0 - 1024) / 660.0f;
    Remote_pack->rc.std_ch1 = (Remote_pack->rc.ch1 - 1024) / 660.0f;
    Remote_pack->rc.std_ch2 = (Remote_pack->rc.ch2 - 1024) / 660.0f;
    Remote_pack->rc.std_ch3 = (Remote_pack->rc.ch3 - 1024) / 660.0f;

    /* ---- 拨杆与按钮 ----
     * payload[5] 的 bit4~5 = CNS 开关(2bit)，bit6 = 中间按钮，bit7 = 左上按钮
     * 这三个键在新遥控器上是「电平」语义（按下为 1），与旧遥控器的 3 档拨杆不同。 */
    Remote_pack->rc.switch_toggle  = (uint8_t)((payload[5] >> 4) & 0x03);
    Remote_pack->rc.pause_button   = (uint8_t)((payload[5] >> 6) & 0x01);
    Remote_pack->rc.left_button    = (uint8_t)((payload[5] >> 7) & 0x01);

    Remote_pack->rc.right_button   = (uint8_t)(payload[6] & 0x01);
    /* 左上拨轮 11 bit，低 7 位在 payload[6] 的 bit1~7，高 4 位在 payload[7] 的 bit0~3 */
    Remote_pack->rc.dial_wheel     = (int16_t)(((payload[6] >> 1) | (payload[7] << 7)) & 0x07FF);
    Remote_pack->rc.trigger_button = (uint8_t)((payload[7] >> 4) & 0x01);

    /* ---- 鼠标：x/y/z 各 int16 小端 ---- */
    Remote_pack->mouse.x = VT13_ReadInt16LE(&payload[8]);   //!< Mouse X axis
    Remote_pack->mouse.y = VT13_ReadInt16LE(&payload[10]);  //!< Mouse Y axis
    Remote_pack->mouse.z = VT13_ReadInt16LE(&payload[12]);  //!< Mouse Z axis

    /* payload[14]：bit0 = 左键，bit2 = 右键，bit4 = 中键 */
    Remote_pack->mouse.press_l   = (uint8_t)(payload[14] & 0x01);
    Remote_pack->mouse.press_r   = (uint8_t)((payload[14] >> 2) & 0x01);
    Remote_pack->mouse.press_mid = (uint8_t)((payload[14] >> 4) & 0x01);

    /* ---- 键盘 16 位位图 ---- */
    Remote_pack->key.v = (uint16_t)VT13_ReadInt16LE(&payload[15]);

    /* 顺手拆成 16 个独立标志位，上层用 if(mouse.new_press_w) 就行，不必再自己移位 */
    Remote_pack->mouse.new_press_w     = (uint8_t)((Remote_pack->key.v & 0x0001U));
    Remote_pack->mouse.new_press_s     = (uint8_t)((Remote_pack->key.v & 0x0002U) >> 1);
    Remote_pack->mouse.new_press_a     = (uint8_t)((Remote_pack->key.v & 0x0004U) >> 2);
    Remote_pack->mouse.new_press_d     = (uint8_t)((Remote_pack->key.v & 0x0008U) >> 3);
    Remote_pack->mouse.new_press_shift = (uint8_t)((Remote_pack->key.v & 0x0010U) >> 4);
    Remote_pack->mouse.new_press_ctrl  = (uint8_t)((Remote_pack->key.v & 0x0020U) >> 5);
    Remote_pack->mouse.new_press_q     = (uint8_t)((Remote_pack->key.v & 0x0040U) >> 6);
    Remote_pack->mouse.new_press_e     = (uint8_t)((Remote_pack->key.v & 0x0080U) >> 7);
    Remote_pack->mouse.new_press_r     = (uint8_t)((Remote_pack->key.v & 0x0100U) >> 8);
    Remote_pack->mouse.new_press_f     = (uint8_t)((Remote_pack->key.v & 0x0200U) >> 9);
    Remote_pack->mouse.new_press_g     = (uint8_t)((Remote_pack->key.v & 0x0400U) >> 10);
    Remote_pack->mouse.new_press_z     = (uint8_t)((Remote_pack->key.v & 0x0800U) >> 11);
    Remote_pack->mouse.new_press_x     = (uint8_t)((Remote_pack->key.v & 0x1000U) >> 12);
    Remote_pack->mouse.new_press_c     = (uint8_t)((Remote_pack->key.v & 0x2000U) >> 13);
    Remote_pack->mouse.new_press_v     = (uint8_t)((Remote_pack->key.v & 0x4000U) >> 14);
    Remote_pack->mouse.new_press_b     = (uint8_t)((Remote_pack->key.v & 0x8000U) >> 15);
}

/**
 * @brief  图传链路数据解包入口
 * @param  buff          接收缓冲首地址
 * @param  Internal 解包结果存这里
 * @param  rxdata_len    本次实际收到的字节数（必须 uint16_t：0x0310 一帧 309 字节）
 * @param  Remote_pack   遥控数据输出
 * @retval none
 *
 * @note 为什么必须「逐帧定位 + 按帧长推进」
 * -----------------------------------------------------------------------------
 * 图传串口（921600）上跑的是**多路复用的字节流**，至少有两类帧混在一起：
 *
 *    0xA9 0x53 | VT13 遥控帧 | 定长 21 字节 | 无命令码、无长度字段 | CRC16 校验
 *    0xA5      | 裁判系统帧   | 变长        | 有命令码、有 DataLength | CRC8 + CRC16
 *
 * 其中 0xA5 这一类里，0x0310 的数据段有 300 字节、0x0311 有 60 字节，
 * 这些是使用者自定义的内容，**里面完全可能出现 0xA9 0x53 字节**。
 *
 * 所以绝对不能「扫到帧头就地解」，否则 0x0311 载荷中间那两个字节会被误认成
 * 遥控帧帧头，把一帧切成两半，后面全错位。正确做法是：
 * 一旦某帧校验通过，就按该帧自己的长度整体跳过，绝不进入载荷内部扫描。
 */
void VT13_Conversion(uint8_t *buff, VT13_Rx_Struct *Internal, uint16_t rxdata_len, Remote_Pack_t *Remote_pack)
{
    uint16_t i = 0U;
    uint32_t frame_length;   /* 用 uint32_t：DataLength 最大 65535 时整帧会长到 65544，uint16_t 会溢出 */

    if ((buff == 0) || (Internal == 0) || (Remote_pack == 0))
    {
        return;
    }

    /* 至少要 2 个字节才能判断是哪一类帧头 */
    while (((uint32_t)i + 2U) <= (uint32_t)rxdata_len)
    {
        /* ================= 帧头一：0xA9 0x53，VT13 遥控帧，定长 21 字节 =================
         * 这个帧协议里没有命令码、没有长度字段，长度只能硬编码成 VT13_RX_LEN。 */
        if ((buff[i] == VT13_HEAD_BYTE0) && (buff[i + 1U] == VT13_HEAD_BYTE1))
        {
            /* 剩下不够一整帧，或者 CRC16 不过 —— 都当噪声处理，滑 1 字节重找。
             * 注意：不能只看帧头就解，21 字节 CRC16 是为了拦住载荷里偶然出现的假帧头
             * （误通过概率 1/65536，实际链路里可以忽略）。 */
            if (((uint32_t)i + VT13_RX_LEN <= (uint32_t)rxdata_len) &&
                Verify_CRC16_Check_Sum(&buff[i], VT13_RX_LEN))
            {
                VT13_DecodeRemoteFrame(&buff[i + 2U], Internal, Remote_pack);
                i = (uint16_t)(i + VT13_RX_LEN);   /* 整帧跳过，别让载荷里的假帧头把指针带偏 */
                continue;
            }
            i++;
            continue;
        }

        /* ================= 帧头二：0xA5，裁判系统帧，变长 ================= */
        if (buff[i] == RM_HEAD_BYTE0)
        {
            /* 连「帧头 5 字节 + 命令码 2 字节」都凑不齐，后面更不可能有完整帧，
             * 直接收工。这里用 break 而不是 continue，省掉对尾巴的无意义逐字节滑动。 */
            if (((uint32_t)i + LEN_HEADER + LEN_CMDID) > (uint32_t)rxdata_len)
            {
                break;
            }

            /* 帧头 5 字节：SOF(1) + DataLength(2) + Seq(1) + CRC8(1) */
            memcpy(&Internal->frame_header, &buff[i], LEN_HEADER);
            /* 命令码 2 字节，小端 */
            memcpy(&Internal->cmdID, &buff[i + LEN_HEADER], LEN_CMDID);

            /* 一帧总长 = 帧头 5 + 命令码 2 + 数据段 DataLength + 帧尾 CRC16 2 */
            frame_length = (uint32_t)LEN_HEADER + (uint32_t)LEN_CMDID +
                           (uint32_t)Internal->frame_header.DataLength +
                           (uint32_t)LEN_TAIL;

            /* 帧头声明的长度超出本次实际拿到的字节数：这帧被 DMA 切断了，
             * 或者根本就是个假帧头。
             * 此时既不能解包（数据不全），也**不能原地 continue**（i 不推进会死循环），
             * 只能滑 1 字节，让后面真正的帧头有机会被找到。 */
            if (((uint32_t)i + frame_length) > (uint32_t)rxdata_len)
            {
                i++;
                continue;
            }

            /* 帧头 CRC8 + 整帧 CRC16 双校验，任一不过都认为不是真帧 */
            if (Verify_CRC8_Check_Sum(&buff[i], LEN_HEADER) &&
                Verify_CRC16_Check_Sum(&buff[i], frame_length))
            {
                switch (Internal->cmdID)
                {
                /* ---------- 0x0311：自定义终端 -> 机器人（新协议，上行 60 字节）----------
                 * 这就是「接收到的自定义终端控制信息」，是本次改动的重点。
                 *
                 * 协议表 1-40 只规定了数据段长度 60 字节，内部字段**不做定义**，
                 * 交给参赛队自行约定。所以本模块只做「原样搬运 + 长度校验」，
                 * 一个字节都不擅自解释，避免把垃圾数据写进 joints 之类的业务字段。
                 *
                 * 想按约定格式解析，另行调用 VT13_CustomCtrl_Decode()，
                 * 或者直接读 Remote_pack->custom_ctrl.data[] 自己处理。 */
                case IMAGE_LINK_CMD_CUSTOM_CTRL:
                {
                    uint16_t declared_len = Internal->frame_header.DataLength;

                    /* 不足 60 字节：帧不完整，整帧丢弃，custom_ctrl.data[] 保持上一帧内容。
                     * 宁可让上层看到旧数据，也不能让它看到半截新数据。 */
                    if (declared_len >= IMAGE_LINK_CUSTOM_CTRL_LEN)
                    {
                        /* 定长 60 字节拷贝：declared_len 再大也不会溢出 data[60] */
                        memcpy(Remote_pack->custom_ctrl.data,
                               &buff[i + LEN_HEADER + LEN_CMDID],
                               IMAGE_LINK_CUSTOM_CTRL_LEN);
                        /* 记下对端实际声明的长度（正常就是 60），超长时便于现场排查 */
                        Remote_pack->custom_ctrl.len = declared_len;
                        Remote_pack->custom_ctrl.cnt++;
                    }
                }
                break;

                /* ---------- 0x0310：机器人 -> 自定义终端（下行 300 字节）----------
                 * 这是机器人自己发出去的数据，机器人侧正常收不到。
                 * 万一收到（对面配置反了），也只识别不解析，靠下面统一的
                 * i += frame_length 整帧跳过，保证紧跟其后的 0x0311 / 遥控帧
                 * 不会被这 309 字节带错位。 */
                case IMAGE_LINK_CMD_CUSTOM_DATA:
                    break;

                default:
                    /* 未识别的命令码：不解析，但照样整帧跳过。
                     * 如果这里图省事直接 continue 而不推进 i，会被当成噪声逐字节滑，
                     * 一旦命令码对应的数据段里恰好有 0xA9 0x53，就会错位。 */
                    break;
                }

                /* 无论上面解没解包，一律按帧头声明的长度整帧跳过 —— 这是防错位的核心 */
                i = (uint16_t)(i + frame_length);
                continue;
            }

            /* CRC 不过：假帧头或坏帧，滑 1 字节重找 */
            i++;
            continue;
        }

        /* 既不是 0xA9 也不是 0xA5，普通噪声字节，继续往前找 */
        i++;
    }

    /* --------------------------------------------------------------------------
       收尾：把 VT13 遥控帧里那几个「电平」语义的按键，按优先级归一成一个
       mode_selection，上层 switch 一下就能用。
       这段与帧解析无关，所以放在循环外统一做一次，避免每解一帧算一遍。
       -------------------------------------------------------------------------- */
    if (Remote_pack->rc.left_button == 1)
        Remote_pack->rc.mode_selection = LEFT_BUTTON_PRESS;
    else if (Remote_pack->rc.right_button == 1)
        Remote_pack->rc.mode_selection = RIGHT_BUTTON_PRESS;
    else if (Remote_pack->rc.pause_button == 1)
        Remote_pack->rc.mode_selection = PAUSE_BUTTON_PRESS;
    else if (Remote_pack->rc.trigger_button == 1)
        Remote_pack->rc.mode_selection = TRIGGER_BUTTON_PRESS;
    /* 全松开时保持上一次的 mode_selection 不变，上层靠这个知道「最后按的是哪个键」 */
}

/**
 * @brief  把 0x0311 的 60 字节原始数据段，按本工程约定的格式解析成业务字段
 * @param  ctrl          指向 Remote_pack->custom_ctrl.data[0]
 * @param  Remote_pack   解析结果写进 joints.value[] / joints.state / ctrl_mousekey
 * @retval none
 *
 * @note  为什么单独做一个函数，而不是在解包时直接解析
 * -----------------------------------------------------------------------------
 * 协议把 0x0311 数据段的内容定义权交给了参赛队，我们无法假定对端一定按某种格式发。
 * 如果解包时强行按猜测的格式解析，一旦对端格式不同，joints.value 就会被垃圾数据污染，
 * 这比「不更新」危险得多。
 *
 * 所以设计成两层：
 *   VT13_Conversion()        —— 只搬运，绝对安全，谁都能用；
 *   VT13_CustomCtrl_Decode() —— 需要语义时才调用，格式由你说了算。
 *
 * 下面这套布局是本工程与 PC 侧自定义终端之间的约定，PC 端必须按同一份布局组包：
 *
 *     偏移   长度   含义
 *       0     20    5 个 int32 关节值，依次对应 joints.value[0..4]
 *      20      1    joints.state
 *      21      2   ctrl_mousekey.x (int16)
 *      23      2   ctrl_mousekey.y (int16)
 *      25      2   ctrl_mousekey.z (int16)
 *      27      1   ctrl_mousekey.press_l
 *      28      1   ctrl_mousekey.press_r
 *      29      2   ctrl_mousekey.key (uint16)
 *      31     29   保留
 *
 * 想改格式，改这个函数 + 同步 PC 侧即可，VT13_Conversion() 完全不受影响。
 */
void VT13_CustomCtrl_Decode(const uint8_t *ctrl, Remote_Pack_t *Remote_pack)
{
    if ((ctrl == 0) || (Remote_pack == 0))
    {
        return;
    }

    /* 关节值：20 字节 = 5 个 int32。先把上一帧挪进 last_value[]，上层算速度要用 */
    for (int j = 0; j < 5; j++)
    {
        Remote_pack->joints.last_value[j] = Remote_pack->joints.value[j];
        Remote_pack->joints.value[j]      = VT13_ReadInt32LE(&ctrl[4 * j]);
    }

    Remote_pack->joints.state = ctrl[20];

    /* 鼠标键盘：偏移 21 起，x/y/z 各 int16 小端，然后是左右键和 16 位键盘位图 */
    Remote_pack->ctrl_mousekey.x       = VT13_ReadInt16LE(&ctrl[21]);
    Remote_pack->ctrl_mousekey.y       = VT13_ReadInt16LE(&ctrl[23]);
    Remote_pack->ctrl_mousekey.z       = VT13_ReadInt16LE(&ctrl[25]);
    Remote_pack->ctrl_mousekey.press_l = ctrl[27];
    Remote_pack->ctrl_mousekey.press_r = ctrl[28];
    Remote_pack->ctrl_mousekey.key     = (uint16_t)VT13_ReadInt16LE(&ctrl[29]);
}
