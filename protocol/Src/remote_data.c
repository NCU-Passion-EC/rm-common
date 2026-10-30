/*******************************************************************************
                      版权所有 (C), 2024-NCUROBOT
 *******************************************************************************
  文 件 名   : remote_control.c
  版 本 号   : V1.0
  作    者   :
  生成日期   : 2025.10.20
  最近修改   :
  功能描述   : DT7&DR16遥控与图传链路遥控
  函数列表   :
              1) DR16_Conversion: 旧遥控器(串口)数据解码
              2) VT13_Conversion: 新遥控器图传链路数据解码
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "remote_data.h"
#include "crc_check.h"
#include "string.h"

/* 内部宏定义 ----------------------------------------------------------------*/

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
void VT13_Conversion(uint8_t *buff, VT13_Rx_Struct *Customization, uint8_t rxdata_len, Remote_Pack_t *Remote_pack)
{
    uint16_t customization_length = 0;
    // 判断长度
    for (uint16_t i = 0U; (uint16_t)i + 2U <= rxdata_len; i++)
    {
        if (buff[i] == 0xA9 && buff[i + 1] == 0x53)
        {
            if ((uint16_t)i + VT13_RX_LEN <= rxdata_len &&
                Verify_CRC16_Check_Sum(&buff[i], VT13_RX_LEN))
            {
                memcpy(&Customization->new_rc_data, (buff + i + 2), VT13_RX_LEN - 2);

                Remote_pack->crc_16 = Customization->new_rc_data[17] | (Customization->new_rc_data[18] << 8); //!< KeyBoard value

                Remote_pack->rc.ch0 = (Customization->new_rc_data[0] | (Customization->new_rc_data[1] << 8)) & 0x07ff;                                                //!< Channel 0
                Remote_pack->rc.ch1 = ((Customization->new_rc_data[1] >> 3) | (Customization->new_rc_data[2] << 5)) & 0x07ff;                                         //!< Channel 1
                Remote_pack->rc.ch2 = ((Customization->new_rc_data[2] >> 6) | (Customization->new_rc_data[3] << 2) | (Customization->new_rc_data[4] << 10)) & 0x07ff; //!< Channel 2
                Remote_pack->rc.ch3 = ((Customization->new_rc_data[4] >> 1) | (Customization->new_rc_data[5] << 7)) & 0x07ff;                                         //!< Channel 3 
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

                Remote_pack->rc.switch_toggle = ((Customization->new_rc_data[5] >> 4) & 0x03);     //!< Switch left
                Remote_pack->rc.pause_button = ((Customization->new_rc_data[5] >> 4) & 0x04) >> 2; //!< Switch right
                Remote_pack->rc.left_button = ((Customization->new_rc_data[5] >> 4) & 0x08) >> 3;  //!< Switch right

                Remote_pack->rc.right_button = ((Customization->new_rc_data[6]) & 0x01); //!< Switch right

                Remote_pack->rc.dial_wheel = ((Customization->new_rc_data[6] >> 1) | (Customization->new_rc_data[7] << 7)) & 0x07ff; //!< Switch right
                Remote_pack->rc.trigger_button = ((Customization->new_rc_data[7] >> 4) & 0x01);

                Remote_pack->mouse.x = Customization->new_rc_data[8] | (Customization->new_rc_data[9] << 8);   //!< Mouse X axis
                Remote_pack->mouse.y = Customization->new_rc_data[10] | (Customization->new_rc_data[11] << 8); //!< Mouse Y axis
                Remote_pack->mouse.z = Customization->new_rc_data[12] | (Customization->new_rc_data[13] << 8); //!< Mouse Z axis

                Remote_pack->mouse.press_l = ((Customization->new_rc_data[14]) & 0x01);      //!< Mouse Left Is Press
                Remote_pack->mouse.press_r = ((Customization->new_rc_data[14]) & 0x04) >> 2; //!< Mouse Right Is Press
                Remote_pack->mouse.press_mid = (Customization->new_rc_data[14] & 0x10) >> 4;

                Remote_pack->key.v = Customization->new_rc_data[15] | (Customization->new_rc_data[16] << 8); //!< KeyBoard value
                Remote_pack->mouse.new_press_w = (Remote_pack->key.v & 0x0001);
                Remote_pack->mouse.new_press_s = (Remote_pack->key.v & 0x0002) >> 1;
                Remote_pack->mouse.new_press_a = (Remote_pack->key.v & 0x0004) >> 2;
                Remote_pack->mouse.new_press_d = (Remote_pack->key.v & 0x0008) >> 3;
                Remote_pack->mouse.new_press_shift = (Remote_pack->key.v & 0x0010) >> 4;
                Remote_pack->mouse.new_press_ctrl = (Remote_pack->key.v & 0x0020) >> 5;
                Remote_pack->mouse.new_press_q = (Remote_pack->key.v & 0x0040) >> 6;
                Remote_pack->mouse.new_press_e = (Remote_pack->key.v & 0x0080) >> 7;
                Remote_pack->mouse.new_press_r = (Remote_pack->key.v & 0x0100) >> 8;
                Remote_pack->mouse.new_press_f = (Remote_pack->key.v & 0x0200) >> 9;
                Remote_pack->mouse.new_press_g = (Remote_pack->key.v & 0x0400) >> 10;
                Remote_pack->mouse.new_press_z = (Remote_pack->key.v & 0x0800) >> 11;
                Remote_pack->mouse.new_press_x = (Remote_pack->key.v & 0x1000) >> 12;
                Remote_pack->mouse.new_press_c = (Remote_pack->key.v & 0x2000) >> 13;
                Remote_pack->mouse.new_press_v = (Remote_pack->key.v & 0x4000) >> 14;
                Remote_pack->mouse.new_press_b = (Remote_pack->key.v & 0x8000) >> 15;
            }
        }
        // 判断帧头数据是否为0xA5(接收到的一组数据中包含多帧数据，故对于一组数据需要循环判断)
        if (buff[i] == 0xA5)
        {
            if ((uint16_t)i + LEN_HEADER + LEN_CMDID > rxdata_len)
            {
                break;
            }

            // memcpy(&Customization->rx, (buff + LEN_HEADER + LEN_CMDID ), 3);
            // 写入帧头数据,用于判断是否开始存储裁判数据
            memcpy(&Customization->frame_header, buff + i, LEN_HEADER);
            // 写入命令码ID数据,用于判断是哪个类型数据
            memcpy(&Customization->cmdID, buff + LEN_HEADER + i, LEN_CMDID);
            // 一帧数据总长度：帧头长度 + 命令码ID长度 + 数据长度 + 帧尾长度
            customization_length = LEN_HEADER + LEN_CMDID + Customization->frame_header.DataLength + LEN_TAIL;
            if ((uint32_t)LEN_HEADER + LEN_CMDID +
                Customization->frame_header.DataLength + LEN_TAIL >
                (uint32_t)rxdata_len - i)
            {
                continue;
            }
            // 帧头CRC8校验及帧尾CRC16校验
            if (Verify_CRC16_Check_Sum(&buff[i], customization_length) &&
                Verify_CRC8_Check_Sum(&buff[i], LEN_HEADER))
            {
                switch (Customization->cmdID)
                {
                case 0x304: // 图传键鼠信息ID!
                {
                    if (Customization->frame_header.DataLength < 12U)
                    {
                        break;
                    }

                    memcpy(&Customization->mousekey, (buff + LEN_HEADER + LEN_CMDID + i), 12);
                    Customization->mousekey_struct.mouse.x = Customization->mousekey[0] | (Customization->mousekey[1] << 8);
                    Customization->mousekey_struct.mouse.y = Customization->mousekey[2] | (Customization->mousekey[3] << 8);
                    Customization->mousekey_struct.mouse.z = Customization->mousekey[4] | (Customization->mousekey[5] << 8);
                    Customization->mousekey_struct.mouse.press_l = Customization->mousekey[6];
                    Customization->mousekey_struct.mouse.press_r = Customization->mousekey[7];
                    Customization->mousekey_struct.key.v = Customization->mousekey[8] | (Customization->mousekey[9] << 8);
                }
                break;

                case 0x302: // 自定义控制器ID
                {
                    if (Customization->frame_header.DataLength < 30U)
                    {
                        break;
                    }

                    memcpy(&Customization->rx, (buff + LEN_HEADER + LEN_CMDID + i), 30);

                    for (int j = 0; j < 5; j++)
                    {
                        Customization->last_joints_value[j] = Customization->joints_value[j];
                    }

                    Customization->joints_value[0] = Customization->rx[0] | (Customization->rx[1] << 8) | (Customization->rx[2] << 16) | (Customization->rx[3] << 24);
                    Customization->joints_value[1] = Customization->rx[4] | (Customization->rx[5] << 8) | (Customization->rx[6] << 16) | (Customization->rx[7] << 24);
                    Customization->joints_value[2] = Customization->rx[8] | (Customization->rx[9] << 8) | (Customization->rx[10] << 16) | (Customization->rx[11] << 24);
                    Customization->joints_value[3] = Customization->rx[12] | (Customization->rx[13] << 8) | (Customization->rx[14] << 16) | (Customization->rx[15] << 24);
                    Customization->joints_value[4] = Customization->rx[16] | (Customization->rx[17] << 8) | (Customization->rx[18] << 16) | (Customization->rx[19] << 24);
                    Customization->state = Customization->rx[20];
                }
                break;
                }
                i = i + customization_length - 1U;
            }
        }
    }
    if (Remote_pack->rc.left_button == 1)
        Remote_pack->rc.mode_selection = LEFT_BUTTON_PRESS;
    else if (Remote_pack->rc.right_button == 1)
        Remote_pack->rc.mode_selection = RIGHT_BUTTON_PRESS;
    else if (Remote_pack->rc.pause_button == 1)
        Remote_pack->rc.mode_selection = PAUSE_BUTTON_PRESS;
    else if (Remote_pack->rc.trigger_button == 1)
        Remote_pack->rc.mode_selection = TRIGGER_BUTTON_PRESS;
    else
        Remote_pack->rc.mode_selection = Remote_pack->rc.mode_selection;
}
