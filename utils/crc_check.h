#ifndef __CRC_CHECK_H
#define __CRC_CHECK_H

/* 包含头文件 ---------------------------------------------------------------*/
#include "stdint.h"

/* 帧头 CRC8 校验 (生成多项式 G(x)=x8+x5+x4+1) -----------------------------*/
unsigned char Get_CRC8_Check_Sum(unsigned char *pchMessage, unsigned int dwLength, unsigned char ucCRC8);
unsigned int  Verify_CRC8_Check_Sum(unsigned char *pchMessage, unsigned int dwLength);
void          Append_CRC8_Check_Sum(unsigned char *pchMessage, unsigned int dwLength);

/* 数据尾 CRC16 校验 --------------------------------------------------------*/
uint16_t Get_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength, uint16_t wCRC);
uint32_t Verify_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength);
void     Append_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength);

#endif
