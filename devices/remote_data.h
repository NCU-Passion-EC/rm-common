/********************************************************************************/
#ifndef __REMOTE_CONTROL_H
#define __REMOTE_CONTROL_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "stdint.h"

/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define DR16_RX_LEN 18         //一帧旧遥控器的数据包字节数
#define VT13_RX_LEN 21         //一帧新遥控器的数据包字节数

#define KEY_PRESSED_OFFSET_W     ((uint16_t)1 << 0)
#define KEY_PRESSED_OFFSET_S     ((uint16_t)1 << 1)
#define KEY_PRESSED_OFFSET_A     ((uint16_t)1 << 2)
#define KEY_PRESSED_OFFSET_D     ((uint16_t)1 << 3)
#define KEY_PRESSED_OFFSET_SHIFT ((uint16_t)1 << 4)
#define KEY_PRESSED_OFFSET_CTRL  ((uint16_t)1 << 5)
#define KEY_PRESSED_OFFSET_Q     ((uint16_t)1 << 6)
#define KEY_PRESSED_OFFSET_E     ((uint16_t)1 << 7)
#define KEY_PRESSED_OFFSET_R     ((uint16_t)1 << 8)
#define KEY_PRESSED_OFFSET_F     ((uint16_t)1 << 9)
#define KEY_PRESSED_OFFSET_G     ((uint16_t)1 << 10)
#define KEY_PRESSED_OFFSET_Z     ((uint16_t)1 << 11)
#define KEY_PRESSED_OFFSET_X     ((uint16_t)1 << 12)
#define KEY_PRESSED_OFFSET_C     ((uint16_t)1 << 13)
#define KEY_PRESSED_OFFSET_V     ((uint16_t)1 << 14)
#define KEY_PRESSED_OFFSET_B     ((uint16_t)1 << 15)

#define Left_Press          (Remote_Pack.mouse.press_l==1)
#define Left__NoPress       (Remote_Pack.mouse.press_l==0)
#define Right_Press         (Remote_Pack.mouse.press_r==1)
#define Right_NoPress       (Remote_Pack.mouse.press_r==0)

#define W_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_W)
#define S_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_S)
#define A_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_A)
#define D_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_D)

#define SHIFT_Press         (Remote_Pack.key.v & KEY_PRESSED_OFFSET_SHIFT)
#define CTRL_Press          (Remote_Pack.key.v & KEY_PRESSED_OFFSET_CTRL)

#define Q_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_Q)
#define E_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_E)
#define R_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_R)
#define F_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_F)
#define G_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_G)
#define Z_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_Z)
#define X_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_X)
#define C_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_C)
#define V_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_V)
#define B_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_B)

#define LEFT_BUTTON_PRESS      0
#define RIGHT_BUTTON_PRESS     1
#define PAUSE_BUTTON_PRESS     2
#define TRIGGER_BUTTON_PRESS   4

#define UNLOCK 	0x00U
#define LOCK 	0x01U
#define FILTER 	0x02U

#define    LEN_HEADER    5        //帧头长度
#define    LEN_CMDID     2        //命令码长度
#define    LEN_TAIL      2	      //帧尾CRC16

/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/

/*
   根据遥控器文档：
左摇杆：    右摇杆：
左右为ch2   左右为ch0
上下为ch3   上下为ch1

                         上 1684
左    中     右
364   1024   1684        中 1024

                         下  364
*/

/* 因为新旧遥控器区别不大，所以将数据放在同一个结构体里面 */
typedef struct
{
	struct
	{
		//通道原始值
		int16_t ch0;
		int16_t ch1;
		int16_t ch2;
		int16_t ch3;
		//标准化后的通道值，范围变为-1~+1
		float std_ch0;
		float std_ch1;
		float std_ch2;
		float std_ch3;

		/* 下面两段是新遥控器和旧遥控器区别所在 */
		// 旧遥控器
		uint8_t s1;		// 左上拨杆
		uint8_t s2;		// 右上拨杆

		// 新遥控器
		uint8_t switch_toggle;	// CNS开关
		uint8_t pause_button;	// 中间按钮
		uint8_t left_button;	// 左上按钮
		uint8_t right_button;	// 右上按钮
		int16_t dial_wheel;		// 左上拨轮
		uint8_t trigger_button;	// 右上扳机
		uint8_t mode_selection;	// 自行为新遥控器的三个按键做区分

	} __attribute__((packed)) rc;

	struct
	{
		int16_t x;			// 鼠标左右速度，左负
		int16_t y;			// 鼠标前后速度，后负
		int16_t z;			// 鼠标滚轮速度，后负
		uint8_t press_l;	// 鼠标左键
		uint8_t press_r;	// 鼠标右键
		uint8_t press_mid;	// 鼠标中键

		uint8_t new_press_w;
		uint8_t new_press_s;
		uint8_t new_press_a;
		uint8_t new_press_d;
		uint8_t new_press_shift;
		uint8_t new_press_ctrl;
		uint8_t new_press_q;
		uint8_t new_press_e;
		uint8_t new_press_r;
		uint8_t new_press_f;
		uint8_t new_press_g;
		uint8_t new_press_z;
		uint8_t new_press_x;
		uint8_t new_press_c;
		uint8_t new_press_v;
		uint8_t new_press_b;
	} __attribute__((packed))mouse;
	struct
	{
		uint16_t v;
	} __attribute__((packed)) key;

	uint16_t crc_16;

} __attribute__((packed)) Remote_Pack_t;	// 里面是遥控数据

typedef enum
{
	SW_UP=1,
	SW_MID=3,
	SW_DOWN=2,

}SW_OLD;//注意拨杆上中下对应132而不是123

typedef enum
{
	ST_LEFT=0,
	ST_MID=1,
	ST_RIGHT=2,

}ST_NEW;

typedef struct
{
	uint8_t  SOF;
	uint16_t DataLength;
	uint8_t  Seq;
	uint8_t  CRC8;

} __attribute__((packed))xFrameHeader;

typedef struct
{
	uint16_t	   cmdID;                   //命令码ID
	xFrameHeader   frame_header; 		  	//帧头0xFF
	int16_t 	   angle_yaw;     			//yaw angle
	int16_t 	   angle_pit;     			//pitch angle
    int16_t 	   angle_rol;     			//pitch angle
    uint8_t 	   state_flag;     			//当前状态
	uint8_t        move_flag;
	int16_t 	   distance;     			//目标距离

	int32_t	 	   last_joints_value[5];
	int32_t		   joints_value[5];
	uint8_t 	   state;

	uint8_t 	   rx[30];

	uint8_t        new_rc_data[21];

	Remote_Pack_t  mousekey_struct;
	uint8_t 	   mousekey[12];
	uint8_t 	   frame_tail; 	  	  //帧尾0xFE

}VT13_Rx_Struct;	// 图传接收到的数据包存进这个结构体再解码成遥控数据

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
extern void DR16_Conversion(uint8_t *remote_buf, Remote_Pack_t *Remote_pack);
extern void VT13_Conversion(uint8_t *buff, VT13_Rx_Struct *Customization, uint8_t rxdata_len, Remote_Pack_t *Remote_pack);

#endif
