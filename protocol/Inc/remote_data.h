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

/* 常用的几个按键快捷判断。注意它们读的是全局 Remote_Pack，只能在本模块可见处使用；
 * 其余键直接拿 Remote_Pack.key.v 与上面的 KEY_PRESSED_OFFSET_* 位与即可。 */
#define W_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_W)
#define A_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_A)

#define LEFT_BUTTON_PRESS      0
#define RIGHT_BUTTON_PRESS     1
#define PAUSE_BUTTON_PRESS     2
#define TRIGGER_BUTTON_PRESS   4

#define    LEN_HEADER    5        //帧头长度
#define    LEN_CMDID     2        //命令码长度
#define    LEN_TAIL      2	      //帧尾CRC16

/* 图传链路命令码 -------------------------------------------------------------
 * 出处：《RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0》1.4.1 节、表 1-5
 *
 *   0x0310  机器人 -> 图传链路 -> 自定义终端   数据段 300 字节   频率上限 50Hz   下行
 *   0x0311  自定义终端 -> 图传链路 -> 机器人   数据段  60 字节   频率上限 75Hz   上行
 *
 * 关键点（务必留意）：
 *   1) 协议对这两条命令的**数据段内部字段不做任何定义**，内容完全由参赛队自行约定。
 *      所以本模块只负责「原样搬运 + 长度校验」，绝不猜测语义，避免把垃圾数据写进业务字段。
 *   2) 0x0310 是机器人自己发出去的下行数据，机器人侧正常情况下**收不到**，
 *      解包时会识别出来并整帧跳过，不会打乱后续帧的定位。
 *   3) 0x0310 一整帧有 5+2+300+2 = 309 字节，超过 uint8_t 上限，
 *      所以 VT13_Conversion() 的接收长度参数必须是 uint16_t。
 */
#define IMAGE_LINK_CMD_CUSTOM_DATA   0x0310U   //机器人发给自定义终端的数据（下行）
#define IMAGE_LINK_CMD_CUSTOM_CTRL   0x0311U   //自定义终端发给机器人的自定义指令（上行）
#define IMAGE_LINK_CUSTOM_DATA_LEN   300U      //0x0310 数据段长度
#define IMAGE_LINK_CUSTOM_CTRL_LEN   60U       //0x0311 数据段长度

/* BSP 侧 DMA 接收缓冲建议长度 ------------------------------------------------
 * 图传串口跑 921600，一个「空闲中断」周期里完全可能连着收进好几帧，
 * 比如 0x0311(69B) + 遥控帧(21B) + 0x0310(309B) 一起进来。
 * 缓冲至少要能装下最长的一帧（0x0310 整帧 309 字节），再留点余量，512 够用又不浪费。
 *
 * 注意：别拿 VT13_RX_LEN(21) 当缓冲长度。21 字节只够装一个遥控帧，
 * 0x0311 / 0x0310 会被 DMA 直接切碎，解包层再正确也拼不回来。
 */
#define VT13_RX_BUF_LEN   512U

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

/* 图传链路 0x0311 数据段里的鼠标键盘（解码后的语义字段）
 * 与遥控器自带的那套 mouse/key 是**两路独立输入**，所以单独用一个类型，
 * 不能塞进 Remote_Pack_t 里递归自己。 */
typedef struct
{
	int16_t  x;			// 鼠标左右速度
	int16_t  y;			// 鼠标前后速度
	int16_t  z;			// 鼠标滚轮速度
	uint8_t  press_l;	// 鼠标左键
	uint8_t  press_r;	// 鼠标右键
	uint16_t key;		// 键盘 16 位位图，含义同 KEY_PRESSED_OFFSET_*

} __attribute__((packed)) MouseKey_t;

/* 新旧遥控器 + 图传链路自定义终端，所有输入统一收在这一张表里。
 * 上层只跟 Remote_Pack_t 打交道，换遥控器/换终端都不用改业务代码。
 * 解包函数按来源往对应字段里填：
 *   DR16_Conversion()          -> rc / mouse / key          （旧遥控器，串口）
 *   VT13_Conversion()          -> rc / mouse / key          （新遥控器，图传 0xA9 0x53 帧）
 *                                custom_ctrl                （自定义终端，图传 0x0311 帧，原样）
 *   VT13_CustomCtrl_Decode()   -> joints / ctrl_mousekey    （把 custom_ctrl 按约定格式解开）
 */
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
		// 旧遥控器：2 bit 档位，取值 上=1 / 下=2 / 中=3（注意不是 123 顺序）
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

	/* ================= 图传链路 0x0311 自定义终端控制信息 =================
	 * 全部收在本结构体内，业务代码不需要再碰别的结构体。 */

	/* 原始数据段，60 字节一个字节都不改。协议对这段内容不做定义，
	 * 想怎么看自己看；想按约定格式取值就调 VT13_CustomCtrl_Decode()。 */
	struct
	{
		uint8_t  data[IMAGE_LINK_CUSTOM_CTRL_LEN];	//最近一帧 0x0311 的数据段原文
		uint16_t len;								//该帧帧头声明的数据段长度（正常 60）
		uint32_t cnt;								//累计解包成功的帧数，可用于判链路存活

	} __attribute__((packed)) custom_ctrl;

	/* VT13_CustomCtrl_Decode() 的解析结果 */
	struct
	{
		int32_t  last_value[5];		//上一帧关节值，算速度/加速度用
		int32_t  value[5];			//本帧关节值
		uint8_t  state;				//自定义终端上报的状态字

	} __attribute__((packed)) joints;

	MouseKey_t ctrl_mousekey;		//自定义终端的鼠标键盘

	uint16_t crc_16;

} __attribute__((packed)) Remote_Pack_t;	// 里面是遥控数据

/* 旧遥控器 s1/s2 的三档位置。注意上中下对应 1/3/2，不是 1/2/3。 */
typedef enum
{
	SW_UP=1,
	SW_MID=3,
	SW_DOWN=2,

}SW_OLD;

/* 新遥控器 CNS 开关的三档位置，rc.switch_toggle 取这个值。
 * mode_manager.c 里按它切模式，别删。 */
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

/* 图传解包过程的**内部中间态**。
 * 注意：解包结果全部落在 Remote_Pack_t 里，业务代码不要读这个结构体，
 * 它存在的唯一原因是 VT13_Conversion() 需要一个跨调用保留状态的载体。
 * 三个字段都只是「最近一次看到的帧」的留档，方便抓包时对照，不参与任何逻辑。 */
typedef struct
{
	uint16_t	   cmdID;					//最近一次校验通过的裁判系统帧命令码
	xFrameHeader   frame_header;			//该帧的帧头原文
	uint8_t        new_rc_data[21];			//最近一帧 VT13 遥控帧的原始 21 字节

}VT13_Rx_Struct;

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
extern void DR16_Conversion(uint8_t *remote_buf, Remote_Pack_t *Remote_pack);

/**
 * @brief  图传链路数据解包入口（可一次喂一段混合字节流）
 * @param  buff          接收缓冲首地址
 * @param  Internal      解包中间态（只需定义一次、长期存在，业务不要读）
 * @param  rxdata_len    本次实际收到的字节数
 *                       —— 必须用 uint16_t：0x0310 一整帧 309 字节，uint8_t 装不下
 * @param  Remote_pack   解包结果全部写这里
 * @note   内部按「帧头 + 帧长」逐帧推进，能同时处理：
 *           · 0xA9 0x53  VT13 遥控帧，定长 21 字节（无命令码）-> 写 rc / mouse / key
 *           · 0xA5      裁判系统帧，变长，靠帧头里的 DataLength 算整帧
 *                       其中 0x0311 写 custom_ctrl（原样搬运），0x0310 只跳过
 *         两类帧可以任意交错，各自按自己的长度跳过，互不干扰。
 */
extern void VT13_Conversion(uint8_t *buff, VT13_Rx_Struct *Internal, uint16_t rxdata_len, Remote_Pack_t *Remote_pack);

/**
 * @brief  把 0x0311 的 60 字节原始载荷，按本工程约定的格式解析成业务字段
 * @param  ctrl          指向 Remote_pack->custom_ctrl.data[0]
 * @param  Remote_pack   解析结果写进 joints.value[] / joints.state / ctrl_mousekey
 * @note   约定的字段布局（小端）：
 *
 *           偏移   长度   含义
 *              0     20   5 个 int32 关节值，依次对应 joints.value[0..4]
 *             20      1   joints.state
 *             21      2   ctrl_mousekey.x (int16)
 *             23      2   ctrl_mousekey.y (int16)
 *             25      2   ctrl_mousekey.z (int16)
 *             27      1   ctrl_mousekey.press_l
 *             28      1   ctrl_mousekey.press_r
 *             29      2   ctrl_mousekey.key (uint16)
 *             31     29   保留
 *
 *         协议本身不定义这 60 字节的内容，上面的布局是本工程与自定义终端之间的约定，
 *         PC 侧必须按同一份布局组包。
 *         想改格式，只改这个函数 + 同步 PC 侧即可，
 *         VT13_Conversion() 的搬运逻辑完全不受影响。
 */
extern void VT13_CustomCtrl_Decode(const uint8_t *ctrl, Remote_Pack_t *Remote_pack);

#endif
