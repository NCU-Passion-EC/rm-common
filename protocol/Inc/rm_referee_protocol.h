/**
  ******************************************************************************
  * @file    rm_referee_protocol.h
  * @brief   RoboMaster 2027 机甲大师高校系列赛 通信协议（V1.0.0 / 2026-10-29）
  *          串口协议部分完整实现
  * @note    1) 本文档对应《RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0》第 1 章「串口协议」
  *            以及附录一（CRC 示例）、附录二（ID 编号）。
  *          2) 第 2 章「自定义终端协议」为 MQTT + Protobuf v3，不是定长二进制帧，
  *             在 MCU 侧没有对应的结构体；它最终仍然落到本文件的 0x0310 / 0x0311 两条命令上，
  *             二者已在本文件中完整实现（见 RM_Robot_Custom_Data_t / RM_Custom_Control_t）。
  *          3) 所有多字节字段均为【小端序】；本文件依赖 #pragma pack(1)，可直接在 Cortex-M 上使用。
  *          4) 每个结构体后面标注了文档表号与数据段长度，配套 .c 文件中有编译期长度断言，
  *             结构体尺寸与协议不符会直接编译报错。
  ******************************************************************************
  * @attention
  *   串口参数（表 1-1）：
  *     - 电源管理模块 <-> 机器人 ：115200 8N1
  *     - 图传发送端     <-> 机器人 ：921600 8N1
  *   帧格式（表 1-2）：
  *     | frame_header(5B) | cmd_id(2B) | data(nB) | frame_tail(2B, CRC16) |
  *     frame_header = SOF(0xA5) + data_length(2B) + seq(1B) + CRC8(1B)
  *     data_length 只统计 data 段长度，不含帧头与帧尾。
  *     CRC8  校验范围：frame_header 前 4 字节，结果放在第 5 字节
  *     CRC16 校验范围：从 SOF 到 data 末尾，结果放在最末 2 字节（低字节在前）
  ******************************************************************************
  */

#ifndef RM_REFEREE_PROTOCOL_H
#define RM_REFEREE_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>

/*==============================================================================
 *                              一、常量与宏定义
 *============================================================================*/

/** @brief 数据帧起始字节（表 1-4） */
#define RM_SOF                      0xA5U

/** @brief 帧头长度：SOF(1) + data_length(2) + seq(1) + CRC8(1) */
#define RM_HEADER_LEN               5U
/** @brief 命令码长度 */
#define RM_CMD_ID_LEN               2U
/** @brief 帧尾 CRC16 长度 */
#define RM_TAIL_LEN                 2U
/** @brief 不含数据段的最小帧长 = 5 + 2 + 2 */
#define RM_MIN_FRAME_LEN            (RM_HEADER_LEN + RM_CMD_ID_LEN + RM_TAIL_LEN)

/** @brief 单帧数据段的最大长度（0x0310 = 300 字节，全协议最大） */
#define RM_MAX_DATA_LEN             300U
/** @brief 单帧最大总长度 = 300 + 9 */
#define RM_MAX_FRAME_LEN            (RM_MAX_DATA_LEN + RM_MIN_FRAME_LEN)

/** @brief 0x0301 机器人交互数据的内容数据段（user_data）最大长度
 *  说明：0x0301 整包不超过 127 字节，减去 frame_header(5)+cmd_id(2)+frame_tail(2)=9，
 *        再减去数据段头(6)，内容数据段最大为 127-9-6 = 112 字节（文档原话）。 */
#define RM_INTERACTION_USER_DATA_MAX  112U

/** @brief 0x0310 机器人发给自定义终端的数据长度 */
#define RM_CUSTOM_DATA_2_LEN        300U
/** @brief 0x0311 自定义终端发给机器人的数据长度 */
#define RM_CUSTOM_DATA_LEN          60U

/** @brief 打包宏：保证结构体按字节紧凑排列，与协议内存布局一致 */
#if defined(__CC_ARM)
  #define RM_PACKED                 __packed
#elif defined(__ICCARM__)
  #define RM_PACKED                 __packed
#else
  #define RM_PACKED                 __attribute__((packed))
#endif

#ifdef __cplusplus
  #define RM_STATIC_ASSERT(expr, msg) static_assert(expr, msg)
#elif defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
  #define RM_STATIC_ASSERT(expr, msg) _Static_assert(expr, msg)
#else
  #define RM_SA_CAT_(a, b)            a##b
  #define RM_SA_CAT(a, b)             RM_SA_CAT_(a, b)
  #define RM_STATIC_ASSERT(expr, msg) typedef char RM_SA_CAT(rm_sa_line_, __LINE__)[(expr) ? 1 : -1]
#endif

/*==============================================================================
 *                              二、命令码定义（表 1-5）
 *============================================================================*/

/** @brief 命令码（每一帧的 cmd_id） */
#define RM_CMD_GAME_STATUS              0x0001U  /* 比赛状态数据，1Hz，11B */
#define RM_CMD_GAME_RESULT              0x0002U  /* 比赛结果数据，触发式，1B */
#define RM_CMD_GAME_ROBOT_HP            0x0003U  /* 机器人血量数据，3Hz，24B */
#define RM_CMD_EVENT_DATA               0x0101U  /* 场地事件数据，1Hz，8B */
#define RM_CMD_REFEREE_WARNING          0x0104U  /* 裁判警告数据，1Hz/触发，3B */
#define RM_CMD_DART_INFO                0x0105U  /* 飞镖发射相关数据，1Hz，3B */
#define RM_CMD_ROBOT_STATUS             0x0201U  /* 机器人性能体系数据，10Hz，17B */
#define RM_CMD_POWER_HEAT_DATA          0x0202U  /* 缓冲能量与射击热量，10Hz，14B */
#define RM_CMD_ROBOT_POS                0x0203U  /* 机器人位置数据，1Hz，12B */
#define RM_CMD_BUFF                     0x0204U  /* 机器人增益数据，3Hz，7B */
#define RM_CMD_HURT_DATA                0x0206U  /* 伤害状态数据，触发，7B */
#define RM_CMD_SHOOT_DATA               0x0207U  /* 实时射击数据，触发，7B */
#define RM_CMD_PROJECTILE_ALLOWANCE     0x0208U  /* 允许发弹量与剩余金币，10Hz，8B */
#define RM_CMD_RFID_STATUS              0x0209U  /* RFID 模块状态，3Hz，6B */
#define RM_CMD_DART_CLIENT_CMD          0x020AU  /* 飞镖选手端指令，3Hz，6B */
#define RM_CMD_GROUND_ROBOT_POSITION    0x020BU  /* 地面机器人位置，1Hz，40B */
#define RM_CMD_RADAR_MARK_DATA          0x020CU  /* 雷达标记进度，1Hz，2B */
#define RM_CMD_SENTRY_INFO              0x020DU  /* 哨兵自主决策信息同步，1Hz，14B */
#define RM_CMD_RADAR_INFO               0x020EU  /* 雷达自主决策信息同步，1Hz，8B */
#define RM_CMD_ROBOT_INTERACTION        0x0301U  /* 机器人交互数据，上限30Hz，6+x(<=112)B */
#define RM_CMD_MAP_COMMAND              0x0303U  /* 选手端小地图交互，触发，12B */
#define RM_CMD_MAP_ROBOT_DATA           0x0305U  /* 选手端接收雷达数据，上限5Hz，48B */
#define RM_CMD_MAP_DATA                 0x0307U  /* 选手端接收路径数据，上限1Hz，105B */
#define RM_CMD_CUSTOM_INFO              0x0308U  /* 机器人->选手端自定义消息，上限3Hz，34B */
#define RM_CMD_ROBOT_CUSTOM_DATA        0x0310U  /* 机器人->自定义终端，上限50Hz，300B */
#define RM_CMD_CUSTOM_CONTROL           0x0311U  /* 自定义终端->机器人，上限75Hz，60B */
#define RM_CMD_RADAR_ROBOT_POSITION     0x0A01U  /* 对方机器人坐标，10Hz，24B */
#define RM_CMD_RADAR_ROBOT_HP           0x0A02U  /* 对方机器人血量，10Hz，12B */
#define RM_CMD_RADAR_ROBOT_PROJECTILE   0x0A03U  /* 对方机器人发弹量，10Hz，10B */
#define RM_CMD_RADAR_GLOBAL_INFO        0x0A04U  /* 对方宏观状态，10Hz，12B */
#define RM_CMD_RADAR_ROBOT_BUFF         0x0A05U  /* 对方增益效果，10Hz，47B */
#define RM_CMD_RADAR_KEY                0x0A06U  /* 对方干扰波密钥，10Hz，6B */

/** @brief 0x0301 的子内容 ID（数据段头的第一个字段） */
#define RM_SUBCMD_ROBOT_TO_ROBOT_MIN    0x0200U  /* 0x0200~0x02FF：机器人之间通信 */
#define RM_SUBCMD_ROBOT_TO_ROBOT_MAX    0x02FFU
#define RM_SUBCMD_DELETE_LAYER          0x0100U  /* 选手端删除图层，2B */
#define RM_SUBCMD_DRAW_1                0x0101U  /* 绘制 1 个图形，15B */
#define RM_SUBCMD_DRAW_2                0x0102U  /* 绘制 2 个图形，30B */
#define RM_SUBCMD_DRAW_5                0x0103U  /* 绘制 5 个图形，75B */
#define RM_SUBCMD_DRAW_7                0x0104U  /* 绘制 7 个图形，105B */
#define RM_SUBCMD_DRAW_CHAR             0x0110U  /* 绘制字符图形，45B */
#define RM_SUBCMD_SENTRY_DECISION       0x0120U  /* 哨兵自主决策指令，4B */
#define RM_SUBCMD_RADAR_DECISION        0x0121U  /* 雷达自主决策指令，13B */

/** @brief 机器人 ID（附录二） */
#define RM_ROBOT_ID_RED_HERO            1U
#define RM_ROBOT_ID_RED_INFANTRY_3      3U
#define RM_ROBOT_ID_RED_INFANTRY_4      4U
#define RM_ROBOT_ID_RED_INFANTRY_5      5U
#define RM_ROBOT_ID_RED_AERIAL          6U
#define RM_ROBOT_ID_RED_SENTRY          7U
#define RM_ROBOT_ID_RED_DART            8U
#define RM_ROBOT_ID_RED_RADAR           9U
#define RM_ROBOT_ID_RED_BASE            10U
#define RM_ROBOT_ID_RED_OUTPOST         11U
#define RM_ROBOT_ID_BLUE_HERO           101U
#define RM_ROBOT_ID_BLUE_INFANTRY_3     103U
#define RM_ROBOT_ID_BLUE_INFANTRY_4     104U
#define RM_ROBOT_ID_BLUE_INFANTRY_5     105U
#define RM_ROBOT_ID_BLUE_AERIAL         106U
#define RM_ROBOT_ID_BLUE_SENTRY         107U
#define RM_ROBOT_ID_BLUE_DART           108U
#define RM_ROBOT_ID_BLUE_RADAR          109U
#define RM_ROBOT_ID_BLUE_BASE           110U
#define RM_ROBOT_ID_BLUE_OUTPOST        111U

/** @brief 选手端 ID（附录二） */
#define RM_CLIENT_ID_RED_HERO           0x0101U
#define RM_CLIENT_ID_RED_INFANTRY_3     0x0103U
#define RM_CLIENT_ID_RED_INFANTRY_4     0x0104U
#define RM_CLIENT_ID_RED_INFANTRY_5     0x0105U
#define RM_CLIENT_ID_RED_AERIAL         0x0106U
#define RM_CLIENT_ID_BLUE_HERO          0x0165U
#define RM_CLIENT_ID_BLUE_INFANTRY_3    0x0167U
#define RM_CLIENT_ID_BLUE_INFANTRY_4    0x0168U
#define RM_CLIENT_ID_BLUE_INFANTRY_5    0x0169U
#define RM_CLIENT_ID_BLUE_AERIAL        0x016AU
#define RM_CLIENT_ID_SERVER             0x8080U  /* 裁判系统服务器（哨兵/雷达自主决策） */

/*==============================================================================
 *                          三、CRC8 / CRC16 校验接口
 *============================================================================*/

/**
 * @brief  计算 CRC8（多项式 G(x)=x^8+x^5+x^4+1，反射实现，初值 0xFF）
 * @param  data 数据首地址
 * @param  len  数据长度
 * @retval 计算得到的 CRC8
 */
uint8_t  RM_CRC8_Get(const uint8_t *data, uint32_t len);

/**
 * @brief  校验 CRC8（帧头 5 字节：前 4 字节参与计算，第 5 字节为校验值）
 * @param  frame 帧头首地址（至少 5 字节）
 * @retval 1：校验通过；0：失败
 */
uint8_t  RM_CRC8_Verify(const uint8_t *frame);

/**
 * @brief  在缓冲区末尾追加 CRC8（len 包含校验字节本身）
 * @param  frame 缓冲区首地址
 * @param  len   缓冲区总长度（含末尾 1 字节校验位）
 */
void     RM_CRC8_Append(uint8_t *frame, uint32_t len);

/**
 * @brief  计算 CRC16（多项式 0x1021，反射实现，初值 0xFFFF）
 * @param  data 数据首地址
 * @param  len  数据长度
 * @retval 计算得到的 CRC16
 */
uint16_t RM_CRC16_Get(const uint8_t *data, uint32_t len);

/**
 * @brief  校验 CRC16（整帧：len-2 字节参与计算，末 2 字节为校验值，低字节在前）
 * @param  frame 整帧首地址
 * @param  len   整帧长度（含末尾 2 字节校验位）
 * @retval 1：校验通过；0：失败
 */
uint8_t  RM_CRC16_Verify(const uint8_t *frame, uint32_t len);

/**
 * @brief  在缓冲区末尾追加 CRC16
 * @param  frame 缓冲区首地址
 * @param  len   缓冲区总长度（含末尾 2 字节校验位）
 */
void     RM_CRC16_Append(uint8_t *frame, uint32_t len);

/*==============================================================================
 *                        四、帧打包与流式解析
 *============================================================================*/

/**
 * @brief  打包一帧完整的裁判系统数据帧
 * @param  out       输出缓冲区
 * @param  out_size  输出缓冲区容量，需 >= data_len + 9
 * @param  cmd_id    命令码
 * @param  data      数据段首地址，可为 NULL（data_len 为 0 时）
 * @param  data_len  数据段长度
 * @param  seq       包序号，可填 0
 * @retval 打包后的整帧长度；0 表示参数非法或缓冲区不足
 * @note   内部会自动填充 SOF、data_length、CRC8、CRC16。
 */
uint16_t RM_Frame_Pack(uint8_t       *out,
                       uint16_t       out_size,
                       uint16_t       cmd_id,
                       const void    *data,
                       uint16_t       data_len,
                       uint8_t        seq);

/** @brief 帧解析回调：从字节流中解析出一个校验通过的帧时被调用 */
typedef void (*RM_Frame_Handler_t)(void          *user,
                                   uint16_t       cmd_id,
                                   const uint8_t *data,
                                   uint16_t       data_len);

/** @brief 解析器缓冲区大小，需 >= 单帧最大长度(309)，留一帧余量用于残帧拼接 */
#ifndef RM_PARSER_BUF_SIZE
  #define RM_PARSER_BUF_SIZE      512U
#endif

/** @brief 串口流式解析器：把每包 DMA/中断收到的数据丢进来，自动拼帧 */
typedef struct
{
    uint8_t  buf[RM_PARSER_BUF_SIZE];
    uint16_t len;           /**< 缓冲区中尚未消费的字节数 */
    uint32_t frame_ok_cnt;  /**< 累计解析成功的帧数 */
    uint32_t crc_err_cnt;   /**< 累计 CRC 校验失败次数 */
    uint32_t drop_cnt;      /**< 累计因缓冲区溢出丢弃的字节数 */
} RM_Parser_t;

/** @brief 初始化解析器 */
void RM_Parser_Init(RM_Parser_t *parser);

/**
 * @brief  向解析器送入一段数据，内部完成拼帧、CRC8/CRC16 校验与分发
 * @param  parser 解析器
 * @param  data   本次收到的数据
 * @param  len    本次收到的字节数
 * @param  cb     每解析出一个合法帧调用一次，可为 NULL（只统计不处理）
 * @param  user   回调透传参数
 * @retval 本次新解析出的合法帧数量
 */
uint16_t RM_Parser_Push(RM_Parser_t       *parser,
                        const uint8_t     *data,
                        uint16_t           len,
                        RM_Frame_Handler_t cb,
                        void              *user);

/*==============================================================================
 *                        五、各命令码数据段结构体
 *   命名与文档 typedef 保持一致（加 RM_ 前缀），字段注释给出字节偏移、单位、取值范围。
 *============================================================================*/

/*------------------------------- 0x0001 表 1-6 ------------------------------*/
/**
 * @brief 比赛状态数据，固定 1Hz 发送，数据段 11 字节
 */
typedef struct RM_PACKED
{
    uint8_t  game_type     : 4;   /**< 0  bit0-3  比赛类型：
                                       1 RMUC 超级对抗赛；2 高校单项赛；
                                       3 ICRA 人工智能挑战赛；4 RMUL 3V3；5 RMUL 步兵对抗 */
    uint8_t  game_progress : 4;   /**< 0  bit4-7  当前比赛阶段：
                                       0 未开始；1 准备阶段；2 十五秒自检；3 五秒倒计时；
                                       4 比赛中；5 比赛结算中 */
    uint16_t stage_remain_time;   /**< 1  当前阶段剩余时间，单位：秒 */
    uint64_t sync_time_stamp;     /**< 3  UNIX 时间戳，连接 NTP 服务器后生效 */
} RM_Game_Status_t;               /* sizeof = 11 */

/*------------------------------- 0x0002 表 1-7 ------------------------------*/
/**
 * @brief 比赛结果数据，比赛结束触发发送，数据段 1 字节
 */
typedef struct RM_PACKED
{
    uint8_t winner;               /**< 0  0 平局；1 红方胜利；2 蓝方胜利 */
} RM_Game_Result_t;               /* sizeof = 1 */

/*------------------------------- 0x0003 表 1-8 ------------------------------*/
/**
 * @brief 机器人血量数据，固定 3Hz 发送，数据段 24 字节
 * @note  未上场或被罚下的机器人血量按 0 处理。
 */
typedef struct RM_PACKED
{
    uint16_t ally_1_robot_HP;         /**< 0  己方 1 号（重装）血量 */
    uint16_t reserved_1;              /**< 2  保留位 */
    uint16_t ally_3_robot_HP;         /**< 4  己方 3 号步兵血量 */
    uint16_t ally_4_robot_HP;         /**< 6  己方 4 号步兵血量 */
    int16_t  damage_difference;       /**< 8  己方全队总伤害 - 对方全队总伤害 */
    uint16_t ally_7_robot_HP;         /**< 10 己方 7 号哨兵血量 */
    uint16_t outpost_R_HP;            /**< 12 R 前哨血量 */
    uint16_t ally_base_HP;            /**< 14 己方基地血量 */
    uint16_t outpost_B_HP;            /**< 16 B 前哨血量 */
    uint16_t enemy_base_HP;           /**< 18 对方基地血量 */
    uint16_t ally_control_degree;     /**< 20 己方累计控制度 */
    uint16_t enemy_control_degree;    /**< 22 对方累计控制度 */
} RM_Game_Robot_HP_t;                 /* sizeof = 24 */

/*------------------------------- 0x0101 表 1-9 ------------------------------*/
/**
 * @brief 场地事件数据，固定 1Hz 发送，数据段 8 字节
 * @note  event_data / event_data_2 的位定义见文档表 1-9，可用 RM_Bits_Get() 取值。
 *        常用位：
 *        event_data   bit0      己方补给区激活：0 未激活 / 1 己方激活
 *                     bit1-2    己方小能量机关：0 未激活 / 1 已激活 / 2 正在激活
 *                     bit3-4    己方大能量机关：同上
 *                     bit5-7    R 堡垒增益点：0 未激活 / 1 己方 / 2 对方 / 3 双方 / 4 非己方阵地
 *                     bit8-10   B 堡垒增益点：同上
 *                     bit11-13  R 基地增益点：同上
 *                     bit14-16  B 基地增益点：同上
 *                     bit17     己方制高点：0 未激活 / 1 己方激活
 *                     bit18-19  R 中央高地：0 未激活 / 1 己方 / 2 对方
 *                     bit20-21  B 中央高地：同上
 *                     bit22-24  R 前哨增益点：0/1/2/3/4
 *                     bit25-27  B 前哨增益点：0/1/2/3/4
 *                     bit28-29  R 前哨阵地控制状态：0 完全控制 / 1 临时控制 / 2 未控制
 *                     bit30-31  B 前哨阵地控制状态：同上
 *        event_data_2 bit0-1   R 基地阵地控制状态：0 完全控制 / 1 临时控制 / 2 未控制
 *                     bit2-3   B 基地阵地控制状态：同上
 *                     bit4-12  对方飞镖最后一次击中己方前哨/基地的时间，单位秒，0~420
 *                     bit13-15 该次击中的目标：0 默认 / 1 R 前哨 / 2 基地固定 /
 *                              3 基地随机固定 / 4 基地随机移动 / 5 基地末端移动 / 6 B 前哨
 *                     bit16-17 R 高地控制区激活（仅 RMUL）
 *                     bit18-19 R 高地控制区控制（仅 RMUL）
 *                     bit20-21 B 高地控制区激活（仅 RMUL）
 *                     bit22-23 B 高地控制区控制（仅 RMUL）
 *                     bit24-25 中央控制区激活（仅 RMUL）
 *                     bit26-27 中央控制区控制（仅 RMUL）
 */
typedef struct RM_PACKED
{
    uint32_t event_data;          /**< 0  场地事件位域 1 */
    uint32_t event_data_2;        /**< 4  场地事件位域 2 */
} RM_Event_Data_t;                /* sizeof = 8 */

/*------------------------------- 0x0104 表 1-10 -----------------------------*/
/**
 * @brief 裁判警告数据，己方被判罚时触发，其余时间 1Hz，数据段 3 字节
 */
typedef struct RM_PACKED
{
    uint8_t level;                /**< 0  判罚等级：1 双方黄牌 / 2 黄牌 / 3 红牌 / 4 判负 */
    uint8_t offending_robot_id;   /**< 1  违规机器人 ID（红 1 为 1，蓝 1 为 101），判负时为 0 */
    uint8_t count;                /**< 2  该机器人对应判罚等级的违规次数，开局为 0 */
} RM_Referee_Warning_t;           /* sizeof = 3 */

/*------------------------------- 0x0105 表 1-11 -----------------------------*/
/**
 * @brief 飞镖发射相关数据，固定 1Hz 发送，数据段 3 字节
 * @note  dart_info 位定义：
 *        bit0-2   最近一次己方飞镖击中的目标：0 默认 / 1 R 前哨 / 2 基地固定 /
 *                 3 基地随机固定 / 4 基地随机移动 / 5 基地末端移动 / 6 B 前哨
 *        bit3-5   对方累计被击中次数，0~4
 *        bit6-8   飞镖此时选定的击打目标：0 未选定或前哨 / 1 基地固定 / 2 基地随机固定 /
 *                 3 基地随机移动 / 4 基地末端移动
 *        bit9-15  保留
 */
typedef struct RM_PACKED
{
    uint8_t  dart_remaining_time; /**< 0  己方飞镖发射剩余时间，单位：秒 */
    uint16_t dart_info;           /**< 1  飞镖状态位域 */
} RM_Dart_Info_t;                 /* sizeof = 3 */

/*------------------------------- 0x0201 表 1-12 -----------------------------*/
/**
 * @brief 机器人性能体系数据，主控模块以 10Hz 发送，数据段 17 字节
 */
typedef struct RM_PACKED
{
    uint8_t  robot_id;                          /**< 0  本机器人 ID */
    uint8_t  robot_level;                       /**< 1  机器人等级 */
    uint16_t current_HP;                        /**< 2  当前血量 */
    uint16_t maximum_HP;                        /**< 4  血量上限 */
    uint16_t shooter_barrel_cooling_value;      /**< 6  射击热量每秒冷却值 */
    uint16_t shooter_barrel_heat_limit;         /**< 8  射击热量上限 */
    uint16_t chassis_power_limit;               /**< 10 底盘功率上限 */
    float    bullet_speed_limit;                /**< 12 射击初速度上限，单位 m/s */
    uint8_t  power_management_gimbal_output  : 1; /**< 16 bit0 gimbal 口：0 无输出 / 1 24V 输出 */
    uint8_t  power_management_chassis_output : 1; /**< 16 bit1 chassis 口 */
    uint8_t  power_management_shooter_output : 1; /**< 16 bit2 shooter 口 */
} RM_Robot_Status_t;                             /* sizeof = 17 */

/*------------------------------- 0x0202 表 1-13 -----------------------------*/
/**
 * @brief 实时底盘缓冲能量与射击热量数据，固定 10Hz 发送，数据段 14 字节
 */
typedef struct RM_PACKED
{
    uint16_t reserved_1;                    /**< 0  保留位 */
    uint16_t reserved_2;                    /**< 2  保留位 */
    float    reserved_3;                    /**< 4  保留位 */
    uint16_t buffer_energy;                 /**< 8  缓冲能量，单位：J */
    uint16_t shooter_17mm_barrel_heat;      /**< 10 17mm 发射机构射击热量 */
    uint16_t shooter_42mm_barrel_heat;      /**< 12 42mm 发射机构射击热量 */
} RM_Power_Heat_Data_t;                     /* sizeof = 14 */

/*------------------------------- 0x0203 表 1-14 -----------------------------*/
/**
 * @brief 机器人位置数据，固定 1Hz 发送，数据段 12 字节
 */
typedef struct RM_PACKED
{
    float x;        /**< 0  位置 x 坐标，单位：m */
    float y;        /**< 4  位置 y 坐标，单位：m */
    float angle;    /**< 8  测速模块朝向，单位：度，正北为 0 度 */
} RM_Robot_Pos_t;   /* sizeof = 12 */

/*------------------------------- 0x0204 表 1-15 -----------------------------*/
/**
 * @brief 机器人增益数据，固定 3Hz 发送，数据段 7 字节
 */
typedef struct RM_PACKED
{
    uint8_t  recovery_buff;       /**< 0  回血增益，百分比（10 表示每秒恢复上限的 10%） */
    uint16_t cooling_buff;        /**< 1  射击热量冷却增益，直接值（x 表示冷却增加 x/s） */
    uint8_t  defence_buff;        /**< 3  防御增益，百分比（50 表示 50%） */
    uint8_t  vulnerability_buff;  /**< 4  负防御增益，百分比（30 表示 -30%） */
    uint16_t attack_buff;         /**< 5  攻击增益，百分比（50 表示 50%） */
} RM_Buff_t;                      /* sizeof = 7 */

/*------------------------------- 0x0206 表 1-16 -----------------------------*/
/**
 * @brief 伤害状态数据，伤害发生后即时发送，数据段 7 字节
 * @note  hit_position 坐标系：以装甲模块检测面左下角为原点，水平向右为 x 正方向，
 *        竖直向上为 y 正方向，单位 mm。
 */
typedef struct RM_PACKED
{
    uint8_t  armor_id            : 4; /**< 0  bit0-3 扣血来自哪个装甲/测速模块的 ID，其他原因为 0 */
    uint8_t  HP_deduction_reason : 4; /**< 0  bit4-7 扣血原因：0 弹丸攻击 / 1 装甲离线 /
                                           2 超级电容离线 / 5 装甲受到撞击 */
    uint16_t hit_sequence;            /**< 1  命中事件序号，每发命中递增 1 */
    int16_t  hit_position_x;          /**< 3  命中位置 x 坐标，单位 mm */
    int16_t  hit_position_y;          /**< 5  命中位置 y 坐标，单位 mm */
} RM_Hurt_Data_t;                     /* sizeof = 7 */

/*------------------------------- 0x0207 表 1-17 -----------------------------*/
/**
 * @brief 实时射击数据，弹丸发射后发送，数据段 7 字节
 */
typedef struct RM_PACKED
{
    uint8_t bullet_type;            /**< 0  弹丸类型：1 17mm / 2 42mm */
    uint8_t shooter_number;         /**< 1  发射机构 ID：1 17mm / 2 保留 / 3 42mm */
    uint8_t launching_frequency;    /**< 2  弹丸射速，单位：Hz */
    float   initial_speed;          /**< 3  弹丸初速度，单位 m/s */
} RM_Shoot_Data_t;                  /* sizeof = 7 */

/*------------------------------- 0x0208 表 1-18 -----------------------------*/
/**
 * @brief 允许发弹量与剩余金币数，固定 10Hz 发送，数据段 8 字节
 */
typedef struct RM_PACKED
{
    uint16_t projectile_allowance_17mm;       /**< 0  17mm 允许发弹量 */
    uint16_t projectile_allowance_42mm;       /**< 2  42mm 允许发弹量 */
    uint16_t remaining_gold_coin;             /**< 4  剩余金币数量 */
    uint16_t projectile_allowance_fortress;   /**< 6  堡垒增益点提供的储备允许发弹量 */
} RM_Projectile_Allowance_t;                  /* sizeof = 8 */

/*------------------------------- 0x0209 表 1-19 -----------------------------*/
/**
 * @brief 机器人 RFID 模块状态，固定 3Hz 发送，数据段 6 字节
 * @note  每个 bit 为 1 表示已检测到对应增益点的 RFID 卡。赛外即使检测到也返回 0。
 *        rfid_status  bit0 己方补给区        bit1 己方装配区        bit2 R 基地
 *                     bit3 B 基地            bit4 R 堡垒            bit5 B 堡垒
 *                     bit6 R 中央高地        bit7 B 中央高地        bit8 R 前哨
 *                     bit9 B 前哨            bit10 己方制高点
 *                     bit11 R 高地控制区(仅RMUL) bit12 B 高地控制区(仅RMUL)
 *                     bit13 中央控制区(仅RMUL)
 *                     bit14 己方地形跨越(中央高地下方)  bit15 己方地形跨越(中央高地上方)
 *                     bit16 对方地形跨越(中央高地下方)  bit17 对方地形跨越(中央高地上方)
 *                     bit18 己方地形跨越(公路下方)      bit19 己方地形跨越(公路上方)
 *                     bit20 对方地形跨越(公路下方)      bit21 对方地形跨越(公路上方)
 *                     bit22/23/24 己方地形跨越(隧道，靠近己方公路一侧 下/中/上)
 *                     bit25/26/27 地形跨越(隧道，靠近中央高地且靠近己方梯形高地 低/中/高)
 *                     bit28/29/30 地形跨越(隧道，远离中央高地且距己方梯形高地 远/中/近)
 *        rfid_status_2 bit0/1/2 对方地形跨越(隧道，靠近对方公路一侧 下/中/上)
 *                     bit3/4/5 地形跨越(隧道，靠近中央高地且靠近对方梯形高地 低/中/高)
 *                     bit6/7/8 地形跨越(隧道，远离中央高地且距对方梯形高地 远/中/近)
 */
typedef struct RM_PACKED
{
    uint32_t rfid_status;     /**< 0  RFID 状态位域 1 */
    uint16_t rfid_status_2;   /**< 4  RFID 状态位域 2 */
} RM_Rfid_Status_t;           /* sizeof = 6 */

/*------------------------------- 0x020A 表 1-20 -----------------------------*/
/**
 * @brief 飞镖选手端指令数据，固定 3Hz 发送，数据段 6 字节
 */
typedef struct RM_PACKED
{
    uint8_t  dart_launch_opening_status;  /**< 0  发射站状态：0 已开启 / 1 关闭 / 2 正在开启或关闭 */
    uint8_t  reserved;                    /**< 1  保留位 */
    uint16_t target_change_time;          /**< 2  切换击打目标时的比赛剩余时间，单位秒，无操作为 0 */
    uint16_t latest_launch_cmd_time;      /**< 4  最后一次确定发射指令时的比赛剩余时间，单位秒 */
} RM_Dart_Client_Cmd_t;                   /* sizeof = 6 */

/*------------------------------- 0x020B 表 1-21 -----------------------------*/
/**
 * @brief 地面机器人位置数据，固定 1Hz 发送给哨兵，数据段 40 字节
 * @note  坐标原点：场地围挡在红方补给站附近的交点；沿场地长边向蓝方为 x 正方向，
 *        沿场地短边向红方停机坪为 y 正方向，单位 m。
 */
typedef struct RM_PACKED
{
    float heavyengineer_x;   /**< 0  己方 1 号重装 x */
    float heavyengineer_y;   /**< 4  己方 1 号重装 y */
    float reserved_1;        /**< 8  保留位 */
    float reserved_2;        /**< 12 保留位 */
    float standard_3_x;      /**< 16 己方 3 号步兵 x */
    float standard_3_y;      /**< 20 己方 3 号步兵 y */
    float standard_4_x;      /**< 24 己方 4 号步兵 x */
    float standard_4_y;      /**< 28 己方 4 号步兵 y */
    float reserved_3;        /**< 32 保留位 */
    float reserved_4;        /**< 36 保留位 */
} RM_Ground_Robot_Position_t;  /* sizeof = 40 */

/*------------------------------- 0x020C 表 1-22 -----------------------------*/
/**
 * @brief 雷达标记进度数据，固定 1Hz 发送给雷达，数据段 2 字节
 * @note  mark_progress 位定义（1 表示该机器人标记进度已达阈值）：
 *        对方机器人：bit0 1 号重装 / bit1 保留 / bit2 3 号步兵 / bit3 4 号步兵 /
 *                    bit4 保留 / bit5 哨兵
 *        己方机器人：bit6 1 号重装 / bit7 保留 / bit8 3 号步兵 / bit9 4 号步兵 /
 *                    bit10 保留 / bit11 哨兵
 *        bit12-15 保留
 *        对方标记进度 >=100 送 1；己方标记进度 >=50 送 1。
 */
typedef struct RM_PACKED
{
    uint16_t mark_progress;   /**< 0  标记进度位域 */
} RM_Radar_Mark_Data_t;       /* sizeof = 2 */

/*------------------------------- 0x020D 表 1-23 -----------------------------*/
/**
 * @brief 哨兵自主决策信息同步，固定 1Hz 发送给哨兵，数据段 14 字节
 * @note  sentry_info   bit0-10  除远程兑换外已成功兑换的允许发弹量
 *                      bit11-14 远程兑换允许发弹量的次数
 *                      bit15-18 远程兑换血量的次数
 *                      bit19    当前是否可以确认免费复活
 *                      bit20    当前是否可以兑换立即复活
 *                      bit21-30 兑换立即复活所需金币数
 *                      bit31    保留
 *        sentry_info_2 bit0     是否处于脱战状态
 *                      bit1-11  队伍 17mm 允许发弹量的剩余可兑换数
 *                      bit12-13 当前姿态：1 进攻 / 2 防御 / 3 移动
 *                      bit14    己方能量机关是否可进入正在激活状态
 *                      bit15    当前是否为强化姿态
 *        sentry_info_3 bit0-7   进攻姿态弱化前剩余时长(s)
 *                      bit8-15  防御姿态弱化前剩余时长(s)
 *                      bit16-23 移动姿态弱化前剩余时长(s)
 *                      bit24-31 保留
 *                      bit32-39 强化进攻姿态剩余时长(s)
 *                      bit40-47 强化防御姿态剩余时长(s)
 *                      bit48-55 强化移动姿态剩余时长(s)
 *                      bit56-63 保留
 */
typedef struct RM_PACKED
{
    uint32_t sentry_info;     /**< 0  哨兵信息位域 1 */
    uint16_t sentry_info_2;   /**< 4  哨兵信息位域 2 */
    uint64_t sentry_info_3;   /**< 6  哨兵姿态剩余时长位域 */
} RM_Sentry_Info_t;           /* sizeof = 14 */

/*------------------------------- 0x020E 表 1-24 -----------------------------*/
/**
 * @brief 雷达自主决策信息同步，固定 1Hz 发送给雷达，数据段 8 字节
 * @note  radar_info   bit0-1 拥有触发双倍易伤的机会数（0~2）
 *                     bit2   对方是否正在被触发双倍易伤
 *                     bit3-4 己方加密等级（对方干扰波难度），开局 1，最高 3
 *                     bit5   当前是否可以修改密钥
 *        radar_info_2 bit0   当前是否存在生效中的装甲加固区域
 *                     bit1-3 雷达剩余装甲加固机会数
 */
typedef struct RM_PACKED
{
    uint8_t  radar_info;          /**< 0  雷达信息位域 1 */
    uint8_t  radar_info_2;        /**< 1  雷达信息位域 2 */
    uint16_t fortify_center_x;    /**< 2  加固区域圆心 x，单位 mm */
    uint16_t fortify_center_y;    /**< 4  加固区域圆心 y，单位 mm */
    uint16_t fortify_radius;      /**< 6  加固区域半径，单位 mm */
} RM_Radar_Info_t;                /* sizeof = 8 */

/*------------------------------- 0x0301 表 1-25 -----------------------------*/
/**
 * @brief 机器人交互数据，发送方触发发送，频率上限 30Hz
 * @note  整包不超过 127 字节：127 - 9（帧头/命令码/帧尾）- 6（数据段头）= 112，
 *        因此 user_data 最大 112 字节。user_data 的第一个字段是子内容 ID，
 *        请用 RM_Interaction_Subcmd_Of() 取值后用对应的子结构体解释。
 */
typedef struct RM_PACKED
{
    uint16_t data_cmd_id;   /**< 0  子内容 ID，见 RM_SUBCMD_xxx */
    uint16_t sender_id;     /**< 2  发送者 ID（附录二） */
    uint16_t receiver_id;   /**< 4  接收者 ID（附录二），选手端 ID 为 0x01xx */
    uint8_t  user_data[RM_INTERACTION_USER_DATA_MAX]; /**< 6  内容数据段 */
} RM_Robot_Interaction_Data_t;   /* sizeof = 118 */

/*----------------------------- 0x0301 子内容 0x0100 --------------------------*/
/**
 * @brief 选手端删除图层，数据段 2 字节（表 1-26）
 */
typedef struct RM_PACKED
{
    uint8_t delete_type;  /**< 0  0 空操作 / 1 删除图层 / 2 删除所有 */
    uint8_t layer;        /**< 1  图层数，0~9 */
} RM_Interaction_Layer_Delete_t;   /* sizeof = 2 */

/*----------------------------- 0x0301 子内容 0x0101 --------------------------*/
/**
 * @brief 选手端绘制一个图形，数据段 15 字节（表 1-27）
 * @note  位域含义：
 *        operate_type  bit0-2  图形操作：0 空操作 / 1 增加 / 2 修改 / 3 删除
 *        figure_type   bit3-5  图形类型：0 直线 / 1 矩形 / 2 正圆 / 3 椭圆 / 4 圆弧 /
 *                              5 浮点数 / 6 整型数 / 7 字符
 *        layer         bit6-9  图层数 0~9
 *        color         bit10-13 颜色：0 红/蓝（己方颜色）/ 1 黄 / 2 绿 / 3 橙 /
 *                              4 紫红 / 5 粉 / 6 青 / 7 黑 / 8 白
 *        details_a     bit14-22 细节参数 A
 *        details_b     bit23-31 细节参数 B
 *        width         bit32-41 线宽（建议字体大小与线宽比 10:1）
 *        start_x       bit42-52 起点/圆心 x 坐标
 *        start_y       bit53-63 起点/圆心 y 坐标
 *        details_c/d/e 依图形类型不同，见下表：
 *          直线   ：d 终点x   e 终点y
 *          矩形   ：d 对角顶点x e 对角顶点y
 *          正圆   ：c 半径
 *          椭圆   ：d x半轴   e y半轴
 *          圆弧   ：a 起始角  b 终止角  d x半轴  e y半轴（0° 指 12 点钟方向，顺时针）
 *          浮点数 ：a 字体大小  c/d/e 为数值，实际显示值 = 输入值 / 1000
 *          整型数 ：a 字体大小  c 为 int32 高低位之一（32 位整型）
 *          字符   ：a 字体大小  b 字符长度
 *        屏幕坐标：(0,0) 为左下角，(1920,1080) 为右上角。
 */
typedef struct RM_PACKED
{
    uint8_t  figure_name[3];  /**< 0  图形名，作为删除/修改的索引 */
    uint32_t operate_type : 3;/**< 3  bit0-2  图形操作 */
    uint32_t figure_type  : 3;/**< 3  bit3-5  图形类型 */
    uint32_t layer        : 4;/**< 3  bit6-9  图层数 */
    uint32_t color        : 4;/**< 3  bit10-13 颜色 */
    uint32_t details_a    : 9;/**< 3  bit14-22 细节参数 A */
    uint32_t details_b    : 9;/**< 3  bit23-31 细节参数 B */
    uint32_t width        : 10;/**< 7  bit0-9  线宽 */
    uint32_t start_x      : 11;/**< 7  bit10-20 起点/圆心 x */
    uint32_t start_y      : 11;/**< 7  bit21-31 起点/圆心 y */
    uint32_t details_c    : 10;/**< 11 bit0-9  细节参数 C */
    uint32_t details_d    : 11;/**< 11 bit10-20 细节参数 D */
    uint32_t details_e    : 11;/**< 11 bit21-31 细节参数 E */
} RM_Interaction_Figure_t;     /* sizeof = 15 */

/* 兼容文档中 0x0110 使用的类型名 */
typedef RM_Interaction_Figure_t RM_Graphic_Data_t;

/*----------------------------- 0x0301 子内容 0x0102 --------------------------*/
/** @brief 选手端绘制两个图形，数据段 30 字节（表 1-29） */
typedef struct RM_PACKED
{
    RM_Interaction_Figure_t figure[2];
} RM_Interaction_Figure_2_t;   /* sizeof = 30 */

/*----------------------------- 0x0301 子内容 0x0103 --------------------------*/
/** @brief 选手端绘制五个图形，数据段 75 字节（表 1-30） */
typedef struct RM_PACKED
{
    RM_Interaction_Figure_t figure[5];
} RM_Interaction_Figure_5_t;   /* sizeof = 75 */

/*----------------------------- 0x0301 子内容 0x0104 --------------------------*/
/** @brief 选手端绘制七个图形，数据段 105 字节（表 1-31） */
typedef struct RM_PACKED
{
    RM_Interaction_Figure_t figure[7];
} RM_Interaction_Figure_7_t;   /* sizeof = 105 */

/*----------------------------- 0x0301 子内容 0x0110 --------------------------*/
/**
 * @brief 选手端绘制字符图形，数据段 45 字节（表 1-32）
 * @note  表 1-32 的偏移 0~5（内容 ID / 发送者 ID / 接收者 ID）就是外层 0x0301
 *        的数据段头，本结构体只包含其后的 45 字节（字符配置 15 + 字符 30），
 *        与表 1-25 中 0x0110「内容数据段长度 45」一致。
 */
typedef struct RM_PACKED
{
    RM_Graphic_Data_t graphic_data_struct; /**< 6   字符配置，布局同 RM_Interaction_Figure_t */
    uint8_t           data[30];            /**< 21  字符内容，UTF-16（注意大小端） */
} RM_Ext_Client_Custom_Character_t;        /* sizeof = 45 */

/*----------------------------- 0x0301 子内容 0x0120 --------------------------*/
/**
 * @brief 哨兵自主决策指令，数据段 4 字节（表 1-33）
 * @note  sentry_cmd 位定义：
 *        bit0    是否确认复活（1 确认复活）
 *        bit1    是否确认兑换立即复活
 *        bit2-12 将要兑换的允许发弹量值，需单调递增
 *        bit13-16 远程兑换发弹量请求次数，需单调递增且每次 +1
 *        bit17-20 远程兑换血量请求次数，需单调递增且每次 +1
 *        bit21-23 修改当前姿态：1 进攻 / 2 防御 / 3 移动 /
 *                 4 强化进攻 / 5 强化防御 / 6 强化移动（默认 3）
 *        bit24   是否确认使能量机关进入正在激活状态
 *        bit25-31 保留
 */
typedef struct RM_PACKED
{
    uint32_t sentry_cmd;   /**< 0  哨兵决策指令位域 */
} RM_Sentry_Cmd_t;          /* sizeof = 4 */

/*----------------------------- 0x0301 子内容 0x0121 --------------------------*/
/**
 * @brief 雷达自主决策指令，数据段 13 字节（表 1-34）
 * @note  password_cmd 为指令类型：1 更新己方密钥；2 上传破解的对方密钥做验证。
 *        password_1~6 为 6 字节 ASCII 字母或数字。
 */
typedef struct RM_PACKED
{
    uint8_t  radar_cmd;          /**< 0  请求触发双倍易伤，需单调递增且每次 +1 */
    uint8_t  password_cmd;       /**< 1  密钥指令类型：1 更新密钥 / 2 验证密钥 */
    uint8_t  password_1;         /**< 2  密钥字节 1 */
    uint8_t  password_2;         /**< 3  密钥字节 2 */
    uint8_t  password_3;         /**< 4  密钥字节 3 */
    uint8_t  password_4;         /**< 5  密钥字节 4 */
    uint8_t  password_5;         /**< 6  密钥字节 5 */
    uint8_t  password_6;         /**< 7  密钥字节 6 */
    uint8_t  armor_fortify_cmd;  /**< 8  请求使用装甲加固机会，需单调递增且每次 +1 */
    uint16_t fortify_center_x;   /**< 9  圆形加固区域圆心 x，单位 mm */
    uint16_t fortify_center_y;   /**< 11 圆形加固区域圆心 y，单位 mm */
} RM_Radar_Cmd_t;                 /* sizeof = 13 */

/*------------------------------- 0x0303 表 1-35 -----------------------------*/
/**
 * @brief 选手端小地图交互数据，触发发送，数据段 12 字节
 * @note  服务器在选手端触发后以 100ms 间隔补发 4 次（共 5 次），之后以 1Hz 定频
 *        重发最后一次内容，使用时注意重复帧。
 */
typedef struct RM_PACKED
{
    float    target_position_x;   /**< 0  目标位置 x，单位 m，发送机器人 ID 时为 0 */
    float    target_position_y;   /**< 4  目标位置 y，单位 m，发送机器人 ID 时为 0 */
    uint8_t  cmd_keyboard;        /**< 8  云台手按下的键盘通用键值，无按键为 0 */
    uint8_t  target_robot_id;     /**< 9  对方机器人 ID，发送坐标时为 0 */
    uint16_t cmd_source;          /**< 10 信息来源 ID（选手端 ID） */
} RM_Map_Command_t;                /* sizeof = 12 */

/*------------------------------- 0x0305 表 1-36 -----------------------------*/
/**
 * @brief 选手端接收雷达数据（双方机器人坐标），频率上限 5Hz，数据段 48 字节
 * @note  坐标单位 cm；x、y 均为 0 视为未发送该机器人坐标；超出边界显示在边缘。
 */
typedef struct RM_PACKED
{
    uint16_t opponent_heavyengineer_position_x; /**< 0  对方 1 号重装 x */
    uint16_t opponent_heavyengineer_position_y; /**< 2  对方 1 号重装 y */
    uint16_t reserved_1;                        /**< 4  保留位 */
    uint16_t reserved_2;                        /**< 6  保留位 */
    uint16_t opponent_infantry_3_position_x;    /**< 8  对方 3 号步兵 x */
    uint16_t opponent_infantry_3_position_y;    /**< 10 对方 3 号步兵 y */
    uint16_t opponent_infantry_4_position_x;    /**< 12 对方 4 号步兵 x */
    uint16_t opponent_infantry_4_position_y;    /**< 14 对方 4 号步兵 y */
    uint16_t reserved_3;                        /**< 16 保留位 */
    uint16_t reserved_4;                        /**< 18 保留位 */
    uint16_t opponent_sentry_position_x;        /**< 20 对方哨兵 x */
    uint16_t opponent_sentry_position_y;        /**< 22 对方哨兵 y */
    uint16_t ally_heavy_position_x;             /**< 24 己方重装 x */
    uint16_t ally_heavy_position_y;             /**< 26 己方重装 y */
    uint16_t reserved_5;                        /**< 28 保留位 */
    uint16_t reserved_6;                        /**< 30 保留位 */
    uint16_t ally_infantry_3_position_x;        /**< 32 己方 3 号步兵 x */
    uint16_t ally_infantry_3_position_y;        /**< 34 己方 3 号步兵 y */
    uint16_t ally_infantry_4_position_x;        /**< 36 己方 4 号步兵 x */
    uint16_t ally_infantry_4_position_y;        /**< 38 己方 4 号步兵 y */
    uint16_t reserved_7;                        /**< 40 保留位 */
    uint16_t reserved_8;                        /**< 42 保留位 */
    uint16_t ally_sentry_position_x;            /**< 44 己方哨兵 x */
    uint16_t ally_sentry_position_y;            /**< 46 己方哨兵 y */
} RM_Map_Robot_Data_t;                          /* sizeof = 48 */

/*------------------------------- 0x0307 表 1-37 -----------------------------*/
/**
 * @brief 选手端接收路径数据，频率上限 1Hz，数据段 105 字节
 * @note  坐标原点为小地图左下角，向右为 x 正方向，向上为 y 正方向，单位 dm。
 *        delta_x/delta_y 为相对上一个点位的增量，共 49 个点。
 */
typedef struct RM_PACKED
{
    uint8_t  intention;             /**< 0   意图：1 到目标点攻击 / 2 防守 / 3 移动到目标点 */
    uint16_t start_position_x;      /**< 1   路径起点 x，单位 dm */
    uint16_t start_position_y;      /**< 3   路径起点 y，单位 dm */
    int8_t   delta_x[49];           /**< 5   路径点 x 轴增量，单位 dm */
    int8_t   delta_y[49];           /**< 54  路径点 y 轴增量，单位 dm */
    uint16_t sender_id;             /**< 103 发送者 ID */
} RM_Map_Data_t;                    /* sizeof = 105 */

/*------------------------------- 0x0308 表 1-38 -----------------------------*/
/**
 * @brief 机器人发送给选手端的自定义消息，频率上限 3Hz，数据段 34 字节
 * @note  user_data 以 UTF-16 编码，支持中文，注意大小端。
 */
typedef struct RM_PACKED
{
    uint16_t sender_id;    /**< 0   发送者 ID */
    uint16_t receiver_id;  /**< 2   接收者 ID，仅支持己方选手端 */
    uint8_t  user_data[30];/**< 4   字符内容，UTF-16 */
} RM_Custom_Info_t;        /* sizeof = 34 */

/*------------------------------- 0x0310 表 1-39 -----------------------------*/
/**
 * @brief 机器人发送给自定义终端的数据（图传链路），频率上限 50Hz，数据段 300 字节
 * @note  对应第 2 章 MQTT 主题 CustomByteBlock。无重传机制。
 */
typedef struct RM_PACKED
{
    uint8_t data[RM_CUSTOM_DATA_2_LEN];   /**< 0  自定义数据 */
} RM_Robot_Custom_Data_t;                 /* sizeof = 300 */

/*------------------------------- 0x0311 表 1-40 -----------------------------*/
/**
 * @brief 自定义终端发送给机器人的自定义指令（图传链路），频率上限 75Hz，数据段 60 字节
 * @note  对应第 2 章 MQTT 主题 CustomControl（前 60 字节），
 *        以及 KeyboardMouseControl（图传键鼠输入，同样经 0x0311 下发）。
 */
typedef struct RM_PACKED
{
    uint8_t data[RM_CUSTOM_DATA_LEN];     /**< 0  自定义指令 */
} RM_Custom_Control_t;                     /* sizeof = 60 */

/*------------------------------- 0x0A01 表 1-41 -----------------------------*/
/**
 * @brief 雷达无线链路：对方机器人位置，10Hz，数据段 24 字节
 * @note  单位 cm，0 表示未检测到。
 */
typedef struct RM_PACKED
{
    uint16_t opponent_heavyengineer_position_x; /**< 0  对方 1 号重装 x */
    uint16_t opponent_heavyengineer_position_y; /**< 2  对方 1 号重装 y */
    uint16_t reserved_1;                        /**< 4  保留位 */
    uint16_t reserved_2;                        /**< 6  保留位 */
    uint16_t opponent_infantry_3_position_x;    /**< 8  对方 3 号步兵 x */
    uint16_t opponent_infantry_3_position_y;    /**< 10 对方 3 号步兵 y */
    uint16_t opponent_infantry_4_position_x;    /**< 12 对方 4 号步兵 x */
    uint16_t opponent_infantry_4_position_y;    /**< 14 对方 4 号步兵 y */
    uint16_t reserved_3;                        /**< 16 保留位 */
    uint16_t reserved_4;                        /**< 18 保留位 */
    uint16_t opponent_sentry_position_x;        /**< 20 对方哨兵 x */
    uint16_t opponent_sentry_position_y;        /**< 22 对方哨兵 y */
} RM_Radar_Robot_Position_t;                    /* sizeof = 24 */

/*------------------------------- 0x0A02 表 1-42 -----------------------------*/
/**
 * @brief 雷达无线链路：对方机器人血量，10Hz，数据段 12 字节
 */
typedef struct RM_PACKED
{
    uint16_t opponent_1_robot_HP;   /**< 0  对方 1 号重装血量 */
    uint16_t reserved_1;            /**< 2  保留位 */
    uint16_t opponent_3_robot_HP;   /**< 4  对方 3 号步兵血量 */
    uint16_t opponent_4_robot_HP;   /**< 6  对方 4 号步兵血量 */
    uint16_t reserved_2;            /**< 8  保留位 */
    uint16_t opponent_7_robot_HP;   /**< 10 对方 7 号哨兵血量 */
} RM_Radar_Robot_HP_t;              /* sizeof = 12 */

/*------------------------------- 0x0A03 表 1-43 -----------------------------*/
/**
 * @brief 雷达无线链路：对方机器人剩余发弹量，10Hz，数据段 10 字节
 */
typedef struct RM_PACKED
{
    uint16_t opponent_1_projectile_allowance;  /**< 0 对方 1 号重装允许发弹量 */
    uint16_t opponent_3_projectile_allowance;  /**< 2 对方 3 号步兵允许发弹量 */
    uint16_t opponent_4_projectile_allowance;  /**< 4 对方 4 号步兵允许发弹量 */
    uint16_t reserved;                         /**< 6 保留位 */
    uint16_t opponent_7_projectile_allowance;  /**< 8 对方 7 号哨兵允许发弹量 */
} RM_Radar_Robot_Projectile_t;                 /* sizeof = 10 */

/*------------------------------- 0x0A04 表 1-44 -----------------------------*/
/**
 * @brief 雷达无线链路：对方宏观状态，10Hz，数据段 12 字节
 * @note  global_info   bit0     对方补给区激活：0 未激活 / 1 对方激活
 *                       bit1-3   R 堡垒增益点：0 未激活 / 1 对方 / 2 己方 / 3 双方 / 4 非对方阵地
 *                       bit4-6   B 堡垒增益点：同上
 *                       bit7-9   R 基地增益点：同上
 *                       bit10-12 B 基地增益点：同上
 *                       bit13    对方制高点：0 未激活 / 1 对方激活
 *                       bit14-15 R 中央高地：0 未激活 / 1 对方 / 2 己方
 *                       bit16-17 B 中央高地：同上
 *                       bit18-20 R 前哨增益点：0/1/2/3/4
 *                       bit21-23 B 前哨增益点：0/1/2/3/4
 *        global_info_2 bit0    对方地形跨越（中央高地上方）：是否检测到对方机器人
 *                       bit1    己方地形跨越（中央高地上方）
 *                       bit2    对方地形跨越（公路上方）
 *                       bit3    己方地形跨越（公路上方）
 *                       bit4-6  对方地形跨越（隧道，靠近对方公路一侧 下/中/上）
 *                       bit7-9  地形跨越（隧道，靠近中央高地且靠近对方梯形高地 低/中/高）
 *                       bit10-12 地形跨越（隧道，远离中央高地且距对方梯形高地 远/中/近）
 *                       bit13-15 己方地形跨越（隧道，靠近己方公路一侧 下/中/上）
 *                       bit16-18 地形跨越（隧道，靠近中央高地且靠近己方梯形高地 低/中/高）
 *                       bit19-21 地形跨越（隧道，远离中央高地且距己方梯形高地 远/中/近）
 *                       bit22-23 对方 R 前哨阵地控制状态：0 完全控制 / 1 临时控制 / 2 未控制
 *                       bit24-25 对方 B 前哨阵地控制状态：同上
 *                       bit26-27 对方 R 基地阵地控制状态：同上
 *                       bit28-29 对方 B 基地阵地控制状态：同上
 */
typedef struct RM_PACKED
{
    uint16_t remaining_gold_coin;        /**< 0  对方剩余金币数 */
    uint16_t total_gold_coin;            /**< 2  对方累计总金币数 */
    uint32_t global_info;                /**< 4  对方全局状态位域 1 */
    uint32_t global_info_2;              /**< 8  对方全局状态位域 2 */
} RM_Radar_Global_Info_t;                /* sizeof = 12 */

/*------------------------------- 0x0A05 表 1-45 -----------------------------*/
/**
 * @brief 雷达无线链路：对方各机器人增益效果，10Hz，数据段 47 字节
 * @note  增益单位：回血/防御/负防御/攻击为百分比，冷却为每秒增加量。
 *        状态：0 存活 / 1 战亡 / 2 无敌但不虚弱 / 3 无敌且虚弱。
 *        姿态：1 进攻 / 2 防御 / 3 移动 / 4 强化进攻 / 5 强化防御 / 6 强化移动。
 */
typedef struct RM_PACKED
{
    uint8_t  heavy_recovery_buff;               /**< 0  对方 1 号重装 回血增益(%) */
    uint16_t heavy_cooling_buff;                /**< 1  对方 1 号重装 冷却增益(x/s) */
    uint8_t  heavy_defence_buff;                /**< 3  对方 1 号重装 防御增益(%) */
    uint8_t  heavy_vulnerability_buff;          /**< 4  对方 1 号重装 负防御增益(%) */
    uint16_t heavy_attack_buff;                 /**< 5  对方 1 号重装 攻击增益(%) */
    uint8_t  reserved_1;                        /**< 7  保留位 */
    uint16_t reserved_2;                        /**< 8  保留位 */
    uint8_t  reserved_3;                        /**< 10 保留位 */
    uint8_t  reserved_4;                        /**< 11 保留位 */
    uint16_t reserved_5;                        /**< 12 保留位 */
    uint8_t  infantry_3_recovery_buff;          /**< 14 对方 3 号步兵 回血增益(%) */
    uint16_t infantry_3_cooling_buff;           /**< 15 对方 3 号步兵 冷却增益(x/s) */
    uint8_t  infantry_3_defence_buff;           /**< 17 对方 3 号步兵 防御增益(%) */
    uint8_t  infantry_3_vulnerability_buff;     /**< 18 对方 3 号步兵 负防御增益(%) */
    uint16_t infantry_3_attack_buff;            /**< 19 对方 3 号步兵 攻击增益(%) */
    uint8_t  infantry_4_recovery_buff;          /**< 21 对方 4 号步兵 回血增益(%) */
    uint16_t infantry_4_cooling_buff;           /**< 22 对方 4 号步兵 冷却增益(x/s) */
    uint8_t  infantry_4_defence_buff;           /**< 24 对方 4 号步兵 防御增益(%) */
    uint8_t  infantry_4_vulnerability_buff;     /**< 25 对方 4 号步兵 负防御增益(%) */
    uint16_t infantry_4_attack_buff;            /**< 26 对方 4 号步兵 攻击增益(%) */
    uint8_t  sentry_recovery_buff;              /**< 28 对方哨兵 回血增益(%) */
    uint16_t sentry_cooling_buff;               /**< 29 对方哨兵 冷却增益(x/s) */
    uint8_t  sentry_defence_buff;               /**< 31 对方哨兵 防御增益(%) */
    uint8_t  sentry_vulnerability_buff;         /**< 32 对方哨兵 负防御增益(%) */
    uint16_t sentry_attack_buff;                /**< 33 对方哨兵 攻击增益(%) */
    uint8_t  sentry_posture;                    /**< 35 对方哨兵当前姿态 */
    uint8_t  heavy_status;                      /**< 36 对方 1 号重装主要状态 */
    uint8_t  reserved_6;                        /**< 37 保留位 */
    uint8_t  infantry_3_status;                 /**< 38 对方 3 号步兵主要状态 */
    uint8_t  infantry_4_status;                 /**< 39 对方 4 号步兵主要状态 */
    uint8_t  sentry_status;                     /**< 40 对方哨兵主要状态 */
    uint16_t fortify_center_x;                  /**< 41 对方装甲加固圆心 x，单位 mm */
    uint16_t fortify_center_y;                  /**< 43 对方装甲加固圆心 y，单位 mm */
    uint16_t fortify_radius;                    /**< 45 保留/加固半径，单位 mm，0 为暂无加固情报 */
} RM_Radar_Robot_Buff_t;                        /* sizeof = 47 */

/*------------------------------- 0x0A06 表 1-46 -----------------------------*/
/**
 * @brief 雷达无线链路：对方干扰波密钥，10Hz，数据段 6 字节
 * @note  每个字节均为 ASCII 编码的字母或数字。
 */
typedef struct RM_PACKED
{
    uint8_t key[6];   /**< 0  对方干扰波密钥 */
} RM_Radar_Key_t;      /* sizeof = 6 */

/*==============================================================================
 *                    六、命令码索引与统一数据容器
 *============================================================================*/

/** @brief 已支持的命令码索引，顺序与 RM_Cmd_Id_Table[] 一一对应 */
typedef enum
{
    RM_IDX_GAME_STATUS = 0,
    RM_IDX_GAME_RESULT,
    RM_IDX_GAME_ROBOT_HP,
    RM_IDX_EVENT_DATA,
    RM_IDX_REFEREE_WARNING,
    RM_IDX_DART_INFO,
    RM_IDX_ROBOT_STATUS,
    RM_IDX_POWER_HEAT_DATA,
    RM_IDX_ROBOT_POS,
    RM_IDX_BUFF,
    RM_IDX_HURT_DATA,
    RM_IDX_SHOOT_DATA,
    RM_IDX_PROJECTILE_ALLOWANCE,
    RM_IDX_RFID_STATUS,
    RM_IDX_DART_CLIENT_CMD,
    RM_IDX_GROUND_ROBOT_POSITION,
    RM_IDX_RADAR_MARK_DATA,
    RM_IDX_SENTRY_INFO,
    RM_IDX_RADAR_INFO,
    RM_IDX_ROBOT_INTERACTION,
    RM_IDX_MAP_COMMAND,
    RM_IDX_MAP_ROBOT_DATA,
    RM_IDX_MAP_DATA,
    RM_IDX_CUSTOM_INFO,
    RM_IDX_ROBOT_CUSTOM_DATA,
    RM_IDX_CUSTOM_CONTROL,
    RM_IDX_RADAR_ROBOT_POSITION,
    RM_IDX_RADAR_ROBOT_HP,
    RM_IDX_RADAR_ROBOT_PROJECTILE,
    RM_IDX_RADAR_GLOBAL_INFO,
    RM_IDX_RADAR_ROBOT_BUFF,
    RM_IDX_RADAR_KEY,
    RM_IDX_COUNT
} RM_Cmd_Index_t;

/**
 * @brief 全部命令码的最新数据快照
 * @note  update_time / frame_count 用于判断数据是否新鲜；时间基准由调用者传入（ms）。
 */
typedef struct
{
    RM_Game_Status_t            game_status;           /**< 0x0001 */
    RM_Game_Result_t            game_result;           /**< 0x0002 */
    RM_Game_Robot_HP_t          game_robot_hp;         /**< 0x0003 */
    RM_Event_Data_t             event_data;            /**< 0x0101 */
    RM_Referee_Warning_t        referee_warning;       /**< 0x0104 */
    RM_Dart_Info_t              dart_info;             /**< 0x0105 */
    RM_Robot_Status_t           robot_status;          /**< 0x0201 */
    RM_Power_Heat_Data_t        power_heat_data;       /**< 0x0202 */
    RM_Robot_Pos_t              robot_pos;             /**< 0x0203 */
    RM_Buff_t                   buff;                  /**< 0x0204 */
    RM_Hurt_Data_t              hurt_data;             /**< 0x0206 */
    RM_Shoot_Data_t             shoot_data;            /**< 0x0207 */
    RM_Projectile_Allowance_t   projectile_allowance;  /**< 0x0208 */
    RM_Rfid_Status_t            rfid_status;           /**< 0x0209 */
    RM_Dart_Client_Cmd_t        dart_client_cmd;       /**< 0x020A */
    RM_Ground_Robot_Position_t  ground_robot_position; /**< 0x020B */
    RM_Radar_Mark_Data_t        radar_mark_data;       /**< 0x020C */
    RM_Sentry_Info_t            sentry_info;           /**< 0x020D */
    RM_Radar_Info_t             radar_info;            /**< 0x020E */
    RM_Robot_Interaction_Data_t robot_interaction;     /**< 0x0301 */
    RM_Map_Command_t            map_command;           /**< 0x0303 */
    RM_Map_Robot_Data_t         map_robot_data;        /**< 0x0305 */
    RM_Map_Data_t               map_data;              /**< 0x0307 */
    RM_Custom_Info_t            custom_info;           /**< 0x0308 */
    RM_Robot_Custom_Data_t      robot_custom_data;     /**< 0x0310 */
    RM_Custom_Control_t         custom_control;        /**< 0x0311 */
    RM_Radar_Robot_Position_t   radar_robot_position;  /**< 0x0A01 */
    RM_Radar_Robot_HP_t         radar_robot_hp;        /**< 0x0A02 */
    RM_Radar_Robot_Projectile_t radar_robot_projectile;/**< 0x0A03 */
    RM_Radar_Global_Info_t      radar_global_info;     /**< 0x0A04 */
    RM_Radar_Robot_Buff_t       radar_robot_buff;      /**< 0x0A05 */
    RM_Radar_Key_t              radar_key;             /**< 0x0A06 */

    uint32_t update_time[RM_IDX_COUNT];   /**< 各命令码最近一次更新时刻(ms)，0 表示未收到过 */
    uint16_t data_len[RM_IDX_COUNT];      /**< 各命令码最近一帧的数据段长度 */
    uint32_t frame_count[RM_IDX_COUNT];   /**< 各命令码累计收到的帧数 */
} RM_Referee_t;

/** @brief 一体化上下文：解析器 + 数据快照 */
typedef struct
{
    RM_Parser_t  parser;
    RM_Referee_t ref;
    uint32_t     now_ms;      /**< 解析当前帧时使用的时间戳 */
    uint16_t     frame_cnt;   /**< 最近一次 Push 解析出的帧数 */
} RM_Referee_Ctx_t;

/** @brief 初始化解析器 */
void RM_Referee_Init(RM_Referee_t *ref);

/** @brief 初始化一体化上下文 */
void RM_Referee_Ctx_Init(RM_Referee_Ctx_t *ctx);

/**
 * @brief  一体化入口：把串口收到的一段数据丢进来，自动拼帧、校验、解码、更新快照
 * @param  ctx     上下文
 * @param  data    本次收到的数据
 * @param  len     本次收到的字节数
 * @param  now_ms  当前时间戳(ms)，通常传 HAL_GetTick()
 * @retval 本次解析并成功更新的帧数
 * @note   典型用法：
 *         void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
 *         {
 *             RM_Referee_Ctx_Push(&ref_ctx, uart_buf, Size, HAL_GetTick());
 *         }
 */
uint16_t RM_Referee_Ctx_Push(RM_Referee_Ctx_t *ctx,
                             const uint8_t    *data,
                             uint16_t          len,
                             uint32_t          now_ms);

/**
 * @brief  把一帧已通过校验的数据段解码进快照
 * @param  ref      数据快照
 * @param  cmd_id   命令码
 * @param  data     数据段首地址
 * @param  data_len 数据段长度
 * @param  now_ms   当前时间戳(ms)
 * @retval 1：已识别该命令码并更新；0：未知命令码或长度不符
 */
uint8_t RM_Referee_Update(RM_Referee_t  *ref,
                          uint16_t       cmd_id,
                          const uint8_t *data,
                          uint16_t       data_len,
                          uint32_t       now_ms);

/**
 * @brief  查询命令码对应的索引
 * @retval RM_IDX_COUNT 表示不支持该命令码
 */
RM_Cmd_Index_t RM_Cmd_Index_Of(uint16_t cmd_id);

/** @brief 取命令码对应的协议数据段长度，未知返回 0 */
uint16_t RM_Cmd_Data_Len(uint16_t cmd_id);

/**
 * @brief  判断某命令码的数据是否在 timeout_ms 内更新过
 * @retval 1：新鲜；0：超时或从未收到
 */
uint8_t RM_Referee_Is_Fresh(const RM_Referee_t *ref, uint16_t cmd_id, uint32_t now_ms, uint32_t timeout_ms);

/*==============================================================================
 *                          七、通用位域取值工具
 *============================================================================*/

/**
 * @brief  从 32 位位域中取出连续若干位
 * @param  value 位域值
 * @param  start 起始位（0 为最低位）
 * @param  count 位宽，1~32
 * @retval 取出的无符号值
 */
static inline uint32_t RM_Bits_Get(uint32_t value, uint8_t start, uint8_t count)
{
    uint32_t mask;
    if ((count == 0U) || (start >= 32U))
    {
        return 0U;
    }
    if (count >= 32U)
    {
        return value >> start;
    }
    mask = (1U << count) - 1U;
    return (value >> start) & mask;
}

/**
 * @brief  从 64 位位域中取出连续若干位（用于 0x020D 的 sentry_info_3）
 */
static inline uint64_t RM_Bits_Get64(uint64_t value, uint8_t start, uint8_t count)
{
    uint64_t mask;
    if ((count == 0U) || (start >= 64U))
    {
        return 0U;
    }
    if (count >= 64U)
    {
        return value >> start;
    }
    mask = (1ULL << count) - 1ULL;
    return (value >> start) & mask;
}

#ifdef __cplusplus
}
#endif

#endif /* RM_REFEREE_PROTOCOL_H */
