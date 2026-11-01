/**
  ******************************************************************************
  * @file    rm_referee_protocol.c
  * @brief   RoboMaster 2027 机甲大师高校系列赛 通信协议（V1.0.0 / 2026-10-29）
  *          串口协议部分完整实现
  * @note    1) 本文件与 rm_referee_protocol.h 配套，不依赖任何 HAL / RTOS，
  *             可直接移植到任意 MCU。所有结构体尺寸在文件末尾有编译期断言，
  *             与协议不符会直接编译失败。
  *          2) 本文件注释自成一体，按顺序阅读即可理解全部逻辑，不需要来回翻头文件。
  *             每个命令码分支前都写清了「命令码 / 名称 / 发送频率 / 数据段长度 / 关键字段」。
  *          3) 结构体的字段级偏移（每个字段在第几字节、什么单位）看头文件，
  *             本文只写"这一段数据是什么意思、拿来干什么"。
  ******************************************************************************
  *                          帧格式（协议表 1-2，全文通用）
  ******************************************************************************
  *
  *   字节偏移以 SOF 为 0，data 段长度记为 n：
  *
  *   +-----+------------+-----+------+--------+----------+-------+
  *   | SOF |data_length | seq | CRC8 | cmd_id |   data   | CRC16 |
  *   +-----+------------+-----+------+--------+----------+-------+
  *    0      1             3      4       5         7           n-2
  *    1B     2B            1B     1B      2B        nB         2B
  *   |------- frame_header (5B) --------|
  *   |--------------- CRC16 covers up to here ----------------|
  *
  *   - SOF           固定 0xA5，用于帧同步
  *   - data_length   只统计 data 段长度，不含帧头(5)与帧尾(2)，小端
  *   - seq           包序号，0~255 循环，本文件的打包函数允许一直填 0
  *   - CRC8          覆盖前 4 字节（SOF..seq），结果放第 5 字节，用于快速剔除非帧头
  *   - cmd_id        命令码，小端，决定 data 段怎么解释
  *   - CRC16         覆盖 SOF 到 data 末尾，低字节在前（放在 n-2），高字节在后（n-1）
  *
  *   最小帧长 9 字节（data 为空）：5 + 2 + 2
  *   最大帧长 309 字节（data 300 字节，即 0x0310）
  *
  *   为什么帧头单独用一个 CRC8：串口收到的数据里可能有噪声或半帧，先花 4 字节算出
  *   一个 CRC8 就能否掉绝大多数假帧头，避免对每一处 0xA5 都做 300 字节的 CRC16。
  ******************************************************************************
  */

#include "rm_referee_protocol.h"
#include <string.h>

/*==============================================================================
 *                        一、CRC8 / CRC16 查表
 *
 *   两个表都是用标准算法现算出来的（不是从 PDF 手抄的），并与协议附录一的
 *   示例帧逐字节核对过，结果一致。
 *
 *   复核方法（想自己验证就这么做，比对着附录一抄一遍可靠）：
 *     把索引 i 当作初值，空跑 8 个 bit（不喂任何数据），得到的就是 TAB[i]：
 *         for (k = 0; k < 8; k++)
 *             crc = (crc & 1) ? ((crc >> 1) ^ POLY) : (crc >> 1);
 *     CRC8 用 POLY = 0x8C，CRC16 用 POLY = 0x8408，跑完 256 次即为整张表。
 *
 *   所谓"反射实现"= 数据从最低位开始算，因此右移而不是左移，多项式也要反射。
 *     CRC8 ：G(x)=x^8+x^5+x^4+1，反射后为 0x8C，初值 0xFF
 *     CRC16：G(x)=x^16+x^12+x^5+1，反射后为 0x8408，初值 0xFFFF
 *   这两个参数写错一个，算出来的校验值全错，且现象是"帧永远收不进来"。
 *============================================================================*/

/** @brief CRC8 初值，协议规定固定 0xFF（不是常见的 0x00，别改） */
#define RM_CRC8_INIT      0xFFU
/** @brief CRC16 初值，协议规定固定 0xFFFF */
#define RM_CRC16_INIT     0xFFFFU

/** @brief CRC8 查表，索引 = 当前余数 ^ 本次字节 */
static const uint8_t RM_CRC8_TAB[256] =
{
    0x00, 0x5E, 0xBC, 0xE2, 0x61, 0x3F, 0xDD, 0x83, 0xC2, 0x9C, 0x7E, 0x20, 0xA3, 0xFD, 0x1F, 0x41,
    0x9D, 0xC3, 0x21, 0x7F, 0xFC, 0xA2, 0x40, 0x1E, 0x5F, 0x01, 0xE3, 0xBD, 0x3E, 0x60, 0x82, 0xDC,
    0x23, 0x7D, 0x9F, 0xC1, 0x42, 0x1C, 0xFE, 0xA0, 0xE1, 0xBF, 0x5D, 0x03, 0x80, 0xDE, 0x3C, 0x62,
    0xBE, 0xE0, 0x02, 0x5C, 0xDF, 0x81, 0x63, 0x3D, 0x7C, 0x22, 0xC0, 0x9E, 0x1D, 0x43, 0xA1, 0xFF,
    0x46, 0x18, 0xFA, 0xA4, 0x27, 0x79, 0x9B, 0xC5, 0x84, 0xDA, 0x38, 0x66, 0xE5, 0xBB, 0x59, 0x07,
    0xDB, 0x85, 0x67, 0x39, 0xBA, 0xE4, 0x06, 0x58, 0x19, 0x47, 0xA5, 0xFB, 0x78, 0x26, 0xC4, 0x9A,
    0x65, 0x3B, 0xD9, 0x87, 0x04, 0x5A, 0xB8, 0xE6, 0xA7, 0xF9, 0x1B, 0x45, 0xC6, 0x98, 0x7A, 0x24,
    0xF8, 0xA6, 0x44, 0x1A, 0x99, 0xC7, 0x25, 0x7B, 0x3A, 0x64, 0x86, 0xD8, 0x5B, 0x05, 0xE7, 0xB9,
    0x8C, 0xD2, 0x30, 0x6E, 0xED, 0xB3, 0x51, 0x0F, 0x4E, 0x10, 0xF2, 0xAC, 0x2F, 0x71, 0x93, 0xCD,
    0x11, 0x4F, 0xAD, 0xF3, 0x70, 0x2E, 0xCC, 0x92, 0xD3, 0x8D, 0x6F, 0x31, 0xB2, 0xEC, 0x0E, 0x50,
    0xAF, 0xF1, 0x13, 0x4D, 0xCE, 0x90, 0x72, 0x2C, 0x6D, 0x33, 0xD1, 0x8F, 0x0C, 0x52, 0xB0, 0xEE,
    0x32, 0x6C, 0x8E, 0xD0, 0x53, 0x0D, 0xEF, 0xB1, 0xF0, 0xAE, 0x4C, 0x12, 0x91, 0xCF, 0x2D, 0x73,
    0xCA, 0x94, 0x76, 0x28, 0xAB, 0xF5, 0x17, 0x49, 0x08, 0x56, 0xB4, 0xEA, 0x69, 0x37, 0xD5, 0x8B,
    0x57, 0x09, 0xEB, 0xB5, 0x36, 0x68, 0x8A, 0xD4, 0x95, 0xCB, 0x29, 0x77, 0xF4, 0xAA, 0x48, 0x16,
    0xE9, 0xB7, 0x55, 0x0B, 0x88, 0xD6, 0x34, 0x6A, 0x2B, 0x75, 0x97, 0xC9, 0x4A, 0x14, 0xF6, 0xA8,
    0x74, 0x2A, 0xC8, 0x96, 0x15, 0x4B, 0xA9, 0xF7, 0xB6, 0xE8, 0x0A, 0x54, 0xD7, 0x89, 0x6B, 0x35
};

/** @brief CRC16 查表，索引 = (当前余数低字节) ^ 本次字节 */
static const uint16_t RM_CRC16_TAB[256] =
{
    0x0000, 0x1189, 0x2312, 0x329B, 0x4624, 0x57AD, 0x6536, 0x74BF, 0x8C48, 0x9DC1, 0xAF5A, 0xBED3, 0xCA6C, 0xDBE5, 0xE97E, 0xF8F7,
    0x1081, 0x0108, 0x3393, 0x221A, 0x56A5, 0x472C, 0x75B7, 0x643E, 0x9CC9, 0x8D40, 0xBFDB, 0xAE52, 0xDAED, 0xCB64, 0xF9FF, 0xE876,
    0x2102, 0x308B, 0x0210, 0x1399, 0x6726, 0x76AF, 0x4434, 0x55BD, 0xAD4A, 0xBCC3, 0x8E58, 0x9FD1, 0xEB6E, 0xFAE7, 0xC87C, 0xD9F5,
    0x3183, 0x200A, 0x1291, 0x0318, 0x77A7, 0x662E, 0x54B5, 0x453C, 0xBDCB, 0xAC42, 0x9ED9, 0x8F50, 0xFBEF, 0xEA66, 0xD8FD, 0xC974,
    0x4204, 0x538D, 0x6116, 0x709F, 0x0420, 0x15A9, 0x2732, 0x36BB, 0xCE4C, 0xDFC5, 0xED5E, 0xFCD7, 0x8868, 0x99E1, 0xAB7A, 0xBAF3,
    0x5285, 0x430C, 0x7197, 0x601E, 0x14A1, 0x0528, 0x37B3, 0x263A, 0xDECD, 0xCF44, 0xFDDF, 0xEC56, 0x98E9, 0x8960, 0xBBFB, 0xAA72,
    0x6306, 0x728F, 0x4014, 0x519D, 0x2522, 0x34AB, 0x0630, 0x17B9, 0xEF4E, 0xFEC7, 0xCC5C, 0xDDD5, 0xA96A, 0xB8E3, 0x8A78, 0x9BF1,
    0x7387, 0x620E, 0x5095, 0x411C, 0x35A3, 0x242A, 0x16B1, 0x0738, 0xFFCF, 0xEE46, 0xDCDD, 0xCD54, 0xB9EB, 0xA862, 0x9AF9, 0x8B70,
    0x8408, 0x9581, 0xA71A, 0xB693, 0xC22C, 0xD3A5, 0xE13E, 0xF0B7, 0x0840, 0x19C9, 0x2B52, 0x3ADB, 0x4E64, 0x5FED, 0x6D76, 0x7CFF,
    0x9489, 0x8500, 0xB79B, 0xA612, 0xD2AD, 0xC324, 0xF1BF, 0xE036, 0x18C1, 0x0948, 0x3BD3, 0x2A5A, 0x5EE5, 0x4F6C, 0x7DF7, 0x6C7E,
    0xA50A, 0xB483, 0x8618, 0x9791, 0xE32E, 0xF2A7, 0xC03C, 0xD1B5, 0x2942, 0x38CB, 0x0A50, 0x1BD9, 0x6F66, 0x7EEF, 0x4C74, 0x5DFD,
    0xB58B, 0xA402, 0x9699, 0x8710, 0xF3AF, 0xE226, 0xD0BD, 0xC134, 0x39C3, 0x284A, 0x1AD1, 0x0B58, 0x7FE7, 0x6E6E, 0x5CF5, 0x4D7C,
    0xC60C, 0xD785, 0xE51E, 0xF497, 0x8028, 0x91A1, 0xA33A, 0xB2B3, 0x4A44, 0x5BCD, 0x6956, 0x78DF, 0x0C60, 0x1DE9, 0x2F72, 0x3EFB,
    0xD68D, 0xC704, 0xF59F, 0xE416, 0x90A9, 0x8120, 0xB3BB, 0xA232, 0x5AC5, 0x4B4C, 0x79D7, 0x685E, 0x1CE1, 0x0D68, 0x3FF3, 0x2E7A,
    0xE70E, 0xF687, 0xC41C, 0xD595, 0xA12A, 0xB0A3, 0x8238, 0x93B1, 0x6B46, 0x7ACF, 0x4854, 0x59DD, 0x2D62, 0x3CEB, 0x0E70, 0x1FF9,
    0xF78F, 0xE606, 0xD49D, 0xC514, 0xB1AB, 0xA022, 0x92B9, 0x8330, 0x7BC7, 0x6A4E, 0x58D5, 0x495C, 0x3DE3, 0x2C6A, 0x1EF1, 0x0F78
};

/*==============================================================================
 *                          二、CRC 校验实现
 *
 *   每个 CRC 都有三个函数，分工不同，别混用：
 *     XXX_Get    —— 纯计算，不改缓冲区。想自己拼帧时用
 *     XXX_Verify —— 校验一块已经收进来的数据，返回 1/0
 *     XXX_Append —— 算完直接写进缓冲区对应位置，打包时用
 *
 *   长度参数都遵循"包含校验位本身"的约定：
 *     RM_CRC8_Append(buf, 5)  表示 buf 一共 5 字节，前 4 字节是数据，第 5 字节写校验
 *     RM_CRC16_Append(buf, n) 表示 buf 一共 n 字节，前 n-2 是数据，末 2 字节写校验
 *   这个约定跟"data_length 不含帧头帧尾"是呼应的，写调用时注意别多算少算。
 *============================================================================*/

/**
 * @brief  计算 CRC8（帧头用）
 * @param  data 数据首地址
 * @param  len  参与计算的字节数
 * @retval 计算值；data 为 NULL 时返回 0
 * @note   典型的异或查表法：每进一个字节，用"当前余数 ^ 新字节"当索引查表，
 *         查到的值直接成为新的余数。整个过程不做移位，这也是反射 poly 的好处。
 */
uint8_t RM_CRC8_Get(const uint8_t *data, uint32_t len)
{
    uint8_t crc = RM_CRC8_INIT;

    if (data == NULL)
    {
        return 0U;
    }
    while (len-- != 0U)
    {
        crc = RM_CRC8_TAB[crc ^ (*data++)];
    }
    return crc;
}

/**
 * @brief  校验帧头 CRC8
 * @param  frame 帧头首地址，至少可读 5 字节
 * @retval 1 通过；0 失败
 * @note   只算前 4 字节，跟第 5 字节比。解析器就是靠这一句把绝大多数假 0xA5 挡掉的，
 *         因为一个随机字节恰好让 4 字节 CRC8 对上的概率只有 1/256。
 */
uint8_t RM_CRC8_Verify(const uint8_t *frame)
{
    uint8_t expect;

    if (frame == NULL)
    {
        return 0U;
    }
    /* frame_header 共 5 字节：前 4 字节参与计算，第 5 字节为校验值 */
    expect = RM_CRC8_Get(frame, 4U);
    return (expect == frame[4]) ? 1U : 0U;
}

/**
 * @brief  在缓冲区末尾追加 CRC8
 * @param  frame 缓冲区首地址
 * @param  len   缓冲区总长度（含末尾 1 字节校验位）
 * @note   len <= 2 直接返回，是为了挡住"空帧"这种必然写越界的调用。
 */
void RM_CRC8_Append(uint8_t *frame, uint32_t len)
{
    if ((frame == NULL) || (len <= 2U))
    {
        return;
    }
    frame[len - 1U] = RM_CRC8_Get(frame, len - 1U);
}

/**
 * @brief  计算 CRC16（整帧用）
 * @param  data 数据首地址
 * @param  len  参与计算的字节数
 * @retval 计算值；data 为 NULL 时返回初值 0xFFFF（这样调用方一定校验失败，不会误判通过）
 * @note   与 CRC8 的查表方式不同：这里先取余数的高字节与新字节异或当索引，
 *         再把余数右移 8 位后与查表值异或。看着绕，其实就是反射算法的标准写法。
 *         别把它改成 CRC8 那种简化写法，两者不通用。
 */
uint16_t RM_CRC16_Get(const uint8_t *data, uint32_t len)
{
    uint16_t crc = RM_CRC16_INIT;

    if (data == NULL)
    {
        return RM_CRC16_INIT;
    }
    while (len-- != 0U)
    {
        crc = (uint16_t)((crc >> 8) ^ RM_CRC16_TAB[(uint8_t)((crc ^ (*data++)) & 0xFFU)]);
    }
    return crc;
}

/**
 * @brief  校验整帧 CRC16
 * @param  frame 整帧首地址
 * @param  len   整帧长度（含末尾 2 字节校验位）
 * @retval 1 通过；0 失败
 * @note   字节序是最容易出错的地方：协议规定【低字节在前】。
 *         也就是 frame[len-2] 是 crc & 0xFF，frame[len-1] 是 crc >> 8，
 *         与常见的"大端放 CRC"相反。这里必须拆成两个字节分别比较，
 *         不能直接把 &frame[len-2] 强转成 uint16_t 再比——那在 Cortex-M 上
 *         恰好能过，换到大端机器就全错，而且极难查。
 */
uint8_t RM_CRC16_Verify(const uint8_t *frame, uint32_t len)
{
    uint16_t expect;

    if ((frame == NULL) || (len <= 2U))
    {
        return 0U;
    }
    /* 整帧除末尾 2 字节外参与计算；校验值低字节在前 */
    expect = RM_CRC16_Get(frame, len - 2U);
    if (((uint8_t)(expect & 0xFFU) != frame[len - 2U]) ||
        ((uint8_t)((expect >> 8) & 0xFFU) != frame[len - 1U]))
    {
        return 0U;
    }
    return 1U;
}

/**
 * @brief  在缓冲区末尾追加 CRC16（低字节在前）
 * @param  frame 缓冲区首地址
 * @param  len   缓冲区总长度（含末尾 2 字节校验位）
 */
void RM_CRC16_Append(uint8_t *frame, uint32_t len)
{
    uint16_t crc;

    if ((frame == NULL) || (len <= 2U))
    {
        return;
    }
    crc = RM_CRC16_Get(frame, len - 2U);
    frame[len - 2U] = (uint8_t)(crc & 0xFFU);
    frame[len - 1U] = (uint8_t)((crc >> 8) & 0xFFU);
}

/*==============================================================================
 *                          三、帧打包
 *============================================================================*/

/**
 * @brief  把一段数据打成一帧完整合法的裁判系统数据帧
 * @param  out       输出缓冲区
 * @param  out_size  输出缓冲区容量，必须 >= data_len + 9
 * @param  cmd_id    命令码（RM_CMD_xxx）
 * @param  data      数据段首地址；data_len 为 0 时可传 NULL
 * @param  data_len  数据段长度，最大 300
 * @param  seq       包序号 0~255，对端一般不校验，可以恒填 0
 * @retval 整帧长度（= data_len + 9）；0 表示参数非法或缓冲区不够
 *
 * @note   内部按这个顺序拼，顺序不能换（CRC8 必须在 cmd_id 之前算，
 *         CRC16 必须在整帧都填好之后算）：
 *           1. 写 SOF、data_length(小端)、seq 到 out[0..3]
 *           2. 算 CRC8 写 out[4]        ← 此时前 4 字节已经就位
 *           3. 写 cmd_id(小端) 到 out[5..6]
 *           4. memcpy 数据段到 out[7..]
 *           5. 算 CRC16 写 out[total-2..total-1]
 *
 * @note   第 2 步之后才写 cmd_id 是故意的：CRC8 只覆盖帧头 4 字节，
 *         提前算掉可以少一次遍历。
 *
 * @note   返回 0 的三种情况都会把 out 保持不动（连半帧都不写），
 *         所以调用方判断返回值即可决定要不要真的发出去。
 */
uint16_t RM_Frame_Pack(uint8_t    *out,
                       uint16_t    out_size,
                       uint16_t    cmd_id,
                       const void *data,
                       uint16_t    data_len,
                       uint8_t     seq)
{
    uint16_t total;

    /* 长度超过协议上限直接拒绝，否则 data_length 字段会溢出成错误的值 */
    if ((out == NULL) || (data_len > RM_MAX_DATA_LEN))
    {
        return 0U;
    }
    /* 有长度却没指针，属于调用方写错了，不要 memcpy 到空地址 */
    if ((data == NULL) && (data_len != 0U))
    {
        return 0U;
    }
    total = (uint16_t)(data_len + RM_MIN_FRAME_LEN);
    if (out_size < total)
    {
        return 0U;
    }

    /* ---------- 1. frame_header 前 4 字节 ---------- */
    out[0] = RM_SOF;
    out[1] = (uint8_t)(data_len & 0xFFU);        /* data_length 低字节 */
    out[2] = (uint8_t)((data_len >> 8) & 0xFFU); /* data_length 高字节 */
    out[3] = seq;
    RM_CRC8_Append(out, 5U);                     /* 写入 CRC8 到 out[4] */

    /* ---------- 2. cmd_id：小端，低字节在前 ---------- */
    out[5] = (uint8_t)(cmd_id & 0xFFU);
    out[6] = (uint8_t)((cmd_id >> 8) & 0xFFU);

    /* ---------- 3. 数据段 ---------- */
    if (data_len != 0U)
    {
        memcpy(&out[7], data, data_len);
    }

    /* ---------- 4. frame_tail：CRC16，低字节在前 ---------- */
    RM_CRC16_Append(out, total);
    return total;
}

/*==============================================================================
 *                          四、流式解析器
 *
 *   解决的问题：串口是字节流，DMA/中断每次给你的长度是随机的——
 *   可能一次来 3 帧，也可能半帧就断了（比如 200ms 链路上出现空窗），
 *   下一次的数据必须跟前一次的残尾拼起来才能还原出一帧。
 *
 *   做法：内部维护一块 512 字节的缓冲区 p->buf 和已存长度 p->len。
 *      Push()   —— 把新数据 memcpy 到缓冲区尾部
 *      handle() —— 从缓冲区头部开始，能切几帧切几帧，切完把没消费的字节
 *                  memmove 到缓冲区开头，等下批数据继续拼
 *
 *   残帧的处理是这个模块最关键的细节，见 rm_parser_handle() 第 4 步的注释。
 *============================================================================*/

/**
 * @brief  初始化解析器（清零，主要是把 len 归 0）
 */
void RM_Parser_Init(RM_Parser_t *parser)
{
    if (parser == NULL)
    {
        return;
    }
    memset(parser, 0, sizeof(RM_Parser_t));
}

/**
 * @brief 内部函数：在缓冲区中尽可能多地切出合法帧
 * @param  p    解析器
 * @param  cb   每切出一帧调用一次
 * @param  user 回调透传参数
 * @retval 本次切出的帧数
 *
 * @note  主循环的退出条件 `pos + 9 <= len` 意思是"剩下的字节还不够一个最小帧"，
 *        此时无论内容是什么都不可能再切出完整帧，留着给下次即可。
 *
 * @note  失败后一律 pos++ 而不是 pos += total：因为一旦失败就说明
 *        "我们对帧边界的判断是错的"，只能一个字节一个字节地往前试探，
 *        重新找下一个 0xA5。这叫滑动重同步（sliding resync），是字节流
 *        解析的标准做法——好处是任何数据错乱都能自愈，代价是坏数据多时
 *        循环次数会增加，但由于每步只做 4 字节 CRC8，实际开销很小。
 */
static uint16_t rm_parser_handle(RM_Parser_t *p, RM_Frame_Handler_t cb, void *user)
{
    uint16_t pos    = 0U;
    uint16_t frames = 0U;

    while ((uint32_t)pos + RM_MIN_FRAME_LEN <= (uint32_t)p->len)
    {
        uint16_t data_len;
        uint16_t total;
        uint16_t cmd_id;

        /* 1. 帧头必须是 0xA5，否则向前滑动一个字节重新同步 */
        if (p->buf[pos] != RM_SOF)
        {
            pos++;
            continue;
        }

        /* 2. 帧头 CRC8 校验：否掉"看起来像帧头其实不是"的噪声。
              走到这里说明该位置是 0xA5 但 CRC8 不对，属于假帧头或半帧，
              crc_err_cnt 自增后继续往后找。 */
        if (RM_CRC8_Verify(&p->buf[pos]) == 0U)
        {
            p->crc_err_cnt++;
            pos++;
            continue;
        }

        /* 3. 取数据段长度并做范围检查。
              data_length 是协议说了算的，如果超过 300 说明这个"帧头"
              本身就不可信（可能是 4 字节 CRC8 碰巧对上），直接滑动。 */
        data_len = (uint16_t)((uint16_t)p->buf[pos + 1U] |
                              ((uint16_t)p->buf[pos + 2U] << 8));
        if (data_len > RM_MAX_DATA_LEN)
        {
            pos++;
            continue;
        }

        total = (uint16_t)(data_len + RM_MIN_FRAME_LEN);

        /* 4. 数据还没收齐，保留现场等下一次 Push。
              注意这里是 break 而不是 continue——因为帧头已经通过 CRC8 了，
              可信度很高，只是后面的数据还在路上。此时必须跳出整个循环，
              让 pos 停在帧头位置，下面第 7 步就会把这半帧留在缓冲区里，
              等下次数据到达时从同一位置继续判断。
              如果这里误写成 continue，半帧就会被跳过，那一帧就永久丢了。 */
        if ((uint32_t)pos + total > (uint32_t)p->len)
        {
            break;
        }

        /* 5. 整帧 CRC16 校验：到这一步才第一次检查数据内容有没有错。
              失败说明数据在传输中被改坏了，滑动一位重新找帧头。 */
        if (RM_CRC16_Verify(&p->buf[pos], total) == 0U)
        {
            p->crc_err_cnt++;
            pos++;
            continue;
        }

        /* 6. 校验通过，取出 cmd_id 并回调分发。
              data 指针直接指向缓冲区内部（pos+7），不拷贝——
              回调里要保存数据的话请自己 memcpy，函数返回后这块内存会被覆盖。 */
        cmd_id = (uint16_t)((uint16_t)p->buf[pos + 5U] |
                            ((uint16_t)p->buf[pos + 6U] << 8));
        p->frame_ok_cnt++;
        frames++;
        if (cb != NULL)
        {
            cb(user, cmd_id, &p->buf[pos + 7U], data_len);
        }
        pos = (uint16_t)(pos + total);
    }

    /* 7. 丢弃已消费的字节，剩余部分保留到下次拼接。
          用 memmove 而不是 memcpy：源和目的在同一块缓冲区且可能重叠。 */
    if (pos != 0U)
    {
        if ((uint32_t)pos < (uint32_t)p->len)
        {
            memmove(p->buf, &p->buf[pos], (size_t)(p->len - pos));
        }
        p->len = (uint16_t)(p->len - pos);
    }
    return frames;
}

/**
 * @brief  向解析器送入一段数据
 * @param  parser 解析器
 * @param  data   本次收到的数据（HAL 的 uart_buf）
 * @param  len    本次收到的字节数（HAL_UARTEx_RxEventCallback 的 Size 参数）
 * @param  cb     每解析出一个合法帧调用一次，可为 NULL（只统计不处理）
 * @param  user   回调透传参数，通常传 RM_Referee_Ctx_t*
 * @retval 本次新解析出的合法帧数
 *
 * @note   调用频率：每收到一次串口数据就调一次即可，不要自己攒。
 *         攒数据反而会让延迟变大，本函数内部已经在做拼接了。
 */
uint16_t RM_Parser_Push(RM_Parser_t       *parser,
                        const uint8_t     *data,
                        uint16_t           len,
                        RM_Frame_Handler_t cb,
                        void              *user)
{
    if ((parser == NULL) || (data == NULL) || (len == 0U))
    {
        return 0U;
    }

    /* 缓冲区装不下就先清空，避免残帧无限累积导致永久错位。
       触发条件是"上次的残帧 + 本次数据"超过 512 字节，正常情况不会发生
       （单帧最大 309，缓冲区 512 足够装一帧半）；一旦发生说明前面
       累积了大量垃圾字节，与其继续拼不如直接从干净状态重新找帧头。 */
    if ((uint32_t)parser->len + (uint32_t)len > (uint32_t)RM_PARSER_BUF_SIZE)
    {
        parser->drop_cnt += parser->len;
        parser->len = 0U;
    }
    /* 单次喂入超过缓冲区的极端情况（比如 len 传错成了几 KB），直接丢弃。
       注意这一步放在 memcpy 之前，否则下面越界写。 */
    if (len > RM_PARSER_BUF_SIZE)
    {
        parser->drop_cnt += len;
        return 0U;
    }

    memcpy(&parser->buf[parser->len], data, len);
    parser->len = (uint16_t)(parser->len + len);

    return rm_parser_handle(parser, cb, user);
}

/*==============================================================================
 *                      五、命令码 -> 索引 / 数据段长度映射
 *
 *   为什么要这两张表：外部只拿到一个 cmd_id（uint16_t），
 *   需要快速知道"这个命令码我支不支持"和"它的数据段该多长"，
 *   但 C 没法用 cmd_id 直接当下标（0x0A06 和 0x0001 差了 2500 多），
 *   所以做了「命令码 → 密集索引」的映射，索引范围 0~RM_IDX_COUNT-1。
 *
 *   三张表的顺序必须严格一致：
 *     RM_Cmd_Index_t 枚举  ->  RM_Cmd_Id_Table[]  ->  RM_Cmd_Len_Table[]
 *   想加一个新命令码，三处都要改，否则 RM_Referee_Update 会把数据写错位置。
 *============================================================================*/

/** @brief 命令码表，索引顺序必须与 RM_Cmd_Index_t 严格一致 */
static const uint16_t RM_Cmd_Id_Table[RM_IDX_COUNT] =
{
    RM_CMD_GAME_STATUS,
    RM_CMD_GAME_RESULT,
    RM_CMD_GAME_ROBOT_HP,
    RM_CMD_EVENT_DATA,
    RM_CMD_REFEREE_WARNING,
    RM_CMD_DART_INFO,
    RM_CMD_ROBOT_STATUS,
    RM_CMD_POWER_HEAT_DATA,
    RM_CMD_ROBOT_POS,
    RM_CMD_BUFF,
    RM_CMD_HURT_DATA,
    RM_CMD_SHOOT_DATA,
    RM_CMD_PROJECTILE_ALLOWANCE,
    RM_CMD_RFID_STATUS,
    RM_CMD_DART_CLIENT_CMD,
    RM_CMD_GROUND_ROBOT_POSITION,
    RM_CMD_RADAR_MARK_DATA,
    RM_CMD_SENTRY_INFO,
    RM_CMD_RADAR_INFO,
    RM_CMD_ROBOT_INTERACTION,
    RM_CMD_MAP_COMMAND,
    RM_CMD_MAP_ROBOT_DATA,
    RM_CMD_MAP_DATA,
    RM_CMD_CUSTOM_INFO,
    RM_CMD_ROBOT_CUSTOM_DATA,
    RM_CMD_CUSTOM_CONTROL,
    RM_CMD_RADAR_ROBOT_POSITION,
    RM_CMD_RADAR_ROBOT_HP,
    RM_CMD_RADAR_ROBOT_PROJECTILE,
    RM_CMD_RADAR_GLOBAL_INFO,
    RM_CMD_RADAR_ROBOT_BUFF,
    RM_CMD_RADAR_KEY
};

/**
 * @brief 各命令码的协议数据段长度，顺序同上
 * @note  这些值和对应结构体的 sizeof 是相等的，文件末尾有编译期断言保证这一点。
 *        之所以还要单独列一张表，是因为按 cmd_id 查长度时不需要知道具体类型
 *        （例如写一个通用的"收到没见过的帧就打印长度"的调试回调）。
 */
static const uint16_t RM_Cmd_Len_Table[RM_IDX_COUNT] =
{
    11U,   /* 0x0001 比赛状态                  */
    1U,    /* 0x0002 比赛结果                  */
    24U,   /* 0x0003 机器人血量                */
    8U,    /* 0x0101 场地事件                  */
    3U,    /* 0x0104 裁判警告                  */
    3U,    /* 0x0105 飞镖发射数据              */
    17U,   /* 0x0201 机器人性能体系            */
    14U,   /* 0x0202 缓冲能量与射击热量        */
    12U,   /* 0x0203 机器人位置                */
    7U,    /* 0x0204 机器人增益                */
    7U,    /* 0x0206 伤害状态                  */
    7U,    /* 0x0207 实时射击数据              */
    8U,    /* 0x0208 允许发弹量与金币          */
    6U,    /* 0x0209 RFID 模块状态             */
    6U,    /* 0x020A 飞镖选手端指令            */
    40U,   /* 0x020B 地面机器人位置(给哨兵)    */
    2U,    /* 0x020C 雷达标记进度              */
    14U,   /* 0x020D 哨兵自主决策同步          */
    8U,    /* 0x020E 雷达自主决策同步          */
    118U,  /* 0x0301 机器人交互(6 头+112 内容) */
    12U,   /* 0x0303 小地图交互指令            */
    48U,   /* 0x0305 雷达数据(给选手端)        */
    105U,  /* 0x0307 路径数据(给选手端)        */
    34U,   /* 0x0308 机器人自定义消息(UTF-16)  */
    300U,  /* 0x0310 机器人 -> 自定义终端      */
    60U,   /* 0x0311 自定义终端 -> 机器人      */
    24U,   /* 0x0A01 对方机器人坐标            */
    12U,   /* 0x0A02 对方机器人血量            */
    10U,   /* 0x0A03 对方机器人发弹量          */
    12U,   /* 0x0A04 对方宏观状态              */
    47U,   /* 0x0A05 对方增益效果              */
    6U     /* 0x0A06 对方干扰波密钥            */
};

/**
 * @brief  查询命令码对应的索引
 * @param  cmd_id 命令码
 * @retval 索引；返回 RM_IDX_COUNT 表示不支持该命令码
 * @note   线性查找 32 项。在 168MHz 的 F407 上约几百个周期，
 *         相对 10Hz 的收包频率可以忽略，所以没有做二分或哈希。
 */
RM_Cmd_Index_t RM_Cmd_Index_Of(uint16_t cmd_id)
{
    uint8_t i;

    for (i = 0U; i < (uint8_t)RM_IDX_COUNT; i++)
    {
        if (RM_Cmd_Id_Table[i] == cmd_id)
        {
            return (RM_Cmd_Index_t)i;
        }
    }
    return RM_IDX_COUNT;
}

/**
 * @brief  取命令码对应的协议数据段长度
 * @param  cmd_id 命令码
 * @retval 数据段字节数；未知命令码返回 0
 */
uint16_t RM_Cmd_Data_Len(uint16_t cmd_id)
{
    RM_Cmd_Index_t idx = RM_Cmd_Index_Of(cmd_id);

    if (idx >= RM_IDX_COUNT)
    {
        return 0U;
    }
    return RM_Cmd_Len_Table[idx];
}

/*==============================================================================
 *                          六、数据快照
 *
 *   快照的含义：每种命令码只保留"最新一帧"，收到新帧就整段覆盖。
 *   这样上层随时读 ref->xxx 都是最新值，不用关心帧什么时候到。
 *   代价是没有历史，要历史（比如画血量曲线）就得自己在外层缓存。
 *
 *   配套的三个数组（索引与上面两张表一致）：
 *     update_time[i]  最近一次更新的时刻(ms)，0 表示从未收到
 *     data_len[i]     最近一帧的数据段长度（0x0301/0x0310/0x0311 会变）
 *     frame_count[i]  累计帧数，用来判断某条命令是不是真的在发
 *============================================================================*/

/**
 * @brief  初始化数据快照（全部清零）
 * @note   清零后 update_time[] 全为 0，RM_Referee_Is_Fresh() 会据此返回"不新鲜"，
 *         所以上电后不需要额外初始化就能安全调用查询函数。
 */
void RM_Referee_Init(RM_Referee_t *ref)
{
    if (ref == NULL)
    {
        return;
    }
    memset(ref, 0, sizeof(RM_Referee_t));
}

/**
 * @brief  把一帧已通过 CRC 校验的数据段解码进快照
 * @param  ref      数据快照
 * @param  cmd_id   命令码
 * @param  data     数据段首地址（指向解析器缓冲区内部，本函数只读不写）
 * @param  data_len 数据段长度
 * @param  now_ms   当前时间戳(ms)，用于记录 update_time
 * @retval 1 已识别该命令码并更新；0 未知命令码或长度不符
 *
 * @note   32 个分支看起来重复，但每个都只做三件事：
 *           ① need = sizeof(对应结构体)
 *           ② if (data_len < need) return 0;      —— 长度不足就拒绝，防越界读
 *           ③ memcpy 到快照对应成员
 *         这样写的好处是每个结构体成员一一对应，出问题时一眼能看出是哪条命令。
 *         用宏来压缩代码反而会让调试时看不到具体变量，不划算。
 *
 * @note   为什么用 memcpy 而不是把 data 强转成结构体指针再赋值：
 *         解析器传进来的地址不保证按 4 字节对齐（帧头 9 字节 + 变长数据），
 *         Cortex-M0/M0+ 上非对齐访问会 HardFault，M4 虽然支持但也会慢。
 *         memcpy 由编译器内联成字节拷贝，任何对齐都安全。
 *
 * @note   三个变长命令（0x0301 / 0x0310 / 0x0311）不走 ② 的严格长度判断，
 *         因为它们的数据段长度本身是可变的，具体见各自分支的注释。
 */
uint8_t RM_Referee_Update(RM_Referee_t  *ref,
                          uint16_t       cmd_id,
                          const uint8_t *data,
                          uint16_t       data_len,
                          uint32_t       now_ms)
{
    RM_Cmd_Index_t idx;
    uint16_t       need;

    if ((ref == NULL) || (data == NULL))
    {
        return 0U;
    }

    /* 逐条解码：长度不足直接拒绝，避免越界读 */
    switch (cmd_id)
    {
    /* 0x0001 比赛状态             1Hz      11B
       比赛类型(game_type)、当前阶段(game_progress)、阶段剩余秒数、NTP 时间戳 */
    case RM_CMD_GAME_STATUS:
        need = (uint16_t)sizeof(RM_Game_Status_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->game_status, data, need);
        idx = RM_IDX_GAME_STATUS;
        break;

    /* 0x0002 比赛结果             触发     1B
       只有 winner 一个字节：0 平局 / 1 红方胜 / 2 蓝方胜 */
    case RM_CMD_GAME_RESULT:
        need = (uint16_t)sizeof(RM_Game_Result_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->game_result, data, need);
        idx = RM_IDX_GAME_RESULT;
        break;

    /* 0x0003 机器人血量           3Hz      24B
       己方 1/3/4/7 号血量、R/B 前哨血量、双方基地血量、双方控制度、
       双方总伤害差。未上场/被罚下的机器人血量按 0 处理 */
    case RM_CMD_GAME_ROBOT_HP:
        need = (uint16_t)sizeof(RM_Game_Robot_HP_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->game_robot_hp, data, need);
        idx = RM_IDX_GAME_ROBOT_HP;
        break;

    /* 0x0101 场地事件             1Hz      8B
       两个 32 位位域：各增益点归属、大小能量机关状态、制高点、中央高地、
       前哨/基地阵地控制状态、飞镖击中记录、地形跨越（RMUL 专用位）。
       用 RM_Bits_Get() 按位取值，位定义见头文件 */
    case RM_CMD_EVENT_DATA:
        need = (uint16_t)sizeof(RM_Event_Data_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->event_data, data, need);
        idx = RM_IDX_EVENT_DATA;
        break;

    /* 0x0104 裁判警告             1Hz/触发 3B
       判罚等级(1 双方黄牌/2 黄牌/3 红牌/4 判负)、违规机器人 ID、该等级违规次数 */
    case RM_CMD_REFEREE_WARNING:
        need = (uint16_t)sizeof(RM_Referee_Warning_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->referee_warning, data, need);
        idx = RM_IDX_REFEREE_WARNING;
        break;

    /* 0x0105 飞镖发射数据         1Hz      3B
       发射剩余秒数、飞镖状态位域（最近击中目标、对方累计被击中次数、当前选定目标） */
    case RM_CMD_DART_INFO:
        need = (uint16_t)sizeof(RM_Dart_Info_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->dart_info, data, need);
        idx = RM_IDX_DART_INFO;
        break;

    /* 0x0201 机器人性能体系       10Hz     17B
       本机 ID、等级、当前/上限血量、枪口冷却值、热量上限、底盘功率上限、
       初速度上限(m/s)、三个电源输出口状态位。功率控制与超热判断主要看这条 */
    case RM_CMD_ROBOT_STATUS:
        need = (uint16_t)sizeof(RM_Robot_Status_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->robot_status, data, need);
        idx = RM_IDX_ROBOT_STATUS;
        break;

    /* 0x0202 缓冲能量与热量       10Hz     14B
       缓冲能量(J)、17mm 枪口热量、42mm 枪口热量。前 8 字节是保留位 */
    case RM_CMD_POWER_HEAT_DATA:
        need = (uint16_t)sizeof(RM_Power_Heat_Data_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->power_heat_data, data, need);
        idx = RM_IDX_POWER_HEAT_DATA;
        break;

    /* 0x0203 机器人位置           1Hz      12B
       x/y 坐标(单位 m)、测速模块朝向(度，正北为 0)。定位精度有限，别拿来做闭环 */
    case RM_CMD_ROBOT_POS:
        need = (uint16_t)sizeof(RM_Robot_Pos_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->robot_pos, data, need);
        idx = RM_IDX_ROBOT_POS;
        break;

    /* 0x0204 机器人增益           3Hz      7B
       回血(%)、冷却(x/s)、防御(%)、负防御(%)、攻击(%)。都是直接百分比数值 */
    case RM_CMD_BUFF:
        need = (uint16_t)sizeof(RM_Buff_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->buff, data, need);
        idx = RM_IDX_BUFF;
        break;

    /* 0x0206 伤害状态             触发     7B
       扣血来源装甲 ID、扣血原因(弹丸/装甲离线/电容离线/撞击)、
       命中事件序号(每发 +1)、命中位置 x/y(单位 mm，相对装甲面左下角) */
    case RM_CMD_HURT_DATA:
        need = (uint16_t)sizeof(RM_Hurt_Data_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->hurt_data, data, need);
        idx = RM_IDX_HURT_DATA;
        break;

    /* 0x0207 实时射击数据         触发     7B
       弹丸类型(1 17mm/2 42mm)、发射机构 ID、射速(Hz)、初速度(m/s)。
       自瞄/弹道补偿要用 initial_speed */
    case RM_CMD_SHOOT_DATA:
        need = (uint16_t)sizeof(RM_Shoot_Data_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->shoot_data, data, need);
        idx = RM_IDX_SHOOT_DATA;
        break;

    /* 0x0208 允许发弹量与金币     10Hz     8B
       17mm 允许发弹量、42mm 允许发弹量、剩余金币、堡垒增益点提供的储备发弹量 */
    case RM_CMD_PROJECTILE_ALLOWANCE:
        need = (uint16_t)sizeof(RM_Projectile_Allowance_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->projectile_allowance, data, need);
        idx = RM_IDX_PROJECTILE_ALLOWANCE;
        break;

    /* 0x0209 RFID 模块状态        3Hz      6B
       两个位域，每个 bit 表示是否检测到对应增益点的 RFID 卡。
       注意：赛外即使检测到也返回 0，台架测试别用它判断读卡器好坏 */
    case RM_CMD_RFID_STATUS:
        need = (uint16_t)sizeof(RM_Rfid_Status_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->rfid_status, data, need);
        idx = RM_IDX_RFID_STATUS;
        break;

    /* 0x020A 飞镖选手端指令       3Hz      6B
       发射站开闭状态(0 已开启/1 关闭/2 正在开关)、切换目标时刻、最后发射时刻。
       后两个字段是"比赛剩余秒数"，不是时间戳 */
    case RM_CMD_DART_CLIENT_CMD:
        need = (uint16_t)sizeof(RM_Dart_Client_Cmd_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->dart_client_cmd, data, need);
        idx = RM_IDX_DART_CLIENT_CMD;
        break;

    /* 0x020B 地面机器人位置       1Hz      40B
       己方 1/3/4 号坐标(单位 m)，只发给哨兵。中间夹着 4 个保留 float */
    case RM_CMD_GROUND_ROBOT_POSITION:
        need = (uint16_t)sizeof(RM_Ground_Robot_Position_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->ground_robot_position, data, need);
        idx = RM_IDX_GROUND_ROBOT_POSITION;
        break;

    /* 0x020C 雷达标记进度         1Hz      2B
       16 位位域：对方/己方各机器人标记进度是否达阈值(对方 100、己方 50 送 1) */
    case RM_CMD_RADAR_MARK_DATA:
        need = (uint16_t)sizeof(RM_Radar_Mark_Data_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->radar_mark_data, data, need);
        idx = RM_IDX_RADAR_MARK_DATA;
        break;

    /* 0x020D 哨兵决策同步         1Hz      14B
       已兑换发弹量、远程兑换次数、能否确认/兑换复活、脱战状态、当前姿态、
       各姿态弱化前剩余秒数。最后一个 64 位字段用 RM_Bits_Get64() 拆 */
    case RM_CMD_SENTRY_INFO:
        need = (uint16_t)sizeof(RM_Sentry_Info_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->sentry_info, data, need);
        idx = RM_IDX_SENTRY_INFO;
        break;

    /* 0x020E 雷达决策同步         1Hz      8B
       双倍易伤机会数、对方是否正被双倍易伤、己方加密等级(1~3)、能否改密钥、
       装甲加固区域圆心与半径(单位 mm) */
    case RM_CMD_RADAR_INFO:
        need = (uint16_t)sizeof(RM_Radar_Info_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->radar_info, data, need);
        idx = RM_IDX_RADAR_INFO;
        break;

    /* 0x0301 机器人交互           上限30Hz 6+x B (x<=112)
       这是唯一一条"数据段里还有子命令"的命令：前 6 字节是子内容 ID、
       发送者 ID、接收者 ID，后面的 user_data 要按子内容 ID 二次解释
       （0x0100 删图层 / 0x0101~0x0104 画图形 / 0x0110 画字符 /
         0x0120 哨兵决策 / 0x0121 雷达决策）。

       长度处理与其它命令不同：
         - 最少要求 6 字节（三个头字段），少于此值说明帧本身就不对
         - user_data 长度可变，所以先整体清零再按实际长度拷贝，
           保证"上一帧的长内容不会残留在本帧的尾部"，上层读到的多余字节一定是 0
         - 超过 112 的部分截断（协议上限），不会越界写 */
    case RM_CMD_ROBOT_INTERACTION:
        need = (uint16_t)sizeof(RM_Robot_Interaction_Data_t);
        if (data_len < 6U) { return 0U; }
        memset(&ref->robot_interaction, 0, need);
        memcpy(&ref->robot_interaction, data,
               (data_len < need) ? data_len : need);
        idx = RM_IDX_ROBOT_INTERACTION;
        break;

    /* 0x0303 小地图交互           触发     12B
       点击的目标坐标(单位 m)、云台手按下的键盘键值、目标机器人 ID、来源选手端 ID。
       注意服务器会以 100ms 间隔补发 4 次、之后 1Hz 重发最后一次，
       所以同一条指令会收到多次，做"点击一次放一次"的逻辑要自己去重 */
    case RM_CMD_MAP_COMMAND:
        need = (uint16_t)sizeof(RM_Map_Command_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->map_command, data, need);
        idx = RM_IDX_MAP_COMMAND;
        break;

    /* 0x0305 雷达数据给选手端     上限5Hz  48B
       双方 1/3/4/7 号的坐标，单位 cm。x、y 同时为 0 表示这台机器人没有坐标 */
    case RM_CMD_MAP_ROBOT_DATA:
        need = (uint16_t)sizeof(RM_Map_Robot_Data_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->map_robot_data, data, need);
        idx = RM_IDX_MAP_ROBOT_DATA;
        break;

    /* 0x0307 路径数据             上限1Hz  105B
       意图(攻击/防守/移动)、路径起点、49 个相对上一点的增量点(单位 dm)、发送者 ID。
       增量是 int8，负值正常，别当无符号用 */
    case RM_CMD_MAP_DATA:
        need = (uint16_t)sizeof(RM_Map_Data_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->map_data, data, need);
        idx = RM_IDX_MAP_DATA;
        break;

    /* 0x0308 机器人自定义消息     上限3Hz  34B
       收发方 ID + 30 字节 UTF-16 文本（支持中文，注意大小端）。
       目标是选手端界面，不是自定义终端 */
    case RM_CMD_CUSTOM_INFO:
        need = (uint16_t)sizeof(RM_Custom_Info_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->custom_info, data, need);
        idx = RM_IDX_CUSTOM_INFO;
        break;

    /* 0x0310 机器人 -> 自定义终端 上限50Hz 300B
       纯自定义，内容由你自己定义，官方只保证 300 字节原样送到图传链路。
       到了 PC 侧就是 MQTT 的 CustomByteBlock 主题。

       长度处理：只要 >=1 字节就收，先清零再按实际长度拷贝，
       这样"这次只发了 20 字节"时后面 280 字节一定是 0，不会读到上次的残留。 */
    case RM_CMD_ROBOT_CUSTOM_DATA:
        need = (uint16_t)sizeof(RM_Robot_Custom_Data_t);
        if (data_len < 1U) { return 0U; }
        memset(&ref->robot_custom_data, 0, need);
        memcpy(&ref->robot_custom_data, data,
               (data_len < need) ? data_len : need);
        idx = RM_IDX_ROBOT_CUSTOM_DATA;
        break;

    /* 0x0311 自定义终端 -> 机器人 上限75Hz 60B
       同样纯自定义，PC 侧对应 CustomControl 主题。
       注意：PC 的键鼠输入也走这条命令下发，但协议没有定义键鼠在那 60 字节里
       怎么排布，所以本文件只负责把 60 字节原样收下来，不做键鼠解析。 */
    case RM_CMD_CUSTOM_CONTROL:
        need = (uint16_t)sizeof(RM_Custom_Control_t);
        if (data_len < 1U) { return 0U; }
        memset(&ref->custom_control, 0, need);
        memcpy(&ref->custom_control, data,
               (data_len < need) ? data_len : need);
        idx = RM_IDX_CUSTOM_CONTROL;
        break;

    /* 0x0A01 对方机器人坐标       10Hz     24B
       雷达无线链路下来，对方 1/3/4/7 号坐标，单位 cm，0 表示未检测到 */
    case RM_CMD_RADAR_ROBOT_POSITION:
        need = (uint16_t)sizeof(RM_Radar_Robot_Position_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->radar_robot_position, data, need);
        idx = RM_IDX_RADAR_ROBOT_POSITION;
        break;

    /* 0x0A02 对方机器人血量       10Hz     12B
       雷达无线链路，对方 1/3/4/7 号血量 */
    case RM_CMD_RADAR_ROBOT_HP:
        need = (uint16_t)sizeof(RM_Radar_Robot_HP_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->radar_robot_hp, data, need);
        idx = RM_IDX_RADAR_ROBOT_HP;
        break;

    /* 0x0A03 对方发弹量           10Hz     10B
       雷达无线链路，对方 1/3/4/7 号允许发弹量，用来估算对面还剩多少输出 */
    case RM_CMD_RADAR_ROBOT_PROJECTILE:
        need = (uint16_t)sizeof(RM_Radar_Robot_Projectile_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->radar_robot_projectile, data, need);
        idx = RM_IDX_RADAR_ROBOT_PROJECTILE;
        break;

    /* 0x0A04 对方宏观状态         10Hz     12B
       对方剩余/累计金币 + 两个 32 位位域（增益点归属、制高点、中央高地、
       前哨/基地阵地控制、地形跨越） */
    case RM_CMD_RADAR_GLOBAL_INFO:
        need = (uint16_t)sizeof(RM_Radar_Global_Info_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->radar_global_info, data, need);
        idx = RM_IDX_RADAR_GLOBAL_INFO;
        break;

    /* 0x0A05 对方增益效果         10Hz     47B
       对方 1/3/4 号与哨兵的增益数值、哨兵姿态、各机器人存活状态
       (0 存活/1 战亡/2 无敌不虚弱/3 无敌且虚弱)、对方装甲加固圆心与半径 */
    case RM_CMD_RADAR_ROBOT_BUFF:
        need = (uint16_t)sizeof(RM_Radar_Robot_Buff_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->radar_robot_buff, data, need);
        idx = RM_IDX_RADAR_ROBOT_BUFF;
        break;

    /* 0x0A06 对方干扰波密钥       10Hz     6B
       6 个字节都是 ASCII 字母或数字，直接当 char[6] 打印即可 */
    case RM_CMD_RADAR_KEY:
        need = (uint16_t)sizeof(RM_Radar_Key_t);
        if (data_len < need) { return 0U; }
        memcpy(&ref->radar_key, data, need);
        idx = RM_IDX_RADAR_KEY;
        break;

    default:
        /* 未知命令码：可能协议新增了命令，也可能只是噪声帧刚好通过了 CRC
           （概率 1/65536），忽略即可，不要在这里打日志刷屏 */
        return 0U;
    }

    /* 三个附加信息统一在这里写，省得每个分支重复三行 */
    ref->update_time[idx] = now_ms;
    ref->data_len[idx]    = data_len;
    ref->frame_count[idx]++;

    return 1U;
}

/**
 * @brief  判断某命令码的数据是否新鲜
 * @param  ref        数据快照
 * @param  cmd_id     命令码
 * @param  now_ms     当前时间戳(ms)
 * @param  timeout_ms 超时门限(ms)
 * @retval 1 在 timeout_ms 内更新过；0 超时或从未收到
 *
 * @note   典型用法：给超时门限留 3~5 个发送周期。比如 0x0201 是 10Hz，
 *         取 300ms 比较合适；取 50ms 会因为偶发丢帧误报，取 2s 则真的断流
 *         也发现不了。
 *
 * @note   update_time == 0 单独判断，不能只靠减法：上电时 update_time 为 0，
 *         如果 now_ms 也刚好很小，now_ms - 0 可能小于 timeout_ms，
 *         会把"从未收到"误判成"新鲜"。
 */
uint8_t RM_Referee_Is_Fresh(const RM_Referee_t *ref, uint16_t cmd_id,
                            uint32_t now_ms, uint32_t timeout_ms)
{
    RM_Cmd_Index_t idx;

    if (ref == NULL)
    {
        return 0U;
    }
    idx = RM_Cmd_Index_Of(cmd_id);
    if (idx >= RM_IDX_COUNT)
    {
        return 0U;
    }
    if (ref->update_time[idx] == 0U)
    {
        return 0U;   /* 从未收到过 */
    }
    /* 无符号减法，now_ms 溢出回绕时依然能得到正确的时间差 */
    return ((now_ms - ref->update_time[idx]) <= timeout_ms) ? 1U : 0U;
}

/*==============================================================================
 *                        七、一体化上下文
 *
 *   RM_Referee_Ctx_t = 解析器 + 快照，把"收字节"到"拿到结构化数据"合成一步。
 *   99% 的使用场景只需要这两个函数：
 *       RM_Referee_Ctx_Init(&ctx);
 *       RM_Referee_Ctx_Push(&ctx, buf, Size, HAL_GetTick());
 *   之后直接读 ctx.ref.xxx 即可。
 *============================================================================*/

/**
 * @brief 解析器回调：把帧解码进快照
 * @note  这是内部函数，挂到 RM_Parser_Push 上的。
 *        只有 RM_Referee_Update 返回 1（认识这个命令码）才算一次有效帧，
 *        所以 ctx->frame_cnt 统计的是"有效数据帧"，不含未知命令码。
 */
static void rm_ctx_frame_handler(void *user, uint16_t cmd_id,
                                 const uint8_t *data, uint16_t data_len)
{
    RM_Referee_Ctx_t *ctx = (RM_Referee_Ctx_t *)user;

    if (ctx == NULL)
    {
        return;
    }
    if (RM_Referee_Update(&ctx->ref, cmd_id, data, data_len, ctx->now_ms) != 0U)
    {
        ctx->frame_cnt++;
    }
}

/**
 * @brief  初始化一体化上下文
 * @note   memset 会把整个结构体（约 1.8KB，其中解析器缓冲区 512B）清零，
 *         在 STM32 上是一次很快的操作，放在 main 里调用没问题。
 */
void RM_Referee_Ctx_Init(RM_Referee_Ctx_t *ctx)
{
    if (ctx == NULL)
    {
        return;
    }
    memset(ctx, 0, sizeof(RM_Referee_Ctx_t));
    RM_Parser_Init(&ctx->parser);
}

/**
 * @brief  一体化入口：喂一段串口数据，自动拼帧、校验、解码、更新快照
 * @param  ctx     上下文
 * @param  data    本次收到的数据
 * @param  len     本次收到的字节数
 * @param  now_ms  当前时间戳(ms)，通常传 HAL_GetTick()
 * @retval 本次解析并成功更新的帧数
 *
 * @note   now_ms 存在 ctx 里再交给回调，是为了避免回调签名被撑大；
 *         同一批数据里的所有帧共用一个时间戳，误差最大就是一次接收的间隔。
 *
 * @note   这个函数可以在中断里调（CubeMX 生成的 HAL_UARTEx_RxEventCallback），
 *         也可以在任务里调。如果在中断里调，注意 ctx 本身别同时被任务读写。
 */
uint16_t RM_Referee_Ctx_Push(RM_Referee_Ctx_t *ctx,
                             const uint8_t    *data,
                             uint16_t          len,
                             uint32_t          now_ms)
{
    if (ctx == NULL)
    {
        return 0U;
    }
    ctx->now_ms    = now_ms;
    ctx->frame_cnt = 0U;

    /* 返回值是"切出的合法帧数"，可能比"成功更新快照的帧数"多
       （遇到未知命令码时前者+1 后者不变），所以这里以 frame_cnt 为准 */
    (void)RM_Parser_Push(&ctx->parser, data, len, rm_ctx_frame_handler, ctx);

    return ctx->frame_cnt;
}

/*==============================================================================
 *                    八、编译期校验：结构体尺寸必须与协议一致
 *
 *   这一段的全部意义：让"结构体和协议对不上"这件事在编译期就报错，
 *   而不是等到上场后发现云台数据全是乱的。
 *
 *   触发场景举例：
 *     - 改了某个字段类型（uint16_t 写成 uint32_t）
 *     - 漏写了 RM_PACKED，编译器按 4 字节对齐塞了填充
 *     - 协议升级，某个命令的数据段变长了
 *   以上任何一种都会让下面某一行断言失败，编译直接过不去。
 *
 *   如果你确实要改结构体（比如协议升版），改完编译一次，
 *   报错信息里会写清是哪条命令、应该是多少字节，照着改即可。
 *============================================================================*/

RM_STATIC_ASSERT(sizeof(RM_Game_Status_t)            == 11U,  "0x0001 数据段应为 11 字节");
RM_STATIC_ASSERT(sizeof(RM_Game_Result_t)            == 1U,   "0x0002 数据段应为 1 字节");
RM_STATIC_ASSERT(sizeof(RM_Game_Robot_HP_t)          == 24U,  "0x0003 数据段应为 24 字节");
RM_STATIC_ASSERT(sizeof(RM_Event_Data_t)             == 8U,   "0x0101 数据段应为 8 字节");
RM_STATIC_ASSERT(sizeof(RM_Referee_Warning_t)        == 3U,   "0x0104 数据段应为 3 字节");
RM_STATIC_ASSERT(sizeof(RM_Dart_Info_t)              == 3U,   "0x0105 数据段应为 3 字节");
RM_STATIC_ASSERT(sizeof(RM_Robot_Status_t)           == 17U,  "0x0201 数据段应为 17 字节");
RM_STATIC_ASSERT(sizeof(RM_Power_Heat_Data_t)        == 14U,  "0x0202 数据段应为 14 字节");
RM_STATIC_ASSERT(sizeof(RM_Robot_Pos_t)              == 12U,  "0x0203 数据段应为 12 字节");
RM_STATIC_ASSERT(sizeof(RM_Buff_t)                   == 7U,   "0x0204 数据段应为 7 字节");
RM_STATIC_ASSERT(sizeof(RM_Hurt_Data_t)              == 7U,   "0x0206 数据段应为 7 字节");
RM_STATIC_ASSERT(sizeof(RM_Shoot_Data_t)             == 7U,   "0x0207 数据段应为 7 字节");
RM_STATIC_ASSERT(sizeof(RM_Projectile_Allowance_t)   == 8U,   "0x0208 数据段应为 8 字节");
RM_STATIC_ASSERT(sizeof(RM_Rfid_Status_t)            == 6U,   "0x0209 数据段应为 6 字节");
RM_STATIC_ASSERT(sizeof(RM_Dart_Client_Cmd_t)        == 6U,   "0x020A 数据段应为 6 字节");
RM_STATIC_ASSERT(sizeof(RM_Ground_Robot_Position_t)  == 40U,  "0x020B 数据段应为 40 字节");
RM_STATIC_ASSERT(sizeof(RM_Radar_Mark_Data_t)        == 2U,   "0x020C 数据段应为 2 字节");
RM_STATIC_ASSERT(sizeof(RM_Sentry_Info_t)            == 14U,  "0x020D 数据段应为 14 字节");
RM_STATIC_ASSERT(sizeof(RM_Radar_Info_t)             == 8U,   "0x020E 数据段应为 8 字节");
RM_STATIC_ASSERT(sizeof(RM_Robot_Interaction_Data_t) == 118U, "0x0301 数据段应为 118 字节");
RM_STATIC_ASSERT(sizeof(RM_Map_Command_t)            == 12U,  "0x0303 数据段应为 12 字节");
RM_STATIC_ASSERT(sizeof(RM_Map_Robot_Data_t)         == 48U,  "0x0305 数据段应为 48 字节");
RM_STATIC_ASSERT(sizeof(RM_Map_Data_t)               == 105U, "0x0307 数据段应为 105 字节");
RM_STATIC_ASSERT(sizeof(RM_Custom_Info_t)            == 34U,  "0x0308 数据段应为 34 字节");
RM_STATIC_ASSERT(sizeof(RM_Robot_Custom_Data_t)      == 300U, "0x0310 数据段应为 300 字节");
RM_STATIC_ASSERT(sizeof(RM_Custom_Control_t)         == 60U,  "0x0311 数据段应为 60 字节");
RM_STATIC_ASSERT(sizeof(RM_Radar_Robot_Position_t)   == 24U,  "0x0A01 数据段应为 24 字节");
RM_STATIC_ASSERT(sizeof(RM_Radar_Robot_HP_t)         == 12U,  "0x0A02 数据段应为 12 字节");
RM_STATIC_ASSERT(sizeof(RM_Radar_Robot_Projectile_t) == 10U,  "0x0A03 数据段应为 10 字节");
RM_STATIC_ASSERT(sizeof(RM_Radar_Global_Info_t)      == 12U,  "0x0A04 数据段应为 12 字节");
RM_STATIC_ASSERT(sizeof(RM_Radar_Robot_Buff_t)       == 47U,  "0x0A05 数据段应为 47 字节");
RM_STATIC_ASSERT(sizeof(RM_Radar_Key_t)              == 6U,   "0x0A06 数据段应为 6 字节");

/* 0x0301 的子内容结构体。它们不是独立的命令码，是嵌在 user_data 里的，
   所以协议给的长度是"内容数据段长度"，不含外层那 6 字节头。 */
RM_STATIC_ASSERT(sizeof(RM_Interaction_Layer_Delete_t)      == 2U,   "子内容 0x0100 应为 2 字节");
RM_STATIC_ASSERT(sizeof(RM_Interaction_Figure_t)            == 15U,  "子内容 0x0101 应为 15 字节");
RM_STATIC_ASSERT(sizeof(RM_Interaction_Figure_2_t)          == 30U,  "子内容 0x0102 应为 30 字节");
RM_STATIC_ASSERT(sizeof(RM_Interaction_Figure_5_t)          == 75U,  "子内容 0x0103 应为 75 字节");
RM_STATIC_ASSERT(sizeof(RM_Interaction_Figure_7_t)          == 105U, "子内容 0x0104 应为 105 字节");
RM_STATIC_ASSERT(sizeof(RM_Ext_Client_Custom_Character_t)   == 45U,  "子内容 0x0110 应为 45 字节");
RM_STATIC_ASSERT(sizeof(RM_Sentry_Cmd_t)                    == 4U,   "子内容 0x0120 应为 4 字节");
RM_STATIC_ASSERT(sizeof(RM_Radar_Cmd_t)                     == 13U,  "子内容 0x0121 应为 13 字节");

/* 关键字段偏移。
   只断言 sizeof 是不够的：如果两个相邻字段类型写反了（比如把两个 uint16_t
   写成一个 uint32_t 加一个 uint16_t 又调了长度），总长度可能仍然对得上，
   但字段位置全错。挑几个"位置敏感"的字段做偏移断言，能把这类错误也挡住。 */
RM_STATIC_ASSERT(offsetof(RM_Hurt_Data_t, hit_position_x)     == 3U,  "0x0206 命中位置 x 应在偏移 3");
RM_STATIC_ASSERT(offsetof(RM_Shoot_Data_t, initial_speed)     == 3U,  "0x0207 初速度应在偏移 3");
RM_STATIC_ASSERT(offsetof(RM_Sentry_Info_t, sentry_info_3)    == 6U,  "0x020D sentry_info_3 应在偏移 6");
RM_STATIC_ASSERT(offsetof(RM_Radar_Robot_Buff_t, sentry_posture)  == 35U, "0x0A05 哨兵姿态应在偏移 35");
RM_STATIC_ASSERT(offsetof(RM_Radar_Robot_Buff_t, fortify_center_x) == 41U, "0x0A05 加固圆心 x 应在偏移 41");
/* 注：位域成员无法取地址，RM_Interaction_Figure_t 的 width/details_c 偏移
 *     由主机的单元测试按字节拼包验证（test_figure）。 */

/* 端序检查：协议为小端，大端平台需要额外做字节序转换。
   本文件所有多字节字段都是直接 memcpy 的，等于假设 CPU 就是小端。
   Cortex-M / x86 / RISC-V 默认都是小端，所以通常不会触发；
   如果哪天要跑在大端平台（部分 PowerPC、老 MIPS），这里会直接编译失败，
   提醒你必须改成逐字段解析而不是整段 memcpy。 */
#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__)
  #if (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
    #error "rm_referee_protocol 只支持小端平台（Cortex-M 默认小端）"
  #endif
#endif
