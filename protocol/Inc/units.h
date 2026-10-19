#ifndef __UNITS_H
#define __UNITS_H

#define PI 3.14159265358979323846

//单位转换宏定义        一般用于大疆电机
#define radian2coder 			(double)1303.7972 		//弧度到编码器 radian2coder = 8192/2*pi
#define angle2coder 			(double)22.75555		//角度到编码器 angle2coder  = 8192/360
#define coder2radian            (double)0.00076699		//编码器到弧度 coder2radian = 2*pi/8192
#define coder2angle				(double)0.04394531		//编码器到角度 coder2angle  = 360/8192
#define angle2radian            (double)0.01745329      //角度到弧度   angle2radian = 2*pi/360
#define radian2angle            (double)57.2957795      //弧度到角度   radian2angle = 360/2*pi]
#define rpm2radian              (double)9.54929659      //rpm到弧度   rpm2radian = 60/2*pi   【这是用的是倒数，所以要用该宏定义去除转速: speed_rad = speed_rpm / rpm2radian】

//下面的是达妙电机用的
//宏定义，根据不同指令设置电机操作  1)使能电机   2)失能电机   3)设置零点   4) 清除错误
#define CMD_MOTOR_ENABLE        1
#define CMD_MOTOR_DISABLE       2
#define CMD_MOTOR_SET_ZERO      3
#define CMD_MOTOR_CLEAR_ERROR   4

//宏定义 + 控制帧ID，修改电机的控制模式 1)MIT模式   2)位置速度模式   3)速度模式   4)力位混控模式
#define MIT_MODE                0x000
#define POS_SPEED_MODE          0x100
#define SPEED_MODE              0x200
#define FORCE_POS_MODE          0x300

#endif
