#ifndef __UNITS_H
#define __UNITS_H

#define PI 3.14159265358979323846

//单位转换宏定义
#define radian2coder 			(double)1303.7972 		//弧度到编码器 radian2coder = 8192/2*pi
#define angle2coder 			(double)22.75555		//角度到编码器 angle2coder  = 8192/360
#define coder2radian            (double)0.00076699		//编码器到弧度 coder2radian = 2*pi/8192
#define coder2angle				(double)0.04394531		//编码器到角度 coder2angle  = 360/8192
#define angle2radian            (double)0.01745329      //角度到弧度   angle2radian = 2*pi/360
#define radian2angle            (double)57.2957795      //弧度到角度   radian2angle = 360/2*pi]
#define rpm2radian              (double)9.54929659      //rpm到弧度   rpm2radian = 60/2*pi   【这是用的是倒数，所以要用该宏定义去除转速: speed_rad = speed_rpm / rpm2radian】

#endif
