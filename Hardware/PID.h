#ifndef __PID_H
#define __PID_H

typedef struct {		//??PID???????
	float Target;		//目标值
	float Actual;		//实际值
	float Actual1;		//上回实际值
	float Out;			//输出值
	
	float Kp;			//比列
	float Ki;			//积分
	float Kd;			//微分
	
	float Error0;		//本次误差
	float Error1;		//上次误差
	float ErrorInt;		//误差积分
	
	float ErrorIntMax;	//误差积分最大值
	float ErrorIntMin;	//误差积分最小值
	
	float OutMax;		//输出最大值
	float OutMin;		//输出最小值
	
	float OutOffset;	//输出偏移
} PID_t;

void PID_Init(PID_t *p);
void PID_Update(PID_t *p);

#endif
