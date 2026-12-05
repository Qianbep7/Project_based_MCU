#ifndef _PID_H_
#define _PID_H_

typedef struct {
	float Target;
	float Actual;
	float Out;
	
	float Error0;
	float Error1;
	float ErrorInt;
	
	float Kp;
	float Ki;
	float Kd;
	
	float OutMax;
	float OutMin;
}PID_t;

void PID_Update(PID_t *p);

#endif


