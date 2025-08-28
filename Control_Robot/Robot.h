#ifndef ROBOT_H_
#define ROBOT_H_
#include <stdint.h>
#include <Wire.h>
#include <math.h>

#define IN1 5 //PD5
#define IN2 6 //PD6
#define ENA 1 //PB1 (OC1A)
#define IN3 3 //PB3 
#define IN4 4 //PB4
#define ENB 2 //PB2 (OC1B)

extern void PID(double* Input, double* Output, double* Setpoint, double Kp, double Ki, double Kd);
extern void PID_SetOutputLimits(double Min, double Max);
extern void PID_SetSampleTime(int NewSampleTime);
extern void PID_SetTunings(double Kp, double Ki, double Kd);
extern void PID_Control(void);
extern void PID_Initialize(void);

extern void Motor_Configuration(double motorA_factor_speed, double motorB_factor_speed);
extern void Motor_Move(int16_t speed, int16_t minAbsSpeed);
extern void Motor_StopMoving(void);
extern void Motor_turnLeft(int16_t speed);
extern void Motor_turnRight(int16_t speed);
extern void setup_Timer1_PWM(void);
#endif
