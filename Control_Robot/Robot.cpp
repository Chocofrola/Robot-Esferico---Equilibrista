#include "Robot.h"
#include <Arduino.h>

/* VARIABLES */

// Motores CC
int currentSpeed;
double motorAConst, motorBConst;

// PID 
double lastInput;
double kp;
double ki;
double kd;

double *myInput;
double *myOutput;
double *mySetpoint;

unsigned long lastTime, SampleTime;
double outputSum;
double outMin, outMax;

/* FUNCIONES */

void PID(double* Input, double* Output, double* Setpoint, double Kp, double Ki, double Kd)
{
  myOutput = Output;
  myInput = Input;
  mySetpoint = Setpoint;

  PID_SetOutputLimits(0, 255); // limites de la accion de control por default

  SampleTime = 100; // en milisegundos

  PID_SetTunings(Kp, Ki, Kd);
  lastTime = millis() - SampleTime;
}

void PID_SetOutputLimits(double Min, double Max)
{
  if(Min >= Max) return;
  outMin = Min;
  outMax = Max;
  
  if(*myOutput > outMax) *myOutput = outMax;
  else if(*myOutput < outMin) *myOutput = outMin;

  if(outputSum > outMax) outputSum= outMax;
  else if(outputSum < outMin) outputSum= outMin;
}

void PID_SetSampleTime(int NewSampleTime)
{
  if(NewSampleTime > 0)
  {
    double ratio = (double)NewSampleTime / (double)SampleTime;
    ki *= ratio;
    kd /= ratio;
    SampleTime = (unsigned long)NewSampleTime;
  }
}

void PID_SetTunings(double Kp, double Ki, double Kd)
{
  if(Kp < 0 || Ki < 0 || Kd < 0) return;
  double SampleTimeInSec = ((double)SampleTime / 1000);
  kp = Kp;
  ki = Ki * SampleTimeInSec;
  kd = Kd / SampleTimeInSec;
}

void PID_Control(void)
{
  unsigned long now = millis();
  unsigned long timeChange = now - lastTime;
  if(timeChange >= SampleTime)
  {
    double input = *myInput;
    double error = *mySetpoint - input;
    double dInput = (input - lastInput);
    outputSum += ki * error; // Accion integral

    if(outputSum > outMax) outputSum= outMax; // Evitar el windup
    else if(outputSum < outMin) outputSum= outMin;

    double output = kp * error; // Accion proporcional

    output += outputSum - kd * dInput; // Calculo el PID completo

    if(output > outMax) output = outMax; // limita la accion de control
    else if(output < outMin) output = outMin;

    *myOutput = output;

    lastInput = input;
    lastTime = now;  
  }
}

void PID_Initialize(void)
{
  outputSum = *myOutput;
  lastInput = *myInput;
  if(outputSum > outMax) outputSum = outMax;
  else if(outputSum < outMin) outputSum = outMin;
}

void Motor_Configuration(double motorA_factor_speed, double motorB_factor_speed)
{
  /* PINES DEL L298 DRIVER */
  /* CONFIG COMO SALIDAS */
  DDRD |= (1 << IN1) | (1 << IN2);
  DDRB |= (1 << IN3) | (1 << IN4);

  DDRB |= (1 << ENA); // PB1 como salida
  DDRB |= (1 << ENB); // PB2 como salida

  motorAConst = motorA_factor_speed; 
  motorBConst = motorB_factor_speed;     
}

void Motor_Move(int16_t speed, int16_t minAbsSpeed)
{
  int8_t direction = 1;

  if(speed < 0)
  {
    direction = -1;

    speed = min(speed, -1 * minAbsSpeed);
    speed = max(speed, -255); 
  }

  else
  {
    speed = max(speed, minAbsSpeed);
    speed = min(speed, 255);
  }

  if(speed == currentSpeed) return;

  int realSpeed = max(minAbsSpeed, abs(speed));
  
  speed > 0 ? (PORTD |= (1 << IN1)) : (PORTD &= ~(1 << IN1));
  speed > 0 ? (PORTD &= ~(1 << IN2)) : (PORTD |= (1 << IN2));
  speed > 0 ? (PORTB |= (1 << IN3)) : (PORTB &= ~(1 << IN3));
  speed > 0 ? (PORTB &= ~(1 << IN4)) : (PORTB |= (1 << IN4));

  OCR1A = (uint16_t)(realSpeed * motorAConst);
  OCR1B = (uint16_t)(realSpeed * motorBConst);
  
  /*
  digitalWrite(5, speed > 0 ? HIGH : LOW);
  digitalWrite(6, speed > 0 ? LOW : HIGH);
  digitalWrite(11, speed > 0 ? HIGH : LOW);
  digitalWrite(12, speed > 0 ? LOW : HIGH);
  analogWrite(9, realSpeed * motorAConst);
  analogWrite(10, realSpeed * motorBConst);
  */
  currentSpeed = direction * realSpeed;
}

void Motor_turnLeft(int16_t speed)
{
  PORTD |= (1 << IN1);
  PORTD &= ~(1 << IN2);
  PORTB &= ~(1 << IN3);
  PORTB |= (1 << IN4);

  OCR1A = (uint16_t)(speed * motorAConst);
  OCR1B = (uint16_t)(speed * motorBConst); 
}

void Motor_turnRight(int16_t speed)
{
  PORTD &= ~(1 << IN1);
  PORTD |= (1 << IN2);
  PORTB |= (1 << IN3);
  PORTB &= ~(1 << IN4);

  OCR1A = (uint16_t)(speed * motorAConst);
  OCR1B = (uint16_t)(speed * motorBConst); 
}

void Motor_StopMoving(void)
{
  PORTD &= ~(1 << IN1);
  PORTD &= ~(1 << IN2);
  PORTB &= ~(1 << IN3);
  PORTB &= ~(1 << IN4);

  OCR1A = 0;
  OCR1B = 0;

  currentSpeed = 0;
}

void setup_Timer1_PWM(void)
{
  /*
  // Se setea el timer1 para funcionar como phase-correct PWM comparando con ICR1
  TCCR1A = (1 << WGM11) | (1 << COM1A1) | (1 << COM1B1); // Habilita OC1A y OC1B
  TCCR1B = (1 << WGM13) | (1<< CS10); // prescaler /1
  ICR1 = 255; //f_pwm = 31.4 KHz
  */
  // Timer1 como fast PWM de 8 bits (f_pwm = 490 Hz)
  TCCR1A = (1 << WGM10) | (1 << COM1A1) | (1 << COM1B1); // Habilita OC1A y OC1B
  TCCR1B = (1 << WGM12) | (1 << CS11) | (1 << CS10); // prescaler /64
}
