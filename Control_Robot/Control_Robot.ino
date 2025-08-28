/* ROBOT ESFERICO - EQUILIBRISTA
AUTORES:
* Valentín Atanasof
* Ignacio Díaz
* Lautaro Frangi
*/

/* INCLUDES */
#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/delay.h>
#include "uart.h"
#include "Robot.h"
#include <stdio.h>
#include <String.h>
#include "MPU6050_6Axis_MotionApps20.h"

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
#include "Wire.h"
#endif


MPU6050 mpu;

#define MIN_ABS_SPEED 30 // evita el arranque inercial de los motores CC
#define State_BT 2 //PD2
#define LED_onboard 5 //PB5 // Para debug la vinculacion BT


/* AJUSTES */
double PuntoEquilibrio = 181.5; // en grados (ajustado según centro de masa)

/* PID PARAMETERS */ 
double Kp = 60;
double Ki = 220;//270; 
double Kd = 1;//3.9;

/* VARIABLES */
volatile uint8_t flag_state_BT = 0; // 0: desvinculado, 1: vinculado
unsigned long last_time = 0, time;
unsigned char state_rx;

// MPU control/status vars
bool dmpReady = false; // set true if DMP init was successful
uint8_t mpuIntStatus; // holds actual interrupt status byte from MPU
uint8_t devStatus; // return status after each device operation (0 = success, !0 = error)
uint16_t packetSize; // expected DMP packet size (default is 42 bytes)
uint16_t fifoCount; // count of all bytes currently in FIFO
uint8_t fifoBuffer[64]; // FIFO storage buffer

// orientation/motion vars
Quaternion q; // [w, x, y, z] quaternion container
VectorFloat gravity; // [x, y, z] gravity vector
float ypr[3]; // [yaw, pitch, roll] yaw/pitch/roll container and gravity vector

//PID 
double setpoint = PuntoEquilibrio;
double input, output; //dOutput = 0, ddOutput = 0;
//double output_ant = 0;

volatile bool mpuInterrupt = false; // indicates whether MPU interrupt pin has gone high
double motorA_factor_speed = 0.62, motorB_factor_speed = 0.7;

/* FUNCTION PROTOTYPES */
void extern_INT_config(void);
void setup_timer2(void);

/* ISR's */
ISR(INT0_vect)
{
  flag_state_BT = !flag_state_BT;
}

ISR(INT1_vect)
{
  mpuInterrupt = true;
}

/*ISR(TIMER2_COMPA_vect)
{
  estado = USART_receive();
}*/


/* PROGRAMA PRINCIPAL */
void setup() 
{
  DDRB |= (1 << LED_onboard); // como salida
  PID(&input, &output, &setpoint, Kp, Ki, Kd);
  Motor_Configuration(motorA_factor_speed, motorB_factor_speed);
  setup_Timer1_PWM();
  //setup_timer2();
  USART_init();
  // join I2C bus (I2Cdev library doesn't do this automatically)
  #if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
  Wire.begin();
  TWBR = 24; // 400kHz I2C clock (200kHz if CPU is 8MHz)
  #elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
  Fastwire::setup(400, true);
  #endif

  mpu.initialize();

  devStatus = mpu.dmpInitialize();

  // supply your own gyro offsets here, scaled for min sensitivity
  mpu.setZAccelOffset(675);
  mpu.setXGyroOffset(-38);
  mpu.setYGyroOffset(35);
  mpu.setZGyroOffset(4);
  // make sure it worked (returns 0 if so)
  if (devStatus == 0)
  {
    // turn on the DMP, now that it's ready
    mpu.setDMPEnabled(true);

    // enable Arduino interrupt detection
    //attachInterrupt(1, dmpDataReady, RISING);
    extern_INT_config();
    mpuIntStatus = mpu.getIntStatus();

    // set our DMP Ready flag so the main loop() function knows it's okay to use it
    dmpReady = true;

    // get expected DMP packet size for later comparison
    packetSize = mpu.dmpGetFIFOPacketSize();

    //setup PID
    PID_Initialize();
    PID_SetSampleTime(10); //en ms
    PID_SetOutputLimits(-255, 255);
    
  }
  sei();
}

void loop() 
{
//***************************************** MAQUINA DE ESTADOS *************************************************
time = millis();

if(flag_state_BT) //Si se vincula
{
  PORTB &= ~(1 << LED_onboard);  // on
  if(USART_available()) //si llegan datos nuevos
  {
    state_rx = USART_read();
    
    //USART_send(state_rx);
    switch(state_rx)
    {
      case '1':
        setpoint = PuntoEquilibrio + 0.7;
      break;
      
      case '2':
        setpoint = PuntoEquilibrio - 0.5;
      break;

      case '4':
        setpoint = PuntoEquilibrio;
        Motor_turnRight(100);
      break;

      case '3':
        setpoint = PuntoEquilibrio;
        Motor_turnLeft(100);
      break;

      case '0':
        setpoint = PuntoEquilibrio;
      break;
    }
  } 
}
else //sino, se balancea igualmente
{
  setpoint = PuntoEquilibrio;
  PORTB |= (1 << LED_onboard); // off
}
//*************************************** FIN MAQUINA DE ESTADOS ***********************************************
  // if programming failed, don't try to do anything
  if (!dmpReady) return;

  // wait for MPU interrupt or extra packet(s) available
  while (!mpuInterrupt && fifoCount < packetSize)
  {
    //Serial.println(setpoint);
    //no mpu data - performing PID calculations and output to motors 
    PID_Control();
    //dOutput = (output - output_ant) * 3;
    //ddOutput = (dOutput > ddOutput) ? dOutput : (ddOutput > 0) ? (ddOutput - 1) : 0;
    if(input < (PuntoEquilibrio + 25))
      Motor_Move(output, MIN_ABS_SPEED);
    //else if(input > (PuntoEquilibrio - 25))
      //Motor_Move(output, MIN_ABS_SPEED);
    else Motor_StopMoving();
    //output_ant = output; 
    //motorController.move(output, MIN_ABS_SPEED);
    //Serial.println(PID.output);
  }

  // reset interrupt flag and get INT_STATUS byte
  mpuInterrupt = false;
  mpuIntStatus = mpu.getIntStatus();

  // get current FIFO count
  fifoCount = mpu.getFIFOCount();

  // check for overflow (this should never happen unless our code is too inefficient)
  if ((mpuIntStatus & 0x10) || fifoCount == 1024)
  {
    // reset so we can continue cleanly
    mpu.resetFIFO();
    //Serial.println(F("FIFO overflow!"));

    // otherwise, check for DMP data ready interrupt (this should happen frequently)
  }
  else if (mpuIntStatus & 0x02)
  {
    // wait for correct available data length, should be a VERY short wait
    while (fifoCount < packetSize) fifoCount = mpu.getFIFOCount();

    // read a packet from FIFO
    mpu.getFIFOBytes(fifoBuffer, packetSize);
    
    // track FIFO count here in case there is > 1 packet available
    // (this lets us immediately read more without waiting for an interrupt)
    fifoCount -= packetSize;

    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
    input = ypr[2] * 180/M_PI + 180;
  }

}

void extern_INT_config(void)
{
  EICRA |= (1 << ISC00) | (1 << ISC11) | (1 << ISC10); //Cualquier flanco (INT0) y Rising Edge (INT1)
  EIMSK |= (1 << INT0) | (1 << INT1); //Habilito para INT0 (pin D2) e INT1 (pin D3)
}

/*
void setup_timer2()
{
    // ---- Configurar Timer2 en modo CTC ----
  TCCR2A |= (1 << WGM21);              // Modo CTC (WGM22:0 = 010)
  TCCR2B |= (3 << CS20);               // Prescaler = 1024
  OCR2A = 15;                         // f_tim = 1 ms con f_cpu = 16 MHz y prescaler = 1024
  TIMSK2 |= (1 << OCIE2A);             // Habilitar interrupción por comparación A
}*/
