/* INCLUDES */
#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/sleep.h>
#include <util/delay.h>
#include <stdint.h>
#include <stdio.h>
#include "uart.h"

/* DEFINES */
#define JOYSTICK_ADC_X PC1 // (A1)
#define JOYSTICK_ADC_Y PC0 // (A0)
#define SW_JOYSTICK PD3
#define State_BT PD2
#define LED_BT PD5

/* TYPEDEFS */
typedef enum
{
  INIT,
  VINCULACION,
  LECTURA,
  TRANSMISION
}state_t;

typedef enum
{
  NONE,
  VINC_EVT,
  NO_VINC_EVT,
  INSTR_EVT,
  SEND_EVT
}event_t;
typedef enum
{ 
  QUIETO, //0
  ADELANTE, //1
  ATRAS,  //2
  IZQUIERDA,  //3
  DERECHA //4

}vir_state_t;

/* VARIABLES */
state_t estado = INIT;
uint8_t adc_value = 0;
volatile uint8_t flag_state_BT = 0; // 1: vinculado, 0: desvinculado
//volatile uint8_t en_sleep = 0; // 0: dormido, 1: despierto
uint8_t flag_envio = 0;
volatile uint16_t ms_counter = 0;
volatile uint32_t ms_time = 0;
uint32_t last_time = 0;
uint8_t X_value, Y_value;
uint8_t estado_ant = 0;
/* PROTOTIPO FUNCIONES */
void setup_adc();
uint8_t adc_read(uint8_t);
void fsm_control_remoto(state_t*, event_t);
void extern_INT_config(void);
//void setup_sleep(void);
//void setup_timer2(void);
void setup_timer0(void);

/* ISR's */
ISR(INT0_vect)
{
  flag_state_BT = !flag_state_BT;
}

/*
ISR(INT1_vect)
{
  delay(50);
  en_sleep = !en_sleep;
  if(en_sleep && flag_state_BT)
    PORTD |= (1 << LED_BT); // Dejo prendido el LED
  else if(!en_sleep)
    PORTD &= ~(1 << LED_BT);
}
*/

ISR(TIMER0_COMPA_vect) {
    ms_counter++;
}

ISR(TIMER2_COMPA_vect) {
    ms_time++;
}

/* PROGRAMA PRINCIPAL */
void setup() 
{
  DDRC &= ~(1 << JOYSTICK_ADC_X); // Pin A0 como entrada
  DDRC &= ~(1 << JOYSTICK_ADC_Y); // Pin A1 como entrada
  DDRD &= ~(1 << State_BT); // Pin D2 como entrada
  //DDRD &= ~(1 << SW_JOYSTICK); //Pin D3 como entrada
  setup_timer2();
  USART_init();
  extern_INT_config();
  sei(); // Habilito todas las interrupt.
  setup_adc();
  USART_putstring("ADC configurado\n");
  setup_timer0(); // para el parpadeo
  //fsm_control_remoto(&estado, NONE);
  //Serial.println("ADC configurado");
  delay(1000);
}

void loop() 
{

  if(flag_state_BT)
  {
    PORTD |= (1<< LED_BT);

    X_value = adc_read(1);
    Y_value = adc_read(0);

    if(X_value > 70 && X_value < 200 && Y_value >=200)
    {
    USART_send(ADELANTE+48);
    }
     else if(Y_value <= 70 && X_value < 200 && X_value > 70)
    {
      USART_send(ATRAS+48);
    }
    else if(Y_value < 200 && Y_value > 70 && X_value >= 200)
    {
      USART_send(DERECHA+48);
    }
    else if(Y_value < 200 && Y_value > 70 && X_value <= 70)
    {
      USART_send(IZQUIERDA+48);
    }
    else if(Y_value < 200 && Y_value > 70 && X_value <200 && X_value > 70)
    {
      USART_send(QUIETO+48);
    }
  }
  else if(!flag_state_BT)
  {
    USART_putstring("Vinculando...\r\n");
    USART_putstring("AT+INQ\r\n");
    delay(50);
    USART_putstring("AT+CONN1\r\n");
    delay(50);
    if(ms_counter >= 300)
    {
      PORTD ^= (1 << LED_BT);  // Alternar LED
      ms_counter = 0;
    }

  }
  /*
    if(flag_state_BT) // vinculado
    {
      if(estado_ant == VINCULACION)
      fsm_control_remoto(&estado, VINC_EVT);

      if((ms_time - last_time > 100)) // cada 100 ms si esta
      {
        last_time = ms_time;
        fsm_control_remoto(&estado, INSTR_EVT);
        flag_envio = 1;
      }

      else if(flag_envio)
      {
        fsm_control_remoto(&estado, SEND_EVT);
        flag_envio = 0;
      }
    }
    else //desvinculado
    {
      fsm_control_remoto(&estado, NO_VINC_EVT);
    }*/

  /*
  while(!en_sleep) // tate dormidito
  {
    PORTB &= ~(1 << LED);   // Apaga el LED
    // Espera a que el botón se suelte antes de dormir
    while (!(PIND & (1 << SW_JOYSTICK))); // Espera que se suelte
    _delay_ms(50); // Antirrebote adicional
    setup_sleep();
  } 
  sleep_disable();
  PORTB |= (1 << LED); // prendo led de aviso
  
  while(!(PIND & (1 << State_BT))) // si esta desvinculado
  { 
    USART_putstring("AT+CONN1\r\n");
    //Serial.println("AT+CONA882583F22C80");
    delay(500);
  }
  char buffer[7];
  uint8_t X_value = adc_read(1);
  delay(200);
  uint8_t Y_value = adc_read(0);
  USART_send(X_value);
  delay(100);
  USART_send(Y_value);
  delay(100);
  */
}

/* FUNCIONES */
void extern_INT_config(void)
{
  EICRA |= (1 << ISC00); //Cualquier flanco activa la interrupt.
  EIMSK |= (1 << INT0); //Habilito para INT0 (pin D2)
}

void setup_sleep(void)
{
  set_sleep_mode(SLEEP_MODE_PWR_DOWN); // Selecciona el modo
  sleep_enable();                      // Habilita sleep
  sleep_cpu();
  sleep_disable();                         
}

void fsm_control_remoto(state_t* state, event_t event)
{
  switch(*state)
  {
    case INIT:
      DDRC &= ~(1 << JOYSTICK_ADC_X); // Pin A0 como entrada
      DDRC &= ~(1 << JOYSTICK_ADC_Y); // Pin A1 como entrada
      DDRD &= ~(1 << State_BT); // Pin D2 como entrada
      //DDRD &= ~(1 << SW_JOYSTICK); //Pin D3 como entrada
      setup_timer2();
      USART_init();
      extern_INT_config();
      sei(); // Habilito todas las interrupt.
      setup_adc();
      USART_putstring("ADC configurado\n");
      setup_timer0(); // para el parpadeo
      *state = VINCULACION;
      /*while(!(PIND & (1 << State_BT)))
      { 
        USART_putstring("AT+INQ\r\n");
        delay(50);
        USART_putstring("AT+CONN1\r\n");
        delay(50);
        USART_putstring("Vinculando...");
        if(ms_counter >= 300)
        {
          PORTD ^= (1 << LED_BT);  // Alternar LED
          ms_counter = 0;
        }
      }
      USART_putstring("\nBT VINCULADO!\n");
      PORTD |= (1<< LED_BT);
      *state = VINCULACION;
      estado_ant = *state;*/
      break;

    case VINCULACION:
      while(!(PIND & (1 << State_BT)))
      { 
        USART_putstring("AT+INQ\r\n");
        delay(50);
        USART_putstring("AT+CONN1\r\n");
        delay(50);
        USART_putstring("Vinculando...");
        if(ms_counter >= 300)
        {
          PORTD ^= (1 << LED_BT);  // Alternar LED
          ms_counter = 0;
        }
      }
      if(event == VINC_EVT)
      {
        USART_putstring("VINCULADO!\r\n");
        TIMSK0 &= ~(1 << OCIE0A); // apago interrupt. del parpadeo
        *state = LECTURA;
      }
      /*
      if(event == VINC_EVT)
      {
          TIMSK0 &= ~(1 << OCIE0A); // apago interrupt. del parpadeo
          X_value = adc_read(1);
          Y_value = adc_read(0);
          *state = LECTURA;
      }
      else if(event == NO_VINC_EVT)
      {
        *state = VINCULACION;
        setup_timer0(); // para el parpadeo
        while(!(PIND & (1 << State_BT)))
        { 
          USART_putstring("AT+INQ\r\n");
          USART_putstring("AT+CONN1\r\n");
          USART_putstring("Vinculando...");
          if(ms_counter >= 300)
          {
            PORTD ^= (1 << LED_BT);  // Alternar LED
            ms_counter = 0;
          }
        }
        USART_putstring("\nBT VINCULADO!\n");
        PORTD |= (1<< LED_BT);
      }*/
      break;

    case LECTURA:
      X_value = adc_read(1);
      Y_value = adc_read(0);

      if(Y_value >= 200 && X_value < 200 && X_value > 70)
      {
        USART_send(ADELANTE);
      }
      else if(Y_value <= 70 && X_value < 200 && X_value > 70)
      {
        USART_send(ATRAS);
      }
      else if(Y_value < 200 && Y_value > 70 && X_value >= 200)
      {
        USART_send(DERECHA);
      }
      else if(Y_value < 200 && Y_value > 70 && X_value <= 70)
      {
        USART_send(IZQUIERDA);
      }
      else if(Y_value < 200 && Y_value > 70 && X_value <200 && X_value > 70)
      {
        USART_send(QUIETO);
      }

      if(event == NO_VINC_EVT)
      {
        *state = VINCULACION;
        setup_timer0(); // para el parpadeo
      }
      /*if(event == INSTR_EVT)
      {
        // Envio los comandos
        USART_send(X_value);
        delay(50);
        USART_send(Y_value);
        delay(50);
        *state = TRANSMISION;
      }

      else if(event == NO_VINC_EVT)
      {
        *state = VINCULACION;
        setup_timer0(); // para el parpadeo
        while(!(PIND & (1 << State_BT)))
        { 
          USART_putstring("AT+INQ\r\n");
          USART_putstring("AT+CONN1\r\n");
          USART_putstring("Vinculando...");
          if(ms_counter >= 300)
          {
            PORTD ^= (1 << LED_BT);  // Alternar LED
            ms_counter = 0;
          }
        }
        USART_putstring("\nBT VINCULADO!\n");
        PORTD |= (1<< LED_BT);
      }*/
      break;
    /*
    case TRANSMISION:
      if(event == SEND_EVT)
      {
          *state = LECTURA;
          TIMSK0 &= ~(1 << OCIE0A); // apago interrupt. del parpadeo
          X_value = adc_read(1);
          Y_value = adc_read(0);
      }
      
      else if(event == NO_VINC_EVT)
      {
          *state = VINCULACION;
          setup_timer0(); // para el parpadeo
          while(!(PIND & (1 << State_BT)))
          { 
            USART_putstring("AT+INQ\r\n");
            USART_putstring("AT+CONN1\r\n");
            USART_putstring("Vinculando...");
            if(ms_counter >= 300)
            {
              PORTD ^= (1 << LED_BT);  // Alternar LED
              ms_counter = 0;
            }
          }
      }
      break;
      */
  }
}

void setup_adc(void)
{
  ADMUX = (1 << REFS0) | (1 << ADLAR); // Ref AVcc, justificado a izq.
	ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0) | (1 << ADATE); // prescaler /128
	ADCSRB &= ~((1 << ADTS2) | (1 << ADTS1) | (1 << ADTS0)); // Free Running Mode
	DIDR0 = (1 << ADC1D); //deshabilita buffer digital en A1

  ADCSRA |= (1 << ADSC); // Inicio conversion 
}

uint8_t adc_read(uint8_t canal)
{
  ADMUX = (ADMUX & 0xF0) | (canal & 0x0F); // Selecciono el canal
  while (!(ADCSRA & (1 << ADIF))); // Espero a que termine la conversion
  ADCSRA |= (1 << ADIF); //Reseteo flag
  return ADCH;
}

void setup_timer0()
{
  TCCR0A |= (1 << WGM01); // Modo CTC
  TCCR0B |= (1 << CS01) | (1 << CS00); // Psc = 64
  OCR0A = 249; // 1 ms para 16 Mhz y psc = 64
  TIMSK0 |= (1 << OCIE0A); // Habilito interrupcion por comparacion
  DDRD |= (1 << LED_BT); // Pin D4 como salida
}

void setup_timer2()
{
      // ---- Configurar Timer2 en modo CTC ----
    TCCR2A |= (1 << WGM21);              // Modo CTC (WGM22:0 = 010)
    TCCR2B |= (1 << CS22);               // Prescaler = 64
    OCR2A = 249;                         // Para generar 1 ms con 16 MHz y prescaler 64
    TIMSK2 |= (1 << OCIE2A);             // Habilitar interrupción por comparación A

}