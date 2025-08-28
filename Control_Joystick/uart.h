#include <avr/io.h>
#include <string.h>
#define F_CPU 16000000UL
#define BAUDRATE 115200
#define BAUD_PRESCALLER (((F_CPU / (BAUDRATE * 16UL)+1)) - 1)
//Declaraci�n de funciones
void USART_init(void);
unsigned char USART_receive(void);
void USART_send( unsigned char data);
void USART_putstring(char* StringPtr);
void USART_receivestring(char* buff, uint8_t length_buff);