#ifndef UART_H_
#define UART_H_
#include <stdint.h>
#define F_CPU 16000000UL
#define BAUDRATE 115200
#define BAUD_PRESCALLER (((F_CPU / (BAUDRATE * 16UL)+1)) - 1)

//Declaraci�n de funciones
void USART_init(void);
//void USART_init(unsigned char baudios);
uint8_t USART_available(void);
char USART_read(void);
unsigned char USART_receive(void);
void USART_send( unsigned char data);
void USART_putstring(char* StringPtr);
void USART_receivestring(char* buff, uint8_t length_buff);
#endif