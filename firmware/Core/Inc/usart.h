#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "packet_handler.h"

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;

void MX_USART1_UART_Init(void);
void MX_USART2_UART_Init(void);

// USART1 (RS-485) Functions
void USART1_DMA_Start(void);
void Send_Telemetry_Buffer(uint16_t len);

// USART2 (USB Virtual COM Port) Functions
void USART2_DMA_Start(void);
void Send_Telemetry_Buffer_USB(uint16_t len);

// Shared Command Logic
void Get_Latest_Command(CommandStruct* dst);

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */
