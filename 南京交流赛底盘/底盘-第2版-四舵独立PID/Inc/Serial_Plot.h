//#ifndef __SERIAL_PLOT_H__
//#define __SERIAL_PLOT_H__

//#include <stdint.h>
//#include "stm32f4xx_hal.h"
//#include "drv_uart.h"

//#define NAME_LENGTH 50
//#define UART_RX_BUFF_SIZE 100
//#define UART_TX_BUFF_SIZE 100

//// Serial_Plot 结构体
//typedef struct {
//    UART_HandleTypeDef *huart;
//    char (*Variable_Assignment_List)[NAME_LENGTH];
//    uint16_t Variable_Assignment_Num;
//    void (*Variable_Assignment_Callback)(uint16_t index, float value);
//    void (*Variable_Send_Packet)(void);
//} Serial_Plot;

//// 功能声明
//void Serial_Plot_Init(Serial_Plot *sp, 
//                      char (*_Variable_Assignment_List)[NAME_LENGTH], 
//                      uint16_t _Variable_Assignment_Num, 
//                      void (*Variable_Assignment_Callback_f)(uint16_t index, float value),
//                      void (*Variable_Send_Packet_f)(void));

//void Serial_Plot_Uart_Init(Serial_Plot *sp, UART_HandleTypeDef *_huart);

//uint32_t Serial_Plot_Recived(uint8_t *dat, uint16_t len);

//void Serial_Plot_Add_Var(float value);

//void Serial_Plot_Send_Packet(Serial_Plot *sp);

//#endif
