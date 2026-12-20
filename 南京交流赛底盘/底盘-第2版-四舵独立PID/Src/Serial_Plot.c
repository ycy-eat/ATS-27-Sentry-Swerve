//#include "Serial_Plot.h"
//#include <string.h>
//#include <stdlib.h>
//#include <stdio.h>
//#include <ctype.h>


//// 全局变量和常量
//static uint8_t Uart_Rx_Buff[UART_RX_BUFF_SIZE];
//static uint8_t Uart_Tx_Buff[UART_TX_BUFF_SIZE];
//static const uint8_t SendPacketHead[1] = {0xAB};
//static uint16_t Send_Buff_Offset = sizeof(SendPacketHead);

//// 临时变量，用于切换当前实例
//static char (*Temp_Var_List)[NAME_LENGTH];
//static uint16_t Temp_Var_Num;
//static void (*Temp_Var_Callback)(uint16_t index, float value);
//static void (*Temp_Var_Packet)(void);

//// 函数声明
//static void Select_this_Packet(Serial_Plot *sp);
//static int is_variable(char str[], uint16_t Num, char (*name_list)[NAME_LENGTH]);
//static void get_variable(unsigned char *dat, unsigned char len, unsigned char *variable_name, float *variable_value);

//void Serial_Plot_Init(Serial_Plot *sp, 
//                      char (*_Variable_Assignment_List)[NAME_LENGTH], 
//                      uint16_t _Variable_Assignment_Num, 
//                      void (*Variable_Assignment_Callback_f)(uint16_t index, float value),
//                      void (*Variable_Send_Packet_f)(void)) {
//    if ((sp == NULL) ||
//        ((_Variable_Assignment_List == NULL) && (_Variable_Assignment_Num == 0) &&
//         (Variable_Assignment_Callback_f == NULL) && (Variable_Send_Packet_f == NULL))) {
//        return;
//    }

//    Temp_Var_List = _Variable_Assignment_List;
//    Temp_Var_Num = _Variable_Assignment_Num;
//    Temp_Var_Callback = Variable_Assignment_Callback_f;
//    Temp_Var_Packet = Variable_Send_Packet_f;

//    Select_this_Packet(sp);
//}

//void Serial_Plot_Uart_Init(Serial_Plot *sp, UART_HandleTypeDef *_huart) {
//    sp->huart = _huart;
//    Uart_Init(sp->huart, Uart_Rx_Buff, UART_RX_BUFF_SIZE, Serial_Plot_Recived);
//}

//void Select_this_Packet(Serial_Plot *sp) {
//    sp->Variable_Assignment_List = Temp_Var_List;
//    sp->Variable_Assignment_Num = Temp_Var_Num;
//    sp->Variable_Assignment_Callback = Temp_Var_Callback;
//    sp->Variable_Send_Packet = Temp_Var_Packet;
//}

//uint32_t Serial_Plot_Recived(uint8_t *dat, uint16_t len) {
//    unsigned char variable_name[50];
//    float variable_value;
//    int variable_index;

//    get_variable(dat, len, variable_name, &variable_value);

//    variable_index = is_variable((char *)variable_name, Temp_Var_Num, Temp_Var_List);
//    if (variable_index >= 0) {
//        Temp_Var_Callback(variable_index, variable_value);
//    }
//    return 0;
//}

//static int is_variable(char str[], uint16_t Num, char (*name_list)[NAME_LENGTH]) {
//    for (int i = 0; i < Num; i++) {
//        if (strcmp(str, name_list[i]) == 0) {
//            return i;
//        }
//    }
//    return -1;
//}

//static void get_variable(unsigned char *dat, unsigned char len, unsigned char *variable_name, float *variable_value) {
//    char c, shuzi[50];
//    int i = 0, j = 0, k;

//    for (k = 0; (k < len) && (k < 40); k++) {
//        c = dat[k];
//        if ((isalnum(c) || c == '_' || c == ' ') && i < 49) {
//            variable_name[i++] = c;
//        } else if (c == '=') {
//            break;
//        }
//    }
//    variable_name[i] = '\0';

//    for (; (k < len) && (k < 40); k++) {
//        c = dat[k];
//        if ((isdigit(c) || c == '.' || c == '-') && j < 49) {
//            shuzi[j++] = c;
//        }
//    }
//    shuzi[j] = '\0';
//    *variable_value = atof(shuzi);
//}

//void Serial_Plot_Add_Var(float value) {
//    if (Send_Buff_Offset + 4 < UART_TX_BUFF_SIZE) {
//        memcpy(Uart_Tx_Buff + Send_Buff_Offset, &value, 4);
//        Send_Buff_Offset += 4;
//    }
//}

//void Serial_Plot_Send_Packet(Serial_Plot *sp) {
//    memcpy(Uart_Tx_Buff, SendPacketHead, sizeof(SendPacketHead));

//    if (sp->Variable_Send_Packet) {
//        sp->Variable_Send_Packet();
//    }

//    HAL_UART_Transmit_DMA(sp->huart, Uart_Tx_Buff, Send_Buff_Offset);

//    Send_Buff_Offset = sizeof(SendPacketHead);
//}


