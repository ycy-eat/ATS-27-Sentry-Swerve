/**
  ****************************(C) COPYRIGHT 2026 Polarbear*************************
  * @file       vision_protocol.c
  * @brief      自瞄上位机USB通信协议 - 实现文件
  *             基于自瞄通信协议与收发链路.md 定义的协议
  * @note       支持直连视觉下位机的USB通信，独立于导航协议
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     2026-11-19      Claude          1. 新建文件，实现视觉通信协议
  *
  ****************************(C) COPYRIGHT 2026 Polarbear*************************
*/

#include "vision_protocol.h"
#include "string.h"
#include "usbd_cdc_if.h"
#include "usb_device.h"
#include "main.h"

/* 外部USB设备句柄 */
extern USBD_HandleTypeDef hUsbDeviceFS;

/* ============================================================================
 * 全局变量
 * ============================================================================ */

VisionProtocolManager_t vision_manager = {
    .rx_count = 0,
    .rx_error_count = 0,
    .rx_crc_error = 0,
    .tx_count = 0,
    .tx_error_count = 0,
    .last_rx_time = 0,
    .last_tx_time = 0,
    .is_connected = 0,
    .rx_timeout_count = 0,
};

/* ============================================================================
 * CRC16校验表 (与现有usb_task.c中的表相同)
 * ============================================================================ */

static const uint16_t VISION_CRC16_TABLE[256] = {
    0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf,
    0x8c48, 0x9dc1, 0xaf5a, 0xbed3, 0xca6c, 0xdbe5, 0xe97e, 0xf8f7,
    0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
    0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876,
    0x2102, 0x308b, 0x0210, 0x1399, 0x6726, 0x76af, 0x4434, 0x55bd,
    0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
    0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c,
    0xbdcb, 0xac42, 0x9ed9, 0x8f50, 0xfbef, 0xea66, 0xd8fd, 0xc974,
    0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
    0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3,
    0x5285, 0x430c, 0x7197, 0x601e, 0x14a1, 0x0528, 0x37b3, 0x263a,
    0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
    0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9,
    0xef4e, 0xfec7, 0xcc5c, 0xddd5, 0xa96a, 0xb8e3, 0x8a78, 0x9bf1,
    0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
    0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70,
    0x8408, 0x9581, 0xa71a, 0xb693, 0xc22c, 0xd3a5, 0xe13e, 0xf0b7,
    0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
    0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036,
    0x18c1, 0x0948, 0x3bd3, 0x2a5a, 0x5ee5, 0x4f6c, 0x7df7, 0x6c7e,
    0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
    0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd,
    0xb58b, 0xa402, 0x9699, 0x8710, 0xf3af, 0xe226, 0xd0bd, 0xc134,
    0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
    0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3,
    0x4a44, 0x5bcd, 0x6956, 0x78df, 0x0c60, 0x1de9, 0x2f72, 0x3efb,
    0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
    0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a,
    0xe70e, 0xf687, 0xc41c, 0xd595, 0xa12a, 0xb0a3, 0x8238, 0x93b1,
    0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
    0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330,
    0x7bc7, 0x6a4e, 0x58d5, 0x495c, 0x3de3, 0x2c6a, 0x1ef1, 0x0f78
};

/* ============================================================================
 * CRC校验函数实现
 * ============================================================================ */

/**
 * @brief  计算CRC16校验码
 * @note   参数length不包含CRC字段本身
 */
uint16_t vision_crc16_calc(const uint8_t *data, uint32_t length, uint16_t init_value)
{
    uint16_t crc = init_value;

    if (data == NULL) {
        return 0xFFFF;
    }

    while (length--) {
        uint8_t byte = *data++;
        crc = (crc >> 8) ^ VISION_CRC16_TABLE[(crc ^ byte) & 0xFF];
    }

    return crc;
}

/**
 * @brief  验证CRC16校验码
 * @note   data应包含完整的数据和CRC字段(CRC在最后2字节)
 */
uint8_t vision_crc16_verify(const uint8_t *data, uint32_t length)
{
    uint16_t expected_crc;
    uint16_t calculated_crc;

    if (data == NULL || length < 2) {
        return 0;
    }

    /* 计算校验码(不包括最后2个字节的CRC) */
    calculated_crc = vision_crc16_calc(data, length - 2, CRC16_INIT);

    /* 从数据末尾读取CRC (小端序) */
    expected_crc = ((uint16_t)data[length - 1] << 8) | (uint16_t)data[length - 2];

    return (calculated_crc == expected_crc) ? 1 : 0;
}

/**
 * @brief  计算并追加CRC16校验码到数据末尾
 * @note   data需要至少有length+2字节的空间
 */
void vision_crc16_append(uint8_t *data, uint32_t length)
{
    uint16_t crc;

    if (data == NULL || length < 2) {
        return;
    }

    /* 计算CRC */
    crc = vision_crc16_calc(data, length, CRC16_INIT);

    /* 以小端序写入 (低字节在前) */
    data[length] = crc & 0xFF;
    data[length + 1] = (crc >> 8) & 0xFF;
}

/* ============================================================================
 * 协议初始化
 * ============================================================================ */

void vision_protocol_init(void)
{
    memset(&vision_manager, 0, sizeof(VisionProtocolManager_t));
    memset(&vision_manager.feedback, 0, sizeof(VisionFeedbackData_t));
    memset(&vision_manager.command, 0, sizeof(VisionCommandData_t));
    vision_manager.is_connected = 0;
}

/* ============================================================================
 * 接收处理
 * ============================================================================ */

/**
 * @brief  处理接收到的视觉反馈数据 (下位机→上位机, 42B)
 */
static int32_t vision_protocol_handle_feedback(const uint8_t *data)
{
    VisionFeedbackData_t *feedback;

    if (data == NULL) {
        return -1;
    }

    /* 验证帧头 */
    if (data[0] != VISION_RX_HEADER) {
        return -1;
    }

    /* 验证CRC */
    if (!vision_crc16_verify(data, VISION_RX_PACKET_SIZE)) {
        vision_manager.rx_crc_error++;
        return -1;
    }

    /* 拷贝反馈数据 */
    memcpy(&vision_manager.feedback, data, sizeof(VisionFeedbackData_t));

    vision_manager.rx_count++;
    vision_manager.last_rx_time = HAL_GetTick();

    return 0;
}

/**
 * @brief  处理接收到的视觉命令数据 (上位机→下位机, 28B)
 * @note   这里为了完整性包含对接收命令的处理,
 *         实际使用时可能只在某些场景下使用
 */
static int32_t vision_protocol_handle_command(const uint8_t *data)
{
    VisionCommandData_t *cmd;

    if (data == NULL) {
        return -1;
    }

    /* 验证帧头 */
    if (data[0] != VISION_TX_HEADER) {
        return -1;
    }

    /* 验证CRC */
    if (!vision_crc16_verify(data, VISION_TX_PACKET_SIZE)) {
        vision_manager.rx_crc_error++;
        return -1;
    }

    /* 拷贝命令数据 */
    memcpy(&vision_manager.command, data, sizeof(VisionCommandData_t));

    vision_manager.rx_count++;
    vision_manager.last_rx_time = HAL_GetTick();

    return 0;
}

/**
 * @brief  处理接收到的视觉数据
 * @note   自动识别帧头并调用对应的处理函数
 */
int32_t vision_protocol_receive(const uint8_t *data, uint32_t length)
{
    int32_t result = -1;

    if (data == NULL) {
        vision_manager.rx_error_count++;
        return -1;
    }

    if (length == VISION_RX_PACKET_SIZE && data[0] == VISION_RX_HEADER) {
        /* 处理反馈数据 */
        result = vision_protocol_handle_feedback(data);
        vision_manager.is_connected = 1;
    }
    else if (length == VISION_TX_PACKET_SIZE && data[0] == VISION_TX_HEADER) {
        /* 处理命令数据 (双向通信时用) */
        result = vision_protocol_handle_command(data);
        vision_manager.is_connected = 1;
    }
    else {
        result = -1;
    }

    if (result != 0) {
        vision_manager.rx_error_count++;
    }

    return result;
}

/* ============================================================================
 * 发送处理
 * ============================================================================ */

/**
 * @brief  发送云台控制命令给视觉上位机
 */
int32_t vision_protocol_send_command(
    uint8_t mode,
    float yaw, float yaw_vel, float yaw_acc,
    float pitch, float pitch_vel, float pitch_acc)
{
    static uint8_t tx_buffer[VISION_TX_PACKET_SIZE];
    VisionCommandData_t *cmd = (VisionCommandData_t *)tx_buffer;
    USBD_CDC_HandleTypeDef *cdc;

    /* 检查USB设备状态 */
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
        vision_manager.tx_error_count++;
        return -1;
    }

    cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (cdc == NULL || cdc->TxState != 0U) {
        vision_manager.tx_error_count++;
        return -1;
    }

    /* 构造命令数据 */
    cmd->head = VISION_TX_HEADER;
    cmd->mode = mode;
    cmd->yaw = yaw;
    cmd->yaw_vel = yaw_vel;
    cmd->yaw_acc = yaw_acc;
    cmd->pitch = pitch;
    cmd->pitch_vel = pitch_vel;
    cmd->pitch_acc = pitch_acc;

    /* 计算并追加CRC */
    vision_crc16_append((uint8_t *)cmd, VISION_TX_PACKET_SIZE - 2);

    /* 发送数据 */
    if (CDC_Transmit_FS(tx_buffer, VISION_TX_PACKET_SIZE) != USBD_OK) {
        vision_manager.tx_error_count++;
        return -1;
    }

    vision_manager.tx_count++;
    vision_manager.last_tx_time = HAL_GetTick();

    return 0;
}

/**
 * @brief  定期发送云台反馈数据给视觉上位机
 */
int32_t vision_protocol_send_feedback(
    uint8_t mode,
    const float *q,
    float yaw, float yaw_vel,
    float pitch, float pitch_vel,
    float bullet_speed, uint16_t bullet_count)
{
    static uint8_t tx_buffer[VISION_RX_PACKET_SIZE];
    VisionFeedbackData_t *feedback = (VisionFeedbackData_t *)tx_buffer;
    USBD_CDC_HandleTypeDef *cdc;

    /* 检查USB设备状态 */
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
        vision_manager.tx_error_count++;
        return -1;
    }

    cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (cdc == NULL || cdc->TxState != 0U) {
        vision_manager.tx_error_count++;
        return -1;
    }

    /* 构造反馈数据 */
    feedback->head = VISION_RX_HEADER;
    feedback->mode = mode;

    /* 拷贝四元数 */
    if (q != NULL) {
        feedback->q[0] = q[0];
        feedback->q[1] = q[1];
        feedback->q[2] = q[2];
        feedback->q[3] = q[3];
    } else {
        feedback->q[0] = 1.0f;  /* 默认单位四元数 */
        feedback->q[1] = 0.0f;
        feedback->q[2] = 0.0f;
        feedback->q[3] = 0.0f;
    }

    feedback->yaw = yaw;
    feedback->yaw_vel = yaw_vel;
    feedback->pitch = pitch;
    feedback->pitch_vel = pitch_vel;
    feedback->bullet_speed = bullet_speed;
    feedback->bullet_count = bullet_count;

    /* 计算并追加CRC */
    vision_crc16_append((uint8_t *)feedback, VISION_RX_PACKET_SIZE - 2);

    /* 发送数据 */
    if (CDC_Transmit_FS(tx_buffer, VISION_RX_PACKET_SIZE) != USBD_OK) {
        vision_manager.tx_error_count++;
        return -1;
    }

    vision_manager.tx_count++;
    vision_manager.last_tx_time = HAL_GetTick();

    return 0;
}

/* ============================================================================
 * 数据查询接口
 * ============================================================================ */

VisionCommandData_t* vision_protocol_get_latest_command(void)
{
    return &vision_manager.command;
}

VisionFeedbackData_t* vision_protocol_get_latest_feedback(void)
{
    return &vision_manager.feedback;
}

VisionProtocolManager_t* vision_protocol_get_manager(void)
{
    return &vision_manager;
}

/**
 * @brief  检查视觉通信连接状态
 * @note   根据最后接收时间判断是否已断开连接
 */
uint8_t vision_protocol_is_connected(uint32_t timeout_ms)
{
    uint32_t current_time = HAL_GetTick();
    uint32_t elapsed_time = current_time - vision_manager.last_rx_time;

    if (!vision_manager.is_connected) {
        return 0;
    }

    /* 如果距离最后接收超过指定超时时间，认为已断开 */
    if (elapsed_time > timeout_ms) {
        return 0;
    }

    return 1;
}

/* ============================================================================
 * 周期性任务
 * ============================================================================ */

void vision_protocol_periodic_task(void)
{
    uint32_t current_time = HAL_GetTick();

    /* 检测通信超时 (默认100ms) */
    if (vision_manager.is_connected) {
        if ((current_time - vision_manager.last_rx_time) > 100U) {
            vision_manager.rx_timeout_count++;
            if (vision_manager.rx_timeout_count > 5) {
                vision_manager.is_connected = 0;
                vision_manager.rx_timeout_count = 0;
            }
        } else {
            vision_manager.rx_timeout_count = 0;
        }
    }
}
