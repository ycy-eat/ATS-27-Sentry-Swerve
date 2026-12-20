/**
  ****************************(C) COPYRIGHT 2026 Polarbear*************************
  * @file       vision_protocol.h
  * @brief      自瞄上位机USB通信协议 - 头文件
  *             基于自瞄通信协议与收发链路.md 定义的协议
  * @note       支持直连视觉下位机的USB通信，独立于导航协议
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     2026-11-19      Claude          1. 新建文件，实现视觉通信协议
  *
  ****************************(C) COPYRIGHT 2026 Polarbear*************************
*/

#ifndef VISION_PROTOCOL_H
#define VISION_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * 通信协议基本定义
 * ============================================================================ */

/* 帧头定义 */
#define VISION_RX_HEADER 0xA5      /* 下位机→上位机 */
#define VISION_TX_HEADER 0x5A      /* 上位机→下位机 */

/* 波特率：直连协议固定921600 */
#define VISION_DIRECT_BAUD_RATE 921600

/* 帧长定义 */
#define VISION_TX_PACKET_SIZE 28    /* 上位机→下位机发送指令，28 B */
#define VISION_RX_PACKET_SIZE 42    /* 下位机→上位机反馈状态，42 B */

/* CRC初值 */
#define CRC16_INIT 0xFFFF

/* ============================================================================
 * 下位机 → 上位机：反馈数据结构 (42 B)
 * ============================================================================
 * 用途：下位机定期反馈IMU姿态、云台关节角、弹速等信息给视觉上位机
 *
 * 布局：
 *   偏移  长度/B  字段说明
 *   0     1       帧头 0x5A
 *   1     1       工作模式 (0=空闲, 1=自瞄, 2=小符, 3=大符)
 *   2     16      四元数 [w, x, y, z] (4个float)
 *   18    4       偏航角 yaw (rad)
 *   22    4       偏航角速度 yaw_vel (rad/s)
 *   26    4       俯仰角 pitch (rad)
 *   30    4       俯仰角速度 pitch_vel (rad/s)
 *   34    4       弹速 bullet_speed (m/s)
 *   38    2       累计发弹次数 bullet_count (uint16_t)
 *   40    2       CRC16 校验码 (低字节在前)
 */

typedef __packed struct {
    uint8_t head;                   /* 0x5A */
    uint8_t mode;                   /* 工作模式: 0=空闲, 1=自瞄, 2=小符, 3=大符 */
    float q[4];                     /* 四元数 [w, x, y, z] */
    float yaw;                      /* 偏航角 (rad) */
    float yaw_vel;                  /* 偏航角速度 (rad/s) */
    float pitch;                    /* 俯仰角 (rad) */
    float pitch_vel;                /* 俯仰角速度 (rad/s) */
    float bullet_speed;             /* 弹速 (m/s) */
    uint16_t bullet_count;          /* 累计发弹次数 */
    uint16_t crc16;                 /* CRC16校验码 */
} VisionFeedbackData_t;

/* ============================================================================
 * 上位机 → 下位机：控制指令结构 (28 B)
 * ============================================================================
 * 用途：上位机视觉模块向下位机发送云台控制命令
 *
 * 布局：
 *   偏移  长度/B  字段说明
 *   0     1       帧头 0xA5
 *   1     1       控制模式 (0=不控制, 1=控制不开火, 2=控制且开火)
 *   2     4       偏航目标角 yaw (rad)
 *   6     4       偏航角速度 yaw_vel (rad/s)
 *   10    4       偏航角加速度 yaw_acc (rad/s²)
 *   14    4       俯仰目标角 pitch (rad)
 *   18    4       俯仰角速度 pitch_vel (rad/s)
 *   22    4       俯仰角加速度 pitch_acc (rad/s²)
 *   26    2       CRC16 校验码 (低字节在前)
 */

typedef __packed struct {
    uint8_t head;                   /* 0xA5 */
    uint8_t mode;                   /* 控制模式: 0=不控制, 1=控制不开火, 2=控制且开火 */
    float yaw;                      /* 偏航目标角 (rad) */
    float yaw_vel;                  /* 偏航角速度 (rad/s) */
    float yaw_acc;                  /* 偏航角加速度 (rad/s²) */
    float pitch;                    /* 俯仰目标角 (rad) */
    float pitch_vel;                /* 俯仰角速度 (rad/s) */
    float pitch_acc;                /* 俯仰角加速度 (rad/s²) */
    uint16_t crc16;                 /* CRC16校验码 */
} VisionCommandData_t;

/* ============================================================================
 * 状态定义
 * ============================================================================ */

typedef enum {
    VISION_MODE_IDLE = 0,           /* 空闲 */
    VISION_MODE_AUTOAIM = 1,        /* 自瞄 */
    VISION_MODE_SMALL_RUNE = 2,     /* 小符 */
    VISION_MODE_BIG_RUNE = 3,       /* 大符 */
} VisionMode_t;

typedef enum {
    VISION_CTRL_NONE = 0,           /* 不控制 */
    VISION_CTRL_NO_FIRE = 1,        /* 控制但不开火 */
    VISION_CTRL_WITH_FIRE = 2,      /* 控制且开火 */
} VisionCtrlMode_t;

/* ============================================================================
 * 通信管理结构
 * ============================================================================ */

typedef struct {
    /* 接收统计 */
    uint32_t rx_count;              /* 接收帧数 */
    uint32_t rx_error_count;        /* 接收错误数 */
    uint32_t rx_crc_error;          /* CRC校验失败次数 */

    /* 发送统计 */
    uint32_t tx_count;              /* 发送帧数 */
    uint32_t tx_error_count;        /* 发送错误次数 */

    /* 时间戳 */
    uint32_t last_rx_time;          /* 最后接收时间 (ms) */
    uint32_t last_tx_time;          /* 最后发送时间 (ms) */

    /* 数据缓存 */
    VisionFeedbackData_t feedback;  /* 最新接收到的反馈数据 */
    VisionCommandData_t command;    /* 最新发送的控制命令 */

    /* 状态标志 */
    uint8_t is_connected;           /* 是否已连接 */
    uint8_t rx_timeout_count;       /* 接收超时计数器 */
} VisionProtocolManager_t;

/* ============================================================================
 * 接口函数声明
 * ============================================================================ */

/**
 * @brief  初始化视觉通信协议
 * @param  None
 * @retval None
 */
void vision_protocol_init(void);

/**
 * @brief  处理接收到的视觉数据
 * @param  data: 接收到的数据缓冲区
 * @param  length: 数据长度
 * @retval 0=处理成功, -1=处理失败
 */
int32_t vision_protocol_receive(const uint8_t *data, uint32_t length);

/**
 * @brief  发送云台控制命令给视觉上位机
 * @param  mode: 控制模式
 * @param  yaw: 偏航目标角 (rad)
 * @param  yaw_vel: 偏航角速度 (rad/s)
 * @param  yaw_acc: 偏航角加速度 (rad/s²)
 * @param  pitch: 俯仰目标角 (rad)
 * @param  pitch_vel: 俯仰角速度 (rad/s)
 * @param  pitch_acc: 俯仰角加速度 (rad/s²)
 * @retval 0=发送成功, -1=发送失败
 */
int32_t vision_protocol_send_command(
    uint8_t mode,
    float yaw, float yaw_vel, float yaw_acc,
    float pitch, float pitch_vel, float pitch_acc
);

/**
 * @brief  定期发送云台反馈数据给视觉上位机
 * @param  mode: 当前工作模式
 * @param  q: 四元数指针 [w, x, y, z]
 * @param  yaw: 偏航角 (rad)
 * @param  yaw_vel: 偏航角速度 (rad/s)
 * @param  pitch: 俯仰角 (rad)
 * @param  pitch_vel: 俯仰角速度 (rad/s)
 * @param  bullet_speed: 弹速 (m/s)
 * @param  bullet_count: 累计发弹次数
 * @retval 0=发送成功, -1=发送失败
 */
int32_t vision_protocol_send_feedback(
    uint8_t mode,
    const float *q,
    float yaw, float yaw_vel,
    float pitch, float pitch_vel,
    float bullet_speed, uint16_t bullet_count
);

/**
 * @brief  获取最新接收到的视觉命令数据
 * @param  None
 * @retval 指向VisionCommandData_t的指针
 */
VisionCommandData_t* vision_protocol_get_latest_command(void);

/**
 * @brief  获取最新接收到的反馈数据
 * @param  None
 * @retval 指向VisionFeedbackData_t的指针
 */
VisionFeedbackData_t* vision_protocol_get_latest_feedback(void);

/**
 * @brief  获取通信协议管理器指针
 * @param  None
 * @retval 指向VisionProtocolManager_t的指针
 */
VisionProtocolManager_t* vision_protocol_get_manager(void);

/* ============================================================================
 * 全局变量 (用于调试监控)
 * ============================================================================ */
extern VisionProtocolManager_t vision_manager;

/**
 * @brief  检查视觉通信连接状态
 * @param  timeout_ms: 超时时间 (ms)
 * @retval true=已连接, false=已断开
 */
uint8_t vision_protocol_is_connected(uint32_t timeout_ms);

/**
 * @brief  周期性任务 - 处理通信超时等
 * @param  None
 * @retval None
 */
void vision_protocol_periodic_task(void);

/* ============================================================================
 * CRC校验函数
 * ============================================================================ */

/**
 * @brief  计算CRC16校验码
 * @param  data: 数据指针
 * @param  length: 数据长度
 * @param  init_value: 初值
 * @retval CRC16结果
 */
uint16_t vision_crc16_calc(const uint8_t *data, uint32_t length, uint16_t init_value);

/**
 * @brief  验证CRC16校验码
 * @param  data: 数据指针
 * @param  length: 总长度 (包括CRC)
 * @retval true=校验通过, false=校验失败
 */
uint8_t vision_crc16_verify(const uint8_t *data, uint32_t length);

/**
 * @brief  计算并追加CRC16校验码到数据末尾
 * @param  data: 数据指针
 * @param  length: 数据长度 (不包括CRC)
 * @retval None
 */
void vision_crc16_append(uint8_t *data, uint32_t length);

#endif /* VISION_PROTOCOL_H */
