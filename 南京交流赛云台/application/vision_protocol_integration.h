/**
  ****************************(C) COPYRIGHT 2026 Polarbear*************************
  * @file       vision_protocol_integration.h
  * @brief      自瞄协议与usb_task集成示例
  * @note       展示如何在usb_task中调用vision_protocol的各个接口
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     2026-11-19      Claude          1. 新建文件，提供集成示例
  *
  ****************************(C) COPYRIGHT 2026 Polarbear*************************
*/

#ifndef VISION_PROTOCOL_INTEGRATION_H
#define VISION_PROTOCOL_INTEGRATION_H

/**
 * ============================================================================
 * 集成指南
 * ============================================================================
 *
 * 在usb_task中使用vision_protocol的步骤:
 *
 * 1. 在usb_task初始化函数中调用:
 *    vision_protocol_init();
 *
 * 2. 在处理USB接收数据的部分调用:
 *    vision_protocol_receive(data, length);
 *
 * 3. 定期发送云台反馈数据(建议5ms或10ms一次):
 *    extern float INS_quat[4];
 *    extern const float* get_INS_angle_point(void);
 *    extern const float INS_gyro[3];
 *    const float* angles = get_INS_angle_point();
 *    vision_protocol_send_feedback(
 *        current_mode,
 *        INS_quat,
 *        angles[0], INS_gyro[0],  // yaw, yaw_vel
 *        angles[1], INS_gyro[1],  // pitch, pitch_vel
 *        bullet_speed,
 *        bullet_count
 *    );
 *
 * 4. 在云台控制部分,接收并使用来自视觉的命令:
 *    VisionCommandData_t* cmd = vision_protocol_get_latest_command();
 *    if (cmd->mode != VISION_CTRL_NONE) {
 *        // 使用cmd->yaw, cmd->pitch等进行云台控制
 *        // 同时支持yaw_vel, yaw_acc等速度/加速度控制
 *    }
 *
 * 5. 定期调用周期性任务(建议100ms调用一次):
 *    vision_protocol_periodic_task();
 *
 * ============================================================================
 * 协议细节说明
 * ============================================================================
 *
 * 下位机 → 上位机 (反馈, 42字节, 帧头0x5A):
 *   [帧头] [模式] [四元数4xfloat] [yaw角rad] [yaw_vel] [pitch角rad]
 *   [pitch_vel] [弹速] [累计发弹] [CRC16]
 *
 *   工作模式:
 *   - 0: 空闲
 *   - 1: 自瞄
 *   - 2: 小符
 *   - 3: 大符
 *
 * 上位机 → 下位机 (命令, 28字节, 帧头0xA5):
 *   [帧头] [控制模式] [yaw目标rad] [yaw_vel] [yaw_acc]
 *   [pitch目标rad] [pitch_vel] [pitch_acc] [CRC16]
 *
 *   控制模式:
 *   - 0: 不控制
 *   - 1: 控制但不开火
 *   - 2: 控制且开火
 *
 * ============================================================================
 * 使用示例代码片段
 * ============================================================================
 */

/*
 * 在usb_task.c中的usb_task()函数中添加如下代码:
 *
 * 初始化部分:
 * {
 *     MX_USB_DEVICE_Init();
 *     vision_protocol_init();  // 初始化视觉协议
 *     ...
 * }
 *
 * 主循环部分:
 * {
 *     // 发送反馈数据 (5ms间隔)
 *     if ((uint32_t)(now - last_feedback) >= 5U) {
 *         last_feedback = now;
 *         const float* angles = get_INS_angle_point();
 *         vision_protocol_send_feedback(
 *             Follow_Vision ? VISION_MODE_AUTOAIM : VISION_MODE_IDLE,
 *             INS_quat,
 *             angles[0], INS_gyro[0],  // yaw, yaw_vel
 *             angles[1], INS_gyro[1],  // pitch, pitch_vel
 *             Refree1_data.launching_frequency,  // 弹速
 *             0  // bullet_count
 *         );
 *     }
 *
 *     // 周期任务 (100ms间隔)
 *     if ((uint32_t)(now - last_periodic) >= 100U) {
 *         last_periodic = now;
 *         vision_protocol_periodic_task();
 *
 *         // 检查连接状态
 *         if (vision_protocol_is_connected(100)) {
 *             // 连接正常
 *         } else {
 *             // 连接中断,可进行报警或其他处理
 *         }
 *     }
 * }
 *
 * 接收处理部分 (在unified_usb_receive_bytes中):
 * {
 *     // 现有的ring buffer处理...
 *
 *     // 新增视觉协议处理
 *     if (frame_length == VISION_RX_PACKET_SIZE ||
 *         frame_length == VISION_TX_PACKET_SIZE) {
 *         vision_protocol_receive(frame, frame_length);
 *     }
 * }
 *
 * 云台控制部分:
 * {
 *     VisionCommandData_t* vision_cmd =
 *         vision_protocol_get_latest_command();
 *
 *     if (vision_cmd->mode != VISION_CTRL_NONE) {
 *         // 视觉命令优先级最高
 *         target_yaw = vision_cmd->yaw;
 *         target_pitch = vision_cmd->pitch;
 *
 *         // 支持速度/加速度前馈
 *         feed_forward_yaw_vel = vision_cmd->yaw_vel;
 *         feed_forward_pitch_vel = vision_cmd->pitch_vel;
 *
 *         // 可选:支持加速度前馈
 *         // feed_forward_yaw_acc = vision_cmd->yaw_acc;
 *         // feed_forward_pitch_acc = vision_cmd->pitch_acc;
 *
 *         if (vision_cmd->mode == VISION_CTRL_WITH_FIRE) {
 *             // 同时开火
 *             gimbal_fire_request = 1;
 *         }
 *     } else if (rc_is_valid()) {
 *         // 遥控器控制
 *         target_yaw = rc_yaw;
 *         target_pitch = rc_pitch;
 *     }
 * }
 */

/**
 * ============================================================================
 * CRC校验说明
 * ============================================================================
 *
 * CRC16参数:
 * - 初值: 0xFFFF
 * - 多项式: 0x1021 (反馈多项式 0x8408)
 * - 处理顺序: 逐字节、低位先处理
 * - 最终异或: 0x0000
 * - 结果字节序: 小端 (低字节在前)
 *
 * Python参考实现:
 *
 * def crc16(data):
 *     value = 0xFFFF
 *     for byte in data:
 *         value ^= byte
 *         for _ in range(8):
 *             value = (value >> 1) ^ (0x8408 if value & 1 else 0)
 *     return value
 *
 * # 测试向量
 * assert crc16(b"123456789") == 0x6F91
 *
 * # 直连下行示例: 控制但不开火，yaw=1 rad，其余为0
 * body = struct.pack("<BB6f", 0xA5, 1, 1.0, 0, 0, 0, 0, 0)
 * crc = crc16(body)
 * packet = body + struct.pack("<H", crc)
 * # 结果: A5 01 00 00 80 3F 00 00 00 00 ... 3E EC
 */

#endif /* VISION_PROTOCOL_INTEGRATION_H */
