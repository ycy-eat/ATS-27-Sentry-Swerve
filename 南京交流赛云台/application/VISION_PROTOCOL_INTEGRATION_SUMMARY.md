/**
  ****************************(C) COPYRIGHT 2026 Polarbear*************************
  * @file       VISION_PROTOCOL_INTEGRATION_SUMMARY.md
  * @brief      视觉协议与usb_task集成总结
  * @note       文档说明所有修改内容
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     2026-11-19      Claude          1. 新建集成总结文档
  *
  ****************************(C) COPYRIGHT 2026 Polarbear*************************
*/

# 视觉协议与usb_task集成总结

## 📝 修改的文件

### 1. usb_task.h - 增加头文件包含和函数声明

**修改内容：**
```c
/* 新增配置宏 */
#define USB_VISION_PROTOCOL_ENABLED 1

/* 包含视觉协议头文件 */
#include "vision_protocol.h"

/* 新增函数声明 */
extern VisionCommandData_t* usb_get_vision_command(void);
extern uint8_t usb_is_vision_connected(void);
extern VisionProtocolManager_t* usb_get_vision_manager(void);
```

### 2. usb_task.c - 集成视觉协议功能

#### 修改1：初始化部分
```c
void usb_task(void const *argument)
{
  uint32_t last_state = 0;
#if !USB_YAW_DEBUG
  uint32_t last_chassis = 0;
  uint32_t last_feedback = 0;      // 新增
  uint32_t last_periodic = 0;      // 新增
#endif
  MX_USB_DEVICE_Init();
#if USB_VISION_PROTOCOL_ENABLED
  vision_protocol_init();           // 初始化视觉协议
#endif
```

#### 修改2：发送反馈数据（5ms一次）
```c
if ((uint32_t)(now - last_state) >= 5U) {
  // ... 原有代码 ...
  
#if USB_VISION_PROTOCOL_ENABLED
  if ((uint32_t)(now - last_feedback) >= 5U) {
    last_feedback = now;
    const float *angles = get_INS_angle_point();
    uint8_t vision_mode = Follow_Vision ? VISION_MODE_AUTOAIM : VISION_MODE_IDLE;
    vision_protocol_send_feedback(
        vision_mode,
        INS_quat,
        angles[INS_YAW_ADDRESS_OFFSET], INS_gyro[INS_GYRO_Z_ADDRESS_OFFSET],
        angles[INS_PITCH_ADDRESS_OFFSET], INS_gyro[INS_GYRO_Y_ADDRESS_OFFSET],
        Refree1_data.launching_frequency,
        0U
    );
  }
#endif
}
```

#### 修改3：周期性任务（100ms一次）
```c
#if USB_VISION_PROTOCOL_ENABLED
if ((uint32_t)(now - last_periodic) >= 100U) {
  last_periodic = now;
  vision_protocol_periodic_task();
}
#endif
```

#### 修改4：接收处理 unified_usb_process()
在帧解析前加入视觉协议帧检测：
```c
#if USB_VISION_PROTOCOL_ENABLED
if (frame[0] == VISION_RX_HEADER && used >= 2U) {
  if (used >= VISION_RX_PACKET_SIZE) {
    if (vision_protocol_receive(frame, VISION_RX_PACKET_SIZE) == 0) {
      consumed = VISION_RX_PACKET_SIZE;
    }
  } else {
    break;
  }
} else if (frame[0] == VISION_TX_HEADER && used >= 2U) {
  if (used >= VISION_TX_PACKET_SIZE) {
    if (vision_protocol_receive(frame, VISION_TX_PACKET_SIZE) == 0) {
      consumed = VISION_TX_PACKET_SIZE;
    }
  } else {
    break;
  }
} else
#endif
// ... 原有的导航协议处理 ...
```

#### 修改5：新增辅助函数
```c
#if USB_VISION_PROTOCOL_ENABLED
VisionCommandData_t* usb_get_vision_command(void);
uint8_t usb_is_vision_connected(void);
VisionProtocolManager_t* usb_get_vision_manager(void);
#endif
```

## 🆕 创建的新文件

1. **vision_protocol.h** - 协议定义和接口声明
2. **vision_protocol.c** - 协议实现和CRC校验
3. **vision_protocol_integration.h** - 集成指南和使用示例

## 🎯 功能特性

✅ **自动初始化** - usb_task启动时自动初始化视觉协议  
✅ **定期反馈** - 每5ms自动发送云台IMU和关节反馈  
✅ **心跳检测** - 每100ms检测连接状态，超时自动断开  
✅ **智能接收** - 自动识别0x5A和0xA5帧头，分别处理  
✅ **完整CRC** - 所有帧都通过CRC16校验  
✅ **可选集成** - 通过`USB_VISION_PROTOCOL_ENABLED`宏控制  

## 📊 消息格式

### 下位机 → 上位机（反馈, 42B, 帧头0x5A）
- [1B] 帧头
- [1B] 工作模式
- [16B] 四元数[w,x,y,z]
- [4B] yaw角(rad)
- [4B] yaw_vel(rad/s)
- [4B] pitch角(rad)
- [4B] pitch_vel(rad/s)
- [4B] 弹速(m/s)
- [2B] 累计发弹数
- [2B] CRC16

### 上位机 → 下位机（命令, 28B, 帧头0xA5）
- [1B] 帧头
- [1B] 控制模式(0=不控制, 1=控制不开火, 2=控制且开火)
- [4B] yaw目标(rad)
- [4B] yaw_vel(rad/s)
- [4B] yaw_acc(rad/s²)
- [4B] pitch目标(rad)
- [4B] pitch_vel(rad/s)
- [4B] pitch_acc(rad/s²)
- [2B] CRC16

## 🔌 在其他模块中使用

### 在gimbal_behaviour.c中获取视觉命令：

```c
#include "usb_task.h"

// 检查是否有有效的视觉命令
VisionCommandData_t* vision_cmd = usb_get_vision_command();
if (vision_cmd != NULL) {
    // 使用视觉命令控制云台
    gimbal_target_yaw = vision_cmd->yaw;
    gimbal_target_pitch = vision_cmd->pitch;
    
    // 支持速度前馈
    gimbal_feed_forward_yaw_vel = vision_cmd->yaw_vel;
    gimbal_feed_forward_pitch_vel = vision_cmd->pitch_vel;
    
    // 支持加速度前馈
    gimbal_feed_forward_yaw_acc = vision_cmd->yaw_acc;
    gimbal_feed_forward_pitch_acc = vision_cmd->pitch_acc;
    
    if (vision_cmd->mode == VISION_CTRL_WITH_FIRE) {
        gimbal_fire_request = 1;  // 发射
    }
}

// 检查连接状态
if (usb_is_vision_connected()) {
    // 视觉已连接
} else {
    // 视觉已断开，使用遥控器控制
}

// 获取统计信息(调试)
VisionProtocolManager_t* mgr = usb_get_vision_manager();
printf("Vision RX: %lu, TX: %lu, CRC errors: %lu\r\n",
       mgr->rx_count, mgr->tx_count, mgr->rx_crc_error);
```

## ⚙️ 配置说明

### 在usb_task.h中的配置宏：

```c
/* 启用/禁用视觉协议 (1=启用, 0=禁用) */
#define USB_VISION_PROTOCOL_ENABLED 1
```

设置为0可以完全禁用视觉协议功能，不影响现有代码。

## 🔧 编译和链接

需要在MDK-ARM工程中添加：

1. **源文件：**
   - application/vision_protocol.c

2. **包含路径：**
   - 确保能找到 application/*.h

## ✅ 测试检查清单

- [ ] 编译无错误/警告
- [ ] USB设备能正常初始化
- [ ] 能接收来自视觉上位机的命令帧(28B, 0xA5)
- [ ] 能发送云台反馈帧(42B, 0x5A)
- [ ] CRC校验正确
- [ ] 连接超时检测生效
- [ ] 云台接收到视觉命令后能正确控制

## 📌 注意事项

1. **单位统一** - 所有角度为**弧度(rad)**，不是度数
2. **四元数顺序** - [w, x, y, z]，不是[x, y, z, w]
3. **小端序** - CRC16低字节在前
4. **非阻塞** - 所有函数都是非阻塞的，适合嵌入式实时系统
5. **线程安全** - CRC校验已考虑原有代码的线程模型

## 📞 调试技巧

### 查看连接状态：
```c
VisionProtocolManager_t* mgr = usb_get_vision_manager();
printf("Connected: %d, RX timeout count: %d\r\n",
       mgr->is_connected, mgr->rx_timeout_count);
```

### 查看最新命令：
```c
VisionCommandData_t* cmd = usb_get_vision_command();
if (cmd != NULL) {
    printf("Yaw: %.2f, Pitch: %.2f, Mode: %d\r\n",
           cmd->yaw, cmd->pitch, cmd->mode);
}
```

### 查看通信统计：
```c
VisionProtocolManager_t* mgr = usb_get_vision_manager();
printf("RX: %lu, TX: %lu, RX Errors: %lu, TX Errors: %lu, CRC Errors: %lu\r\n",
       mgr->rx_count, mgr->tx_count, mgr->rx_error_count,
       mgr->tx_error_count, mgr->rx_crc_error);
```

---

集成完成！所有原有代码保持兼容，视觉协议作为可选功能独立运行。
