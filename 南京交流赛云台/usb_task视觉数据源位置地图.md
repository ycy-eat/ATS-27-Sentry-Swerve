# usb_task.c 中视觉相关代码位置地图

## 📍 关键函数位置

### 1. IMU状态发送函数
**函数名**: `unified_usb_send_imu_state()`  
**位置**: 第 545-576 行  
**功能**: 发送IMU数据（ID 0x02, 34字节）给ROS
**发送内容**:
```
[帧头] 0x5A
[长度] 28
[ID]   0x02
[CRC8] ...
[时间戳] HAL_GetTick() (4B)
[yaw]   angles[INS_YAW_ADDRESS_OFFSET] (4B) ⚠️ 这是原始IMU角度
[pitch] angles[INS_PITCH_ADDRESS_OFFSET] (4B) ⚠️ 这是原始IMU角度
[roll]  angles[INS_ROLL_ADDRESS_OFFSET] (4B) ⚠️ 这是原始IMU角度
[yaw_vel]   INS_gyro[Z] (4B)
[pitch_vel] INS_gyro[Y] (4B)
[roll_vel]  INS_gyro[X] (4B)
[CRC16] ...
```

**⚠️ 问题**: 现在发送的是 `get_INS_angle_point()`（原始IMU角度）  
**✅ 应该改为**: `gimbal_yaw_motor.absolute_angle`（经过云台处理的角度）

---

### 2. 关节状态发送函数
**函数名**: `unified_usb_send_joint_state()`  
**位置**: 第 634-662 行  
**功能**: 发送云台关节状态（ID 0x0C, 22字节）给ROS
**发送内容**:
```
[帧头] 0x5A
[长度] 16
[ID]   0x0C
[CRC8] ...
[时间戳] HAL_GetTick() (4B)
[big_yaw]   big_joint (4B) ← 来自 get_yaw_joint_angles()
[small_yaw] small_joint (4B) ← 来自 get_yaw_joint_angles()
[pitch]     angles[INS_PITCH_ADDRESS_OFFSET] (4B) ⚠️ 这是原始INS角度
[CRC16] ...
```

**✅ 正确的**: big_yaw 和 small_yaw 已经来自专门的处理函数  
**⚠️ 需要检查**: pitch 是否也应该用云台处理后的值？

---

### 3. 辅助函数：获取yaw关节角度
**函数名**: `get_yaw_joint_angles()`  
**位置**: 第 578-632 行  
**功能**: 获取经过处理的yaw轴角度
**返回**: `big_joint` 和 `small_joint` 两个值

---

### 4. 统一反馈发送函数
**函数名**: `unified_usb_send_ats_feedback()`  
**位置**: 第 664-678 行  
**功能**: 根据相位轮流发送IMU和关节状态
**调用关系**:
```
ats_feedback_tx_phase 循环 (0,1,2,3,0,...)
  ├─ 0: 空闲
  ├─ 1: 空闲
  ├─ 2: 调用 unified_usb_send_imu_state()
  └─ 3: 调用 unified_usb_send_joint_state()
```

---

### 5. 主循环中的调用位置
**位置**: 第 217 和 223 行 (在 usb_task 主循环中)
```c
// 发送IMU数据(>=100Hz) - 每10ms
if ((uint32_t)(now - last_imu_send) >= 10U) {
  last_imu_send = now;
  unified_usb_send_imu_state();    // 第217行
}

// 发送云台关节状态(>=100Hz) - 每10ms
if ((uint32_t)(now - last_joint_send) >= 10U) {
  last_joint_send = now;
  unified_usb_send_joint_state();   // 第223行
}
```

---

## 🔴 需要修改的地方

### 问题1: IMU的yaw/pitch/roll 数据源错误

**当前** (第564-571行):
```c
angles = get_INS_angle_point();
// 直接使用原始IMU角度
memcpy(ats_imu_state_tx + 8U,  &angles[INS_YAW_ADDRESS_OFFSET], 4U);
memcpy(ats_imu_state_tx + 12U, &angles[INS_PITCH_ADDRESS_OFFSET], 4U);
```

**应该改为**:
```c
gimbal_control_t *gimbal_data = get_gimlal_data();
if (gimbal_data != NULL) {
    // 使用云台处理后的绝对角度
    memcpy(ats_imu_state_tx + 8U,  &gimbal_data->gimbal_yaw_motor.absolute_angle, 4U);
    memcpy(ats_imu_state_tx + 12U, &gimbal_data->gimbal_pitch_motor.absolute_angle, 4U);
    memcpy(ats_imu_state_tx + 16U, &gimbal_data->gimbal_roll_motor.absolute_angle, 4U);
} else {
    // 降级：使用原始INS角度
    angles = get_INS_angle_point();
    memcpy(ats_imu_state_tx + 8U,  &angles[INS_YAW_ADDRESS_OFFSET], 4U);
    memcpy(ats_imu_state_tx + 12U, &angles[INS_PITCH_ADDRESS_OFFSET], 4U);
    memcpy(ats_imu_state_tx + 16U, &angles[INS_ROLL_ADDRESS_OFFSET], 4U);
}
```

### 问题2: 关节状态的pitch 数据源可能也有问题

**当前** (第657行):
```c
memcpy(ats_joint_state_tx + 16U, &angles[INS_PITCH_ADDRESS_OFFSET], 4U);
```

**应该考虑改为**:
```c
gimbal_control_t *gimbal_data = get_gimlal_data();
if (gimbal_data != NULL) {
    memcpy(ats_joint_state_tx + 16U, &gimbal_data->gimbal_pitch_motor.absolute_angle, 4U);
} else {
    memcpy(ats_joint_state_tx + 16U, &angles[INS_PITCH_ADDRESS_OFFSET], 4U);
}
```

---

## 📋 总结

| 位置 | 函数 | 行号 | 当前数据源 | 应该改为 |
|------|------|------|-----------|---------|
| IMU-yaw | `unified_usb_send_imu_state` | 566 | `get_INS_angle_point()` | `gimbal_yaw_motor.absolute_angle` |
| IMU-pitch | `unified_usb_send_imu_state` | 567 | `get_INS_angle_point()` | `gimbal_pitch_motor.absolute_angle` |
| IMU-roll | `unified_usb_send_imu_state` | 568 | `get_INS_angle_point()` | `gimbal_roll_motor.absolute_angle` |
| Joint-pitch | `unified_usb_send_joint_state` | 657 | `get_INS_angle_point()` | `gimbal_pitch_motor.absolute_angle` |

---

## ✅ 需要我帮你改这些地方吗？

我可以：
1. 直接修改这两个函数的数据源
2. 生成完整的修改代码
3. 解释每个修改的原因

只需要告诉我！
