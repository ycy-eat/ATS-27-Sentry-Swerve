// 如果你知道项目中云台的 CAN 标识（StdId），把下面的值改为实际值。
// 常见示例：0x201、0x200 等 —— 请根据工程中 gimbal.h / CAN ID 定义修改。
#ifndef GIMBAL_CAN_STDID
#define GIMBAL_CAN_STDID 0x201U
#endif

// 过滤发送：若帧目标为云台，则跳过发送（达到“切断通信”的效果）。
HAL_StatusTypeDef CAN_Send_Filtered(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *pHeader, uint8_t aData[], uint32_t *pTxMailbox)
{
    if (pHeader == NULL) return HAL_ERROR;

    // 判定标准帧 ID（若使用扩展帧或不同字段，请按工程实际字段调整）
    if (pHeader->IDE == CAN_ID_STD && pHeader->StdId == GIMBAL_CAN_STDID)
    {
        // 跳过发送到云台的帧
        return HAL_OK;
    }

    // 其余帧按原逻辑发送
    return HAL_CAN_AddTxMessage(hcan, pHeader, aData, pTxMailbox);
}