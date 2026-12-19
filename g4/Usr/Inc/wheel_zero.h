// Maintenance only. The normal SDO poller is idle on this bus during zeroing.
// The H7 passes the 24-byte request through unchanged. Never use drive enable.
#define ZERO_CHECK 0x5A430100u
#define ZERO_APPLY 0x5A410100u
enum { Z_IDLE, Z_ARMED, Z_DONE, Z_MOVED, Z_MODE, Z_HOME, Z_DISABLE, Z_RESTORE, Z_SAVE, Z_VERIFY };

static int zero_sdo(FDCAN_HandleTypeDef *can, uint8_t code, uint16_t index,
                    int32_t value, int32_t *out)
{
    FDCAN_TxHeaderTypeDef tx = {0};
    FDCAN_RxHeaderTypeDef rx;
    uint8_t sub = index == 0x2ff0;
    uint8_t d[8] = {code, index, index >> 8, sub};
    memcpy(d + 4, &value, 4);
    tx.Identifier = 0x602;
    tx.DataLength = FDCAN_DLC_BYTES_8;
    HAL_Delay(2);
    if (HAL_FDCAN_AddMessageToTxFifoQ(can, &tx, d) != HAL_OK) return 0;
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < (sub ? 1500u : 50u)) {
        if (!HAL_FDCAN_GetRxFifoFillLevel(can, FDCAN_RX_FIFO0)) continue;
        if (HAL_FDCAN_GetRxMessage(can, FDCAN_RX_FIFO0, &rx, d) != HAL_OK) return 0;
        if (rx.Identifier != 0x582 || rx.DataLength != FDCAN_DLC_BYTES_8 ||
            d[1] != (uint8_t)index || d[2] != index >> 8 || d[3] != sub) continue;
        if (code != 0x40) return d[0] == 0x60;
        if (d[0] != (index == 0x6063 ? 0x43 : index == 0x6041 ? 0x4b : 0x4f)) return 0;
        *out = 0;
        memcpy(out, d + 4, index == 0x6063 ? 4 : index == 0x6041 ? 2 : 1);
        return 1;
    }
    return 0;
}

static int zero_read(FDCAN_HandleTypeDef *can, uint16_t index, int32_t *v)
{
    return zero_sdo(can, 0x40, index, 0, v);
}
static int zero_write(FDCAN_HandleTypeDef *can, uint16_t index, int32_t v)
{
    return zero_sdo(can, index == 0x6040 ? 0x2b : 0x2f, index, v, NULL);
}

static int zero_lock(FDCAN_HandleTypeDef *can)
{
    int32_t status;
    if (!zero_write(can, 0x6040, 6) || !zero_write(can, 0x6040, 7) ||
        !zero_write(can, 0x6040, 15)) return 0;
    for (int i = 0; i < 50; i++) {
        HAL_Delay(15);
        if (!zero_read(can, 0x6041, &status) || (status & 8)) return 0;
        if (status & 4) {
            if (!zero_write(can, 0x6040, 31)) return 0;
            HAL_Delay(250);
            return zero_read(can, 0x6041, &status) && (status & 0x3008) == 0x1000;
        }
    }
    return 0;
}

static unsigned zero_position(FDCAN_HandleTypeDef *can, int32_t expected)
{
    int32_t pos, status, mode, method, v;
    if (expected < -32768 || expected > 32767 ||
        !zero_read(can, 0x6063, &pos) || pos < expected-25 || pos > expected+25)
        return Z_MOVED;
    if (!zero_read(can, 0x6041, &status) || (status & 12) ||
        !zero_read(can, 0x6060, &mode) || !zero_read(can, 0x6098, &method))
        return Z_MODE;

    int ok = zero_write(can, 0x6060, 6) && zero_write(can, 0x6098, 35) &&
             zero_read(can, 0x6060, &v) && v == 6 &&
             zero_read(can, 0x6098, &v) && v == 35 && zero_lock(can);
    for (int retry = 0; ; retry++) {
        zero_write(can, 0x6040, 0);
        HAL_Delay(120);
        if (zero_read(can, 0x6041, &status) && !(status & 4)) break;
        if (retry == 4) return Z_DISABLE;
    }
    HAL_Delay(250);
    int restored = zero_write(can, 0x6098, method);
    if (!zero_write(can, 0x6060, mode) || !restored) return Z_RESTORE;
    if (!ok || (status & 8)) return Z_HOME;
    HAL_Delay(150);
    if (!zero_read(can, 0x6063, &pos) || pos < -10 || pos > 10) return Z_VERIFY;
    if (!zero_write(can, 0x2ff0, 1)) return Z_SAVE;
    HAL_Delay(600);
    if (!zero_read(can, 0x6063, &pos) || pos < -10 || pos > 10) return Z_VERIFY;
    return Z_DONE;
}
