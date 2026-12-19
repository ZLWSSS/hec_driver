#pragma once
#include <stdint.h>
#include <math.h>
#include <string.h>

typedef struct { int32_t angle, speed; } Target;
typedef struct { int32_t angle, speed; uint32_t samples, ready; } Feedback;
typedef struct { uint32_t seq, enable; Target target[2]; } Request;
typedef struct {
    uint32_t magic, seq;
    Feedback wheel[2];
    uint32_t holding[2], zero[2], steer_mode[2];
    int32_t torque_pct[2];
} Report;
_Static_assert(sizeof(Report)==72, "SPI payload before checksum");
typedef struct {
    uint8_t node, command;
    uint16_t index;
    int32_t value;
} Sdo;
typedef struct {
    uint32_t sent, still_since, plan_ms, write_ms, feedback_ms;
    float position, velocity;
    int32_t goal, steer_speed;
    int32_t steer_target;
    unsigned step;
    uint16_t steer_status;
    uint8_t roll, roll_enabled;
    uint8_t waiting, still, parked, braking, failed;
} Bus;

// Dedicated commands outside the normal enable mask. Older firmware stays disabled.
#define ROLL_IDLE 0x524F4C10u
#define ROLL_RUN  0x524F4C12u
#define ROLL_MAX_RAW 67108 // floor(60 * 512 * 4096 / 1875)
enum {
    READ_POS, READ_SPEED, INIT, DRIVE_MODE, DRIVE_ZERO, STEER_OFF, STEER_MODE, STEER_PROFILE, CHECK_PROFILE,
    SEED, STEER_ARM, STEER_ENABLE, DRIVE_ENABLE,
    RUN_POS, RUN_SPEED, RUN_STEER_SPEED, SET_POS, SET_SPEED,
    R_OFF, R_DRIVE_OFF, R_CHECK, R_MODE, R_ZERO, R_ENABLE,
    R_STATUS, R_ANGLE, R_SPEED, R_TARGET,
    STOP_TORQUE, STOP_STEER, STOP_SPEED, STOP_DRIVE
};
// 4096 inc/rev: 112 raw is about 0.1 rpm. Only count fresh speed responses.
#define STILL_RAW 112
#define STILL_MS 100u
// 606C is motor speed. 5:1 reduction, 65536 inc/rev. +/-0.5 motor rpm = 0.6 deg/s.
#define STEER_STILL_RAW 8948
#define STEER_PROFILE_RAW 1342177 // 75 motor rpm = 90 output deg/s
#define STEER_RATE (75.0f * 65536.0f / 360.0f)
#define STEER_ACCEL (450.0f * 65536.0f / 360.0f)
#define WRITE_MS 20u
// 65536 counts/turn. Compare against the last accepted target, not encoder noise.
#define STEER_STEP_DEG 3
#define ALIGN_STEP_DEG 1
static int steer_changed(int32_t target, int32_t last, int aligning)
{
    int64_t delta = (int64_t)target - last;
    return (delta < 0 ? -delta : delta) * 360 >
           (aligning ? ALIGN_STEP_DEG : STEER_STEP_DEG) * 65536;
}
// Accept a heading only after the input deadband. Interpolate accepted steps
// in encoder counts. A park request ignores the host's snap back to feedback.
static int32_t plan_steer(Bus *b, Target target, int park, uint32_t now)
{
    uint32_t elapsed = now - b->plan_ms;
    b->plan_ms = now;
    float dt = (elapsed > 15u ? 15u : elapsed) * 0.001f;
    if (!park && (b->braking || b->parked)) {
        b->goal = (int32_t)lroundf(b->position);
        b->braking = b->parked = 0;
    }
    if (park) b->braking = 1;
    else if (steer_changed(target.angle,b->goal,!target.speed)) b->goal = target.angle;
    // The old velocity already accounts for half of this integration step.
    float error = b->goal - b->position - b->velocity*(0.5f*dt);
    float dv = STEER_ACCEL * dt;
    // Braking distance including a half sample of travel.
    float desired = 0;
    if (!park && dt > 0) {
        float bound = sqrtf(2.0f * STEER_ACCEL * fabsf(error) + 0.25f*dv*dv) - 0.5f*dv;
        if (bound > STEER_RATE) bound = STEER_RATE;
        desired = error < 0 ? -bound : bound;
    }
    float old = b->velocity;
    b->velocity = desired > old+dv ? old+dv : desired < old-dv ? old-dv : desired;
    b->position += (old + b->velocity) * (0.5f*dt);
    if (!park && fabsf(b->position-b->goal)<0.5f && fabsf(old)<=dv && fabsf(b->velocity)<=dv) {
        b->position = b->goal;
        b->velocity = 0;
    }
    if (b->position > 30583 || b->position < -30583) {
        b->position = b->position > 0 ? 30583 : -30583;
        b->velocity = 0;
    }
    return (int32_t)lroundf(b->position);
}

static const Sdo steps[] = {
    {2,0x40,0x6063,0}, {1,0x40,0x606C,0},
    {1,0x2B,0x6040,6}, {1,0x2F,0x6060,3},
    {1,0x23,0x60FF,0}, // Preserve the drive's own acceleration/deceleration settings.
    {2,0x2B,0x6040,6}, {2,0x2F,0x6060,1},
    {2,0x23,0x6081,STEER_PROFILE_RAW}, {2,0x40,0x6081,0},
    {2,0x23,0x607A,0}, {2,0x2B,0x6040,0x2F}, {2,0x2B,0x6040,0x103F},
    {1,0x2B,0x6040,0x0F},
    {2,0x40,0x6063,0}, {1,0x40,0x606C,0},
    {2,0x40,0x606C,0}, {2,0x23,0x607A,0}, {1,0x23,0x60FF,0},
    // Bench: the only write to node 2 is Disable voltage.
    {2,0x2B,0x6040,0}, {1,0x2B,0x6040,6}, {2,0x40,0x6041,0},
    {1,0x2F,0x6060,3}, {1,0x23,0x60FF,0}, {1,0x2B,0x6040,15},
    {2,0x40,0x6041,0}, {2,0x40,0x6063,0}, {1,0x40,0x606C,0}, {1,0x23,0x60FF,0},
    // Clear any residual torque demand on shutdown.
    {2,0x2B,0x6071,0}, {2,0x2B,0x6040,6}, {1,0x23,0x60FF,0}, {1,0x2B,0x6040,6}
};

static void stop_wheel(Bus *b, Feedback *f)
{
    f->ready = 0;
    b->step = b->roll ? STOP_STEER : STOP_TORQUE;
    b->steer_status = 0;
    b->still = b->failed = 0;
}

static void wheel_ack(Bus *b, Feedback *f, int32_t value, int enable,
                      int park, uint32_t now)
{
    unsigned step = b->step++;
    switch (step) {
    case R_CHECK:
    case R_STATUS:
        b->steer_status = (uint16_t)value;
        // Only accept an explicit Switch on disabled state (CiA 402).
        if ((value & 0x4f) != 0x40) stop_wheel(b,f);
        else if (step == R_CHECK && !b->roll_enabled) b->step = R_ANGLE;
        break;
    case R_ANGLE:
        f->angle = value;
        break;
    case R_SPEED:
        f->speed = value;
        f->samples++;
        if (!b->roll_enabled) b->step = R_STATUS;
        break;
    case R_TARGET:
        b->step = R_STATUS;
        break;
    case CHECK_PROFILE:
        if (value != STEER_PROFILE_RAW) stop_wheel(b,f);
        break;
    case READ_POS:
    case RUN_POS:
        f->angle = value;
        break;
    case READ_SPEED:
    case RUN_SPEED:
        f->speed = value;
        f->samples++;
        if (step == READ_SPEED) {
            if (!enable) b->step = READ_POS;
        }
        break;
    case RUN_STEER_SPEED:
        b->steer_speed = value;
        if (!enable || !park || !b->braking || b->parked || b->velocity != 0 ||
            f->speed < -STILL_RAW || f->speed > STILL_RAW ||
            value < -STEER_STILL_RAW || value > STEER_STILL_RAW) {
            b->still = 0;
        } else if (!b->still || now-b->feedback_ms > 15u) {
            b->still = 1;
            b->still_since = now;
        }
        b->feedback_ms = now;
        break;
    case SET_SPEED: // Keep node 1 in mode 3 and refresh 0x60FF even while parked.
        b->step = RUN_POS;
        break;
    case STOP_DRIVE:
        b->parked = b->braking = 0;
        b->step = b->failed ? (b->roll ? STOP_STEER : STOP_TORQUE) : READ_POS;
        if (!b->failed) b->roll = b->roll_enabled = 0;
        b->failed = 0;
        break;
    default:
        break; // sequential SDO writes
    }
    f->ready = b->roll ? (b->roll_enabled && b->step >= R_STATUS && b->step < STOP_TORQUE)
                       : (b->step >= RUN_POS && b->step < R_OFF);
}

static void poll_wheel(FDCAN_HandleTypeDef *can, Bus *b, Feedback *f,
                       Target target, int enable, int park, uint32_t now, int roll)
{
    // Switch modes only at a transaction boundary, after the prior shutdown.
    if (roll && b->step == READ_POS && !b->waiting) {
        b->roll = 1;
        b->roll_enabled = enable;
        b->step = R_OFF;
    }
    Sdo s = steps[b->step];
    uint8_t data[8] = {0};
    FDCAN_RxHeaderTypeDef rx;
    if (!enable || !park) b->still = 0;
    if (b->waiting) {
        if (now - b->sent >= 15) {
            b->waiting = b->still = 0;
            if (b->step >= STOP_TORQUE) {
                // A missing node must not prevent stopping the other one.
                b->failed = 1;
                if (++b->step > STOP_DRIVE) { b->step = b->roll ? STOP_STEER : STOP_TORQUE; b->failed = 0; }
            } else if (b->step >= INIT) stop_wheel(b,f);
            return;
        }
        if (HAL_FDCAN_GetRxFifoFillLevel(can, FDCAN_RX_FIFO0)) {
            if (HAL_FDCAN_GetRxMessage(can, FDCAN_RX_FIFO0, &rx, data) != HAL_OK ||
                rx.Identifier != 0x580u + s.node || rx.DataLength != FDCAN_DLC_BYTES_8 ||
                data[0] != (s.command == 0x40 ? (s.index == 0x6041 ? 0x4B : s.index == 0x6060 ? 0x4F : 0x43) : 0x60) ||
                data[1] != (uint8_t)s.index || data[2] != s.index >> 8 || data[3]) return;
            int32_t value;
            memcpy(&value, data+4, 4);
            b->waiting = 0;
            wheel_ack(b, f, value, enable && !roll, park, now);
        }
        return;
    }
    if (now == b->sent) return;
    if (b->step >= INIT && b->step < STOP_TORQUE &&
        (b->roll ? (!roll || enable != b->roll_enabled) : (!enable || roll)))
        stop_wheel(b,f);
    int32_t position = f->angle;
    int latch = 0;
    if (b->step == SET_POS) {
        if (f->angle < -30583 || f->angle > 30583 ||
            (!park && (target.angle < -30583 || target.angle > 30583))) {
            stop_wheel(b,f);
        } else {
            position = plan_steer(b,target,park,now);
            latch = park && !b->parked && b->still && now-b->still_since >= STILL_MS &&
                    now-b->feedback_ms <= 5u;
            if (latch) position = f->angle;
            else if (b->parked || position == b->steer_target || now-b->write_ms < WRITE_MS) {
                b->step = SET_SPEED;
                b->sent = now;
                return;
            }
        }
    }
    s = steps[b->step];
    if (b->roll && b->step == STOP_STEER) s.value = 0;
    if (b->step == R_TARGET)
        s.value = target.speed > ROLL_MAX_RAW ? ROLL_MAX_RAW :
                  target.speed < -ROLL_MAX_RAW ? -ROLL_MAX_RAW : target.speed;
    if (b->step == SEED || b->step == SET_POS) s.value = position;
    if (b->step == SET_SPEED) s.value = park ? 0 : target.speed;
    FDCAN_TxHeaderTypeDef tx = {0};
    tx.Identifier = 0x600u + s.node;
    tx.DataLength = FDCAN_DLC_BYTES_8;
    data[0] = s.command;
    data[1] = (uint8_t)s.index;
    data[2] = s.index >> 8;
    data[3] = 0;
    memcpy(data+4, &s.value, s.command == 0x2B ? 2 : 4);
    if (HAL_FDCAN_AddMessageToTxFifoQ(can, &tx, data) == HAL_OK) {
        if (b->step == SEED || b->step == SET_POS) {
            b->steer_target = s.value;
            b->write_ms = now;
            if (b->step == SEED || latch) {
                b->position = b->goal = s.value;
                b->velocity = 0;
                b->plan_ms = now;
                b->parked = b->braking = latch;
            }
        }
        b->waiting = 1;
        b->sent = now;
    }
}
