// Host test: gcc -std=c11 -I../Usr/Inc test_hold.c -o test_hold
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

enum { HAL_OK, FDCAN_RX_FIFO0, FDCAN_DLC_BYTES_8 = 8 };
typedef struct { unsigned Identifier, DataLength; } FDCAN_TxHeaderTypeDef, FDCAN_RxHeaderTypeDef;
typedef struct {
    unsigned node, index, captures, writes, triggers, mode, steer_writes, steer_mode, torques, speeds;
    int roll_test, status;
    int32_t torque, encoder, steer_speed, profile, bad_profile;
    int32_t speed, position, goal, steer, velocity;
    uint8_t reply[8];
} FDCAN_HandleTypeDef;

#define HAL_FDCAN_GetRxFifoFillLevel(can, fifo) 1
static int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *c, FDCAN_TxHeaderTypeDef *tx, uint8_t *d)
{
    c->node = tx->Identifier - 0x600;
    c->index = d[1] | (d[2] << 8);
    int32_t v;
    memcpy(&v, d+4, 4);
    if (c->node==1) {
        assert(c->index!=0x6063 && c->index!=0x607a && c->index!=0x6081);
        if (c->index==0x6060) assert(v==3);
    }
    if (c->roll_test && c->node==2 && d[0]!=0x40)
        assert(c->index==0x6040 && v==0);
    memcpy(c->reply, d, 8);
    c->reply[0] = d[0] == 0x40 ? 0x43 : 0x60;
    if (d[0] == 0x40) {
        v = c->node == 2 ? c->encoder : c->speed;
        if (c->index==0x6041) { c->reply[0]=0x4b; v=c->status; }
        if (c->node==2 && c->index==0x606c) v=c->steer_speed;
        if (c->node==2 && c->index==0x6081) v=c->profile+c->bad_profile;
        if (c->index == 0x6060) { c->reply[0]=0x4f; v=c->steer_mode; }
        if (c->node == 1 && c->index == 0x6063) {
            c->captures++;
            v = c->position;
        }
        memcpy(c->reply+4, &v, 4);
    } else if (c->node == 1) {
        if (c->index == 0x6060) c->mode = v;
        if (c->index == 0x607a) { c->writes++; c->goal = v; }
        if (c->index == 0x60ff) { assert(!v || c->mode == 3); c->velocity = v; c->speeds++; }
        if (c->index == 0x6040 && v == 0x3f) {
            assert(c->mode == 1 && c->goal == c->position && !c->velocity);
            c->triggers++;
        }
    } else if (c->index == 0x6060) {
        assert(v==1); c->steer_mode = v;
    } else if (c->index == 0x6071) {
        assert(d[0]==0x2b && !d[6] && !d[7]);
        c->torque=(int16_t)v;
        assert(!c->torque);
        c->torques++;
    } else if (c->index == 0x607a) {
        assert(c->steer_mode==1 && !c->torque);
        c->steer = v;
        c->steer_writes++;
    } else if (c->index==0x6081) {
        assert(d[0]==0x23);
        c->profile=v;
    }
    return HAL_OK;
}

static int HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *c, int fifo, FDCAN_RxHeaderTypeDef *rx, uint8_t *data)
{
    assert(fifo == FDCAN_RX_FIFO0);
    rx->Identifier = 0x580 + c->node;
    rx->DataLength = 8;
    memcpy(data, c->reply, 8);
    return HAL_OK;
}
#include "wheel_sdo.h"

int main(void)
{
    Bus bus = {0};
    Feedback f = {0};
    FDCAN_HandleTypeDef can = {.encoder=321, .position = -123456, .speed = 3000};
    uint32_t now = 0;
    int aligning=0;
    assert(!steer_changed(546,0,0) && steer_changed(547,0,0));
    assert(!steer_changed(-546,0,0) && steer_changed(-547,0,0));
    assert(!steer_changed(182,0,1) && steer_changed(183,0,1));
    #define RUN(ms,angle,speed,enabled) do { \
        for (unsigned k = 0; k < (ms); k++) { \
            ++now; \
            for (int pass = 0; pass < 2; pass++) \
                poll_wheel(&can, &bus, &f, (Target){angle,speed}, enabled, !(speed) && !aligning, now, can.roll_test); \
        } \
    } while (0)
    RUN(40, 0, 0, 0);
    assert(!f.ready && !can.mode);
    RUN(50, 320, 3000, 1);
    assert(f.ready && can.velocity == 3000);
    assert(can.steer_mode==1 && can.steer==321 && can.steer_writes==1);
    assert(can.profile==1342177);
    RUN(200,867,3000,1);
    assert(can.steer_writes==1);
    RUN(400,868,3000,1);
    assert(can.steer==868 && can.steer_writes>2);
    unsigned samples=f.samples, sw=can.speeds;
    RUN(1000,-600,3000,1);
    assert(can.steer==-600 && can.speeds-sw==200 && f.samples-samples==200 && !can.torques);
    // Stop at cruising speed: no immediate jump back to the reported angle.
    RUN(320,12000,3000,1);
    assert(bus.velocity>STEER_RATE-1);
    int prev=can.steer;
    can.encoder=prev;
    RUN(70, -200,0,1);
    assert(can.steer>prev && bus.velocity>0 && bus.velocity<STEER_RATE);
    RUN(200, -200,0,1);
    assert(!bus.velocity && !can.velocity && !bus.parked && !can.captures);
    // Steering moving, drive stopped, then one short zero crossing.
    can.speed=0; can.steer_speed=-9000;
    RUN(180,-200,0,1);
    assert(!bus.parked && !can.captures);
    can.steer_speed=0;
    RUN(85,-200,0,1);
    can.speed=-120;
    RUN(20,-200,0,1);
    can.speed=0;
    RUN(85,-200,0,1);
    assert(!bus.parked && !can.captures);
    can.encoder=can.steer-7;
    RUN(50,-200,0,1);
    assert(bus.parked && can.mode==3 && !can.triggers && can.steer==can.encoder);
    assert(!can.captures && !can.velocity);
    sw=can.speeds;
    unsigned writes=can.steer_writes;
    can.encoder+=10; can.position+=10;
    RUN(200,-200,0,1);
    assert(can.steer_writes==writes && !can.writes && !can.captures);
    assert(can.speeds-sw==40 && can.mode==3 && can.velocity==0);
    can.speed=200;
    RUN(1000,-200,0,1);
    assert(can.speeds-sw==240 && !can.velocity && can.mode==3);
    can.speed=0;
    aligning=1;
    RUN(500, -200,0,1);
    assert(!bus.parked && can.steer==-200 && can.mode==3);
    aligning=0;
    RUN(180, 9000,-400,1);
    RUN(60, -200,0,1);
    RUN(150,-4000,400,1);
    assert(!bus.parked && can.velocity==400 && bus.velocity<0);
    RUN(30, -200, 0, 0);
    assert(!can.torque && !f.ready && !can.velocity);
    can.encoder=370;
    RUN(500,2400,400,1);
    assert(can.steer_mode==1 && can.steer==2400);
    bus.waiting=1;
    bus.sent=now-15;
    RUN(2,2000,400,1);
    assert(!f.ready && can.torque==0);
    RUN(40,0,0,0);
    assert(!can.velocity);
    RUN(60,2400,400,1);
    can.encoder=30600;
    RUN(15,2000,400,1);
    assert(!can.torque && !can.velocity && !f.ready);
    RUN(40,0,0,0);
    can.encoder=0; can.bad_profile=1;
    RUN(100,2000,400,1);
    assert(!f.ready && !can.velocity);
    Bus model={0};
    for (unsigned ms=5;ms<5000;ms+=5) {
        float before=model.velocity;
        int32_t p=plan_steer(&model,(Target){ms<1400 ? 30583 : -30583,100},ms>=3600,ms);
        assert(p>=-30583 && p<=30583);
        assert(fabsf(model.velocity)<=STEER_RATE);
        assert(fabsf(model.velocity-before)<=STEER_ACCEL*.005f+.01f);
    }
    assert(model.velocity==0);
    bus=(Bus){0}; f=(Feedback){0};
    can=(FDCAN_HandleTypeDef){.roll_test=1,.status=0x270,.encoder=25000};
    RUN(50,0,9900,0);
    assert(!f.ready && !can.velocity && bus.steer_status==0x270);
    RUN(100,-25000,80000,1);
    assert(f.ready && can.velocity==67108 && !can.steer_writes && !can.torques);
    RUN(40,20000,-80000,1);
    assert(can.velocity==-67108);
    RUN(300,1000,0,1);
    assert(!can.captures && !can.velocity && can.mode==3);
    can.status=0x237;
    RUN(80,1200,3000,1);
    assert(!f.ready && !can.velocity);
    can.status=0x270;
    RUN(80,1200,3000,1);
    assert(f.ready && can.velocity==3000);
    RUN(50,1200,3000,0);
    assert(!f.ready && !can.velocity);
    RUN(70,1200,3000,1);
    can.roll_test=0;
    RUN(50,1200,0,0);
    assert(!f.ready && !can.velocity && !can.steer_writes && !can.torques);
    puts("PASS roll only, disabled steering, speed limit, fault, watchdog");
    puts("PASS: 3 deg, accel, brake, dual-speed dwell, profile readback");
    puts("PASS: read only, moving, stop dwell, zero speed without drive lock, steering, reverse, recapture, disable");
}
