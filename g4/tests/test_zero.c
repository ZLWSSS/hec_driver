#include <stdint.h>
#include <assert.h>
#include <string.h>
#include <stdio.h>
enum { HAL_OK, FDCAN_RX_FIFO0, FDCAN_DLC_BYTES_8=8 };
typedef struct { unsigned Identifier, DataLength; } FDCAN_TxHeaderTypeDef,FDCAN_RxHeaderTypeDef;
typedef struct {
    int mode,method,status,pos,saves,fail;
    uint8_t reply[8];
} FDCAN_HandleTypeDef;
static unsigned tick;
static unsigned HAL_GetTick(void){return tick++;}
static void HAL_Delay(unsigned t){tick+=t;}
#define HAL_FDCAN_GetRxFifoFillLevel(c,f) 1
static int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *c,FDCAN_TxHeaderTypeDef *tx,uint8_t *d){
    assert(tx->Identifier==0x602 && tx->DataLength==8);
    int idx=d[1]+256*d[2],v=d[4];
    assert(d[3]==(idx==0x2ff0));
    memcpy(c->reply,d,8);
    if(d[0]==0x40){
        c->reply[0]=idx==0x6063?0x43:idx==0x6041?0x4b:0x4f;
        v=idx==0x6063?c->pos:idx==0x6041?c->status:idx==0x6060?c->mode:c->method;
        memcpy(c->reply+4,&v,4);
    }else{
        c->reply[0]=0x60;
        switch(idx){
        case 0x6060:c->mode=v;break;
        case 0x6098:c->method=v;break;
        case 0x6040:
            if(v==15)c->status=0x237;
            if(v==31){
                assert(c->method==35 && c->mode==6 && c->status==0x237);
                if(c->fail==1)c->reply[0]=0x80;
                else {c->pos=0;c->status=0x5637;}
            }
            if(!v)c->status=0x270;
            break;
        case 0x2ff0:
            assert(v==1 && c->status==0x270 && c->mode==1 && c->method==12 && !c->pos);
            if(c->fail==2)c->reply[3]=0;
            c->saves++;break;
        default:assert(0);
        }
    }
    return HAL_OK;
}
static int HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *c,int fifo,FDCAN_RxHeaderTypeDef *rx,uint8_t *d){
    assert(fifo==FDCAN_RX_FIFO0);rx->Identifier=0x582;rx->DataLength=8;memcpy(d,c->reply,8);return HAL_OK;
}
#include "wheel_zero.h"
int main(void){
    for(int fail=0;fail<3;fail++){
        FDCAN_HandleTypeDef c={1,12,0x231,-32000,0,fail,{0}};
        assert(zero_position(&c,0)==Z_MOVED && !c.saves);
        unsigned result=zero_position(&c,-32000);
        assert(result==(fail==1?Z_HOME:fail==2?Z_SAVE:Z_DONE));
        assert(c.saves==(fail!=1) && c.status==0x270 && c.mode==1 && c.method==12);
    }
    puts("PASS steer zero, restore, SDO abort, subindex");
}
