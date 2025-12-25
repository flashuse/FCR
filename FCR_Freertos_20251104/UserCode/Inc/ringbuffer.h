#ifndef _RINGBUFFER_H
#define _RINGBUFFER_H

#define RING_BUFF_SIZE 600//定义缓冲区大小


#include "bsp.h"
#define TRUE 1
#define FALSE 0

typedef struct ringBuff{
    unsigned int in;               //写入的位置
    unsigned int out;              //读出的位置
    unsigned char buffer[RING_BUFF_SIZE];     //数据域
}stRingBuff;


extern char WriteOneByteToRingBuffer(stRingBuff *ringBuf,char data);
extern bool IsRingBufferFull(stRingBuff *ringBuf);
extern char ReadOneByteFromRingBuffer(stRingBuff *ringBuf,char *data);
extern bool IsRingBufferEmpty(stRingBuff *ringBuf);
extern void WriteRingBuffer(stRingBuff *ringBuf,char *writeBuf,unsigned int len);
extern void ReadRingBuffer(stRingBuff *ringBuf,char *readBuf,unsigned int len);
#endif

