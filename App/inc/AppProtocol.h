#ifndef _APP_PROTOCOL_H_
#define _APP_PROTOCOL_H_

#include <stdint.h>

/* ==========================================
 * Master Command Structure (ID: 0x100)
 * Total Size: 48 Bytes (DLC_BYTES_48)
 * ========================================== */

// 슬레이브 개별 지령 구조체 (12 Bytes)
typedef struct {
    uint16_t controlWord;   // 제어 명령 (Enable, Reset 등)
    uint8_t  operationMode; // 제어 모드 (CSP, CSV, Torque 등)
    uint8_t  reserved;      // Padding for Alignment
    int32_t  targetPos;     // 목표 위치
    int32_t  targetVel;     // 목표 속도 (또는 FeedForward Torque)
} SlaveCmd_t;

// 마스터 전체 패킷 정의
typedef struct {
    uint8_t  aliveCounter;  // Master Heartbeat
    uint8_t  systemMode;    // Global System State
    uint8_t  padding[2];    // 4-byte Align
    
    SlaveCmd_t slave[3];    // 12 bytes * 3 = 36 bytes
    
    uint8_t  systemReserved[8]; // DLC 48Byte를 맞추기 위한 여유 공간
} MasterFrame_t;


/* ==========================================
 * Slave Feedback Structure (ID: 0x201~0x203)
 * Total Size: 16 Bytes (DLC_BYTES_16)
 * ========================================== */
typedef struct {
    uint16_t statusWord;    // 상태 비트
    uint8_t  ackCounter;    // Master AliveCounter Echo
    uint8_t  errorCode;     // 내부 에러 코드
    
    int32_t  actualPos;     // 현재 위치
    int32_t  actualVel;     // 현재 속도 (or Torque)
    
    uint32_t debugData;     // 디버그 데이터 (온도, 전압 등)
} SlaveFrame_t;

#endif /* _APP_PROTOCOL_H_ */