#ifndef OPTI_CIA_MASTER_H
#define OPTI_CIA_MASTER_H

#include "stm32g4xx_hal.h"
#include "AppProtocol.h"

#include <math.h> // S/W 지연 검증용

/* ==============================================
 * System Tuning Parameters (User Configuration)
 * ============================================== */

// [핵심] 사이클 주기 설정 (단위: ms)
// - 10 : 디버깅 모드 (100Hz)
// - 1  : 고속 제어 모드 (1kHz)
#define MASTER_CYCLE_MS       1

// [추가] 마이크로초 단위 자동 계산 (수정 불필요)
#define MASTER_CYCLE_US       (MASTER_CYCLE_MS * 1000)

// [핵심] 로그 출력 주기 설정 (단위: ms)
// - 1000 : 1초마다 출력
#define DEBUG_LOG_INTERVAL_MS 1000

// [자동 계산] 로그 출력을 위한 사이클 카운트 계산
// 예: 1000ms / 10ms = 100 (100사이클마다 출력)
// 예: 1000ms / 1ms  = 1000 (1000사이클마다 출력)
#define LOG_CYCLE_THRESHOLD   (DEBUG_LOG_INTERVAL_MS / MASTER_CYCLE_MS)

// [안전] 슬레이브 응답 대기 타임아웃 (단위: ms)
// 사이클 주기보다 짧거나 같아야 함 (여기선 여유 있게 설정하되 튜닝 필요)
#define RESPONSE_TIMEOUT_US   5000

/* ============================================== */

// 상태 머신 정의
typedef enum {
    MASTER_STATE_IDLE = 0,
    MASTER_STATE_SEND_SYNC,
    MASTER_STATE_WAIT_RESPONSE,
    MASTER_STATE_PROCESS_DATA,
    MASTER_STATE_ERROR
} MasterState_t;

// 슬레이브 정보 구조체 (4-byte Aligned)
typedef struct {
    uint32_t slaveId;
    uint32_t lastResponseTime; // us 단위
    uint8_t aliveCounter;
    uint8_t isConnected;
    uint8_t padding[2];        // Alignment
} SlaveInfo_t;

// 마스터 제어 구조체
typedef struct {
    MasterState_t state;
    FDCAN_HandleTypeDef *hfdcan;
    TIM_HandleTypeDef *htim;
    SlaveInfo_t slaves[3];
    uint32_t cycleCount;
    uint8_t responseMask; // [추가] 수신 확인용 비트 마스크
} MasterHandle_t;

// Public API
void optiMasterInit(MasterHandle_t *handle, FDCAN_HandleTypeDef *hfdcan, TIM_HandleTypeDef *htim);
void optiMasterLoop(MasterHandle_t *handle);
void optiMasterRxCallback(MasterHandle_t *handle, uint32_t identifier, uint8_t *data, uint32_t length);

#endif
