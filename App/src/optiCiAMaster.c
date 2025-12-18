#include "optiCiAMaster.h"

#define DEBUG_MODE

#ifdef DEBUG_MODE
#include <stdio.h>
#include <string.h>
#endif

// Internal Wrapper: FDCAN 송신
static HAL_StatusTypeDef sendFdcanFrame(MasterHandle_t *handle, uint32_t id, uint8_t *data, uint32_t len) {
    FDCAN_TxHeaderTypeDef txHeader = {
        .Identifier = id,
        .IdType = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = FDCAN_DLC_BYTES_48, // [수정] 상수 명칭 변경
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_ON,
        .FDFormat = FDCAN_FD_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
        .MessageMarker = 0
    };
    return HAL_FDCAN_AddMessageToTxFifoQ(handle->hfdcan, &txHeader, data);
}

void optiMasterInit(MasterHandle_t *handle, FDCAN_HandleTypeDef *hfdcan, TIM_HandleTypeDef *htim) {
    handle->hfdcan = hfdcan;
    handle->htim = htim;
    handle->state = MASTER_STATE_IDLE;
    handle->cycleCount = 0;
    handle->responseMask = 0; // [추가] 초기화

    // 슬레이브 ID 설정
    handle->slaves[0].slaveId = 0x200;
    handle->slaves[1].slaveId = 0x201;
    handle->slaves[2].slaveId = 0x202;

    HAL_TIM_Base_Start(handle->htim);
}

void optiMasterLoop(MasterHandle_t *handle) {
    //static uint32_t lastTick = 0; // [수정] lastTick을 static에서 외부 변수로 변경

    switch (handle->state) {
        case MASTER_STATE_IDLE:
            /*if (HAL_GetTick() - lastTick >= MASTER_CYCLE_MS) {
                handle->state = MASTER_STATE_SEND_SYNC;
            }*/

            // [1] 현재 타이머 값 읽기 (변수 선언 위치)
            // SEND_SYNC에서 0으로 초기화했으므로, 이 값이 곧 경과 시간(us)입니다.
            uint32_t currentUs = __HAL_TIM_GET_COUNTER(handle->htim);

            // [2] 설정된 주기(us)가 지났는지 정밀 체크
            // 예: 10ms 설정 시 -> 10000us가 되면 조건 만족
            if (currentUs >= MASTER_CYCLE_US) {
                handle->state = MASTER_STATE_SEND_SYNC;
            }

            break;

        case MASTER_STATE_SEND_SYNC:
            {
                uint8_t txBuffer[48] = {0,};

                // [중요] 여기서 0으로 리셋하기 때문에 IDLE에서 비교가 가능함
                __HAL_TIM_SET_COUNTER(handle->htim, 0); // 타이머 리셋

                /* Payload 내용 */
                // [핵심] 버퍼를 구조체 포인터로 연결 (Overlay)
                MasterFrame_t *pFrame = (MasterFrame_t *)txBuffer;

                // 구조체 멤버로 편하게 접근하여 값 대입
                pFrame->aliveCounter = handle->cycleCount; // 예: 사이클 카운터 사용
                pFrame->systemMode = 1; // Run Mode

                // Slave 1 지령 입력
                pFrame->slave[0].controlWord = 0x000F; // Enable
                pFrame->slave[0].targetPos = 10000;    // 위치 지령

                // [추가] 송신 전 응답 마스크 초기화
                handle->responseMask = 0;

                if (sendFdcanFrame(handle, 0x100, txBuffer, 48) == HAL_OK) {
                    handle->state = MASTER_STATE_WAIT_RESPONSE;
                    // lastTick = HAL_GetTick(); // <-- [삭제] 필요 없음
                }
            }
            break;

        case MASTER_STATE_WAIT_RESPONSE:
            // [수정] 3개 슬레이브(0x201, 0x202, 0x203)가 모두 응답했는지 비트마스크로 확인 (Bit 0,1,2 = 0x07)
            if (handle->responseMask == 0x07) {
                handle->state = MASTER_STATE_PROCESS_DATA;
            }
            /*// 타임아웃 체크 (5ms)
            else if (HAL_GetTick() - lastTick > RESPONSE_TIMEOUT_MS) {
                handle->state = MASTER_STATE_ERROR;
            }*/
            else if (__HAL_TIM_GET_COUNTER(handle->htim) > RESPONSE_TIMEOUT_US) {
                // (옵션) 타임아웃 발생 시 어떤 슬레이브가 안 왔는지 로그 찍기
                // printf("Timeout! Mask: 0x%02X\r\n", handle->responseMask);
                handle->state = MASTER_STATE_ERROR;
            }
            break;

        case MASTER_STATE_PROCESS_DATA:
            // 데이터 처리 로직 수행
            // ...

            // 1. 연산 시작 시간 측정
            uint32_t calcStart = __HAL_TIM_GET_COUNTER(handle->htim);

            // 2. 모션 프로파일 생성 (Sine Wave)
            // 10ms 주기(0.01s) 가정, 2초 주기(0.5Hz)로 왕복하는 모션
            static float timeSeconds = 0.0f;
            timeSeconds += 0.01f; // 10ms 증가

            // Amplitude: 10000 pulse, Offset: 0
            int32_t nextPos = (int32_t)(10000.0f * sinf(2.0f * 3.14159f * 0.5f * timeSeconds));

            // 3. 다음 주기 전송을 위한 데이터 준비 (미리 버퍼에 채워두기)
            // (주의: 실제 전송은 다음 루프의 SEND_SYNC에서 수행되지만, 데이터는 여기서 계산)
            // 이를 위해 MasterHandle_t에 'nextFrame' 같은 버퍼 멤버를 두거나 전역 버퍼 사용
            // 여기서는 개념적으로 '계산 부하'에 집중합니다.

            // 단순 연산 부하 시뮬레이션을 위해 반복문 추가 (일부러 500번 반복)
            volatile float dummy = 0;
            for(int i=0; i<500; i++) {
                dummy += sinf(i * 0.01f);
            }

            // 4. 연산 종료 시간 측정
            uint32_t calcEnd = __HAL_TIM_GET_COUNTER(handle->htim);
            uint32_t calcTime = calcEnd - calcStart;

            handle->cycleCount++;

            // 5. 로그 출력 (부하 시간 포함)
            if ((handle->cycleCount % 100) == 0) { // 10ms 주기일 때 약 1초마다 출력
                printf("[Cycle %lu] CalcTime: %lu us | TargetPos: %ld\r\n",
                       handle->cycleCount, calcTime, nextPos);
            }

            /*// 측정된 주기 출력 (디버그용)
            // handle->cycleCount++;
#ifdef DEBUG_MODE
            // 100 사이클(약 1초)마다 한 번만 출력하도록 제한
            if ((handle->cycleCount % LOG_CYCLE_THRESHOLD) == 0) {
                uint32_t currentTick = __HAL_TIM_GET_COUNTER(handle->htim);

                // \r\n을 사용하여 터미널 줄바꿈 호환성 확보
                printf("[Cycle %lu] Time: %lu us | Alive: S1(%d) S2(%d) S3(%d)\r\n",
                       handle->cycleCount,
                       currentTick,
                       handle->slaves[0].aliveCounter,
                       handle->slaves[1].aliveCounter,
                       handle->slaves[2].aliveCounter);
            }
#endif
*/
            handle->state = MASTER_STATE_IDLE; // 다음 주기를 위해 IDLE로 복귀
            break;

        case MASTER_STATE_ERROR:
            // 에러 처리
            handle->state = MASTER_STATE_IDLE;
            break;
    }
}

void optiMasterRxCallback(MasterHandle_t *handle, uint32_t identifier, uint8_t *data, uint32_t length) {
    uint32_t rxTime = __HAL_TIM_GET_COUNTER(handle->htim);

    for (int i = 0; i < 3; i++) {
        if (identifier == handle->slaves[i].slaveId) {
            handle->slaves[i].lastResponseTime = rxTime;
            handle->slaves[i].aliveCounter = data[0]; // 데이터 위치는 실제 프로토콜에 맞게 수정

            // [추가] 응답한 슬레이브 인덱스(i)에 해당하는 비트를 마킹
            handle->responseMask |= (1 << i);
            break;
        }
    }
}
