#include "vofa.h"
#include "usart.h"
#include "string.h"
#include "stdint.h" // ??uint8_t?uint32_t??
#include "arm_math.h"

#define SAMPLE_POINTS 32 // ?????????

#define VOFA_USART_HANDLE (&huart4)
float VOFA_Buffer[32];
float currentValue;

static float sineWaveBuffer[SAMPLE_POINTS];
static uint32_t phase = 0;

HAL_StatusTypeDef VOFA_Upload_JustFloat(float *ArrayUpload, uint8_t ArrayLength)
{
    if (ArrayLength > 32)
    {
        return HAL_ERROR;
    }

    uint32_t JustFloatTail = 0x7F800000;
    memcpy(VOFA_Buffer, ArrayUpload, sizeof(float) * ArrayLength);

    HAL_UART_Transmit(VOFA_USART_HANDLE, (uint8_t *)VOFA_Buffer, sizeof(float) * ArrayLength, 1);
    HAL_UART_Transmit(VOFA_USART_HANDLE, (uint8_t *)&JustFloatTail, sizeof(uint32_t), 1);

    return HAL_OK;
}

// test
/**
 * @brief  ?????????
 * @param  amplitude: ?????
 * @param  offset: ????
 * @retval None
 */
void VOFA_SineWave_Init(float amplitude, float offset)
{
    for (int i = 0; i < SAMPLE_POINTS; i++)
    {
        float angle = 2 * PI * i / SAMPLE_POINTS;
        sineWaveBuffer[i] = amplitude * sinf(angle) + offset;
    }
}

/**
 * @brief  ???????????VOFA+
 * @param  frequency: ?????(Hz)
 * @param  amplitude: ?????
 * @param  offset: ????
 * @retval HAL status
 */
HAL_StatusTypeDef VOFA_Send_SineWave(float frequency, float amplitude, float offset)
{
    // ????
    phase = (phase + 1) % SAMPLE_POINTS;

    // ????????????
    currentValue = amplitude * sinf(2 * PI * phase / SAMPLE_POINTS) + offset;

    // ?????VOFA????????
    return VOFA_Upload_JustFloat(&currentValue, 1);
}
