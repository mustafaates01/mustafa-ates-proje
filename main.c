#include "stm32c0xx_hal.h"
#include <stdio.h>
#include <string.h>

ADC_HandleTypeDef hadc1;

#define ADC_MAX_VALUE       4095.0f
#define ADC_BUFFER_SIZE     32

#define VOLTAGE_MIN         120.0f
#define VOLTAGE_MAX         250.0f

#define CURRENT_MIN         2.0f
#define CURRENT_MAX         20.0f

#define FREQUENCY_MIN       47.0f
#define FREQUENCY_MAX       53.0f

#define LOW_VOLTAGE_LIMIT   180.0f
#define OVER_VOLTAGE_LIMIT  240.0f
#define OVER_CURRENT_LIMIT  12.0f
#define FREQ_LOW_LIMIT      49.0f
#define FREQ_HIGH_LIMIT     51.5f

#define SENSOR_TASK_PERIOD_MS       200U
#define PROCESS_TASK_PERIOD_MS      500U
#define FAULT_TASK_PERIOD_MS        500U
#define ALARM_TASK_PERIOD_MS        200U
#define COMM_TASK_PERIOD_MS         1000U
#define DISPLAY_TASK_PERIOD_MS      1000U

#define FAULT_LED_PIN       GPIO_PIN_5
#define BUZZER_PIN          GPIO_PIN_6

#define LCD_RS_PIN          GPIO_PIN_7
#define LCD_E_PIN           GPIO_PIN_8
#define LCD_D4_PIN          GPIO_PIN_9
#define LCD_D5_PIN          GPIO_PIN_10
#define LCD_D6_PIN          GPIO_PIN_11
#define LCD_D7_PIN          GPIO_PIN_12

typedef struct
{
    uint16_t rawAdc;
    float adcRatio;
    float voltage;
    float current;
    float frequency;
} SensorData;

typedef struct
{
    float power;
    float energyWh;
} PowerData;

typedef struct
{
    uint8_t lowVoltage;
    uint8_t overVoltage;
    uint8_t overCurrent;
    uint8_t frequencyFault;
    uint8_t hasFault;
    char status[128];
} FaultData;

typedef struct
{
    uint32_t lastSensorTask;
    uint32_t lastProcessingTask;
    uint32_t lastFaultTask;
    uint32_t lastAlarmTask;
    uint32_t lastCommunicationTask;
    uint32_t lastDisplayTask;
    uint32_t lastEnergyTick;
} SchedulerData;

SensorData g_sensor;
PowerData g_power;
FaultData g_fault;
SchedulerData g_scheduler;

uint16_t g_adcBuffer[ADC_BUFFER_SIZE];
uint8_t g_adcBufferIndex = 0;
uint8_t g_adcBufferFilled = 0;

void SystemClock_Config(void);
void GPIO_Init(void);
void ADC1_Init(void);

uint16_t ReadADC(uint32_t channel);
uint16_t ReadADCBuffered(void);

void RunScheduler(void);

void SensorTask(void);
void ProcessingTask(void);
void FaultDetectionTask(void);
void AlarmTask(void);
void CommunicationTask(void);
void DisplayTask(void);

SensorData ReadSensorData(void);
PowerData CalculatePower(SensorData sensor, PowerData previousPower, uint32_t *lastTick);
FaultData DetectFaults(SensorData sensor);
void ControlAlarm(FaultData fault);
void SendTelemetry(SensorData sensor, PowerData power, FaultData fault);

void LCD_Init(void);
void LCD_Clear(void);
void LCD_SetCursor(uint8_t row, uint8_t col);
void LCD_Print(char *text);
void LCD_SendCommand(uint8_t cmd);
void LCD_SendData(uint8_t data);
void LCD_Send4Bits(uint8_t data);
void LCD_EnablePulse(void);
void LCD_ShowData(SensorData sensor, PowerData power, FaultData fault);

uint16_t ReadADC(uint32_t channel)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    sConfig.Channel = channel;
    sConfig.Rank = ADC_RANK_CHANNEL_NUMBER;

    HAL_ADC_ConfigChannel(&hadc1, &sConfig);

    HAL_ADC_Start(&hadc1);

    if (HAL_ADC_PollForConversion(&hadc1, 100) != HAL_OK)
    {
        HAL_ADC_Stop(&hadc1);
        return 0;
    }

    uint16_t value = HAL_ADC_GetValue(&hadc1);

    HAL_ADC_Stop(&hadc1);

    return value;
}

uint16_t ReadADCBuffered(void)
{
    uint16_t raw = ReadADC(ADC_CHANNEL_0);

    g_adcBuffer[g_adcBufferIndex] = raw;
    g_adcBufferIndex++;

    if (g_adcBufferIndex >= ADC_BUFFER_SIZE)
    {
        g_adcBufferIndex = 0;
        g_adcBufferFilled = 1;
    }

    uint32_t sum = 0;
    uint8_t count;

    if (g_adcBufferFilled)
    {
        count = ADC_BUFFER_SIZE;
    }
    else
    {
        count = g_adcBufferIndex;
    }

    if (count == 0)
    {
        return raw;
    }

    for (uint8_t i = 0; i < count; i++)
    {
        sum += g_adcBuffer[i];
    }

    return sum / count;
}

SensorData ReadSensorData(void)
{
    SensorData sensor;

    /*
     * ADC örnekleri yazılımsal circular buffer üzerinden ortalanır.
     * Bu yapı, gerçek sistemdeki ADC-DMA circular buffer mantığını temsil eder.
     */
    sensor.rawAdc = ReadADCBuffered();
    sensor.adcRatio = (float)sensor.rawAdc / ADC_MAX_VALUE;

    /*
     * Simülasyon modeli:
     * PA0 pinine bağlı potansiyometre şebeke çalışma seviyesini temsil eder.
     * ADC değeri gerilim, akım ve frekans parametrelerine dönüştürülür.
     */
    sensor.voltage =
        VOLTAGE_MIN + (sensor.adcRatio * (VOLTAGE_MAX - VOLTAGE_MIN));

    sensor.current =
        CURRENT_MIN + (sensor.adcRatio * (CURRENT_MAX - CURRENT_MIN));

    sensor.frequency =
        FREQUENCY_MIN + (sensor.adcRatio * (FREQUENCY_MAX - FREQUENCY_MIN));

    return sensor;
}

PowerData CalculatePower(SensorData sensor, PowerData previousPower, uint32_t *lastTick)
{
    PowerData power;

    power.power = sensor.voltage * sensor.current;
    power.energyWh = previousPower.energyWh;

    uint32_t now = HAL_GetTick();
    float elapsedHours = (now - *lastTick) / 3600000.0f;

    *lastTick = now;

    power.energyWh += power.power * elapsedHours;

    return power;
}

FaultData DetectFaults(SensorData sensor)
{
    FaultData fault;

    fault.lowVoltage = sensor.voltage < LOW_VOLTAGE_LIMIT;
    fault.overVoltage = sensor.voltage > OVER_VOLTAGE_LIMIT;
    fault.overCurrent = sensor.current > OVER_CURRENT_LIMIT;

    fault.frequencyFault =
        sensor.frequency < FREQ_LOW_LIMIT ||
        sensor.frequency > FREQ_HIGH_LIMIT;

    fault.hasFault =
        fault.lowVoltage ||
        fault.overVoltage ||
        fault.overCurrent ||
        fault.frequencyFault;

    strcpy(fault.status, "");

    if (fault.lowVoltage)
    {
        strcat(fault.status, "LOW_VOLT ");
    }

    if (fault.overVoltage)
    {
        strcat(fault.status, "OVER_VOLT ");
    }

    if (fault.overCurrent)
    {
        strcat(fault.status, "OVER_CURR ");
    }

    if (fault.frequencyFault)
    {
        strcat(fault.status, "FREQ_ERR ");
    }

    if (!fault.hasFault)
    {
        strcpy(fault.status, "NORMAL");
    }

    return fault;
}

void ControlAlarm(FaultData fault)
{
    if (fault.hasFault)
    {
        HAL_GPIO_WritePin(GPIOA, FAULT_LED_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, BUZZER_PIN, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(GPIOA, FAULT_LED_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, BUZZER_PIN, GPIO_PIN_RESET);
    }
}

void SendTelemetry(SensorData sensor, PowerData power, FaultData fault)
{
    int adcPercent = (int)(sensor.adcRatio * 100.0f);
    int voltage = (int)sensor.voltage;
    int current = (int)(sensor.current * 100.0f);
    int activePower = (int)power.power;
    int energy = (int)(power.energyWh * 1000.0f);
    int frequency = (int)(sensor.frequency * 100.0f);

    printf("\n");
    printf("========================================\n");
    printf(" STM32 SMART GRID MONITOR\n");
    printf("========================================\n");
    printf(" ADC Raw Value     : %u\n", sensor.rawAdc);
    printf(" ADC Percentage    : %d %%\n", adcPercent);
    printf("----------------------------------------\n");
    printf(" Voltage           : %d V\n", voltage);
    printf(" Current           : %d.%02d A\n", current / 100, current % 100);
    printf(" Power             : %d W\n", activePower);
    printf(" Energy            : %d mWh\n", energy);
    printf(" Frequency         : %d.%02d Hz\n", frequency / 100, frequency % 100);
    printf(" Status            : %s\n", fault.status);
    printf("========================================\n");
}

/*
 * SensorTask:
 * ADC üzerinden analog veri toplama görevini temsil eder.
 */
void SensorTask(void)
{
    g_sensor = ReadSensorData();
}

/*
 * ProcessingTask:
 * Güç ve enerji hesaplama görevini temsil eder.
 */
void ProcessingTask(void)
{
    g_power = CalculatePower(g_sensor, g_power, &g_scheduler.lastEnergyTick);
}

/*
 * FaultDetectionTask:
 * Güç sistemi arızalarını tespit eder.
 */
void FaultDetectionTask(void)
{
    g_fault = DetectFaults(g_sensor);
}

/*
 * AlarmTask:
 * Yerel LED ve buzzer alarm çıkışlarını kontrol eder.
 */
void AlarmTask(void)
{
    ControlAlarm(g_fault);
}

/*
 * CommunicationTask:
 * UART/Serial Monitor üzerinden izleme verisi gönderir.
 */
void CommunicationTask(void)
{
    SendTelemetry(g_sensor, g_power, g_fault);
}

/*
 * DisplayTask:
 * LCD ekran üzerinden yerel izleme bilgisini gösterir.
 */
void DisplayTask(void)
{
    LCD_ShowData(g_sensor, g_power, g_fault);
}

void RunScheduler(void)
{
    uint32_t now = HAL_GetTick();

    /*
     * FreeRTOS görev mimarisine benzer yazılımsal zamanlayıcı.
     * Her görev kendi periyodunda çalıştırılır.
     */

    if ((now - g_scheduler.lastSensorTask) >= SENSOR_TASK_PERIOD_MS)
    {
        g_scheduler.lastSensorTask = now;
        SensorTask();
    }

    if ((now - g_scheduler.lastProcessingTask) >= PROCESS_TASK_PERIOD_MS)
    {
        g_scheduler.lastProcessingTask = now;
        ProcessingTask();
    }

    if ((now - g_scheduler.lastFaultTask) >= FAULT_TASK_PERIOD_MS)
    {
        g_scheduler.lastFaultTask = now;
        FaultDetectionTask();
    }

    if ((now - g_scheduler.lastAlarmTask) >= ALARM_TASK_PERIOD_MS)
    {
        g_scheduler.lastAlarmTask = now;
        AlarmTask();
    }

    if ((now - g_scheduler.lastCommunicationTask) >= COMM_TASK_PERIOD_MS)
    {
        g_scheduler.lastCommunicationTask = now;
        CommunicationTask();
    }

    if ((now - g_scheduler.lastDisplayTask) >= DISPLAY_TASK_PERIOD_MS)
    {
        g_scheduler.lastDisplayTask = now;
        DisplayTask();
    }
}

void LCD_EnablePulse(void)
{
    HAL_GPIO_WritePin(GPIOA, LCD_E_PIN, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOA, LCD_E_PIN, GPIO_PIN_RESET);
    HAL_Delay(1);
}

void LCD_Send4Bits(uint8_t data)
{
    HAL_GPIO_WritePin(GPIOA, LCD_D4_PIN, (data & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, LCD_D5_PIN, (data & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, LCD_D6_PIN, (data & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, LCD_D7_PIN, (data & 0x08) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    LCD_EnablePulse();
}

void LCD_SendCommand(uint8_t cmd)
{
    HAL_GPIO_WritePin(GPIOA, LCD_RS_PIN, GPIO_PIN_RESET);

    LCD_Send4Bits(cmd >> 4);
    LCD_Send4Bits(cmd & 0x0F);

    HAL_Delay(2);
}

void LCD_SendData(uint8_t data)
{
    HAL_GPIO_WritePin(GPIOA, LCD_RS_PIN, GPIO_PIN_SET);

    LCD_Send4Bits(data >> 4);
    LCD_Send4Bits(data & 0x0F);

    HAL_Delay(1);
}

void LCD_Init(void)
{
    HAL_Delay(50);

    HAL_GPIO_WritePin(GPIOA, LCD_RS_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, LCD_E_PIN, GPIO_PIN_RESET);

    LCD_Send4Bits(0x03);
    HAL_Delay(5);

    LCD_Send4Bits(0x03);
    HAL_Delay(5);

    LCD_Send4Bits(0x03);
    HAL_Delay(5);

    LCD_Send4Bits(0x02);
    HAL_Delay(5);

    LCD_SendCommand(0x28);
    LCD_SendCommand(0x0C);
    LCD_SendCommand(0x06);
    LCD_Clear();
}

void LCD_Clear(void)
{
    LCD_SendCommand(0x01);
    HAL_Delay(2);
}

void LCD_SetCursor(uint8_t row, uint8_t col)
{
    uint8_t address;

    if (row == 0)
    {
        address = 0x00 + col;
    }
    else
    {
        address = 0x40 + col;
    }

    LCD_SendCommand(0x80 | address);
}

void LCD_Print(char *text)
{
    while (*text)
    {
        LCD_SendData((uint8_t)(*text));
        text++;
    }
}

void LCD_ShowData(SensorData sensor, PowerData power, FaultData fault)
{
    char line1[17];
    char line2[17];

    static uint8_t page = 0;

    LCD_Clear();

    if (page == 0)
    {
        int voltage = (int)sensor.voltage;
        int current = (int)(sensor.current * 10.0f);
        int frequency = (int)(sensor.frequency * 10.0f);

        snprintf(line1, sizeof(line1), "V:%d I:%d.%dA", voltage, current / 10, current % 10);
        snprintf(line2, sizeof(line2), "F:%d.%dHz", frequency / 10, frequency % 10);

        LCD_SetCursor(0, 0);
        LCD_Print(line1);

        LCD_SetCursor(1, 0);
        LCD_Print(line2);
    }
    else
    {
        int activePower = (int)power.power;
        int energy = (int)(power.energyWh * 1000.0f);

        snprintf(line1, sizeof(line1), "P:%dW E:%dm", activePower, energy);

        LCD_SetCursor(0, 0);
        LCD_Print(line1);

        LCD_SetCursor(1, 0);

        if (fault.hasFault)
        {
            LCD_Print("FAULT");
        }
        else
        {
            LCD_Print("NORMAL");
        }
    }

    page = !page;
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    GPIO_Init();
    ADC1_Init();
    LCD_Init();

    for (uint8_t i = 0; i < ADC_BUFFER_SIZE; i++)
    {
        g_adcBuffer[i] = 0;
    }

    g_sensor.rawAdc = 0;
    g_sensor.adcRatio = 0.0f;
    g_sensor.voltage = 0.0f;
    g_sensor.current = 0.0f;
    g_sensor.frequency = 0.0f;

    g_power.power = 0.0f;
    g_power.energyWh = 0.0f;

    g_fault.lowVoltage = 0;
    g_fault.overVoltage = 0;
    g_fault.overCurrent = 0;
    g_fault.frequencyFault = 0;
    g_fault.hasFault = 0;
    strcpy(g_fault.status, "INIT");

    uint32_t now = HAL_GetTick();

    g_scheduler.lastSensorTask = now;
    g_scheduler.lastProcessingTask = now;
    g_scheduler.lastFaultTask = now;
    g_scheduler.lastAlarmTask = now;
    g_scheduler.lastCommunicationTask = now;
    g_scheduler.lastDisplayTask = now;
    g_scheduler.lastEnergyTick = now;

    while (1)
    {
        RunScheduler();
    }
}

void GPIO_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};

    /*
     * PA0 = ADC analog giriş
     */
    gpio.Pin = GPIO_PIN_0;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);

    /*
     * PA5 = Arıza LED'i
     * PA6 = Buzzer
     * PA7-PA12 = LCD1602 paralel veri/komut pinleri
     */
    gpio.Pin =
        FAULT_LED_PIN |
        BUZZER_PIN |
        LCD_RS_PIN |
        LCD_E_PIN |
        LCD_D4_PIN |
        LCD_D5_PIN |
        LCD_D6_PIN |
        LCD_D7_PIN;

    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOA, &gpio);
}

void ADC1_Init(void)
{
    __HAL_RCC_ADC_CLK_ENABLE();

    hadc1.Instance = ADC1;

    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;

    HAL_ADC_Init(&hadc1);
}

void SystemClock_Config(void)
{
}