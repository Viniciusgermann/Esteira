// Esteira Industrial (ESP32 + FreeRTOS) — Sistema Completo com Instrumentação
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/touch_pad.h"
#include "soc/rtc.h"

#define TAG "SISTEMA"

// ====== Mapeamento dos touch pads ======
#define TP_OBJ   TOUCH_PAD_NUM5   // Touch B -> detecção de objeto (desvio) - GPIO 12
#define TP_HMI   TOUCH_PAD_NUM6   // Touch C -> HMI/telemetria - GPIO 14
#define TP_ESTOP TOUCH_PAD_NUM7   // Touch D -> E-stop - GPIO 27

// ====== Configurações de tempo ======
#define ENC_T_MS        5
#define ENC_DEADLINE_MS 5
#define SORT_DEADLINE_MS 10
#define ESTOP_DEADLINE_MS 5
#define CTRL_DEADLINE_MS 5
#define TEST_DURATION_MS 60000    // 60 segundos de teste

// ====== Prioridades ======
#define PRIO_ESTOP      3
#define PRIO_ENC        5
#define PRIO_CTRL       4
#define PRIO_SORT       2
#define PRIO_MONITOR    1

// ====== Tamanho de stack ======   
#define STK             3072

// ====== Configuração do LED ======
#define LED_GPIO        GPIO_NUM_2  // LED interno da ESP32

// ====== Handles/IPC ======
static TaskHandle_t hENC = NULL, hCTRL = NULL, hSORT = NULL, hSAFE = NULL;
static TaskHandle_t hCtrlNotify = NULL;

// Fila de eventos para o SORT_ACT
typedef struct {
    int64_t t_evt_us;   // timestamp do toque (para logging/latência)
    int64_t t_isr_us;   // timestamp da ISR
} sort_evt_t;
static QueueHandle_t qSort = NULL;

// Semáforos para E-stop e HMI
static SemaphoreHandle_t semEStop = NULL;
static SemaphoreHandle_t semHMI   = NULL;

// Variáveis de desempenho
static uint32_t enc_misses = 0;
static uint32_t ctrl_misses = 0;
static uint32_t sort_misses = 0;
static uint32_t estop_misses = 0;
static uint32_t total_enc_cycles = 0;
static uint32_t part_count = 0;

// Variáveis para WCET (Worst-Case Execution Time)
static int64_t wcet_enc = 0;     // WCET da ENC_SENSE
static int64_t wcet_ctrl = 0;    // WCET da SPD_CTRL
static int64_t wcet_sort = 0;    // WCET da SORT_ACT
static int64_t wcet_safety = 0;  // WCET da SAFETY

static float g_normal_setpoint = 120.0f;
static volatile bool g_estop_engaged = false;

// Estado "simulado" da esteira
typedef struct {
    float rpm;
    float pos_mm;
    float set_rpm;
} belt_state_t;

static belt_state_t g_belt = { 
    .rpm = 0.f, 
    .pos_mm = 0.f, 
    .set_rpm = 120.0f
};

// ====== Util: busy loop previsível (~WCET) ======
static inline void cpu_tight_loop_us(uint32_t us)
{
    int64_t start = esp_timer_get_time();
    while ((esp_timer_get_time() - start) < us) {
        asm volatile ("nop");
    }
}

// ====== Controle do LED ======
static void led_blink(int times, int delay_ms)
{
    for (int i = 0; i < times; i++) {
        gpio_set_level(LED_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
        gpio_set_level(LED_GPIO, 0);
        if (i < times - 1) vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }
}

// ====== ISR touch pad ======
static void IRAM_ATTR touch_isr_handler(void* arg)
{
    uint32_t pad_intr = touch_pad_get_status();
    touch_pad_clear_status();
    int64_t now = esp_timer_get_time();

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (pad_intr & (1 << TP_OBJ)) {
        sort_evt_t ev = { .t_evt_us = now, .t_isr_us = now };
        xQueueSendFromISR(qSort, &ev, &xHigherPriorityTaskWoken);
    }
    if (pad_intr & (1 << TP_HMI)) {
        xSemaphoreGiveFromISR(semHMI, &xHigherPriorityTaskWoken);
    }
    if (pad_intr & (1 << TP_ESTOP)) {
        xSemaphoreGiveFromISR(semEStop, &xHigherPriorityTaskWoken);
    }

    if (xHigherPriorityTaskWoken) portYIELD_FROM_ISR();
}

// ====== Configuração touch pad ======
static void touch_pad_init_config(void)
{
    touch_pad_init();
    touch_pad_set_fsm_mode(TOUCH_FSM_MODE_TIMER);
    touch_pad_set_voltage(TOUCH_HVOLT_2V7, TOUCH_LVOLT_0V5, TOUCH_HVOLT_ATTEN_1V);
    touch_pad_config(TP_OBJ, 0);
    touch_pad_config(TP_HMI, 0);
    touch_pad_config(TP_ESTOP, 0);

    // Calibração automática
    uint16_t val;
    touch_pad_read(TP_OBJ, &val); touch_pad_set_thresh(TP_OBJ, val * 2 / 3);
    touch_pad_read(TP_HMI, &val); touch_pad_set_thresh(TP_HMI, val * 2 / 3);
    touch_pad_read(TP_ESTOP, &val); touch_pad_set_thresh(TP_ESTOP, val * 2 / 3);

    touch_pad_isr_register(touch_isr_handler, NULL);
    touch_pad_intr_enable();
    touch_pad_sw_start();
}

// ====== Configuração do LED ======
static void led_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(LED_GPIO, 0);
}

// ====== ENC_SENSE (5 ms) ======
static void task_enc_sense(void *arg)
{
    TickType_t next = xTaskGetTickCount();
    TickType_t T = pdMS_TO_TICKS(ENC_T_MS);
    if (T == 0) T = 1;

    for (;;) {
        int64_t t_start = esp_timer_get_time();

        // Atualiza sempre (mesmo com E-stop, mantém a posição)
        float err = g_belt.set_rpm - g_belt.rpm;
        g_belt.rpm += 0.05f * err;
        g_belt.pos_mm += (g_belt.rpm / 60.0f) * (ENC_T_MS / 1000.0f) * 1000.0f;

        cpu_tight_loop_us(800); // 0.8ms (dentro da especificação)

        if (hCtrlNotify) xTaskNotifyGive(hCtrlNotify);
        total_enc_cycles++;

        int64_t t_end = esp_timer_get_time();
        int64_t duration = t_end - t_start;
        
        // Atualiza WCET se necessário
        if (duration > wcet_enc) {
            wcet_enc = duration;
        }
        
        if (duration > (ENC_DEADLINE_MS * 1000)) {
            enc_misses++;
            ESP_LOGW(TAG, "ENC miss: dur=%lld us (dl=%d) total=%u",
                     duration, ENC_DEADLINE_MS*1000, enc_misses);
        }

        vTaskDelayUntil(&next, T);
    }
}

// ====== SPD_CTRL ======
static void task_spd_ctrl(void *arg)
{
    float kp = 0.4f, ki = 0.1f, integ = 0.f;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        int64_t t0 = esp_timer_get_time();

        // Se E-stop foi acionado, zera o integrador
        if (g_estop_engaged) {
            integ = 0.f;  // ← ZERA O INTEGRADOR
            g_estop_engaged = false;  // Reseta a flag
        }

        // Controle sempre ativo
        float err = g_belt.set_rpm - g_belt.rpm;
        integ += err * ((float)ENC_T_MS / 1000.0f);
        float u = kp * err + ki * integ;
        g_belt.rpm += 0.05f * u;

        cpu_tight_loop_us(1200); // 1.2ms (dentro da especificação)

        if (xSemaphoreTake(semHMI, 0) == pdTRUE) {
            ESP_LOGI(TAG, "[TOUCH C] Telemetria | Vel: %.1f RPM | Peças: %u",
                     g_belt.rpm, part_count);
            cpu_tight_loop_us(400);
        }

        int64_t t_end = esp_timer_get_time();
        int64_t duration = t_end - t0;
        
        // Atualiza WCET se necessário
        if (duration > wcet_ctrl) {
            wcet_ctrl = duration;
        }
        
        if (duration > (CTRL_DEADLINE_MS * 1000)) {
            ctrl_misses++;
            ESP_LOGW(TAG, "CTRL miss: dur=%lld us (dl=%d) total=%u",
                     duration, CTRL_DEADLINE_MS*1000, ctrl_misses);
        }
    }
}

// ====== SORT_ACT ======
static void task_sort_act(void *arg)
{
    sort_evt_t ev;
    for (;;) {
        if (xQueueReceive(qSort, &ev, portMAX_DELAY) == pdTRUE) {
            int64_t t_start = esp_timer_get_time();

            // Conta peças normalmente (mesmo com E-stop)
            part_count++;

            int64_t latency = t_start - ev.t_isr_us;
            cpu_tight_loop_us(900); // 0.9ms (dentro da especificação)
            
            int64_t t_end = esp_timer_get_time();
            int64_t duration = t_end - t_start;
            
            // Atualiza WCET se necessário
            if (duration > wcet_sort) {
                wcet_sort = duration;
            }
            
            if (duration > (SORT_DEADLINE_MS * 1000)) {
                sort_misses++;
                ESP_LOGW(TAG, "SORT miss: dur=%lld us (dl=%d) total=%u",
                         duration, SORT_DEADLINE_MS*1000, sort_misses);
            }

            ESP_LOGI(TAG, "[TOUCH B] Objeto detectado | Lat ISR→Task=%.2f ms | Total peças=%u",
                     latency / 1000.0, part_count);
        }
    }
}

// ====== SAFETY_TASK ======
static void task_safety(void *arg)
{
    for (;;) {
        if (xSemaphoreTake(semEStop, portMAX_DELAY) == pdTRUE) {
            int64_t t_start = esp_timer_get_time();

            // Zera TUDO: RPM, setpoint E ativa flag para zerar integrador
            g_belt.rpm = 0.f;
            g_belt.set_rpm = 0.f;
            g_estop_engaged = true;  // ← FLAG PARA ZERAR INTEGRADOR
            ESP_LOGI(TAG, "[TOUCH D] E-stop acionado | Sistema totalmente zerado");

            cpu_tight_loop_us(900); // 0.9ms (dentro da especificação)
            
            int64_t t_end = esp_timer_get_time();
            int64_t duration = t_end - t_start;
            
            // Atualiza WCET se necessário
            if (duration > wcet_safety) {
                wcet_safety = duration;
            }
            
            if (duration > ESTOP_DEADLINE_MS * 1000) {
                estop_misses++;
                ESP_LOGW(TAG, "SAFETY miss: dur=%lld us (dl=%d) total=%u",
                         duration, ESTOP_DEADLINE_MS*1000, estop_misses);
            }
        }
    }
}

// ====== MONITOR_TASK - Task para análise periódica ======
static void task_monitor(void *arg)
{
    const uint32_t report_interval_sec = 60;  // Configuração: relatório a cada 10 segundos
    const uint32_t report_interval_ms = report_interval_sec * 1000;
    uint32_t report_count = 0;
    
    ESP_LOGI(TAG, "Monitor iniciado - Relatórios a cada %d segundos", report_interval_sec);
    
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(report_interval_ms));
        report_count++;
        
        // Relatório periódico de misses
        ESP_LOGI(TAG, "=== RELATÓRIO PERIÓDICO #%d (%d segundos) ===", 
                report_count, report_interval_sec * report_count);
        ESP_LOGI(TAG, "Misses ENC_SENSE: %u (%.1f%%)", 
                enc_misses, (total_enc_cycles > 0) ? (enc_misses * 100.0) / total_enc_cycles : 0);
        ESP_LOGI(TAG, "Misses SPD_CTRL: %u", ctrl_misses);
        ESP_LOGI(TAG, "Misses SORT_ACT: %u (%.1f%%)", 
                sort_misses, (part_count > 0) ? (sort_misses * 100.0) / part_count : 0);
        ESP_LOGI(TAG, "Misses SAFETY: %u", estop_misses);
        ESP_LOGI(TAG, "Peças processadas: %u", part_count);
        ESP_LOGI(TAG, "Ciclos ENC_SENSE: %u", total_enc_cycles);
        
        // Verifica se chegou ao tempo total de teste
        if ((report_count * report_interval_sec * 1000) >= TEST_DURATION_MS) {
            // Relatório final de desempenho
            ESP_LOGI(TAG, "=== RELATÓRIO FINAL DE DESEMPENHO ===");
            ESP_LOGI(TAG, "Tempo total de teste: %d ms", TEST_DURATION_MS);
            ESP_LOGI(TAG, "Ciclos ENC_SENSE: %u", total_enc_cycles);
            ESP_LOGI(TAG, "Misses ENC_SENSE: %u (%.1f%%)", 
                    enc_misses, (total_enc_cycles > 0) ? (enc_misses * 100.0) / total_enc_cycles : 0);
            ESP_LOGI(TAG, "Misses SPD_CTRL: %u", ctrl_misses);
            ESP_LOGI(TAG, "Misses SORT_ACT: %u (%.1f%%)", 
                    sort_misses, (part_count > 0) ? (sort_misses * 100.0) / part_count : 0);
            ESP_LOGI(TAG, "Misses SAFETY: %u", estop_misses);
            ESP_LOGI(TAG, "Peças processadas: %u", part_count);
            
            // WCET FINAL
            ESP_LOGI(TAG, "=== WCET (WORST-CASE EXECUTION TIME) ===");
            ESP_LOGI(TAG, "ENC_SENSE: %.2f ms", wcet_enc / 1000.0);
            ESP_LOGI(TAG, "SPD_CTRL: %.2f ms", wcet_ctrl / 1000.0);
            ESP_LOGI(TAG, "SORT_ACT: %.2f ms", wcet_sort / 1000.0);
            ESP_LOGI(TAG, "SAFETY: %.2f ms", wcet_safety / 1000.0);
            
            ESP_LOGI(TAG, "=== FIM DO TESTE ===");
            
            vTaskDelete(NULL); // Auto-deleta após relatório final
        }
    }
}


void print_cpu_freq(void) {
    rtc_cpu_freq_config_t cpu_config;
    rtc_clk_cpu_freq_get_config(&cpu_config);
    ESP_LOGI("CPU", "Frequência atual da CPU: %d MHz", cpu_config.freq_mhz);
}

// ====== app_main ======
void app_main(void)
{
   

print_cpu_freq();

    led_init();
    led_blink(5, 100);

    ESP_LOGI(TAG, "Esteira industrial inicializada.");
    ESP_LOGI(TAG, "Teste de %d segundos iniciado", TEST_DURATION_MS / 1000);

    touch_pad_init_config();
print_cpu_freq();
    qSort = xQueueCreate(10, sizeof(sort_evt_t));
    semEStop = xSemaphoreCreateBinary();
    semHMI = xSemaphoreCreateBinary();

    xTaskCreatePinnedToCore(task_safety,   "SAFETY",   STK, NULL, PRIO_ESTOP, &hSAFE, 0);
    xTaskCreatePinnedToCore(task_enc_sense,"ENC_SENSE",STK, NULL, PRIO_ENC,   &hENC,  0);
    xTaskCreatePinnedToCore(task_spd_ctrl, "SPD_CTRL", STK, NULL, PRIO_CTRL,  &hCTRL, 0);
    hCtrlNotify = hCTRL;
    xTaskCreatePinnedToCore(task_sort_act, "SORT_ACT", STK, NULL, PRIO_SORT,  &hSORT, 0);
    xTaskCreate(task_monitor, "MONITOR", STK, NULL, PRIO_MONITOR, NULL);

    ESP_LOGI(TAG, "Sistema iniciado. Use touch pads:");
    ESP_LOGI(TAG, "- Touch B (GPIO 12): Detecção objeto");
    ESP_LOGI(TAG, "- Touch C (GPIO 14): HMI/Telemetria");
    ESP_LOGI(TAG, "- Touch D (GPIO 27): E-stop (zera RPM instantaneamente)");
}