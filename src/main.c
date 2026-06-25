/**
 * main.c — Wii Controller via DSU Server (ESP-IDF v5.x / IDF 6.x)
 *
 * ═══════════════════════════════════════════════════════════════════════
 * O QUE MUDOU EM RELAÇÃO À VERSÃO ANTERIOR (BLE HID + air mouse)
 * ═══════════════════════════════════════════════════════════════════════
 *
 * Toda a pilha BLE HID foi removida. O Dolphin não consome motion data
 * de IMU através de gamepad HID genérico — ele tem um cliente nativo do
 * protocolo DSU (também chamado "cemuhook"), que recebe aceleração em g's
 * e giroscópio em °/s via UDP, já no formato que o "Emulated Wiimote"
 * espera para simular o Wii Remote real.
 *
 * Isso elimina TODA a classe de problemas que estávamos enfrentando:
 *   - Não precisamos mais converter ângulo → posição de joystick HID
 *   - Não precisamos mais adivinhar orientação dos eixos no firmware —
 *     o Dolphin tem uma tela de binding onde você escolhe e inverte
 *     cada eixo (Accel Up/Down/Left/Right/Forward/Backward, Gyro Pitch/
 *     Yaw/Roll) sem precisar recompilar nada.
 *   - Não há mais HID descriptor, sign-extension, nem cursor com drift.
 *
 * Arquitetura de tasks (4 tasks, demonstra tasks+queue+mutex do RTOS):
 *   btConsumer       — consome queue de botões, atualiza g_state.buttons
 *   imu_task         — lê MPU-6500, atualiza accel/gyro em g_state
 *   udp_listener_task— responde handshake do protocolo DSU, registra cliente
 *   udp_sender_task  — envia snapshot de g_state ao cliente registrado, 60Hz
 *
 * IMPORTANTE — antes de compilar:
 *   1. Preencha WIFI_SSID e WIFI_PASS abaixo com as credenciais da sua rede.
 *   2. No main/CMakeLists.txt, adicione aos REQUIRES:
 *        esp_wifi esp_netif esp_event nvs_flash lwip esp_rom driver
 *   3. No Dolphin: Controllers → Wiimote → Alternate Input Sources →
 *      DSU Client → Enable, Server IP = IP impresso no log serial,
 *      Port = 26760. Depois mapeie cada eixo na tela de configuração.
 *
 * Pinagem I²C:
 *   SDA -> GPIO21
 *   SCL -> GPIO22
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_random.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "nvs_flash.h"

/* WiFi */
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_mac.h"

/* Sockets UDP (lwIP) */
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "lwip/netdb.h"

static const char *TAG = "wii_ctrl";

/* ═══════════════════════════════════════════════════════════════════════
   Configuração do Ponto de Acesso (AP)
   ═══════════════════════════════════════════════════════════════════════ */
#define ESP_WIFI_SSID      "Controle_Wii_ESP32"
#define ESP_WIFI_PASS      "12345678" // Mínimo de 8 caracteres
#define MAX_STA_CONN       1          // Só permite 1 dispositivo conectado (seu PC)

static uint8_t g_mac[6] = {0};
extern bool g_client_subscribed;
extern SemaphoreHandle_t clientMutex;

/* ═══════════════════════════════════════════════════════════════════════
   Pinagem
   ═══════════════════════════════════════════════════════════════════════ */

#define IMU_SDA_PIN     GPIO_NUM_21
#define IMU_SCL_PIN     GPIO_NUM_22
#define IMU_ADDR        0x68
#define I2C_FREQ_HZ     400000
#define I2C_TIMEOUT_MS  10

#define UP_BTN    GPIO_NUM_13
#define DOWN_BTN  GPIO_NUM_14
#define LEFT_BTN  GPIO_NUM_15
#define RIGHT_BTN GPIO_NUM_16
#define A_BTN     GPIO_NUM_17
#define B_BTN     GPIO_NUM_18
#define UM_BTN    GPIO_NUM_19
#define DOIS_BTN  GPIO_NUM_23
#define HOME_BTN  GPIO_NUM_25
#define MAIS_BTN  GPIO_NUM_26
#define MENOS_BTN GPIO_NUM_27

#define BOTOES_PIN_MASK \
    ((1ULL<<UP_BTN)|(1ULL<<DOWN_BTN)|(1ULL<<LEFT_BTN)|(1ULL<<RIGHT_BTN)|\
     (1ULL<<A_BTN)|(1ULL<<B_BTN)|(1ULL<<UM_BTN)|(1ULL<<DOIS_BTN)|\
     (1ULL<<HOME_BTN)|(1ULL<<MAIS_BTN)|(1ULL<<MENOS_BTN))

#define BTN_UP    (1U << 0)
#define BTN_DOWN  (1U << 1)
#define BTN_LEFT  (1U << 2)
#define BTN_RIGHT (1U << 3)
#define BTN_A     (1U << 4)
#define BTN_B     (1U << 5)
#define BTN_UM    (1U << 6)
#define BTN_DOIS  (1U << 7)
#define BTN_HOME  (1U << 8)
#define BTN_MAIS  (1U << 9)
#define BTN_MENOS (1U << 10)

/* ═══════════════════════════════════════════════════════════════════════
   Registradores MPU-6500
   ═══════════════════════════════════════════════════════════════════════ */

#define REG_WHO_AM_I        0x75
#define REG_PWR_MGMT_1      0x6B
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_CONFIG2   0x1D
#define REG_ACCEL_XOUT_H    0x3B

#define ACCEL_SCALE     16384.0f   /* ±2g    */
#define GYRO_SCALE      131.0f     /* ±250°/s */

#define IMU_TASK_HZ     60
#define IMU_DT          (1.0f / IMU_TASK_HZ)

/*
 * Suavização leve (exponential moving average) para reduzir ruído do
 * sensor antes de enviar ao Dolphin. NÃO é filtro de orientação —
 * apenas reduz jitter. SMOOTH_ALPHA mais alto = mais suave, mais lag.
 * 0.0 desativa a suavização (valores crus).
 */
#define SMOOTH_ALPHA    0.2f

/* ═══════════════════════════════════════════════════════════════════════
   Protocolo DSU (cemuhook) — referência: github.com/v1993/cemuhook-protocol
   ═══════════════════════════════════════════════════════════════════════ */

#define DSU_PORT                26760
#define DSU_MAGIC_SERVER        "DSUS"
#define DSU_MAGIC_CLIENT        "DSUC"
#define DSU_PROTOCOL_VERSION    1001

#define DSU_MSG_VERSION         0x100000
#define DSU_MSG_PORTS_INFO      0x100001
#define DSU_MSG_PAD_DATA_REQ    0x100002

#define DSU_SEND_HZ             60

static uint32_t g_server_id = 0;

/* ═══════════════════════════════════════════════════════════════════════
   Estado compartilhado do controle
   ═══════════════════════════════════════════════════════════════════════
   Botões: mesmo bitmask de sempre.
   Accel:  em g's (1g ≈ 9.8 m/s²) — formato exigido pelo protocolo DSU.
   Gyro:   em °/s — idem.
   Mapeamento gx/gy/gz → Pitch/Yaw/Roll é só uma convenção inicial.
   Se estiver "errado", NÃO precisa recompilar: no Dolphin, tela de
   configuração do DSU Client, clique no campo (ex: "Pitch Up"), escolha
   o eixo correto e marque "Invert" se necessário.
   ═══════════════════════════════════════════════════════════════════════ */

typedef struct {
    uint16_t buttons;
    float accel_x, accel_y, accel_z;
    float gyro_pitch, gyro_yaw, gyro_roll;
} ControllerState;

static ControllerState   g_state     = {0};
static SemaphoreHandle_t stateMutex  = NULL;

/* ═══════════════════════════════════════════════════════════════════════
   Queue de botões (ISR única, mesmo mecanismo de antes)
   ═══════════════════════════════════════════════════════════════════════ */

typedef struct {
    uint32_t btn;
    int      btnState;
} Botao;

static QueueHandle_t queueBT = NULL;

static uint16_t gpio_to_mask(uint32_t gpio)
{
    switch (gpio) {
        case UP_BTN:    return BTN_UP;
        case DOWN_BTN:  return BTN_DOWN;
        case LEFT_BTN:  return BTN_LEFT;
        case RIGHT_BTN: return BTN_RIGHT;
        case A_BTN:     return BTN_A;
        case B_BTN:     return BTN_B;
        case UM_BTN:    return BTN_UM;
        case DOIS_BTN:  return BTN_DOIS;
        case HOME_BTN:  return BTN_HOME;
        case MAIS_BTN:  return BTN_MAIS;
        case MENOS_BTN: return BTN_MENOS;
        default:        return 0;
    }
}

static void IRAM_ATTR isrButtons(void *btn)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    uint32_t numBtn = (uint32_t)btn;
    Botao btnObj = { .btn = numBtn, .btnState = gpio_get_level(numBtn) };
    xQueueSendFromISR(queueBT, &btnObj, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken) portYIELD_FROM_ISR();
}

/**
 * btConsumer — única responsabilidade: manter g_state.buttons atualizado.
 * Não sabe nada sobre Wi-Fi/UDP/DSU — quem envia é a udp_sender_task,
 * de forma independente. Essa separação é o que torna o sistema modular.
 */
static void btConsumer(void *parameter)
{
    Botao btn = {0, 0};
    for (;;) {
        if (xQueueReceive(queueBT, &btn, portMAX_DELAY) == pdTRUE) {
            xSemaphoreTake(stateMutex, portMAX_DELAY);
            do {
                uint16_t mask = gpio_to_mask(btn.btn);
                if (mask != 0) {
                    if (btn.btnState == 0) g_state.buttons |= mask;
                    else                   g_state.buttons &= ~mask;
                }
            } while (xQueueReceive(queueBT, &btn, 0) == pdTRUE);
            xSemaphoreGive(stateMutex);
        }
    }
}

/* ═══════════════════════════════════════════════════════════════════════
   Helpers I²C
   ═══════════════════════════════════════════════════════════════════════ */

static esp_err_t imu_write(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(dev, buf, 2, I2C_TIMEOUT_MS);
}

static esp_err_t imu_read(i2c_master_dev_handle_t dev,
                           uint8_t reg, uint8_t *out, size_t len)
{
    return i2c_master_transmit_receive(dev, &reg, 1, out, len, I2C_TIMEOUT_MS);
}

static esp_err_t imu_init(i2c_master_dev_handle_t dev)
{
    uint8_t who = 0;
    esp_err_t ret = imu_read(dev, REG_WHO_AM_I, &who, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "IMU: falha ao ler WHO_AM_I: %s", esp_err_to_name(ret));
        return ret;
    }

    if      (who == 0x70) ESP_LOGI(TAG, "IMU: MPU-6500 (0x70) ✓");
    else if (who == 0x71) ESP_LOGI(TAG, "IMU: MPU-9250 (0x71) ✓");
    else if (who == 0x68) ESP_LOGI(TAG, "IMU: MPU-6050 (0x68) ✓");
    else {
        ESP_LOGE(TAG, "IMU: WHO_AM_I=0x%02X — sem resposta válida.", who);
        return ESP_ERR_NOT_FOUND;
    }

    imu_write(dev, REG_PWR_MGMT_1, 0x80);
    vTaskDelay(pdMS_TO_TICKS(100));
    imu_write(dev, REG_PWR_MGMT_1, 0x01);
    vTaskDelay(pdMS_TO_TICKS(10));

    imu_write(dev, REG_CONFIG,        0x04); /* DLPF ~20Hz */
    imu_write(dev, REG_GYRO_CONFIG,   0x00); /* ±250°/s    */
    imu_write(dev, REG_ACCEL_CONFIG,  0x00); /* ±2g        */
    imu_write(dev, REG_ACCEL_CONFIG2, 0x04); /* DLPF accel */

    ESP_LOGI(TAG, "IMU: configurado.");
    return ESP_OK;
}

static esp_err_t imu_read_raw(i2c_master_dev_handle_t dev,
                               int16_t accel[3], int16_t gyro[3])
{
    uint8_t buf[14] = {0};
    esp_err_t ret = imu_read(dev, REG_ACCEL_XOUT_H, buf, 14);
    if (ret != ESP_OK) return ret;

    // A mágica anti-bugs: Garantimos que a junção de bits ocorra sem sinal (uint16_t)
    // e só depois forçamos o C a interpretar os bits esquerdos como Negativo (int16_t)
    accel[0] = (int16_t)( ((uint16_t)buf[0]  << 8) | buf[1] );
    accel[1] = (int16_t)( ((uint16_t)buf[2]  << 8) | buf[3] );
    accel[2] = (int16_t)( ((uint16_t)buf[4]  << 8) | buf[5] );
    
    gyro[0]  = (int16_t)( ((uint16_t)buf[8]  << 8) | buf[9] );
    gyro[1]  = (int16_t)( ((uint16_t)buf[10] << 8) | buf[11] );
    gyro[2]  = (int16_t)( ((uint16_t)buf[12] << 8) | buf[13] );

    return ESP_OK;
}

/* ═══════════════════════════════════════════════════════════════════════
   Task IMU — lê o sensor e publica accel/gyro físicos em g_state.
   Sem fusão de sensores, sem ângulo acumulado, sem cursor: o Dolphin
   faz a integração e calibração internamente para o motion do Wiimote.
   ═══════════════════════════════════════════════════════════════════════ */

static void imu_task(void *pvParameters)
{
    i2c_master_bus_config_t bus_cfg = {
        .clk_source             = I2C_CLK_SRC_DEFAULT,
        .i2c_port               = I2C_NUM_0,
        .scl_io_num             = IMU_SCL_PIN,
        .sda_io_num             = IMU_SDA_PIN,
        .glitch_ignore_cnt      = 7,
        .flags.enable_internal_pullup = true
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));

    ESP_LOGI(TAG, "IMU: Scanning I²C...");
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        if (i2c_master_probe(bus, addr, 10) == ESP_OK)
            ESP_LOGI(TAG, "IMU: dispositivo em 0x%02X%s", addr,
                     addr == 0x68 ? " (MPU, AD0=GND)" :
                     addr == 0x69 ? " (MPU, AD0=VCC)" : "");
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_7,
        .device_address  = IMU_ADDR,
        .scl_speed_hz    = I2C_FREQ_HZ
    };
    i2c_master_dev_handle_t dev;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &dev));

    if (imu_init(dev) != ESP_OK) {
        ESP_LOGE(TAG, "IMU: falha na inicialização. Task encerrada.");
        vTaskDelete(NULL);
    }

    /* Calibração: bias do giroscópio em repouso (reduz drift residual
     * antes mesmo de chegar ao Dolphin, que também calibra por conta própria). */
    ESP_LOGI(TAG, "IMU: Calibrando giroscópio — mantenha o controle PARADO.");
    float sum_gx = 0, sum_gy = 0, sum_gz = 0;
    int   valid  = 0;
    for (int i = 0; i < 100; i++) {
        vTaskDelay(pdMS_TO_TICKS(1000 / IMU_TASK_HZ));
        int16_t a[3], g[3];
        if (imu_read_raw(dev, a, g) == ESP_OK) {
            sum_gx += g[0] / GYRO_SCALE;
            sum_gy += g[1] / GYRO_SCALE;
            sum_gz += g[2] / GYRO_SCALE;
            valid++;
        }
    }
    float bias_gx = (valid > 0) ? sum_gx / valid : 0.0f;
    float bias_gy = (valid > 0) ? sum_gy / valid : 0.0f;
    float bias_gz = (valid > 0) ? sum_gz / valid : 0.0f;
    ESP_LOGI(TAG, "IMU: bias gx=%.3f gy=%.3f gz=%.3f °/s", bias_gx, bias_gy, bias_gz);
    ESP_LOGI(TAG, "IMU: Calibração concluída. Pronto.");

    float s_ax = 0, s_ay = 0, s_az = 1.0f; /* az inicia em 1g (repouso) */
    float s_gx = 0, s_gy = 0, s_gz = 0;

    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1000 / IMU_TASK_HZ);

    for (;;) {
        xTaskDelayUntil(&last_wake, period);

        int16_t accel[3], gyro[3];
        if (imu_read_raw(dev, accel, gyro) != ESP_OK) {
            ESP_LOGW(TAG, "IMU: erro de leitura.");
            continue;
        }

        float ax = accel[0] / ACCEL_SCALE;
        float ay = accel[1] / ACCEL_SCALE;
        float az = accel[2] / ACCEL_SCALE;
        float gx = (gyro[0] / GYRO_SCALE) - bias_gx;
        float gy = (gyro[1] / GYRO_SCALE) - bias_gy;
        float gz = (gyro[2] / GYRO_SCALE) - bias_gz;

        // --- ZONA MORTA (DEADZONE) ADICIONADA AQUI ---
        // Ignora ruídos estáticos abaixo de 0.3 graus por segundo
        if (fabs(gx) < 0.3f) gx = 0.0f;
        if (fabs(gy) < 0.3f) gy = 0.0f;
        if (fabs(gz) < 0.3f) gz = 0.0f;
        // ---------------------------------------------

        /* Suavização leve (EMA) — reduz jitter sem afetar orientação */
        s_ax = SMOOTH_ALPHA * s_ax + (1.0f - SMOOTH_ALPHA) * ax;
        s_ay = SMOOTH_ALPHA * s_ay + (1.0f - SMOOTH_ALPHA) * ay;
        s_az = SMOOTH_ALPHA * s_az + (1.0f - SMOOTH_ALPHA) * az;
        s_gx = SMOOTH_ALPHA * s_gx + (1.0f - SMOOTH_ALPHA) * gx;
        s_gy = SMOOTH_ALPHA * s_gy + (1.0f - SMOOTH_ALPHA) * gy;
        s_gz = SMOOTH_ALPHA * s_gz + (1.0f - SMOOTH_ALPHA) * gz;

        xSemaphoreTake(stateMutex, portMAX_DELAY);
        g_state.accel_x    = s_ax;
        g_state.accel_y    = -s_az;
        g_state.accel_z    = -s_ay;
        /*
         * Mapeamento físico (módulo: X=direita, Y=frente, Z=cima):
         *   apontar p/ cima/baixo  → rotação em torno de X → PITCH → gx
         *   apontar p/ esq/dir     → rotação em torno de Z → YAW   → gz
         *   torcer o pulso (roll)  → rotação em torno de Y → ROLL  → gy
         * (yaw e roll estavam trocados na versão anterior — isso
         *  causava o comportamento cruzado/imprevisível do cursor)
         */
        g_state.gyro_pitch = s_gx;
        g_state.gyro_yaw   = -s_gz;
        g_state.gyro_roll  = s_gy;
        xSemaphoreGive(stateMutex);
    }
}

/* ═══════════════════════════════════════════════════════════════════════
   WiFi STA
   ═══════════════════════════════════════════════════════════════════════ */

static void wifi_event_handler(void* arg, esp_event_base_t event_base,
                                    int32_t event_id, void* event_data)
{
    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t* event = (wifi_event_ap_staconnected_t*) event_data;
        ESP_LOGI(TAG, "Computador conectado! MAC: "
                 "%02x:%02x:%02x:%02x:%02x:%02x join, AID=%d",
                 MAC2STR(event->mac), event->aid);
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t* event = (wifi_event_ap_stadisconnected_t*) event_data;
        ESP_LOGI(TAG, "Computador desconectado! MAC: "
                 "%02x:%02x:%02x:%02x:%02x:%02x leave, AID=%d",
                 MAC2STR(event->mac), event->aid);
        
        // Se o PC desconectar do Wi-Fi, cortamos o envio de pacotes DSU
        xSemaphoreTake(clientMutex, portMAX_DELAY);
        g_client_subscribed = false;
        xSemaphoreGive(clientMutex);
    }
}

static void wifi_init_ap(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &wifi_event_handler,
                                                        NULL,
                                                        NULL));

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = ESP_WIFI_SSID,
            .ssid_len = strlen(ESP_WIFI_SSID),
            .channel = 1, // Canal Wi-Fi 1
            .password = ESP_WIFI_PASS,
            .max_connection = MAX_STA_CONN,
            .authmode = WIFI_AUTH_WPA2_PSK
        },
    };
    
    // Se a senha for vazia, deixa a rede aberta
    if (strlen(ESP_WIFI_PASS) == 0) {
        wifi_config.ap.authmode = WIFI_AUTH_OPEN;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    // Pega o MAC nativo para usarmos nos pacotes DSU
    esp_wifi_get_mac(WIFI_IF_AP, g_mac);

    ESP_LOGI(TAG, "Wi-Fi AP iniciado. SSID: %s | Senha: %s", ESP_WIFI_SSID, ESP_WIFI_PASS);
    ESP_LOGI(TAG, "O IP padrão do ESP32 agora é: 192.168.4.1");
}

/* ═══════════════════════════════════════════════════════════════════════
   Protocolo DSU — construção de pacotes
   ═══════════════════════════════════════════════════════════════════════
   Layout do header (16 bytes) + tipo de evento (4 bytes) + payload:
     0  : magic "DSUS" (4 bytes)
     4  : versão do protocolo, uint16 LE (1001)
     6  : tamanho do que vem depois do header, uint16 LE
     8  : CRC32 do pacote inteiro (calculado com este campo zerado)
     12 : ID do servidor, uint32 LE
     16 : tipo de evento, uint32 LE
     20 : payload (varia por tipo de mensagem)
   ═══════════════════════════════════════════════════════════════════════ */

static void dsu_finalize_packet(uint8_t *buf, uint16_t total_len, uint32_t event_type)
{
    memcpy(buf, DSU_MAGIC_SERVER, 4);

    uint16_t version = DSU_PROTOCOL_VERSION;
    memcpy(buf + 4, &version, 2);

    uint16_t length = total_len - 16;   /* tudo após os 16 bytes de header */
    memcpy(buf + 6, &length, 2);

    uint32_t zero = 0;
    memcpy(buf + 8, &zero, 4);          /* zera CRC antes de calcular */

    memcpy(buf + 12, &g_server_id, 4);
    memcpy(buf + 16, &event_type, 4);

    uint32_t crc = esp_rom_crc32_le(0, buf, total_len);
    //uint32_t crc = ~esp_rom_crc32_le(~0, buf, total_len);
    memcpy(buf + 8, &crc, 4);           /* escreve o CRC calculado */
}

/* Resposta de versão do protocolo — payload de 2 bytes */
static int build_version_packet(uint8_t *buf)
{
    uint16_t version = DSU_PROTOCOL_VERSION;
    memcpy(buf + 20, &version, 2);
    int total = 20 + 2;
    dsu_finalize_packet(buf, total, DSU_MSG_VERSION);
    return total;
}

/* Resposta de informação de controladores — payload de 12 bytes.
 * Simplificação: sempre reporta o slot 0 como conectado, independente
 * de quais slots o cliente pediu (projeto tem um único controle). */
static int build_ports_info_packet(uint8_t *buf)
{
    uint8_t *p = buf + 20;
    p[0] = 0;                        /* slot 0                          */
    p[1] = 2;                        /* slot state: conectado           */
    p[2] = 2;                        /* device model: full gyro          */
    p[3] = 0;                        /* connection type: n/a (é WiFi)   */
    memcpy(p + 4, g_mac, 6);         /* MAC real do ESP32                */
    p[10] = 0;                       /* battery: n/a                     */
    p[11] = 0;                       /* byte zero exigido pelo protocolo */

    int total = 20 + 12;
    dsu_finalize_packet(buf, total, DSU_MSG_PORTS_INFO);
    return total;
}

/* Resposta de dados do controlador — payload de 80 bytes (total 100). */
static int build_data_packet(uint8_t *buf, const ControllerState *s, uint32_t packet_number)
{
    uint8_t *p = buf + 20;
    memset(p, 0, 80);

    /* Bloco compartilhado (11 bytes) */
    p[0] = 0;                        /* slot 0                  */
    p[1] = 2;                        /* conectado                */
    p[2] = 2;                        /* full gyro                 */
    p[3] = 0;                        /* connection n/a             */
    memcpy(p + 4, g_mac, 6);
    p[10] = 0;                       /* battery n/a */

    /* Específico de "dados do controlador" */
    p[11] = 1;                       /* isConnected = true */
    memcpy(p + 12, &packet_number, 4);

    uint8_t buttons1 = (uint8_t)(s->buttons & 0xFF);
    uint8_t buttons2 = (uint8_t)((s->buttons >> 8) & 0xFF);
    p[16] = buttons1;
    p[17] = buttons2;
    p[18] = (s->buttons & BTN_HOME) ? 0xFF : 0x00;  /* botão Home/PS analógico */
    p[19] = 0;                        /* touch button — não usado */

    /* Sticks analógicos — não usados neste controle, ficam no centro */
    p[20] = 128; p[21] = 128;  /* left stick X,Y  */
    p[22] = 128; p[23] = 128;  /* right stick X,Y */

    /* D-pad e botões de face em formato analógico — espelham o bitmask,
     * dando flexibilidade extra de binding no Dolphin caso o usuário
     * prefira mapear pelos canais analógicos em vez dos bits digitais. */
    p[24] = (s->buttons & BTN_LEFT)  ? 0xFF : 0x00;
    p[25] = (s->buttons & BTN_DOWN)  ? 0xFF : 0x00;
    p[26] = (s->buttons & BTN_RIGHT) ? 0xFF : 0x00;
    p[27] = (s->buttons & BTN_UP)    ? 0xFF : 0x00;
    p[28] = (s->buttons & BTN_UM)    ? 0xFF : 0x00;
    p[29] = (s->buttons & BTN_B)     ? 0xFF : 0x00;
    p[30] = (s->buttons & BTN_A)     ? 0xFF : 0x00;
    p[31] = (s->buttons & BTN_DOIS)  ? 0xFF : 0x00;
    /* p[32..35]: gatilhos analógicos — não usados, ficam 0 */

    /* p[36..47]: dados de touch (2 pontos) — não usados, ficam 0 */

    /* Timestamp do motion, em microssegundos */
    uint64_t timestamp = (uint64_t)esp_timer_get_time();
    memcpy(p + 48, &timestamp, 8);

    /* Acelerômetro (g's) e giroscópio (°/s) */
    memcpy(p + 56, &s->accel_x,   4);
    memcpy(p + 60, &s->accel_y,   4);
    memcpy(p + 64, &s->accel_z,   4);
    memcpy(p + 68, &s->gyro_pitch,4);
    memcpy(p + 72, &s->gyro_yaw,  4);
    memcpy(p + 76, &s->gyro_roll, 4);

    int total = 20 + 80;
    dsu_finalize_packet(buf, total, DSU_MSG_PAD_DATA_REQ);
    return total;
}

/* ═══════════════════════════════════════════════════════════════════════
   Tasks do servidor UDP
   ═══════════════════════════════════════════════════════════════════════ */

static int               g_sock             = -1;
static struct sockaddr_in g_client_addr;
bool               g_client_subscribed = false;
SemaphoreHandle_t  clientMutex         = NULL;

/**
 * udp_listener_task — responde ao handshake do protocolo DSU.
 * Quando o Dolphin pede "dados do controlador" (DSU_MSG_PAD_DATA_REQ),
 * registramos o endereço dele; a partir daí a udp_sender_task assume
 * o envio periódico, sem essa task precisar saber dos dados de sensor.
 */
static void udp_listener_task(void *arg)
{
    struct sockaddr_in server_addr = {0};
    server_addr.sin_family      = AF_INET;
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    server_addr.sin_port        = htons(DSU_PORT);

    g_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (g_sock < 0) {
        ESP_LOGE(TAG, "Falha ao criar socket UDP.");
        vTaskDelete(NULL);
    }

    if (bind(g_sock, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) {
        ESP_LOGE(TAG, "Falha ao fazer bind na porta %d.", DSU_PORT);
        close(g_sock);
        vTaskDelete(NULL);
    }

    ESP_LOGI(TAG, "Servidor DSU escutando na porta %d.", DSU_PORT);

    uint8_t rx_buf[64];
    uint8_t tx_buf[128];

    for (;;) {
        struct sockaddr_in from_addr;
        socklen_t from_len = sizeof(from_addr);

        int len = recvfrom(g_sock, rx_buf, sizeof(rx_buf), 0,
                            (struct sockaddr *)&from_addr, &from_len);
        if (len < 20) continue;                              /* pacote curto demais */
        if (memcmp(rx_buf, DSU_MAGIC_CLIENT, 4) != 0) continue; /* magic inválido     */

        uint32_t event_type;
        memcpy(&event_type, rx_buf + 16, 4);

        switch (event_type) {
            case DSU_MSG_VERSION: {
                int total = build_version_packet(tx_buf);
                sendto(g_sock, tx_buf, total, 0,
                       (struct sockaddr *)&from_addr, from_len);
                break;
            }
            case DSU_MSG_PORTS_INFO: {
                int total = build_ports_info_packet(tx_buf);
                sendto(g_sock, tx_buf, total, 0,
                       (struct sockaddr *)&from_addr, from_len);
                break;
            }
            case DSU_MSG_PAD_DATA_REQ: {
                xSemaphoreTake(clientMutex, portMAX_DELAY);
                g_client_addr        = from_addr;
                g_client_subscribed  = true;
                xSemaphoreGive(clientMutex);
                ESP_LOGI(TAG, "Cliente DSU inscrito: %s:%d",
                         inet_ntoa(from_addr.sin_addr), ntohs(from_addr.sin_port));
                break;
            }
            default:
                break;
        }
    }
}

/**
 * udp_sender_task — transmite o snapshot atual de g_state ao cliente
 * registrado, a DSU_SEND_HZ. Não depende de receber requisição nova
 * a cada envio — o Dolphin só precisa pedir uma vez (PAD_DATA_REQ) e
 * a partir daí o stream é contínuo, como o protocolo especifica.
 */
static void udp_sender_task(void *arg)
{
    uint8_t  tx_buf[128];
    uint32_t packet_number = 0;

    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1000 / DSU_SEND_HZ);

    for (;;) {
        xTaskDelayUntil(&last_wake, period);

        bool subscribed;
        struct sockaddr_in addr;
        xSemaphoreTake(clientMutex, portMAX_DELAY);
        subscribed = g_client_subscribed;
        addr       = g_client_addr;
        xSemaphoreGive(clientMutex);

        if (!subscribed || g_sock < 0) continue;

        ControllerState snapshot;
        xSemaphoreTake(stateMutex, portMAX_DELAY);
        snapshot = g_state;
        xSemaphoreGive(stateMutex);

        int total = build_data_packet(tx_buf, &snapshot, packet_number++);
        sendto(g_sock, tx_buf, total, 0,
               (struct sockaddr *)&addr, sizeof(addr));
    }
}

/* ═══════════════════════════════════════════════════════════════════════
   app_main
   ═══════════════════════════════════════════════════════════════════════ */

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_event_loop_create_default());

    stateMutex  = xSemaphoreCreateMutex();
    clientMutex = xSemaphoreCreateMutex();
    configASSERT(stateMutex != NULL && clientMutex != NULL);

    queueBT = xQueueCreate(20, sizeof(Botao));
    configASSERT(queueBT != NULL);

    g_server_id = esp_random();

    wifi_init_ap();

    /* GPIOs de botão */
    gpio_config_t gpioConf = {
        .pin_bit_mask = BOTOES_PIN_MASK,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_ANYEDGE
    };
    gpio_config(&gpioConf);
    gpio_install_isr_service(0);

    gpio_isr_handler_add(UP_BTN,    isrButtons, (void *)UP_BTN);
    gpio_isr_handler_add(DOWN_BTN,  isrButtons, (void *)DOWN_BTN);
    gpio_isr_handler_add(LEFT_BTN,  isrButtons, (void *)LEFT_BTN);
    gpio_isr_handler_add(RIGHT_BTN, isrButtons, (void *)RIGHT_BTN);
    gpio_isr_handler_add(A_BTN,     isrButtons, (void *)A_BTN);
    gpio_isr_handler_add(B_BTN,     isrButtons, (void *)B_BTN);
    gpio_isr_handler_add(UM_BTN,    isrButtons, (void *)UM_BTN);
    gpio_isr_handler_add(DOIS_BTN,  isrButtons, (void *)DOIS_BTN);
    gpio_isr_handler_add(HOME_BTN,  isrButtons, (void *)HOME_BTN);
    gpio_isr_handler_add(MAIS_BTN,  isrButtons, (void *)MAIS_BTN);
    gpio_isr_handler_add(MENOS_BTN, isrButtons, (void *)MENOS_BTN);

    xTaskCreate(btConsumer,       "bt_consumer",  4096, NULL, 10, NULL);
    xTaskCreate(imu_task,         "imu_task",     4096, NULL,  5, NULL);
    xTaskCreate(udp_listener_task,"udp_listener", 4096, NULL,  6, NULL);
    xTaskCreate(udp_sender_task,  "udp_sender",   4096, NULL,  6, NULL);

    ESP_LOGI(TAG, "Sistema iniciado.");
}