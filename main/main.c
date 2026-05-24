#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "esp_spiffs.h"

// Inclusão para acesso direto e seguro ao Socket TCP/WebSocket
#include "lwip/sockets.h"

#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_adc/adc_continuous.h"

static const char *TAG = "TELEMETRIA_WIFI";

#define ADC_SAMPLE_FREQ_HZ    24000 
#define ADC_RING_BUFFER_SIZE  32768 
#define ACCEL_RING_BUFFER_SIZE 32768 // Igualado ao ADC para máxima retenção

#define WIFI_SSID             "ESP32_Sensor_Vibracao"

#define STATE_MEASURING_BIT   BIT0
#define CMD_START_BIT         BIT1
#define CMD_STOP_BIT          BIT2

// Aumentado para otimizar o empacotamento TCP e desafogar o Wi-Fi
#define MAX_ADC_PAYLOAD_SIZE 4096
#define MAX_ACC_PAYLOAD_SIZE 1440 // Múltiplo exato de 6 (240 amostras)

#define PIN_NUM_MISO          19
#define PIN_NUM_MOSI          23
#define PIN_NUM_CLK           18
#define PIN_NUM_CS            5
#define ACCEL_INT_PIN         GPIO_NUM_22 

#define LED_PIN_R             GPIO_NUM_25
#define LED_PIN_G             GPIO_NUM_26
#define LED_PIN_B             GPIO_NUM_27

RingbufHandle_t adc_ringbuf;
RingbufHandle_t accel_ringbuf;
EventGroupHandle_t state_event_group;
SemaphoreHandle_t accel_sem;
TimerHandle_t stop_timer = NULL;
adc_continuous_handle_t adc_handle = NULL;
spi_device_handle_t spi_accel;
TaskHandle_t adc_task_handle = NULL;

static httpd_handle_t server = NULL;
static int ws_client_fd = -1; 
int g_duration_s = 10;

void set_led_color(int r, int g, int b) {
    gpio_set_level(LED_PIN_R, r);
    gpio_set_level(LED_PIN_G, g);
    gpio_set_level(LED_PIN_B, b);
}

static void IRAM_ATTR accel_isr_handler(void* arg) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(accel_sem, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken) portYIELD_FROM_ISR();
}

static bool IRAM_ATTR adc_on_conv_done_cb(adc_continuous_handle_t handle, const adc_continuous_evt_data_t *edata, void *user_data) {
    BaseType_t mustYield = pdFALSE;
    if (adc_task_handle != NULL) vTaskNotifyGiveFromISR(adc_task_handle, &mustYield);
    return (mustYield == pdTRUE);
}

void init_spiffs() {
    esp_vfs_spiffs_conf_t conf = { .base_path = "/spiffs", .partition_label = NULL, .max_files = 5, .format_if_mount_failed = true };
    esp_vfs_spiffs_register(&conf);
}

void init_led() {
    gpio_reset_pin(LED_PIN_R); gpio_set_direction(LED_PIN_R, GPIO_MODE_OUTPUT);
    gpio_reset_pin(LED_PIN_G); gpio_set_direction(LED_PIN_G, GPIO_MODE_OUTPUT);
    gpio_reset_pin(LED_PIN_B); gpio_set_direction(LED_PIN_B, GPIO_MODE_OUTPUT);
    set_led_color(1, 0, 0); 
}

void init_adc(){
    adc_continuous_handle_cfg_t adc_config = { .max_store_buf_size = 8192, .conv_frame_size = 1024 };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&adc_config, &adc_handle));
    adc_continuous_config_t dig_cfg = {
        .sample_freq_hz = ADC_SAMPLE_FREQ_HZ, .conv_mode = ADC_CONV_SINGLE_UNIT_1,
        .format = ADC_DIGI_OUTPUT_FORMAT_TYPE1, .pattern_num = 1,
        .adc_pattern = &(adc_digi_pattern_config_t){ .atten = ADC_ATTEN_DB_12, .channel = ADC_CHANNEL_0, .unit = ADC_UNIT_1, .bit_width = SOC_ADC_DIGI_MAX_BITWIDTH }
    };
    ESP_ERROR_CHECK(adc_continuous_config(adc_handle, &dig_cfg));
    adc_continuous_evt_cbs_t cbs = { .on_conv_done = adc_on_conv_done_cb }; 
    ESP_ERROR_CHECK(adc_continuous_register_event_callbacks(adc_handle, &cbs, NULL));
}

void lis3dh_write_reg(uint8_t reg, uint8_t val) {
    uint8_t tx[2] = { reg & 0x7F, val }; 
    spi_transaction_t t = { .length = 16, .tx_buffer = tx };
    spi_device_polling_transmit(spi_accel, &t);
}

void lis3dh_read_data(uint8_t *data) {
    uint8_t tx[7] = { 0x28 | 0xC0, 0, 0, 0, 0, 0, 0 };
    uint8_t rx[7] = { 0 };
    spi_transaction_t t = { .length = 7 * 8, .tx_buffer = tx, .rx_buffer = rx };
    spi_device_polling_transmit(spi_accel, &t);
    memcpy(data, &rx[1], 6); 
}

void init_accel(){
    spi_bus_config_t buscfg = { .miso_io_num = PIN_NUM_MISO, .mosi_io_num = PIN_NUM_MOSI, .sclk_io_num = PIN_NUM_CLK, .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = 64 };
    spi_device_interface_config_t devcfg = { .clock_speed_hz = 10 * 1000 * 1000, .mode = 0, .spics_io_num = PIN_NUM_CS, .queue_size = 7 };
    
    ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    ESP_ERROR_CHECK(spi_bus_add_device(SPI3_HOST, &devcfg, &spi_accel));

    gpio_config_t io_conf = { .intr_type = GPIO_INTR_POSEDGE, .pin_bit_mask = (1ULL << ACCEL_INT_PIN), .mode = GPIO_MODE_INPUT, .pull_down_en = GPIO_PULLDOWN_ENABLE, .pull_up_en = GPIO_PULLUP_DISABLE };
    gpio_config(&io_conf);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(ACCEL_INT_PIN, accel_isr_handler, NULL);
    gpio_intr_disable(ACCEL_INT_PIN);

    lis3dh_write_reg(0x20, 0x00);
    lis3dh_write_reg(0x22, 0x10); 
    lis3dh_write_reg(0x23, 0x80); 
}

void auto_stop_cb(TimerHandle_t xTimer) {
    xEventGroupSetBits(state_event_group, CMD_STOP_BIT);
}

void adc_read_task(void *pvParameters) {
    init_adc();
    uint8_t result_buf[1024]; 
    uint32_t ret_num = 0;
    bool is_adc_running = false;

    while(1) {
        if (xEventGroupGetBits(state_event_group) & STATE_MEASURING_BIT) {
            if (!is_adc_running) { adc_continuous_start(adc_handle); is_adc_running = true; }
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
            esp_err_t ret = adc_continuous_read(adc_handle, result_buf, sizeof(result_buf), &ret_num, 0);
            while (ret == ESP_OK && ret_num > 0) {
                xRingbufferSend(adc_ringbuf, result_buf, ret_num, 0);
                ret = adc_continuous_read(adc_handle, result_buf, sizeof(result_buf), &ret_num, 0);
            }
        } else {
            if (is_adc_running) { adc_continuous_stop(adc_handle); is_adc_running = false; }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

void accel_read_task(void *pvParameters) {
    init_accel();
    uint8_t data[6];
    uint8_t chunk_buf[600]; // Agrupa 100 amostras (elimina o overhead da CPU causado pelo RingBuffer)
    size_t chunk_idx = 0;

    while(1) {
        if (xSemaphoreTake(accel_sem, pdMS_TO_TICKS(50)) == pdTRUE) {
            lis3dh_read_data(data);
            
            if (xEventGroupGetBits(state_event_group) & STATE_MEASURING_BIT) {
                memcpy(&chunk_buf[chunk_idx], data, 6);
                chunk_idx += 6;
                
                // Quando atinge 100 amostras, faz o envio pesado em bloco
                if (chunk_idx >= sizeof(chunk_buf)) {
                    xRingbufferSend(accel_ringbuf, chunk_buf, chunk_idx, 0);
                    chunk_idx = 0;
                }
            } else {
                chunk_idx = 0;
            }
        }
        if (gpio_get_level(ACCEL_INT_PIN) == 1) xSemaphoreGive(accel_sem);
    }
}

// ---------------------------------------------------------
// Função de envio de WebSockets blindada (Direct Socket Write)
// ---------------------------------------------------------
esp_err_t send_all(int fd, uint8_t *data, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        int ret = send(fd, data + sent, len - sent, 0);
        if (ret <= 0) return ESP_FAIL; // Socket caiu ou erro TCP
        sent += ret;
    }
    return ESP_OK;
}

esp_err_t ws_send_direct(int fd, uint8_t *data, size_t len) {
    if (fd < 0) return ESP_FAIL;
    uint8_t header[4];
    size_t h_len = 0;
    
    header[0] = 0x82; // WS_FIN + Binary Frame
    if (len <= 125) {
        header[1] = len; h_len = 2;
    } else {
        header[1] = 126;
        header[2] = (len >> 8) & 0xFF;
        header[3] = len & 0xFF;
        h_len = 4;
    }
    
    // Envia o cabeçalho e os dados direto na veia do Socket, criando backpressure natural (bloqueia se estiver rápido demais)
    if (send_all(fd, header, h_len) != ESP_OK) return ESP_FAIL;
    if (send_all(fd, data, len) != ESP_OK) return ESP_FAIL;
    return ESP_OK;
}
// ---------------------------------------------------------

void wifi_data_tx_task(void *pvParameters) {
    uint8_t *adc_tx_buf = malloc(MAX_ADC_PAYLOAD_SIZE + 1);
    uint8_t *acc_tx_buf = malloc(MAX_ACC_PAYLOAD_SIZE + 1);
    
    if (!adc_tx_buf || !acc_tx_buf) { ESP_LOGE(TAG, "Falha de RAM para TX"); vTaskDelete(NULL); }

    adc_tx_buf[0] = 0x01; 
    acc_tx_buf[0] = 0x02; 
    
    size_t adc_acc_len = 0, acc_acc_len = 0, size;

    while(1) {
        if (ws_client_fd == -1) {
            adc_acc_len = 0; acc_acc_len = 0;
            vTaskDelay(pdMS_TO_TICKS(100)); 
            continue;
        }

        bool is_measuring = (xEventGroupGetBits(state_event_group) & STATE_MEASURING_BIT) != 0;
        bool data_processed = false;

        uint8_t *adc_data = xRingbufferReceive(adc_ringbuf, &size, 0);
        if (adc_data) {
            size_t proc = 0;
            while (proc < size) {
                size_t space_left = MAX_ADC_PAYLOAD_SIZE - adc_acc_len;
                size_t chunk = (size - proc) > space_left ? space_left : (size - proc);
                memcpy(&adc_tx_buf[1 + adc_acc_len], adc_data + proc, chunk);
                adc_acc_len += chunk; proc += chunk;

                if (adc_acc_len == MAX_ADC_PAYLOAD_SIZE) {
                    if (ws_send_direct(ws_client_fd, adc_tx_buf, adc_acc_len + 1) != ESP_OK) ws_client_fd = -1;
                    adc_acc_len = 0; 
                }
            }
            vRingbufferReturnItem(adc_ringbuf, adc_data);
            data_processed = true;
        }

        uint8_t *acc_data = xRingbufferReceive(accel_ringbuf, &size, 0);
        if (acc_data) {
            size_t proc = 0;
            while (proc < size) {
                size_t space_left = MAX_ACC_PAYLOAD_SIZE - acc_acc_len;
                size_t chunk = (size - proc) > space_left ? space_left : (size - proc);
                memcpy(&acc_tx_buf[1 + acc_acc_len], acc_data + proc, chunk);
                acc_acc_len += chunk; proc += chunk;

                if (acc_acc_len == MAX_ACC_PAYLOAD_SIZE) {
                    if (ws_send_direct(ws_client_fd, acc_tx_buf, acc_acc_len + 1) != ESP_OK) ws_client_fd = -1;
                    acc_acc_len = 0; 
                }
            }
            vRingbufferReturnItem(accel_ringbuf, acc_data);
            data_processed = true;
        }

        if (!is_measuring && !data_processed) {
            if (adc_acc_len > 0) {
                if (ws_send_direct(ws_client_fd, adc_tx_buf, adc_acc_len + 1) != ESP_OK) ws_client_fd = -1;
                adc_acc_len = 0;
            }
            if (acc_acc_len > 0) {
                if (ws_send_direct(ws_client_fd, acc_tx_buf, acc_acc_len + 1) != ESP_OK) ws_client_fd = -1;
                acc_acc_len = 0;
            }
            vTaskDelay(pdMS_TO_TICKS(100)); 
        } else {
            if (!data_processed) vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
}

static esp_err_t index_get_handler(httpd_req_t *req) {
    FILE* f = fopen("/spiffs/index.html", "r");
    if (f == NULL) { httpd_resp_send_404(req); return ESP_FAIL; }
    char chunk[512]; size_t read_bytes;
    while ((read_bytes = fread(chunk, 1, sizeof(chunk), f)) > 0) httpd_resp_send_chunk(req, chunk, read_bytes);
    fclose(f); httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

static esp_err_t chartjs_get_handler(httpd_req_t *req) {
    FILE* f = fopen("/spiffs/chart.min.js", "r");
    if (f == NULL) { httpd_resp_send_404(req); return ESP_FAIL; }
    httpd_resp_set_type(req, "application/javascript");
    char chunk[512]; size_t read_bytes;
    while ((read_bytes = fread(chunk, 1, sizeof(chunk), f)) > 0) httpd_resp_send_chunk(req, chunk, read_bytes);
    fclose(f); httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

static esp_err_t fftjs_get_handler(httpd_req_t *req) {
    FILE* f = fopen("/spiffs/fft.min.js", "r");
    if (f == NULL) { httpd_resp_send_404(req); return ESP_FAIL; }
    httpd_resp_set_type(req, "application/javascript");
    char chunk[512]; size_t read_bytes;
    while ((read_bytes = fread(chunk, 1, sizeof(chunk), f)) > 0) httpd_resp_send_chunk(req, chunk, read_bytes);
    fclose(f); httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

static esp_err_t ws_handler(httpd_req_t *req) {
    if (req->method == HTTP_GET) {
        ws_client_fd = httpd_req_to_sockfd(req);
        set_led_color(0, 0, 1); return ESP_OK;
    }
    httpd_ws_frame_t ws_pkt; uint8_t buf[128] = {0};
    memset(&ws_pkt, 0, sizeof(httpd_ws_frame_t));
    ws_pkt.payload = buf; ws_pkt.type = HTTPD_WS_TYPE_TEXT;
    
    if (httpd_ws_recv_frame(req, &ws_pkt, 128) == ESP_OK) {
        if (strncmp((char*)ws_pkt.payload, "START", 5) == 0) {
            sscanf((char*)ws_pkt.payload, "START %d", &g_duration_s);
            xEventGroupSetBits(state_event_group, CMD_START_BIT);
        } else if (strncmp((char*)ws_pkt.payload, "STOP", 4) == 0) {
            // Interrupção manual do usuário — cancela o auto-stop e finaliza a janela.
            if (stop_timer != NULL) xTimerStop(stop_timer, 0);
            xEventGroupSetBits(state_event_group, CMD_STOP_BIT);
        }
    }
    return ESP_OK;
}

void start_webserver() {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 10;
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_register_uri_handler(server, &(httpd_uri_t){.uri = "/", .method = HTTP_GET, .handler = index_get_handler});
        httpd_register_uri_handler(server, &(httpd_uri_t){.uri = "/chart.min.js", .method = HTTP_GET, .handler = chartjs_get_handler});
        httpd_register_uri_handler(server, &(httpd_uri_t){.uri = "/fft.min.js", .method = HTTP_GET, .handler = fftjs_get_handler});
        httpd_register_uri_handler(server, &(httpd_uri_t){.uri = "/ws", .method = HTTP_GET, .handler = ws_handler, .is_websocket = true});
    }
}

void app_main(void) {
    ESP_ERROR_CHECK(nvs_flash_init());
    init_spiffs(); init_led();
    
    state_event_group = xEventGroupCreate();
    accel_sem = xSemaphoreCreateBinary();
    adc_ringbuf = xRingbufferCreate(ADC_RING_BUFFER_SIZE, RINGBUF_TYPE_BYTEBUF);
    accel_ringbuf = xRingbufferCreate(ACCEL_RING_BUFFER_SIZE, RINGBUF_TYPE_BYTEBUF);
    stop_timer = xTimerCreate("stop_tmr", pdMS_TO_TICKS(10000), pdFALSE, NULL, auto_stop_cb);

    esp_netif_init(); esp_event_loop_create_default(); esp_netif_create_default_wifi_ap();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT(); esp_wifi_init(&cfg);
    wifi_config_t wifi_config = { .ap = { .ssid = WIFI_SSID, .max_connection = 1, .authmode = WIFI_AUTH_OPEN } };
    esp_wifi_set_mode(WIFI_MODE_AP); esp_wifi_set_config(WIFI_IF_AP, &wifi_config); esp_wifi_start();

    start_webserver();

    xTaskCreatePinnedToCore(accel_read_task, "acc_read", 4096, NULL, 7, NULL, 1);
    xTaskCreatePinnedToCore(adc_read_task,   "adc_read", 4096, NULL, 6, &adc_task_handle, 1);
    xTaskCreatePinnedToCore(wifi_data_tx_task, "wifi_tx", 8192, NULL, 5, NULL, 0);

    while(1) {
        EventBits_t bits = xEventGroupWaitBits(state_event_group, CMD_START_BIT | CMD_STOP_BIT, pdTRUE, pdFALSE, portMAX_DELAY);
        if (bits & CMD_START_BIT) {
            if (!(xEventGroupGetBits(state_event_group) & STATE_MEASURING_BIT)) {
                set_led_color(0, 1, 0); 
                uint8_t lixo[6]; lis3dh_read_data(lixo); 
                gpio_intr_enable(ACCEL_INT_PIN);
                lis3dh_write_reg(0x20, 0x9F); 
                xEventGroupSetBits(state_event_group, STATE_MEASURING_BIT);
                if (stop_timer != NULL && g_duration_s > 0) {
                    xTimerChangePeriod(stop_timer, pdMS_TO_TICKS(g_duration_s * 1000), 0);
                    xTimerStart(stop_timer, 0);
                }
            }
        }
        if (bits & CMD_STOP_BIT) {
            if (xEventGroupGetBits(state_event_group) & STATE_MEASURING_BIT) {
                lis3dh_write_reg(0x20, 0x00); 
                gpio_intr_disable(ACCEL_INT_PIN);
                xEventGroupClearBits(state_event_group, STATE_MEASURING_BIT);
                set_led_color(0, 0, 1); 
            }
        }
    }
}