/**
 * @file gateway_1.c
 * @brief ESP32 Gateway: Nhận data từ STM32 qua UART2, gửi lên Blynk IoT
 *
 * Kết nối:
 *   GPIO16 (RX2) ← PA2 (TX2) STM32
 *   GPIO17 (TX2) → PA3 (RX2) STM32
 *   GND          ─  GND
 *
 * Data format từ STM32: "T:28,H:65\r\n"
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "lwip/err.h"
#include "lwip/sys.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"

/* ===== USER CONFIG - EDIT HERE ===== */
#define WIFI_SSID           "FPT 5G"        /* ← Điền WiFi name */
#define WIFI_PASSWORD       "21012024"    /* ← Điền WiFi password */

#define BLYNK_TEMPLATE_ID   "TMPL6WHTUnRya"
#define BLYNK_TEMPLATE_NAME "DHT11 Monitor"
#define BLYNK_AUTH_TOKEN    "HlBPWShPwEQr-FWHcFQmENKi2EL4Fm6t"

#define BLYNK_HOST          "blynk.cloud"
#define BLYNK_PORT          80
/* ==================================== */

/* UART config */
#define UART_PORT           UART_NUM_2
#define UART_TX_PIN         GPIO_NUM_17
#define UART_RX_PIN         GPIO_NUM_16
#define UART_BAUD_RATE      115200
#define UART_BUF_SIZE       256

/* WiFi event group */
#define WIFI_CONNECTED_BIT  BIT0
#define WIFI_FAIL_BIT       BIT1
#define WIFI_MAX_RETRY      5

static const char *TAG = "GATEWAY";
static EventGroupHandle_t wifi_event_group;
static int wifi_retry = 0;
static bool wifi_connected = false;

/* Data từ STM32 */
static int temperature = 0;
static int humidity = 0;

/* ===== WIFI ===== */
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();

    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_connected = false;
        if (wifi_retry < WIFI_MAX_RETRY) {
            esp_wifi_connect();
            wifi_retry++;
            ESP_LOGW(TAG, "Retrying WiFi... (%d/%d)", wifi_retry, WIFI_MAX_RETRY);
        } else {
            xEventGroupSetBits(wifi_event_group, WIFI_FAIL_BIT);
            ESP_LOGE(TAG, "WiFi connection failed!");
        }

    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "WiFi connected! IP: " IPSTR, IP2STR(&event->ip_info.ip));
        wifi_retry = 0;
        wifi_connected = true;
        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static void wifi_init(void)
{
    wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &wifi_event_handler,
                                                        NULL,
                                                        &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &wifi_event_handler,
                                                        NULL,
                                                        &instance_got_ip));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid     = WIFI_SSID,
            .password = WIFI_PASSWORD,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "Connecting to WiFi: %s ...", WIFI_SSID);

    EventBits_t bits = xEventGroupWaitBits(wifi_event_group,
                                           WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                           pdFALSE, pdFALSE,
                                           portMAX_DELAY);
    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI(TAG, "WiFi OK!");
    } else {
        ESP_LOGE(TAG, "WiFi FAILED!");
    }
}

/* ===== UART ===== */
static void uart_init(void)
{
    uart_config_t uart_config = {
        .baud_rate  = UART_BAUD_RATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
    };

    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, UART_BUF_SIZE * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT, UART_TX_PIN, UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    ESP_LOGI(TAG, "UART2 initialized: TX=GPIO%d, RX=GPIO%d, Baud=%d",
             UART_TX_PIN, UART_RX_PIN, UART_BAUD_RATE);
}

/* Parse "T:28,H:65\r\n" → temperature=28, humidity=65 */
static bool parse_stm32_data(const char *data, int *temp, int *humi)
{
    /* Find T: */
    char *t_ptr = strstr(data, "T:");
    char *h_ptr = strstr(data, "H:");

    if (t_ptr == NULL || h_ptr == NULL) return false;

    *temp = atoi(t_ptr + 2);
    *humi = atoi(h_ptr + 2);

    return true;
}

/* ===== BLYNK ===== */
static bool blynk_send(int temp, int humi)
{
    struct addrinfo hints = {
        .ai_family   = AF_INET,
        .ai_socktype = SOCK_STREAM,
    };
    struct addrinfo *res;
    char port_str[8];
    snprintf(port_str, sizeof(port_str), "%d", BLYNK_PORT);

    int err = getaddrinfo(BLYNK_HOST, port_str, &hints, &res);
    if (err != 0 || res == NULL) {
        ESP_LOGE(TAG, "DNS lookup failed: %d", err);
        return false;
    }

    int sock = socket(res->ai_family, res->ai_socktype, 0);
    if (sock < 0) {
        ESP_LOGE(TAG, "Socket create failed");
        freeaddrinfo(res);
        return false;
    }

    if (connect(sock, res->ai_addr, res->ai_addrlen) != 0) {
        ESP_LOGE(TAG, "Socket connect failed");
        close(sock);
        freeaddrinfo(res);
        return false;
    }
    freeaddrinfo(res);

    /* Send Temperature to V0 */
    char request[512];
    snprintf(request, sizeof(request),
             "GET /external/api/update?token=%s&v0=%d HTTP/1.1\r\n"
             "Host: %s\r\n"
             "Connection: close\r\n\r\n",
             BLYNK_AUTH_TOKEN, temp, BLYNK_HOST);

    send(sock, request, strlen(request), 0);

    /* Receive response */
    char response[256];
    int len = recv(sock, response, sizeof(response) - 1, 0);
    if (len > 0) {
        response[len] = 0;
        ESP_LOGD(TAG, "Blynk V0 response: %s", response);
    }
    close(sock);

    /* Send Humidity to V1 */
    sock = socket(AF_INET, SOCK_STREAM, 0);
    struct addrinfo *res2;
    getaddrinfo(BLYNK_HOST, port_str, &hints, &res2);
    connect(sock, res2->ai_addr, res2->ai_addrlen);
    freeaddrinfo(res2);

    snprintf(request, sizeof(request),
             "GET /external/api/update?token=%s&v1=%d HTTP/1.1\r\n"
             "Host: %s\r\n"
             "Connection: close\r\n\r\n",
             BLYNK_AUTH_TOKEN, humi, BLYNK_HOST);

    send(sock, request, strlen(request), 0);
    len = recv(sock, response, sizeof(response) - 1, 0);
    if (len > 0) {
        response[len] = 0;
        ESP_LOGD(TAG, "Blynk V1 response: %s", response);
    }
    close(sock);

    ESP_LOGI(TAG, "Blynk updated: Temp=%d°C, Humi=%d%%", temp, humi);
    return true;
}

/* ===== TASKS ===== */

/* Task 1: Đọc UART từ STM32 */
static void uart_task(void *pvParameters)
{
    uint8_t buf[UART_BUF_SIZE];
    char line[UART_BUF_SIZE];
    int line_pos = 0;

    ESP_LOGI(TAG, "UART task started - waiting for STM32 data...");

    while (1) {
        int len = uart_read_bytes(UART_PORT, buf, sizeof(buf) - 1,
                                  100 / portTICK_PERIOD_MS);
        if (len > 0) {
            buf[len] = 0;

            /* Build line until \n */
            for (int i = 0; i < len; i++) {
                if (buf[i] == '\n') {
                    line[line_pos] = 0;
                    ESP_LOGI(TAG, "STM32 → ESP32: %s", line);

                    /* Parse data */
                    int temp, humi;
                    if (parse_stm32_data(line, &temp, &humi)) {
                        temperature = temp;
                        humidity    = humi;
                        ESP_LOGI(TAG, "Parsed: Temp=%d°C, Humi=%d%%", temp, humi);
                    } else if (strstr(line, "STM32_READY")) {
                        ESP_LOGI(TAG, "STM32 is ready!");
                    } else if (strstr(line, "ERROR")) {
                        ESP_LOGW(TAG, "STM32 DHT11 error!");
                    }

                    line_pos = 0;
                } else if (buf[i] != '\r') {
                    if (line_pos < UART_BUF_SIZE - 1) {
                        line[line_pos++] = buf[i];
                    }
                }
            }
        }
    }
}

/* Task 2: Gửi data lên Blynk mỗi 10 giây */
static void blynk_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Blynk task started");

    /* Chờ WiFi kết nối */
    while (!wifi_connected) {
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }

    while (1) {
        if (wifi_connected && (temperature != 0 || humidity != 0)) {
            blynk_send(temperature, humidity);
        } else if (!wifi_connected) {
            ESP_LOGW(TAG, "WiFi disconnected, skipping Blynk update");
        } else {
            ESP_LOGW(TAG, "No data from STM32 yet...");
        }

        vTaskDelay(10000 / portTICK_PERIOD_MS); /* 10 giây */
    }
}

/* ===== MAIN ===== */
void app_main(void)
{
    ESP_LOGI(TAG, "=== ESP32 Gateway Starting ===");
    ESP_LOGI(TAG, "Template: %s", BLYNK_TEMPLATE_NAME);

    /* Init NVS (cần cho WiFi) */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* Init UART */
    uart_init();

    /* Init WiFi */
    wifi_init();

    /* Start tasks */
    xTaskCreate(uart_task,  "uart_task",  4096, NULL, 5, NULL);
    xTaskCreate(blynk_task, "blynk_task", 8192, NULL, 4, NULL);

    ESP_LOGI(TAG, "=== All tasks started ===");
}