#include "device_activation.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "sdkconfig.h"

#if CONFIG_TINY_DRONE_VARIANT_RID

#include "driver/usb_serial_jtag.h"
#if CONFIG_VFS_SUPPORT_IO && CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG_ENABLED
#include "driver/usb_serial_jtag_vfs.h"
#endif
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_efuse.h"
#include "esp_efuse_table.h"
#include "nvs.h"

#include "web_ota.h"

#define LINE_BYTES 256
#define RECORD_VERSION 1 

typedef struct {
    uint8_t version;
    char certificate[37];
    char product[21];
    char uas[12];
} activation_record_t;

static const char *TAG = "activation"; 
static activation_record_t record;
static bool activated;
static bool restart_after_activation;
static bool deactivation_pending;

bool deviceActivationIsActive(void) { return activated; }
const char *deviceActivationProductId(void) { return record.product; }
const char *deviceActivationRegistrationId(void) { return activated ? record.uas + 3 : ""; }

static bool uppercase_alnum(const char *s)
{
    for (; *s; ++s) {
        if (!(*s >= 'A' && *s <= 'Z') && !(*s >= '0' && *s <= '9')) return false;
    }
    return true;
}
 
static bool valid_product_id(const char *s)
{
    return strlen(s) == 20 &&
           !strncmp(s, "DY00", 4) &&
           uppercase_alnum(s + 4);
}

static bool valid_uuid(const char *s)
{
    if (strlen(s) != 36) return false;
    for (unsigned i = 0; i < 36; ++i) {
        if (i == 8 || i == 13 || i == 18 || i == 23) {
            if (s[i] != '-') return false;
        } else if (!((s[i] >= '0' && s[i] <= '9') ||
                     (s[i] >= 'a' && s[i] <= 'f') || (s[i] >= 'A' && s[i] <= 'F'))) return false;
    }
    return s[14] == '4' && strchr("89aAbB", s[19]) != NULL;
} 

static bool valid_record(const activation_record_t *r)
{
    return r->version == RECORD_VERSION &&
           r->certificate[36] == '\0' &&
           r->product[20] == '\0' &&
           r->uas[11] == '\0' &&
           valid_uuid(r->certificate) &&
           strlen(r->product) == 20 &&
           !strncmp(r->product, "DY00", 4) &&
           uppercase_alnum(r->product + 4) &&
           strlen(r->uas) == 11 &&
           !strncmp(r->uas, "UAS", 3) &&
           uppercase_alnum(r->uas + 3);
}

typedef struct {
    uint8_t version;
    char certificate[37];
    char uas[12];
} registration_record_t;

/* Store the full serial and its terminator, below CUSTOM_MAC at byte 25. */
static esp_err_t lock_product_id(const char *product)
{
    char stored[32];
    const char empty[32] = {0};
    esp_err_t err = esp_efuse_read_field_blob(ESP_EFUSE_USER_DATA, stored, sizeof(stored) * 8);
    if (err != ESP_OK) return err;
    bool locked = esp_efuse_read_field_bit(ESP_EFUSE_WR_DIS_BLOCK_USR_DATA);
    if (memcmp(stored, product, 21)) {
        if (locked || memcmp(stored, empty, sizeof(stored))) return ESP_ERR_INVALID_STATE;
        err = esp_efuse_write_field_blob(ESP_EFUSE_USER_DATA, product, 21 * 8);
        if (err != ESP_OK) return err;
        err = esp_efuse_read_field_blob(ESP_EFUSE_USER_DATA, stored, sizeof(stored) * 8);
        if (err != ESP_OK) return err;
        if (memcmp(stored, product, 21)) return ESP_FAIL;
    }
    if (memcmp(stored + 21, empty, sizeof(stored) - 21)) return ESP_ERR_INVALID_STATE;
    if (!locked) {
        err = esp_efuse_set_write_protect(EFUSE_BLK3);
        if (err != ESP_OK) return err;
        if (!esp_efuse_read_field_bit(ESP_EFUSE_WR_DIS_BLOCK_USR_DATA)) return ESP_FAIL;
    }
    return ESP_OK;
}

static void load_record(void)
{
    memset(&record, 0, sizeof(record));
    activated = false;
    deactivation_pending = false;
    char product[21];
    if (!esp_efuse_read_field_bit(ESP_EFUSE_WR_DIS_BLOCK_USR_DATA) ||
        esp_efuse_read_field_blob(ESP_EFUSE_USER_DATA, product, sizeof(product) * 8) != ESP_OK ||
        product[20] != '\0' || !valid_product_id(product)) return;
    memcpy(record.product, product, sizeof(product));

    nvs_handle_t h;
    if (nvs_open("uom", NVS_READONLY, &h) != ESP_OK) return;
    registration_record_t stored;
    size_t size = sizeof(stored);
    esp_err_t err = nvs_get_blob(h, "record", &stored, &size);
    nvs_close(h);
    if (err != ESP_OK || size != sizeof(stored)) return;
    record.version = stored.version;
    memcpy(record.certificate, stored.certificate, sizeof(stored.certificate));
    memcpy(record.uas, stored.uas, sizeof(stored.uas));
    activated = valid_record(&record);
}

static esp_err_t save_record(const activation_record_t *r)
{
    esp_err_t err = lock_product_id(r->product);
    if (err != ESP_OK) return err;

    registration_record_t stored = {.version = r->version};
    memcpy(stored.certificate, r->certificate, sizeof(stored.certificate));
    memcpy(stored.uas, r->uas, sizeof(stored.uas));
    nvs_handle_t h;
    err = nvs_open("uom", NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_blob(h, "record", &stored, sizeof(stored));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static void send_line(const char *line)
{
    char output[LINE_BYTES];
    int length = snprintf(output, sizeof(output), "\r\n%s\r\n", line);
    if (length < 0 || (size_t)length >= sizeof(output)) return;
    const char *p = output;
    while (length > 0) {
        int n = usb_serial_jtag_write_bytes(p, length, pdMS_TO_TICKS(1000));
        if (n <= 0) return;
        p += n;
        length -= n;
    }
}

static void handle_activate(char *args)
{
    /* Unlike strtok, preserve empty fields and reject trailing separators. */
    char *fields[4] = {args};
    for (unsigned i = 1; i < 4; ++i) {
        char *separator = strchr(fields[i - 1], '|');
        if (!separator) { send_line("ERROR:参数数量错误"); return; }
        *separator = '\0';
        fields[i] = separator + 1;
    }
    if (strchr(fields[3], '|')) { send_line("ERROR:参数数量错误"); return; }
    if (!valid_uuid(fields[0])) { send_line("ERROR:凭证UUID格式错误"); return; } 
    if (!valid_product_id(fields[1])) { send_line("ERROR:产品序列号格式异常"); return; }
    if (strlen(fields[2]) != 11 || strncmp(fields[2], "UAS", 3) || !uppercase_alnum(fields[2] + 3)) {
        send_line("ERROR:实名登记标志格式异常"); return;
    }
    if (strcmp(fields[3], "正常")) { send_line("ERROR:实名登记状态不是正常"); return; }
    activation_record_t next = {.version = RECORD_VERSION};
    strcpy(next.certificate, fields[0]);
    strcpy(next.product, fields[1]);
    strcpy(next.uas, fields[2]);
    if (deactivation_pending) {
        send_line("ERROR:请先断电重启设备"); return;
    }
    if (record.product[0] && strcmp(record.product, next.product)) {
        send_line("ERROR:产品序列号与设备锁定的序列号不符"); return;
    }
    if (activated) {
        /* Never rewrite identity or remotely reboot a flight-enabled device. */
        if (strcmp(record.certificate, next.certificate) || strcmp(record.uas, next.uas)) {
            send_line("ERROR:设备已激活，不允许覆盖登记信息"); return;
        }
    } else if (save_record(&next) != ESP_OK) {
        send_line("ERROR:激活信息写入失败"); return;
    }
    char response[128];
    snprintf(response, sizeof(response), "+ACTIVATE:%s|%s|正常", next.product, next.uas);
    send_line(response);
    send_line("OK");
    if (!activated && restart_after_activation) {
        /* Motors stay locked through the acknowledgment and restart. */
        vTaskDelay(pdMS_TO_TICKS(500));
        esp_restart();
    }
}

static void handle_deactivate(const char *product)
{
    if (!activated || strcmp(product, record.product)) {
        send_line("ERROR:设备未激活或产品序列号不符"); return;
    }
    if (!deactivation_pending) {
        nvs_handle_t h;
        esp_err_t err = nvs_open("uom", NVS_READWRITE, &h);
        if (err == ESP_OK) {
            err = nvs_erase_key(h, "record");
            if (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) err = nvs_commit(h);
            nvs_close(h);
        }
        if (err != ESP_OK) { send_line("ERROR:清除登记信息失败"); return; }
        /* Keep the current flight state until the operator power cycles the device. */
        deactivation_pending = true;
    }
    send_line("+DEACTIVATE:RESTART_REQUIRED");
    send_line("OK");
}

static void handle_command(char *line)
{
    if (!strcmp(line, "AT") || !strcmp(line, "AT+PING")) send_line("OK");
    else if (!strcmp(line, "AT+HELLO")) {
        char response[160];
        snprintf(response, sizeof(response), "+HELLO:%s|usb_serial_jtag|Tiny-Drone-%s|%u|%s|%s|%s",
#if CONFIG_IDF_TARGET_ESP32S3
                 "ESP32-S3",
#else
                 "ESP32-C3",
#endif
                 CONFIG_FIRMWARE_VERSION,activated ? 1 : 0, record.product, activated ? record.uas : "-",
                 deactivation_pending ? "deactivation_pending" : "deactivate");
        send_line(response);
        send_line("OK");
    } else if (!strncmp(line, "AT+ACTIVATE=", 12)) handle_activate(line + 12);
    else if (!strncmp(line, "AT+DEACTIVATE=", 14)) handle_deactivate(line + 14);
    else send_line("ERROR:不支持的命令");
}

static char line_buffer[LINE_BYTES];
static size_t line_used;
static bool discard_line;

static void receive_byte(uint8_t ch)
{
    if (ch == '\r' || ch == '\n') {
        if (!discard_line && line_used) {
            line_buffer[line_used] = '\0';
            handle_command(line_buffer);
        }
        line_used = 0;
        discard_line = false;
    } else if (!discard_line) {
        if (ch == 0 || line_used == sizeof(line_buffer) - 1) {
            discard_line = true;
            line_used = 0;
            send_line("ERROR:命令过长或包含非法字符");
        } else line_buffer[line_used++] = (char)ch;
    }
}

static void activation_task(void *arg)
{
    (void)arg;
    char status[96];
    if (activated) snprintf(status, sizeof(status), "+STATUS:ACTIVATED|%s|%s", record.product, record.uas);
    else snprintf(status, sizeof(status), "+STATUS:NOT_ACTIVATED");
    send_line(status);
    uint8_t chunk[128];
    for (;;) {
        int n = usb_serial_jtag_read_bytes(chunk, sizeof(chunk), pdMS_TO_TICKS(100));
        for (int i = 0; i < n; ++i) receive_byte(chunk[i]);
    }
}

esp_err_t deviceActivationInit(bool restartAfterActivation)
{
    restart_after_activation = restartAfterActivation;
    
    esp_err_t err = -1;
    load_record();
    usb_serial_jtag_driver_config_t config = {.rx_buffer_size = 2048, .tx_buffer_size = 2048};
    err = usb_serial_jtag_driver_install(&config);
    if (err != ESP_OK) return err;
#if CONFIG_VFS_SUPPORT_IO && CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG_ENABLED
    /* Console logs must share the TX queue instead of polling the same FIFO. */
    usb_serial_jtag_vfs_use_driver();
#endif
    if (xTaskCreate(activation_task, "activation", 4096, NULL, 2, NULL) != pdPASS) return ESP_ERR_NO_MEM;
    ESP_LOGI(TAG, "%s", activated ? "activated" : "not activated; motors locked");
    return ESP_OK;
}

#endif /* CONFIG_TINY_DRONE_VARIANT_RID */
