#include "../new_common.h"
#include "../new_pins.h"
#include "../new_cfg.h"
#include "../cmnds/cmd_public.h"
#include "../logging/logging.h"
#include "../httpclient/http_client.h"
#include "drv_local.h"

#if ENABLE_DRIVER_UC8179

// Exakte Pinbelegung der SwitchBot Weather Station (W8902500 / WeatherStation_MB_V06)
#define SB_PIN_PWR       38  // Panel Power (HIGH = ON)
#define SB_PIN_BUSY      31
#define SB_PIN_RST       32
#define SB_PIN_SCK       33
#define SB_PIN_CS        34
#define SB_PIN_MOSI      35
#define SB_PIN_DC        36  // LOW = Command, HIGH = Data

#define SB_PIN_LED       18  // Status-LED
#define SB_PIN_BACKLIGHT 19  // Display-Hintergrundbeleuchtung
#define SB_PIN_CHG_EN    37  // Lade-Freigabe (HIGH = Laden erlaubt)

static int disp_w = 800;
static int disp_h = 480;

// Letztes Bild im RAM puffern (48 KB) für sauberen Refresh-Kontrast
static uint8_t *last_frame_buf = NULL;
static int is_downloading = 0;
static int dl_bytes_received = 0;
static int dl_skip_header = 0;
static int dl_is_bmp = 0;

static inline void spi_tiny_delay(void) {
    for (volatile int d = 0; d < 12; d++) {
        __asm__ volatile ("nop");
    }
}

static void uc8179_spi_write(uint8_t data) {
    for (int i = 0; i < 8; i++) {
        HAL_PIN_SetOutputValue(SB_PIN_SCK, 0);
        HAL_PIN_SetOutputValue(SB_PIN_MOSI, (data & 0x80) ? 1 : 0);
        spi_tiny_delay();
        HAL_PIN_SetOutputValue(SB_PIN_SCK, 1);
        spi_tiny_delay();
        data <<= 1;
    }
    HAL_PIN_SetOutputValue(SB_PIN_SCK, 0);
}

static void uc8179_send_cmd(uint8_t cmd) {
    HAL_PIN_SetOutputValue(SB_PIN_DC, 0);
    HAL_PIN_SetOutputValue(SB_PIN_CS, 0);
    uc8179_spi_write(cmd);
    HAL_PIN_SetOutputValue(SB_PIN_CS, 1);
}

static void uc8179_send_data(uint8_t data) {
    HAL_PIN_SetOutputValue(SB_PIN_DC, 1);
    HAL_PIN_SetOutputValue(SB_PIN_CS, 0);
    uc8179_spi_write(data);
    HAL_PIN_SetOutputValue(SB_PIN_CS, 1);
}

static void uc8179_wait_busy(void) {
    int timeout = 500;
    while (HAL_PIN_ReadDigitalInput(SB_PIN_BUSY) == 0 && timeout > 0) {
        rtos_delay_milliseconds(10);
        timeout--;
    }
}

static void sb_epaper_begin(void) {
    HAL_PIN_SetOutputValue(SB_PIN_PWR, 1);
    rtos_delay_milliseconds(30);

    HAL_PIN_SetOutputValue(SB_PIN_RST, 1);
    rtos_delay_milliseconds(10);
    HAL_PIN_SetOutputValue(SB_PIN_RST, 0);
    rtos_delay_milliseconds(10);
    HAL_PIN_SetOutputValue(SB_PIN_RST, 1);
    rtos_delay_milliseconds(30);
    uc8179_wait_busy();

    uc8179_send_cmd(0x00);
    uc8179_send_data(0x00);
}

static void sb_epaper_execute_and_sleep(int fast_mode, int temp_c) {
    uc8179_send_cmd(0xE0);
    uc8179_send_data(0x02);

    uint8_t temp_reg = (uint8_t)(temp_c & 0x3F);
    if (fast_mode) {
        temp_reg |= 0x40;
    }
    uc8179_send_cmd(0xE5);
    uc8179_send_data(temp_reg);

    uc8179_send_cmd(0x17);
    uc8179_send_data(0xA5);
    rtos_delay_milliseconds(50);
    uc8179_wait_busy();

    HAL_PIN_SetOutputValue(SB_PIN_PWR, 0);
}

// Hilfsfunktion: Kompletten 48KB Buffer aufs Display schreiben
static void sb_epaper_draw_buffer(const uint8_t *new_buf, int fast_mode, int flip_vertical) {
    int total_bytes = (disp_w * disp_h) / 8; // 48.000 Bytes
    int row_bytes = disp_w / 8;              // 100 Bytes pro Zeile

    sb_epaper_begin();

    // Buffer 1: Vorheriges Bild (0x10)
    uc8179_send_cmd(0x10);
    for (int i = 0; i < total_bytes; i++) {
        uint8_t old_val = last_frame_buf ? last_frame_buf[i] : 0xFF;
        uc8179_send_data(old_val);
        if ((i & 0xFFF) == 0) rtos_delay_milliseconds(1);
    }

    // Buffer 2: Neues Bild (0x13) -> 0xFF = Weiß, 0x00 = Schwarz
    uc8179_send_cmd(0x13);
    for (int y = 0; y < disp_h; y++) {
        int src_y = flip_vertical ? (disp_h - 1 - y) : y;
        const uint8_t *row_ptr = new_buf + (src_y * row_bytes);
        for (int x = 0; x < row_bytes; x++) {
            uint8_t val = row_ptr[x];
            uc8179_send_data(val);
            if (last_frame_buf) {
                last_frame_buf[(y * row_bytes) + x] = val;
            }
        }
        if ((y & 0x1F) == 0) rtos_delay_milliseconds(1);
    }

    sb_epaper_execute_and_sleep(fast_mode, 22);
}

// HTTP-Callback für eingehende Bilddaten
static int sb_http_data_cb(httprequest_t *req) {
    if (!req || !req->received || req->receivedLen <= 0) return 0;

    int total_bytes = (disp_w * disp_h) / 8; // 48.000 Bytes
    const uint8_t *data = (const uint8_t *)req->received;
    int len = req->receivedLen;

    // Beim ersten Paket prüfen, ob es eine Windows-BMP-Datei ("BM") ist
    if (dl_bytes_received == 0 && dl_skip_header == 0 && len >= 14) {
        if (data[0] == 'B' && data[1] == 'M') {
            dl_is_bmp = 1;
            // Offset zu den Pixeldaten aus BMP-Header (Bytes 10..13) lesen
            dl_skip_header = data[10] | (data[11] << 8) | (data[12] << 16) | (data[13] << 24);
            ADDLOG_INFO(LOG_FEATURE_DRV, "SB-UC8179: BMP erkannt, überspringe %d Header-Bytes.", dl_skip_header);
        }
    }

    for (int i = 0; i < len; i++) {
        if (dl_skip_header > 0) {
            dl_skip_header--;
            continue;
        }
        if (dl_bytes_received < total_bytes && last_frame_buf) {
            last_frame_buf[dl_bytes_received++] = data[i];
        }
    }
    return 0;
}

static int sb_fast_mode_next = 0;

static void sb_http_finished_cb(httprequest_t *req) {
    int total_bytes = (disp_w * disp_h) / 8;
    HAL_PIN_SetOutputValue(SB_PIN_LED, 0); // Status-LED aus
    is_downloading = 0;

    if (dl_bytes_received >= total_bytes && last_frame_buf) {
        ADDLOG_INFO(LOG_FEATURE_DRV, "SB-UC8179: Download fertig (%d Bytes), zeichne Bild...", dl_bytes_received);
        // BMPs stehen im Speicher auf dem Kopf -> flip_vertical = dl_is_bmp
        sb_epaper_draw_buffer(last_frame_buf, sb_fast_mode_next, dl_is_bmp);
        ADDLOG_INFO(LOG_FEATURE_DRV, "SB-UC8179: Bild erfolgreich angezeigt!");
    } else {
        ADDLOG_ERROR(LOG_FEATURE_DRV, "SB-UC8179: Download unvollständig (%d / %d Bytes).", dl_bytes_received, total_bytes);
    }
}

// Konsolenbefehl: UC8179_LoadURL <URL> [FastMode: 0/1]
static commandResult_t CMD_UC8179_LoadURL(const void *context, const char *cmd, const char *args, int cmdFlags) {
    Tokenizer_TokenizeString(args, 0);
    if (Tokenizer_GetArgsCount() < 1) {
        ADDLOG_INFO(LOG_FEATURE_DRV, "Verwendung: UC8179_LoadURL http://... [FastMode 0/1]");
        return CMD_RES_BAD_ARGUMENT;
    }

    if (is_downloading) {
        ADDLOG_INFO(LOG_FEATURE_DRV, "SB-UC8179: Download läuft bereits...");
        return CMD_RES_OK;
    }

    const char *url = Tokenizer_GetArg(0);
    sb_fast_mode_next = (Tokenizer_GetArgsCount() >= 2) ? Tokenizer_GetArgInteger(1) : 0;

    int total_bytes = (disp_w * disp_h) / 8;
    if (!last_frame_buf) {
        last_frame_buf = (uint8_t *)os_malloc(total_bytes);
        if (!last_frame_buf) {
            ADDLOG_ERROR(LOG_FEATURE_DRV, "SB-UC8179: Nicht genug RAM für 48KB Framebuffer!");
            return CMD_RES_ERROR;
        }
        memset(last_frame_buf, 0xFF, total_bytes);
    }

    dl_bytes_received = 0;
    dl_skip_header = 0;
    dl_is_bmp = 0;
    is_downloading = 1;

    HAL_PIN_SetOutputValue(SB_PIN_LED, 1); // Status-LED während Download einschalten
    ADDLOG_INFO(LOG_FEATURE_DRV, "SB-UC8179: Lade Bild von %s ...", url);

    HTTPClient_Async_SendGet(url, sb_http_data_cb, sb_http_finished_cb);
    return CMD_RES_OK;
}

// Konsolenbefehl: UC8179_Test [Muster: 0=Weiß, 1=Schwarz, 2=Oben Weiß / Unten Schwarz] [FastMode: 0/1]
static commandResult_t CMD_UC8179_Test(const void *context, const char *cmd, const char *args, int cmdFlags) {
    int mode = 2;
    int fast = 0;

    Tokenizer_TokenizeString(args, 0);
    if (Tokenizer_GetArgsCount() >= 1) mode = Tokenizer_GetArgInteger(0);
    if (Tokenizer_GetArgsCount() >= 2) fast = Tokenizer_GetArgInteger(1);

    ADDLOG_INFO(LOG_FEATURE_DRV, "SB-UC8179: Starte Testbild (Muster=%d, Fast=%d)...", mode, fast);

    sb_epaper_begin();
    int total_bytes = (disp_w * disp_h) / 8;

    uc8179_send_cmd(0x10);
    for (int i = 0; i < total_bytes; i++) {
        uc8179_send_data(0xFF);
        if ((i & 0xFFF) == 0) rtos_delay_milliseconds(1);
    }

    uc8179_send_cmd(0x13);
    for (int i = 0; i < total_bytes; i++) {
        uint8_t val = 0xFF; // 0xFF = Weiß
        if (mode == 1) val = 0x00; // 0x00 = Schwarz
        else if (mode == 2) val = (i < total_bytes / 2) ? 0xFF : 0x00;
        uc8179_send_data(val);
        if ((i & 0xFFF) == 0) rtos_delay_milliseconds(1);
    }

    sb_epaper_execute_and_sleep(fast, 22);
    ADDLOG_INFO(LOG_FEATURE_DRV, "SB-UC8179: Refresh beendet & Panel schlafen gelegt.");
    return CMD_RES_OK;
}

// Konsolenbefehl: SB_Backlight [0/1]
static commandResult_t CMD_SB_Backlight(const void *context, const char *cmd, const char *args, int cmdFlags) {
    Tokenizer_TokenizeString(args, 0);
    if (Tokenizer_GetArgsCount() >= 1) {
        HAL_PIN_SetOutputValue(SB_PIN_BACKLIGHT, Tokenizer_GetArgInteger(0) ? 1 : 0);
    }
    return CMD_RES_OK;
}

// Konsolenbefehl: SB_LED [0/1]
static commandResult_t CMD_SB_LED(const void *context, const char *cmd, const char *args, int cmdFlags) {
    Tokenizer_TokenizeString(args, 0);
    if (Tokenizer_GetArgsCount() >= 1) {
        HAL_PIN_SetOutputValue(SB_PIN_LED, Tokenizer_GetArgInteger(0) ? 1 : 0);
    }
    return CMD_RES_OK;
}

void DRV_UC8179_Init(void) {
    HAL_PIN_Setup_Output(SB_PIN_PWR);
    HAL_PIN_Setup_Output(SB_PIN_RST);
    HAL_PIN_Setup_Output(SB_PIN_SCK);
    HAL_PIN_Setup_Output(SB_PIN_CS);
    HAL_PIN_Setup_Output(SB_PIN_MOSI);
    HAL_PIN_Setup_Output(SB_PIN_DC);
    HAL_PIN_Setup_Input(SB_PIN_BUSY);

    HAL_PIN_SetOutputValue(SB_PIN_PWR, 0);
    HAL_PIN_SetOutputValue(SB_PIN_CS, 1);
    HAL_PIN_SetOutputValue(SB_PIN_SCK, 0);

    HAL_PIN_Setup_Output(SB_PIN_LED);
    HAL_PIN_SetOutputValue(SB_PIN_LED, 0);

    HAL_PIN_Setup_Output(SB_PIN_BACKLIGHT);
    HAL_PIN_SetOutputValue(SB_PIN_BACKLIGHT, 0);

    HAL_PIN_Setup_Output(SB_PIN_CHG_EN);
    HAL_PIN_SetOutputValue(SB_PIN_CHG_EN, 1);

    CMD_RegisterCommand("UC8179_Test", CMD_UC8179_Test, NULL);
    CMD_RegisterCommand("UC8179_LoadURL", CMD_UC8179_LoadURL, NULL);
    CMD_RegisterCommand("SB_Backlight", CMD_SB_Backlight, NULL);
    CMD_RegisterCommand("SB_LED", CMD_SB_LED, NULL);

    ADDLOG_INFO(LOG_FEATURE_DRV, "SwitchBot UC8179 Treiber bereit (HTTP-Loader, LED & Ladefunktion aktiv).");
}

#endif
