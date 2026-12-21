#include "../new_common.h"
#include "../new_pins.h"
#include "../new_cfg.h"
#include "../cmnds/cmd_public.h"
#include "../logging/logging.h"
#include "drv_local.h"

#include <lwip/sockets.h>
#include <lwip/netdb.h>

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

static inline uint8_t reverse_bits(uint8_t b) {
    b = (b & 0xF0) >> 4 | (b & 0x0F) << 4;
    b = (b & 0xCC) >> 2 | (b & 0x33) << 2;
    b = (b & 0xAA) >> 1 | (b & 0x55) << 1;
    return b;
}

// Kompletten 48KB Buffer aufs Display schreiben
static void sb_epaper_draw_buffer(const uint8_t *new_buf, int fast_mode, int flip_vertical) {
    int total_bytes = (disp_w * disp_h) / 8; // 48.000 Bytes
    int row_bytes = disp_w / 8;              // 100 Bytes pro Zeile

    sb_epaper_begin();

    // Buffer 1: Vorheriges Bild (0x10)
    uc8179_send_cmd(0x10);
    for (int i = 0; i < total_bytes; i++) {
        uc8179_send_data(0xFF);
        if ((i & 0xFFF) == 0) rtos_delay_milliseconds(1);
    }

    // Buffer 2: Neues Bild (0x13) -> horizontal korrekt ausgerichtet
    uc8179_send_cmd(0x13);
    for (int y = 0; y < disp_h; y++) {
        int src_y = flip_vertical ? (disp_h - 1 - y) : y;
        const uint8_t *row_ptr = new_buf + (src_y * row_bytes);
        for (int x = 0; x < row_bytes; x++) {
            uint8_t val = reverse_bits(row_ptr[row_bytes - 1 - x]);
            uc8179_send_data(val);
        }
        if ((y & 0x1F) == 0) rtos_delay_milliseconds(1);
    }

    sb_epaper_execute_and_sleep(fast_mode, 22);
}

// Hilfsfunktion: URL in Host, Port und Pfad zerlegen
static int parse_http_url(const char *url, char *host, int host_len, int *port, char *path, int path_len) {
    if (strncmp(url, "http://", 7) != 0) return -1;
    const char *p = url + 7;
    const char *slash = strchr(p, '/');
    const char *colon = strchr(p, ':');

    *port = 80;
    if (colon && (!slash || colon < slash)) {
        int hlen = colon - p;
        if (hlen >= host_len) return -1;
        memcpy(host, p, hlen);
        host[hlen] = '\0';
        *port = atoi(colon + 1);
    } else if (slash) {
        int hlen = slash - p;
        if (hlen >= host_len) return -1;
        memcpy(host, p, hlen);
        host[hlen] = '\0';
    } else {
        strncpy(host, p, host_len - 1);
        host[host_len - 1] = '\0';
    }

    if (slash) {
        strncpy(path, slash, path_len - 1);
        path[path_len - 1] = '\0';
    } else {
        strcpy(path, "/");
    }
    return 0;
}

// Konsolenbefehl: UC8179_LoadURL http://IP:Port/bild.bmp [FastMode 0/1]
static commandResult_t CMD_UC8179_LoadURL(const void *context, const char *cmd, const char *args, int cmdFlags) {
    Tokenizer_TokenizeString(args, 0);
    if (Tokenizer_GetArgsCount() < 1) {
        ADDLOG_INFO(LOG_FEATURE_DRV, "Verwendung: UC8179_LoadURL http://... [FastMode 0/1]");
        return CMD_RES_BAD_ARGUMENT;
    }

    const char *url = Tokenizer_GetArg(0);
    int fast_mode = (Tokenizer_GetArgsCount() >= 2) ? Tokenizer_GetArgInteger(1) : 0;

    char host[64];
    char path[192];
    int port = 80;

    if (parse_http_url(url, host, sizeof(host), &port, path, sizeof(path)) != 0) {
        ADDLOG_ERROR(LOG_FEATURE_DRV, "SB-UC8179: Ungültige HTTP-URL (nur http:// unterstützt): %s", url);
        return CMD_RES_BAD_ARGUMENT;
    }

    int total_bytes = (disp_w * disp_h) / 8; // 48.000 Bytes
    if (!last_frame_buf) {
        last_frame_buf = (uint8_t *)os_malloc(total_bytes);
        if (!last_frame_buf) {
            ADDLOG_ERROR(LOG_FEATURE_DRV, "SB-UC8179: Nicht genug RAM für 48KB Framebuffer!");
            return CMD_RES_ERROR;
        }
    }

    HAL_PIN_SetOutputValue(SB_PIN_LED, 1); // Status-LED während Download an
    ADDLOG_INFO(LOG_FEATURE_DRV, "SB-UC8179: Verbinde mit %s:%d%s ...", host, port, path);

    struct hostent *he = gethostbyname(host);
    if (!he) {
        ADDLOG_ERROR(LOG_FEATURE_DRV, "SB-UC8179: Host nicht gefunden: %s", host);
        HAL_PIN_SetOutputValue(SB_PIN_LED, 0);
        return CMD_RES_ERROR;
    }

    int sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock < 0) {
        ADDLOG_ERROR(LOG_FEATURE_DRV, "SB-UC8179: Socket-Fehler");
        HAL_PIN_SetOutputValue(SB_PIN_LED, 0);
        return CMD_RES_ERROR;
    }

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    memcpy(&addr.sin_addr, he->h_addr, he->h_length);

    if (connect(sock, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        ADDLOG_ERROR(LOG_FEATURE_DRV, "SB-UC8179: Verbindung fehlgeschlagen zu %s:%d", host, port);
        closesocket(sock);
        HAL_PIN_SetOutputValue(SB_PIN_LED, 0);
        return CMD_RES_ERROR;
    }

    char req[320];
    snprintf(req, sizeof(req),
             "GET %s HTTP/1.0\r\nHost: %s\r\nConnection: close\r\n\r\n",
             path, host);
    send(sock, req, strlen(req), 0);

    uint8_t rx_buf[512];
    int header_done = 0;
    int hdr_match = 0;
    int received_bytes = 0;
    int skip_bmp_bytes = 0;
    int is_bmp = 0;

    while (1) {
        int n = recv(sock, rx_buf, sizeof(rx_buf), 0);
        if (n <= 0) break;

        for (int i = 0; i < n; i++) {
            uint8_t b = rx_buf[i];
            if (!header_done) {
                // HTTP-Header-Ende "\r\n\r\n" erkennen
                if ((hdr_match == 0 && b == '\r') ||
                    (hdr_match == 1 && b == '\n') ||
                    (hdr_match == 2 && b == '\r') ||
                    (hdr_match == 3 && b == '\n')) {
                    hdr_match++;
                    if (hdr_match == 4) {
                        header_done = 1;
                    }
                } else {
                    hdr_match = (b == '\r') ? 1 : 0;
                }
            } else {
                // Prüfen ob BMP-Datei ("BM")
                if (received_bytes == 0 && skip_bmp_bytes == 0 && !is_bmp) {
                    if (b == 'B') {
                        is_bmp = 1;
                        skip_bmp_bytes = 61; // Standard 1-Bit BMP-Header (62 Bytes total)
                        continue;
                    }
                }
                if (skip_bmp_bytes > 0) {
                    skip_bmp_bytes--;
                    continue;
                }
                if (received_bytes < total_bytes) {
                    last_frame_buf[received_bytes++] = b;
                }
            }
        }
        rtos_delay_milliseconds(1);
    }

    closesocket(sock);
    HAL_PIN_SetOutputValue(SB_PIN_LED, 0); // Status-LED aus

    if (received_bytes >= total_bytes) {
        ADDLOG_INFO(LOG_FEATURE_DRV, "SB-UC8179: %d Bytes empfangen (BMP=%d), aktualisiere Display...", received_bytes, is_bmp);
        sb_epaper_draw_buffer(last_frame_buf, fast_mode, is_bmp);
        ADDLOG_INFO(LOG_FEATURE_DRV, "SB-UC8179: Bild erfolgreich angezeigt!");
        return CMD_RES_OK;
    } else {
        ADDLOG_ERROR(LOG_FEATURE_DRV, "SB-UC8179: Zu wenig Daten empfangen (%d / %d Bytes).", received_bytes, total_bytes);
        return CMD_RES_ERROR;
    }
}

// Konsolenbefehl: UC8179_Test [Muster: 0=Weiss, 1=Schwarz, 2=Oben Weiss / Unten Schwarz] [FastMode: 0/1]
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
        uint8_t val = 0xFF;
        if (mode == 1) val = 0x00;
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
