#include "../new_common.h"
#include "../new_pins.h"
#include "../new_cfg.h"
#include "../cmnds/cmd_public.h"
#include "../logging/logging.h"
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

#define SB_PIN_BACKLIGHT 19
#define SB_PIN_CHG_EN    37  // Lade-Freigabe (HIGH = Laden erlaubt)

static int disp_w = 800;
static int disp_h = 480;

// Schnelles, präzises Software-SPI ohne OS-Overhead (ca. 3-4 MHz)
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
    int timeout = 500; // max 5 Sekunden warten
    while (HAL_PIN_ReadDigitalInput(SB_PIN_BUSY) == 0 && timeout > 0) {
        rtos_delay_milliseconds(10);
        timeout--;
    }
}

// Exakte Stock-Firmware Sequenz aus dem Hackaday-Reverse-Engineering
static void sb_epaper_begin(void) {
    // 1. Panel-Stromversorgung einschalten & Hardware-Reset
    HAL_PIN_SetOutputValue(SB_PIN_PWR, 1);
    rtos_delay_milliseconds(30);

    HAL_PIN_SetOutputValue(SB_PIN_RST, 1);
    rtos_delay_milliseconds(10);
    HAL_PIN_SetOutputValue(SB_PIN_RST, 0);
    rtos_delay_milliseconds(10);
    HAL_PIN_SetOutputValue(SB_PIN_RST, 1);
    rtos_delay_milliseconds(30);
    uc8179_wait_busy();

    // 2. OTP Panel Setting (0x00 0x00) -> nutzt Werks-OTP für 800x480
    uc8179_send_cmd(0x00);
    uc8179_send_data(0x00);
}

static void sb_epaper_execute_and_sleep(int fast_mode, int temp_c) {
    // 3. Cascade / OTP-Aktivierung (0xE0 0x02)
    uc8179_send_cmd(0xE0);
    uc8179_send_data(0x02);

    // 4. Temperatur setzen (0xE5) -> +0x40 aktiviert 0,5s Fast-Refresh
    uint8_t temp_reg = (uint8_t)(temp_c & 0x3F);
    if (fast_mode) {
        temp_reg |= 0x40;
    }
    uc8179_send_cmd(0xE5);
    uc8179_send_data(temp_reg);

    // 5. Auto-Sequenz: Power ON -> Refresh -> Power OFF (0x17 0xA5)
    uc8179_send_cmd(0x17);
    uc8179_send_data(0xA5);
    rtos_delay_milliseconds(50);
    uc8179_wait_busy();

    // 6. Panel-Stromversorgung wieder abschalten
    HAL_PIN_SetOutputValue(SB_PIN_PWR, 0);
}

// Konsolenbefehl: UC8179_Test [Muster: 0=Weiß, 1=Schwarz, 2=Oben Schwarz / Unten Weiß] [FastMode: 0/1]
static commandResult_t CMD_UC8179_Test(const void *context, const char *cmd, const char *args, int cmdFlags) {
    int mode = 2;
    int fast = 0;

    Tokenizer_TokenizeString(args, 0);
    if (Tokenizer_GetArgsCount() >= 1) mode = Tokenizer_GetArgInteger(0);
    if (Tokenizer_GetArgsCount() >= 2) fast = Tokenizer_GetArgInteger(1);

    ADDLOG_INFO(LOG_FEATURE_DRV, "SB-UC8179: Starte Testbild (Muster=%d, Fast=%d)...", mode, fast);

    sb_epaper_begin();

    int total_bytes = (disp_w * disp_h) / 8;

    // Buffer 1: Alte Daten (0x10) -> 0x00 = Weiß
    uc8179_send_cmd(0x10);
    for (int i = 0; i < total_bytes; i++) {
        uc8179_send_data(0x00);
        if ((i & 0xFFF) == 0) rtos_delay_milliseconds(1); // Watchdog freundlich füttern
    }

    // Buffer 2: Neue Daten (0x13) -> 0x00 = Weiß, 0xFF = Schwarz
    uc8179_send_cmd(0x13);
    for (int i = 0; i < total_bytes; i++) {
        uint8_t val = 0x00;
        if (mode == 1) {
            val = 0xFF; // Komplett schwarz
        } else if (mode == 2) {
            // Obere Hälfte schwarz (0xFF), untere Hälfte weiß (0x00)
            val = (i < total_bytes / 2) ? 0xFF : 0x00;
        }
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
        int state = Tokenizer_GetArgInteger(0);
        HAL_PIN_SetOutputValue(SB_PIN_BACKLIGHT, state ? 1 : 0);
    }
    return CMD_RES_OK;
}

void DRV_UC8179_Init(void) {
    // Display-Pins konfigurieren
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

    // Hintergrundbeleuchtung & Akku-Ladefreigabe initialisieren
    HAL_PIN_Setup_Output(SB_PIN_BACKLIGHT);
    HAL_PIN_SetOutputValue(SB_PIN_BACKLIGHT, 0);

    HAL_PIN_Setup_Output(SB_PIN_CHG_EN);
    HAL_PIN_SetOutputValue(SB_PIN_CHG_EN, 1); // Wichtig: Erlaubt das Laden des Akkus über USB-C

    CMD_RegisterCommand("UC8179_Test", CMD_UC8179_Test, NULL);
    CMD_RegisterCommand("SB_Backlight", CMD_SB_Backlight, NULL);

    ADDLOG_INFO(LOG_FEATURE_DRV, "SwitchBot UC8179 Treiber bereit (Ladefunktion aktiviert).");
}

#endif
