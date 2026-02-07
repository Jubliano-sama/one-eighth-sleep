#include "display.h"
#include "config.h"
#include "temperature.h"
#include "actuators.h"
#include "pid.h"
#include "wifi_manager.h"
#include "scheduler.h"
#include "thermal_alarm.h"

#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <SPI.h>

// Color Definitions (RGB565)
#define COLOR_CYAN     0x07FF
#define COLOR_AMBER    0xFD20
#define COLOR_GREY     0x8410
#define COLOR_DARK_GREY 0x2104
#define COLOR_BG       0x0000
#define COLOR_ALERT    0xF800

static Adafruit_ST7735 tft = Adafruit_ST7735(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
static bool displayAvailable = false;

// Helper: Draw technical corners
void draw_corners(uint16_t color) {
    int size = 8;
    // TL
    tft.drawFastHLine(0, 0, size, color);
    tft.drawFastVLine(0, 0, size, color);
    // TR
    tft.drawFastHLine(TFT_WIDTH - size, 0, size, color);
    tft.drawFastVLine(TFT_WIDTH - 1, 0, size, color);
    // BL
    tft.drawFastHLine(0, TFT_HEIGHT - 1, size, color);
    tft.drawFastVLine(0, TFT_HEIGHT - size, size, color);
    // BR
    tft.drawFastHLine(TFT_WIDTH - size, TFT_HEIGHT - 1, size, color);
    tft.drawFastVLine(TFT_WIDTH - 1, TFT_HEIGHT - size, size, color);
}

// Helper: Draw segmented bar
void draw_segmented_bar(int x, int y, int segments, int active, uint16_t color, uint16_t dimColor) {
    for (int i = 0; i < segments; i++) {
        tft.fillRect(x + (i * 11), y, 8, 4, (i < active) ? color : dimColor);
    }
}

bool display_init(void) {
    // Initialize SPI with custom pins for ESP32-C3
    // CS is -1 (hardware tied)
    SPI.begin(PIN_TFT_SCLK, -1, PIN_TFT_MOSI, -1);

    tft.initR(INITR_BLACKTAB); // 1.8" TFT
    tft.setRotation(TFT_ROTATION); // Landscape
    
    displayAvailable = true;
    tft.fillScreen(ST77XX_BLACK);
    
    Serial.println("[Display] ST7735 TFT Initialized");
    return true;
}

void display_update(void) {
    if (!displayAvailable) return;

    // Get current values
    float currentTemp = temperature_get();
    float targetTemp = pid_get_setpoint();
    ActuatorState state = actuators_get_state();
    bool wifiConnected = wifi_is_connected();
    bool alarmActive = thermal_alarm_is_active();
    
    int hour, minute, second;
    scheduler_get_time(&hour, &minute, &second);

    // Color Theme Selection
    uint16_t primaryColor = COLOR_CYAN;
    uint16_t secondaryColor = 0x03EF; // Darker Cyan
    bool isIdle = false;

    if (state.enabled) {
        if (state.peltierMode == PELTIER_HEATING) {
            primaryColor = COLOR_AMBER;
            secondaryColor = 0x8200; // Dark Amber
        } else if (state.peltierMode == PELTIER_COOLING) {
            primaryColor = COLOR_CYAN;
            secondaryColor = 0x03EF;
        } else {
            // Active but Idle
            primaryColor = COLOR_GREY;
            secondaryColor = COLOR_DARK_GREY;
            isIdle = true;
        }
    } else {
        // System disabled
        primaryColor = COLOR_GREY;
        secondaryColor = COLOR_DARK_GREY;
        isIdle = true;
    }

    tft.fillScreen(COLOR_BG);

    // --- Background Grid (Subtle) ---
    if (!isIdle) {
        for (int i = 0; i < TFT_WIDTH; i += 20) tft.drawFastVLine(i, 0, TFT_HEIGHT, 0x0841);
        for (int i = 0; i < TFT_HEIGHT; i += 20) tft.drawFastHLine(0, i, TFT_WIDTH, 0x0841);
    }

    draw_corners(primaryColor);

    // --- Header: Time & WiFi ---
    tft.setTextColor(primaryColor);
    tft.setTextSize(2);
    tft.setCursor(12, 4);
    tft.printf("%02d:%02d", hour, minute);

    // Alarm Icon
    if (alarmActive) {
        tft.fillCircle(80, 10, 4, COLOR_ALERT);
        tft.setTextColor(COLOR_ALERT);
        tft.setTextSize(1);
        tft.setCursor(88, 7);
        tft.print("ALM");
    }

    // WiFi
    tft.setTextColor(primaryColor);
    tft.setTextSize(1);
    tft.setCursor(120, 4);
    tft.print("NET:");
    tft.setCursor(145, 4);
    tft.print(wifiConnected ? "OK" : "!!");

    // --- Main HUD: Temperature ---
    int centerX = 65;
    int centerY = 70;
    
    // Circle outlines
    tft.drawCircle(centerX, centerY, 42, secondaryColor);
    tft.drawCircle(centerX, centerY, 36, secondaryColor);
    
    // Temperature Value
    tft.setTextColor(primaryColor);
    tft.setTextSize(4);
    tft.setCursor(centerX - 35, centerY - 14);
    if (!isnan(currentTemp)) {
        tft.printf("%.1f", currentTemp);
    } else {
        tft.print("--.-");
    }

    tft.setTextSize(1);
    tft.setCursor(centerX - 10, centerY - 28);
    tft.print("THERMAL");
    tft.setCursor(centerX - 10, centerY + 22);
    tft.print("STATUS");

    // --- Target Data Block (Right) ---
    int blockX = 118;
    int blockY = 45;
    tft.drawRect(blockX, blockY, 40, 50, primaryColor);
    tft.drawLine(blockX, blockY + 25, blockX + 39, blockY + 25, primaryColor);
    
    tft.setTextSize(1);
    tft.setCursor(blockX + 4, blockY + 8);
    tft.print("TARGET");
    
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(2);
    tft.setCursor(blockX + 4, blockY + 30);
    tft.printf("%.0f", targetTemp);

    // --- Footer: Mode & Power ---
    tft.setTextColor(isIdle ? COLOR_GREY : primaryColor);
    tft.setTextSize(1);
    tft.setCursor(4, 100);
    tft.print("MODE:");
    tft.setCursor(4, 112);
    tft.setTextSize(2);
    const char* mStr = "OFF";
    if (state.enabled) {
        if (state.peltierMode == PELTIER_HEATING) mStr = "HEAT";
        else if (state.peltierMode == PELTIER_COOLING) mStr = "COOL";
        else mStr = "IDLE";
    }
    tft.print(mStr);

    // Power Bar
    int pwrActive = (state.peltierDuty * 10) / 255;
    if (pwrActive > 10) pwrActive = 10;
    
    tft.setTextSize(1);
    tft.setTextColor(primaryColor);
    tft.setCursor(45, 120);
    tft.print("PWR");
    draw_segmented_bar(65, 118, 8, pwrActive, primaryColor, secondaryColor);
}

void display_message(const char* line1, const char* line2) {
    if (!displayAvailable) return;
    tft.fillScreen(COLOR_BG);
    draw_corners(COLOR_CYAN);
    tft.setTextColor(COLOR_CYAN);
    tft.setTextSize(2);
    tft.setCursor(10, 40);
    tft.print(line1);
    if (line2) {
        tft.setCursor(10, 70);
        tft.print(line2);
    }
}

void display_boot_screen(void) {
    if (!displayAvailable) return;
    tft.fillScreen(COLOR_BG);
    draw_corners(COLOR_AMBER);
    tft.setTextColor(COLOR_AMBER);
    tft.setTextSize(3);
    tft.setCursor(20, 30);
    tft.print("EIGHT");
    tft.setCursor(20, 60);
    tft.print("SLEEP");
    tft.setTextSize(1);
    tft.setCursor(20, 90);
    tft.print("SYSTEM INITIALIZING...");
}

void display_wifi_setup(const char* ssid, const char* ip) {
    if (!displayAvailable) return;
    tft.fillScreen(COLOR_BG);
    draw_corners(COLOR_CYAN);
    tft.setTextColor(COLOR_CYAN);
    tft.setTextSize(1);
    tft.setCursor(10, 10);
    tft.print("NETWORK CONFIGURATION");
    tft.drawFastHLine(0, 22, 160, COLOR_CYAN);
    
    tft.setCursor(10, 40);
    tft.print("SSID: ");
    tft.setTextColor(ST77XX_WHITE);
    tft.print(ssid);
    
    tft.setTextColor(COLOR_CYAN);
    tft.setCursor(10, 60);
    tft.print("IP:   ");
    tft.setTextColor(ST77XX_WHITE);
    tft.print(ip);
}

bool display_is_available(void) {
    return displayAvailable;
}
