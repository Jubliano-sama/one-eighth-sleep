#include "display.h"
#include "config.h"
#include "temperature.h"
#include "actuators.h"
#include "pid.h"
#include "wifi_manager.h"
#include "scheduler.h"
#include "thermal_alarm.h"

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

static Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);
static bool displayAvailable = false;

bool display_init(void) {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);

    if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
        Serial.println("[Display] SSD1306 not found");
        displayAvailable = false;
        return false;
    }

    displayAvailable = true;
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.cp437(true);

    Serial.println("[Display] Initialized");
    return true;
}

void display_update(void) {
    if (!displayAvailable) return;

    display.clearDisplay();

    // Get current values
    float currentTemp = temperature_get();
    float targetTemp = pid_get_setpoint();
    ActuatorState state = actuators_get_state();
    bool wifiConnected = wifi_is_connected();

    // --- Header: Mode and WiFi status ---
    display.setTextSize(1);
    display.setCursor(0, 0);

    const char* modeStr = "OFF";
    if (state.enabled) {
        switch (state.peltierMode) {
            case PELTIER_HEATING: modeStr = "HEAT"; break;
            case PELTIER_COOLING: modeStr = "COOL"; break;
            default: modeStr = "IDLE"; break;
        }
    }
    display.print(modeStr);

    // WiFi indicator on right
    display.setCursor(100, 0);
    if (wifiConnected) {
        display.print("WiFi");
    } else if (wifi_get_state() == WIFI_STATE_AP_MODE) {
        display.print("AP");
    } else {
        display.print("---");
    }

    // --- Main temperature display ---
    display.setTextSize(3);
    display.setCursor(0, 14);

    if (!isnan(currentTemp)) {
        display.printf("%.1f", currentTemp);
        display.setTextSize(1);
        display.print("C");
    } else {
        display.print("--.-");
    }

    // --- Target temperature ---
    display.setTextSize(1);
    display.setCursor(80, 20);
    display.print("Target");
    display.setCursor(80, 30);
    display.printf("%.1f C", targetTemp);

    // --- Status bar at bottom ---
    display.drawLine(0, 44, 127, 44, SSD1306_WHITE);

    display.setCursor(0, 48);
    display.printf("Fan:%s", state.fanOn ? "ON " : "OFF");

    display.setCursor(52, 48);
    display.printf("Pump:%4dRPM", state.pumpRpm);

    // Power bar
    display.setCursor(0, 56);
    display.print("Pwr:");

    int powerWidth = (state.peltierDuty * 50) / 255;
    display.drawRect(28, 56, 52, 8, SSD1306_WHITE);
    if (powerWidth > 0) {
        display.fillRect(29, 57, powerWidth, 6, SSD1306_WHITE);
    }

    // Thermal alarm indicator
    if (thermal_alarm_is_active()) {
        display.setCursor(90, 56);
        display.print("ALARM");
    }

    display.display();
}

void display_message(const char* line1, const char* line2) {
    if (!displayAvailable) return;

    display.clearDisplay();
    display.setTextSize(1);

    display.setCursor(0, 20);
    display.print(line1);

    if (line2) {
        display.setCursor(0, 35);
        display.print(line2);
    }

    display.display();
}

void display_boot_screen(void) {
    if (!displayAvailable) return;

    display.clearDisplay();

    display.setTextSize(2);
    display.setCursor(10, 10);
    display.print("8 Sleep");

    display.setTextSize(1);
    display.setCursor(30, 35);
    display.print("DIY Edition");

    display.setCursor(20, 50);
    display.print("Initializing...");

    display.display();
}

void display_wifi_setup(const char* ssid, const char* ip) {
    if (!displayAvailable) return;

    display.clearDisplay();

    display.setTextSize(1);
    display.setCursor(0, 0);
    display.print("WiFi Setup");

    display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

    display.setCursor(0, 16);
    display.print("Connect to:");

    display.setTextSize(1);
    display.setCursor(0, 28);
    display.print(ssid);

    display.setCursor(0, 42);
    display.print("Then visit:");

    display.setCursor(0, 54);
    display.print(ip);

    display.display();
}

bool display_is_available(void) {
    return displayAvailable;
}
