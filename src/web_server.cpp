#include "web_server.h"
#include "config.h"
#include "temperature.h"
#include "actuators.h"
#include "pid.h"
#include "scheduler.h"
#include "thermal_alarm.h"
#include "custom_profile.h"
#include "wifi_manager.h"
#include "storage.h"
#include "temp_history.h"

#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>

static AsyncWebServer server(HTTP_PORT);
static bool serverRunning = false;

// Operating modes
typedef enum {
    MODE_OFF = 0,
    MODE_ON = 1   // Auto heating/cooling
} OperatingMode;

static OperatingMode currentMode = MODE_OFF;
static unsigned long sessionStartTime = 0;  // For auto-shutoff after 12 hours
static unsigned long lastActivityTime = 0;  // Heartbeat: updated on target change or session start

// Forward declarations
static void setupRoutes(void);
static void handleGetStatus(AsyncWebServerRequest* request);
static void handleSetTarget(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total);
static void handleSetMode(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total);
static void handleGetSchedule(AsyncWebServerRequest* request);
static void handleSetSchedule(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total);
static void handleGetSettings(AsyncWebServerRequest* request);
static void handleSetSettings(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total);
static void handleSetAlarm(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total);
static void handleSetWifi(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total);
static void handleFactoryReset(AsyncWebServerRequest* request);
static void handleGetHistory(AsyncWebServerRequest* request);
static void handleGetProfile(AsyncWebServerRequest* request);
static void handleSetProfile(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total);
static void handleGetProfiles(AsyncWebServerRequest* request);
static void handleSetActiveProfile(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total);

// Embedded HTML page
static const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Eight Sleep DIY</title>
    <style>
        * { box-sizing: border-box; margin: 0; padding: 0; }
        body { font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif; background: #1a1512; color: #eee; min-height: 100vh; }
        .container { max-width: 600px; margin: 0 auto; padding: 20px; }
        h1 { text-align: center; margin-bottom: 30px; color: #f5a623; }
        .card { background: #2d2318; border-radius: 16px; padding: 20px; margin-bottom: 20px; }
        .card h2 { font-size: 14px; color: #a89080; margin-bottom: 15px; text-transform: uppercase; letter-spacing: 1px; }
        .temp-display { text-align: center; padding: 20px 0; }
        .temp-value { font-size: 64px; font-weight: 300; }
        .temp-unit { font-size: 24px; color: #a89080; }
        .temp-target { color: #f5a623; font-size: 18px; margin-top: 10px; }
        .session-info { color: #a89080; font-size: 14px; margin-top: 5px; }
        .system-time { text-align: center; color: #a89080; font-size: 12px; margin-bottom: 10px; }
        .alarm-active { background: #f5a623; color: #1a1512; padding: 10px 15px; border-radius: 8px; text-align: center; margin-bottom: 15px; font-weight: 600; display: none; }
        .power-btn { width: 100%; padding: 20px; border: none; border-radius: 12px; font-size: 20px; cursor: pointer; background: #3d2c1f; color: #fff; transition: all 0.3s; margin-top: 15px; }
        .power-btn.active { background: #f5a623; color: #1a1512; }
        .power-btn:hover { opacity: 0.8; }
        .slider-container { margin: 20px 0; }
        .slider { width: 100%; height: 8px; border-radius: 4px; background: #3d2c1f; outline: none; -webkit-appearance: none; }
        .slider::-webkit-slider-thumb { -webkit-appearance: none; width: 24px; height: 24px; border-radius: 50%; background: #f5a623; cursor: pointer; }
        .status-row { display: flex; justify-content: space-between; padding: 10px 0; border-bottom: 1px solid #3d2c1f; }
        .status-row:last-child { border-bottom: none; }
        .status-label { color: #a89080; }
        .status-value { font-weight: 500; }
        .status-value.on { color: #8bc34a; }
        .status-value.off { color: #ff6b6b; }
        .status-value.warning { color: #ffaa00; }
        .warning-banner { background: #ff4444; color: #fff; padding: 15px; border-radius: 10px; margin-bottom: 20px; text-align: center; display: none; }
        .input-group { margin-bottom: 15px; }
        .input-group label { display: block; color: #a89080; margin-bottom: 5px; font-size: 14px; }
        .input-group input, .input-group select { width: 100%; padding: 12px; border: none; border-radius: 8px; background: #3d2c1f; color: #fff; font-size: 16px; }
        .input-row { display: flex; gap: 10px; }
        .input-row .input-group { flex: 1; }
        .btn { width: 100%; padding: 15px; border: none; border-radius: 10px; font-size: 16px; cursor: pointer; background: #f5a623; color: #1a1512; font-weight: 600; }
        .btn:hover { opacity: 0.9; }
        .btn-danger { background: #ff4444; color: #fff; }
        .btn-small { padding: 10px 15px; width: auto; font-size: 14px; }
        .toggle { position: relative; width: 50px; height: 26px; }
        .toggle input { opacity: 0; width: 0; height: 0; }
        .toggle-slider { position: absolute; cursor: pointer; top: 0; left: 0; right: 0; bottom: 0; background: #3d2c1f; border-radius: 26px; transition: 0.3s; }
        .toggle-slider:before { position: absolute; content: ""; height: 20px; width: 20px; left: 3px; bottom: 3px; background: #fff; border-radius: 50%; transition: 0.3s; }
        .toggle input:checked + .toggle-slider { background: #f5a623; }
        .toggle input:checked + .toggle-slider:before { transform: translateX(24px); }
        .profile-btn { flex: 1; padding: 12px 8px; border: 2px solid #3d2c1f; border-radius: 8px; background: transparent; color: #a89080; cursor: pointer; font-size: 12px; transition: all 0.3s; }
        .profile-btn.active { border-color: #f5a623; color: #f5a623; }
        .profile-btn:hover { border-color: #f5a623; }
        .profile-grid { display: flex; gap: 8px; margin-top: 15px; }
        .time-input { display: flex; gap: 10px; align-items: center; flex-wrap: wrap; }
        .time-input input { width: 60px; text-align: center; }
        .chart-container { position: relative; height: 200px; margin-top: 10px; }
        #tempChart { width: 100%; height: 100%; }
        .chart-legend { display: flex; gap: 20px; justify-content: center; margin-top: 10px; font-size: 12px; }
        .legend-item { display: flex; align-items: center; gap: 5px; }
        .legend-dot { width: 10px; height: 10px; border-radius: 50%; }
        .profile-desc { font-size: 12px; color: #7a6a5a; margin-top: 10px; line-height: 1.4; }
        .profile-editor { display: none; }
        .profile-editor.visible { display: block; }
        .profile-point { display: flex; gap: 10px; align-items: center; margin-bottom: 10px; padding: 10px; background: #3d2c1f; border-radius: 8px; }
        .profile-point input { width: 60px; text-align: center; }
        .profile-point .remove-btn { background: #ff4444; color: white; border: none; border-radius: 4px; padding: 5px 10px; cursor: pointer; font-size: 12px; }
        .profile-point .remove-btn:hover { opacity: 0.8; }
        .add-point-btn { background: transparent; border: 2px dashed #3d2c1f; border-radius: 8px; padding: 10px; width: 100%; color: #a89080; cursor: pointer; margin-bottom: 15px; }
        .add-point-btn:hover { border-color: #f5a623; color: #f5a623; }
        .mode-toggle { display: flex; gap: 10px; margin-bottom: 15px; }
        .mode-toggle button { flex: 1; padding: 10px; border: 2px solid #3d2c1f; border-radius: 8px; background: transparent; color: #a89080; cursor: pointer; }
        .mode-toggle button.active { border-color: #f5a623; color: #f5a623; }
        .profile-preview { height: 120px; background: #1a1512; border-radius: 8px; margin-bottom: 15px; }
        .sleep-times { display: flex; gap: 15px; margin-bottom: 15px; }
        .sleep-times > div { flex: 1; }
        .sleep-times label { display: block; color: #a89080; font-size: 12px; margin-bottom: 5px; }
        .sleep-times .time-inputs { display: flex; gap: 5px; align-items: center; }
        .sleep-times input { width: 50px; text-align: center; }
        .modal-overlay { position: fixed; top: 0; left: 0; right: 0; bottom: 0; background: rgba(0,0,0,0.85); display: flex; align-items: center; justify-content: center; z-index: 1000; }
        .modal { background: #2d2318; border-radius: 16px; width: 90%; max-width: 400px; max-height: 90vh; overflow-y: auto; }
        .modal-header { display: flex; justify-content: space-between; align-items: center; padding: 20px; border-bottom: 1px solid #3d2c1f; }
        .modal-header h2 { margin: 0; color: #f5a623; font-size: 18px; }
        .modal-close { background: none; border: none; color: #a89080; font-size: 28px; cursor: pointer; line-height: 1; }
        .modal-body { padding: 20px; }
        .modal-step { margin-bottom: 20px; padding-bottom: 20px; border-bottom: 1px solid #3d2c1f; }
        .modal-step:last-child { border-bottom: none; margin-bottom: 0; }
        .modal-step h3 { color: #f5a623; font-size: 14px; margin-bottom: 15px; }
        .step-desc { color: #a89080; font-size: 12px; margin-bottom: 10px; }
        .profile-options { display: flex; gap: 10px; margin-bottom: 15px; }
        .profile-option { flex: 1; padding: 15px 10px; border: 2px solid #3d2c1f; border-radius: 12px; background: transparent; color: #a89080; cursor: pointer; text-align: center; }
        .profile-option .icon { font-size: 24px; display: block; margin-bottom: 5px; }
        .profile-option.active { border-color: #f5a623; color: #f5a623; }
        .profile-config { margin-top: 15px; }
        .profile-config label { color: #a89080; font-size: 12px; display: block; margin-bottom: 8px; }
        .profile-summary { background: #1a1512; padding: 12px; border-radius: 8px; font-size: 12px; color: #a89080; line-height: 1.6; }
        .profile-summary a { color: #f5a623; }
        .modal-time-inputs { display: flex; gap: 5px; align-items: center; }
        .modal-time-inputs input { width: 60px; text-align: center; }
        .checkbox-row { display: flex; align-items: center; gap: 10px; cursor: pointer; color: #eee; }
        .checkbox-row input[type="checkbox"] { width: 20px; height: 20px; accent-color: #f5a623; }
        .alarm-config { margin-top: 15px; display: flex; align-items: center; gap: 10px; flex-wrap: wrap; }
        .alarm-config label { color: #a89080; font-size: 12px; }
        .alarm-config input { width: 70px; text-align: center; }
        .modal-footer { padding: 20px; border-top: 1px solid #3d2c1f; display: flex; gap: 10px; }
        .modal-footer .btn { flex: 1; }
        .btn-secondary { background: #3d2c1f; color: #a89080; }
        .session-card { border: 2px solid #f5a623; }
        .edit-profile-link { color: #f5a623; font-size: 12px; text-decoration: underline; cursor: pointer; margin-top: 10px; display: inline-block; }
    </style>
</head>
<body>
    <div class="container">
        <h1>Eight Sleep DIY</h1>

        <div class="warning-banner" id="pumpWarning">Pump Failure Detected - System Disabled</div>

        <div class="card">
            <h2>Temperature Control</h2>
            <div class="system-time" id="systemTime">--:--</div>
            <div class="alarm-active" id="alarmActive">Wake-Up Warming Active</div>
            <div class="temp-display">
                <span class="temp-value" id="currentTemp">--</span>
                <span class="temp-unit">°C</span>
                <div class="temp-target">Target: <span id="targetTemp">--</span>°C</div>
            </div>
            <button class="power-btn" id="powerBtn" onclick="togglePower()">Start Sleep</button>
            <div style="display:flex; gap:10px; margin-top:10px">
                <button class="btn" style="flex:1; background:#3d2c1f; color:#a89080" onclick="openProfileEditorModal()">Profiles</button>
                <button class="btn" style="flex:1; background:#3d2c1f; color:#a89080" onclick="openSettingsModal()">Settings</button>
            </div>
        </div>

        <div class="card session-card" id="sessionCard" style="display:none">
            <h2>Current Session</h2>
            <div class="status-row">
                <span class="status-label">Profile</span>
                <span class="status-value" id="sessionProfile">--</span>
            </div>
            <div class="status-row">
                <span class="status-label">Current Target</span>
                <span class="status-value" id="sessionTarget">--</span>
            </div>
            <div class="status-row" id="sessionWakeRow" style="display:none">
                <span class="status-label">Wake Time</span>
                <span class="status-value" id="sessionWake">--</span>
            </div>
            <div class="status-row" id="sessionAlarmRow" style="display:none">
                <span class="status-label">Wake-Up Warming</span>
                <span class="status-value" id="sessionAlarm">--</span>
            </div>
            <div class="status-row">
                <span class="status-label">Auto-off</span>
                <span class="status-value" id="sessionAutoOff">--</span>
            </div>
            <a class="edit-profile-link" onclick="openProfileEditorModal()">Edit custom profile...</a>
        </div>

        <!-- Profile Editor Modal -->
        <div class="modal-overlay" id="profileEditorModal" style="display:none">
            <div class="modal" style="max-width:500px">
                <div class="modal-header">
                    <h2>Profile Editor</h2>
                    <button class="modal-close" onclick="closeProfileEditorModal()">&times;</button>
                </div>
                <div class="modal-body">
                    <p class="profile-desc">Create up to 12 temperature points. Use hour-based for fixed times, or percentage-based to adapt to your sleep schedule.</p>

                    <div class="input-group" style="margin:15px 0">
                        <label>Select Profile</label>
                        <select id="profileSelect" onchange="loadProfile(this.value)">
                            <option value="0">Profile 1</option>
                            <option value="1">Profile 2</option>
                            <option value="2">Profile 3</option>
                            <option value="3">Profile 4</option>
                            <option value="4">Profile 5</option>
                        </select>
                    </div>

                    <div class="input-group" style="margin-bottom:15px">
                        <label>Profile Name</label>
                        <input type="text" id="profileName" maxlength="15" placeholder="Profile name">
                    </div>

                    <div class="mode-toggle">
                        <button id="modeHour" class="active" onclick="setProfileMode(0)">Hour-based</button>
                        <button id="modePercent" onclick="setProfileMode(1)">Percentage</button>
                    </div>

                    <div class="sleep-times" id="sleepTimes" style="display:none">
                        <div>
                            <label>Bedtime</label>
                            <div class="time-inputs">
                                <input type="number" id="bedtimeHour" min="0" max="23" value="22">
                                <span>:</span>
                                <input type="number" id="bedtimeMin" min="0" max="59" value="0">
                            </div>
                        </div>
                        <div>
                            <label>Wake time</label>
                            <div class="time-inputs">
                                <input type="number" id="wakeHour" min="0" max="23" value="7">
                                <span>:</span>
                                <input type="number" id="wakeMin" min="0" max="59" value="0">
                            </div>
                        </div>
                    </div>

                    <canvas class="profile-preview" id="profilePreview"></canvas>

                    <div id="profilePoints"></div>
                    <button class="add-point-btn" onclick="addProfilePoint()">+ Add Temperature Point</button>
                </div>
                <div class="modal-footer">
                    <button class="btn btn-secondary" onclick="closeProfileEditorModal()">Cancel</button>
                    <button class="btn" onclick="saveProfile(); closeProfileEditorModal()">Save Profile</button>
                </div>
            </div>
        </div>

        <div class="card">
            <h2>System Status</h2>
            <div class="status-row">
                <span class="status-label">Peltier</span>
                <span class="status-value" id="peltierStatus">--</span>
            </div>
            <div class="status-row">
                <span class="status-label">Fan</span>
                <span class="status-value" id="fanStatus">--</span>
            </div>
            <div class="status-row">
                <span class="status-label">Pump</span>
                <span class="status-value" id="pumpStatus">--</span>
            </div>
            <div class="status-row">
                <span class="status-label">WiFi</span>
                <span class="status-value" id="wifiStatus">--</span>
            </div>
        </div>

        <div class="card">
            <h2>Temperature History</h2>
            <div class="chart-container">
                <canvas id="tempChart"></canvas>
            </div>
            <div class="chart-legend">
                <div class="legend-item"><div class="legend-dot" style="background:#f5a623"></div>Actual</div>
                <div class="legend-item"><div class="legend-dot" style="background:#8bc34a"></div>Target</div>
            </div>
        </div>

        <div class="card">
            <h2>WiFi Settings</h2>
            <div class="input-group">
                <label>SSID</label>
                <input type="text" id="wifiSsid" placeholder="Network name">
            </div>
            <div class="input-group">
                <label>Password</label>
                <input type="password" id="wifiPass" placeholder="Password">
            </div>
            <button class="btn" onclick="saveWifi()">Connect</button>
        </div>

        <div class="card">
            <h2>Time Settings</h2>
            <div class="input-group">
                <label>Timezone</label>
                <select id="timezone">
                    <option value="UTC0">UTC</option>
                    <option value="GMT0BST,M3.5.0/1,M10.5.0">UK (GMT/BST)</option>
                    <option value="CET-1CEST,M3.5.0,M10.5.0/3">Central Europe (CET/CEST)</option>
                    <option value="EET-2EEST,M3.5.0/3,M10.5.0/4">Eastern Europe (EET/EEST)</option>
                    <option value="EST5EDT,M3.2.0,M11.1.0">US Eastern (EST/EDT)</option>
                    <option value="CST6CDT,M3.2.0,M11.1.0">US Central (CST/CDT)</option>
                    <option value="MST7MDT,M3.2.0,M11.1.0">US Mountain (MST/MDT)</option>
                    <option value="PST8PDT,M3.2.0,M11.1.0">US Pacific (PST/PDT)</option>
                    <option value="AEST-10AEDT,M10.1.0,M4.1.0/3">Australia Eastern (AEST/AEDT)</option>
                    <option value="JST-9">Japan (JST)</option>
                </select>
            </div>
            <button class="btn" onclick="saveTimezone()">Save Timezone</button>
        </div>

        <div class="card">
            <h2>Advanced</h2>
            <button class="btn btn-danger" onclick="factoryReset()">Factory Reset</button>
        </div>

        <!-- Settings Modal -->
        <div class="modal-overlay" id="settingsModal" style="display:none">
            <div class="modal" style="max-width:500px">
                <div class="modal-header">
                    <h2>Settings</h2>
                    <button class="modal-close" onclick="closeSettingsModal()">&times;</button>
                </div>
                <div class="modal-body">
                    <div class="modal-step">
                        <h3>PID Controller</h3>
                        <div class="input-row">
                            <div class="input-group"><label>Kp</label><input type="number" id="pidKp" step="1" value="50"></div>
                            <div class="input-group"><label>Ki</label><input type="number" id="pidKi" step="0.1" value="0.5"></div>
                            <div class="input-group"><label>Kd</label><input type="number" id="pidKd" step="1" value="10"></div>
                        </div>
                    </div>
                    <div class="modal-step">
                        <h3>Thermal Alarm</h3>
                        <div class="input-row">
                            <div class="input-group"><label>Pre-alarm (min)</label><input type="number" id="settingAlarmPreMin" min="5" max="60" value="20"></div>
                            <div class="input-group"><label>Auto-off (min)</label><input type="number" id="settingAlarmShutoffMin" min="10" max="60" value="30"></div>
                        </div>
                    </div>
                    <div class="modal-step">
                        <h3>Alarm Pin (Buzzer)</h3>
                        <p class="step-desc">Optional GPIO for external buzzer/vibration at wake time</p>
                        <label class="checkbox-row" style="margin-bottom:10px">
                            <input type="checkbox" id="settingAlarmPinEnabled">
                            <span>Enable alarm pin</span>
                        </label>
                        <div class="input-row">
                            <div class="input-group"><label>Duration (sec)</label><input type="number" id="settingAlarmPinDuration" min="5" max="300" value="60"></div>
                            <div class="input-group"><label>Snooze (min)</label><input type="number" id="settingAlarmPinSnooze" min="1" max="30" value="5"></div>
                        </div>
                    </div>
                    <div class="modal-step">
                        <h3>Session</h3>
                        <div class="input-group"><label>Auto-shutoff (hours)</label><input type="number" id="settingAutoShutoffHrs" min="1" max="24" value="12"></div>
                    </div>
                    <div class="modal-step" style="border-bottom:none">
                        <h3>Temperature Limits</h3>
                        <div class="input-row">
                            <div class="input-group"><label>Min (°C)</label><input type="number" id="settingTempMin" min="5" max="20" step="0.5" value="10"></div>
                            <div class="input-group"><label>Max (°C)</label><input type="number" id="settingTempMax" min="25" max="45" step="0.5" value="40"></div>
                        </div>
                    </div>
                </div>
                <div class="modal-footer">
                    <button class="btn btn-secondary" onclick="closeSettingsModal()">Cancel</button>
                    <button class="btn" onclick="saveAllSettings()">Save Settings</button>
                </div>
            </div>
        </div>
    </div>

    <div class="modal-overlay" id="sleepModal" style="display:none">
        <div class="modal">
            <div class="modal-header">
                <h2>Start Sleep Session</h2>
                <button class="modal-close" onclick="closeSleepModal()">&times;</button>
            </div>
            <div class="modal-body">
                <div class="modal-step">
                    <h3>1. Choose Profile</h3>
                    <div class="profile-options">
                        <button class="profile-option active" id="optSteady" onclick="selectSleepProfile('steady')">
                            <span class="icon">🌡️</span>
                            <span>Steady Temp</span>
                        </button>
                        <button class="profile-option" id="optCustom" onclick="selectSleepProfile('custom')">
                            <span class="icon">📈</span>
                            <span>Custom Profile</span>
                        </button>
                    </div>
                    <div id="steadyConfig" class="profile-config">
                        <label>Target Temperature</label>
                        <input type="range" class="slider" id="modalTempSlider" min="15" max="30" step="0.5" value="20">
                        <span id="modalTempValue" style="color:#f5a623;font-size:18px;margin-left:10px">20.0°C</span>
                    </div>
                    <div id="customConfig" class="profile-config" style="display:none">
                        <label>Select Profile</label>
                        <select id="modalProfileSelect" style="margin-bottom:10px;width:100%" onchange="updateProfileSummary()"></select>
                        <div class="profile-summary" id="profileSummary">Loading profile...</div>
                    </div>
                </div>
                <div class="modal-step">
                    <h3>2. Set Wake Time</h3>
                    <p class="step-desc" id="wakeTimeDesc">When do you plan to wake up?</p>
                    <div class="modal-time-inputs">
                        <input type="number" id="modalWakeHour" min="0" max="23" value="7">
                        <span style="color:#a89080">:</span>
                        <input type="number" id="modalWakeMin" min="0" max="59" value="0">
                    </div>
                </div>
                <div class="modal-step">
                    <h3>3. Wake-Up Warming</h3>
                    <label class="checkbox-row">
                        <input type="checkbox" id="modalAlarmEnabled" onchange="toggleModalAlarmConfig()">
                        <span>Enable thermal alarm</span>
                    </label>
                    <div id="modalAlarmConfig" class="alarm-config" style="display:none">
                        <label>Warm to</label>
                        <input type="number" id="modalAlarmTemp" min="18" max="30" step="0.5" value="22">
                        <span style="color:#a89080">°C</span>
                    </div>
                    <p class="step-desc" style="margin-top:10px">Warming starts 20 min before wake time.</p>
                </div>
            </div>
            <div class="modal-footer">
                <button class="btn btn-secondary" onclick="closeSleepModal()">Cancel</button>
                <button class="btn" onclick="startSleepSession()">Start Sleep</button>
            </div>
        </div>
    </div>

    <script>
        const API = '';
        let isOn = false;

        // Modal state
        let sleepModalProfile = 'steady';
        let customProfileData = null;

        // Custom profile state (for editor)
        let customProfile = {
            index: 0,
            name: 'Profile 1',
            mode: 0,  // 0=hour, 1=percent
            bedtimeHour: 22, bedtimeMinute: 0,
            wakeHour: 7, wakeMinute: 0,
            points: []
        };
        let allProfiles = [];  // Cache of all profile names

        async function fetchStatus() {
            try {
                const res = await fetch(API + '/api/status');
                const data = await res.json();

                document.getElementById('currentTemp').textContent = data.temperature.toFixed(1);
                document.getElementById('targetTemp').textContent = data.target.toFixed(1);

                // Pump failure warning
                const warning = document.getElementById('pumpWarning');
                warning.style.display = data.pumpFailed ? 'block' : 'none';

                // Power button state
                isOn = data.mode === 1;
                const btn = document.getElementById('powerBtn');
                btn.textContent = isOn ? 'Stop' : 'Start Sleep';
                btn.classList.toggle('active', isOn);

                // Session card
                const sessionCard = document.getElementById('sessionCard');
                sessionCard.style.display = isOn ? 'block' : 'none';

                if (isOn) {
                    // Profile type
                    const profileEl = document.getElementById('sessionProfile');
                    if (data.profile && data.profile.active) {
                        profileEl.textContent = data.profile.mode === 0 ? 'Hour-based Profile' : 'Percentage-based Profile';
                    } else {
                        profileEl.textContent = 'Steady ' + data.target.toFixed(1) + '°C';
                    }

                    // Current target
                    document.getElementById('sessionTarget').textContent = data.target.toFixed(1) + '°C';

                    // Wake time (if percentage profile)
                    const wakeRow = document.getElementById('sessionWakeRow');
                    if (data.profile && data.profile.active && data.profile.mode === 1) {
                        wakeRow.style.display = 'flex';
                        document.getElementById('sessionWake').textContent =
                            String(data.profile.wakeHour).padStart(2,'0') + ':' +
                            String(data.profile.wakeMinute).padStart(2,'0');
                    } else {
                        wakeRow.style.display = 'none';
                    }

                    // Thermal alarm
                    const alarmRow = document.getElementById('sessionAlarmRow');
                    if (data.alarm && data.alarm.enabled) {
                        alarmRow.style.display = 'flex';
                        document.getElementById('sessionAlarm').textContent =
                            String(data.alarm.hour).padStart(2,'0') + ':' +
                            String(data.alarm.minute).padStart(2,'0') + ' → ' +
                            data.alarm.target.toFixed(1) + '°C';
                    } else {
                        alarmRow.style.display = 'none';
                    }

                    // Auto-off countdown
                    if (data.sessionRemaining > 0) {
                        const hrs = Math.floor(data.sessionRemaining / 60);
                        const mins = data.sessionRemaining % 60;
                        document.getElementById('sessionAutoOff').textContent = hrs + 'h ' + mins + 'm';
                    } else {
                        document.getElementById('sessionAutoOff').textContent = '--';
                    }
                }

                // Peltier status
                const peltierEl = document.getElementById('peltierStatus');
                if (data.peltier.mode === 0) {
                    peltierEl.textContent = 'Off';
                    peltierEl.className = 'status-value off';
                } else {
                    peltierEl.textContent = (data.peltier.mode === 1 ? 'Heating' : 'Cooling') + ' ' + Math.round(data.peltier.duty / 2.55) + '%';
                    peltierEl.className = 'status-value on';
                }

                // Fan/Pump status
                document.getElementById('fanStatus').textContent = data.fan ? 'On' : 'Off';
                document.getElementById('fanStatus').className = 'status-value ' + (data.fan ? 'on' : 'off');

                const pumpEl = document.getElementById('pumpStatus');
                if (data.pumpFailed) {
                    pumpEl.textContent = 'FAILED';
                    pumpEl.className = 'status-value warning';
                } else {
                    pumpEl.textContent = data.pump ? (data.pumpRpm + ' RPM') : 'Off';
                    pumpEl.className = 'status-value ' + (data.pump ? 'on' : 'off');
                }

                document.getElementById('wifiStatus').textContent = data.wifi.connected ? data.wifi.ip : 'AP Mode';

                // System time display
                if (data.time) {
                    const h = String(data.time.hour).padStart(2, '0');
                    const m = String(data.time.minute).padStart(2, '0');
                    document.getElementById('systemTime').textContent = h + ':' + m;
                }

                // Alarm active indicator
                const alarmActiveEl = document.getElementById('alarmActive');
                alarmActiveEl.style.display = (data.alarm && data.alarm.active) ? 'block' : 'none';

                // Timezone
                if (data.timezone) {
                    document.getElementById('timezone').value = data.timezone;
                }
            } catch (e) {
                console.error('Status fetch failed:', e);
            }
        }

        function togglePower() {
            if (isOn) {
                // Stop - immediate action
                fetch(API + '/api/mode', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({ mode: 0 })
                }).then(() => fetchStatus());
            } else {
                // Start - open configuration dialog
                openSleepModal();
            }
        }

        // Modal functions
        let modalSelectedProfileIndex = 0;

        function openSleepModal() {
            sleepModalProfile = 'steady';
            document.getElementById('optSteady').classList.add('active');
            document.getElementById('optCustom').classList.remove('active');
            document.getElementById('steadyConfig').style.display = 'block';
            document.getElementById('customConfig').style.display = 'none';
            updateWakeTimeDesc();

            // Load all profiles for modal selector
            fetch(API + '/api/profiles')
                .then(r => r.json())
                .then(data => {
                    const profiles = data.filter(p => p.index !== undefined);
                    const select = document.getElementById('modalProfileSelect');
                    select.innerHTML = '';
                    profiles.forEach(p => {
                        if (p.pointCount > 0) {  // Only show profiles with points
                            const opt = document.createElement('option');
                            opt.value = p.index;
                            opt.textContent = p.name;
                            if (p.isActive) opt.selected = true;
                            select.appendChild(opt);
                        }
                    });
                    if (select.options.length === 0) {
                        const opt = document.createElement('option');
                        opt.value = '-1';
                        opt.textContent = 'No profiles configured';
                        select.appendChild(opt);
                    }
                    modalSelectedProfileIndex = parseInt(select.value);
                    // Load the selected profile data
                    return fetch(API + '/api/profile?index=' + modalSelectedProfileIndex);
                })
                .then(r => r.json())
                .then(data => {
                    customProfileData = data;
                    updateProfileSummary();
                    updateWakeTimeDesc();
                });

            // Load current alarm settings
            fetch(API + '/api/status')
                .then(r => r.json())
                .then(data => {
                    document.getElementById('modalAlarmEnabled').checked = data.alarm ? data.alarm.enabled : false;
                    document.getElementById('modalAlarmTemp').value = data.alarm ? data.alarm.target : 22;
                    document.getElementById('modalWakeHour').value = data.alarm ? data.alarm.hour : 7;
                    document.getElementById('modalWakeMin').value = data.alarm ? data.alarm.minute : 0;
                    toggleModalAlarmConfig();
                });

            document.getElementById('sleepModal').style.display = 'flex';
        }

        function closeSleepModal() {
            document.getElementById('sleepModal').style.display = 'none';
        }

        function selectSleepProfile(profile) {
            sleepModalProfile = profile;
            document.getElementById('optSteady').classList.toggle('active', profile === 'steady');
            document.getElementById('optCustom').classList.toggle('active', profile === 'custom');
            document.getElementById('steadyConfig').style.display = profile === 'steady' ? 'block' : 'none';
            document.getElementById('customConfig').style.display = profile === 'custom' ? 'block' : 'none';
            updateWakeTimeDesc();
        }

        function updateWakeTimeDesc() {
            const desc = document.getElementById('wakeTimeDesc');
            if (sleepModalProfile === 'custom' && customProfileData && customProfileData.mode === 1) {
                desc.textContent = 'Your profile uses percentage-based timing. This sets your wake time for both the profile and alarm.';
            } else {
                desc.textContent = 'When do you plan to wake up? Used for thermal alarm timing.';
            }
        }

        function updateProfileSummary() {
            const select = document.getElementById('modalProfileSelect');
            const selectedIndex = parseInt(select.value);
            const el = document.getElementById('profileSummary');

            if (selectedIndex < 0) {
                el.innerHTML = '<p>No profiles configured.</p><p><a href="#" onclick="closeSleepModal();showProfileEditor();">Create one now</a></p>';
                return;
            }

            // If selection changed, fetch new profile data
            if (selectedIndex !== modalSelectedProfileIndex) {
                modalSelectedProfileIndex = selectedIndex;
                fetch(API + '/api/profile?index=' + selectedIndex)
                    .then(r => r.json())
                    .then(data => {
                        customProfileData = data;
                        renderProfileSummary();
                        updateWakeTimeDesc();
                    });
            } else {
                renderProfileSummary();
            }
        }

        function renderProfileSummary() {
            const el = document.getElementById('profileSummary');
            if (!customProfileData || !customProfileData.points || customProfileData.points.length === 0) {
                el.innerHTML = '<p>This profile has no temperature points.</p><p><a href="#" onclick="closeSleepModal();showProfileEditor();">Edit profile</a></p>';
                return;
            }

            const modeText = customProfileData.mode === 0 ? 'Hour-based' : 'Percentage-based';
            const pointCount = customProfileData.points.length;
            const temps = customProfileData.points.map(p => p.temp);
            const minT = Math.min(...temps).toFixed(1);
            const maxT = Math.max(...temps).toFixed(1);

            el.innerHTML =
                '<p><strong>Mode:</strong> ' + modeText + '</p>' +
                '<p><strong>Points:</strong> ' + pointCount + ' temperature points</p>' +
                '<p><strong>Range:</strong> ' + minT + '°C - ' + maxT + '°C</p>';
        }

        function toggleModalAlarmConfig() {
            const enabled = document.getElementById('modalAlarmEnabled').checked;
            document.getElementById('modalAlarmConfig').style.display = enabled ? 'flex' : 'none';
        }

        async function startSleepSession() {
            // 1. Set profile/temperature
            if (sleepModalProfile === 'steady') {
                const temp = parseFloat(document.getElementById('modalTempSlider').value);
                await fetch(API + '/api/target', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({ target: temp })
                });
                // Disable custom profile
                if (customProfileData && customProfileData.index !== undefined) {
                    await fetch(API + '/api/profile', {
                        method: 'POST',
                        headers: { 'Content-Type': 'application/json' },
                        body: JSON.stringify({ ...customProfileData, enabled: false })
                    });
                }
            } else {
                // Enable selected custom profile with wake time update if percentage mode
                const selectedIndex = parseInt(document.getElementById('modalProfileSelect').value);
                if (selectedIndex < 0) {
                    alert('Please create a profile first');
                    return;
                }

                const profileUpdate = { ...customProfileData, enabled: true, setActive: true };
                if (customProfileData && customProfileData.mode === 1) {
                    profileUpdate.wakeHour = parseInt(document.getElementById('modalWakeHour').value);
                    profileUpdate.wakeMinute = parseInt(document.getElementById('modalWakeMin').value);
                }
                await fetch(API + '/api/profile', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify(profileUpdate)
                });
            }

            // 2. Set thermal alarm
            const alarmEnabled = document.getElementById('modalAlarmEnabled').checked;
            const alarmHour = parseInt(document.getElementById('modalWakeHour').value);
            const alarmMin = parseInt(document.getElementById('modalWakeMin').value);
            const alarmTemp = parseFloat(document.getElementById('modalAlarmTemp').value);

            await fetch(API + '/api/alarm', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({
                    enabled: alarmEnabled,
                    hour: alarmHour,
                    minute: alarmMin,
                    target: alarmTemp
                })
            });

            // 3. Start the system
            await fetch(API + '/api/mode', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ mode: 1 })
            });

            closeSleepModal();
            fetchStatus();
        }

        // Modal slider event
        document.getElementById('modalTempSlider').addEventListener('input', (e) => {
            document.getElementById('modalTempValue').textContent = parseFloat(e.target.value).toFixed(1) + '°C';
        });

        // Profile Editor Modal functions
        function openProfileEditorModal() {
            document.getElementById('profileEditorModal').style.display = 'flex';
            fetchProfile();
            setTimeout(() => drawProfilePreview(), 100);
        }

        function closeProfileEditorModal() {
            document.getElementById('profileEditorModal').style.display = 'none';
        }

        // Compatibility wrapper
        function showProfileEditor() {
            openProfileEditorModal();
        }

        function setProfileMode(mode) {
            customProfile.mode = mode;
            document.getElementById('modeHour').classList.toggle('active', mode === 0);
            document.getElementById('modePercent').classList.toggle('active', mode === 1);
            document.getElementById('sleepTimes').style.display = mode === 1 ? 'flex' : 'none';
            renderProfilePoints();
            drawProfilePreview();
        }

        function addProfilePoint() {
            if (customProfile.points.length >= 12) {
                alert('Maximum 12 points allowed');
                return;
            }
            const defaultTime = customProfile.mode === 0 ? 22 : 0;
            customProfile.points.push({ time: defaultTime, temp: 20 });
            renderProfilePoints();
            drawProfilePreview();
        }

        function removeProfilePoint(index) {
            customProfile.points.splice(index, 1);
            renderProfilePoints();
            drawProfilePreview();
        }

        function updateProfilePoint(index, field, value) {
            customProfile.points[index][field] = parseFloat(value);
            drawProfilePreview();
        }

        function renderProfilePoints() {
            const container = document.getElementById('profilePoints');
            container.innerHTML = '';

            customProfile.points.forEach((pt, i) => {
                const div = document.createElement('div');
                div.className = 'profile-point';

                const timeLabel = customProfile.mode === 0 ? 'Hour' : '%';
                const timeMax = customProfile.mode === 0 ? 23 : 100;

                div.innerHTML = `
                    <span style="color:#a89080;width:30px">#${i+1}</span>
                    <span style="color:#a89080">${timeLabel}:</span>
                    <input type="number" min="0" max="${timeMax}" value="${pt.time}" onchange="updateProfilePoint(${i},'time',this.value)">
                    <span style="color:#a89080">Temp:</span>
                    <input type="number" min="15" max="30" step="0.5" value="${pt.temp}" onchange="updateProfilePoint(${i},'temp',this.value)">
                    <span style="color:#a89080">°C</span>
                    <button class="remove-btn" onclick="removeProfilePoint(${i})">×</button>
                `;
                container.appendChild(div);
            });
        }

        function drawProfilePreview() {
            const canvas = document.getElementById('profilePreview');
            const ctx = canvas.getContext('2d');
            const rect = canvas.getBoundingClientRect();
            canvas.width = rect.width * 2;
            canvas.height = rect.height * 2;
            ctx.scale(2, 2);

            const w = rect.width, h = rect.height;
            const padding = { top: 15, right: 10, bottom: 20, left: 35 };
            const chartW = w - padding.left - padding.right;
            const chartH = h - padding.top - padding.bottom;

            ctx.clearRect(0, 0, w, h);

            if (customProfile.points.length < 2) {
                ctx.fillStyle = '#a89080';
                ctx.font = '12px sans-serif';
                ctx.textAlign = 'center';
                ctx.fillText('Add at least 2 points to preview', w/2, h/2);
                return;
            }

            // Sort points by time
            const sorted = [...customProfile.points].sort((a, b) => a.time - b.time);

            // Calculate min/max for Y axis
            const temps = sorted.map(p => p.temp);
            let minY = Math.min(...temps) - 1;
            let maxY = Math.max(...temps) + 1;
            if (maxY - minY < 4) { minY -= 1; maxY += 1; }

            // X axis range
            const minX = customProfile.mode === 0 ? 0 : 0;
            const maxX = customProfile.mode === 0 ? 24 : 100;

            // Grid
            ctx.strokeStyle = '#3d2c1f';
            ctx.lineWidth = 1;
            for (let i = 0; i <= 4; i++) {
                const y = padding.top + (chartH * i / 4);
                ctx.beginPath();
                ctx.moveTo(padding.left, y);
                ctx.lineTo(w - padding.right, y);
                ctx.stroke();
            }

            // Y labels
            ctx.fillStyle = '#a89080';
            ctx.font = '10px sans-serif';
            ctx.textAlign = 'right';
            for (let i = 0; i <= 4; i++) {
                const val = maxY - (maxY - minY) * i / 4;
                const y = padding.top + (chartH * i / 4);
                ctx.fillText(val.toFixed(0) + '°', padding.left - 5, y + 3);
            }

            // X labels
            ctx.textAlign = 'center';
            const xLabel = customProfile.mode === 0 ? 'Hour' : '% of night';
            ctx.fillText(xLabel, w/2, h - 3);

            // Draw curve
            ctx.strokeStyle = '#f5a623';
            ctx.lineWidth = 2;
            ctx.beginPath();
            sorted.forEach((pt, i) => {
                const x = padding.left + ((pt.time - minX) / (maxX - minX)) * chartW;
                const y = padding.top + ((maxY - pt.temp) / (maxY - minY)) * chartH;
                if (i === 0) ctx.moveTo(x, y);
                else ctx.lineTo(x, y);
            });
            ctx.stroke();

            // Draw points
            ctx.fillStyle = '#f5a623';
            sorted.forEach(pt => {
                const x = padding.left + ((pt.time - minX) / (maxX - minX)) * chartW;
                const y = padding.top + ((maxY - pt.temp) / (maxY - minY)) * chartH;
                ctx.beginPath();
                ctx.arc(x, y, 4, 0, Math.PI * 2);
                ctx.fill();
            });
        }

        async function fetchProfiles() {
            try {
                const res = await fetch(API + '/api/profiles');
                const data = await res.json();
                allProfiles = data.filter(p => p.index !== undefined);

                // Update profile selector dropdown
                const select = document.getElementById('profileSelect');
                select.innerHTML = '';
                allProfiles.forEach(p => {
                    const opt = document.createElement('option');
                    opt.value = p.index;
                    opt.textContent = p.name + (p.pointCount > 0 ? ' (' + p.pointCount + ' pts)' : ' (empty)');
                    select.appendChild(opt);
                });
            } catch (e) {
                console.error('Profiles fetch failed:', e);
            }
        }

        async function loadProfile(index) {
            try {
                const res = await fetch(API + '/api/profile?index=' + index);
                const data = await res.json();

                customProfile.index = data.index || 0;
                customProfile.name = data.name || 'Profile ' + (data.index + 1);
                customProfile.mode = data.mode || 0;
                customProfile.bedtimeHour = data.bedtimeHour || 22;
                customProfile.bedtimeMinute = data.bedtimeMinute || 0;
                customProfile.wakeHour = data.wakeHour || 7;
                customProfile.wakeMinute = data.wakeMinute || 0;
                customProfile.points = (data.points || []).map(p => ({ time: p.time, temp: p.temp }));

                document.getElementById('profileSelect').value = customProfile.index;
                document.getElementById('profileName').value = customProfile.name;
                document.getElementById('bedtimeHour').value = customProfile.bedtimeHour;
                document.getElementById('bedtimeMin').value = customProfile.bedtimeMinute;
                document.getElementById('wakeHour').value = customProfile.wakeHour;
                document.getElementById('wakeMin').value = customProfile.wakeMinute;

                setProfileMode(customProfile.mode);
            } catch (e) {
                console.error('Profile fetch failed:', e);
            }
        }

        async function fetchProfile() {
            await fetchProfiles();
            await loadProfile(0);
        }

        async function saveProfile() {
            customProfile.name = document.getElementById('profileName').value || ('Profile ' + (customProfile.index + 1));
            customProfile.bedtimeHour = parseInt(document.getElementById('bedtimeHour').value);
            customProfile.bedtimeMinute = parseInt(document.getElementById('bedtimeMin').value);
            customProfile.wakeHour = parseInt(document.getElementById('wakeHour').value);
            customProfile.wakeMinute = parseInt(document.getElementById('wakeMin').value);

            await fetch(API + '/api/profile', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({
                    index: customProfile.index,
                    name: customProfile.name,
                    enabled: true,
                    mode: customProfile.mode,
                    bedtimeHour: customProfile.bedtimeHour,
                    bedtimeMinute: customProfile.bedtimeMinute,
                    wakeHour: customProfile.wakeHour,
                    wakeMinute: customProfile.wakeMinute,
                    points: customProfile.points
                })
            });

            // Refresh profiles list to update dropdown
            await fetchProfiles();
            alert('Profile "' + customProfile.name + '" saved!');
        }

        async function saveWifi() {
            await fetch(API + '/api/wifi', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({
                    ssid: document.getElementById('wifiSsid').value,
                    password: document.getElementById('wifiPass').value
                })
            });
            alert('WiFi credentials saved. Device will restart...');
        }

        async function factoryReset() {
            if (confirm('This will erase all settings. Continue?')) {
                await fetch(API + '/api/reset', { method: 'POST' });
                alert('Factory reset complete. Device will restart...');
            }
        }

        async function saveTimezone() {
            const tz = document.getElementById('timezone').value;
            await fetch(API + '/api/settings', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ timezone: tz })
            });
            alert('Timezone saved!');
        }

        async function savePid() {
            await fetch(API + '/api/settings', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({
                    pid: {
                        kp: parseFloat(document.getElementById('pidKp').value),
                        ki: parseFloat(document.getElementById('pidKi').value),
                        kd: parseFloat(document.getElementById('pidKd').value)
                    }
                })
            });
            alert('PID settings saved!');
        }

        async function fetchSettings() {
            try {
                const res = await fetch(API + '/api/settings');
                const data = await res.json();
                if (data.pid) {
                    document.getElementById('pidKp').value = data.pid.kp;
                    document.getElementById('pidKi').value = data.pid.ki;
                    document.getElementById('pidKd').value = data.pid.kd;
                }
                if (data.timezone) {
                    document.getElementById('timezone').value = data.timezone;
                }
                if (data.alarm) {
                    document.getElementById('settingAlarmPreMin').value = data.alarm.preMinutes || 20;
                    document.getElementById('settingAlarmShutoffMin').value = data.alarm.shutoffMinutes || 30;
                    document.getElementById('settingAlarmPinEnabled').checked = data.alarm.pinEnabled || false;
                    document.getElementById('settingAlarmPinDuration').value = data.alarm.pinDuration || 60;
                    document.getElementById('settingAlarmPinSnooze').value = data.alarm.pinSnooze || 5;
                }
                if (data.session) {
                    document.getElementById('settingAutoShutoffHrs').value = data.session.autoShutoffHours || 12;
                }
                if (data.tempLimits) {
                    document.getElementById('settingTempMin').value = data.tempLimits.min || 10;
                    document.getElementById('settingTempMax').value = data.tempLimits.max || 40;
                }
            } catch (e) {
                console.error('Settings fetch failed:', e);
            }
        }

        // Settings modal functions
        function openSettingsModal() {
            fetchSettings();
            document.getElementById('settingsModal').style.display = 'flex';
        }

        function closeSettingsModal() {
            document.getElementById('settingsModal').style.display = 'none';
        }

        async function saveAllSettings() {
            await fetch(API + '/api/settings', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({
                    pid: {
                        kp: parseFloat(document.getElementById('pidKp').value),
                        ki: parseFloat(document.getElementById('pidKi').value),
                        kd: parseFloat(document.getElementById('pidKd').value)
                    },
                    alarm: {
                        preMinutes: parseInt(document.getElementById('settingAlarmPreMin').value),
                        shutoffMinutes: parseInt(document.getElementById('settingAlarmShutoffMin').value),
                        pinEnabled: document.getElementById('settingAlarmPinEnabled').checked,
                        pinDuration: parseInt(document.getElementById('settingAlarmPinDuration').value),
                        pinSnooze: parseInt(document.getElementById('settingAlarmPinSnooze').value)
                    },
                    session: {
                        autoShutoffHours: parseInt(document.getElementById('settingAutoShutoffHrs').value)
                    },
                    tempLimits: {
                        min: parseFloat(document.getElementById('settingTempMin').value),
                        max: parseFloat(document.getElementById('settingTempMax').value)
                    }
                })
            });
            closeSettingsModal();
            alert('Settings saved!');
        }

        // Temperature chart
        let chartData = { temps: [], targets: [] };

        function drawChart() {
            const canvas = document.getElementById('tempChart');
            const ctx = canvas.getContext('2d');
            const rect = canvas.getBoundingClientRect();
            canvas.width = rect.width * 2;
            canvas.height = rect.height * 2;
            ctx.scale(2, 2);

            const w = rect.width, h = rect.height;
            const padding = { top: 20, right: 10, bottom: 25, left: 40 };
            const chartW = w - padding.left - padding.right;
            const chartH = h - padding.top - padding.bottom;

            ctx.clearRect(0, 0, w, h);

            if (chartData.temps.length < 2) {
                ctx.fillStyle = '#888';
                ctx.font = '14px sans-serif';
                ctx.textAlign = 'center';
                ctx.fillText('Collecting data...', w/2, h/2);
                return;
            }

            const allVals = [...chartData.temps, ...chartData.targets].filter(v => !isNaN(v));
            if (allVals.length === 0) {
                ctx.fillStyle = '#888';
                ctx.font = '14px sans-serif';
                ctx.textAlign = 'center';
                ctx.fillText('No valid data...', w/2, h/2);
                return;
            }
            let minY = Math.min(...allVals) - 1;
            let maxY = Math.max(...allVals) + 1;
            if (maxY - minY < 5) { minY -= 2; maxY += 2; }

            ctx.strokeStyle = '#3d2c1f';
            ctx.lineWidth = 1;
            for (let i = 0; i <= 4; i++) {
                const y = padding.top + (chartH * i / 4);
                ctx.beginPath();
                ctx.moveTo(padding.left, y);
                ctx.lineTo(w - padding.right, y);
                ctx.stroke();
            }

            ctx.fillStyle = '#888';
            ctx.font = '11px sans-serif';
            ctx.textAlign = 'right';
            for (let i = 0; i <= 4; i++) {
                const val = maxY - (maxY - minY) * i / 4;
                const y = padding.top + (chartH * i / 4);
                ctx.fillText(val.toFixed(1), padding.left - 5, y + 4);
            }

            ctx.textAlign = 'center';
            ctx.fillText('Temperature History', w/2, h - 5);

            function drawLine(data, color) {
                ctx.strokeStyle = color;
                ctx.lineWidth = 2;
                ctx.beginPath();
                data.forEach((val, i) => {
                    if (isNaN(val)) return;
                    const x = padding.left + (i / (data.length - 1)) * chartW;
                    const y = padding.top + ((maxY - val) / (maxY - minY)) * chartH;
                    if (i === 0 || isNaN(data[i-1])) ctx.moveTo(x, y);
                    else ctx.lineTo(x, y);
                });
                ctx.stroke();
            }

            drawLine(chartData.targets, '#8bc34a');
            drawLine(chartData.temps, '#f5a623');
        }

        async function fetchHistory() {
            try {
                const res = await fetch(API + '/api/history');
                const data = await res.json();
                chartData.temps = data.map(d => d.t);
                chartData.targets = data.map(d => d.g);
                drawChart();
            } catch (e) { console.error('History fetch failed:', e); }
        }

        fetchStatus();
        fetchHistory();
        fetchSettings();
        setInterval(fetchStatus, 2000);
        setInterval(fetchHistory, 60000);
        window.addEventListener('resize', drawChart);
    </script>
</body>
</html>
)rawliteral";

void web_server_init(void) {
    setupRoutes();
    Serial.println("[WebServer] Initialized");
}

void web_server_start(void) {
    if (!serverRunning) {
        server.begin();
        serverRunning = true;
        Serial.println("[WebServer] Started");
    }
}

void web_server_stop(void) {
    if (serverRunning) {
        server.end();
        serverRunning = false;
        Serial.println("[WebServer] Stopped");
    }
}

bool web_server_is_running(void) {
    return serverRunning;
}

static void setupRoutes(void) {
    // Serve main page
    server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->send(200, "text/html", index_html);
    });

    // API: Get status
    server.on("/api/status", HTTP_GET, handleGetStatus);

    // API: Set target temperature
    server.on("/api/target", HTTP_POST, [](AsyncWebServerRequest* request) {},
        NULL, handleSetTarget);

    // API: Set mode
    server.on("/api/mode", HTTP_POST, [](AsyncWebServerRequest* request) {},
        NULL, handleSetMode);

    // API: Get schedule
    server.on("/api/schedule", HTTP_GET, handleGetSchedule);

    // API: Set schedule
    server.on("/api/schedule", HTTP_POST, [](AsyncWebServerRequest* request) {},
        NULL, handleSetSchedule);

    // API: Get settings
    server.on("/api/settings", HTTP_GET, handleGetSettings);

    // API: Set settings
    server.on("/api/settings", HTTP_POST, [](AsyncWebServerRequest* request) {},
        NULL, handleSetSettings);

    // API: Set alarm
    server.on("/api/alarm", HTTP_POST, [](AsyncWebServerRequest* request) {},
        NULL, handleSetAlarm);

    // API: Set WiFi
    server.on("/api/wifi", HTTP_POST, [](AsyncWebServerRequest* request) {},
        NULL, handleSetWifi);

    // API: Factory reset
    server.on("/api/reset", HTTP_POST, handleFactoryReset);

    // API: Get temperature history
    server.on("/api/history", HTTP_GET, handleGetHistory);

    // API: Get custom profile
    server.on("/api/profile", HTTP_GET, handleGetProfile);

    // API: Set custom profile
    server.on("/api/profile", HTTP_POST, [](AsyncWebServerRequest* request) {},
        NULL, handleSetProfile);

    // API: Get all profiles
    server.on("/api/profiles", HTTP_GET, handleGetProfiles);

    // API: Set active profile
    server.on("/api/profiles/active", HTTP_POST, [](AsyncWebServerRequest* request) {},
        NULL, handleSetActiveProfile);

    // 404 handler
    server.onNotFound([](AsyncWebServerRequest* request) {
        request->send(404, "application/json", "{\"error\":\"Not found\"}");
    });
}

static void handleGetStatus(AsyncWebServerRequest* request) {
    JsonDocument doc;

    doc["temperature"] = temperature_get();
    doc["target"] = pid_get_setpoint();
    doc["mode"] = (int)currentMode;

    ActuatorState state = actuators_get_state();
    doc["peltier"]["mode"] = (int)state.peltierMode;
    doc["peltier"]["duty"] = state.peltierDuty;
    doc["fan"] = state.fanOn;
    doc["pump"] = state.pumpOn;
    doc["pumpRpm"] = state.pumpRpm;
    doc["pumpFailed"] = state.pumpFailed;
    doc["enabled"] = state.enabled;

    // Session time remaining (for auto-shutoff display)
    if (sessionStartTime > 0 && currentMode == MODE_ON) {
        unsigned long elapsed = millis() - sessionStartTime;
        if (elapsed < AUTO_SHUTOFF_MS) {
            doc["sessionRemaining"] = (AUTO_SHUTOFF_MS - elapsed) / 60000;  // Minutes
        } else {
            doc["sessionRemaining"] = 0;
        }
    } else {
        doc["sessionRemaining"] = -1;  // Not active
    }

    doc["wifi"]["connected"] = wifi_is_connected();
    doc["wifi"]["ip"] = wifi_get_ip();
    doc["wifi"]["rssi"] = wifi_get_rssi();

    ThermalAlarmConfig alarm;
    thermal_alarm_get(&alarm);
    doc["alarm"]["enabled"] = alarm.enabled;
    doc["alarm"]["hour"] = alarm.hour;
    doc["alarm"]["minute"] = alarm.minute;
    doc["alarm"]["target"] = alarm.targetTemp;
    doc["alarm"]["active"] = thermal_alarm_is_active();

    // Current time
    int hour, minute, second;
    scheduler_get_time(&hour, &minute, &second);
    doc["time"]["hour"] = hour;
    doc["time"]["minute"] = minute;

    // Timezone
    char tz[64];
    scheduler_get_timezone(tz, sizeof(tz));
    doc["timezone"] = tz;

    // Custom profile status (active profile)
    uint8_t activeIdx = custom_profile_get_active();
    CustomProfile profile;
    custom_profile_get(&profile, activeIdx);
    doc["profile"]["active"] = custom_profile_is_active();
    doc["profile"]["index"] = activeIdx;
    doc["profile"]["name"] = profile.name;
    doc["profile"]["mode"] = (int)profile.mode;
    doc["profile"]["wakeHour"] = profile.wakeHour;
    doc["profile"]["wakeMinute"] = profile.wakeMinute;
    doc["profile"]["progress"] = custom_profile_get_progress();

    String response;
    serializeJson(doc, response);
    request->send(200, "application/json", response);
}

static void handleSetTarget(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
    (void)index; (void)total;  // Unused
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, data, len);

    if (err) {
        request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
        return;
    }

    if (doc["target"].is<float>()) {
        float target = doc["target"];
        pid_set_setpoint(target);
        storage_set_target_temp(target);
        lastActivityTime = millis();  // Ping: reset auto-shutoff timer
        Serial.println("[WebServer] Target changed - activity ping recorded");
        request->send(200, "application/json", "{\"success\":true}");
    } else {
        request->send(400, "application/json", "{\"error\":\"Missing target\"}");
    }
}

static void handleSetMode(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
    (void)index; (void)total;  // Unused
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, data, len);

    if (err) {
        request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
        return;
    }

    if (doc["mode"].is<int>()) {
        OperatingMode newMode = (OperatingMode)(int)doc["mode"];

        // Track session start for auto-shutoff
        if (newMode == MODE_ON && currentMode == MODE_OFF) {
            sessionStartTime = millis();
            lastActivityTime = millis();  // Ping: starting session counts as activity
            Serial.println("[WebServer] Session started - 12h auto-shutoff active");
        } else if (newMode == MODE_OFF) {
            // Stopping session = IMMEDIATE shutoff (no lingering heat)
            sessionStartTime = 0;
            lastActivityTime = 0;  // Clear activity to prevent restart
            actuators_enable(false);
            pid_enable(false);
            Serial.println("[WebServer] Session stopped - heating disabled immediately");
        }

        currentMode = newMode;
        storage_set_mode((uint8_t)currentMode);

        if (currentMode == MODE_OFF) {
            actuators_enable(false);
            pid_enable(false);
        } else {
            actuators_enable(true);
            pid_enable(true);
        }

        request->send(200, "application/json", "{\"success\":true}");
    } else {
        request->send(400, "application/json", "{\"error\":\"Missing mode\"}");
    }
}

static void handleGetSchedule(AsyncWebServerRequest* request) {
    JsonDocument doc;
    JsonArray arr = doc.to<JsonArray>();

    size_t count = scheduler_get_entry_count();
    for (size_t i = 0; i < count; i++) {
        ScheduleEntry entry;
        if (scheduler_get_entry(i, &entry)) {
            JsonObject obj = arr.add<JsonObject>();
            obj["enabled"] = entry.enabled;
            obj["days"] = entry.dayMask;
            obj["hour"] = entry.hour;
            obj["minute"] = entry.minute;
            obj["target"] = entry.targetTemp;
            obj["transition"] = (int)entry.transition;
            obj["ramp"] = entry.rampMinutes;
        }
    }

    String response;
    serializeJson(doc, response);
    request->send(200, "application/json", response);
}

static void handleSetSchedule(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
    (void)index; (void)total;  // Unused
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, data, len);

    if (err) {
        request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
        return;
    }

    scheduler_clear_all();

    JsonArray arr = doc.as<JsonArray>();
    for (JsonObject obj : arr) {
        ScheduleEntry entry;
        entry.enabled = obj["enabled"] | false;
        entry.dayMask = obj["days"] | 0;
        entry.hour = obj["hour"] | 0;
        entry.minute = obj["minute"] | 0;
        entry.targetTemp = obj["target"] | TEMP_DEFAULT_TARGET;
        entry.transition = (TransitionMode)(obj["transition"] | 0);
        entry.rampMinutes = obj["ramp"] | 0;
        scheduler_add_entry(&entry);
    }

    request->send(200, "application/json", "{\"success\":true}");
}

static void handleGetSettings(AsyncWebServerRequest* request) {
    JsonDocument doc;

    float kp, ki, kd;
    pid_get_gains(&kp, &ki, &kd);
    doc["pid"]["kp"] = kp;
    doc["pid"]["ki"] = ki;
    doc["pid"]["kd"] = kd;

    doc["tempMin"] = TEMP_MIN;
    doc["tempMax"] = TEMP_MAX;

    // Timezone
    char tz[64];
    scheduler_get_timezone(tz, sizeof(tz));
    doc["timezone"] = tz;

    String response;
    serializeJson(doc, response);
    request->send(200, "application/json", response);
}

static void handleSetSettings(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
    (void)index; (void)total;  // Unused
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, data, len);

    if (err) {
        request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
        return;
    }

    if (doc["pid"].is<JsonObject>()) {
        float kp = doc["pid"]["kp"] | PID_KP;
        float ki = doc["pid"]["ki"] | PID_KI;
        float kd = doc["pid"]["kd"] | PID_KD;
        pid_set_gains(kp, ki, kd);
        storage_set_pid_gains(kp, ki, kd);
    }

    if (doc["timezone"].is<const char*>()) {
        scheduler_set_timezone(doc["timezone"]);
    }

    request->send(200, "application/json", "{\"success\":true}");
}

static void handleSetAlarm(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
    (void)index; (void)total;  // Unused
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, data, len);

    if (err) {
        request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
        return;
    }

    ThermalAlarmConfig config;
    thermal_alarm_get(&config);

    if (doc["enabled"].is<bool>()) config.enabled = doc["enabled"];
    if (doc["hour"].is<int>()) config.hour = doc["hour"];
    if (doc["minute"].is<int>()) config.minute = doc["minute"];
    if (doc["target"].is<float>()) config.targetTemp = doc["target"];

    thermal_alarm_set(&config);

    request->send(200, "application/json", "{\"success\":true}");
}

static void handleSetWifi(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
    (void)index; (void)total;  // Unused
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, data, len);

    if (err) {
        request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
        return;
    }

    const char* ssid = doc["ssid"];
    const char* password = doc["password"];

    if (ssid && strlen(ssid) > 0) {
        wifi_set_credentials(ssid, password ? password : "");
        request->send(200, "application/json", "{\"success\":true}");

        // Restart to apply new credentials
        delay(1000);
        ESP.restart();
    } else {
        request->send(400, "application/json", "{\"error\":\"Missing SSID\"}");
    }
}

static void handleFactoryReset(AsyncWebServerRequest* request) {
    request->send(200, "application/json", "{\"success\":true}");

    storage_factory_reset();

    delay(1000);
    ESP.restart();
}

static void handleGetHistory(AsyncWebServerRequest* request) {
    size_t count = temp_history_get_count();

    // Build compact JSON array: [{t:temp,g:target}, ...]
    String response = "[";
    TempHistoryEntry entry;

    for (size_t i = 0; i < count; i++) {
        if (temp_history_get_entry(i, &entry)) {
            if (i > 0) response += ",";
            response += "{\"t\":";
            if (isnan(entry.temperature)) {
                response += "null";
            } else {
                response += String(entry.temperature, 1);
            }
            response += ",\"g\":";
            response += String(entry.target, 1);
            response += "}";
        }
    }

    response += "]";
    request->send(200, "application/json", response);
}

static void handleGetProfile(AsyncWebServerRequest* request) {
    JsonDocument doc;

    // Check for index parameter
    uint8_t profileIndex = custom_profile_get_active();
    if (request->hasParam("index")) {
        profileIndex = request->getParam("index")->value().toInt();
        if (profileIndex >= MAX_PROFILES) profileIndex = 0;
    }

    CustomProfile profile;
    custom_profile_get(&profile, profileIndex);

    doc["index"] = profileIndex;
    doc["name"] = profile.name;
    doc["enabled"] = profile.enabled;
    doc["mode"] = (int)profile.mode;
    doc["bedtimeHour"] = profile.bedtimeHour;
    doc["bedtimeMinute"] = profile.bedtimeMinute;
    doc["wakeHour"] = profile.wakeHour;
    doc["wakeMinute"] = profile.wakeMinute;
    doc["isActive"] = (profileIndex == custom_profile_get_active()) && custom_profile_is_active();
    doc["progress"] = (profileIndex == custom_profile_get_active()) ? custom_profile_get_progress() : -1.0f;
    doc["currentTarget"] = (profileIndex == custom_profile_get_active()) ? custom_profile_get_target() : NAN;

    JsonArray points = doc["points"].to<JsonArray>();
    for (uint8_t i = 0; i < profile.pointCount; i++) {
        JsonObject pt = points.add<JsonObject>();
        pt["time"] = profile.points[i].timeValue;
        pt["temp"] = profile.points[i].targetTemp;
    }

    String response;
    serializeJson(doc, response);
    request->send(200, "application/json", response);
}

static void handleSetProfile(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
    (void)index; (void)total;
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, data, len);

    if (err) {
        request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
        return;
    }

    // Get profile index (default to active profile)
    uint8_t profileIndex = doc["index"] | custom_profile_get_active();
    if (profileIndex >= MAX_PROFILES) profileIndex = 0;

    CustomProfile profile;

    // If name is provided, copy it; otherwise use existing or default
    if (doc["name"].is<const char*>()) {
        strncpy(profile.name, doc["name"], PROFILE_NAME_LEN - 1);
        profile.name[PROFILE_NAME_LEN - 1] = '\0';
    } else {
        // Get existing name
        CustomProfile existing;
        custom_profile_get(&existing, profileIndex);
        strncpy(profile.name, existing.name, PROFILE_NAME_LEN);
    }

    profile.enabled = doc["enabled"] | false;
    profile.mode = (ProfileMode)(doc["mode"] | 0);
    profile.bedtimeHour = doc["bedtimeHour"] | 22;
    profile.bedtimeMinute = doc["bedtimeMinute"] | 0;
    profile.wakeHour = doc["wakeHour"] | 7;
    profile.wakeMinute = doc["wakeMinute"] | 0;

    JsonArray points = doc["points"].as<JsonArray>();
    profile.pointCount = 0;
    for (JsonObject pt : points) {
        if (profile.pointCount >= MAX_PROFILE_POINTS) break;
        profile.points[profile.pointCount].timeValue = pt["time"] | 0;
        profile.points[profile.pointCount].targetTemp = pt["temp"] | TEMP_DEFAULT_TARGET;
        profile.pointCount++;
    }

    custom_profile_set(&profile, profileIndex);

    // If setActive is true, also make this the active profile
    if (doc["setActive"] | false) {
        custom_profile_set_active(profileIndex);
    }

    request->send(200, "application/json", "{\"success\":true}");
}

static void handleGetProfiles(AsyncWebServerRequest* request) {
    JsonDocument doc;
    JsonArray arr = doc.to<JsonArray>();

    uint8_t activeIdx = custom_profile_get_active();

    for (uint8_t i = 0; i < MAX_PROFILES; i++) {
        CustomProfile profile;
        custom_profile_get(&profile, i);

        JsonObject obj = arr.add<JsonObject>();
        obj["index"] = i;
        obj["name"] = profile.name;
        obj["enabled"] = profile.enabled;
        obj["mode"] = (int)profile.mode;
        obj["pointCount"] = profile.pointCount;
        obj["isActive"] = (i == activeIdx);
    }

    doc["activeIndex"] = activeIdx;

    String response;
    serializeJson(doc, response);
    request->send(200, "application/json", response);
}

static void handleSetActiveProfile(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
    (void)index; (void)total;
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, data, len);

    if (err) {
        request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
        return;
    }

    if (doc["index"].is<int>()) {
        uint8_t profileIndex = doc["index"];
        if (profileIndex >= MAX_PROFILES) {
            request->send(400, "application/json", "{\"error\":\"Invalid profile index\"}");
            return;
        }
        custom_profile_set_active(profileIndex);
        request->send(200, "application/json", "{\"success\":true}");
    } else {
        request->send(400, "application/json", "{\"error\":\"Missing index\"}");
    }
}

// Export mode getter for main control loop
OperatingMode web_server_get_mode(void) {
    return currentMode;
}

void web_server_set_mode(OperatingMode mode) {
    if (mode == MODE_OFF) {
        sessionStartTime = 0;
    }
    currentMode = mode;
}

// Last activity time for heartbeat auto-shutoff
unsigned long web_server_get_last_activity(void) {
    return lastActivityTime;
}

void web_server_ping_activity(void) {
    lastActivityTime = millis();
    Serial.println("[WebServer] Activity ping recorded");
}
