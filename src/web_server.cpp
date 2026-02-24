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
#include "sys_log.h"
#include "ff_scan.h"

#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <Update.h>

static AsyncWebServer server(HTTP_PORT);
static bool serverRunning = false;

// Operating modes
typedef enum {
    MODE_OFF = 0,
    MODE_ON = 1   // Auto heating/cooling
} OperatingMode;

static OperatingMode currentMode = MODE_OFF;
static unsigned long lastActivityTime = 0;  // Heartbeat: updated on target change or session start
static unsigned long autoShutoffMs = AUTO_SHUTOFF_MS;  // Configurable auto-shutoff duration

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
        .inbed-toggle { display: none; align-items: center; justify-content: center; gap: 12px; margin-top: 12px; width: 100%; }
        .inbed-toggle .toggle { width: 56px; height: 30px; flex-shrink: 0; }
        .inbed-toggle .toggle-slider:before { height: 24px; width: 24px; }
        .inbed-toggle .toggle input:checked + .toggle-slider:before { transform: translateX(26px); }
        .inbed-toggle-label { color: #a89080; font-size: 14px; user-select: none; }
        .inbed-toggle.on .inbed-toggle-label { color: #f5a623; }
        .profile-btn { flex: 1; padding: 12px 8px; border: 2px solid #3d2c1f; border-radius: 8px; background: transparent; color: #a89080; cursor: pointer; font-size: 12px; transition: all 0.3s; }
        .profile-btn.active { border-color: #f5a623; color: #f5a623; }
        .profile-btn:hover { border-color: #f5a623; }
        .profile-grid { display: flex; gap: 8px; margin-top: 15px; }
        .time-input { display: flex; gap: 10px; align-items: center; flex-wrap: wrap; }
        .time-input input { width: 60px; text-align: center; }
        .chart-container { position: relative; height: 200px; margin-top: 10px; }
        #tempChart, #ambientChart { width: 100%; height: 100%; }
        .chart-controls { display: flex; gap: 6px; justify-content: flex-end; margin-bottom: 6px; }
        .chart-range-btn { background: #3d2c1f; color: #a89080; border: 1px solid #5a3e2e; padding: 3px 10px; border-radius: 4px; cursor: pointer; font-size: 12px; }
        .chart-range-btn.active { background: #f5a623; color: #1a0f0a; border-color: #f5a623; }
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
        .log-controls { display: flex; gap: 8px; margin-bottom: 10px; flex-wrap: wrap; align-items: center; }
        .log-controls button { padding: 6px 12px; border: 1px solid #3d2c1f; border-radius: 6px; background: transparent; color: #a89080; cursor: pointer; font-size: 12px; }
        .log-controls button.active { border-color: #f5a623; color: #f5a623; }
        .log-area { background: #1a1512; border-radius: 8px; padding: 10px; max-height: 300px; overflow-y: auto; font-family: monospace; font-size: 11px; line-height: 1.6; }
        .log-entry { white-space: pre-wrap; word-break: break-all; }
        .log-entry.log-info { color: #a89080; }
        .log-entry.log-warn { color: #ffaa00; }
        .log-entry.log-error { color: #ff4444; }
        .log-time { color: #5a4a3a; margin-right: 6px; }
        .log-level { font-weight: 600; margin-right: 6px; }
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
            <div class="alarm-active" id="ffScanBanner" style="display:none;background:#1a3a4a;color:#4fc3f7">FF Scan: <span id="ffScanBannerText">--</span></div>
            <div class="temp-display">
                <span class="temp-value" id="currentTemp">--</span>
                <span class="temp-unit">°C</span>
                <div class="temp-target">Target: <span id="targetTemp">--</span>°C</div>
                <div class="temp-target" id="ambientDisplay" style="color:#888;display:none">Room: <span id="ambientTemp">--</span>°C <span id="ambientEmaDisplay" style="font-size:11px;color:#666"></span></div>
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
            <button class="btn" id="startProfileBtn" style="display:none;width:100%;margin-top:12px" onclick="endPreWarm()">I'm in Bed — Start Profile</button>
            <div class="inbed-toggle" id="inBedToggle"><label class="toggle"><input type="checkbox" id="inBedCheck" onchange="toggleInBed()"><span class="toggle-slider"></span></label><span class="inbed-toggle-label">In Bed</span></div>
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
                    <p class="profile-desc">Create up to 12 temperature points. Use elapsed time for hours after sleep start (e.g. 1h30m → 18°C), or percentage to adapt to your actual sleep duration.</p>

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
                        <button id="modeElapsed" class="active" onclick="setProfileMode(0)">Elapsed time</button>
                        <button id="modePercent" onclick="setProfileMode(1)">% of night</button>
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
            <div class="chart-controls">
                <button class="chart-range-btn" onclick="setHistoryRange(60, this)">1h</button>
                <button class="chart-range-btn" onclick="setHistoryRange(120, this)">2h</button>
                <button class="chart-range-btn active" onclick="setHistoryRange(360, this)">6h</button>
                <button class="chart-range-btn" onclick="setHistoryRange(720, this)">12h</button>
            </div>
            <div class="chart-container">
                <canvas id="tempChart"></canvas>
            </div>
            <div class="chart-legend">
                <div class="legend-item"><div class="legend-dot" style="background:#f5a623"></div>Actual</div>
                <div class="legend-item"><div class="legend-dot" style="background:#8bc34a"></div>Target</div>
            </div>
        </div>

        <div class="card">
            <h2>Room Temperature</h2>
            <div class="chart-container" style="height:120px">
                <canvas id="ambientChart"></canvas>
            </div>
        </div>

        <div class="card">
            <h2>System Log</h2>
            <div class="log-controls">
                <button class="active" onclick="setLogFilter(-1, this)">All</button>
                <button onclick="setLogFilter(2, this)">Error</button>
                <button onclick="setLogFilter(1, this)">Warn</button>
                <button onclick="setLogFilter(0, this)">Info</button>
                <span style="flex:1"></span>
                <button onclick="showPersistentLogs()">Boot Log</button>
                <button onclick="clearLogDisplay()">Clear</button>
                <label style="font-size:12px;color:#a89080;cursor:pointer"><input type="checkbox" id="logAutoScroll" checked style="accent-color:#f5a623"> Auto-scroll</label>
            </div>
            <div class="log-area" id="logArea"></div>
        </div>

        <div class="card">
            <h2>Saved Sessions</h2>
            <p style="color:#a89080;font-size:12px;margin-bottom:8px">Sleep sessions are auto-saved when stopped. Up to 5 slots.</p>
            <div id="sessionList" style="font-size:13px">Loading...</div>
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
            <a href="/update" class="btn" style="display:inline-block;text-align:center;text-decoration:none;margin-bottom:8px">Update Firmware</a>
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
                        <h3>Control Tuning</h3>
                        <div class="input-row">
                            <div class="input-group"><label>Kp</label><input type="number" id="pidKp" step="1" value="50"></div>
                            <div class="input-group"><label>Ki</label><input type="number" id="pidKi" step="0.1" value="0.5"></div>
                            <div class="input-group"><label>Kd</label><input type="number" id="pidKd" step="1" value="10"></div>
                        </div>
                        <div class="input-group" style="margin-top:10px">
                            <label>Switchover (°C)</label>
                            <input type="number" id="settingSwitchover" min="0.5" max="10" step="0.5" value="2.5">
                        </div>
                        <p style="color:#a89080; font-size:12px; margin-top:5px">Full power until within this range of target, then PID takes over.</p>
                        <div class="input-row" style="margin-top:10px">
                            <div class="input-group"><label>Ambient (°C)</label><input type="number" id="settingAmbient" min="0" max="40" step="0.5" value="20"></div>
                            <div class="input-group"><label>Body Heat (°C)</label><input type="number" id="settingBodyHeat" min="0" max="30" step="0.5" value="14"></div>
                        </div>
                        <p style="color:#a89080; font-size:12px; margin-top:5px">Ambient = room temp. Body heat = offset added when in bed (effective ambient = ambient + body heat).</p>
                        <div class="input-row" style="margin-top:10px">
                            <div class="input-group"><label>FF Heat (%/°C)</label><input type="number" id="settingFFHeat" min="0" max="100" step="0.1" value="0"></div>
                            <div class="input-group"><label>FF Cool (%/°C)</label><input type="number" id="settingFFCool" min="0" max="100" step="0.1" value="0"></div>
                        </div>
                        <button class="btn btn-secondary" style="width:100%;margin-top:8px;font-size:12px;padding:6px" onclick="calibrateFF()">Calibrate from history</button>
                        <div id="ffCalibResult" style="display:none;margin-top:6px;padding:8px;background:#2a1a0e;border:1px solid #5a3e2e;border-radius:4px;font-size:12px;color:#d4c4b0"></div>
                        <button class="btn btn-secondary" style="width:100%;margin-top:4px;font-size:12px;padding:6px" onclick="toggleFFCurve()">FF Curve Scan</button>
                        <div id="ffCurvePanel" style="display:none;margin-top:6px;padding:8px;background:#2a1a0e;border:1px solid #5a3e2e;border-radius:8px">
                            <div style="display:flex;gap:6px;flex-wrap:wrap;margin-bottom:8px;font-size:12px">
                                <div style="flex:1;min-width:55px"><label style="color:#888">From °C</label><input type="number" id="ffCurveMin" value="18" step="0.5" style="width:100%"></div>
                                <div style="flex:1;min-width:55px"><label style="color:#888">To °C</label><input type="number" id="ffCurveMax" value="30" step="0.5" style="width:100%"></div>
                                <div style="flex:1;min-width:55px"><label style="color:#888">Step °C</label><input type="number" id="ffCurveStep" value="1" min="0.5" max="5" step="0.5" style="width:100%"></div>
                            </div>
                            <div style="display:flex;gap:6px;flex-wrap:wrap;margin-bottom:8px;font-size:12px">
                                <div style="flex:1;min-width:55px"><label style="color:#888">Settle min</label><input type="number" id="ffCurveSettle" value="5" min="1" max="30" step="1" style="width:100%"></div>
                                <div style="flex:1;min-width:55px"><label style="color:#888">Measure min</label><input type="number" id="ffCurveMeasure" value="2" min="1" max="10" step="1" style="width:100%"></div>
                            </div>
                            <div style="display:flex;gap:6px">
                                <button class="btn" id="ffCurveStartBtn" style="flex:1;font-size:12px;padding:5px;margin-bottom:8px" onclick="startFFCurve()">Start Scan</button>
                                <button class="btn btn-danger" id="ffCurveStopBtn" style="flex:1;font-size:12px;padding:5px;margin-bottom:8px;display:none" onclick="stopFFCurve()">Stop</button>
                            </div>
                            <div id="ffCurveTable" style="display:none;max-height:200px;overflow-y:auto;font-size:11px"></div>
                            <div id="ffCurveStatus" style="font-size:11px;color:#888;margin-top:4px"></div>
                        </div>
                        <p style="color:#a89080; font-size:12px; margin-top:5px">Feedforward: predicted power per degree above (heat) / below (cool) effective ambient.</p>
                        <div class="input-group" style="margin-top:10px">
                            <label>Integral Clamp (%)</label>
                            <input type="number" id="settingIntegralClamp" min="5" max="100" step="5" value="30">
                        </div>
                        <p style="color:#a89080; font-size:12px; margin-top:5px">Max integral contribution as % of output range. Limits windup.</p>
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
                    <div class="modal-step">
                        <h3>Cooling System</h3>
                        <div class="input-group"><label>Pump/fan runoff (sec)</label><input type="number" id="settingPumpRunoffSec" min="5" max="300" value="30"></div>
                        <p style="color:#a89080; font-size:12px; margin-top:5px">How long the pump and fan keep running after the Peltier stops.</p>
                    </div>
                    <div class="modal-step">
                        <h3>Temperature Limits</h3>
                        <div class="input-row">
                            <div class="input-group"><label>Min (°C)</label><input type="number" id="settingTempMin" min="5" max="20" step="0.5" value="5"></div>
                            <div class="input-group"><label>Max (°C)</label><input type="number" id="settingTempMax" min="25" max="45" step="0.5" value="40"></div>
                        </div>
                    </div>
                    <div class="modal-step">
                        <h3>Temperature Sensors</h3>
                        <div id="sensorList" style="font-size:13px;color:#d4c4b0">Loading...</div>
                        <p style="color:#a89080; font-size:12px; margin-top:5px">Assign which sensor controls water temperature and which reads room ambient. Ambient sensor auto-updates the feedforward reference.</p>
                    </div>
                    <div class="modal-step" style="border-bottom:none">
                        <h3>Safety</h3>
                        <label class="checkbox-row">
                            <input type="checkbox" id="settingPumpSafetyBypass">
                            <span>Disable pump safety check</span>
                        </label>
                        <p style="color:#a89080; font-size:12px; margin-top:5px">Allows Peltier to run without pump RPM verification. Use only for testing or if tachometer is not connected.</p>
                        <label class="checkbox-row" style="margin-top:12px">
                            <input type="checkbox" id="settingPeltierSwap">
                            <span>Swap heat/cool direction</span>
                        </label>
                        <p style="color:#a89080; font-size:12px; margin-top:5px">Reverses RPWM/LPWM outputs. Use if Peltier heats when it should cool or vice versa.</p>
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
                <div class="modal-step" id="preWarmStep" style="display:none">
                    <label class="checkbox-row">
                        <input type="checkbox" id="modalPreWarm" checked>
                        <span>Pre-warm bed</span>
                    </label>
                    <p class="step-desc">Heats/cools to the first profile temperature before starting the sleep timer.</p>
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

        // Abort controller: cancel all pending fetches on page unload/visibility change
        let abortCtrl = new AbortController();
        let pollIntervals = [];

        // Cancel requests and stop polling when page is hidden or unloading
        function cancelAllRequests() {
            abortCtrl.abort();
            abortCtrl = new AbortController();
            pollIntervals.forEach(id => clearInterval(id));
            pollIntervals = [];
        }

        window.addEventListener('beforeunload', cancelAllRequests);
        window.addEventListener('pagehide', cancelAllRequests);
        document.addEventListener('visibilitychange', () => {
            if (document.hidden) {
                cancelAllRequests();
            } else {
                // Restart polling when page becomes visible again (with stagger)
                setTimeout(() => { fetchStatus(); pollIntervals.push(setInterval(fetchStatus, 2000)); }, 0);
                setTimeout(() => { fetchHistory(); pollIntervals.push(setInterval(fetchHistory, 60000)); }, 500);
                setTimeout(() => { fetchLogs(); pollIntervals.push(setInterval(fetchLogs, 3000)); }, 1000);
            }
        });

        function apiFetch(url, opts) {
            return fetch(url, { ...opts, signal: abortCtrl.signal });
        }

        // In-flight guards: prevent concurrent requests to the same polling endpoint.
        // If the ESP is slow, the next setInterval tick fires while the previous
        // request is still pending, piling up connections and exhausting sockets.
        let _busy = {};
        function guardedFetch(key, fn) {
            if (_busy[key]) return Promise.resolve();
            _busy[key] = true;
            return fn().finally(() => { _busy[key] = false; });
        }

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

        function fetchStatus() { return guardedFetch('status', _fetchStatus); }
        async function _fetchStatus() {
            try {
                const res = await apiFetch(API + '/api/status');
                const data = await res.json();

                document.getElementById('currentTemp').textContent = data.temperature.toFixed(1);
                document.getElementById('targetTemp').textContent = data.target.toFixed(1);

                // Ambient temperature display (raw measured + EMA for FF)
                if (data.ambientTemp !== undefined && !isNaN(data.ambientTemp)) {
                    document.getElementById('ambientDisplay').style.display = 'block';
                    document.getElementById('ambientTemp').textContent = data.ambientTemp.toFixed(1);
                    const emaEl = document.getElementById('ambientEmaDisplay');
                    if (data.ambientEma !== undefined) {
                        emaEl.textContent = '(FF: ' + data.ambientEma.toFixed(1) + ')';
                    }
                } else {
                    document.getElementById('ambientDisplay').style.display = 'none';
                }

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
                    const startBtn = document.getElementById('startProfileBtn');
                    const inBedDiv = document.getElementById('inBedToggle');
                    const inBedCheck = document.getElementById('inBedCheck');
                    if (data.profile && data.profile.preWarming) {
                        profileEl.textContent = 'Pre-warming bed...';
                        startBtn.style.display = 'block';
                        inBedDiv.style.display = 'none';
                    } else if (data.profile && data.profile.active) {
                        profileEl.textContent = data.profile.name || (data.profile.mode === 0 ? 'Elapsed Profile' : 'Percentage Profile');
                        startBtn.style.display = 'none';
                        inBedDiv.style.display = 'none';
                    } else {
                        profileEl.textContent = 'Steady ' + data.target.toFixed(1) + '°C';
                        startBtn.style.display = 'none';
                        inBedDiv.style.display = 'flex';
                        inBedCheck.checked = data.occupied;
                        inBedDiv.classList.toggle('on', data.occupied);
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
                // Store terms for click breakdown
                peltierEl._terms = data.peltier;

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
                apiFetch(API + '/api/mode', {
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
            apiFetch(API + '/api/profiles')
                .then(r => r.json())
                .then(data => {
                    const profiles = (data.profiles || []).filter(p => p.index !== undefined);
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
                    return apiFetch(API + '/api/profile?index=' + modalSelectedProfileIndex);
                })
                .then(r => r.json())
                .then(data => {
                    customProfileData = data;
                    updateProfileSummary();
                    updateWakeTimeDesc();
                });

            // Load current alarm settings
            apiFetch(API + '/api/status')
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

        async function endPreWarm() {
            await apiFetch(API + '/api/profile/start', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: '{}'
            });
            fetchStatus();
        }

        async function toggleInBed() {
            const checked = document.getElementById('inBedCheck').checked;
            document.getElementById('inBedToggle').classList.toggle('on', checked);
            await apiFetch(API + '/api/occupied', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ occupied: checked })
            });
            fetchStatus();
        }

        // Peltier click: show PID term breakdown
        (function() {
            const el = document.getElementById('peltierStatus');
            let expanded = false;
            el.style.cursor = 'pointer';
            el.addEventListener('click', function() {
                const t = el._terms;
                if (!t) return;
                expanded = !expanded;
                if (!expanded || t.mode === 0) {
                    // Collapse back to normal display
                    expanded = false;
                    if (t.mode === 0) { el.textContent = 'Off'; }
                    else { el.textContent = (t.mode === 1 ? 'Heating' : 'Cooling') + ' ' + Math.round(t.duty / 2.55) + '%'; }
                    return;
                }
                if (t.bb) {
                    el.textContent = 'Bang-bang ' + Math.round(t.duty / 2.55) + '%';
                    return;
                }
                const fmt = v => (v >= 0 ? '+' : '') + (v / 2.55).toFixed(1) + '%';
                el.textContent = 'FF' + fmt(t.ff) + ' P' + fmt(t.p) + ' I' + fmt(t.i) + ' D' + fmt(t.d);
            });
        })();

        function selectSleepProfile(profile) {
            sleepModalProfile = profile;
            document.getElementById('optSteady').classList.toggle('active', profile === 'steady');
            document.getElementById('optCustom').classList.toggle('active', profile === 'custom');
            document.getElementById('steadyConfig').style.display = profile === 'steady' ? 'block' : 'none';
            document.getElementById('customConfig').style.display = profile === 'custom' ? 'block' : 'none';
            document.getElementById('preWarmStep').style.display = profile === 'custom' ? 'block' : 'none';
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
                apiFetch(API + '/api/profile?index=' + selectedIndex)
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

            const modeText = customProfileData.mode === 0 ? 'Time of day' : 'Percentage-based';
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
                await apiFetch(API + '/api/target', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({ target: temp })
                });
                // Disable custom profile
                if (customProfileData && customProfileData.index !== undefined) {
                    await apiFetch(API + '/api/profile', {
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
                await apiFetch(API + '/api/profile', {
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

            await apiFetch(API + '/api/alarm', {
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
            const preWarm = sleepModalProfile === 'custom' && document.getElementById('modalPreWarm').checked;
            const inBed = sleepModalProfile !== 'steady' && !preWarm;
            await apiFetch(API + '/api/mode', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ mode: 1, preWarm: preWarm, inBed: inBed })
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
            document.getElementById('modeElapsed').classList.toggle('active', mode === 0);
            document.getElementById('modePercent').classList.toggle('active', mode === 1);
            document.getElementById('sleepTimes').style.display = mode === 1 ? 'flex' : 'none';
            renderProfilePoints();
            drawProfilePreview();
        }

        function minToTimeStr(m) {
            return String(Math.floor((m||0)/60)%24).padStart(2,'0') + ':' + String((m||0)%60).padStart(2,'0');
        }
        function timeStrToMin(s) {
            if (!s) return 0;
            const parts = s.split(':').map(Number);
            return (parts[0]||0)*60 + (parts[1]||0);
        }

        function addProfilePoint() {
            if (customProfile.points.length >= 12) {
                alert('Maximum 12 points allowed');
                return;
            }
            const defaultTime = 0;  // 0 minutes elapsed or 0%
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

                let timeInput;
                if (customProfile.mode === 0) {
                    const h = Math.floor((pt.time||0)/60);
                    const m = (pt.time||0)%60;
                    timeInput = `<input type="number" min="0" max="24" value="${h}" onchange="updateProfilePoint(${i},'time',this.value*60+parseInt(this.nextElementSibling.nextElementSibling.value||0))" style="width:45px"><span style="color:#a89080">h</span><input type="number" min="0" max="59" value="${m}" onchange="updateProfilePoint(${i},'time',parseInt(this.previousElementSibling.previousElementSibling.value||0)*60+parseInt(this.value))" style="width:45px"><span style="color:#a89080">m</span>`;
                } else {
                    timeInput = `<input type="number" min="0" max="100" value="${pt.time}" onchange="updateProfilePoint(${i},'time',this.value)" style="width:60px"><span style="color:#a89080">%</span>`;
                }

                div.innerHTML = `
                    <span style="color:#a89080;width:30px">#${i+1}</span>
                    ${timeInput}
                    <span style="color:#a89080">→</span>
                    <input type="number" min="${currentTempLimits.min}" max="${currentTempLimits.max}" step="0.5" value="${pt.temp}" onchange="updateProfilePoint(${i},'temp',this.value)">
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
            const minX = 0;
            const maxX = customProfile.mode === 0 ? Math.max(...customProfile.points.map(p => p.time), 60) : 100;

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
            if (customProfile.mode === 0) {
                // Elapsed hour tick marks
                const maxMin = Math.max(...customProfile.points.map(p => p.time), 60);
                const step = maxMin <= 120 ? 30 : maxMin <= 360 ? 60 : 120;
                for (let mins = 0; mins <= maxX; mins += step) {
                    const x = padding.left + (mins / maxX) * chartW;
                    const label = mins < 60 ? mins + 'm' : (mins/60) + 'h';
                    ctx.fillText(label, x, h - 3);
                }
            } else {
                ctx.fillText('% of night', w/2, h - 3);
            }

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
                const res = await apiFetch(API + '/api/profiles');
                const data = await res.json();
                allProfiles = (data.profiles || []).filter(p => p.index !== undefined);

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
                const res = await apiFetch(API + '/api/profile?index=' + index);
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

            await apiFetch(API + '/api/profile', {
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
            await apiFetch(API + '/api/wifi', {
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
                await apiFetch(API + '/api/reset', { method: 'POST' });
                alert('Factory reset complete. Device will restart...');
            }
        }

        async function saveTimezone() {
            const tz = document.getElementById('timezone').value;
            await apiFetch(API + '/api/settings', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ timezone: tz })
            });
            alert('Timezone saved!');
        }

        async function fetchSettings() {
            try {
                const res = await apiFetch(API + '/api/settings');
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
                    const tMin = data.tempLimits.min || 5;
                    const tMax = data.tempLimits.max || 40;
                    document.getElementById('settingTempMin').value = tMin;
                    document.getElementById('settingTempMax').value = tMax;
                    currentTempLimits = { min: tMin, max: tMax };
                    const slider = document.getElementById('modalTempSlider');
                    slider.min = tMin; slider.max = tMax;
                    if (parseFloat(slider.value) < tMin) { slider.value = tMin; document.getElementById('modalTempValue').textContent = tMin.toFixed(1) + '°C'; }
                    if (parseFloat(slider.value) > tMax) { slider.value = tMax; document.getElementById('modalTempValue').textContent = tMax.toFixed(1) + '°C'; }
                    document.getElementById('modalAlarmTemp').min = tMin;
                    document.getElementById('modalAlarmTemp').max = tMax;
                }
                if (data.pumpSafetyBypassed !== undefined) {
                    document.getElementById('settingPumpSafetyBypass').checked = data.pumpSafetyBypassed;
                }
                if (data.peltierSwapped !== undefined) {
                    document.getElementById('settingPeltierSwap').checked = data.peltierSwapped;
                }
                if (data.pump) {
                    document.getElementById('settingPumpRunoffSec').value = data.pump.runoffSeconds || 30;
                }
                if (data.control) {
                    document.getElementById('settingSwitchover').value = (data.control.switchover || 2.5).toFixed(1);
                    document.getElementById('settingFFHeat').value = (data.control.ffHeat || 0).toFixed(1);
                    document.getElementById('settingFFCool').value = (data.control.ffCool || 0).toFixed(1);
                    document.getElementById('settingAmbient').value = (data.control.ambient || 20).toFixed(1);
                    document.getElementById('settingBodyHeat').value = (data.control.bodyHeat || 14).toFixed(1);
                    document.getElementById('settingIntegralClamp').value = Math.round((data.control.integralClamp || 0.3) * 100);
                }
            } catch (e) {
                console.error('Settings fetch failed:', e);
            }
            // Fetch sensors separately
            try {
                const sRes = await apiFetch(API + '/api/sensors');
                const sList = await sRes.json();
                const container = document.getElementById('sensorList');
                if (!sList.length) { container.textContent = 'No sensors found'; return; }
                let html = '';
                sList.forEach(s => {
                    const roleOpts = ['none','primary','ambient'];
                    const roleLabels = ['Unassigned','Primary (water)','Ambient (room)'];
                    let sel = '<select onchange="setSensorRole(&quot;'+s.addr+'&quot;,this.value)" style="background:#2a1a0e;color:#d4c4b0;border:1px solid #5a3e2e;border-radius:4px;padding:2px 4px">';
                    roleOpts.forEach((r,i) => { sel += '<option value="'+r+'"'+(s.role===r?' selected':'')+'>'+roleLabels[i]+'</option>'; });
                    sel += '</select>';
                    const temp = s.connected ? s.temperature.toFixed(1)+'°C' : 'disconnected';
                    html += '<div style="display:flex;justify-content:space-between;align-items:center;padding:6px 0;border-bottom:1px solid #3d2c1f">';
                    html += '<span style="font-family:monospace;font-size:11px">'+s.addr+'</span>';
                    html += '<span style="margin:0 8px">'+temp+'</span>';
                    html += sel + '</div>';
                });
                container.innerHTML = html;
            } catch (e) { console.error('Sensors fetch failed:', e); }
        }

        function calibrateFF() {
            const result = document.getElementById('ffCalibResult');
            const data = chartData.data;
            const iMs = chartData.intervalMs || 10000;
            const windowSize = Math.max(2, Math.ceil(60000 / iMs));  // 1 minute of samples
            const settleOut = Math.ceil(300000 / iMs);  // 5 min after getting out of bed
            const settleIn = Math.ceil(600000 / iMs);   // 10 min after getting into bed
            const dtSec = iMs / 1000;  // seconds per sample
            if (!data || data.length < windowSize) {
                result.style.display = 'block';
                result.textContent = 'Not enough history data. Run the system for a while first.';
                return;
            }
            // Mark transition zones: samples since last occupancy change
            let sinceTransition = new Array(data.length);
            sinceTransition[0] = 999999;
            for (let i = 1; i < data.length; i++) {
                if (data[i].o !== data[i-1].o) sinceTransition[i] = 0;
                else sinceTransition[i] = sinceTransition[i-1] + 1;
            }
            // Stability weight: based on absolute celsius-seconds over window
            // 0 C*s → weight 1.0, 6 C*s → weight 0.33
            // w = 1 / (1 + k * absCS), k = (1/0.33 - 1) / 6 ≈ 0.338
            const stabK = (1/0.33 - 1) / 6;
            // Collect weighted samples
            let heatAbove = [], heatBelow = [];  // above/below target
            let coolAbove = [], coolBelow = [];
            let outBedPower = [], inBedPower = [];
            for (let i = windowSize - 1; i < data.length; i++) {
                const d = data[i];
                if (d.t === null || isNaN(d.t) || d.p === undefined) continue;
                if (d.a === undefined || d.a === null) continue;
                // Check stability: all samples in window within 0.2C
                let wMin = d.t, wMax = d.t, stable = true;
                let absCS = 0;  // absolute celsius-seconds
                for (let j = i - windowSize + 1; j <= i; j++) {
                    if (data[j].t === null || isNaN(data[j].t)) { stable = false; break; }
                    if (data[j].t < wMin) wMin = data[j].t;
                    if (data[j].t > wMax) wMax = data[j].t;
                    absCS += Math.abs(data[j].t - d.g) * dtSec;
                }
                if (!stable || (wMax - wMin) > 0.2) continue;
                const stabWeight = 1 / (1 + stabK * absCS);
                const isOut = d.o === 0;
                const isIn = d.o === 1;
                if (isOut && sinceTransition[i] < settleOut) continue;
                if (isIn && sinceTransition[i] < settleIn) continue;
                const tempDiff = d.g - d.a;  // target - measured ambient
                const pwr = d.p;
                const belowTarget = d.t < d.g;
                // Collect for body heat calculation (in-bed, with weight)
                if (isIn && Math.abs(tempDiff) > 0.5 && pwr !== 0) {
                    inBedPower.push({ diff: tempDiff, pwr: pwr, w: stabWeight });
                }
                // FF calibration: only out-of-bed data
                if (!isOut) continue;
                const sample = { val: 0, w: stabWeight };
                if (tempDiff > 0.5 && pwr > 0) {
                    sample.val = pwr / tempDiff;
                    (belowTarget ? heatBelow : heatAbove).push(sample);
                    outBedPower.push({ diff: tempDiff, pwr: pwr, w: stabWeight });
                } else if (tempDiff < -0.5 && pwr < 0) {
                    sample.val = (-pwr) / (-tempDiff);
                    (belowTarget ? coolBelow : coolAbove).push(sample);
                    outBedPower.push({ diff: tempDiff, pwr: pwr, w: stabWeight });
                }
            }
            // Weighted average balancing above/below target groups equally
            function balancedWeightedAvg(above, below) {
                if (above.length === 0 && below.length === 0) return { avg: 0, n: 0 };
                const wAvg = (arr) => {
                    const tw = arr.reduce((s,p) => s + p.w, 0);
                    return tw > 0 ? arr.reduce((s,p) => s + p.val * p.w, 0) / tw : 0;
                };
                const n = above.length + below.length;
                if (above.length === 0) return { avg: wAvg(below), n };
                if (below.length === 0) return { avg: wAvg(above), n };
                // Both groups present: equal weight each
                return { avg: (wAvg(above) + wAvg(below)) / 2, n };
            }
            const heat = balancedWeightedAvg(heatAbove, heatBelow);
            const cool = balancedWeightedAvg(coolAbove, coolBelow);
            let heatGain = heat.avg * 0.925;
            let coolGain = cool.avg * 0.925;
            // Calculate body heat offset using current FF gains
            // Uses the set FF value as reference gain, so it works with only in-bed data
            let bodyHeatEst = null;
            if (inBedPower.length > 3) {
                const curFFHeat = parseFloat(document.getElementById('settingFFHeat').value) || 0;
                const curFFCool = parseFloat(document.getElementById('settingFFCool').value) || 0;
                // Weight heat/cool gains by which direction dominates the in-bed samples
                const posCount = inBedPower.filter(p => p.diff > 0).length;
                const negCount = inBedPower.filter(p => p.diff < 0).length;
                let refGain = 0;
                if (posCount > 0 && negCount > 0) {
                    refGain = (curFFHeat * posCount + curFFCool * negCount) / (posCount + negCount);
                } else if (posCount > 0) {
                    refGain = curFFHeat;
                } else {
                    refGain = curFFCool;
                }
                if (Math.abs(refGain) > 0.1) {
                    const inTW = inBedPower.reduce((s,p) => s + p.w, 0);
                    const avgResidual = inTW > 0 ? inBedPower.reduce((s,p) => s + (p.pwr - refGain * p.diff) * p.w, 0) / inTW : 0;
                    bodyHeatEst = -(avgResidual / refGain);
                }
            }
            result.style.display = 'block';
            if (heat.n === 0 && cool.n === 0 && inBedPower.length <= 3) {
                result.textContent = 'No stable data found. Need periods where temp varies < 0.2C over 1 min. For FF calibration, need out-of-bed data. For body heat, in-bed data with current FF gains is sufficient.';
                return;
            }
            let msg = 'Calculated (-7.5%): ';
            msg += 'Heat ' + heatGain.toFixed(1) + '%/C (' + heat.n + ' pts)';
            msg += ', Cool ' + coolGain.toFixed(1) + '%/C (' + cool.n + ' pts)';
            if (bodyHeatEst !== null) {
                msg += '<br>Body heat offset: ' + bodyHeatEst.toFixed(1) + 'C';
            }
            msg += '<br><button class="btn" style="font-size:11px;padding:4px 12px;margin-top:6px" onclick="applyFFCalib(' + heatGain.toFixed(2) + ',' + coolGain.toFixed(2) + ',' + (bodyHeatEst !== null ? bodyHeatEst.toFixed(2) : 'null') + ')">Apply</button>';
            result.innerHTML = msg;
        }

        function applyFFCalib(heat, cool, bodyHeat) {
            document.getElementById('settingFFHeat').value = heat.toFixed(1);
            document.getElementById('settingFFCool').value = cool.toFixed(1);
            if (bodyHeat !== null) {
                document.getElementById('settingBodyHeat').value = bodyHeat.toFixed(1);
            }
            document.getElementById('ffCalibResult').style.display = 'none';
        }

        function toggleFFCurve() {
            const panel = document.getElementById('ffCurvePanel');
            panel.style.display = panel.style.display === 'none' ? 'block' : 'none';
            if (panel.style.display !== 'none') pollFFScan();
        }

        let ffPollTimer = null;

        async function startFFCurve() {
            const from = parseFloat(document.getElementById('ffCurveMin').value);
            const to = parseFloat(document.getElementById('ffCurveMax').value);
            const step = parseFloat(document.getElementById('ffCurveStep').value) || 1;
            const settle = parseInt(document.getElementById('ffCurveSettle').value) || 5;
            const measure = parseInt(document.getElementById('ffCurveMeasure').value) || 2;
            if (isNaN(from) || isNaN(to) || from >= to) {
                document.getElementById('ffCurveStatus').textContent = 'Invalid range.';
                return;
            }
            try {
                const res = await apiFetch(API + '/api/ffscan', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({ action: 'start', from, to, step, settle, measure })
                });
                const r = await res.json();
                if (r.error) {
                    document.getElementById('ffCurveStatus').textContent = r.error;
                    return;
                }
            } catch(e) {
                document.getElementById('ffCurveStatus').textContent = 'Failed to start scan.';
                return;
            }
            document.getElementById('ffCurveStartBtn').style.display = 'none';
            document.getElementById('ffCurveStopBtn').style.display = 'block';
            startFFPoll();
        }

        async function stopFFCurve() {
            try {
                await apiFetch(API + '/api/ffscan', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({ action: 'stop' })
                });
            } catch(e) {}
        }

        function startFFPoll() {
            if (ffPollTimer) return;
            ffPollTimer = setInterval(pollFFScan, 3000);
        }

        async function pollFFScan() {
            try {
                const res = await apiFetch(API + '/api/ffscan');
                const data = await res.json();
                const status = document.getElementById('ffCurveStatus');
                const banner = document.getElementById('ffScanBanner');
                const bannerText = document.getElementById('ffScanBannerText');
                if (data.running) {
                    document.getElementById('ffCurveStartBtn').style.display = 'none';
                    document.getElementById('ffCurveStopBtn').style.display = 'block';
                    const step = data.currentStep + 1;
                    const total = data.totalSteps;
                    const phase = data.phase;
                    const remain = data.phaseRemainingSec;
                    const msg = 'Step ' + step + '/' + total + ': ' + phase + ' (' + remain + 's)';
                    status.textContent = msg;
                    banner.style.display = 'block';
                    bannerText.textContent = msg;
                    if (!ffPollTimer) startFFPoll();
                } else {
                    document.getElementById('ffCurveStartBtn').style.display = 'block';
                    document.getElementById('ffCurveStopBtn').style.display = 'none';
                    banner.style.display = 'none';
                    if (ffPollTimer) { clearInterval(ffPollTimer); ffPollTimer = null; }
                    if (data.done && data.results && data.results.length > 0) {
                        status.textContent = 'Saved data: ' + data.results.length + ' points.';
                    } else if (data.done) {
                        status.textContent = 'Scan complete.';
                    } else {
                        status.textContent = 'No saved data. Run a scan to calibrate.';
                    }
                }
                if (data.results && data.results.length > 0) {
                    renderFFCurve(data.results);
                }
            } catch(e) {}
        }

        function renderFFCurve(results) {
            const container = document.getElementById('ffCurveTable');
            if (!results || !results.length) {
                container.style.display = 'none';
                return;
            }
            container.style.display = 'block';
            let html = '<table style="width:100%;border-collapse:collapse">';
            html += '<tr style="color:#888"><th>Target</th><th>Power</th><th>Ambient</th><th>FF</th></tr>';
            for (const r of results) {
                const pwrColor = r.pwr >= 0 ? '#f5a623' : '#4fc3f7';
                html += '<tr>';
                html += '<td style="text-align:center">' + r.target.toFixed(1) + '</td>';
                html += '<td style="text-align:center;color:' + pwrColor + '">' + r.pwr.toFixed(1) + '%</td>';
                html += '<td style="text-align:center">' + (r.amb !== null ? r.amb.toFixed(1) : '-') + '</td>';
                html += '<td style="text-align:center;color:#4fc3f7">' + (r.ff !== null ? r.ff.toFixed(2) : '-') + '</td>';
                html += '</tr>';
            }
            html += '</table>';
            container.innerHTML = html;
        }

        async function setSensorRole(addr, role) {
            await apiFetch(API + '/api/sensors', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ addr: addr, role: role })
            });
            fetchSettings();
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
            await apiFetch(API + '/api/settings', {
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
                    },
                    pumpSafetyBypassed: document.getElementById('settingPumpSafetyBypass').checked,
                    peltierSwapped: document.getElementById('settingPeltierSwap').checked,
                    pump: {
                        runoffSeconds: parseInt(document.getElementById('settingPumpRunoffSec').value)
                    },
                    control: {
                        switchover: parseFloat(document.getElementById('settingSwitchover').value),
                        ffHeat: parseFloat(document.getElementById('settingFFHeat').value),
                        ffCool: parseFloat(document.getElementById('settingFFCool').value),
                        ambient: parseFloat(document.getElementById('settingAmbient').value),
                        bodyHeat: parseFloat(document.getElementById('settingBodyHeat').value),
                        integralClamp: parseInt(document.getElementById('settingIntegralClamp').value) / 100
                    }
                })
            });
            closeSettingsModal();
            alert('Settings saved!');
        }

        // Current temperature limits (updated from settings, used by sliders)
        let currentTempLimits = { min: 5, max: 40 };

        // Temperature chart
        let chartData = { data: [], intervalMs: 30000 };
        let ambientChartData = { data: [], intervalMs: 60000 };
        let historyRangeMinutes = 360; // 6h default

        function setHistoryRange(minutes, btn) {
            historyRangeMinutes = minutes;
            document.querySelectorAll('.chart-range-btn').forEach(b => b.classList.remove('active'));
            btn.classList.add('active');
            drawChart();
        }

        function drawAmbientChart() {
            const canvas = document.getElementById('ambientChart');
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            const rect = canvas.getBoundingClientRect();
            canvas.width = rect.width * 2;
            canvas.height = rect.height * 2;
            ctx.scale(2, 2);

            const w = rect.width, h = rect.height;
            const padding = { top: 15, right: 10, bottom: 20, left: 40 };
            const chartW = w - padding.left - padding.right;
            const chartH = h - padding.top - padding.bottom;

            ctx.clearRect(0, 0, w, h);

            // Slice to selected time range
            const iMs = ambientChartData.intervalMs || 60000;
            const maxEntries = Math.ceil(historyRangeMinutes * 60000 / iMs);
            const vis = ambientChartData.data.slice(-maxEntries);

            if (vis.length < 2) {
                ctx.fillStyle = '#888';
                ctx.font = '14px sans-serif';
                ctx.textAlign = 'center';
                ctx.fillText('Collecting data...', w/2, h/2);
                return;
            }

            const vals = vis.filter(v => v !== null && !isNaN(v));
            if (vals.length === 0) {
                ctx.fillStyle = '#888';
                ctx.font = '14px sans-serif';
                ctx.textAlign = 'center';
                ctx.fillText('No valid data...', w/2, h/2);
                return;
            }

            let minY = Math.min(...vals) - 0.5;
            let maxY = Math.max(...vals) + 0.5;

            // Horizontal grid lines
            ctx.strokeStyle = '#3d2c1f';
            ctx.lineWidth = 1;
            for (let i = 0; i <= 3; i++) {
                const y = padding.top + (chartH * i / 3);
                ctx.beginPath();
                ctx.moveTo(padding.left, y);
                ctx.lineTo(w - padding.right, y);
                ctx.stroke();
            }

            // Y-axis labels
            ctx.fillStyle = '#888';
            ctx.font = '10px sans-serif';
            ctx.textAlign = 'right';
            for (let i = 0; i <= 3; i++) {
                const val = maxY - (maxY - minY) * i / 3;
                const y = padding.top + (chartH * i / 3);
                ctx.fillText(val.toFixed(1), padding.left - 5, y + 3);
            }

            // X-axis time labels (3 ticks: oldest to now)
            ctx.fillStyle = '#888';
            ctx.font = '9px sans-serif';
            const totalMs = vis.length * iMs;
            const tickCount = 3;
            for (let i = 0; i < tickCount; i++) {
                const frac = i / (tickCount - 1);
                const x = padding.left + frac * chartW;
                const ageMs = totalMs * (1 - frac);
                let label;
                if (ageMs < 90000) {
                    label = 'now';
                } else {
                    const ageMin = Math.round(ageMs / 60000);
                    label = ageMin >= 60 ? '-' + Math.round(ageMin / 60) + 'h' : '-' + ageMin + 'm';
                }
                ctx.textAlign = i === 0 ? 'left' : i === tickCount - 1 ? 'right' : 'center';
                ctx.fillText(label, x, padding.top + chartH + 12);
            }

            // Draw ambient line
            ctx.strokeStyle = '#4fc3f7';
            ctx.lineWidth = 2;
            ctx.beginPath();
            vis.forEach((val, i) => {
                if (val === null || isNaN(val)) return;
                const x = padding.left + (i / (vis.length - 1)) * chartW;
                const y = padding.top + ((maxY - val) / (maxY - minY)) * chartH;
                if (i === 0 || vis[i-1] === null || isNaN(vis[i-1])) ctx.moveTo(x, y);
                else ctx.lineTo(x, y);
            });
            ctx.stroke();

            // Draw cursor line if set
            if (ambientCursorIdx >= 0 && ambientCursorIdx < vis.length) {
                const cx = padding.left + (ambientCursorIdx / (vis.length - 1)) * chartW;
                ctx.strokeStyle = 'rgba(212,196,176,0.4)';
                ctx.lineWidth = 1;
                ctx.beginPath();
                ctx.moveTo(cx, padding.top);
                ctx.lineTo(cx, padding.top + chartH);
                ctx.stroke();
            }

            // Store chart params for click handler
            canvas._chartParams = { vis, padding, chartW, chartH, iMs, w, h, minY, maxY };
        }

        let ambientCursorIdx = -1;

        // Ambient chart click handler
        (function() {
            const canvas = document.getElementById('ambientChart');
            let tooltip = document.getElementById('ambientChartTooltip');
            if (!tooltip) {
                tooltip = document.createElement('div');
                tooltip.id = 'ambientChartTooltip';
                tooltip.style.cssText = 'position:absolute;background:#2a1a0e;border:1px solid #5a3e2e;color:#d4c4b0;padding:4px 8px;border-radius:4px;font-size:12px;pointer-events:none;display:none;z-index:10;white-space:nowrap';
                canvas.parentElement.style.position = 'relative';
                canvas.parentElement.appendChild(tooltip);
            }
            canvas.addEventListener('click', function(e) {
                const p = canvas._chartParams;
                if (!p || !p.vis.length) { tooltip.style.display = 'none'; ambientCursorIdx = -1; drawAmbientChart(); return; }
                const rect = canvas.getBoundingClientRect();
                const x = e.clientX - rect.left;
                const y = e.clientY - rect.top;
                const dataX = (x - p.padding.left) / p.chartW;
                if (dataX < 0 || dataX > 1) { tooltip.style.display = 'none'; ambientCursorIdx = -1; drawAmbientChart(); return; }
                const idx = Math.round(dataX * (p.vis.length - 1));
                const val = p.vis[idx];
                if (val === null || val === undefined || isNaN(val)) { tooltip.style.display = 'none'; ambientCursorIdx = -1; drawAmbientChart(); return; }
                ambientCursorIdx = idx;
                const ageMs = (p.vis.length - 1 - idx) * p.iMs;
                const ageMin = Math.round(ageMs / 60000);
                const ageStr = ageMin >= 60 ? Math.floor(ageMin/60) + 'h' + (ageMin%60 ? (ageMin%60)+'m' : '') + ' ago' : ageMin + 'm ago';
                tooltip.textContent = val.toFixed(1) + '°C | ' + ageStr;
                tooltip.style.display = 'block';
                drawAmbientChart();
                tooltip.style.left = Math.min(x, p.w - tooltip.offsetWidth - 5) + 'px';
                tooltip.style.top = (y - 30) + 'px';
            });
            canvas.addEventListener('mouseleave', function() { tooltip.style.display = 'none'; ambientCursorIdx = -1; drawAmbientChart(); });
        })();

        function drawChart() {
            const canvas = document.getElementById('tempChart');
            const ctx = canvas.getContext('2d');
            const rect = canvas.getBoundingClientRect();
            canvas.width = rect.width * 2;
            canvas.height = rect.height * 2;
            ctx.scale(2, 2);

            const w = rect.width, h = rect.height;
            const padding = { top: 20, right: 10, bottom: 30, left: 40 };
            const chartW = w - padding.left - padding.right;
            const chartH = h - padding.top - padding.bottom;

            ctx.clearRect(0, 0, w, h);

            // Slice to selected time range
            const iMs = chartData.intervalMs || 30000;
            const maxEntries = Math.ceil(historyRangeMinutes * 60000 / iMs);
            const vis = chartData.data.slice(-maxEntries);
            const temps = vis.map(d => d.t);
            const targets = vis.map(d => d.g);

            if (vis.length < 2) {
                ctx.fillStyle = '#888';
                ctx.font = '14px sans-serif';
                ctx.textAlign = 'center';
                ctx.fillText('Collecting data...', w/2, h/2);
                return;
            }

            const allVals = [...temps, ...targets].filter(v => v !== null && !isNaN(v));
            if (allVals.length === 0) {
                ctx.fillStyle = '#888';
                ctx.font = '14px sans-serif';
                ctx.textAlign = 'center';
                ctx.fillText('No valid data...', w/2, h/2);
                return;
            }
            let minY = Math.min(...allVals) - 0.3;
            let maxY = Math.max(...allVals) + 0.3;

            // Horizontal grid lines
            ctx.strokeStyle = '#3d2c1f';
            ctx.lineWidth = 1;
            for (let i = 0; i <= 4; i++) {
                const y = padding.top + (chartH * i / 4);
                ctx.beginPath();
                ctx.moveTo(padding.left, y);
                ctx.lineTo(w - padding.right, y);
                ctx.stroke();
            }

            // Y-axis labels
            ctx.fillStyle = '#888';
            ctx.font = '11px sans-serif';
            ctx.textAlign = 'right';
            for (let i = 0; i <= 4; i++) {
                const val = maxY - (maxY - minY) * i / 4;
                const y = padding.top + (chartH * i / 4);
                ctx.fillText(val.toFixed(1), padding.left - 5, y + 4);
            }

            // X-axis time labels (5 ticks: oldest to now)
            ctx.fillStyle = '#888';
            ctx.font = '10px sans-serif';
            const totalMs = vis.length * iMs;
            const tickCount = 5;
            for (let i = 0; i < tickCount; i++) {
                const frac = i / (tickCount - 1);
                const x = padding.left + frac * chartW;
                const ageMs = totalMs * (1 - frac);
                let label;
                if (ageMs < 90000) {
                    label = 'now';
                } else {
                    const ageMin = Math.round(ageMs / 60000);
                    label = ageMin >= 60 ? '-' + Math.round(ageMin / 60) + 'h' : '-' + ageMin + 'm';
                }
                ctx.textAlign = i === 0 ? 'left' : i === tickCount - 1 ? 'right' : 'center';
                ctx.fillText(label, x, padding.top + chartH + 14);
                // Tick mark
                ctx.strokeStyle = '#5a3e2e';
                ctx.beginPath();
                ctx.moveTo(x, padding.top + chartH);
                ctx.lineTo(x, padding.top + chartH + 4);
                ctx.stroke();
            }

            function drawLine(data, color) {
                ctx.strokeStyle = color;
                ctx.lineWidth = 2;
                ctx.beginPath();
                data.forEach((val, i) => {
                    if (val === null || isNaN(val)) return;
                    const x = padding.left + (i / (data.length - 1)) * chartW;
                    const y = padding.top + ((maxY - val) / (maxY - minY)) * chartH;
                    if (i === 0 || data[i-1] === null || isNaN(data[i-1])) ctx.moveTo(x, y);
                    else ctx.lineTo(x, y);
                });
                ctx.stroke();
            }

            drawLine(targets, '#8bc34a');
            drawLine(temps, '#f5a623');

            // Draw cursor line if set
            if (chartCursorIdx >= 0 && chartCursorIdx < vis.length) {
                const cx = padding.left + (chartCursorIdx / (vis.length - 1)) * chartW;
                ctx.strokeStyle = 'rgba(212,196,176,0.4)';
                ctx.lineWidth = 1;
                ctx.beginPath();
                ctx.moveTo(cx, padding.top);
                ctx.lineTo(cx, padding.top + chartH);
                ctx.stroke();
            }

            // Store chart params for click handler
            canvas._chartParams = { vis, padding, chartW, chartH, iMs, w, h };
        }

        let chartCursorIdx = -1;

        // Chart click handler: show Peltier output at clicked point with cursor line
        (function() {
            const canvas = document.getElementById('tempChart');
            let tooltip = document.getElementById('chartTooltip');
            if (!tooltip) {
                tooltip = document.createElement('div');
                tooltip.id = 'chartTooltip';
                tooltip.style.cssText = 'position:absolute;background:#2a1a0e;border:1px solid #5a3e2e;color:#d4c4b0;padding:4px 8px;border-radius:4px;font-size:12px;pointer-events:none;display:none;z-index:10;white-space:nowrap';
                canvas.parentElement.style.position = 'relative';
                canvas.parentElement.appendChild(tooltip);
            }
            canvas.addEventListener('click', function(e) {
                const p = canvas._chartParams;
                if (!p || !p.vis.length) { tooltip.style.display = 'none'; chartCursorIdx = -1; drawChart(); return; }
                const rect = canvas.getBoundingClientRect();
                const x = e.clientX - rect.left;
                const y = e.clientY - rect.top;
                const dataX = (x - p.padding.left) / p.chartW;
                if (dataX < 0 || dataX > 1) { tooltip.style.display = 'none'; chartCursorIdx = -1; drawChart(); return; }
                const idx = Math.round(dataX * (p.vis.length - 1));
                const d = p.vis[idx];
                if (!d) { tooltip.style.display = 'none'; chartCursorIdx = -1; drawChart(); return; }
                chartCursorIdx = idx;
                const pct = d.p !== undefined ? d.p : 0;
                const label = pct > 0 ? 'Heat ' + pct + '%' : pct < 0 ? 'Cool ' + (-pct) + '%' : 'Off';
                const tempStr = d.t !== null ? d.t.toFixed(1) + '°C' : '--';
                const ageMs = (p.vis.length - 1 - idx) * p.iMs;
                const ageMin = Math.round(ageMs / 60000);
                const ageStr = ageMin >= 60 ? Math.floor(ageMin/60) + 'h' + (ageMin%60 ? (ageMin%60)+'m' : '') + ' ago' : ageMin + 'm ago';
                tooltip.textContent = tempStr + ' | ' + label + ' | ' + ageStr;
                tooltip.style.display = 'block';
                drawChart();
                // Position tooltip after redraw
                tooltip.style.left = Math.min(x, p.w - tooltip.offsetWidth - 5) + 'px';
                tooltip.style.top = (y - 30) + 'px';
            });
            canvas.addEventListener('mouseleave', function() { tooltip.style.display = 'none'; chartCursorIdx = -1; drawChart(); });
        })();

        function fetchHistory() { return guardedFetch('history', _fetchHistory); }
        async function _fetchHistory() {
            try {
                const res = await apiFetch(API + '/api/history');
                const resp = await res.json();
                if (Array.isArray(resp)) {
                    // Legacy format fallback
                    chartData.data = resp;
                    chartData.intervalMs = 30000;
                } else {
                    chartData.data = resp.data || [];
                    chartData.intervalMs = resp.intervalMs || 30000;
                    // Store ambient data
                    ambientChartData.data = resp.ambient || [];
                    ambientChartData.intervalMs = resp.ambientIntervalMs || 60000;
                }
                drawChart();
                drawAmbientChart();
            } catch (e) { console.error('History fetch failed:', e); }
        }

        // --- System Log ---
        let logNextIndex = 0;
        let logFilter = -1;  // -1 = all
        const logLevels = ['INF', 'WRN', 'ERR'];
        const logClasses = ['log-info', 'log-warn', 'log-error'];

        function setLogFilter(level, btn) {
            logFilter = level;
            document.querySelectorAll('.log-controls button:not(:last-of-type)').forEach(b => b.classList.remove('active'));
            btn.classList.add('active');
            // Re-apply filter to existing entries
            document.querySelectorAll('.log-entry').forEach(el => {
                const elLevel = parseInt(el.dataset.level);
                el.style.display = (logFilter === -1 || elLevel === logFilter) ? '' : 'none';
            });
        }

        function clearLogDisplay() {
            document.getElementById('logArea').innerHTML = '';
        }

        async function showPersistentLogs() {
            try {
                const res = await apiFetch(API + '/api/logs/persistent');
                const entries = await res.json();
                const area = document.getElementById('logArea');
                if (entries.length === 0) {
                    const div = document.createElement('div');
                    div.className = 'log-entry log-info';
                    div.innerHTML = '<span class="log-level">INF</span>No persistent logs';
                    area.insertBefore(div, area.firstChild);
                    return;
                }
                // Insert separator
                const sep = document.createElement('div');
                sep.className = 'log-entry';
                sep.style.cssText = 'color:#f5a623;border-bottom:1px solid #5a3e2e;padding:4px 0';
                sep.textContent = '--- Persistent logs (WARN/ERROR across reboots) ---';
                area.insertBefore(sep, area.firstChild);
                // Insert entries oldest-first after separator
                let insertAfter = sep;
                entries.forEach(e => {
                    const div = document.createElement('div');
                    div.className = 'log-entry ' + logClasses[e.l];
                    div.dataset.level = e.l;
                    div.innerHTML = '<span class="log-time">B' + e.b + ' ' + formatLogTime(e.t) + '</span><span class="log-level">' + logLevels[e.l] + '</span>' + e.m.replace(/</g,'&lt;');
                    if (logFilter !== -1 && e.l !== logFilter) div.style.display = 'none';
                    insertAfter.after(div);
                    insertAfter = div;
                });
                // End separator
                const end = document.createElement('div');
                end.className = 'log-entry';
                end.style.cssText = 'color:#f5a623;border-bottom:1px solid #5a3e2e;padding:4px 0';
                end.textContent = '--- End persistent logs ---';
                insertAfter.after(end);
            } catch (e) { console.error('Persistent log fetch failed:', e); }
        }

        function formatLogTime(ms) {
            const s = Math.floor(ms / 1000);
            const h = Math.floor(s / 3600) % 24;
            const m = Math.floor(s / 60) % 60;
            const sec = s % 60;
            return String(h).padStart(2,'0') + ':' + String(m).padStart(2,'0') + ':' + String(sec).padStart(2,'0');
        }

        function fetchLogs() { return guardedFetch('logs', _fetchLogs); }
        async function _fetchLogs() {
            try {
                const res = await apiFetch(API + '/api/logs?after=' + logNextIndex);
                const data = await res.json();
                const area = document.getElementById('logArea');
                const autoScroll = document.getElementById('logAutoScroll').checked;

                data.logs.forEach(entry => {
                    const div = document.createElement('div');
                    div.className = 'log-entry ' + logClasses[entry.l];
                    div.dataset.level = entry.l;
                    div.innerHTML = '<span class="log-time">' + formatLogTime(entry.t) + '</span><span class="log-level">' + logLevels[entry.l] + '</span>' + entry.m.replace(/</g,'&lt;');
                    if (logFilter !== -1 && entry.l !== logFilter) div.style.display = 'none';
                    area.appendChild(div);
                });

                // Trim old entries from DOM (keep max 200)
                while (area.children.length > 200) area.removeChild(area.firstChild);

                if (autoScroll && data.logs.length > 0) {
                    area.scrollTop = area.scrollHeight;
                }

                logNextIndex = data.next;
            } catch (e) { console.error('Log fetch failed:', e); }
        }

        // Stagger initial requests to avoid exhausting ESP connection pool
        fetchStatus();
        setTimeout(fetchHistory, 500);
        setTimeout(fetchSettings, 1000);
        setTimeout(fetchLogs, 1500);
        setTimeout(pollFFScan, 2000);  // Check if scan is running on page load

        // --- Saved Sessions ---
        async function fetchSessions() {
            try {
                const res = await apiFetch(API + '/api/sessions');
                const data = await res.json();
                const el = document.getElementById('sessionList');
                if (!data.slots) { el.textContent = 'Error loading sessions'; return; }
                let html = '';
                let hasAny = false;
                data.slots.forEach(s => {
                    if (s.empty) return;
                    hasAny = true;
                    const d = s.epoch > 0 ? new Date(s.epoch * 1000) : null;
                    const label = d ? d.toLocaleDateString() + ' ' + d.toLocaleTimeString([], {hour:'2-digit',minute:'2-digit'}) : 'Unknown time';
                    const dur = s.durationMin || 0;
                    const hrs = Math.floor(dur / 60);
                    const mins = dur % 60;
                    const durStr = hrs > 0 ? hrs + 'h ' + mins + 'm' : mins + 'm';
                    html += '<div style="display:flex;justify-content:space-between;align-items:center;padding:6px 0;border-bottom:1px solid #3d2c1f">';
                    html += '<span><b>Slot ' + s.slot + '</b> &mdash; ' + label + ' (' + durStr + ', ' + s.entries + ' pts)</span>';
                    html += '<span>';
                    html += '<button class="btn" style="font-size:11px;padding:3px 8px;margin-left:4px" onclick="exportSession(' + s.slot + ',\'json\')">JSON</button>';
                    html += '<button class="btn" style="font-size:11px;padding:3px 8px;margin-left:4px" onclick="exportSession(' + s.slot + ',\'csv\')">CSV</button>';
                    html += '<button class="btn" style="font-size:11px;padding:3px 8px;margin-left:4px;background:#5a2020" onclick="deleteSession(' + s.slot + ')">Del</button>';
                    html += '</span></div>';
                });
                if (!hasAny) html = '<span style="color:#a89080">No saved sessions yet. Sessions auto-save when stopped.</span>';
                el.innerHTML = html;
            } catch (e) { console.error('Sessions fetch failed:', e); }
        }

        async function exportSession(slot, fmt) {
            try {
                const res = await apiFetch(API + '/api/session?slot=' + slot);
                const data = await res.json();
                let content, filename, mime;
                if (fmt === 'csv') {
                    let csv = 'time_s,temperature,target,power_pct,occupied,ambient\n';
                    const dt = (data.intervalMs || 30000) / 1000;
                    data.data.forEach((d, i) => {
                        const pwr = d.p || 0;
                        csv += (i * dt) + ',' + (d.t !== null ? d.t : '') + ',' + d.g + ',' + pwr + ',' + d.o + ',' + (d.a !== undefined ? d.a : '') + '\n';
                    });
                    content = csv;
                    mime = 'text/csv';
                    filename = 'session_' + slot + '.csv';
                } else {
                    content = JSON.stringify(data, null, 2);
                    mime = 'application/json';
                    filename = 'session_' + slot + '.json';
                }
                const blob = new Blob([content], {type: mime});
                const a = document.createElement('a');
                a.href = URL.createObjectURL(blob);
                a.download = filename;
                a.click();
                URL.revokeObjectURL(a.href);
            } catch (e) { alert('Export failed: ' + e.message); }
        }

        async function deleteSession(slot) {
            if (!confirm('Delete session in slot ' + slot + '?')) return;
            try {
                await apiFetch(API + '/api/session?slot=' + slot, {method:'DELETE'});
                fetchSessions();
            } catch (e) { alert('Delete failed: ' + e.message); }
        }

        // Initial draw of charts (will show "Collecting data..." until data arrives)
        setTimeout(() => { drawChart(); drawAmbientChart(); }, 100);

        // Load saved sessions
        setTimeout(fetchSessions, 1500);

        // Store interval IDs for cleanup on page hide/reload
        pollIntervals.push(setInterval(fetchStatus, 2000));
        pollIntervals.push(setInterval(fetchHistory, 60000));
        pollIntervals.push(setInterval(fetchLogs, 3000));

        window.addEventListener('resize', function() { drawChart(); drawAmbientChart(); });
    </script>
</body>
</html>
)rawliteral";

void web_server_init(void) {
    // Load configurable auto-shutoff from storage
    uint8_t hours = storage_get_auto_shutoff_hours();
    autoShutoffMs = (unsigned long)hours * 3600000UL;

    setupRoutes();
    sys_log(LOG_INFO, "WebServer initialized (auto-shutoff %uh)", hours);
}

void web_server_start(void) {
    if (!serverRunning) {
        server.begin();
        serverRunning = true;
        sys_log(LOG_INFO, "WebServer started");
    }
}

void web_server_stop(void) {
    if (serverRunning) {
        server.end();
        serverRunning = false;
        sys_log(LOG_INFO, "WebServer stopped");
    }
}

bool web_server_is_running(void) {
    return serverRunning;
}

static void setupRoutes(void) {
    // Serve main page directly from PROGMEM (flash) without heap copy.
    // send_P() streams the content in chunks, avoiding a ~50KB heap allocation
    // that would crash on the ESP32-C3's limited RAM.
    server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->send(200, "text/html", (const uint8_t*)index_html, sizeof(index_html) - 1);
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

    // API: List saved sessions
    server.on("/api/sessions", HTTP_GET, [](AsyncWebServerRequest* request) {
        String json = "{\"slots\":[";
        for (uint8_t i = 0; i < SESSION_SLOT_COUNT; i++) {
            if (i > 0) json += ',';
            SessionHeader hdr;
            if (session_get_header(i, &hdr)) {
                json += "{\"slot\":";
                json += i;
                json += ",\"epoch\":";
                json += hdr.startEpoch;
                json += ",\"entries\":";
                json += hdr.entryCount;
                json += ",\"intervalMs\":";
                json += hdr.intervalMs;
                json += ",\"durationMin\":";
                json += (uint32_t)(hdr.entryCount * hdr.intervalMs / 60000);
                json += '}';
            } else {
                json += "{\"slot\":";
                json += i;
                json += ",\"empty\":true}";
            }
        }
        json += "]}";
        request->send(200, "application/json", json);
    });

    // API: Get saved session data (chunked to avoid heap exhaustion)
    server.on("/api/session", HTTP_GET, [](AsyncWebServerRequest* request) {
        if (!request->hasParam("slot")) {
            request->send(400, "application/json", "{\"error\":\"Missing slot\"}");
            return;
        }
        uint8_t slot = request->getParam("slot")->value().toInt();
        if (slot >= SESSION_SLOT_COUNT) {
            request->send(400, "application/json", "{\"error\":\"Invalid slot\"}");
            return;
        }
        SessionHeader hdr;
        if (!session_get_header(slot, &hdr)) {
            request->send(404, "application/json", "{\"error\":\"Slot empty\"}");
            return;
        }

        // Capture slot in a static for the chunked callback
        static uint8_t activeSlot;
        static SessionHeader activeHdr;
        static uint16_t sessionIdx;
        static uint8_t sessionPhase;
        activeSlot = slot;
        activeHdr = hdr;

        AsyncWebServerResponse* response = request->beginChunkedResponse(
            "application/json",
            [](uint8_t* buffer, size_t maxLen, size_t index) -> size_t {
                char* buf = (char*)buffer;
                size_t written = 0;

                if (index == 0) {
                    sessionIdx = 0;
                    sessionPhase = 0;
                }

                // Phase 0: header
                if (sessionPhase == 0) {
                    int n = snprintf(buf, maxLen,
                        "{\"epoch\":%u,\"intervalMs\":%u,\"data\":[",
                        activeHdr.startEpoch, activeHdr.intervalMs);
                    written += n;
                    sessionPhase = 1;
                }

                // Phase 1: entries
                while (sessionPhase == 1 && sessionIdx < activeHdr.entryCount && (maxLen - written) > 80) {
                    TempHistoryEntry entry;
                    if (!session_get_entry(activeSlot, sessionIdx, &entry)) {
                        sessionIdx++;
                        continue;
                    }
                    int pct = (int)(entry.peltierDuty * 100.0f / 255.0f + 0.5f);
                    if (entry.peltierMode == 2) pct = -pct;
                    else if (entry.peltierMode == 0) pct = 0;
                    int n;
                    if (isnan(entry.temperature)) {
                        if (!isnan(entry.ambient)) {
                            n = snprintf(buf + written, maxLen - written,
                                "%s{\"t\":null,\"g\":%.1f,\"p\":%d,\"o\":%d,\"a\":%.1f}",
                                sessionIdx > 0 ? "," : "", entry.target, pct, entry.occupied, entry.ambient);
                        } else {
                            n = snprintf(buf + written, maxLen - written,
                                "%s{\"t\":null,\"g\":%.1f,\"p\":%d,\"o\":%d}",
                                sessionIdx > 0 ? "," : "", entry.target, pct, entry.occupied);
                        }
                    } else if (!isnan(entry.ambient)) {
                        n = snprintf(buf + written, maxLen - written,
                            "%s{\"t\":%.1f,\"g\":%.1f,\"p\":%d,\"o\":%d,\"a\":%.1f}",
                            sessionIdx > 0 ? "," : "", entry.temperature, entry.target, pct, entry.occupied, entry.ambient);
                    } else {
                        n = snprintf(buf + written, maxLen - written,
                            "%s{\"t\":%.1f,\"g\":%.1f,\"p\":%d,\"o\":%d}",
                            sessionIdx > 0 ? "," : "", entry.temperature, entry.target, pct, entry.occupied);
                    }
                    written += n;
                    sessionIdx++;
                }
                if (sessionIdx >= activeHdr.entryCount && sessionPhase == 1) {
                    sessionPhase = 2;
                }

                // Phase 2: close
                if (sessionPhase == 2 && (maxLen - written) > 3) {
                    memcpy(buf + written, "]}", 2);
                    written += 2;
                    sessionPhase = 3;
                }

                if (sessionPhase == 3) return written;
                return written;
            });
        request->send(response);
    });

    // API: Delete saved session
    server.on("/api/session", HTTP_DELETE, [](AsyncWebServerRequest* request) {
        if (!request->hasParam("slot")) {
            request->send(400, "application/json", "{\"error\":\"Missing slot\"}");
            return;
        }
        uint8_t slot = request->getParam("slot")->value().toInt();
        if (slot >= SESSION_SLOT_COUNT) {
            request->send(400, "application/json", "{\"error\":\"Invalid slot\"}");
            return;
        }
        session_delete(slot);
        request->send(200, "application/json", "{\"success\":true}");
    });

    // API: Get sensor list
    server.on("/api/sensors", HTTP_GET, [](AsyncWebServerRequest* request) {
        String response = "[";
        uint8_t count = temperature_get_sensor_count();
        for (uint8_t i = 0; i < count; i++) {
            SensorInfo info;
            if (!temperature_get_sensor_info(i, &info)) continue;
            if (i > 0) response += ',';
            char addr[24];
            temperature_format_address(info.address, addr, sizeof(addr));
            const char* roleStr = info.role == SENSOR_ROLE_PRIMARY ? "primary" :
                                  info.role == SENSOR_ROLE_AMBIENT ? "ambient" : "none";
            response += "{\"addr\":\"";
            response += addr;
            response += "\",\"temperature\":";
            response += isnan(info.temperature) ? "null" : String(info.temperature, 1);
            response += ",\"role\":\"";
            response += roleStr;
            response += "\",\"connected\":";
            response += info.connected ? "true" : "false";
            response += '}';
        }
        response += "]";
        request->send(200, "application/json", response);
    });

    // API: Set sensor role
    server.on("/api/sensors", HTTP_POST, [](AsyncWebServerRequest* request) {},
        NULL, [](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t, size_t) {
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
                return;
            }
            const char* addrStr = doc["addr"] | "";
            const char* roleStr = doc["role"] | "none";

            // Parse address from "XX:XX:XX:XX:XX:XX:XX:XX"
            uint8_t addr[8];
            if (strlen(addrStr) < 23) {
                request->send(400, "application/json", "{\"error\":\"Invalid address\"}");
                return;
            }
            for (int i = 0; i < 8; i++) {
                addr[i] = (uint8_t)strtoul(addrStr + i * 3, NULL, 16);
            }

            SensorRole role = SENSOR_ROLE_NONE;
            if (strcmp(roleStr, "primary") == 0) role = SENSOR_ROLE_PRIMARY;
            else if (strcmp(roleStr, "ambient") == 0) role = SENSOR_ROLE_AMBIENT;

            temperature_set_role(addr, role);
            request->send(200, "application/json", "{\"success\":true}");
        });

    // API: Get custom profile
    // API: End pre-warm and start profile (register before /api/profile to avoid prefix match)
    server.on("/api/profile/start", HTTP_POST, [](AsyncWebServerRequest* request) {},
        NULL, [](AsyncWebServerRequest* request, uint8_t*, size_t, size_t, size_t) {
            custom_profile_end_prewarm();
            pid_set_occupied(true);
            request->send(200, "application/json", "{\"success\":true}");
        });

    // API: Toggle bed occupied state (for steady-temp mode)
    server.on("/api/occupied", HTTP_POST, [](AsyncWebServerRequest* request) {},
        NULL, [](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t, size_t) {
            StaticJsonDocument<64> doc;
            if (len > 0 && deserializeJson(doc, data, len) == DeserializationError::Ok && doc["occupied"].is<bool>()) {
                pid_set_occupied(doc["occupied"].as<bool>());
            } else {
                pid_set_occupied(!pid_get_occupied());
            }
            request->send(200, "application/json", "{\"success\":true}");
        });

    server.on("/api/profile", HTTP_GET, handleGetProfile);

    // API: Set custom profile
    server.on("/api/profile", HTTP_POST, [](AsyncWebServerRequest* request) {},
        NULL, handleSetProfile);

    // API: Get all profiles
    server.on("/api/profiles", HTTP_GET, handleGetProfiles);

    // API: Set active profile
    server.on("/api/profiles/active", HTTP_POST, [](AsyncWebServerRequest* request) {},
        NULL, handleSetActiveProfile);

    // API: FF curve scan
    server.on("/api/ffscan", HTTP_GET, [](AsyncWebServerRequest* request) {
        FFScanStatus st;
        ff_scan_get_status(&st);

        String response;
        response.reserve(512);
        response = "{\"running\":";
        response += st.running ? "true" : "false";
        response += ",\"done\":";
        response += st.done ? "true" : "false";
        response += ",\"phase\":\"";
        response += st.phase;
        response += "\",\"currentStep\":";
        response += st.currentStep;
        response += ",\"totalSteps\":";
        response += st.totalSteps;
        response += ",\"phaseRemainingSec\":";
        response += st.phaseRemainingSec;
        response += ",\"results\":[";

        FFScanPoint pts[FF_SCAN_MAX_POINTS];
        uint8_t count = ff_scan_get_results(pts, FF_SCAN_MAX_POINTS);
        for (uint8_t i = 0; i < count; i++) {
            if (i > 0) response += ',';
            response += "{\"target\":";
            response += String(pts[i].target, 1);
            response += ",\"pwr\":";
            response += String(pts[i].avgPower, 1);
            response += ",\"amb\":";
            response += isnan(pts[i].avgAmbient) ? "null" : String(pts[i].avgAmbient, 1);
            response += ",\"temp\":";
            response += isnan(pts[i].avgTemp) ? "null" : String(pts[i].avgTemp, 1);
            response += ",\"ff\":";
            response += isnan(pts[i].ff) ? "null" : String(pts[i].ff, 2);
            response += ",\"n\":";
            response += pts[i].samples;
            response += '}';
        }
        response += "]}";
        request->send(200, "application/json", response);
    });

    server.on("/api/ffscan", HTTP_POST, [](AsyncWebServerRequest* request) {},
        NULL, [](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
        (void)index; (void)total;
        JsonDocument doc;
        if (deserializeJson(doc, data, len)) {
            request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
            return;
        }
        const char* action = doc["action"];
        if (!action) {
            request->send(400, "application/json", "{\"error\":\"Missing action\"}");
            return;
        }
        if (strcmp(action, "stop") == 0) {
            ff_scan_stop();
            request->send(200, "application/json", "{\"success\":true}");
            return;
        }
        if (strcmp(action, "start") == 0) {
            float from = doc["from"] | 18.0f;
            float to = doc["to"] | 30.0f;
            float step = doc["step"] | 1.0f;
            uint32_t settle = doc["settle"] | (uint32_t)5;
            uint32_t measure = doc["measure"] | (uint32_t)2;
            if (ff_scan_start(from, to, step, settle, measure)) {
                request->send(200, "application/json", "{\"success\":true}");
            } else {
                request->send(400, "application/json", "{\"error\":\"Scan already running or invalid params\"}");
            }
            return;
        }
        request->send(400, "application/json", "{\"error\":\"Unknown action\"}");
    });

    // API: Get system logs
    server.on("/api/logs", HTTP_GET, [](AsyncWebServerRequest* request) {
        uint32_t afterIndex = 0;
        if (request->hasParam("after")) {
            afterIndex = request->getParam("after")->value().toInt();
        }
        String json;
        sys_log_get_json(afterIndex, json);
        request->send(200, "application/json", json);
    });

    // API: Get persistent logs (WARN/ERROR across reboots)
    server.on("/api/logs/persistent", HTTP_GET, [](AsyncWebServerRequest* request) {
        String json;
        sys_log_get_persistent_json(json);
        request->send(200, "application/json", json);
    });

    // API: Clear persistent logs
    server.on("/api/logs/persistent", HTTP_DELETE, [](AsyncWebServerRequest* request) {
        sys_log_clear_persistent();
        request->send(200, "application/json", "{\"success\":true}");
    });

    // OTA firmware update page
    server.on("/update", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->send(200, "text/html",
            "<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
            "<title>Firmware Update</title>"
            "<style>"
            "body{font-family:-apple-system,system-ui,sans-serif;background:#1a1a2e;color:#e0e0e0;margin:0;padding:20px;display:flex;justify-content:center;align-items:center;min-height:100vh}"
            ".card{background:#16213e;border-radius:16px;padding:32px;max-width:400px;width:100%;box-shadow:0 4px 24px rgba(0,0,0,.3)}"
            "h2{margin:0 0 8px;color:#fff}p{color:#888;margin:0 0 24px;font-size:14px}"
            "input[type=file]{display:none}"
            ".file-label{display:block;padding:16px;border:2px dashed #333;border-radius:12px;text-align:center;cursor:pointer;margin-bottom:16px;transition:.2s}"
            ".file-label:hover{border-color:#4fc3f7;color:#4fc3f7}"
            ".file-label.has-file{border-color:#4fc3f7;color:#4fc3f7}"
            "button{width:100%;padding:14px;background:#4fc3f7;color:#000;border:none;border-radius:12px;font-size:16px;font-weight:600;cursor:pointer}"
            "button:disabled{background:#333;color:#666;cursor:not-allowed}"
            ".progress{display:none;margin-top:16px}.bar-bg{background:#333;border-radius:8px;height:8px;overflow:hidden}"
            ".bar{background:#4fc3f7;height:100%;width:0;border-radius:8px;transition:width .3s}"
            ".status{text-align:center;margin-top:12px;font-size:14px;color:#888}"
            ".back{display:inline-block;margin-bottom:16px;color:#4fc3f7;text-decoration:none;font-size:14px}"
            "</style></head><body><div class='card'>"
            "<a class='back' href='/'>&#8592; Back</a>"
            "<h2>Firmware Update</h2><p>Upload a .bin firmware file to update the device.</p>"
            "<form id='f' method='POST' action='/update' enctype='multipart/form-data'>"
            "<label class='file-label' id='fl'>Choose firmware file (.bin)"
            "<input type='file' name='update' id='fi' accept='.bin'>"
            "</label>"
            "<button type='submit' id='btn' disabled>Upload &amp; Install</button>"
            "</form>"
            "<div class='progress' id='prog'><div class='bar-bg'><div class='bar' id='bar'></div></div><div class='status' id='st'>Uploading...</div></div>"
            "<script>"
            "var fi=document.getElementById('fi'),fl=document.getElementById('fl'),btn=document.getElementById('btn'),prog=document.getElementById('prog'),bar=document.getElementById('bar'),st=document.getElementById('st');"
            "fi.onchange=function(){var n=this.files[0]?this.files[0].name:'';fl.textContent=n||'Choose firmware file (.bin)';fl.classList.toggle('has-file',!!n);btn.disabled=!n;};"
            "document.getElementById('f').onsubmit=function(e){e.preventDefault();var f=fi.files[0];if(!f)return;"
            "var fd=new FormData();fd.append('update',f);"
            "var x=new XMLHttpRequest();"
            "prog.style.display='block';btn.disabled=true;"
            "x.upload.onprogress=function(e){if(e.lengthComputable){var p=Math.round(e.loaded/e.total*100);bar.style.width=p+'%';st.textContent='Uploading... '+p+'%'}};"
            "x.onload=function(){if(x.status==200){st.textContent='Update successful! Restarting...';bar.style.width='100%';setTimeout(function(){window.location='/'},10000)}else{st.textContent='Update failed: '+(x.responseText||'Unknown error');btn.disabled=false}};"
            "x.onerror=function(){st.textContent='Upload failed - connection error';btn.disabled=false;};"
            "x.open('POST','/update');x.send(fd);};"
            "</script></div></body></html>"
        );
    });

    // OTA firmware upload handler
    server.on("/update", HTTP_POST,
        // Response handler (called after upload completes)
        [](AsyncWebServerRequest* request) {
            bool success = !Update.hasError();
            request->send(success ? 200 : 500, "text/plain",
                success ? "Update successful! Restarting..." : "Update failed!");
            if (success) {
                sys_log(LOG_INFO, "OTA update successful, restarting...");
                delay(1000);
                ESP.restart();
            }
        },
        // Upload handler (called for each chunk)
        [](AsyncWebServerRequest* request, const String& filename, size_t index, uint8_t* data, size_t len, bool final) {
            if (index == 0) {
                sys_log(LOG_INFO, "OTA update starting: %s", filename.c_str());
                if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
                    sys_log(LOG_ERROR, "OTA begin failed: %s", Update.errorString());
                }
            }
            if (Update.isRunning()) {
                if (Update.write(data, len) != len) {
                    sys_log(LOG_ERROR, "OTA write failed: %s", Update.errorString());
                }
            }
            if (final) {
                if (Update.end(true)) {
                    sys_log(LOG_INFO, "OTA update complete: %u bytes", index + len);
                } else {
                    sys_log(LOG_ERROR, "OTA end failed: %s", Update.errorString());
                }
            }
        }
    );

    // Captive portal detection endpoints - respond with redirect to our page
    // Android
    server.on("/generate_204", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->redirect("http://192.168.4.1/");
    });
    server.on("/gen_204", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->redirect("http://192.168.4.1/");
    });
    // iOS / macOS
    server.on("/hotspot-detect.html", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->redirect("http://192.168.4.1/");
    });
    // Windows
    server.on("/connecttest.txt", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->redirect("http://192.168.4.1/");
    });

    // 404 handler - in AP mode, redirect to main page (captive portal fallback)
    server.onNotFound([](AsyncWebServerRequest* request) {
        if (wifi_get_state() == WIFI_STATE_AP_MODE) {
            request->redirect("http://192.168.4.1/");
        } else {
            request->send(404, "application/json", "{\"error\":\"Not found\"}");
        }
    });
}

static void handleGetStatus(AsyncWebServerRequest* request) {
    JsonDocument doc;

    doc["temperature"] = temperature_get_cached();
    float ambTemp = temperature_get_ambient();
    if (!isnan(ambTemp)) {
        doc["ambientTemp"] = ambTemp;
        doc["ambientEma"] = pid_get_ambient_ema();
    }
    doc["target"] = pid_get_setpoint();
    doc["mode"] = (int)currentMode;

    ActuatorState state = actuators_get_state();
    doc["peltier"]["mode"] = (int)state.peltierMode;
    doc["peltier"]["duty"] = state.peltierDuty;
    float ff, pt, it, dt; bool bb;
    pid_get_terms(&ff, &pt, &it, &dt, &bb);
    doc["peltier"]["ff"] = ff;
    doc["peltier"]["p"] = pt;
    doc["peltier"]["i"] = it;
    doc["peltier"]["d"] = dt;
    doc["peltier"]["bb"] = bb;
    doc["fan"] = state.fanOn;
    doc["pump"] = state.pumpOn;
    doc["pumpRpm"] = state.pumpRpm;
    doc["pumpFailed"] = state.pumpFailed;
    doc["enabled"] = state.enabled;

    // Session time remaining (for auto-shutoff display)
    // Uses lastActivityTime to match actual shutoff logic in pidTask
    if (lastActivityTime > 0 && currentMode == MODE_ON) {
        unsigned long elapsed = millis() - lastActivityTime;
        if (elapsed < autoShutoffMs) {
            doc["sessionRemaining"] = (autoShutoffMs - elapsed) / 60000;  // Minutes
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
    doc["profile"]["preWarming"] = custom_profile_is_prewarming();
    doc["profile"]["index"] = activeIdx;
    doc["profile"]["name"] = profile.name;
    doc["profile"]["mode"] = (int)profile.mode;
    doc["profile"]["wakeHour"] = profile.wakeHour;
    doc["profile"]["wakeMinute"] = profile.wakeMinute;
    doc["profile"]["progress"] = custom_profile_get_progress();

    doc["occupied"] = pid_get_occupied();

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
        sys_log(LOG_INFO, "Target changed - activity ping");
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

        // Track session for auto-shutoff
        if (newMode == MODE_ON && currentMode == MODE_OFF) {
            lastActivityTime = millis();  // Ping: starting session counts as activity
            bool preWarm = doc["preWarm"] | false;
            bool inBed = doc["inBed"] | false;
            custom_profile_start_session(preWarm);
            pid_set_occupied(inBed);
            session_mark_start();
            sys_log(LOG_INFO, "Session started - 12h auto-shutoff active");
        } else if (newMode == MODE_OFF) {
            // Save session before stopping
            session_save();
            // Stopping session = IMMEDIATE shutoff (no lingering heat)
            lastActivityTime = 0;  // Clear activity to prevent restart
            actuators_enable(false);
            pid_enable(false);
            pid_set_occupied(false);
            sys_log(LOG_INFO, "Session stopped - heating disabled");
        }

        currentMode = newMode;
        storage_set_mode((uint8_t)currentMode);

        // For MODE_OFF, disable immediately for safety
        // For MODE_ON, pidTask enables actuators on next cycle
        if (currentMode == MODE_OFF) {
            actuators_enable(false);
            pid_enable(false);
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

    float tMin, tMax;
    pid_get_temp_limits(&tMin, &tMax);
    doc["tempLimits"]["min"] = tMin;
    doc["tempLimits"]["max"] = tMax;

    // Timezone
    char tz[64];
    scheduler_get_timezone(tz, sizeof(tz));
    doc["timezone"] = tz;

    // Pump safety bypass
    doc["pumpSafetyBypassed"] = pump_safety_get_bypass();

    // Peltier polarity swap
    doc["peltierSwapped"] = peltier_get_swapped();

    // Alarm timings
    ThermalAlarmConfig alarmCfg;
    thermal_alarm_get(&alarmCfg);
    doc["alarm"]["preMinutes"] = alarmCfg.rampMinutes;
    doc["alarm"]["shutoffMinutes"] = alarmCfg.shutoffMinutes;

    // Alarm pin
    bool pinEn; uint16_t pinDur;
    storage_get_alarm_pin(&pinEn, &pinDur);
    doc["alarm"]["pinEnabled"] = pinEn;
    doc["alarm"]["pinDuration"] = pinDur;
    doc["alarm"]["pinSnooze"] = 5;  // Fixed snooze value (snooze just dismisses alarm)

    // Session auto-shutoff
    doc["session"]["autoShutoffHours"] = (uint8_t)(autoShutoffMs / 3600000UL);

    // Pump runoff
    doc["pump"]["runoffSeconds"] = actuators_get_runoff_ms() / 1000;

    // Control settings
    doc["control"]["switchover"] = pid_get_switchover();
    float ffH, ffC;
    pid_get_feedforward(&ffH, &ffC);
    doc["control"]["ffHeat"] = ffH / 2.55f;  // Convert output-units to %/°C
    doc["control"]["ffCool"] = ffC / 2.55f;
    doc["control"]["ambient"] = pid_get_ambient();
    doc["control"]["bodyHeat"] = pid_get_body_heat();
    doc["control"]["integralClamp"] = pid_get_integral_clamp();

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

    if (doc["tempLimits"].is<JsonObject>()) {
        float tMin = doc["tempLimits"]["min"] | TEMP_MIN;
        float tMax = doc["tempLimits"]["max"] | TEMP_MAX;
        // Sanity: min must be below max and within hardware safety bounds
        if (tMin >= TEMP_SAFE_MIN && tMax <= TEMP_SAFE_MAX && tMin < tMax) {
            pid_set_temp_limits(tMin, tMax);
            storage_set_temp_limits(tMin, tMax);
        }
    }

    if (doc["pumpSafetyBypassed"].is<bool>()) {
        bool bypass = doc["pumpSafetyBypassed"];
        pump_safety_set_bypass(bypass);
        storage_set_pump_safety_bypass(bypass);
    }

    if (doc["peltierSwapped"].is<bool>()) {
        bool swapped = doc["peltierSwapped"];
        peltier_set_swapped(swapped);
        storage_set_peltier_swapped(swapped);
    }

    if (doc["alarm"].is<JsonObject>()) {
        JsonObject alarm = doc["alarm"];
        if (alarm["preMinutes"].is<int>() || alarm["shutoffMinutes"].is<int>()) {
            uint8_t rampMin = alarm["preMinutes"] | THERMAL_ALARM_RAMP_MINUTES;
            uint8_t shutoffMin = alarm["shutoffMinutes"] | THERMAL_ALARM_SHUTOFF_MINUTES;
            thermal_alarm_set_timings(rampMin, shutoffMin);
        }
        if (alarm["pinEnabled"].is<bool>() || alarm["pinDuration"].is<int>()) {
            bool pinEn = alarm["pinEnabled"] | false;
            uint16_t pinDur = alarm["pinDuration"] | (uint16_t)60;
            thermal_alarm_set_pin_config(pinEn, pinDur, 5);
        }
    }

    if (doc["session"].is<JsonObject>()) {
        uint8_t hours = doc["session"]["autoShutoffHours"] | (uint8_t)12;
        if (hours < 1) hours = 1;
        if (hours > 24) hours = 24;
        autoShutoffMs = (unsigned long)hours * 3600000UL;
        storage_set_auto_shutoff_hours(hours);
    }

    if (doc["pump"].is<JsonObject>()) {
        uint32_t runoffSec = doc["pump"]["runoffSeconds"] | (uint32_t)30;
        if (runoffSec < 5) runoffSec = 5;
        if (runoffSec > 300) runoffSec = 300;
        actuators_set_runoff_ms(runoffSec * 1000UL);
        storage_set_pump_runoff_ms(runoffSec * 1000UL);
    }

    if (doc["control"].is<JsonObject>()) {
        JsonObject ctrl = doc["control"];
        if (ctrl["switchover"].is<float>() || ctrl["switchover"].is<int>()) {
            float sw = ctrl["switchover"] | 2.5f;
            pid_set_switchover(sw);
            storage_set_switchover(sw);
        }
        if (ctrl["ffHeat"].is<float>() || ctrl["ffHeat"].is<int>() ||
            ctrl["ffCool"].is<float>() || ctrl["ffCool"].is<int>()) {
            float ffHeatPct = ctrl["ffHeat"] | 0.0f;
            float ffCoolPct = ctrl["ffCool"] | 0.0f;
            float ffHeatGain = ffHeatPct * 2.55f;
            float ffCoolGain = ffCoolPct * 2.55f;
            pid_set_feedforward(ffHeatGain, ffCoolGain);
            storage_set_feedforward(ffHeatGain, ffCoolGain);
        }
        if (ctrl["ambient"].is<float>() || ctrl["ambient"].is<int>()) {
            float amb = ctrl["ambient"] | 20.0f;
            pid_set_ambient(amb);
            storage_set_ambient(amb);
        }
        if (ctrl["bodyHeat"].is<float>() || ctrl["bodyHeat"].is<int>()) {
            float bh = ctrl["bodyHeat"] | 14.0f;
            pid_set_body_heat(bh);
            storage_set_body_heat(bh);
        }
        if (ctrl["integralClamp"].is<float>() || ctrl["integralClamp"].is<int>()) {
            float clamp = ctrl["integralClamp"] | 0.3f;
            pid_set_integral_clamp(clamp);
            storage_set_integral_clamp(clamp);
        }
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

// Chunked history response state — avoids building a 150KB+ String on heap.
// Instead, streams JSON in ~1KB chunks using the AsyncWebServer chunked API.
struct HistoryChunkState {
    size_t tempCount;
    size_t tempIndex;
    size_t ambientCount;
    size_t ambientIndex;
    uint8_t phase;  // 0=header, 1=temp entries, 2=ambient header, 3=ambient entries, 4=done
};

static size_t historyChunkCallback(uint8_t* buffer, size_t maxLen, size_t index) {
    // The state is stored in a static — only one history request at a time
    static HistoryChunkState st;
    char* buf = (char*)buffer;
    size_t written = 0;

    if (index == 0) {
        st.tempCount = temp_history_get_count();
        st.tempIndex = 0;
        st.ambientCount = ambient_history_get_count();
        st.ambientIndex = 0;
        st.phase = 0;
    }

    // Phase 0: JSON header
    if (st.phase == 0) {
        int n = snprintf(buf + written, maxLen - written,
                         "{\"intervalMs\":%d,\"data\":[", TEMP_HISTORY_INTERVAL_MS);
        written += n;
        st.phase = 1;
    }

    // Phase 1: temperature entries
    while (st.phase == 1 && st.tempIndex < st.tempCount && (maxLen - written) > 80) {
        TempHistoryEntry entry;
        if (!temp_history_get_entry(st.tempIndex, &entry)) {
            st.tempIndex++;
            continue;
        }
        int pct = (int)(entry.peltierDuty * 100.0f / 255.0f + 0.5f);
        if (entry.peltierMode == 2) pct = -pct;
        else if (entry.peltierMode == 0) pct = 0;

        int n;
        if (isnan(entry.temperature)) {
            if (!isnan(entry.ambient)) {
                n = snprintf(buf + written, maxLen - written,
                    "%s{\"t\":null,\"g\":%.1f,\"p\":%d,\"o\":%d,\"a\":%.1f}",
                    st.tempIndex > 0 ? "," : "", entry.target, pct, entry.occupied, entry.ambient);
            } else {
                n = snprintf(buf + written, maxLen - written,
                    "%s{\"t\":null,\"g\":%.1f,\"p\":%d,\"o\":%d}",
                    st.tempIndex > 0 ? "," : "", entry.target, pct, entry.occupied);
            }
        } else if (!isnan(entry.ambient)) {
            n = snprintf(buf + written, maxLen - written,
                "%s{\"t\":%.1f,\"g\":%.1f,\"p\":%d,\"o\":%d,\"a\":%.1f}",
                st.tempIndex > 0 ? "," : "", entry.temperature, entry.target, pct, entry.occupied, entry.ambient);
        } else {
            n = snprintf(buf + written, maxLen - written,
                "%s{\"t\":%.1f,\"g\":%.1f,\"p\":%d,\"o\":%d}",
                st.tempIndex > 0 ? "," : "", entry.temperature, entry.target, pct, entry.occupied);
        }
        written += n;
        st.tempIndex++;
    }
    if (st.tempIndex >= st.tempCount && st.phase == 1) {
        st.phase = 2;
    }

    // Phase 2: ambient header
    if (st.phase == 2 && (maxLen - written) > 60) {
        int n = snprintf(buf + written, maxLen - written,
                         "],\"ambientIntervalMs\":%d,\"ambient\":[", AMBIENT_HISTORY_INTERVAL_MS);
        written += n;
        st.phase = 3;
    }

    // Phase 3: ambient entries
    while (st.phase == 3 && st.ambientIndex < st.ambientCount && (maxLen - written) > 20) {
        float ambTemp;
        if (ambient_history_get_entry(st.ambientIndex, &ambTemp)) {
            int n;
            if (isnan(ambTemp)) {
                n = snprintf(buf + written, maxLen - written,
                    "%snull", st.ambientIndex > 0 ? "," : "");
            } else {
                n = snprintf(buf + written, maxLen - written,
                    "%s%.1f", st.ambientIndex > 0 ? "," : "", ambTemp);
            }
            written += n;
        }
        st.ambientIndex++;
    }
    if (st.ambientIndex >= st.ambientCount && st.phase == 3) {
        st.phase = 4;
    }

    // Phase 4: closing
    if (st.phase == 4 && (maxLen - written) > 3) {
        memcpy(buf + written, "]}", 2);
        written += 2;
        st.phase = 5;
    }

    // Phase 5: done
    if (st.phase == 5) {
        return written;  // final chunk
    }

    // Return 0 only when truly done (phase 5 with written=0)
    return written;
}

static void handleGetHistory(AsyncWebServerRequest* request) {
    AsyncWebServerResponse* response = request->beginChunkedResponse(
        "application/json", historyChunkCallback);
    request->send(response);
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

    uint8_t activeIdx = custom_profile_get_active();
    doc["activeIndex"] = activeIdx;

    JsonArray arr = doc["profiles"].to<JsonArray>();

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
        lastActivityTime = 0;
        pid_set_occupied(false);
    } else if (mode == MODE_ON && currentMode == MODE_OFF) {
        // Starting session (e.g., restored from NVS on boot)
        lastActivityTime = millis();
    }
    currentMode = mode;
}

// Last activity time for heartbeat auto-shutoff
unsigned long web_server_get_last_activity(void) {
    return lastActivityTime;
}

unsigned long web_server_get_auto_shutoff_ms(void) {
    return autoShutoffMs;
}

void web_server_set_auto_shutoff_ms(unsigned long ms) {
    autoShutoffMs = ms;
}

