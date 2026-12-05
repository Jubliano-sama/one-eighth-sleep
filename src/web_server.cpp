#include <atomic>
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
#include "history_stream.h"
#include "sleep_session.h"
#include "sys_log.h"
#include "crash_log.h"
#include "ff_scan.h"
#include "temp_safety.h"

#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <Update.h>

static AsyncWebServer server(HTTP_PORT);
static bool serverRunning = false;

// Forward declarations
static void setupRoutes(void);
static void handleGetStatus(AsyncWebServerRequest* request);
static void handleSetTarget(AsyncWebServerRequest* request, JsonVariantConst doc);
static void handleSetMode(AsyncWebServerRequest* request, JsonVariantConst doc);
static void handleGetSchedule(AsyncWebServerRequest* request);
static void handleSetSchedule(AsyncWebServerRequest* request, JsonVariantConst doc);
static void handleGetSettings(AsyncWebServerRequest* request);
static void handleSetSettings(AsyncWebServerRequest* request, JsonVariantConst doc);
static void handleSetAlarm(AsyncWebServerRequest* request, JsonVariantConst doc);
static void handleShiftAlarm(AsyncWebServerRequest* request, JsonVariantConst doc);
static void handleSetWifi(AsyncWebServerRequest* request, JsonVariantConst doc);
static void handleFactoryReset(AsyncWebServerRequest* request);
static void handleGetHistory(AsyncWebServerRequest* request);
static void handleGetProfile(AsyncWebServerRequest* request);
static void handleSetProfile(AsyncWebServerRequest* request, JsonVariantConst doc);
static void handleGetProfiles(AsyncWebServerRequest* request);
static void handleSetActiveProfile(AsyncWebServerRequest* request, JsonVariantConst doc);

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
        .power-btn.active { display: none; }
        .power-btn:hover { opacity: 0.8; }
        .slide-stop { position: relative; width: 100%; height: 60px; border-radius: 12px; background: #3d2c1f; margin-top: 15px; overflow: hidden; display: none; touch-action: none; user-select: none; -webkit-user-select: none; }
        .slide-stop.visible { display: block; }
        .slide-stop-track { position: absolute; inset: 0; display: flex; align-items: center; justify-content: center; }
        .slide-stop-label { color: #a89080; font-size: 15px; letter-spacing: 1px; pointer-events: none; transition: opacity 0.3s; }
        .slide-stop-thumb { position: absolute; left: 4px; top: 4px; width: 52px; height: 52px; border-radius: 10px; background: #f5a623; display: flex; align-items: center; justify-content: center; cursor: grab; transition: left 0.15s ease, background 0.2s; z-index: 2; }
        .slide-stop-thumb.dragging { transition: none; cursor: grabbing; }
        .slide-stop-thumb svg { width: 24px; height: 24px; fill: #1a1512; }
        .slide-stop-fill { position: absolute; left: 0; top: 0; bottom: 0; background: rgba(245,166,35,0.15); border-radius: 12px; pointer-events: none; transition: width 0.15s ease; }
        .slide-stop-fill.dragging { transition: none; }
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
        .profile-copy { background: #1a1512; border: 1px solid #3d2c1f; border-radius: 8px; padding: 10px; margin-bottom: 15px; }
        .profile-copy label { color: #a89080; font-size: 12px; display: block; margin-bottom: 8px; }
        .profile-copy-row { display: flex; gap: 8px; align-items: center; }
        .profile-copy-row select { flex: 1; }
        .profile-copy-row .btn { width: auto; padding: 10px 12px; font-size: 12px; }
        .profile-copy-note { font-size: 11px; color: #7a6a5a; margin-top: 6px; }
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
        .session-actions { display: flex; gap: 8px; margin: 6px 0 12px; }
        .session-actions .btn { flex: 1; width: auto; padding: 12px 6px; min-height: 44px; }
        .session-control-label { color: #a89080; font-size: 13px; margin-top: 10px; }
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

        <div class="warning-banner" id="safetyWarning">Water temperature outside safety limits. Heating and cooling stopped.</div>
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
                <div class="temp-target" id="ambientDisplay" style="color:#888;display:none"><span id="ambientLabel">Room</span>: <span id="ambientTemp">--</span>°C <span id="ambientEmaDisplay" style="font-size:11px;color:#666"></span></div>
            </div>
            <button class="power-btn" id="powerBtn" onclick="togglePower()">Start Sleep</button>
            <div class="slide-stop" id="slideStop">
                <div class="slide-stop-fill" id="slideStopFill"></div>
                <div class="slide-stop-track">
                    <span class="slide-stop-label" id="slideStopLabel">slide to stop</span>
                </div>
                <div class="slide-stop-thumb" id="slideStopThumb">
                    <svg viewBox="0 0 24 24"><path d="M9 18l6-6-6-6"/></svg>
                </div>
            </div>
            <div style="display:flex; gap:10px; margin-top:10px">
                <button class="btn" style="flex:1; background:#3d2c1f; color:#a89080" onclick="openProfileEditorModal()">Profiles</button>
                <button class="btn" style="flex:1; background:#3d2c1f; color:#a89080" onclick="openSettingsModal()">Settings</button>
            </div>
        </div>

        <div class="card" id="clockRecovery" style="display:none" role="status">
            Waiting for the clock to resume your session.
            <button class="btn btn-secondary" onclick="stopSleep()">End interrupted session</button>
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
                <span class="status-value" id="sessionAlarm" aria-live="polite">--</span>
            </div>
            <div id="alarmAdjustment" hidden>
                <div class="session-actions">
                    <button class="btn btn-secondary" id="alarmEarlier" type="button" onclick="shiftAlarm(-15)">15 min earlier</button>
                    <button class="btn btn-secondary" id="alarmLater" type="button" onclick="shiftAlarm(15)">15 min later</button>
                </div>
                <div id="alarmShiftError" class="session-info" role="status"></div>
            </div>
            <div class="status-row">
                <span class="status-label">Auto-off</span>
                <span class="status-value" id="sessionAutoOff">--</span>
            </div>
            <div class="input-group" style="margin-top:12px"><label for="runningProfile">Change session profile</label>
            <select id="runningProfile" onchange="changeRunningProfile(this)"></select></div>
            <div id="profileTimeline" hidden>
                <div class="session-control-label">Profile elapsed · <span id="profileElapsed" style="color:#eee"></span></div>
                <div class="session-actions"><button class="btn btn-secondary" id="shiftBackBtn" onclick="sessionAction('/api/profile/shift',{deltaMinutes:-15})">−15 min</button>
                <button class="btn btn-secondary" id="shiftFwdBtn" onclick="sessionAction('/api/profile/shift',{deltaMinutes:15})">+15 min</button></div>
            </div>
            <div class="session-control-label">Temporary temperature change · 30 min</div>
            <div class="session-actions"><button class="btn btn-secondary" id="coolStep" onclick="sessionAction('/api/warm',{steps:-1})">−0.5°C</button>
            <button class="btn btn-secondary" id="warmStep" onclick="sessionAction('/api/warm',{steps:1})">+0.5°C</button>
            <button class="btn btn-secondary" id="cancelWarm" onclick="sessionAction('/api/warm',{steps:0})">Cancel</button></div>
            <div id="warmStatus" class="session-info" role="status"></div>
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

                    <div class="profile-copy">
                        <label>Copy From</label>
                        <div class="profile-copy-row">
                            <select id="profileCopySource"></select>
                            <button class="btn btn-secondary" id="copyProfileBtn" disabled onclick="copyProfileIntoSelected()">Copy</button>
                        </div>
                        <div class="profile-copy-note">Replaces the selected profile slot with an editable copy.</div>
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
                    <button class="btn" id="saveProfileBtn" disabled onclick="saveProfile()">Save Profile</button>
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
                <button onclick="clearLogDisplay()">Clear view</button>
                <label style="font-size:12px;color:#a89080;cursor:pointer"><input type="checkbox" id="logAutoScroll" checked style="accent-color:#f5a623"> Auto-scroll</label>
            </div>
            <div class="log-area" id="logArea"></div>
            <details style="margin-top:12px" ontoggle="if (this.open) showCrashHistory()">
                <summary>Crash history</summary>
                <pre class="log-area" style="white-space:pre-wrap;overflow-wrap:anywhere" id="crashHistory" role="status"></pre>
                <div class="log-controls">
                    <button onclick="showCrashHistory()">Refresh history</button>
                    <a href="/api/logs/report" download="eightsleep-diagnostics.json">Download diagnostic report</a>
                </div>
            </details>
        </div>

        <div class="card">
            <h2>Saved Sessions</h2>
            <p style="color:#a89080;font-size:12px;margin-bottom:8px">Sleep sessions are auto-saved when stopped. Up to 5 slots.</p>
            <p id="recordingError" role="status"></p>
            <button id="formatStorage" hidden onclick="reinitializeStorage()">Reinitialize recording storage</button>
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
                            <div class="input-group"><label>Kp</label><input type="number" id="pidKp" min="0" max="10000" step="1" value="50"></div>
                            <div class="input-group"><label>Ki</label><input type="number" id="pidKi" min="0" max="10000" step="0.1" value="0.5"></div>
                            <div class="input-group"><label>Kd</label><input type="number" id="pidKd" min="0" max="10000" step="1" value="10"></div>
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
                            <div class="input-group"><label>Pre-alarm (min)</label><input type="number" id="settingAlarmPreMin" min="0" step="1" value="20" max="720"></div>
                            <div class="input-group"><label>Auto-off (min)</label><input type="number" id="settingAlarmShutoffMin" min="0" step="1" value="30" max="720"></div>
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
                            <div class="input-group"><label>Target Min (°C)</label><input type="number" id="settingTempMin" step="0.5" value="5"></div>
                            <div class="input-group"><label>Target Max (°C)</label><input type="number" id="settingTempMax" step="0.5" value="40"></div>
                        </div>
                        <div class="input-row">
                            <div class="input-group"><label>Safety Min (°C)</label><input type="number" id="settingSafetyTempMin" step="0.5" value="5"></div>
                            <div class="input-group"><label>Safety Max (°C)</label><input type="number" id="settingSafetyTempMax" step="0.5" value="45"></div>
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
                    <button class="btn" id="saveSettingsBtn" disabled onclick="saveAllSettings()">Save Settings</button>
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
                        <input type="number" id="modalAlarmTemp" step="0.5" value="22">
                        <span style="color:#a89080">°C</span>
                        <label>Start</label>
                        <input type="number" id="modalAlarmPreMin" min="0" step="1" value="20" oninput="updateModalAlarmOffsetDesc()" max="720">
                        <span style="color:#a89080">min before</span>
                    </div>
                    <p class="step-desc" id="modalAlarmOffsetDesc" style="margin-top:10px">Warming starts 20 min before wake time.</p>
                </div>
            </div>
            <div class="modal-footer">
                <button class="btn btn-secondary" onclick="closeSleepModal()">Cancel</button>
                <span id="sleepNotice" role="status"></span>
                <button id="startNightBtn" class="btn" disabled onclick="startSleepSession()">Start Sleep</button>
            </div>
        </div>
    </div>

    <script>
        const API = '';
        let isOn = false;

        // Abort controller: cancel all pending fetches on page unload/visibility change
        let abortCtrl = new AbortController();
        let pollTimeouts = [];
        let pollIntervals = [];

        // Cancel requests and stop polling when page is hidden or unloading
        function cancelAllRequests() {
            abortCtrl.abort();
            abortCtrl = new AbortController();
            pollTimeouts.forEach(clearTimeout);
            pollTimeouts = [];
            clearInterval(ffPollTimer);
            ffPollTimer = null;
            pollIntervals.forEach(id => clearInterval(id));
            pollIntervals = [];
        }

        window.addEventListener('beforeunload', cancelAllRequests);
        window.addEventListener('pagehide', cancelAllRequests);
        document.addEventListener('visibilitychange', () => {
            if (document.hidden) {
                cancelAllRequests();
            } else {
                cancelAllRequests();
                pollFFScan();
                fetchSettings();
                // Restart polling when page becomes visible again (with stagger)
                pollTimeouts.push(setTimeout(() => { fetchStatus(); pollIntervals.push(setInterval(fetchStatus, 2000)); }, 0));
                pollTimeouts.push(setTimeout(() => { fetchHistory(); pollIntervals.push(setInterval(fetchHistory, 60000)); }, 500));
                pollTimeouts.push(setTimeout(() => { fetchLogs(); pollIntervals.push(setInterval(fetchLogs, 3000)); }, 1000));
            }
        });

        async function apiFetch(url, opts) {
            const res = await fetch(url, { ...opts, signal: abortCtrl.signal });
            if (!res.ok) {
                const error = await res.json().catch(() => ({}));
                throw new Error(error.error || 'Controller returned HTTP ' + res.status);
            }
            return res;
        }

        // In-flight guards: prevent concurrent requests to the same polling endpoint.
        // If the ESP is slow, the next setInterval tick fires while the previous
        // request is still pending, piling up connections and exhausting sockets.
        let _busy = {};
        let _rerun = {};
        function guardedFetch(key, fn, queue = false) {
            if (_busy[key]) {
                if (queue) _rerun[key] = true;
                return Promise.resolve();
            }
            _busy[key] = true;
            return fn().finally(() => {
                _busy[key] = false;
                if (_rerun[key]) {
                    _rerun[key] = false;
                    guardedFetch(key, fn);
                }
            });
        }

        // Modal state
        let sleepModalProfile = 'steady';
        let nightProfiles = [];
        let runningOptionsKey;
        let switchingProfile = false;
        let recordingRevision = null;
        const PROFILE_NAME_MAX = 15;

        // Custom profile state (for editor)
        let customProfile = {
            index: 0,
            name: 'Profile 1',
            mode: 0,  // 0=hour, 1=percent
            bedtimeHour: 22, bedtimeMinute: 0,
            wakeHour: 7, wakeMinute: 0,
            points: []
        };
        let editorRequest = 0;
        let editorReady = false;
        let allProfiles = [];  // Cache of all profile names

        function fetchStatus(queue = false) { return guardedFetch('status', _fetchStatus, queue); }
        async function _fetchStatus() {
            try {
                const res = await apiFetch(API + '/api/status');
                const data = await res.json();

                document.getElementById('currentTemp').textContent = Number.isFinite(data.temperature) ? data.temperature.toFixed(1) : '—';
                document.getElementById('targetTemp').textContent = data.target.toFixed(1);

                // Ambient temperature display (sensor or manual)
                if (Number.isFinite(data.ambientTemp)) {
                    document.getElementById('ambientDisplay').style.display = 'block';
                    document.getElementById('ambientTemp').textContent = data.ambientTemp.toFixed(1);
                    const label = data.ambientSensor ? 'Room' : 'Room (manual)';
                    document.getElementById('ambientLabel').textContent = label;
                    const emaEl = document.getElementById('ambientEmaDisplay');
                    if (Number.isFinite(data.ambientEma)) {
                        emaEl.textContent = '(FF: ' + data.ambientEma.toFixed(1) + ')';
                    }
                } else {
                    document.getElementById('ambientDisplay').style.display = 'none';
                }

                // Pump failure warning
                const warning = document.getElementById('pumpWarning');
                document.getElementById('safetyWarning').style.display = data.safetyTripped ? 'block' : 'none';
                warning.style.display = data.pumpFailed ? 'block' : 'none';

                // Power button state
                isOn = data.mode === 1;
                const btn = document.getElementById('powerBtn');
                btn.textContent = 'Start Sleep';
                btn.disabled = !!data.waitingForClock;
                document.getElementById('clockRecovery').style.display = data.waitingForClock ? 'block' : 'none';
                if (recordingRevision !== data.recordingRevision) fetchSessions();
                document.getElementById('formatStorage').hidden = !data.storageMountFailed;
                document.getElementById('recordingError').textContent = data.recordingError || '';
                const select = document.getElementById('runningProfile');
                if (!switchingProfile && document.activeElement !== select && isOn) {
                    const options = data.profile.options;
                    const key = JSON.stringify(options);
                    if (key !== runningOptionsKey) {
                        select.replaceChildren(new Option('Steady Temp', 'steady'),
                            ...options.map(p => new Option(p.name, p.index)));
                        runningOptionsKey = key;
                    }
                    select.value = data.profile.active ? data.profile.index : 'steady';
                }
                const elapsed = data.profile.elapsedMinutes;
                document.getElementById('profileTimeline').hidden = elapsed < 0;
                if (elapsed >= 0) {
                    document.getElementById('profileElapsed').textContent =
                        (elapsed >= 60 ? Math.floor(elapsed / 60) + 'h ' : '') + elapsed % 60 + 'm';
                    document.getElementById('shiftBackBtn').disabled = elapsed === 0;
                }
                document.getElementById('coolStep').disabled = document.getElementById('warmStep').disabled = !!data.alarm?.active;
                document.getElementById('cancelWarm').hidden = !data.warmSeconds;
                document.getElementById('warmStatus').textContent =
                    (data.alarm?.active ? 'Wake-up warming takes priority' : '') +
                    (data.alarm?.active && data.warmSeconds ? ' · ' : '') +
                    (data.warmSeconds ? (data.warmOffset > 0 ? '+' : '') + data.warmOffset.toFixed(1) +
                     '°C · ' + Math.ceil(data.warmSeconds / 60) + ' min left' : '');
                btn.classList.toggle('active', isOn);
                document.getElementById('slideStop').classList.toggle('visible', isOn);
                if (!isOn) resetSlideThumb();

                // Session card
                const sessionCard = document.getElementById('sessionCard');
                sessionCard.style.display = isOn ? 'block' : 'none';
                const hasSessionAlarm = isOn && data.alarm?.enabled;
                document.getElementById('alarmAdjustment').hidden = !hasSessionAlarm;
                if (!hasSessionAlarm) document.getElementById('alarmShiftError').textContent = '';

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
                        inBedDiv.style.display = 'flex';
                        inBedCheck.checked = data.occupied;
                        inBedDiv.classList.toggle('on', data.occupied);
                    } else {
                        profileEl.textContent = 'Steady temperature';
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
                    if (hasSessionAlarm) {
                        alarmRow.style.display = 'flex';
                        const preText = data.alarm.preMinutes !== undefined ? ' (' + data.alarm.preMinutes + ' min before)' : '';
                        const alarmText =
                            String(data.alarm.hour).padStart(2,'0') + ':' +
                            String(data.alarm.minute).padStart(2,'0') + ' → ' +
                            data.alarm.target.toFixed(1) + '°C' + preText;
                        const alarmValue = document.getElementById('sessionAlarm');
                        if (alarmValue.textContent !== alarmText) alarmValue.textContent = alarmText;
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
                peltierEl.renderTerms();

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
            if (!isOn) {
                openSleepModal();
            }
        }

        async function postJson(path, payload) {
            return apiFetch(API + path, { method: 'POST', headers: {'Content-Type':'application/json'},
                body: JSON.stringify(payload) });
        }

        async function sessionAction(path, payload) {
            try { await postJson(path, payload); }
            catch (e) { alert(e.message); }
            finally { fetchStatus(true); }
        }

        async function shiftAlarm(deltaMinutes) {
            const earlier = document.getElementById('alarmEarlier');
            const later = document.getElementById('alarmLater');
            const error = document.getElementById('alarmShiftError');
            earlier.disabled = later.disabled = true;
            error.textContent = '';
            try { await postJson('/api/alarm/shift', {deltaMinutes}); }
            catch (e) { error.textContent = e.message; }
            finally {
                await fetchStatus(true);
                earlier.disabled = later.disabled = false;
            }
        }

        async function changeRunningProfile(select) {
            switchingProfile = true;
            const custom = select.value !== 'steady';
            select.disabled = true;
            try { await postJson('/api/session/profile', {custom, profileIndex: custom ? Number(select.value) : 0}); }
            catch (e) { alert(e.message); }
            finally {
                select.blur();
                switchingProfile = false;
                select.disabled = false;
                fetchStatus(true);
            }
        }

        async function stopSleep() {
            try { await postJson('/api/mode', {mode: 0}); }
            catch (e) { alert(e.message); }
            finally { fetchStatus(); fetchSessions(); }
        }

        // Slide-to-stop logic
        var slideThumbX = 0;
        (function() {
            const slider = document.getElementById('slideStop');
            const thumb = document.getElementById('slideStopThumb');
            const fill = document.getElementById('slideStopFill');
            const label = document.getElementById('slideStopLabel');
            let dragging = false, startX = 0;
            const pad = 4;

            function getMax() { return slider.offsetWidth - thumb.offsetWidth - pad * 2; }

            function onStart(e) {
                dragging = true;
                slideThumbX = 0;
                startX = (e.touches ? e.touches[0] : e).clientX;
                thumb.classList.add('dragging');
                fill.classList.add('dragging');
            }
            function onMove(e) {
                if (!dragging) return;
                e.preventDefault();
                const x = (e.touches ? e.touches[0] : e).clientX - startX;
                const max = getMax();
                slideThumbX = Math.max(0, Math.min(x, max));
                thumb.style.left = (slideThumbX + pad) + 'px';
                fill.style.width = (slideThumbX + thumb.offsetWidth + pad) + 'px';
                label.style.opacity = 1 - (slideThumbX / max);
            }
            function onEnd() {
                if (!dragging) return;
                dragging = false;
                thumb.classList.remove('dragging');
                fill.classList.remove('dragging');
                if (slideThumbX >= getMax() * 0.85) {
                    stopSleep();
                }
                resetSlideThumb();
            }

            thumb.addEventListener('mousedown', onStart);
            thumb.addEventListener('touchstart', onStart, { passive: true });
            window.addEventListener('mousemove', onMove);
            window.addEventListener('touchmove', onMove, { passive: false });
            window.addEventListener('mouseup', onEnd);
            window.addEventListener('touchend', onEnd);
        })();

        function resetSlideThumb() {
            slideThumbX = 0;
            const thumb = document.getElementById('slideStopThumb');
            const fill = document.getElementById('slideStopFill');
            const label = document.getElementById('slideStopLabel');
            thumb.style.left = '4px';
            fill.style.width = '0px';
            label.style.opacity = 1;
        }

        // Modal functions
        let nightRequest = 0;
        let setupReady = false;

        async function openSleepModal() {
            const id = ++nightRequest;
            setupReady = false;
            const el = name => document.getElementById(name);
            el('sleepModal').style.display = 'flex';
            el('sleepModal').querySelector('.modal-body').hidden = true;
            el('startNightBtn').disabled = true;
            el('sleepNotice').textContent = 'Loading your settings…';
            try {
                const data = await (await apiFetch(API + '/api/profiles')).json();
                if (id !== nightRequest) return;
                const s = data.lastNight;
                nightProfiles = data.profiles.filter(p => p.pointCount > 0);
                const select = el('modalProfileSelect');
                select.replaceChildren(...nightProfiles.map(p => new Option(p.name, p.index)));
                if (nightProfiles.some(p => p.index === s.profileIndex)) select.value = s.profileIndex;
                else if (s.custom) select.selectedIndex = -1;
                const slider = el('modalTempSlider');
                slider.min = data.minTemp;
                slider.max = data.maxTemp;
                slider.value = s.target;
                el('modalTempValue').textContent = Number(slider.value).toFixed(1) + '°C';
                el('modalWakeHour').value = s.wakeHour;
                el('modalWakeMin').value = s.wakeMinute;
                el('modalPreWarm').checked = s.preWarm;
                el('modalAlarmEnabled').checked = s.alarmEnabled;
                el('modalAlarmTemp').min = data.minTemp;
                el('modalAlarmTemp').max = data.maxTemp;
                el('modalAlarmTemp').value = Math.min(data.maxTemp, Math.max(data.minTemp, s.alarmTarget));
                el('modalAlarmPreMin').value = s.preMinutes;
                toggleModalAlarmConfig();
                updateModalAlarmOffsetDesc();
                setupReady = true;
                selectSleepProfile(s.custom ? 'custom' : 'steady');
                el('sleepNotice').textContent = '';
                el('sleepModal').querySelector('.modal-body').hidden = false;
            } catch (e) {
                if (id === nightRequest) el('sleepNotice').textContent = 'Could not load settings. ' + e.message;
            }
        }

        function closeSleepModal() {
            ++nightRequest;
            setupReady = false;
            document.getElementById('sleepModal').style.display = 'none';
        }

        async function endPreWarm() {
            try {
                await apiFetch(API + '/api/profile/start', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: '{}'
                });
                fetchStatus();
            } catch (e) {
                alert(e.message);
            }
        }

        async function toggleInBed() {
            try {
                const checked = document.getElementById('inBedCheck').checked;
                await apiFetch(API + '/api/occupied', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({ occupied: checked })
                });
                document.getElementById('inBedToggle').classList.toggle('on', checked);
                fetchStatus();
            } catch (e) {
                document.getElementById('inBedCheck').checked = document.getElementById('inBedToggle').classList.contains('on');
                alert(e.message);
            }
        }

        // Peltier click: show PID term breakdown
        (function() {
            const el = document.getElementById('peltierStatus');
            let expanded = false;
            el.style.cursor = 'pointer';
            el.addEventListener('click', () => { expanded = !expanded; el.renderTerms(); });
            el.renderTerms = function() {
                const t = el._terms;
                if (!t) return;
                if (!expanded || t.mode === 0) {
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
            };
        })();

        function selectSleepProfile(profile) {
            sleepModalProfile = profile;
            document.getElementById('optSteady').classList.toggle('active', profile === 'steady');
            document.getElementById('optCustom').classList.toggle('active', profile === 'custom');
            document.getElementById('steadyConfig').style.display = profile === 'steady' ? 'block' : 'none';
            document.getElementById('customConfig').style.display = profile === 'custom' ? 'block' : 'none';
            document.getElementById('preWarmStep').style.display = profile === 'custom' ? 'block' : 'none';
            updateProfileSummary();
        }

        function updateProfileSummary() {
            const selected = document.getElementById('modalProfileSelect').value;
            const profile = nightProfiles.find(p => String(p.index) === selected);
            document.getElementById('profileSummary').textContent = profile
                ? profile.pointCount + ' points · ' + profile.minTarget + '–' + profile.maxTarget + '°C'
                : 'Select a configured profile or choose Steady Temp.';
            document.getElementById('startNightBtn').disabled = !setupReady || (sleepModalProfile === 'custom' && !profile);
            document.getElementById('wakeTimeDesc').textContent = sleepModalProfile === 'custom' && profile?.mode === 1
                ? 'Wake time for this profile and its alarm.' : 'Wake time for the thermal alarm.';
        }

        function toggleModalAlarmConfig() {
            const enabled = document.getElementById('modalAlarmEnabled').checked;
            document.getElementById('modalAlarmConfig').style.display = enabled ? 'flex' : 'none';
        }

        function nonNegativeInt(value, fallback) {
            const parsed = parseInt(value);
            if (isNaN(parsed)) return fallback;
            return Math.max(0, parsed);
        }

        function getModalAlarmPreMinutes() {
            return nonNegativeInt(document.getElementById('modalAlarmPreMin').value, 20);
        }

        function updateModalAlarmOffsetDesc() {
            const minutes = getModalAlarmPreMinutes();
            document.getElementById('modalAlarmOffsetDesc').textContent = 'Warming starts ' + minutes + ' min before wake time.';
        }

        async function startSleepSession() {
            if (!setupReady) return;
            const el = name => document.getElementById(name);
            const fields = ['modalWakeHour', 'modalWakeMin'];
            if (el('modalAlarmEnabled').checked) fields.push('modalAlarmPreMin', 'modalAlarmTemp');
            if (fields.some(name => !el(name).reportValidity() || el(name).value === '')) return;
            const setup = {
                custom: sleepModalProfile === 'custom', profileIndex: Number(el('modalProfileSelect').value),
                target: Number(el('modalTempSlider').value), preWarm: el('modalPreWarm').checked,
                wakeHour: Number(el('modalWakeHour').value), wakeMinute: Number(el('modalWakeMin').value),
                alarmEnabled: el('modalAlarmEnabled').checked, alarmTarget: el('modalAlarmTemp').value && el('modalAlarmTemp').validity.valid
                    ? Number(el('modalAlarmTemp').value) : Number(el('modalTempSlider').value),
                preMinutes: el('modalAlarmPreMin').validity.valid ? Number(el('modalAlarmPreMin').value) : 0
            };
            el('startNightBtn').disabled = true;
            try {
                await postJson('/api/mode', {mode: 1, setup});
                closeSleepModal();
                fetchStatus();
            } catch (e) {
                el('sleepNotice').textContent = e.message;
                updateProfileSummary();
            }
        }

        // Modal slider event
        document.getElementById('modalTempSlider').addEventListener('input', (e) => {
            document.getElementById('modalTempValue').textContent = parseFloat(e.target.value).toFixed(1) + '°C';
        });

        // Profile Editor Modal functions
        function openProfileEditorModal() {
            document.getElementById('profileEditorModal').style.display = 'flex';
            openEditorSlot();
            setTimeout(() => drawProfilePreview(), 100);
        }

        function closeProfileEditorModal() {
            ++editorRequest;
            editorReady = false;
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

        function setEditorReady(ready) {
            editorReady = ready;
            document.getElementById('saveProfileBtn').disabled = !ready;
            document.getElementById('copyProfileBtn').disabled = !ready;
            document.getElementById('profileEditorModal').querySelector('.modal-body').inert = !ready;
        }

        async function openEditorSlot(preferredIndex) {
            const id = ++editorRequest;
            setEditorReady(false);
            try {
                const data = await (await apiFetch(API + '/api/profiles')).json();
                if (id !== editorRequest) return;
                allProfiles = data.profiles;
                const select = document.getElementById('profileSelect');
                select.replaceChildren(...allProfiles.map(p => new Option(p.name +
                    (p.pointCount ? ' (' + p.pointCount + ' pts)' : ' (empty)'), p.index)));
                const slot = preferredIndex ?? (data.lastNight.custom ? data.lastNight.profileIndex : data.activeIndex);
                select.value = slot;
                await loadProfile(slot);
            } catch (e) {
                if (id === editorRequest) alert('Could not load profiles. ' + e.message);
            }
        }

        function renderProfileCopySources() {
            const select = document.getElementById('profileCopySource');
            if (!select) return;

            select.innerHTML = '';
            allProfiles.forEach(p => {
                if (p.index === customProfile.index || p.pointCount === 0) return;
                const opt = document.createElement('option');
                opt.value = p.index;
                opt.textContent = p.name + ' (' + p.pointCount + ' pts)';
                select.appendChild(opt);
            });

            if (select.options.length === 0) {
                const opt = document.createElement('option');
                opt.value = '-1';
                opt.textContent = 'No configured source profiles';
                select.appendChild(opt);
            }
        }

        function buildCopyProfileName(sourceName, targetIndex) {
            const suffix = ' Copy';
            const fallback = 'Profile ' + (targetIndex + 1);
            const base = (sourceName || fallback).trim() || fallback;
            const maxBaseLen = PROFILE_NAME_MAX - suffix.length;
            return base.substring(0, maxBaseLen).trim() + suffix;
        }

        function valueOrDefault(value, fallback) {
            return value === undefined || value === null ? fallback : value;
        }

        async function copyProfileIntoSelected() {
            if (!editorReady) return;
            const sourceSelect = document.getElementById('profileCopySource');
            const sourceIndex = parseInt(sourceSelect.value);
            const targetIndex = parseInt(document.getElementById('profileSelect').value);

            if (isNaN(sourceIndex) || sourceIndex < 0) {
                alert('Select a configured source profile first.');
                return;
            }
            if (sourceIndex === targetIndex) {
                alert('Choose a different destination profile.');
                return;
            }

            const target = allProfiles.find(p => p.index === targetIndex);
            if (target && target.pointCount > 0) {
                const ok = confirm('Replace "' + target.name + '" with a copy of the selected profile?');
                if (!ok) return;
            }

            setEditorReady(false);
            const id = ++editorRequest;
            try {
                const res = await apiFetch(API + '/api/profile?index=' + sourceIndex);
                const source = await res.json();
                if (id !== editorRequest) return;
                const copied = {
                    index: targetIndex,
                    name: buildCopyProfileName(source.name, targetIndex),
                    enabled: false,
                    mode: valueOrDefault(source.mode, 0),
                    bedtimeHour: valueOrDefault(source.bedtimeHour, 22),
                    bedtimeMinute: valueOrDefault(source.bedtimeMinute, 0),
                    wakeHour: valueOrDefault(source.wakeHour, 7),
                    wakeMinute: valueOrDefault(source.wakeMinute, 0),
                    points: (source.points || []).map(p => ({ time: p.time, temp: p.temp }))
                };

                await apiFetch(API + '/api/profile', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify(copied)
                });

                if (id !== editorRequest) return;
                await openEditorSlot(targetIndex);
                alert('Copied "' + source.name + '" into "' + copied.name + '".');
            } catch (e) {
                console.error('Profile copy failed:', e);
                if (id === editorRequest) { setEditorReady(true); alert('Profile copy failed. ' + e.message); }
            }
        }

        async function loadProfile(index) {
            const id = ++editorRequest;
            setEditorReady(false);
            try {
                const res = await apiFetch(API + '/api/profile?index=' + index);
                const data = await res.json();

                if (id !== editorRequest) return;
                if (data.index !== Number(index) || !Array.isArray(data.points)) throw new Error('Incomplete profile');
                customProfile.index = data.index;
                customProfile.name = data.name || 'Profile ' + (customProfile.index + 1);
                customProfile.mode = valueOrDefault(data.mode, 0);
                customProfile.bedtimeHour = valueOrDefault(data.bedtimeHour, 22);
                customProfile.bedtimeMinute = valueOrDefault(data.bedtimeMinute, 0);
                customProfile.wakeHour = valueOrDefault(data.wakeHour, 7);
                customProfile.wakeMinute = valueOrDefault(data.wakeMinute, 0);
                customProfile.points = (data.points || []).map(p => ({ time: p.time, temp: p.temp }));

                document.getElementById('profileSelect').value = customProfile.index;
                document.getElementById('profileName').value = customProfile.name;
                document.getElementById('bedtimeHour').value = customProfile.bedtimeHour;
                document.getElementById('bedtimeMin').value = customProfile.bedtimeMinute;
                document.getElementById('wakeHour').value = customProfile.wakeHour;
                document.getElementById('wakeMin').value = customProfile.wakeMinute;

                setProfileMode(customProfile.mode);
                renderProfileCopySources();
                setEditorReady(true);
            } catch (e) {
                if (id === editorRequest) alert('Could not load this profile. ' + e.message);
            }
        }

        async function saveProfile() {
            if (!editorReady || customProfile.index !== Number(document.getElementById('profileSelect').value)) return;
            const clear = !customProfile.points.length && allProfiles.some(p => p.index === customProfile.index && p.pointCount);
            if (clear && !confirm('Remove every temperature point from this profile?')) return;
            customProfile.name = document.getElementById('profileName').value || ('Profile ' + (customProfile.index + 1));
            customProfile.bedtimeHour = parseInt(document.getElementById('bedtimeHour').value);
            customProfile.bedtimeMinute = parseInt(document.getElementById('bedtimeMin').value);
            customProfile.wakeHour = parseInt(document.getElementById('wakeHour').value);
            customProfile.wakeMinute = parseInt(document.getElementById('wakeMin').value);

            setEditorReady(false);
            const id = ++editorRequest;
            try {
                await postJson('/api/profile', { ...customProfile, enabled: true, clearPoints: clear });
                if (id === editorRequest) closeProfileEditorModal();
            } catch (e) {
                if (id === editorRequest) { setEditorReady(true); alert('Profile save failed. ' + e.message); }
            }
        }

        async function saveWifi() {
            try {
                await apiFetch(API + '/api/wifi', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({
                        ssid: document.getElementById('wifiSsid').value,
                        password: document.getElementById('wifiPass').value
                    })
                });
                alert('WiFi credentials saved. Device will restart...');
            } catch (e) {
                alert(e.message);
            }
        }

        async function factoryReset() {
            try {
                if (confirm('This will erase all settings. Continue?')) {
                    await apiFetch(API + '/api/reset', { method: 'POST' });
                    alert('Factory reset complete. Device will restart...');
                }
            } catch (e) {
                alert(e.message);
            }
        }

        async function saveTimezone() {
            try {
                const tz = document.getElementById('timezone').value;
                await apiFetch(API + '/api/settings', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({ timezone: tz })
                });
                alert('Timezone saved!');
            } catch (e) {
                alert(e.message);
            }
        }

        let settingsRequest = 0;
        async function fetchSettings(opening = false) {
            const save = document.getElementById('saveSettingsBtn');
            const modal = document.getElementById('settingsModal');
            if (!opening && modal.style.display !== 'none' && !save.disabled) return;
            const generation = ++settingsRequest;
            try {
                const res = await apiFetch(API + '/api/settings');
                const data = await res.json();
                if (generation !== settingsRequest) return;
                if (data.pid) {
                    document.getElementById('pidKp').value = data.pid.kp;
                    document.getElementById('pidKi').value = data.pid.ki;
                    document.getElementById('pidKd').value = data.pid.kd;
                }
                if (data.timezone) {
                    document.getElementById('timezone').value = data.timezone;
                }
                if (data.alarm) {
                    document.getElementById('settingAlarmPreMin').value = valueOrDefault(data.alarm.preMinutes, 20);
                    document.getElementById('settingAlarmShutoffMin').value = valueOrDefault(data.alarm.shutoffMinutes, 30);
                    document.getElementById('settingAlarmPinEnabled').checked = data.alarm.pinEnabled || false;
                    document.getElementById('settingAlarmPinDuration').value = data.alarm.pinDuration || 60;
                }
                if (data.session) {
                    document.getElementById('settingAutoShutoffHrs').value = data.session.autoShutoffHours || 12;
                }
                if (data.tempLimits) {
                    const tMin = valueOrDefault(data.tempLimits.min, 5);
                    const tMax = valueOrDefault(data.tempLimits.max, 40);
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
                if (data.safetyTempLimits) {
                    document.getElementById('settingSafetyTempMin').value = valueOrDefault(data.safetyTempLimits.min, 5);
                    document.getElementById('settingSafetyTempMax').value = valueOrDefault(data.safetyTempLimits.max, 45);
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
                    document.getElementById('settingSwitchover').value = valueOrDefault(data.control.switchover, 2.5).toFixed(1);
                    document.getElementById('settingFFHeat').value = valueOrDefault(data.control.ffHeat, 0).toFixed(1);
                    document.getElementById('settingFFCool').value = valueOrDefault(data.control.ffCool, 0).toFixed(1);
                    document.getElementById('settingAmbient').value = valueOrDefault(data.control.ambient, 20).toFixed(1);
                    document.getElementById('settingBodyHeat').value = valueOrDefault(data.control.bodyHeat, 14).toFixed(1);
                    document.getElementById('settingIntegralClamp').value = Math.round(valueOrDefault(data.control.integralClamp, 0.3) * 100);
                }
                save.disabled = false;
            } catch (e) {
                console.error('Settings fetch failed:', e);
            }
            await fetchSensors();
        }

        async function fetchSensors() {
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
                    const temp = s.connected && Number.isFinite(s.temperature) ? s.temperature.toFixed(1)+'°C' : 'disconnected';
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
            msg += '<br><button class="btn" style="font-size:11px;padding:4px 12px;margin-top:6px" onclick="applyFFCalib(' + (heat.n ? heatGain.toFixed(2) : 'null') + ',' + (cool.n ? coolGain.toFixed(2) : 'null') + ',' + (bodyHeatEst !== null ? bodyHeatEst.toFixed(2) : 'null') + ')">Apply</button>';
            result.innerHTML = msg;
        }

        function applyFFCalib(heat, cool, bodyHeat) {
            if (heat !== null) document.getElementById('settingFFHeat').value = heat.toFixed(1);
            if (cool !== null) document.getElementById('settingFFCool').value = cool.toFixed(1);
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
            let stopError;
            try {
                await apiFetch(API + '/api/ffscan', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({ action: 'stop' })
                });
            } catch(e) {
                stopError = "Stop scan failed: " + e.message;
            } finally {
                await pollFFScan();
                if (stopError) document.getElementById("ffCurveStatus").textContent = stopError;
            }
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
                    if (!document.hidden && !ffPollTimer) startFFPoll();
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
            try {
                await apiFetch(API + '/api/sensors', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({ addr: addr, role: role })
                });
                fetchSensors();
            } catch (e) {
                alert(e.message);
            }
        }

        // Settings modal functions
        function openSettingsModal() {
            document.getElementById('saveSettingsBtn').disabled = true;
            fetchSettings(true);
            document.getElementById('settingsModal').style.display = 'flex';
        }

        function closeSettingsModal() {
            document.getElementById('settingsModal').style.display = 'none';
        }

        async function reinitializeStorage() {
            if (!confirm('Erase all saved recordings and history on this partition and restart?')) return;
            try { await apiFetch('/api/storage/format', {method:'POST'}); }
            catch (e) { alert(e.message); }
        }

        async function saveAllSettings() {
            if (document.getElementById('saveSettingsBtn').disabled) return;
            try {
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
                        },
                        session: {
                            autoShutoffHours: parseInt(document.getElementById('settingAutoShutoffHrs').value)
                        },
                        tempLimits: {
                            min: parseFloat(document.getElementById('settingTempMin').value),
                            max: parseFloat(document.getElementById('settingTempMax').value)
                        },
                        safetyTempLimits: {
                            min: parseFloat(document.getElementById('settingSafetyTempMin').value),
                            max: parseFloat(document.getElementById('settingSafetyTempMax').value)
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
            } catch (e) {
                alert(e.message);
            }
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
            drawAmbientChart();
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
        let liveLogBoot = null;
        let logFilter = -1;  // -1 = all
        const logLevels = ['INF', 'WRN', 'ERR'];
        const logClasses = ['log-info', 'log-warn', 'log-error'];

        function setLogFilter(level, btn) {
            logFilter = level;
            document.querySelectorAll('.log-controls button[onclick^="setLogFilter"]').forEach(b => b.classList.remove('active'));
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

        async function showCrashHistory() {
            const area = document.getElementById('crashHistory');
            area.textContent = 'Loading crash history…';
            try {
                const res = await apiFetch(API + '/api/logs/report');
                const report = await res.json();
                const lines = [];
                const date = epoch => new Date(epoch * 1000).toLocaleString();
                const hex = n => '0x' + Number(n).toString(16);
                for (const b of [...report.boots].reverse()) {
                    lines.push('Boot ' + b.boot + ' · ' + b.reason + (b.startEpoch ? ' · ' + date(b.startEpoch) : ''));
                    const p = b.previousObservation;
                    if (p) lines.push('  Last sample from boot ' + p.boot + ' at +' + formatLogTime(p.uptimeSeconds * 1000)
                        + ' · session ' + (p.sessionOn ? 'on' : 'off') + ' · free heap ' + p.freeHeap + ' B (minimum ' + p.minFreeHeap + ' B)');
                }
                const panic = report.lastPanic;
                if (panic) {
                    lines.push('', 'Latest stored panic · ' + panic.task + ' · PC ' + hex(panic.pc)
                        + ' · exception ' + panic.exceptionCause + ' at ' + hex(panic.faultAddress),
                        'Firmware ELF ' + panic.firmwareElf, 'Backtrace ' + panic.backtrace.map(hex).join(' ')
                        + (panic.backtraceCorrupt ? ' (incomplete)' : ''));
                } else if (!report.panicStorageError) lines.push('', 'No stored panic backtrace.');
                lines.push('', 'Persistent events');
                for (const e of [...report.events].reverse()) {
                    const when = e.epoch ? date(e.epoch) : '+' + formatLogTime(e.t);
                    lines.push((e.legacy ? 'Older boot ' : 'Boot ') + e.b + ' · ' + when + ' · ' + logLevels[e.l] + ' ' + e.m);
                }
                if (!report.events.length) lines.push('No saved events.');
                for (const key of ['bootStorageError', 'eventStorageError', 'panicStorageError']) {
                    if (report[key]) lines.push(report[key]);
                }
                area.textContent = lines.join('\n');
            } catch (e) {
                area.textContent = 'Could not load crash history. ' + e.message;
            }
        }

        function formatLogTime(ms) {
            const s = Math.floor(ms / 1000);
            const h = Math.floor(s / 3600);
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
                if (liveLogBoot !== null && liveLogBoot !== data.boot) {
                    area.replaceChildren();
                    liveLogBoot = data.boot;
                    logNextIndex = 0;
                    return;
                }
                liveLogBoot = data.boot;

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
        pollTimeouts.push(setTimeout(fetchHistory, 500));
        pollTimeouts.push(setTimeout(fetchSettings, 1000));
        pollTimeouts.push(setTimeout(fetchLogs, 1500));
        pollTimeouts.push(setTimeout(pollFFScan, 2000));  // Check if scan is running on page load

        // --- Saved Sessions ---
        function fetchSessions() { return guardedFetch('sessions', loadSessions); }
        async function loadSessions() {
            try {
                const res = await apiFetch(API + '/api/sessions');
                const data = await res.json();
                const el = document.getElementById('sessionList');
                document.getElementById('recordingError').textContent = data.error || '';
                if (!data.slots) { el.textContent = 'Error loading sessions'; return; }
                let html = '';
                recordingRevision = data.revision;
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
                    html += '<span><b>Slot ' + s.slot + '</b> &mdash; ' + label + ' (' + durStr + ', ' + s.entries + ' pts)' + (s.partial ? ' · partial recording' : '') + '</span>';
                    html += '<span>';
                    html += '<button class="btn" style="font-size:11px;padding:3px 8px;margin-left:4px" onclick="exportSession(' + s.slot + ',\'json\')">JSON</button>';
                    html += '<button class="btn" style="font-size:11px;padding:3px 8px;margin-left:4px" onclick="exportSession(' + s.slot + ',\'csv\')">CSV</button>';
                    html += '<button class="btn" style="font-size:11px;padding:3px 8px;margin-left:4px;background:#5a2020" onclick="deleteSession(' + s.slot + ')">Del</button>';
                    html += '</span></div>';
                });
                if (!hasAny) html = '<span style="color:#a89080">No saved sessions yet. Sessions auto-save when stopped.</span>';
                el.innerHTML = html;
            } catch (e) { if (e.name !== 'AbortError') document.getElementById('sessionList').textContent = 'Could not load saved sessions. ' + e.message; }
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
                        csv += (d.s ?? i * dt) + ',' + (d.t !== null ? d.t : '') + ',' + d.g + ',' + pwr + ',' + d.o + ',' + (d.a !== undefined ? d.a : '') + '\n';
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
                document.body.appendChild(a);
                a.click();
                a.remove();
                setTimeout(() => URL.revokeObjectURL(a.href), 60000);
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
    setupRoutes();
    sys_log(LOG_INFO, "WebServer initialized");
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

static std::atomic<uint32_t> restartAt{0};
static void scheduleRestart() {
    uint32_t deadline = millis() + 1000;
    restartAt = deadline ? deadline : 1;
}
void web_server_loop() {
    const uint32_t deadline = restartAt.load();
    if (deadline && int32_t(millis() - deadline) >= 0) {
        actuators_emergency_stop();
        ESP.restart();
    }
}

// Parse a complete request once. ESPAsyncWebServer releases _tempObject on disconnect.
using JsonPost = void (*)(AsyncWebServerRequest*, JsonVariantConst);
static void jsonPost(const char* path, JsonPost action, bool array = false) {
    server.on(path, HTTP_POST, [action, array](AsyncWebServerRequest* request) {
        size_t len = request->contentLength();
        if (len > 4096) { request->send(413); return; }
        auto* received = static_cast<size_t*>(request->_tempObject);
        JsonDocument doc;
        if (!received || *received != len ||
            deserializeJson(doc, reinterpret_cast<const char*>(received + 1), len) ||
            !(array ? doc.is<JsonArray>() : doc.is<JsonObject>())) {
            request->send(400, "application/json", "{\"error\":\"Invalid or incomplete JSON\"}");
            return;
        }
        action(request, doc.as<JsonVariantConst>());
    }, nullptr, [](AsyncWebServerRequest* r, uint8_t* data, size_t len, size_t offset, size_t total) {
        if (!total || total != r->contentLength() || total > 4096 || offset > total || len > total - offset) return;
        if (!offset && !r->_tempObject) r->_tempObject = calloc(1, sizeof(size_t) + total);
        auto* received = static_cast<size_t*>(r->_tempObject);
        if (received && *received == offset) {
            memcpy(reinterpret_cast<uint8_t*>(received + 1) + offset, data, len);
            *received += len;
        }
    });
}

static void sendStream(AsyncWebServerRequest* request, HistoryStream stream) {
    request->send(request->beginChunkedResponse("application/json",
        [stream](uint8_t* buffer, size_t length, size_t) mutable { return stream.read(buffer, length); }));
}

static void sendLogJson(AsyncWebServerRequest* request, JsonDocument& doc) {
    if (doc.overflowed()) {
        request->send(503, "application/json", "{\"error\":\"Not enough memory to read diagnostics\"}");
        return;
    }
    const size_t length = measureJson(doc);
    auto* response = request->beginResponseStream("application/json", length + 1);
    if (!response || serializeJson(doc, *response) != length) {
        delete response;
        request->send(503, "application/json", "{\"error\":\"Not enough memory to send diagnostics\"}");
        return;
    }
    response->addHeader("Cache-Control", "no-store");
    request->send(response);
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
    jsonPost("/api/target", handleSetTarget);

    // API: Set mode
    jsonPost("/api/mode", handleSetMode);

    // API: Get schedule
    server.on("/api/schedule", HTTP_GET, handleGetSchedule);

    // API: Set schedule
    jsonPost("/api/schedule", handleSetSchedule, true);

    // API: Get settings
    server.on("/api/settings", HTTP_GET, handleGetSettings);

    // API: Set settings
    jsonPost("/api/settings", handleSetSettings);

    // API: Set alarm
    jsonPost("/api/alarm/shift", handleShiftAlarm);
    jsonPost("/api/alarm", handleSetAlarm);

    // API: Set WiFi
    jsonPost("/api/wifi", handleSetWifi);

    // API: Factory reset
    server.on("/api/storage/format", HTTP_POST, [](AsyncWebServerRequest* r) {
        if (!temp_history_mount_failed() || sleep_mode() == MODE_ON || sleep_waiting_for_clock()) { r->send(409); return; }
        if (!temp_history_reinitialize()) { r->send(503); return; }
        r->send(200, "application/json", "{\"success\":true}");
        scheduleRestart();
    });
    server.on("/api/reset", HTTP_POST, handleFactoryReset);

    // API: Get temperature history
    server.on("/api/history", HTTP_GET, handleGetHistory);

    server.on("/api/sessions", HTTP_GET, [](AsyncWebServerRequest* request) {
        JsonDocument doc;
        doc["revision"] = recording_revision();
        auto slots = doc["slots"].to<JsonArray>();
        if (const char* error = temp_history_mount_error()) doc["error"] = error;
        else if (const char* error = recording_error()) doc["error"] = error;
        for (uint8_t i = 0; i < SESSION_SLOT_COUNT; ++i) {
            auto slot = slots.add<JsonObject>();
            slot["slot"] = i;
            SessionReader reader;
            if (!session_open(i, reader)) { slot["empty"] = true; continue; }
            slot["epoch"] = reader.header.startEpoch;
            slot["entries"] = reader.header.entryCount;
            slot["intervalMs"] = reader.header.intervalMs;
            slot["durationMin"] = reader.durationSeconds / 60;
            slot["partial"] = reader.partial;
        }
        String response;
        serializeJson(doc, response);
        request->send(200, "application/json", response);
    });

    jsonPost("/api/session/profile", [](AsyncWebServerRequest* r, JsonVariantConst doc) {
        float lo, hi;
        pid_get_temp_limits(&lo, &hi);
        bool hasTarget = !doc["target"].isNull();
        bool custom = doc["custom"].is<bool>() && doc["custom"].as<bool>();
        if (!doc["custom"].is<bool>() || (custom && !doc["profileIndex"].is<uint8_t>()) ||
            (hasTarget && (custom || !doc["target"].is<float>() ||
             !isfinite(doc["target"].as<float>()) || doc["target"] < lo || doc["target"] > hi))) {
            r->send(400, "application/json", "{\"error\":\"Invalid session profile\"}");
            return;
        }
        uint8_t idx = custom ? doc["profileIndex"].as<uint8_t>() : 0;
        bool ok = sleep_set_profile(custom, idx, hasTarget ? doc["target"].as<float>() : NAN);
        r->send(ok ? 200 : 409, "application/json", ok ? "{\"success\":true}" : "{\"error\":\"Profile unavailable\"}");
    });
    server.on("/api/session", HTTP_GET | HTTP_DELETE, [](AsyncWebServerRequest* request) {
        String value = request->hasParam("slot") ? request->getParam("slot")->value() : String();
        if (value.length() != 1 || value[0] < '0' || value[0] >= '0' + SESSION_SLOT_COUNT) {
            request->send(400, "application/json", "{\"error\":\"Invalid slot\"}");
            return;
        }
        uint8_t slot = value[0] - '0';
        if (request->method() == HTTP_DELETE) {
            bool ok = session_delete(slot);
            request->send(ok ? 200 : 409, "application/json", ok ? "{\"success\":true}" : "{\"error\":\"Could not delete recording\"}");
            return;
        }
        SessionReader reader;
        if (!session_open(slot, reader)) {
            request->send(404, "application/json", "{\"error\":\"Recording unavailable\"}");
            return;
        }
        sendStream(request, HistoryStream(reader));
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
    jsonPost("/api/sensors", [](AsyncWebServerRequest* request, JsonVariantConst doc) {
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
    jsonPost("/api/profile/start", [](AsyncWebServerRequest* r, JsonVariantConst) {
        bool ok = sleep_set_occupied(true, true);
        r->send(ok ? 200 : 409, "application/json", ok ? "{\"success\":true}" : "{\"error\":\"Could not start profile\"}");
    });
    jsonPost("/api/occupied", [](AsyncWebServerRequest* r, JsonVariantConst doc) {
        bool ok = sleep_set_occupied(doc["occupied"] | !pid_get_occupied());
        r->send(ok ? 200 : 409, "application/json", ok ? "{\"success\":true}" : "{\"error\":\"Could not save occupancy\"}");
    });
    jsonPost("/api/profile/shift", [](AsyncWebServerRequest* r, JsonVariantConst doc) {
        int delta = doc["deltaMinutes"] | 0;
        if (!doc["deltaMinutes"].is<int>() || !delta || delta < -1440 || delta > 1440) {
            r->send(400, "application/json", "{\"error\":\"Invalid shift\"}");
            return;
        }
        bool ok = sleep_shift_profile_minutes(delta);
        r->send(ok ? 200 : 409, "application/json", ok ? "{\"success\":true}" : "{\"error\":\"Profile shift unavailable\"}");
    });
    jsonPost("/api/warm", [](AsyncWebServerRequest* r, JsonVariantConst doc) {
        int steps = doc["steps"] | 0;
        if (doc["steps"].isNull() && doc["enabled"].is<bool>()) steps = doc["enabled"] ? 1 : 0;
        else if (!doc["steps"].is<int>() || steps < -20 || steps > 20) {
            r->send(400, "application/json", "{\"error\":\"Invalid temperature steps\"}");
            return;
        }
        if (!sleep_adjust_warm(steps)) {
            r->send(409, "application/json", "{\"error\":\"Temporary adjustment unavailable\"}");
            return;
        }
        JsonDocument result;
        result["success"] = true;
        result["warmOffset"] = sleep_warm_offset();
        result["warmSeconds"] = sleep_warm_seconds();
        String response;
        serializeJson(result, response);
        r->send(200, "application/json", response);
    });

    server.on("/api/profile", HTTP_GET, handleGetProfile);

    // API: Set custom profile
    jsonPost("/api/profile", handleSetProfile);

    // API: Get all profiles
    server.on("/api/profiles", HTTP_GET, handleGetProfiles);

    // API: Set active profile
    jsonPost("/api/profiles/active", handleSetActiveProfile);

    // API: FF curve scan
    server.on("/api/ffscan", HTTP_GET, [](AsyncWebServerRequest* request) {
        FFScanStatus st;
        FFScanPoint pts[FF_SCAN_MAX_POINTS];
        uint8_t count = ff_scan_snapshot(&st, pts, FF_SCAN_MAX_POINTS);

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

    jsonPost("/api/ffscan", [](AsyncWebServerRequest* request, JsonVariantConst doc) {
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
            for (const char* key : {"from", "to", "step", "settle", "measure"}) {
                bool duration = strcmp(key, "settle") == 0 || strcmp(key, "measure") == 0;
                if (doc.as<JsonObjectConst>()[key].isUnbound()) continue;
                if (duration ? !doc[key].is<uint32_t>() : !doc[key].is<float>()) {
                    request->send(400);
                    return;
                }
            }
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

    // This router also matches child paths. Register both specific routes first.
    server.on("/api/logs/report", HTTP_GET, [](AsyncWebServerRequest* request) {
        JsonDocument doc;
        crash_log_report(doc);
        const char* error = sys_log_get_persistent(doc["events"].to<JsonArray>(), true);
        if (error) doc["eventStorageError"] = error;
        sendLogJson(request, doc);
    });

    server.on("/api/logs/persistent", HTTP_GET, [](AsyncWebServerRequest* request) {
        JsonDocument doc;
        const char* error = sys_log_get_persistent(doc.to<JsonArray>());
        if (error && doc.size() == 0) {
            request->send(503, "application/json", "{\"error\":\"Event storage unavailable\"}");
            return;
        }
        sendLogJson(request, doc);
    });

    server.on("/api/logs/persistent", HTTP_DELETE, [](AsyncWebServerRequest* request) {
        bool ok = sys_log_clear_persistent();
        request->send(ok ? 200 : 503, "application/json", ok ? "{\"success\":true}" : "{\"success\":false}");
    });

    server.on("/api/logs", HTTP_GET, [](AsyncWebServerRequest* request) {
        uint32_t afterIndex = request->hasParam("after") ? request->getParam("after")->value().toInt() : 0;
        String json;
        sys_log_get_json(afterIndex, json);
        request->send(200, "application/json", json);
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
            "<label class='file-label' id='fl'><span id='fn'>Choose firmware file (.bin)</span>"
            "<input type='file' name='update' id='fi' accept='.bin'>"
            "</label>"
            "<button type='submit' id='btn' disabled>Upload &amp; Install</button>"
            "</form>"
            "<div class='progress' id='prog'><div class='bar-bg'><div class='bar' id='bar'></div></div><div class='status' id='st'>Uploading...</div></div>"
            "<script>"
            "var fi=document.getElementById('fi'),fl=document.getElementById('fl'),btn=document.getElementById('btn'),prog=document.getElementById('prog'),bar=document.getElementById('bar'),st=document.getElementById('st');"
            "fi.onchange=function(){var n=this.files[0]?this.files[0].name:'';document.getElementById('fn').textContent=n||'Choose firmware file (.bin)';fl.classList.toggle('has-file',!!n);btn.disabled=!n;};"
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

    static AsyncWebServerRequest* uploadOwner = nullptr;
    static bool uploadComplete = false;
    // OTA firmware upload handler
    server.on("/update", HTTP_POST,
        // Response handler (called after upload completes)
        [](AsyncWebServerRequest* request) {
            bool success = uploadOwner == request && uploadComplete && Update.isFinished() && !Update.hasError();
            if (uploadOwner == request) {
                if (!success && Update.isRunning()) Update.abort();
                uploadOwner = nullptr;
            }
            request->send(success ? 200 : 500, "text/plain",
                success ? "Update successful! Restarting..." : "Update failed!");
            if (success) {
                sys_log_event("Firmware update committed; restarting");
                scheduleRestart();
            }
        },
        // Upload handler (called for each chunk)
        [](AsyncWebServerRequest* request, const String& filename, size_t index, uint8_t* data, size_t len, bool final) {
            if (index == 0) {
                sys_log(LOG_INFO, "OTA update starting: %s", filename.c_str());
                if (uploadOwner) return;
                uploadOwner = request;
                uploadComplete = false;
                request->onDisconnect([request]() {
                    if (uploadOwner == request) {
                        if (Update.isRunning()) Update.abort();
                        uploadOwner = nullptr;
                    }
                });
                if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
                    sys_log(LOG_ERROR, "OTA begin failed: %s", Update.errorString());
                }
            }
            if (uploadOwner != request) return;
            if (Update.isRunning()) {
                if (Update.write(data, len) != len) {
                    sys_log(LOG_ERROR, "OTA write failed: %s", Update.errorString());
                }
            }
            if (final) {
                if (Update.isRunning() && Update.end(true)) {
                    uploadComplete = true;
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
        doc["ambientSensor"] = true;
    } else {
        // No ambient sensor — show the manual value from PID settings
        doc["ambientTemp"] = pid_get_ambient();
        doc["ambientSensor"] = false;
    }
    doc["ambientEma"] = pid_get_ambient_ema();
    doc["target"] = pid_get_setpoint();
    OperatingMode currentMode = sleep_mode();
    unsigned long autoShutoffMs = sleep_auto_off_ms();
    unsigned long lastActivityTime = sleep_last_activity_ms();
    doc["mode"] = (int)currentMode;
    doc["waitingForClock"] = sleep_waiting_for_clock();
    doc["warmOffset"] = sleep_warm_offset();
    doc["warmSeconds"] = sleep_warm_seconds();
    doc["recordingRevision"] = recording_revision();
    doc["storageMountFailed"] = temp_history_mount_failed();
    if (const char* error = temp_history_mount_error()) doc["recordingError"] = error;
    else if (const char* error = recording_error()) doc["recordingError"] = error;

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
    doc["safetyTripped"] = temperature_safety_tripped();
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
    doc["alarm"]["preMinutes"] = alarm.rampMinutes;
    doc["alarm"]["shutoffMinutes"] = alarm.shutoffMinutes;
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
    doc["profile"]["elapsedMinutes"] = custom_profile_get_elapsed_minutes();
    auto options = doc["profile"]["options"].to<JsonArray>();
    if (currentMode == MODE_ON) {
        for (uint8_t i = 0; i < MAX_PROFILES; ++i) {
            CustomProfile slot;
            custom_profile_get(&slot, i);
            if (!slot.pointCount) continue;
            auto option = options.add<JsonObject>();
            option["index"] = i;
            option["name"] = String(slot.name);
        }
    }
    doc["profile"]["preWarming"] = custom_profile_is_prewarming();
    doc["profile"]["index"] = activeIdx;
    doc["profile"]["name"] = profile.name;
    doc["profile"]["mode"] = (int)profile.mode;
    auto tonight = sleep_defaults();
    doc["profile"]["wakeHour"] = tonight.wakeHour;
    doc["profile"]["wakeMinute"] = tonight.wakeMinute;
    doc["profile"]["progress"] = custom_profile_get_progress();

    doc["occupied"] = pid_get_occupied();

    String response;
    serializeJson(doc, response);
    request->send(200, "application/json", response);
}

static void handleSetTarget(AsyncWebServerRequest* request, JsonVariantConst doc) {

    if (doc["target"].is<float>() && isfinite(doc["target"].as<float>())) {
        float target = doc["target"];
        pid_set_setpoint(target);
        storage_set_target_temp(pid_get_base_setpoint());
        sleep_note_activity(pid_get_base_setpoint());
        sys_log(LOG_INFO, "Target changed - activity ping");
        request->send(200, "application/json", "{\"success\":true}");
    } else {
        request->send(400, "application/json", "{\"error\":\"Missing target\"}");
    }
}

static void handleSetMode(AsyncWebServerRequest* request, JsonVariantConst doc) {
    if (!doc["mode"].is<uint8_t>() || doc["mode"].as<int>() > 1) {
        request->send(400, "application/json", "{\"error\":\"Invalid mode\"}");
        return;
    }
    if (doc["mode"].as<int>() == 0) {
        bool saved = sleep_stop();
        request->send(saved ? 200 : 503, "application/json", saved ? "{\"success\":true}" :
                      "{\"error\":\"Heating stopped. Session could not be saved.\"}");
        return;
    }
    if (sleep_mode() == MODE_ON) {
        request->send(doc["setup"].isNull() ? 200 : 409, "application/json",
                      doc["setup"].isNull() ? "{\"success\":true}" : "{\"error\":\"A session is already running\"}");
        return;
    }
    auto s = sleep_legacy_settings();
    bool inBed = doc["inBed"] | false;
    s.preWarm = doc["preWarm"] | false;
    if (!doc["setup"].isNull()) {
        auto n = doc["setup"];
        float lo, hi;
        pid_get_temp_limits(&lo, &hi);
        if (!n["custom"].is<bool>() || !n["preWarm"].is<bool>() || !n["alarmEnabled"].is<bool>() ||
            !n["profileIndex"].is<uint8_t>() || n["profileIndex"].as<int>() >= MAX_PROFILES ||
            !n["wakeHour"].is<uint8_t>() || n["wakeHour"].as<int>() > 23 ||
            !n["wakeMinute"].is<uint8_t>() || n["wakeMinute"].as<int>() > 59 ||
            !n["preMinutes"].is<uint32_t>() || n["preMinutes"].as<uint32_t>() > ALARM_MAX_MINUTES ||
            !isfinite(n["target"].as<float>()) || !isfinite(n["alarmTarget"].as<float>()) || !n["target"].is<float>() || !n["alarmTarget"].is<float>() ||
            n["target"].as<float>() < lo || n["target"].as<float>() > hi ||
            n["alarmTarget"].as<float>() < lo || n["alarmTarget"].as<float>() > hi) {
            request->send(400, "application/json", "{\"error\":\"Check tonight's temperatures and wake time\"}");
            return;
        }
        s = {n["target"], n["alarmTarget"], n["preMinutes"], n["profileIndex"], n["wakeHour"],
             n["wakeMinute"], n["custom"], n["preWarm"], n["alarmEnabled"]};
        inBed = s.custom && !s.preWarm;
    }
    bool ok = sleep_start(s, inBed);
    request->send(ok ? 200 : 409, "application/json", ok ? "{\"success\":true}" :
                  "{\"error\":\"Could not start the selected setup or save it to the controller\"}");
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

static void handleSetSchedule(AsyncWebServerRequest* request, JsonVariantConst doc) {

    JsonArrayConst arr = doc.as<JsonArrayConst>();
    if (arr.isNull() || arr.size() > MAX_SCHEDULE_SLOTS) { request->send(400); return; }
    for (JsonVariantConst obj : arr) {
        if ((!obj["days"].isUnbound() && (!obj["days"].is<uint8_t>() || obj["days"].as<int>() > 127)) ||
            (!obj["transition"].isUnbound() && (!obj["transition"].is<uint8_t>() || obj["transition"].as<int>() > 1)) ||
            (!obj["ramp"].isUnbound() && !obj["ramp"].is<uint8_t>()) ||
            !obj["hour"].is<uint8_t>() || obj["hour"].as<int>() > 23 ||
            !obj["minute"].is<uint8_t>() || obj["minute"].as<int>() > 59 ||
            !obj["target"].is<float>() || !isfinite(obj["target"].as<float>())) {
            request->send(400); return;
        }
    }
    ScheduleEntry replacement[MAX_SCHEDULE_SLOTS];
    size_t count = 0;
    for (JsonObjectConst obj : arr) {
        ScheduleEntry entry;
        entry.enabled = obj["enabled"] | false;
        entry.dayMask = obj["days"] | 0;
        entry.hour = obj["hour"] | 0;
        entry.minute = obj["minute"] | 0;
        entry.targetTemp = obj["target"] | TEMP_DEFAULT_TARGET;
        entry.transition = (TransitionMode)(obj["transition"] | 0);
        entry.rampMinutes = obj["ramp"] | 0;
        replacement[count++] = entry;
    }
    if (!scheduler_replace_all(replacement, count)) {
        request->send(503);
        return;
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

    float safetyMin, safetyMax;
    temp_safety_get_limits(&safetyMin, &safetyMax);
    doc["safetyTempLimits"]["min"] = safetyMin;
    doc["safetyTempLimits"]["max"] = safetyMax;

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

    // Session auto-shutoff
    doc["session"]["autoShutoffHours"] = (uint8_t)(sleep_auto_off_ms() / 3600000UL);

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

static bool number_in(JsonVariantConst obj, const char* key, float lo, float hi) {
    auto v = obj[key];
    return v.isUnbound() || (v.is<float>() && v.as<float>() >= lo && v.as<float>() <= hi);
}

static bool minutes_valid(JsonVariantConst obj, const char* key) {
    auto v = obj[key];
    return v.isUnbound() || (v.is<uint32_t>() && v.as<uint32_t>() <= ALARM_MAX_MINUTES);
}

static void handleSetSettings(AsyncWebServerRequest* request, JsonVariantConst doc) {
    auto pid = doc["pid"], ctrl = doc["control"], alarm = doc["alarm"];
    float kp, ki, kd, lo, hi, safeLo, safeHi;
    pid_get_gains(&kp, &ki, &kd);
    pid_get_temp_limits(&lo, &hi);
    temp_safety_get_limits(&safeLo, &safeHi);
    auto limits = doc["tempLimits"], safety = doc["safetyTempLimits"];
    for (auto v : {limits, safety}) {
        if (!number_in(v, "min", 0, 55) || !number_in(v, "max", 0, 55)) { request->send(400); return; }
    }
    safeLo = safety["min"] | safeLo;
    safeHi = safety["max"] | safeHi;
    lo = limits["min"] | std::max(lo, safeLo);
    hi = limits["max"] | std::min(hi, safeHi);
    if (!temp_safety_limits_valid(safeLo, safeHi) || !temp_safety_limits_valid(lo, hi) ||
        lo < safeLo || hi > safeHi || !number_in(pid, "kp", 0, 10000) || !number_in(pid, "ki", 0, 10000) ||
        !number_in(pid, "kd", 0, 10000) || !minutes_valid(alarm, "preMinutes") ||
        !minutes_valid(alarm, "shutoffMinutes") ||
        !number_in(ctrl, "switchover", 0.5f, 10) || !number_in(ctrl, "bodyHeat", 0, 30) ||
        !number_in(ctrl, "ffHeat", 0, 100) || !number_in(ctrl, "ffCool", 0, 100) ||
        !number_in(ctrl, "integralClamp", 0.05f, 1) ||
        (!ctrl["ambient"].isUnbound() && (!ctrl["ambient"].is<float>() || !isfinite(ctrl["ambient"].as<float>()))) ||
        (!alarm["pinDuration"].isUnbound() && !alarm["pinDuration"].is<uint16_t>())) {
        request->send(400, "application/json", "{\"error\":\"Check temperature, control and alarm limits\"}");
        return;
    }
    bool ok = true;
    if (!pid.isUnbound()) {
        kp = pid["kp"] | kp;
        ki = pid["ki"] | ki;
        kd = pid["kd"] | kd;
        if (storage_set_pid_gains(kp, ki, kd)) pid_set_gains(kp, ki, kd);
        else ok = false;
    }
    if (doc["timezone"].is<const char*>()) ok &= scheduler_set_timezone(doc["timezone"]);
    if (!safety.isUnbound()) {
        if (storage_set_safety_temp_limits(safeLo, safeHi)) temp_safety_set_limits(safeLo, safeHi);
        else ok = false;
    }
    if (!limits.isUnbound() || !safety.isUnbound()) {
        if (storage_set_temp_limits(lo, hi)) pid_set_temp_limits(lo, hi);
        else ok = false;
    }
    if (doc["pumpSafetyBypassed"].is<bool>()) {
        bool bypass = doc["pumpSafetyBypassed"];
        if (storage_set_pump_safety_bypass(bypass)) pump_safety_set_bypass(bypass);
        else ok = false;
    }
    if (doc["peltierSwapped"].is<bool>()) {
        bool swap = doc["peltierSwapped"];
        if (storage_set_peltier_swapped(swap)) peltier_set_swapped(swap);
        else ok = false;
    }
    if (!alarm["preMinutes"].isUnbound() || !alarm["shutoffMinutes"].isUnbound()) {
        ThermalAlarmConfig cfg;
        thermal_alarm_get(&cfg);
        cfg.rampMinutes = alarm["preMinutes"] | cfg.rampMinutes;
        cfg.shutoffMinutes = alarm["shutoffMinutes"] | cfg.shutoffMinutes;
        ok &= sleep_set_alarm(cfg);
    }
    if (alarm["pinEnabled"].is<bool>() || alarm["pinDuration"].is<uint16_t>()) {
        bool enabled;
        uint16_t duration;
        storage_get_alarm_pin(&enabled, &duration);
        ok &= thermal_alarm_set_pin_config(alarm["pinEnabled"] | enabled, alarm["pinDuration"] | duration, 0);
    }
    if (doc["session"]["autoShutoffHours"].is<uint8_t>()) {
        uint8_t hours = constrain(doc["session"]["autoShutoffHours"].as<int>(), 1, 24);
        if (storage_set_auto_shutoff_hours(hours)) sleep_set_auto_off_ms(hours * 3600000UL);
        else ok = false;
    }
    if (doc["pump"]["runoffSeconds"].is<uint32_t>()) {
        uint32_t runoff = constrain(doc["pump"]["runoffSeconds"].as<uint32_t>(), 5U, 300U) * 1000;
        if (storage_set_pump_runoff_ms(runoff)) actuators_set_runoff_ms(runoff);
        else ok = false;
    }
    if (!ctrl["ffHeat"].isUnbound() || !ctrl["ffCool"].isUnbound()) {
        float heat, cool;
        pid_get_feedforward(&heat, &cool);
        if (!ctrl["ffHeat"].isUnbound()) heat = ctrl["ffHeat"].as<float>() * 2.55f;
        if (!ctrl["ffCool"].isUnbound()) cool = ctrl["ffCool"].as<float>() * 2.55f;
        if (storage_set_feedforward(heat, cool)) pid_set_feedforward(heat, cool);
        else ok = false;
    }
    if (!ctrl["ambient"].isUnbound()) {
        float value = ctrl["ambient"];
        if (storage_set_ambient(value)) pid_set_ambient(value, true);
        else ok = false;
    }
    if (!ctrl["bodyHeat"].isUnbound()) {
        float value = ctrl["bodyHeat"];
        if (storage_set_body_heat(value)) pid_set_body_heat(value);
        else ok = false;
    }
    if (!ctrl["integralClamp"].isUnbound()) {
        float value = ctrl["integralClamp"];
        if (storage_set_integral_clamp(value)) pid_set_integral_clamp(value);
        else ok = false;
    }
    if (!ctrl["switchover"].isUnbound()) {
        float value = ctrl["switchover"];
        if (storage_set_switchover(value)) pid_set_switchover(value);
        else ok = false;
    }
    request->send(ok ? 200 : 503, "application/json", ok ? "{\"success\":true}" : "{\"error\":\"Settings write failed\"}");
}

static void handleSetAlarm(AsyncWebServerRequest* request, JsonVariantConst doc) {
    float lo, hi;
    pid_get_temp_limits(&lo, &hi);
    if ((!doc["hour"].isUnbound() && (!doc["hour"].is<uint8_t>() || doc["hour"].as<int>() > 23)) ||
        (!doc["minute"].isUnbound() && (!doc["minute"].is<uint8_t>() || doc["minute"].as<int>() > 59)) ||
        !minutes_valid(doc, "preMinutes") || !minutes_valid(doc, "shutoffMinutes") ||
        !number_in(doc, "target", lo, hi)) { request->send(400); return; }
    ThermalAlarmConfig cfg;
    thermal_alarm_get(&cfg);
    cfg.enabled = doc["enabled"] | cfg.enabled;
    cfg.hour = doc["hour"] | cfg.hour;
    cfg.minute = doc["minute"] | cfg.minute;
    cfg.targetTemp = doc["target"] | cfg.targetTemp;
    cfg.rampMinutes = doc["preMinutes"] | cfg.rampMinutes;
    cfg.shutoffMinutes = doc["shutoffMinutes"] | cfg.shutoffMinutes;
    bool ok = sleep_set_alarm(cfg);
    request->send(ok ? 200 : 503, "application/json", ok ? "{\"success\":true}" : "{\"error\":\"Alarm write failed\"}");
}

static void handleShiftAlarm(AsyncWebServerRequest* request, JsonVariantConst doc) {
    const int delta = doc["deltaMinutes"] | 0;
    if (!doc["deltaMinutes"].is<int>() || (delta != -15 && delta != 15)) {
        request->send(400, "application/json", "{\"error\":\"Choose a 15-minute alarm shift\"}");
        return;
    }
    switch (sleep_shift_alarm(delta > 0)) {
        case AlarmShiftResult::Shifted:
            request->send(200, "application/json", "{\"success\":true}");
            break;
        case AlarmShiftResult::Unavailable:
            request->send(409, "application/json", "{\"error\":\"Alarm adjustment unavailable\"}");
            break;
        case AlarmShiftResult::Past:
            request->send(409, "application/json", "{\"error\":\"The adjusted time has already passed\"}");
            break;
        case AlarmShiftResult::SaveFailed:
            request->send(503, "application/json", "{\"error\":\"Could not save the adjusted alarm time\"}");
            break;
    }
}

static void handleSetWifi(AsyncWebServerRequest* request, JsonVariantConst doc) {

    const char* ssid = doc["ssid"];
    const char* password = doc["password"];

    if (ssid && strlen(ssid) > 0) {
        wifi_set_credentials(ssid, password ? password : "");
        request->send(200, "application/json", "{\"success\":true}");

        // Restart to apply new credentials
        scheduleRestart();
    } else {
        request->send(400, "application/json", "{\"error\":\"Missing SSID\"}");
    }
}

static void handleFactoryReset(AsyncWebServerRequest* request) {
    sleep_stop();
    actuators_emergency_stop();
    if (!storage_factory_reset()) { actuators_clear_temp_inhibit(); request->send(503); return; }
    request->send(200, "application/json", "{\"success\":true}");
    scheduleRestart();
}

static void handleGetHistory(AsyncWebServerRequest* request) {
    sendStream(request, HistoryStream());
}

static void handleGetProfile(AsyncWebServerRequest* request) {
    JsonDocument doc;

    // Check for index parameter
    uint8_t profileIndex = custom_profile_get_active();
    if (request->hasParam("index")) {
        String value = request->getParam("index")->value();
        if (value.length() != 1 || value[0] < '0' || value[0] >= '0' + MAX_PROFILES) {
            request->send(400, "application/json", "{\"error\":\"Invalid profile slot\"}");
            return;
        }
        profileIndex = value[0] - '0';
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

static void handleSetProfile(AsyncWebServerRequest* request, JsonVariantConst doc) {
    uint8_t slot = custom_profile_get_active();
    if (!doc["index"].isNull()) {
        if (!doc["index"].is<uint8_t>() || doc["index"].as<int>() >= MAX_PROFILES) {
            request->send(400, "application/json", "{\"error\":\"Invalid profile slot\"}");
            return;
        }
        slot = doc["index"];
    }
    CustomProfile profile;
    custom_profile_get(&profile, slot);
    if (doc["name"].is<const char*>()) strlcpy(profile.name, doc["name"], sizeof(profile.name));
    profile.enabled = doc["enabled"] | profile.enabled;
    int mode = doc["mode"] | int(profile.mode);
    if (mode < 0 || mode > 1) { request->send(400); return; }
    profile.mode = ProfileMode(mode);
    profile.bedtimeHour = doc["bedtimeHour"] | profile.bedtimeHour;
    profile.bedtimeMinute = doc["bedtimeMinute"] | profile.bedtimeMinute;
    profile.wakeHour = doc["wakeHour"] | profile.wakeHour;
    profile.wakeMinute = doc["wakeMinute"] | profile.wakeMinute;
    if (profile.bedtimeHour > 23 || profile.wakeHour > 23 ||
        profile.bedtimeMinute > 59 || profile.wakeMinute > 59) { request->send(400); return; }

    if (!doc["points"].isUnbound()) {
        auto points = doc["points"].as<JsonArrayConst>();
        if (points.isNull() || points.size() > MAX_PROFILE_POINTS ||
            (profile.pointCount && !points.size() && !(doc["clearPoints"] | false))) {
            request->send(400, "application/json", "{\"error\":\"Incomplete profile points\"}");
            return;
        }
        profile.pointCount = 0;
        for (auto p : points) {
            if (!p["time"].is<uint16_t>() || !p["temp"].is<float>() ||
                !isfinite(p["temp"].as<float>()) ||
                (mode == PROFILE_MODE_PERCENT && p["time"].as<uint16_t>() > 100)) {
                request->send(400, "application/json", "{\"error\":\"Invalid temperature point\"}");
                return;
            }
            profile.points[profile.pointCount++] = {p["time"].as<uint16_t>(), p["temp"].as<float>()};
        }
        std::stable_sort(profile.points, profile.points + profile.pointCount,
            [](const ProfilePoint& a, const ProfilePoint& b) { return a.timeValue < b.timeValue; });
    }
    if (!custom_profile_points_valid(profile)) { request->send(400); return; }
    if (sleep_mode() == MODE_ON || sleep_waiting_for_clock()) {
        if ((doc["setActive"] | false) || ((doc["clearPoints"] | false) &&
            sleep_defaults().custom && sleep_defaults().profileIndex == slot)) {
            request->send(409, "application/json", "{\"error\":\"Profile is in use by the session\"}");
            return;
        }
    }
    if (!custom_profile_set(&profile, slot)) {
        request->send(503, "application/json", "{\"error\":\"Profile could not be saved to flash\"}");
        return;
    }
    if (doc["setActive"] | false) custom_profile_set_active(slot);
    request->send(200, "application/json", "{\"success\":true}");
}

static void handleGetProfiles(AsyncWebServerRequest* request) {
    JsonDocument doc;

    uint8_t activeIdx = custom_profile_get_active();
    doc["activeIndex"] = activeIdx;

    const auto settings = sleep_defaults();
    auto last = doc["lastNight"].to<JsonObject>();
    last["custom"] = settings.custom;
    last["profileIndex"] = settings.profileIndex;
    last["preWarm"] = settings.preWarm;
    last["target"] = settings.target;
    last["wakeHour"] = settings.wakeHour;
    last["wakeMinute"] = settings.wakeMinute;
    last["alarmEnabled"] = settings.alarmEnabled;
    last["alarmTarget"] = settings.alarmTarget;
    last["preMinutes"] = settings.preMinutes;
    float lo, hi;
    pid_get_temp_limits(&lo, &hi);
    doc["minTemp"] = lo;
    doc["maxTemp"] = hi;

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
        if (profile.pointCount) {
            float low = profile.points[0].targetTemp, high = low;
            for (uint8_t j = 1; j < profile.pointCount; ++j) {
                low = std::min(low, profile.points[j].targetTemp);
                high = std::max(high, profile.points[j].targetTemp);
            }
            obj["minTarget"] = low;
            obj["maxTarget"] = high;
        }
    }

    String response;
    serializeJson(doc, response);
    request->send(200, "application/json", response);
}

static void handleSetActiveProfile(AsyncWebServerRequest* request, JsonVariantConst doc) {

    if (sleep_mode() == MODE_ON || sleep_waiting_for_clock()) {
        request->send(409, "application/json", "{\"error\":\"Use /api/session/profile during a session\"}");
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
