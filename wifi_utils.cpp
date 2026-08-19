#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <time.h>
#include "config.h"
#include "wifi_utils.h"
#include "web_ui.h"
#include "motor_control.h"
#include "sensors.h"

// Defined in SeniorDesign.cpp — used here for the weather API User-Agent header.
extern const char* USER_AGENT;

// Forward declaration — defined later in this file, called by enableWifi().
void runProvisioningPortal();

// Simple one-page HTML form served during first-boot WiFi setup.
// The user connects their phone to the "AutoSalter-Setup" network, sees this
// page automatically (captive portal), picks their home network and enters the
// password, then the ESP32 saves it and reboots into normal operation.
static const char PROVISION_HTML[] PROGMEM = R"rawhtml(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>AutoSalter WiFi Setup</title>
  <style>
    body { font-family:sans-serif; max-width:360px; margin:60px auto; padding:0 16px; }
    h2   { color:#2c5f8a; }
    label { display:block; margin-bottom:4px; font-weight:bold; }
    input { width:100%; padding:8px; box-sizing:border-box; margin-bottom:12px; }
    button { width:100%; padding:10px; background:#2c5f8a; color:#fff;
             border:none; border-radius:6px; font-size:1em; }
    #msg { margin-top:12px; color:#555; font-size:0.9em; }
  </style>
</head>
<body>
  <h2>AutoSalter WiFi Setup</h2>
  <p>Connect the robot to your home WiFi so it can check forecasts and be
     configured from your phone.</p>

  <label>Network (SSID)</label>
  <!-- datalist lets the user pick from scanned networks or type manually -->
  <input list="nets" id="ssid" placeholder="Select or type network name">
  <datalist id="nets"></datalist>

  <label>Password</label>
  <input type="password" id="pass" placeholder="WiFi password">

  <button onclick="connect()">Connect</button>
  <div id="msg"></div>

<script>
  // Scan for nearby networks on page load and populate the dropdown.
  fetch('/scan')
    .then(r => r.json())
    .then(nets => {
      const dl = document.getElementById('nets');
      nets.forEach(n => {
        const opt = document.createElement('option');
        opt.value = n;
        dl.appendChild(opt);
      });
    });

  function connect() {
    const ssid = document.getElementById('ssid').value;
    const pass = document.getElementById('pass').value;
    document.getElementById('msg').innerText = 'Saving... robot will reboot shortly.';
    fetch('/connect', {
      method: 'POST',
      headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
      body: 'ssid=' + encodeURIComponent(ssid) + '&password=' + encodeURIComponent(pass)
    }).then(r => r.text()).then(t => {
      document.getElementById('msg').innerText = t;
    });
  }
</script>
</body>
</html>
)rawhtml";

// Globals defined in SeniorDesign.cpp — accessed here to update them live
// when the user saves new settings via the web app.
extern double LATITUDE;
extern double LONGITUDE;
extern double drivewayLengthY;

bool wifiChipOn    = false;
bool drivewayClear = false; // must be re-confirmed by the user before each run
bool robotLocked   = false; // when true, robot will not auto-deploy
int  scheduleStart = -1;    // -1 = no schedule set, robot can run any time
int  scheduleEnd   = -1;

bool  calibrationMode = false; // true while user is walking the driveway to calibrate
float calibWalkMaxYaw = 0.0f;  // peak |yaw rate| observed during the calibration walk

extern bool yawPreCalibrated; // defined in SeniorDesign.cpp — set after a successful walk
extern int  dockPosition;     // defined in SeniorDesign.cpp — 0-3 dock placement option

WebServer server(80); // HTTP server listening on port 80


void enableWifi() {
    if (wifiChipOn) return;

    // Read credentials saved by the provisioning portal (or a previous run).
    Preferences prefs;
    prefs.begin("wifiCreds", true); // read-only
    String ssid = prefs.getString("ssid",     "");
    String pass = prefs.getString("password", "");
    prefs.end();

    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid.c_str(), pass.c_str());
    Serial.print("Connecting to WiFi");

    // Attempt connection for up to 20 seconds (40 x 500 ms).
    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 40) {
        delay(500);
        Serial.print(".");
        attempts++;
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
        Serial.print("Connected, IP: ");
        Serial.println(WiFi.localIP());
        wifiChipOn = true;
    } else {
        // Credentials are probably wrong — wipe them so the next boot
        // goes back to the provisioning portal for the user to correct.
        Serial.println("WiFi connection failed — clearing credentials and restarting setup portal");
        Preferences wipe;
        wipe.begin("wifiCreds", false);
        wipe.clear();
        wipe.end();
        runProvisioningPortal(); // blocks until the user re-enters credentials and the ESP32 reboots
    }
}

// Broadcasts a temporary WiFi network ("AutoSalter-Setup") and serves a small
// web page where the user enters their home WiFi credentials.
// A DNS server redirects every domain to 192.168.4.1 so most phones show the
// page automatically as a captive portal (the same pattern used by hotel WiFi).
// This function blocks forever — after the user submits credentials they are
// saved to flash and the ESP32 reboots, which ends the block.
void runProvisioningPortal() {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID); // open network — no password, easy for user to join

    IPAddress apIP = WiFi.softAPIP();
    Serial.printf("Provisioning AP started: %s  IP: %s\n", AP_SSID, apIP.toString().c_str());

    // Redirect every DNS query (any domain) to this device's IP so phones
    // open the setup page automatically instead of needing to type an address.
    DNSServer dns;
    dns.start(53, "*", apIP);

    WebServer portal(80);

    // Serve the setup page at the root.
    portal.on("/", HTTP_GET, [&portal]() {
        portal.send_P(200, "text/html", PROVISION_HTML);
    });

    // Return a JSON array of nearby network SSIDs for the dropdown on the page.
    portal.on("/scan", HTTP_GET, [&portal]() {
        int n = WiFi.scanNetworks();
        String json = "[";
        for (int i = 0; i < n; i++) {
            if (i > 0) json += ",";
            json += "\"" + WiFi.SSID(i) + "\"";
        }
        json += "]";
        portal.send(200, "application/json", json);
    });

    // Save the submitted credentials and reboot into normal operation.
    portal.on("/connect", HTTP_POST, [&portal]() {
        String ssid = portal.arg("ssid");
        String pass = portal.arg("password");

        Preferences prefs;
        prefs.begin("wifiCreds", false);
        prefs.putString("ssid",     ssid);
        prefs.putString("password", pass);
        prefs.end();

        Serial.printf("Credentials saved for \"%s\" — rebooting\n", ssid.c_str());
        portal.send(200, "text/plain",
            "Saved! The robot will now connect to your network. "
            "Reconnect your phone to your home WiFi and open http://autosalter.local");
        delay(1500);
        ESP.restart(); // reboot into normal STA mode with the new credentials
    });

    // Redirect any unknown URL back to the setup page (captive portal behaviour).
    portal.onNotFound([&portal, &apIP]() {
        portal.sendHeader("Location", "http://" + apIP.toString() + "/", true);
        portal.send(302, "text/plain", "");
    });

    portal.begin();

    // Block here — loop until the /connect handler reboots the device.
    while (true) {
        dns.processNextRequest();
        portal.handleClient();
    }
}

// Entry point called from setup().
// Checks whether home WiFi credentials have been saved from a previous run.
// If not (first boot or wiped after a failed connection) it launches the
// provisioning portal so the user can supply them.
void initWifi() {
    Preferences prefs;
    prefs.begin("wifiCreds", true); // read-only
    String ssid = prefs.getString("ssid", "");
    prefs.end();

    if (ssid.isEmpty()) {
        Serial.println("No WiFi credentials found — starting provisioning portal");
        runProvisioningPortal(); // blocks until reboot
    } else {
        enableWifi(); // connect using saved credentials
    }
}

void disableWifi() {
    if (!wifiChipOn) return; // Already off
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    Serial.println("WiFi disabled");
    wifiChipOn = false;
}

bool forecastSnow() {
    if (WiFi.status() != WL_CONNECTED) {
        return false; // Can't forecast without WiFi, assume no snow to avoid false positives
    }

    WiFiClientSecure client;
    client.setInsecure(); // skips SSL cert validation

    HTTPClient https;

    // ── Step 1: Resolve your lat/lon to a NWS grid forecast URL ──
    char pointsUrl[100];
    snprintf(pointsUrl, sizeof(pointsUrl),
             "https://api.weather.gov/points/%.4f,%.4f", LATITUDE, LONGITUDE);

    
    https.begin(client, pointsUrl);
    https.addHeader("User-Agent", USER_AGENT);
    https.addHeader("Accept", "application/geo+json");

    int httpCode = https.GET();
    if (httpCode != 200) {
        Serial.printf("Points request failed, code: %d\n", httpCode);
        https.end();
        return false;
    }

    // Parse the forecast URL out of the response
    // Use a filter to avoid allocating the whole response
    JsonDocument filter;
    filter["properties"]["forecast"] = true;

    JsonDocument pointsDoc;
    DeserializationError Error = deserializeJson(pointsDoc, https.getStream(),
                                               DeserializationOption::Filter(filter));
    https.end();

    if (Error) {
        Serial.printf("JSON parse error (points): %s\n", Error.c_str());
        return false;
    }

    String forecastUrl = pointsDoc["properties"]["forecast"].as<String>();
    if (forecastUrl.isEmpty()) {
        Serial.println("Could not extract forecast URL");
        return false;
    }

    // ── Step 2: Fetch the actual forecast ──
    https.begin(client, forecastUrl);
    https.addHeader("User-Agent", USER_AGENT);
    https.addHeader("Accept", "application/geo+json");

    httpCode = https.GET();
    if (httpCode != 200) {
        Serial.printf("Forecast request failed, code: %d\n", httpCode);
        https.end();
        return false;
    }

    // Only pull the fields we actually need
    JsonDocument forecastFilter;
    forecastFilter["properties"]["periods"][0]["shortForecast"] = true;
    forecastFilter["properties"]["periods"][0]["name"] = true;

    JsonDocument forecastDoc;
    DeserializationError err = deserializeJson(forecastDoc, https.getStream(),
        DeserializationOption::Filter(forecastFilter));
    https.end();

    if (err) {
        Serial.printf("JSON parse error (forecast): %s\n", err.c_str());
        return false;
    }

    // ── Step 3: Check the next  forecast periods (~12 hrs) for snow ──
    JsonArray periods = forecastDoc["properties"]["periods"].as<JsonArray>();
    int periodsToCheck = min(1, (int)periods.size());

    for (int i = 0; i < periodsToCheck; i++) {
        String name          = periods[i]["name"].as<String>();
        String shortForecast = periods[i]["shortForecast"].as<String>();
        shortForecast.toLowerCase();

        Serial.printf("Period %d (%s): %s\n", i, name.c_str(), shortForecast.c_str());

        if (shortForecast.indexOf("snow")  >= 0 || shortForecast.indexOf("sleet") >= 0 || shortForecast.indexOf("wintry") >= 0) {
            Serial.println("Snow detected in forecast");
            return true;
        }
    }

    Serial.println("No snow in forecast.");
    return false;
}

// ── NTP (time sync) ───────────────────────────────────────────────────────────

// Contacts pool.ntp.org and sets the ESP32's internal clock.
// Called once after WiFi connects. Retries up to 10 times (~5 seconds).
void syncNTP() {
    // Second arg (0) is daylight saving offset — adjust if needed.
    configTime(UTC_OFFSET_SEC, 0, NTP_SERVER);
    struct tm t;
    int attempts = 0;
    while (!getLocalTime(&t) && attempts < 10) {
        delay(500);
        attempts++;
    }
    if (attempts < 10) {
        Serial.printf("NTP synced: %02d:%02d\n", t.tm_hour, t.tm_min);
    } else {
        // If NTP fails we don't block the robot — it just ignores the time window.
        Serial.println("NTP sync failed - time checks disabled");
    }
}

// Returns true if the current hour falls within the user's configured window.
// If no schedule is set (both are -1) always returns true.
// Handles windows that wrap past midnight (e.g. 22:00 - 06:00).
bool isWithinSchedule() {
    if (scheduleStart == -1 || scheduleEnd == -1) return true;
    struct tm t;
    if (!getLocalTime(&t)) return true; // if clock unknown, don't block the robot
    int h = t.tm_hour;
    if (scheduleStart <= scheduleEnd) {
        return h >= scheduleStart && h < scheduleEnd; // normal window e.g. 02:00-06:00
    } else {
        return h >= scheduleStart || h < scheduleEnd; // overnight e.g. 22:00-06:00
    }
}

// ── HTTP route handlers ───────────────────────────────────────────────────────

// Serves the settings HTML page when the user visits http://autosalter.local
void handleRoot() {
    // send_P reads directly from flash (PROGMEM) rather than copying to RAM first.
    server.send_P(200, "text/html", SETTINGS_HTML);
}

// POST /location — saves lat/long sent by the app into flash and updates
// the live globals so the next forecastSnow() call uses the new coordinates.
void handleSetLocation() {
    if (!server.hasArg("lat") || !server.hasArg("lng")) {
        server.send(400, "text/plain", "Missing lat or lng");
        return;
    }
    double lat = server.arg("lat").toDouble();
    double lng = server.arg("lng").toDouble();

    // Write to NVS flash so the coordinates survive a power cycle.
    Preferences prefs;
    prefs.begin("startupData", false);
    prefs.putDouble("latitude",  lat);
    prefs.putDouble("longitude", lng);
    prefs.end();

    // Also update the live globals used by forecastSnow() right now.
    LATITUDE  = lat;
    LONGITUDE = lng;

    Serial.printf("Location updated: %.6f, %.6f\n", lat, lng);
    server.send(200, "text/plain", "Location saved.");
}

// POST /schedule — saves the operating time window (start/end hours) to flash
// and updates live variables so isWithinSchedule() takes effect immediately.
void handleSetSchedule() {
    if (!server.hasArg("start") || !server.hasArg("end")) {
        server.send(400, "text/plain", "Missing start or end");
        return;
    }
    int s = server.arg("start").toInt();
    int e = server.arg("end").toInt();

    Preferences prefs;
    prefs.begin("startupData", false);
    prefs.putInt("sched_start", s);
    prefs.putInt("sched_end",   e);
    prefs.end();

    scheduleStart = s;
    scheduleEnd   = e;

    Serial.printf("Schedule set: %02d:00 - %02d:00\n", s, e);
    server.send(200, "text/plain", "Schedule saved.");
}

// POST /driveway — updates the driveway length in flash and live.
// The robot uses this to know when to stop advancing rows and head home.
void handleSetDriveway() {
    if (!server.hasArg("length")) {
        server.send(400, "text/plain", "Missing length");
        return;
    }
    double len = server.arg("length").toDouble();

    Preferences prefs;
    prefs.begin("startupData", false);
    prefs.putDouble("driveway_length", len);
    prefs.end();

    drivewayLengthY = len; // update the live variable used by the state machine

    Serial.printf("Driveway length updated: %.1f ft\n", len);
    server.send(200, "text/plain", "Driveway length saved.");
}

// POST /clean — user confirms the driveway is safe to traverse.
// Sets drivewayClear = true, which handleStateDocked() checks before deploying.
// The flag is cleared again after a run completes so the user must re-confirm
// before the next deployment.
void handleSetClean() {
    drivewayClear = true;
    Serial.println("User confirmed driveway is clear.");
    server.send(200, "text/plain", "Confirmed - robot will deploy on next forecast.");
}

// ── Hardware test handlers ────────────────────────────────────────────────────

// GET /test/sensors — triggers a fresh sensor read and returns all values as JSON.
void handleTestSensors() {
    updateSensors();
    char buf[220];
    snprintf(buf, sizeof(buf),
        "{\"leftDist\":%.2f,\"rightDist\":%.2f,"
        "\"leftRef\":%s,\"rightRef\":%s,"
        "\"leftEnc\":%ld,\"rightEnc\":%ld,"
        "\"yaw\":%.1f,"
        "\"battV\":%.2f,\"battPct\":%d,"
        "\"saltFull\":%s}",
        leftUltraSonicDistance, rightUltraSonicDistance,
        leftReflector  ? "true" : "false",
        rightReflector ? "true" : "false",
        leftEncoderCount, rightEncoderCount,
        getGyroYawRate(),
        batteryVoltage, batteryPercent,
        saltHopperFull ? "true" : "false");
    server.send(200, "application/json", buf);
}

// POST /test/servo — opens or closes the salt gate for mechanical testing.
void handleTestServo() {
    String action = server.arg("action");
    if (action == "open") { spreadSalt(); server.send(200, "text/plain", "Gate opened."); }
    else                  { stopSalt();   server.send(200, "text/plain", "Gate closed."); }
}

// POST /test/motor — drives Motor A and B at the given speeds (-255 to 255).
// Used to test each motor individually without running the state machine.
void handleTestMotor() {
    int a = server.arg("a").toInt();
    int b = server.arg("b").toInt();
    setMotorA(a);
    setMotorB(b);
    char buf[48];
    snprintf(buf, sizeof(buf), "Motor A: %d  Motor B: %d", a, b);
    server.send(200, "text/plain", buf);
}

// POST /test/encoders/reset — zeroes both encoder counters.
void handleTestResetEncoders() {
    resetEncoders();
    server.send(200, "text/plain", "Encoders reset to 0.");
}

// POST /move — manual d-pad control for calibration.
// Only moves the robot while in state 0 (docked); ignored otherwise to avoid
// conflicting with the autonomous state machine.
extern int state; // defined in SeniorDesign.cpp
void handleMove() {
    if (state != 0) {
        server.send(200, "text/plain", "Manual control only available while docked.");
        return;
    }
    String dir = server.arg("dir");
    if      (dir == "forward") { moveForward();  server.send(200, "text/plain", "Moving forward"); }
    else if (dir == "back")    { moveBackward(); server.send(200, "text/plain", "Moving back"); }
    else if (dir == "left")    { turnLeft();     server.send(200, "text/plain", "Turning left"); }
    else if (dir == "right")   { turnRight();    server.send(200, "text/plain", "Turning right"); }
    else                       { stopMotors();   server.send(200, "text/plain", "Stopped"); }
}

// POST /lock — sets or clears the deployment lock.
// When locked, handleStateDocked() will not allow the robot to deploy.
void handleLock() {
    robotLocked = (server.arg("locked") == "1");
    Serial.printf("Robot %s\n", robotLocked ? "LOCKED" : "unlocked");
    server.send(200, "text/plain", robotLocked ? "Robot locked." : "Robot unlocked.");
}

// ── Dock position handlers ────────────────────────────────────────────────────

// GET /dock — returns the currently saved dock position index (0-3).
void handleGetDockPosition() {
    char buf[16];
    snprintf(buf, sizeof(buf), "{\"pos\":%d}", dockPosition);
    server.send(200, "application/json", buf);
}

// POST /dock — saves the selected dock position to flash and updates live state.
void handleSetDockPosition() {
    if (!server.hasArg("pos")) {
        server.send(400, "text/plain", "Missing pos");
        return;
    }
    int pos = server.arg("pos").toInt();
    if (pos < 0 || pos > 3) {
        server.send(400, "text/plain", "Invalid position — expected 0-3.");
        return;
    }

    Preferences prefs;
    prefs.begin("startupData", false);
    prefs.putInt("dock_position", pos);
    prefs.end();

    dockPosition = pos;

    static const char* NAMES[] = {
        "Left side, opening faces across",
        "Right side, opening faces across",
        "Left side, opening faces along driveway",
        "Right side, opening faces along driveway"
    };
    Serial.printf("[Dock] Position set: %s\n", NAMES[pos]);
    server.send(200, "text/plain", NAMES[pos]);
}

// ── Calibration walk handlers ─────────────────────────────────────────────────

// POST /calibrate/start — zeroes the encoders and begins the calibration walk.
// The user then drives the robot along the driveway with the d-pad; the main
// loop() records the peak |yaw rate| into calibWalkMaxYaw the whole time.
void handleCalibrateStart() {
    if (state != 0) {
        server.send(200, "text/plain", "Calibration only available while docked.");
        return;
    }
    resetEncoders();
    calibWalkMaxYaw = 0.0f;
    calibrationMode = true;
    Serial.println("[Calib] Walk started — drive the robot to the end of the driveway.");
    server.send(200, "text/plain", "Calibration started. Drive to the end of the driveway.");
}

// GET /calibrate/status — returns live encoder distance, peak yaw, and whether
// a calibration walk has already been saved (used by the UI to position the card).
void handleCalibrateStatus() {
    char buf[80];
    snprintf(buf, sizeof(buf),
             "{\"dist\":%.2f,\"maxYaw\":%.1f,\"done\":%s}",
             getEncoderDistanceFt(), calibWalkMaxYaw,
             yawPreCalibrated ? "true" : "false");
    server.send(200, "application/json", buf);
}

// POST /calibrate/save — saves the walked distance as driveway length and the
// peak yaw rate as the pre-calibrated slip baseline, then exits calibration mode.
void handleCalibrateSave() {
    double len    = getEncoderDistanceFt();
    float  maxYaw = calibWalkMaxYaw;
    calibrationMode  = false;
    stopMotors();

    Preferences prefs;
    prefs.begin("startupData", false);
    prefs.putDouble("driveway_length", len);
    prefs.putFloat ("calib_max_yaw",   maxYaw);
    prefs.putBool  ("yaw_pre_calib",   true);
    prefs.end();

    drivewayLengthY      = len;
    calibratedMaxYawRate = maxYaw;
    yawPreCalibrated     = true;

    Serial.printf("[Calib] Saved: %.2f ft driveway, %.1f dps peak yaw.\n", len, maxYaw);
    char buf[72];
    snprintf(buf, sizeof(buf), "Saved: %.1f ft driveway, %.1f \xc2\xb0/s peak yaw.", len, maxYaw);
    server.send(200, "text/plain", buf);
}

// POST /calibrate/boundary — marks the current encoder position as a secondary
// boundary (e.g. a side edge or obstacle line) without ending the walk.
void handleCalibrateBoundary() {
    double pos = getEncoderDistanceFt();

    Preferences prefs;
    prefs.begin("startupData", false);
    prefs.putDouble("boundary_pos", pos);
    prefs.end();

    Serial.printf("[Calib] Boundary marked at %.2f ft.\n", pos);
    char buf[40];
    snprintf(buf, sizeof(buf), "Boundary set at %.2f ft.", pos);
    server.send(200, "text/plain", buf);
}

// POST /calibrate/end — cancels the calibration walk without saving anything.
void handleCalibrateEnd() {
    calibrationMode = false;
    stopMotors();
    Serial.println("[Calib] Walk cancelled.");
    server.send(200, "text/plain", "Calibration cancelled.");
}

// POST /factory-reset — wipes all saved settings and WiFi credentials, then
// reboots. The ESP32 will restart into the provisioning portal so the user can
// reconfigure from scratch.
void handleFactoryReset() {
    Preferences prefs;
    prefs.begin("startupData", false);
    prefs.clear();
    prefs.end();

    Preferences wifiPrefs;
    wifiPrefs.begin("wifiCreds", false);
    wifiPrefs.clear();
    wifiPrefs.end();

    Serial.println("[Factory Reset] All settings cleared — rebooting.");
    server.send(200, "text/plain", "OK");
    delay(1500);
    ESP.restart();
}

// ── Server startup ────────────────────────────────────────────────────────────

// Registers all routes and starts the HTTP server.
// mDNS makes the device reachable at http://AutoSalter.local on the local network
// so the user never needs to find or type an IP address.
void startWebServer() {
    if (!MDNS.begin(MDNS_HOSTNAME)) {
        Serial.println("mDNS failed - use IP address instead");
    } else {
        Serial.printf("Web UI at http://%s.local\n", MDNS_HOSTNAME);
    }

    server.on("/",         HTTP_GET,  handleRoot);
    server.on("/location", HTTP_POST, handleSetLocation);
    server.on("/schedule", HTTP_POST, handleSetSchedule);
    server.on("/driveway", HTTP_POST, handleSetDriveway);
    server.on("/clean",    HTTP_POST, handleSetClean);
    server.on("/move",                HTTP_POST, handleMove);
    server.on("/lock",                HTTP_POST, handleLock);
    server.on("/test/sensors",        HTTP_GET,  handleTestSensors);
    server.on("/test/servo",          HTTP_POST, handleTestServo);
    server.on("/test/motor",          HTTP_POST, handleTestMotor);
    server.on("/test/encoders/reset", HTTP_POST, handleTestResetEncoders);
    server.on("/dock",               HTTP_GET,  handleGetDockPosition);
    server.on("/dock",               HTTP_POST, handleSetDockPosition);
    server.on("/calibrate/start",    HTTP_POST, handleCalibrateStart);
    server.on("/calibrate/status",   HTTP_GET,  handleCalibrateStatus);
    server.on("/calibrate/save",     HTTP_POST, handleCalibrateSave);
    server.on("/calibrate/boundary", HTTP_POST, handleCalibrateBoundary);
    server.on("/calibrate/end",      HTTP_POST, handleCalibrateEnd);
    server.on("/factory-reset",      HTTP_POST, handleFactoryReset);
    server.begin();
    Serial.println("Web server started");
}

// Must be called every loop() iteration.
// The WebServer library is not async — it only processes incoming HTTP requests
// when you call this, so skipping it means the app becomes unresponsive.
void handleWebServerClients() {
    server.handleClient();

    // Watchdog: if WiFi has been gone for WIFI_DISCONNECT_TIMEOUT_MS while the
    // robot is docked, wipe credentials and enter the provisioning portal so the
    // user can reconfigure via phone without needing serial access.
    static unsigned long disconnectStartMs = 0;
    if (WiFi.status() != WL_CONNECTED) {
        if (disconnectStartMs == 0) {
            disconnectStartMs = millis();
            Serial.printf("[WiFi] Disconnected — portal fallback in %lu min if still docked.\n",
                          WIFI_DISCONNECT_TIMEOUT_MS / 60000UL);
        }
        if (state == 0 && (millis() - disconnectStartMs) >= WIFI_DISCONNECT_TIMEOUT_MS) {
            Serial.println("[WiFi] Timeout — clearing credentials and entering setup portal.");
            Preferences prefs;
            prefs.begin("wifiCreds", false);
            prefs.clear();
            prefs.end();
            runProvisioningPortal(); // blocks until the user re-enters credentials and reboots
        }
    } else {
        disconnectStartMs = 0;
    }
}
