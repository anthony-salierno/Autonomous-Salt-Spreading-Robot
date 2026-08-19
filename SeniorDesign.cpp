#include <Arduino.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ArduinoJson.h>
#include "config.h"
#include "sensors.h"
#include "wifi_utils.h"
#include "motor_control.h"

Preferences preferences;

double LATITUDE  =  0.0; 
double LONGITUDE = 0.0; // Set to 0.0 by default, can be updated with actual coordinates of the driveway location
const char* USER_AGENT = "AutoSalter/1.0 (xyz@example.com)"; // User agent string for API requests, can be customized with contact information
int state        = 0;
int count        = 0;
bool returnMode  = false;
double positionX = 0.0;
double positionY = 0.0;
double drivewayLengthY = 0.0;
bool snowForecasted    = false;

// Dock location in the driveway (left/right = standing at street facing house).
// The robot is always parked front-first so it exits straight out of the opening.
// 0 = dock on LEFT side,  opening faces ACROSS the driveway  (no exit turn needed)
// 1 = dock on RIGHT side, opening faces ACROSS the driveway  (no exit turn needed)
// 2 = dock on LEFT side,  opening faces ALONG the driveway   (exits toward street, turns right to face across)
// 3 = dock on RIGHT side, opening faces ALONG the driveway   (exits toward street, turns left to face across)
int dockPosition = 0;

// ── Yaw-rate calibration ──────────────────────────────────────────────────────
// Reset to false each time the robot leaves the dock so a fresh baseline is
// captured at the start of every deployment.
bool          yawCalibrated    = false;
float         yawCalibMax      = 0.0f;   // peak |yaw rate| seen in the calibration window
unsigned long calibStartMs     = 0;      // millis() when the window opened
// Set true after the user completes a calibration walk; prevents the timed
// calibration window from running during deployment (the walk result is used instead).
bool          yawPreCalibrated = false;

// ── Position save / resume ────────────────────────────────────────────────────
// When the robot is forced home mid-run (low battery or empty salt hopper), the
// position it was at when the interrupt triggered is stored here.  The robot
// retraces the outward path back to that exact spot on the next deployment and
// resumes normal salt-spreading from there.  hasSavedPosition is cleared once
// the robot physically reaches the saved spot (resume complete) or when a full
// run ends naturally.
bool   hasSavedPosition = false;
double savedPosX        = 0.0;
double savedPosY        = 0.0;
int    savedCount       = 0;
bool   resumeMode       = false; // true while robot is retracing rows to reach savedPos

// ── Forced-return flags ───────────────────────────────────────────────────────
// Each latches true when its condition fires so we only act (and log) once.
// Both are cleared on dock arrival and re-departure.
bool lowBatteryReturn = false;
bool lowSaltReturn    = false;


// Forward declarations
void handleStateDocked();
void handleStateDrivingStraight();
void handleStateTurnLeft();
void handleStateTurnRight();
void handleStateReturnLeft();
void handleStateReturnRight();
void handleStateDockEntryEven();  // state 6: arrived facing +X (leftRowBehavior was true)
void handleStateDockEntryOdd();   // state 7: arrived facing -X (leftRowBehavior was false)
bool forecastSnow();


void setup() {
    Serial.begin(115200);

    // Load all persisted settings from flash so they survive power cycles.
    preferences.begin("startupData", false);
    drivewayLengthY  = preferences.getDouble("driveway_length", 0.0);
    LATITUDE         = preferences.getDouble("latitude",         0.0);
    LONGITUDE        = preferences.getDouble("longitude",        0.0);
    scheduleStart    = preferences.getInt   ("sched_start",     -1);
    scheduleEnd      = preferences.getInt   ("sched_end",       -1);
    yawPreCalibrated = preferences.getBool  ("yaw_pre_calib",   false);
    if (yawPreCalibrated) {
        calibratedMaxYawRate = preferences.getFloat("calib_max_yaw", SLIP_THRESHOLD_DPS);
        Serial.printf("[Calib] Loaded walk calibration: maxYaw=%.1f dps\n", calibratedMaxYawRate);
    }
    dockPosition = preferences.getInt("dock_position", 0);
    preferences.end();

    // Reflectors
    pinMode(LEFT_REFLECTOR_PIN, INPUT);
    pinMode(RIGHT_REFLECTOR_PIN, INPUT);

    // Ultrasonic sensors
    pinMode(LEFT_ULTRASONIC_ECHO_PIN, INPUT);
    pinMode(RIGHT_ULTRASONIC_ECHO_PIN, INPUT);
    pinMode(LEFT_ULTRASONIC_TRIG_PIN, OUTPUT);
    pinMode(RIGHT_ULTRASONIC_TRIG_PIN, OUTPUT);

    // Battery monitor — GPIO32 is ADC, no pinMode needed (analogRead configures it)
    analogSetAttenuation(ADC_11db); // full 0–3.3 V range for the voltage divider output

    // Dock salt hopper switch — INPUT_PULLDOWN so floating reads as LOW (not full)
    pinMode(DOCK_SALT_SWITCH_PIN, INPUT_PULLDOWN);

    //MotarA
    pinMode(hBridgeA1, OUTPUT);
    pinMode(hBridgeA2, OUTPUT);
    ledcSetup(LEDC_CHANNEL_A, 1000, 8);
    ledcAttachPin(hBridgeEnablePinA, LEDC_CHANNEL_A);

    //MotarB
    pinMode(hBridgeB1, OUTPUT);
    pinMode(hBridgeB2, OUTPUT);
    ledcSetup(LEDC_CHANNEL_B, 1000, 8);
    ledcAttachPin(hBridgeEnablePinB, LEDC_CHANNEL_B);

    // Encoders: attach interrupts so pulse counts update automatically as wheels turn.
    initEncoders();

    // Gyroscope: wake the MPU6050 over I2C for slip detection while driving.
    initGyro();

    // Salt servo: attach and close the gate so no salt spills before deployment.
    initSaltServo();

    // On first boot, initWifi() launches the captive portal so the user can
    // enter their home WiFi credentials via their phone browser.
    // On subsequent boots it connects using the credentials saved in flash.
    // WiFi stays on for the full session — needed for both the weather API
    // and the web server. NTP syncs the clock for time-window checks.
    initWifi();
    syncNTP();
    startWebServer();
}

void loop() {
    // Process any pending HTTP requests from the phone app.
    // Must be called every tick or the web server stops responding.
    handleWebServerClients();

    updateSensors();

    // ── Calibration walk: continuously record peak |yaw rate| ─────────────────
    if (calibrationMode) {
        float yr = fabsf(getGyroYawRate());
        if (yr > calibWalkMaxYaw) calibWalkMaxYaw = yr;
    }

    // ── Salt-hopper return ────────────────────────────────────────────────────
    // Only trigger on the outward (spreading) pass; if already returning or in
    // resume (not spreading), there is nothing to interrupt.
    if (!lowSaltReturn && state != 0 && !returnMode && !resumeMode && !saltHopperFull) {
        lowSaltReturn    = true;
        savedPosX        = positionX;
        savedPosY        = positionY;
        savedCount       = count;
        hasSavedPosition = true;
        returnMode       = true;
        stopSalt();
        Serial.printf("[Salt] Hopper empty at (%.2f ft, %.2f ft) row %d — returning to dock.\n",
                      positionX, positionY, count);
        if (state != 1) state = 1;
    }

    // ── Battery-based return ──────────────────────────────────────────────────
    // Gate on !returnMode so a salt-triggered return already in progress is not
    // interrupted, and so that the saved position reflects the forward-pass
    // location (not a mid-return position).
    if (!lowBatteryReturn && state != 0 && !returnMode && batteryPercent <= BATTERY_RETURN_PCT) {
        lowBatteryReturn = true;
        savedPosX        = positionX;
        savedPosY        = positionY;
        savedCount       = count;
        hasSavedPosition = true;
        returnMode       = true;
        stopSalt();
        Serial.printf("[Battery] Low battery (%u%%) at (%.2f ft, %.2f ft) row %d — returning to dock.\n",
                      batteryPercent, positionX, positionY, count);
        if (state != 1) state = 1;
    }

    switch (state) {
        case 0: handleStateDocked();            break;
        case 1: handleStateDrivingStraight();   break;
        case 2: handleStateTurnLeft();          break;
        case 3: handleStateTurnRight();         break;
        case 4: handleStateReturnLeft();        break;
        case 5: handleStateReturnRight();       break;
        case 6: handleStateDockEntryEven();     break;
        case 7: handleStateDockEntryOdd();      break;
    }
}


// Returns true when the current row should use the "left-side" turn/direction
// pattern (+X travel on even rows, left turn at row end). When docked on the
// right side the even/odd behavior is flipped to mirror the geometry.
static bool leftRowBehavior() {
    bool dockOnLeft = (dockPosition == 0 || dockPosition == 2);
    return dockOnLeft ? (count % 2 == 0) : (count % 2 != 0);
}

// For "along" dock positions the robot exits toward the street and must turn 90° to
// face across the driveway before the first row. No turn is needed for "across" positions.
// NOTE: full backing-into-dock logic for return entry needs refinement during hardware testing.
static void initialOrientationTurn() {
    if (dockPosition == 2) {        // left side, opening along → exits toward street, turn right to face across
        turnRight(); delay(500); stopMotors(); resetEncoders();
    } else if (dockPosition == 3) { // right side, opening along → exits toward street, turn left to face across
        turnLeft();  delay(500); stopMotors(); resetEncoders();
    }
}

// ── Dock entry states ─────────────────────────────────────────────────────────
// Called after the robot stops at (0,0). leftRowBehavior() at arrival tells us
// which direction the robot is physically facing:
//   true  → facing +X  → state 6 (handleStateDockEntryEven)
//   false → facing -X  → state 7 (handleStateDockEntryOdd)
//
// Target heading when docked (front-out, matching initialOrientationTurn()):
//   pos 0  left,  opening across  → must face +X
//   pos 1  right, opening across  → must face -X
//   pos 2  left,  opening along   → must face toward street (-Y); 90° turn then drive in
//   pos 3  right, opening along   → must face toward street (-Y); 90° turn then drive in
//
// All delay() values are starting estimates — tune on hardware.
void handleStateDockEntryEven() {   // arrived facing +X
    switch (dockPosition) {
        case 0:                     // left, opening across — +X is already front-out
            break;
        case 1:                     // right, opening across — need -X, spin 180°
            turnAround();
            break;
        case 2:                     // left, opening along — +X → turn right → face -Y (street)
            turnRight(); delay(500); stopMotors();
            moveForward(); delay(300); stopMotors();   // drive into dock
            break;
        case 3:                     // right, opening along — +X → turn left → face -Y (street)
            turnLeft();  delay(500); stopMotors();
            moveForward(); delay(300); stopMotors();   // drive into dock
            break;
    }
    resetEncoders();
    state = 0;
    Serial.println("[Dock] Entry reorientation complete (even arrival).");
}

void handleStateDockEntryOdd() {    // arrived facing -X
    switch (dockPosition) {
        case 0:                     // left, opening across — need +X, spin 180°
            turnAround();
            break;
        case 1:                     // right, opening across — -X is already front-out
            break;
        case 2:                     // left, opening along — -X → turn left → face -Y (street)
            turnLeft();  delay(500); stopMotors();
            moveForward(); delay(300); stopMotors();   // drive into dock
            break;
        case 3:                     // right, opening along — -X → turn right → face -Y (street)
            turnRight(); delay(500); stopMotors();
            moveForward(); delay(300); stopMotors();   // drive into dock
            break;
    }
    resetEncoders();
    state = 0;
    Serial.println("[Dock] Entry reorientation complete (odd arrival).");
}

void handleStateDocked() {
    // Lock switch overrides everything — robot stays docked no matter what.
    if (robotLocked) return;

    static bool initialized = false;
    if (!initialized) {
        returnMode = false;
        snowForecasted = false;
        initialized = true;
    }

    // Block deployment until the user confirms via the app.
    if (!drivewayClear) return;

    // Block deployment outside the user's configured time window.
    if (!isWithinSchedule()) return;

    // ── Resume interrupted run ────────────────────────────────────────────────
    // If the robot returned mid-run for battery or salt, hold here until both
    // are back to acceptable levels, then retrace the outward path to the saved
    // position and resume spreading from where it left off.
    if (hasSavedPosition) {
        if (batteryPercent >= BATTERY_RESUME_PCT && saltHopperFull) {
            Serial.printf("[Resume] Battery %u%%  salt full — retracing to (%.2f ft, %.2f ft) row %d.\n",
                          batteryPercent, savedPosX, savedPosY, savedCount);
            drivewayClear    = false;
            initialized      = false;
            yawCalibrated    = yawPreCalibrated; // skip timed window if walk already done
            yawCalibMax      = 0.0f;
            lowBatteryReturn = false;
            lowSaltReturn    = false;
            resumeMode       = true;
            count            = 0;
            positionX        = 0.0;
            positionY        = 0.0;
            initialOrientationTurn();
            state            = 1;
        }
        // Don't check for new snow while a run is still in progress.
        return;
    }

    // ── Fresh run: wait for snow forecast ─────────────────────────────────────
    snowForecasted = forecastSnow();
    if (snowForecasted) {
        drivewayClear    = false;
        initialized      = false;
        yawCalibrated    = yawPreCalibrated; // skip timed window if walk already done
        yawCalibMax      = 0.0f;
        lowBatteryReturn = false;
        lowSaltReturn    = false;
        count            = 0;
        positionX        = 0.0;
        positionY        = 0.0;
        initialOrientationTurn();
        state            = 1;
    }
}

void handleStateDrivingStraight() {
    // Track whether this is a fresh entry into the driving state so we can
    // reset the encoders once at the start of each new row.
    static bool   entered   = false;
    static double rowStartX = 0.0;

    if (!entered) {
        resetEncoders();       // zero the pulse counts for this new row
        rowStartX = positionX; // remember where this row started on the X axis
        // Open the calibration window on the very first row of each deployment.
        if (!yawCalibrated) calibStartMs = millis();
        entered = true;
    }

    // ── Yaw-rate calibration window ───────────────────────────────────────────
    // During the first YAW_CALIBRATION_DURATION_MS of the first row, record the
    // peak absolute yaw rate observed during normal driving. Once the window
    // expires that peak becomes the new baseline. Slip detection is suspended
    // while calibrating so a transient bump doesn't abort the calibration.
    if (!yawCalibrated) {
        float yr = fabsf(getGyroYawRate());
        if (yr > yawCalibMax) yawCalibMax = yr;

        if (millis() - calibStartMs >= YAW_CALIBRATION_DURATION_MS) {
            calibratedMaxYawRate = yawCalibMax;
            yawCalibrated        = true;
            Serial.printf("[Calib] Max normal yaw: %.2f dps  |  slip threshold: %.2f dps\n",
                          calibratedMaxYawRate,
                          calibratedMaxYawRate + YAW_CALIBRATION_EXCESS_DPS);
        }
        // Fall through — keep driving during calibration; obstacle checks still active.

    } else if (isSlipping()) {
        // ── Slip recovery ─────────────────────────────────────────────────────
        // Discard encoder pulses that built up during the slip so they don't
        // corrupt row-distance tracking.
        stopMotors();
        stopSalt();
        resetEncoders();

        Serial.printf("[Slip] Detected at (%.2f ft, %.2f ft) — backing up and reorienting.\n",
                      positionX, positionY);

        // Back up to move the robot off the icy patch.
        moveBackward();
        delay(800);
        stopMotors();

        // Turn to face "up the driveway" (+Y direction) based on current row direction.
        if (leftRowBehavior()) {
            turnLeft();
        } else {
            turnRight();
        }
        delay(500);
        stopMotors();

        // Discard backup/turn pulses so the next row starts with a clean count.
        resetEncoders();
        entered = false;  // re-initialise row tracking from the new position
        return;
    }

    // Update positionX from actual encoder distance rather than a fixed step
    // per loop tick, so position tracking reflects real wheel movement.
    double dist = getEncoderDistanceFt();
    positionX = leftRowBehavior() ? rowStartX + dist  // away from dock side
                                  : rowStartX - dist; // back toward dock side

    if (returnMode) {
        // Don't spread salt on the return trip — the driveway is already covered.
        moveForward();

        // ── Dock arrival ──────────────────────────────────────────────────────
        // Accept docking whenever both axes are within tolerance of (0, 0).
        if (fabsf(positionX) <= DOCK_TOLERANCE_FT && fabsf(positionY) <= DOCK_TOLERANCE_FT) {
            stopMotors();
            stopSalt();
            entered = false;
            // Determine whether this was a forced return (battery/salt) or a
            // natural end-of-run.  On forced return the saved position is kept
            // so the robot can resume; on natural completion it is cleared.
            bool forcedReturn = lowBatteryReturn || lowSaltReturn;
            lowBatteryReturn  = false;
            lowSaltReturn     = false;
            if (forcedReturn) {
                Serial.printf("[Dock] Forced return — saved pos (%.2f ft, %.2f ft) row %d — awaiting refill/recharge.\n",
                              savedPosX, savedPosY, savedCount);
                // hasSavedPosition stays true; robot will resume when ready.
            } else {
                hasSavedPosition = false;
                resumeMode       = false;
                Serial.println("[Dock] Run complete — driveway fully salted.");
            }
            // Transition to dock-entry reorientation state based on arrival heading.
            // leftRowBehavior() true = robot facing +X (state 6), false = facing -X (state 7).
            state = leftRowBehavior() ? 6 : 7;
            return;
        }

        // ── Corrective turn: displaced away from dock side ───────────────────
        {
            bool dockOnLeft = (dockPosition == 0 || dockPosition == 2);
            if (dockOnLeft && positionX < -DOCK_TOLERANCE_FT && fabsf(positionY) <= DOCK_TOLERANCE_FT) {
                stopMotors();
                Serial.println("[Nav] Displaced left of dock — corrective right turn.");
                turnRight();
                delay(500);
                stopMotors();
                resetEncoders();
                entered = false;
                return;
            }
            if (!dockOnLeft && positionX > DOCK_TOLERANCE_FT && fabsf(positionY) <= DOCK_TOLERANCE_FT) {
                stopMotors();
                Serial.println("[Nav] Displaced right of dock — corrective left turn.");
                turnLeft();
                delay(500);
                stopMotors();
                resetEncoders();
                entered = false;
                return;
            }
        }

        // Edge/obstacle detected — pick the correct return-turn direction.
        if (checkForObstacles() && leftRowBehavior()) {
            entered = false;
            state = 4;
        } else if (checkForObstacles() && !leftRowBehavior()) {
            entered = false;
            state = 5;
        }
    } else {
        moveForward();

        // ── Resume: check whether we have reached the saved position ──────────
        // While resumeMode is active the robot retraces already-salted rows
        // without spreading.  Once it reaches the saved row and X coordinate,
        // resumeMode turns off and normal salt-spreading resumes.
        if (resumeMode && count == savedCount) {
            // Even rows move in +X direction — stop once we've reached or passed savedPosX.
            // Odd rows move in −X direction — stop once we've reached or passed savedPosX.
            // No extra tolerance here: we just need to have arrived at the saved spot,
            // not merely be "near" it (which was causing immediate false-triggers at X≈0).
            bool reached = leftRowBehavior()
                           ? (positionX >= savedPosX)
                           : (positionX <= savedPosX);
            if (reached) {
                resumeMode       = false;
                hasSavedPosition = false;
                Serial.printf("[Resume] Reached saved pos (%.2f ft, %.2f ft) — salt spreading resumed.\n",
                              positionX, positionY);
                // Fall through — spreadSalt() will now be called below.
            }
        }

        // Only spread salt on genuine forward passes, not while retracing rows.
        if (!resumeMode) spreadSalt();

        // Edge/obstacle detected — transition to the matching turn state.
        if (checkForObstacles() && leftRowBehavior()) {
            stopSalt();
            entered = false;
            state = 2;
        } else if (checkForObstacles() && !leftRowBehavior()) {
            stopSalt();
            entered = false;
            state = 3;
        }
    }
}

void handleStateTurnLeft() {
    stopSalt(); // ensure gate is closed during the turn manoeuvre
    // returnMode may already be true (e.g. low-battery return triggered between ticks).
    if (returnMode || positionY + ROW_WIDTH_FT >= drivewayLengthY) {
        returnMode = true;
        turnAround();
        state = 4;
    } else {
        turnLeft();
        resetEncoders();   // zero counts before the lateral move
        moveForward();     // advance one row width
        positionY += getEncoderDistanceFt(); // update Y from actual wheel movement
        turnLeft();
        if (!resumeMode) spreadSalt(); // don't spread while retracing rows to saved position
        count++;
        state = 1;
    }
}

void handleStateTurnRight() {
    stopSalt(); // ensure gate is closed during the turn manoeuvre
    // returnMode may already be true (e.g. low-battery return triggered between ticks).
    if (returnMode || positionY + ROW_WIDTH_FT >= drivewayLengthY) {
        returnMode = true;
        turnAround();
        state = 5;
    } else {
        turnRight();
        resetEncoders();   // zero counts before the lateral move
        moveForward();     // advance one row width
        positionY += getEncoderDistanceFt(); // update Y from actual wheel movement
        turnRight();
        count++;
        state = 1;
    }
}

void handleStateReturnLeft() {
    turnRight();
    resetEncoders();   // zero counts before the lateral move
    moveForward();     // step back one row width toward dock
    positionY -= getEncoderDistanceFt(); // update Y from actual wheel movement
    turnRight();
    count--;
    state = 1;
}

void handleStateReturnRight() {
    turnLeft();
    resetEncoders();   // zero counts before the lateral move
    moveForward();     // step back one row width toward dock
    positionY -= getEncoderDistanceFt(); // update Y from actual wheel movement
    turnLeft();
    count--;
    state = 1;
}