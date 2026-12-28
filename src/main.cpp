// LiftCoach - Standalone Embedded Weightlifting Coach
// Board: Seeed Studio XIAO ESP32-C3
//
// The distance sensor tracks the bar's range of motion and speed.
// The accelerometer measures tilt and lateral acceleration.
// A vibration motor alerts the lifter when the speed exceeds a limit.
//
// Hold the bar at its starting position when powering on.
// Optional control and set results are available over USB Serial (115200).

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_LIS3DH.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_VL53L0X.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

// Hardware configuration
const int MOTOR_PIN = D1;
const int SDA_PIN = D4;
const int SCL_PIN = D5;
const uint8_t ACCEL_ADDRESS = 0x18;
const uint8_t TOF_ADDRESS = 0x29;

// Measurement and feedback settings
const int MIN_DISTANCE_MM = 30;
const int MAX_DISTANCE_MM = 2000;
const float MAX_TILT_DEGREES = 10.0f;
const float GRAVITY = 9.81f;

const int DEFAULT_TRAVEL_MM = 150;
const int DEFAULT_SPEED_CM_S = 60;
const uint32_t SAMPLE_INTERVAL_MS = 10;
const uint32_t CALIBRATION_TIME_MS = 1800;
const uint32_t CALIBRATION_TIMEOUT_MS = 15000;
const uint32_t RANGE_TIMEOUT_MS = 350;

const uint32_t MOTOR_PULSE_MS = 300;
const uint32_t MOTOR_COOLDOWN_MS = 650;

// A finished repetition stores its duration and maximum travel.
struct Rep {
    uint32_t durationMs;
    int travelMm;
};

class RepCounter {
public:
    static const int MAX_REPS = 120;

    Rep reps[MAX_REPS];
    int count = 0;
    int minimumTravel = DEFAULT_TRAVEL_MM;
    float baseline = 0;
    bool moving = false;
    bool qualified = false;
    bool returning = false;
    bool needsHome = false;
    uint32_t movementStart = 0;

    void reset(float startingDistance, int travel) {
        count = 0;
        baseline = startingDistance;
        minimumTravel = travel;
        cancel();
        needsHome = false;
        haveValidReading = false;
    }

    void cancel() {
        moving = false;
        qualified = false;
        direction = 0;
        peakTravel = 0;
        returning = false;
    }

    void invalidReading(uint32_t now) {
        if (haveValidReading && now - lastValidReading > RANGE_TIMEOUT_MS) {
            cancel();
            needsHome = true;
        }
    }

    // A rep must leave the starting position, travel far enough,
    // and return to the starting position for at least 100 ms.
    bool update(float distance, uint32_t now) {
        if (count >= MAX_REPS) {
            return false;
        }

        invalidReading(now);
        lastValidReading = now;
        haveValidReading = true;

        float displacement = distance - baseline;
        float departure = fmaxf(25.0f, minimumTravel * 0.30f);
        float homeTolerance = fmaxf(15.0f, minimumTravel * 0.18f);

        // After losing the sensor signal, return home before counting again.
        if (needsHome) {
            if (fabsf(displacement) <= homeTolerance) {
                needsHome = false;
            }
            return false;
        }

        if (!moving) {
            if (fabsf(displacement) >= departure) {
                moving = true;
                direction = displacement > 0 ? 1 : -1;
                movementStart = now;
                peakTravel = fabsf(displacement);
            }
            return false;
        }

        // Track travel in whichever direction the movement started.
        float travel = direction * displacement;

        if (now - movementStart > 30000 || travel < -departure) {
            cancel();
            needsHome = true;
            return false;
        }

        if (travel > peakTravel) {
            peakTravel = travel;
        }
        if (peakTravel >= minimumTravel) {
            qualified = true;
        }

        if (fabsf(displacement) > homeTolerance) {
            returning = false;
            return false;
        }

        if (!returning) {
            returning = true;
            returnedAt = now;
        }

        if (now - returnedAt < 100) {
            return false;
        }

        uint32_t duration = returnedAt - movementStart;
        bool complete = qualified && duration >= 300;

        if (complete) {
            reps[count] = {duration, (int)lroundf(peakTravel)};
            count++;
        }

        cancel();
        return complete;
    }

private:
    int direction = 0;
    float peakTravel = 0;
    uint32_t returnedAt = 0;
    uint32_t lastValidReading = 0;
    bool haveValidReading = false;
};

// Lateral acceleration is used as a simple indicator of bar stability.
// It is an experimental measurement, not a validated lifting-form score.
struct StabilityResult {
    float rms = 0;
    float peak = 0;
    float coverage = 0;
    int score = -1;
};

class StabilityTracker {
public:
    void reset(uint32_t now) {
        sumSquared = 0;
        peak = 0;
        validTime = 0;
        lastSample = now;
        samples = 0;
    }

    void sample(uint32_t now, bool valid, float lateral) {
        uint32_t dt = now - lastSample;
        lastSample = now;

        if (!valid || !isfinite(lateral) || dt == 0 || dt > 25) {
            return;
        }

        // Time-weighted RMS gives each measurement its proper weight.
        sumSquared += lateral * lateral * dt;
        validTime += dt;
        peak = fmaxf(peak, lateral);
        samples++;
    }

    StabilityResult result(uint32_t duration) const {
        StabilityResult result;

        if (duration > 0) {
            result.coverage = fminf(100.0f, 100.0f * validTime / duration);
        }

        // Do not assign a score when too few samples are usable.
        if (samples < 15 || result.coverage < 60 || validTime == 0) {
            return result;
        }

        result.rms = sqrtf(sumSquared / validTime);
        result.peak = peak;

        // Lower lateral acceleration produces a higher stability score.
        result.score = (int)lroundf(fmaxf(0.0f, 100.0f - 25.0f * result.rms));
        return result;
    }

private:
    float sumSquared = 0;
    float peak = 0;
    uint32_t validTime = 0;
    uint32_t lastSample = 0;
    unsigned int samples = 0;
};

struct Vector3 {
    float x;
    float y;
    float z;
};

float magnitude(Vector3 v) {
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

Vector3 subtract(Vector3 a, Vector3 b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

float dotProduct(Vector3 a, Vector3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vector3 scale(Vector3 v, float factor) {
    return {v.x * factor, v.y * factor, v.z * factor};
}

// Sensor objects and exercise state
Adafruit_LIS3DH accelerometer;
Adafruit_VL53L0X distanceSensor;
RepCounter repCounter;
StabilityTracker stability;
StabilityResult repStability[RepCounter::MAX_REPS];

enum Phase { IDLE, CALIBRATING, ACTIVE, FINISHED };
Phase phase = IDLE;

bool accelerometerOK = false;
bool distanceSensorOK = false;
bool feedbackEnabled = true;
int minimumTravelMm = DEFAULT_TRAVEL_MM;
float speedLimitCmS = DEFAULT_SPEED_CM_S;
const char* message = "Ready. Start at one end of the lift.";

uint32_t setStart = 0;
uint32_t finishedElapsed = 0;
uint32_t lastAccelSample = 0;
uint32_t lastDistanceSample = 0;

// Calibration state
uint32_t calibrationStart = 0;
uint32_t stableSince = 0;
int calibrationSamples = 0;
Vector3 accelerationSum = {0, 0, 0};
float distanceSum = 0;
float firstCalibrationDistance = 0;

// Accelerometer state (m/s^2)
Vector3 acceleration = {0, 0, 0};
Vector3 referenceGravity = {0, 0, 0};
Vector3 estimatedGravity = {0, 0, 0};
float accelerationMagnitude = 0;
float referenceMagnitude = GRAVITY;
float tiltDegrees = 0;
bool accelerationValid = false;
bool orientationKnown = false;
bool orientationValid = false;

// Distance and speed state (mm and cm/s)
int rawDistanceMm = 0;
float filteredDistanceMm = 0;
bool distanceValid = false;
bool filterReady = false;
uint32_t lastRangeReading = 0;

float speedCmS = 0;
float previousDistanceMm = 0;
uint32_t previousRangeTime = 0;
bool speedValid = false;
bool havePreviousRange = false;
int consecutiveFastSamples = 0;

// Vibration motor state
bool motorOn = false;
uint32_t motorStarted = 0;
uint32_t lastMotorPulse = 0;
uint32_t motorPulses = 0;

void stopMotor() {
    digitalWrite(MOTOR_PIN, LOW);
    motorOn = false;
}

void pulseMotor(uint32_t now) {
    if (!motorOn) {
        digitalWrite(MOTOR_PIN, HIGH);
        motorOn = true;
        motorStarted = now;
        lastMotorPulse = now;
        motorPulses++;
    }
}

// Turn the motor off without blocking sensor measurements with delay().
void serviceMotor(uint32_t now) {
    if (motorOn && now - motorStarted >= MOTOR_PULSE_MS) {
        stopMotor();
    }
}

const char* phaseName() {
    switch (phase) {
        case CALIBRATING: return "calibrating";
        case ACTIVE: return "active";
        case FINISHED: return "finished";
        default: return "idle";
    }
}

uint32_t elapsedTime() {
    if (phase == ACTIVE) {
        return millis() - setStart;
    }
    if (phase == FINISHED) {
        return finishedElapsed;
    }
    return 0;
}

void finishSet() {
    finishedElapsed = elapsedTime();
    phase = FINISHED;
    speedValid = false;
    repCounter.cancel();
    stopMotor();
    message = "Set complete. Enter results or start a new exercise.";
}

void clearCalibration() {
    calibrationSamples = 0;
    accelerationSum = {0, 0, 0};
    distanceSum = 0;
    stableSince = 0;
}

// Lateral acceleration is the component perpendicular to gravity.
float lateralAcceleration(Vector3 reading, Vector3 reference) {
    float length = magnitude(reference);
    if (length < 0.5f) {
        return NAN;
    }

    // Divide each component by the magnitude to get a unit vector.
    Vector3 unitGravity = {
        reference.x / length,
        reference.y / length,
        reference.z / length
    };
    float parallel = dotProduct(reading, unitGravity);
    Vector3 lateral = subtract(reading, scale(unitGravity, parallel));
    return magnitude(lateral);
}

void sampleAccelerometer(uint32_t now) {
    accelerationValid = false;

    if (accelerometerOK) {
        sensors_event_t event;
        if (accelerometer.getEvent(&event)) {
            acceleration = {
                event.acceleration.x,
                event.acceleration.y,
                event.acceleration.z
            };
            accelerationMagnitude = magnitude(acceleration);
            accelerationValid = isfinite(accelerationMagnitude)
                                && accelerationMagnitude > 0.5f;
        }
    }

    if (!orientationKnown || !accelerationValid) {
        orientationValid = false;
        if (phase == ACTIVE && repCounter.moving) {
            stability.sample(now, false, 0);
        }
        return;
    }

    float gravityDeviation = fabsf(accelerationMagnitude - referenceMagnitude);

    // Motor vibration can contaminate acceleration measurements.
    bool settling = motorPulses > 0
                    && now - lastMotorPulse < MOTOR_PULSE_MS + 150;

    if (motorOn || settling) {
        if (phase == ACTIVE && repCounter.moving) {
            stability.sample(now, false, 0);
        }
        return;
    }

    float denominator = referenceMagnitude * magnitude(estimatedGravity);
    float cosine = 0;

    if (denominator > 0.01f) {
        cosine = dotProduct(referenceGravity, estimatedGravity) / denominator;
    }

    // Clamp the cosine to the valid domain of acos().
    cosine = fmaxf(-1.0f, fminf(1.0f, cosine));
    tiltDegrees = acosf(cosine) * 180.0f / PI;
    orientationValid = tiltDegrees <= MAX_TILT_DEGREES;

    if (phase == ACTIVE && repCounter.moving) {
        float lateral = lateralAcceleration(acceleration, referenceGravity);
        bool usable = orientationValid && isfinite(lateral)
                      && distanceValid && !repCounter.returning;
        stability.sample(now, usable, lateral);
    }

    // Update the gravity estimate only when acceleration is near gravity.
    if (gravityDeviation < 1.5f) {
        estimatedGravity.x = 0.94f * estimatedGravity.x + 0.06f * acceleration.x;
        estimatedGravity.y = 0.94f * estimatedGravity.y + 0.06f * acceleration.y;
        estimatedGravity.z = 0.94f * estimatedGravity.z + 0.06f * acceleration.z;
    }
}

// Calculate the speed from two consecutive distance measurements.
void updateSpeed(uint32_t now) {
    if (phase != ACTIVE || !distanceValid || !orientationValid) {
        speedValid = false;
        havePreviousRange = false;
        consecutiveFastSamples = 0;
        return;
    }

    uint32_t dt = now - previousRangeTime;

    if (havePreviousRange && dt >= 20 && dt <= 200) {
        // mm/ms * 100 converts the distance derivative to cm/s.
        float instantaneousSpeed =
            fabsf(rawDistanceMm - previousDistanceMm) * 100.0f / dt;

        if (instantaneousSpeed <= 300) {
            // Smooth noisy measurements with an exponential moving average.
            if (speedValid) {
                speedCmS = 0.45f * speedCmS + 0.55f * instantaneousSpeed;
            } else {
                speedCmS = instantaneousSpeed;
            }
            speedValid = true;

            if (speedCmS > speedLimitCmS) {
                consecutiveFastSamples++;
            } else {
                consecutiveFastSamples = 0;
            }

            bool cooldownComplete = motorPulses == 0
                                    || now - lastMotorPulse >= MOTOR_COOLDOWN_MS;

            if (feedbackEnabled && consecutiveFastSamples >= 2
                && !motorOn && cooldownComplete) {
                pulseMotor(now);
                consecutiveFastSamples = 0;
            }
        } else {
            speedValid = false;
            consecutiveFastSamples = 0;
        }
    } else {
        speedValid = false;
        consecutiveFastSamples = 0;
    }

    previousDistanceMm = rawDistanceMm;
    previousRangeTime = now;
    havePreviousRange = true;
}

void calibrate(uint32_t now) {
    if (now - calibrationStart > CALIBRATION_TIMEOUT_MS) {
        phase = IDLE;
        message = "Calibration timed out. Hold still and aim the sensor "
                  "at a valid target, then try again.";
        clearCalibration();
        return;
    }

    if (!accelerationValid || !distanceValid
        || fabsf(accelerationMagnitude - GRAVITY) > 1.5f) {
        clearCalibration();
        message = "Hold still with a clear distance reading to calibrate.";
        return;
    }

    if (calibrationSamples > 0) {
        Vector3 average = {
            accelerationSum.x / calibrationSamples,
            accelerationSum.y / calibrationSamples,
            accelerationSum.z / calibrationSamples
        };

        bool distanceChanged =
            fabsf(rawDistanceMm - firstCalibrationDistance) > 25;
        bool accelerationChanged =
            magnitude(subtract(acceleration, average)) > 0.9f;

        if (distanceChanged || accelerationChanged) {
            clearCalibration();
        }
    }

    if (calibrationSamples == 0) {
        stableSince = now;
        firstCalibrationDistance = rawDistanceMm;
    }

    calibrationSamples++;
    accelerationSum.x += acceleration.x;
    accelerationSum.y += acceleration.y;
    accelerationSum.z += acceleration.z;
    distanceSum += rawDistanceMm;
    message = "Calibrating. Keep the bar still at the starting position.";

    if (now - stableSince < CALIBRATION_TIME_MS || calibrationSamples < 12) {
        return;
    }

    // The averages establish our starting distance and gravity reference.
    referenceGravity = {
        accelerationSum.x / calibrationSamples,
        accelerationSum.y / calibrationSamples,
        accelerationSum.z / calibrationSamples
    };
    referenceMagnitude = magnitude(referenceGravity);
    estimatedGravity = referenceGravity;
    orientationKnown = true;
    orientationValid = true;
    tiltDegrees = 0;

    filteredDistanceMm = distanceSum / calibrationSamples;
    filterReady = true;
    repCounter.reset(filteredDistanceMm, minimumTravelMm);

    setStart = now;
    phase = ACTIVE;
    message = "Ready. Move away from the start and return for one rep.";
}

void handleMissingRange(uint32_t now) {
    if (now - lastRangeReading <= RANGE_TIMEOUT_MS) {
        return;
    }

    distanceValid = false;
    speedValid = false;
    havePreviousRange = false;
    consecutiveFastSamples = 0;

    if (phase == ACTIVE) {
        repCounter.invalidReading(now);
        filterReady = false;
        message = "Distance sensor waiting for a valid reading.";
    }

    if (phase == CALIBRATING) {
        clearCalibration();
        if (now - calibrationStart > CALIBRATION_TIMEOUT_MS) {
            phase = IDLE;
            message = "Calibration timed out. Check the distance sensor.";
        }
    }
}

void updateRepMessage(bool counted) {
    if (!accelerationValid || !orientationValid) {
        if (counted) {
            message = "Rep recorded; orientation uncertain. "
                      "Travel may be inaccurate.";
        } else if (!accelerationValid) {
            message = "Accelerometer unavailable; "
                      "counting with valid distance only.";
        } else {
            message = "Tilted: rep counting continues. "
                      "Travel may be inaccurate; speed feedback paused.";
        }
    } else if (counted) {
        message = "Rep recorded. Ready for the next rep.";
    } else if (repCounter.needsHome) {
        message = "Return to the starting position before beginning a new rep.";
    } else if (repCounter.moving) {
        if (repCounter.qualified) {
            message = "Return to the starting position.";
        } else {
            message = "Continue the movement.";
        }
    } else {
        message = "Ready for the next rep.";
    }
}

void updateRepCount(uint32_t now) {
    // Valid ToF measurements can count reps even when the bar is tilted.
    if (!distanceValid) {
        repCounter.invalidReading(now);
        filterReady = false;
        message = "Distance invalid. Aim at a clear target in range.";
        return;
    }

    if (!filterReady) {
        filteredDistanceMm = rawDistanceMm;
        filterReady = true;
    } else {
        filteredDistanceMm = 0.55f * filteredDistanceMm + 0.45f * rawDistanceMm;
    }

    bool wasMoving = repCounter.moving;
    uint32_t oldStart = repCounter.movementStart;
    bool counted = repCounter.update(filteredDistanceMm, now);

    if (counted) {
        int index = repCounter.count - 1;
        repStability[index] = stability.result(repCounter.reps[index].durationMs);
    }

    bool newMovement = repCounter.moving
                       && (!wasMoving || repCounter.movementStart != oldStart);

    if (newMovement || !repCounter.moving) {
        stability.reset(now);
    }

    if (repCounter.count >= RepCounter::MAX_REPS) {
        finishSet();
        message = "Rep limit reached. Enter results to view the set.";
        return;
    }

    updateRepMessage(counted);
}

void sampleDistance(uint32_t now) {
    if (!distanceSensorOK || !distanceSensor.isRangeComplete()) {
        handleMissingRange(now);
        return;
    }

    rawDistanceMm = distanceSensor.readRangeResult();
    int rangeStatus = distanceSensor.readRangeStatus();
    now = millis();
    lastRangeReading = now;

    distanceValid = rangeStatus == 0
                    && rawDistanceMm >= MIN_DISTANCE_MM
                    && rawDistanceMm <= MAX_DISTANCE_MM;

    updateSpeed(now);

    if (!accelerometerOK || !distanceSensorOK) {
        message = "Sensor not detected. Check I2C wiring and restart.";
        return;
    }

    if (phase == CALIBRATING) {
        calibrate(now);
    } else if (phase == ACTIVE) {
        updateRepCount(now);
    }
}

// Serial Monitor interface (optional; no phone or Wi-Fi is required).

void printStatus() {
    Serial.printf("Phase: %s | Reps: %d | Elapsed: %.1f s | Motor pulses: %lu\n",
                  phaseName(), repCounter.count, elapsedTime() / 1000.0f,
                  (unsigned long)motorPulses);

    Serial.print("Distance (mm): ");
    if (distanceValid) {
        Serial.println(rawDistanceMm);
    } else {
        Serial.println("Invalid");
    }

    Serial.print("Speed (cm/s): ");
    if (speedValid) {
        Serial.println(speedCmS, 1);
    } else {
        Serial.println("Unavailable");
    }

    Serial.println(message);
}

void printResults() {
    // CSV format so a set can be copied into a spreadsheet.
    Serial.println("rep,duration_s,travel_cm,stability,"
                   "lateral_rms_m_s2,lateral_peak_m_s2,coverage_pct");

    for (int i = 0; i < repCounter.count; i++) {
        const Rep& rep = repCounter.reps[i];
        const StabilityResult& result = repStability[i];

        Serial.printf("%d,%.3f,%.1f,", i + 1,
                      rep.durationMs / 1000.0f, rep.travelMm / 10.0f);

        if (result.score >= 0) {
            Serial.printf("%d,%.3f,%.3f,", result.score,
                          result.rms, result.peak);
        } else {
            Serial.print(",,,");
        }

        Serial.println(result.coverage, 0);
    }
}

void beginSet(int travelMm, int speedLimit, bool enableFeedback) {
    if (phase == ACTIVE || phase == CALIBRATING) {
        Serial.println("Finish the current set first.");
        return;
    }

    if (!accelerometerOK || !distanceSensorOK) {
        Serial.println("Sensor missing. Check wiring and restart.");
        return;
    }

    if (travelMm < 50 || travelMm > 800
        || speedLimit < 15 || speedLimit > 200) {
        Serial.println("Travel must be 5-80 cm; speed must be 15-200 cm/s.");
        return;
    }

    minimumTravelMm = travelMm;
    speedLimitCmS = speedLimit;
    feedbackEnabled = enableFeedback;

    repCounter.reset(0, travelMm);
    stability.reset(millis());
    finishedElapsed = 0;
    motorPulses = 0;
    speedValid = false;
    havePreviousRange = false;
    consecutiveFastSamples = 0;
    orientationKnown = false;
    orientationValid = false;
    filterReady = false;

    stopMotor();
    clearCalibration();
    calibrationStart = millis();
    phase = CALIBRATING;
    message = "Hold still while calibrating.";
    printStatus();
}

void printHelp() {
    Serial.println("Commands: start [travel_cm] [speed_cm_s] [feedback_0_or_1]");
    Serial.println("finish | status | results | motor | help");
}

void handleCommand(String line) {
    line.trim();
    line.toLowerCase();

    if (line == "start" || line.startsWith("start ")) {
        int travel = minimumTravelMm / 10;
        int speed = (int)speedLimitCmS;
        int feedback = feedbackEnabled ? 1 : 0;

        if (line.length() > 5) {
            char extra;
            int fields = sscanf(line.c_str() + 5, "%d %d %d %c",
                                &travel, &speed, &feedback, &extra);

            if (fields < 1 || fields > 3 || travel < 5 || travel > 80
                || (feedback != 0 && feedback != 1)) {
                Serial.println("Usage: start [5-80 cm] [15-200 cm/s] [0 or 1]");
                return;
            }
        }

        beginSet(travel * 10, speed, feedback == 1);
    } else if (line == "finish") {
        if (phase == ACTIVE || phase == CALIBRATING) {
            finishSet();
        }
        printStatus();
        printResults();
    } else if (line == "status") {
        printStatus();
    } else if (line == "results") {
        printResults();
    } else if (line == "motor") {
        if (phase == ACTIVE || phase == CALIBRATING) {
            Serial.println("Finish the set before testing the motor.");
        } else {
            pulseMotor(millis());
        }
    } else if (line == "help") {
        printHelp();
    } else if (line.length() > 0) {
        Serial.println("Unknown command. Type help.");
    }
}

// Read one line at a time without blocking the main sensor loop.
void serviceSerial() {
    static String buffer;
    static bool overflow = false;

    while (Serial.available()) {
        char ch = (char)Serial.read();

        if (ch == '\n' || ch == '\r') {
            if (!overflow && buffer.length() > 0) {
                handleCommand(buffer);
            }
            buffer = "";
            overflow = false;
        } else if (!overflow) {
            if (buffer.length() < 80) {
                buffer += ch;
            } else {
                overflow = true;
                Serial.println("Command too long.");
            }
        }
    }
}

void reportChanges() {
    static Phase previousPhase = IDLE;
    static int previousCount = 0;

    if (phase == previousPhase && repCounter.count == previousCount) {
        return;
    }

    printStatus();

    if (repCounter.count > previousCount) {
        int index = repCounter.count - 1;
        const Rep& rep = repCounter.reps[index];

        Serial.printf("Rep %d: %.2f s, %.1f cm, stability ",
                      index + 1, rep.durationMs / 1000.0f, rep.travelMm / 10.0f);

        if (repStability[index].score >= 0) {
            Serial.println(repStability[index].score);
        } else {
            Serial.println("Unavailable");
        }
    }

    previousPhase = phase;
    previousCount = repCounter.count;
}

void setup() {
    pinMode(MOTOR_PIN, OUTPUT);
    stopMotor();
    Serial.begin(115200);
    Wire.begin(SDA_PIN, SCL_PIN);

    accelerometerOK = accelerometer.begin(ACCEL_ADDRESS);
    if (accelerometerOK) {
        accelerometer.setRange(LIS3DH_RANGE_4_G);
        accelerometer.setDataRate(LIS3DH_DATARATE_100_HZ);
    }

    distanceSensorOK = distanceSensor.begin(
        TOF_ADDRESS, false, &Wire, Adafruit_VL53L0X::VL53L0X_SENSE_LONG_RANGE
    );

    if (distanceSensorOK) {
        distanceSensorOK = distanceSensor.startRangeContinuous(60);
        lastRangeReading = millis();
    }

    Serial.printf("LIS3DH: %s | VL53L0X: %s\n",
                  accelerometerOK ? "OK" : "FAILED",
                  distanceSensorOK ? "OK" : "FAILED");

    printHelp();

    // Automatically begin calibration when the device powers on.
    beginSet(DEFAULT_TRAVEL_MM, DEFAULT_SPEED_CM_S, true);
}

void loop() {
    serviceSerial();

    uint32_t now = millis();
    serviceMotor(now);

    if (now - lastAccelSample >= SAMPLE_INTERVAL_MS) {
        lastAccelSample = now;
        sampleAccelerometer(now);
    }

    if (now - lastDistanceSample >= SAMPLE_INTERVAL_MS) {
        lastDistanceSample = now;
        sampleDistance(now);
    }

    reportChanges();
    delay(1);
}
