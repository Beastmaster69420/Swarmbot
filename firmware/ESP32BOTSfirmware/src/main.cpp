
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
#include <string.h>
#include <stdio.h>

// =====================================================
// 1. SELECT BOT
// =====================================================
const int BOT_ID = 10; // Change to 10, 11, or 12

// =====================================================
// 2. BOT PROFILES
// =====================================================
struct BotProfile
{
    int id;
    IPAddress ip;
    float scaleA;
    float scaleB;
    float dividerRatio;
};

BotProfile profiles[3] = {
    {10, IPAddress(192, 168, 1, 101), 0.9596, 1.0000, 5.5370},
    {11, IPAddress(192, 168, 1, 102), 1.0000, 1.0000, 5.5370},
    {12, IPAddress(192, 168, 1, 103), 1.0000, 1.0000, 5.5370}};

IPAddress local_IP;

float SCALE_A = 1.0;
float SCALE_B = 1.0;
float DIVIDER_RATIO = 5.5370;

// =====================================================
// 3. WIFI AND UDP
// =====================================================
const char *WIFI_SSID = "YOUR_WIFI_SSID";
const char *WIFI_PASS = "YOUR_WIFI_PASSWORD";

IPAddress gateway(192, 168, 1, 1);
IPAddress subnet(255, 255, 255, 0);

const unsigned int LOCAL_UDP_PORT = 8888;
const unsigned int TELEM_UDP_PORT = 8889;

IPAddress pythonHostIP(192, 168, 1, 100);

WiFiUDP udp;
char packetBuffer[64];

// =====================================================
// 4. MOTOR PINS
// =====================================================
const int PWMA = 25;
const int AIN2 = 26;
const int AIN1 = 27;
const int STBY = 23;

const int BIN1 = 14;
const int BIN2 = 16;
const int PWMB = 13;

const int VOLT_PIN = 34;

// =====================================================
// 5. CONTROL SETTINGS
// =====================================================
const int MAX_PWM = 255;
const int MAX_SLEW_STEP = 20;

const unsigned long WATCHDOG_TIMEOUT_MS = 500;
const unsigned long RAMP_INTERVAL_MS = 20;
const unsigned long TELEMETRY_INTERVAL_MS = 200;

// Battery protection
const float HARD_CUTOFF_V = 6.20;
const float REFERENCE_BATTERY_V = 8.00;

// Limit voltage compensation to avoid excessive PWM
const float MIN_VOLT_COMPENSATION = 0.85;
const float MAX_VOLT_COMPENSATION = 1.20;

// Constant speed mode starts OFF
bool constantSpeedMode = false;

// Requested motor PWM
int targetPwmL = 0;
int targetPwmR = 0;

// Ramped motor PWM
int currentPwmL = 0;
int currentPwmR = 0;

// Timing
unsigned long lastCmdMillis = 0;
unsigned long lastTelemMillis = 0;
unsigned long lastRampMillis = 0;

// Battery
float smoothedVoltage = 0.0;
bool voltageInitialized = false;
bool lowVoltCutoff = false;

// =====================================================
// 6. LOAD BOT PROFILE
// =====================================================
void loadBotProfile()
{
    for (int i = 0; i < 3; i++)
    {
        if (profiles[i].id == BOT_ID)
        {
            local_IP = profiles[i].ip;
            SCALE_A = profiles[i].scaleA;
            SCALE_B = profiles[i].scaleB;
            DIVIDER_RATIO = profiles[i].dividerRatio;
            return;
        }
    }

    Serial.println("ERROR: Invalid BOT_ID");

    while (true)
    {
        delay(1000);
    }
}

// =====================================================
// 7. BATTERY VOLTAGE MEASUREMENT
// =====================================================
float readBatteryVoltage()
{
    unsigned long sumMv = 0;

    for (int i = 0; i < 64; i++)
    {
        sumMv += analogReadMilliVolts(VOLT_PIN);
        delayMicroseconds(200);
    }

    float pinVolts = (sumMv / 64.0) / 1000.0;

    return pinVolts * DIVIDER_RATIO;
}

float updateBatteryVoltage()
{
    float measuredVoltage = readBatteryVoltage();

    if (!voltageInitialized)
    {
        smoothedVoltage = measuredVoltage;
        voltageInitialized = true;
    }
    else
    {
        smoothedVoltage =
            (0.85 * smoothedVoltage) +
            (0.15 * measuredVoltage);
    }

    if (smoothedVoltage > 3.0 &&
        smoothedVoltage < HARD_CUTOFF_V)
    {
        lowVoltCutoff = true;
    }

    return smoothedVoltage;
}

// =====================================================
// 8. VOLTAGE COMPENSATION
// =====================================================
int voltCompensate(int requestedPwm)
{
    if (!constantSpeedMode || requestedPwm == 0)
    {
        return requestedPwm;
    }

    if (!voltageInitialized || smoothedVoltage <= 0.0)
    {
        return requestedPwm;
    }

    float compensation =
        REFERENCE_BATTERY_V / smoothedVoltage;

    compensation = constrain(
        compensation,
        MIN_VOLT_COMPENSATION,
        MAX_VOLT_COMPENSATION);

    int compensatedPwm = (int)round(
        requestedPwm * compensation);

    return constrain(
        compensatedPwm,
        -MAX_PWM,
        MAX_PWM);
}

// =====================================================
// 9. MOTOR CALIBRATION COMPENSATION
// =====================================================
// Uses stored wheel calibration values.
// This is NOT real-time RPM feedback.
int rpmCompensate(int requestedPwm, float wheelScale)
{
    int compensatedPwm = (int)round(
        requestedPwm * wheelScale);

    return constrain(
        compensatedPwm,
        -MAX_PWM,
        MAX_PWM);
}

// =====================================================
// 10. RAW MOTOR CONTROL
// =====================================================
void driveMotorA(int signedPwm)
{
    if (signedPwm == 0)
    {
        digitalWrite(AIN1, HIGH);
        digitalWrite(AIN2, HIGH);
        analogWrite(PWMA, 0);
        return;
    }

    int magnitude = abs(signedPwm);

    if (signedPwm > 0)
    {
        digitalWrite(AIN2, HIGH);
        digitalWrite(AIN1, LOW);
    }
    else
    {
        digitalWrite(AIN2, LOW);
        digitalWrite(AIN1, HIGH);
    }

    analogWrite(PWMA, constrain(magnitude, 0, MAX_PWM));
}

void driveMotorB(int signedPwm)
{
    if (signedPwm == 0)
    {
        digitalWrite(BIN1, HIGH);
        digitalWrite(BIN2, HIGH);
        analogWrite(PWMB, 0);
        return;
    }

    int magnitude = abs(signedPwm);

    if (signedPwm > 0)
    {
        digitalWrite(BIN1, HIGH);
        digitalWrite(BIN2, LOW);
    }
    else
    {
        digitalWrite(BIN1, LOW);
        digitalWrite(BIN2, HIGH);
    }

    analogWrite(PWMB, constrain(magnitude, 0, MAX_PWM));
}

// =====================================================
// 11. APPLY MOTOR OUTPUTS
// =====================================================
void applyMotorOutputs()
{
    if (lowVoltCutoff)
    {
        driveMotorA(0);
        driveMotorB(0);
        return;
    }

    int voltageA = voltCompensate(currentPwmL);
    int voltageB = voltCompensate(currentPwmR);

    int finalA = rpmCompensate(voltageA, SCALE_A);
    int finalB = rpmCompensate(voltageB, SCALE_B);

    driveMotorA(finalA);
    driveMotorB(finalB);
}

// =====================================================
// 12. MOVEMENT FUNCTIONS
// =====================================================
void setMotorA(int pwm)
{
    targetPwmL = constrain(pwm, -MAX_PWM, MAX_PWM);
}

void setMotorB(int pwm)
{
    targetPwmR = constrain(pwm, -MAX_PWM, MAX_PWM);
}

void moveForward(int speed)
{
    speed = constrain(speed, 0, MAX_PWM);
    setMotorA(speed);
    setMotorB(speed);
}

void moveBackward(int speed)
{
    speed = constrain(speed, 0, MAX_PWM);
    setMotorA(-speed);
    setMotorB(-speed);
}

void rotateLeft(int speed)
{
    speed = constrain(speed, 0, MAX_PWM);
    setMotorA(-speed);
    setMotorB(speed);
}

void rotateRight(int speed)
{
    speed = constrain(speed, 0, MAX_PWM);
    setMotorA(speed);
    setMotorB(-speed);
}

void stopMotors()
{
    targetPwmL = 0;
    targetPwmR = 0;

    currentPwmL = 0;
    currentPwmR = 0;

    driveMotorA(0);
    driveMotorB(0);
}

void brakeMotors()
{
    stopMotors();
}

// =====================================================
// 13. PWM RAMP CONTROL
// =====================================================
int slewToward(int current, int target, int step)
{
    if (current < target)
    {
        return min(current + step, target);
    }

    if (current > target)
    {
        return max(current - step, target);
    }

    return target;
}

// =====================================================
// 14. UDP COMMAND HANDLING
// =====================================================
void handleUDP()
{
    int packetSize = udp.parsePacket();

    if (packetSize <= 0)
    {
        return;
    }

    int len = udp.read(
        packetBuffer,
        sizeof(packetBuffer) - 1);

    if (len <= 0)
    {
        return;
    }

    packetBuffer[len] = '\0';
    pythonHostIP = udp.remoteIP();

    int cmdL = 0;
    int cmdR = 0;
    int mode = 0;

    // CMD,leftPWM,rightPWM,mode
    int parsed = sscanf(
        packetBuffer,
        "CMD,%d,%d,%d",
        &cmdL,
        &cmdR,
        &mode);

    if (parsed >= 2)
    {
        targetPwmL = constrain(cmdL, -MAX_PWM, MAX_PWM);
        targetPwmR = constrain(cmdR, -MAX_PWM, MAX_PWM);

        // Third parameter is optional.
        // If omitted, preserve the current mode.
        if (parsed >= 3)
        {
            constantSpeedMode = (mode == 1);
        }

        lastCmdMillis = millis();

        Serial.print("CMD: ");
        Serial.print(targetPwmL);
        Serial.print(", ");
        Serial.print(targetPwmR);
        Serial.print(" | Constant speed: ");
        Serial.println(constantSpeedMode ? "ON" : "OFF");

        return;
    }

    // MODE,0 or MODE,1
    if (sscanf(packetBuffer, "MODE,%d", &mode) == 1)
    {
        constantSpeedMode = (mode == 1);
        lastCmdMillis = millis();

        Serial.print("Constant speed mode: ");
        Serial.println(constantSpeedMode ? "ON" : "OFF");

        return;
    }

    // STOP
    if (strcmp(packetBuffer, "STOP") == 0)
    {
        stopMotors();
        lastCmdMillis = millis();

        Serial.println("STOP COMMAND");

        return;
    }
}

// =====================================================
// 15. SETUP
// =====================================================
void setup()
{
    Serial.begin(115200);

    analogReadResolution(12);

    loadBotProfile();

    pinMode(PWMA, OUTPUT);
    pinMode(AIN1, OUTPUT);
    pinMode(AIN2, OUTPUT);
    pinMode(STBY, OUTPUT);

    pinMode(BIN1, OUTPUT);
    pinMode(BIN2, OUTPUT);
    pinMode(PWMB, OUTPUT);

    pinMode(VOLT_PIN, INPUT);

    digitalWrite(STBY, HIGH);

    stopMotors();

    Serial.println();
    Serial.println("Reading battery voltage...");

    float initialVoltage = updateBatteryVoltage();

    Serial.print("Battery voltage: ");
    Serial.println(initialVoltage, 3);

    if (lowVoltCutoff)
    {
        Serial.println("WARNING: LOW BATTERY VOLTAGE CUTOFF");
    }

    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);

    WiFi.config(local_IP, gateway, subnet);
    WiFi.begin(WIFI_SSID, WIFI_PASS);

    Serial.println();
    Serial.println("==============================");
    Serial.print("Starting Bot: ");
    Serial.println(BOT_ID);

    Serial.print("Connecting to WiFi");

    while (WiFi.status() != WL_CONNECTED)
    {
        delay(250);
        Serial.print(".");
    }

    Serial.println();
    Serial.println("WiFi connected!");

    Serial.print("Bot IP: ");
    Serial.println(WiFi.localIP());

    Serial.print("Listening UDP port: ");
    Serial.println(LOCAL_UDP_PORT);

    Serial.print("Python server IP: ");
    Serial.println(pythonHostIP);

    udp.begin(LOCAL_UDP_PORT);

    lastCmdMillis = millis();

    Serial.println("Constant speed mode: OFF");
    Serial.println("READY FOR COMMANDS");
    Serial.println("==============================");
}

// =====================================================
// 16. MAIN LOOP
// =====================================================
void loop()
{
    unsigned long now = millis();

    // Receive commands
    handleUDP();

    // Update battery measurement
    if (now - lastTelemMillis >= TELEMETRY_INTERVAL_MS)
    {
        lastTelemMillis = now;

        float voltage = updateBatteryVoltage();

        char telemMsg[32];

        snprintf(
            telemMsg,
            sizeof(telemMsg),
            "TEL,%d,%.2f",
            BOT_ID,
            voltage);

        udp.beginPacket(pythonHostIP, TELEM_UDP_PORT);
        udp.write((uint8_t *)telemMsg, strlen(telemMsg));
        udp.endPacket();
    }

    // Communication watchdog
    if (now - lastCmdMillis > WATCHDOG_TIMEOUT_MS ||
        lowVoltCutoff)
    {
        stopMotors();
    }

    // Motor ramp
    if (now - lastRampMillis >= RAMP_INTERVAL_MS)
    {
        lastRampMillis = now;

        if (!lowVoltCutoff &&
            now - lastCmdMillis <= WATCHDOG_TIMEOUT_MS)
        {

            currentPwmL = slewToward(
                currentPwmL,
                targetPwmL,
                MAX_SLEW_STEP);

            currentPwmR = slewToward(
                currentPwmR,
                targetPwmR,
                MAX_SLEW_STEP);

            applyMotorOutputs();
        }
    }
}
