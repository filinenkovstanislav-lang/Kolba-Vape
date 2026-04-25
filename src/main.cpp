#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <GyverMAX6675.h>
#include <GyverPID.h>
#include <GyverFilters.h>
#include <PWMrelay.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include <Fonts/FreeSansBold9pt7b.h>
#include <Fonts/FreeSansBold24pt7b.h>
#include <WiFiManager.h>
#include <ESPAsyncWebServer.h>
#include <AsyncTCP.h>
#include <math.h>

// ========== НАСТРОЙКИ ДИСПЛЕЯ ==========
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
#define I2C_ADDRESS  0x3C
#define I2C_SDA 21
#define I2C_SCL 22
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ========== ТЕРМОПАРА ==========
#define MAX6675_CLK 18
#define MAX6675_DATA 19
#define MAX6675_CS 5
GyverMAX6675<MAX6675_CLK, MAX6675_DATA, MAX6675_CS> thermocouple;
GFilterRA tempFilter;

// ========== РЕЛЕ ==========
#define RELAY_PIN 13
#define RELAY_ON  HIGH
#define RELAY_OFF LOW
PWMrelay relay(RELAY_PIN, RELAY_ON, 1000);
int currentHeatingPower = 0;

// ========== КНОПКИ ==========
#define BTN_POWER_PIN 14
#define BTN_UP_PIN 16
#define BTN_DOWN_PIN 17
#define LED_BTN_PIN 4

unsigned long lastDebounceTimePower = 0;
unsigned long lastDebounceTimeUp = 0;
unsigned long lastDebounceTimeDown = 0;
const unsigned long debounceDelay = 50;
bool lastPowerState = HIGH;
bool lastUpState = HIGH;
bool lastDownState = HIGH;
unsigned long powerPressStart = 0;
bool powerLongPressHandled = false;
bool powerWasPressed = false;

unsigned long lastUpPressTime = 0;
unsigned long lastDownPressTime = 0;
bool upPressed = false;
bool downPressed = false;
bool upFastMode = false;
bool downFastMode = false;
const unsigned long fastStartDelay = 300;
const unsigned long fastRepeatDelay = 100;

bool editUpFastMode = false;
bool editDownFastMode = false;
unsigned long editLastUpPressTime = 0;
unsigned long editLastDownPressTime = 0;

#define LED_PIN        2
#define NUM_LEDS       15
#define BRIGHTNESS     255
Adafruit_NeoPixel strip(NUM_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);

enum LedMode { 
    LED_IDLE_BREATH, 
    LED_PID_ACTIVE, 
    LED_TUNING_PULSE, 
    LED_NETWORK_CONNECT 
};
LedMode currentLedMode = LED_IDLE_BREATH;
unsigned long lastBreathUpdate = 0;
const int breathInterval = 40;
int breathBrightness = 0;
int breathDirection = 1;
unsigned long lastColorUpdate = 0;
const unsigned long colorUpdateInterval = 50;

unsigned long lastPulseUpdate = 0;
const unsigned long pulsePeriod = 500;   
float pulseBrightness = 0.0;
float currentHue = 0.0;

enum ButtonLedState { BTN_LED_OFF, BTN_LED_ON, BTN_LED_BLINK };
ButtonLedState currentButtonLed = BTN_LED_OFF;
unsigned long lastBtnBlink = 0;
bool btnBlinkState = false;

bool startupActive = true;
unsigned long startupStartTime = 0;
const unsigned long startupDuration = 3000;
const char* startupText = "Extraction Point";
int textWidth = 0, textHeight = 0, textY = 0;

bool menuActive = false;
int menuItem = 0;
unsigned long menuLastActivity = 0;
const unsigned long menuTimeout = 5000;
bool editMode = false;
int editItem = 0;
float tempKp, tempKi, tempKd;
unsigned long editLastActivity = 0;
const unsigned long editTimeout = 5000;

bool inLedModeSubmenu = false;
int ledModeMenuItem = 0;
int ledModeScrollOffset = 0;
int previewLedMode = -1;
const int IDLE_LED_MODES_COUNT = 40;
int idleLedMode = 0;
unsigned long lastSubmenuActivity = 0;
bool forceResetEffect = false;

const char* ledModeNames[40] = {
    "1: HSV breath", "2: RED breath", "3: GREEN breath", "4: BLUE breath",
    "5: WHITE breath", "6: RAINBOW cycle", "7: RGB flash", "8: Cylon red",
    "9: Cylon blue", "10: Theater chase", "11: Fire flicker", "12: Ocean wave",
    "13: Strobe white", "14: Strobe RGB", "15: Smooth rainbow", "16: Color wipe",
    "17: Sparkle", "18: Twinkle", "19: BPM (beats)", "20: Christmas",
    "21: Red solid", "22: Green solid", "23: Blue solid", "24: Yellow solid",
    "25: Cyan solid", "26: Magenta solid", "27: White solid", "28: Rainbow pulse",
    "29: Red wave", "30: Green wave", "31: Blue wave", "32: RGB strobe fast",
    "33: Party mode", "34: Police lights", "35: Fire colorful", "36: Ice",
    "37: Aurora", "38: Sunset", "39: Neon", "40: Disco"
};

GyverPID regulator(1.0, 0.1, 0.05, 1000);

bool autotuneEnabled = false;
unsigned long autotuneStepStart = 0;
int autotuneStep = 0;
float autotuneMaxTemp = -9999;
float autotuneMinTemp = 9999;
unsigned long autotuneStartTime = 0;
float autotuneAmplitude = 0;
float autotunePeriod = 0;

enum AppState { STATE_IDLE, STATE_AUTOTUNE, STATE_PID };
AppState currentState = STATE_IDLE;
bool pidEnabled = false;
bool sensorError = false;

float targetTemp = 25.0;
float currentTemp = 0.0;
bool showSetpointTemp = false;
unsigned long setpointDisplayUntil = 0;
bool showGainsAfterTuning = false;
unsigned long showGainsUntil = 0;
const unsigned long gainsDisplayDuration = 5000;
unsigned long lastSensorRead = 0;
unsigned long lastDisplayUpdate = 0;
const long sensorInterval = 500;
const long displayInterval = 100;

int16_t fixedCursorX = 0;
int16_t fixedCursorY = 0;
bool cursorInitialized = false;

bool wifiStarted = false;
bool isWiFiConnected = false;
unsigned long ipDisplayUntil = 0;
const unsigned long ipDisplayDuration = 10000;
AsyncWebServer* server = nullptr;
bool autotuneRequested = false;

const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <title>Colba Vape</title>
    <style>
        body { font-family: Arial; text-align: center; margin: 20px; background: #f0f0f0; }
        .card { background: white; border-radius: 20px; padding: 20px; margin: 20px auto; max-width: 400px; box-shadow: 0 4px 8px rgba(0,0,0,0.1); }
        .temp { font-size: 64px; font-weight: bold; margin: 10px; }
        .setpoint { font-size: 32px; margin: 10px; }
        button { font-size: 20px; padding: 10px 20px; margin: 10px; border: none; border-radius: 30px; background: #007bff; color: white; cursor: pointer; width: 80%; }
        button:active { background: #0056b3; }
        input { font-size: 20px; width: 80%; padding: 10px; margin: 10px; text-align: center; border: 1px solid #ccc; border-radius: 30px; }
        .status { font-size: 18px; margin: 10px; color: #555; }
        .row { display: flex; justify-content: center; gap: 10px; }
        .row button { width: 45%; }
        hr { margin: 20px 0; }
        label { font-size: 18px; display: block; margin: 10px; }
        input[type="number"] { width: 120px; display: inline-block; margin-left: 10px; }
    </style>
</head>
<body>
<div class="card">
    <h2>Colba Vape</h2>
    <div class="temp" id="temp">--.- °C</div>
    <div class="setpoint" id="setpoint">Setpoint: --.- °C</div>
    <input type="number" id="newSetpoint" step="0.5" placeholder="Enter new setpoint" value="">
    <div class="row">
        <button onclick="setSetpoint()">Set</button>
        <button onclick="toggleHeater()" id="heaterBtn">Heater: OFF</button>
    </div>
    <button onclick="startAutotune()" style="background:#28a745;">Start Autotune</button>
    <hr>
    <h3>PID Gains</h3>
    <label>Kp: <input type="number" id="kp" step="0.1" value="0.0"></label>
    <label>Ki: <input type="number" id="ki" step="0.01" value="0.0"></label>
    <label>Kd: <input type="number" id="kd" step="0.01" value="0.0"></label>
    <button onclick="setGains()">Set Gains</button>
    <div class="status" id="status">Heater: Idle</div>
</div>
<script>
    async function fetchData() {
        const response = await fetch('/status');
        const data = await response.json();
        document.getElementById('temp').innerHTML = data.temp + ' °C';
        document.getElementById('setpoint').innerHTML = 'Setpoint: ' + data.setpoint + ' °C';
        const heaterBtn = document.getElementById('heaterBtn');
        if (data.heater === 'ON') {
            heaterBtn.innerHTML = 'Heater: ON';
            heaterBtn.style.background = '#dc3545';
        } else {
            heaterBtn.innerHTML = 'Heater: OFF';
            heaterBtn.style.background = '#007bff';
        }
        document.getElementById('status').innerHTML = 'State: ' + data.state;
    }
    async function fetchGains() {
        try {
            const response = await fetch('/gains');
            const data = await response.json();
            document.getElementById('kp').value = data.kp;
            document.getElementById('ki').value = data.ki;
            document.getElementById('kd').value = data.kd;
        } catch(e) { console.log(e); }
    }
    async function setSetpoint() {
        const val = document.getElementById('newSetpoint').value;
        if (val) {
            await fetch('/set?sp=' + val);
            document.getElementById('newSetpoint').value = '';
            fetchData();
        }
    }
    async function toggleHeater() {
        await fetch('/toggle');
        fetchData();
    }
    async function startAutotune() {
        await fetch('/autotune');
        fetchData();
    }
    async function setGains() {
        const kp = document.getElementById('kp').value;
        const ki = document.getElementById('ki').value;
        const kd = document.getElementById('kd').value;
        await fetch('/setgains?kp=' + kp + '&ki=' + ki + '&kd=' + kd);
        fetchData();
        fetchGains();
    }
    setInterval(fetchData, 2000);
    setInterval(fetchGains, 5000);
    fetchData();
    fetchGains();
</script>
</body>
</html>
)rawliteral";

void setButtonLed(ButtonLedState state);
void updateButtonLed();
void setLedMode(LedMode mode);
void setHeatingPower(int power);
void readSensor();
void runAutotune();
void saveSettings();
void loadSettings();
void updateDisplay();
void displayMenu();
void displayLedModeSubmenu();
void displayEditMenu();
void startWiFiManager(bool resetSettings = false);
void handleNetworkMenuItem();
void setupWebServer();
void stopWebServer();
void runFirstBootAnimation();
void updateIdleLedEffect();

void setAllLeds(uint32_t color) {
    for (int i = 0; i < NUM_LEDS; i++) strip.setPixelColor(i, color);
    strip.show();
}
void setAllLedsWithBrightness(uint32_t color, int brightness) {
    uint8_t r = (color >> 16) & 0xFF;
    uint8_t g = (color >> 8) & 0xFF;
    uint8_t b = color & 0xFF;
    r = (r * brightness) / 255;
    g = (g * brightness) / 255;
    b = (b * brightness) / 255;
    for (int i = 0; i < NUM_LEDS; i++) strip.setPixelColor(i, r, g, b);
    strip.show();
}
uint32_t hsvToRgb(float hue, float sat, float val) {
    hue = fmod(hue, 360);
    sat = constrain(sat, 0, 1);
    val = constrain(val, 0, 1);
    float c = val * sat;
    float x = c * (1 - fabs(fmod(hue/60, 2) - 1));
    float m = val - c;
    float r, g, b;
    if (hue < 60) { r = c; g = x; b = 0; }
    else if (hue < 120) { r = x; g = c; b = 0; }
    else if (hue < 180) { r = 0; g = c; b = x; }
    else if (hue < 240) { r = 0; g = x; b = c; }
    else if (hue < 300) { r = x; g = 0; b = c; }
    else { r = c; g = 0; b = x; }
    return strip.Color((r+m)*255, (g+m)*255, (b+m)*255);
}
uint32_t tempToColor(float temp, float target) {
    float ratio = temp / target;
    if (ratio > 1) ratio = 1;
    if (ratio < 0) ratio = 0;
    uint8_t r = (uint8_t)(255 * ratio);
    uint8_t g = (uint8_t)(255 * (1 - ratio));
    uint8_t b = 0;
    return strip.Color(r, g, b);
}

void updateIdleLedEffect() {
    static unsigned long lastEffectTime = 0;
    static int step = 0;
    static float hue = 0;
    static int pos = 0;
    static int direction = 1;
    static int wipePos = 0;
    static int wipeColor = 0;
    static bool strobeOn = false;
    static int strobeIdx = 0;
    static int lastMode = -1;
    static unsigned long lastBlink = 0;
    static unsigned long lastWave = 0;

    int mode = (inLedModeSubmenu && previewLedMode >= 0) ? previewLedMode : idleLedMode;

    // Сброс при смене режима
    if (forceResetEffect || mode != lastMode) {
        lastMode = mode;
        forceResetEffect = false;
        step = 0;
        pos = 0;
        direction = 1;
        hue = 0;
        wipePos = 0;
        wipeColor = 0;
        strobeOn = false;
        strobeIdx = 0;
        breathBrightness = 0;
        breathDirection = 1;
        lastEffectTime = millis() - 1000;
        lastBreathUpdate = millis() - 1000;
        lastBlink = millis() - 1000;
        lastWave = millis() - 1000;
    }

    unsigned long now = millis();
    switch (mode) {
        case 0: // HSV breath
            if (now - lastBreathUpdate >= breathInterval) {
                lastBreathUpdate = now;
                breathBrightness += breathDirection * 3;
                if (breathBrightness >= 255) {
                    breathBrightness = 255;
                    breathDirection = -1;
                    currentHue += 30;
                    if (currentHue >= 360) currentHue -= 360;
                } else if (breathBrightness <= 0) {
                    breathBrightness = 0;
                    breathDirection = 1;
                    currentHue += 30;
                    if (currentHue >= 360) currentHue -= 360;
                }
                uint32_t color = hsvToRgb(currentHue, 1, 1);
                setAllLedsWithBrightness(color, breathBrightness);
                if (currentState == STATE_IDLE && !pidEnabled) ledcWrite(0, breathBrightness);
            }
            break;
        case 1: // RED breath
            if (now - lastBreathUpdate >= breathInterval) {
                lastBreathUpdate = now;
                breathBrightness += breathDirection * 3;
                if (breathBrightness >= 255) { breathBrightness = 255; breathDirection = -1; }
                else if (breathBrightness <= 0) { breathBrightness = 0; breathDirection = 1; }
                setAllLedsWithBrightness(strip.Color(255,0,0), breathBrightness);
                if (currentState == STATE_IDLE && !pidEnabled) ledcWrite(0, breathBrightness);
            }
            break;
        case 2: // GREEN breath
            if (now - lastBreathUpdate >= breathInterval) {
                lastBreathUpdate = now;
                breathBrightness += breathDirection * 3;
                if (breathBrightness >= 255) { breathBrightness = 255; breathDirection = -1; }
                else if (breathBrightness <= 0) { breathBrightness = 0; breathDirection = 1; }
                setAllLedsWithBrightness(strip.Color(0,255,0), breathBrightness);
                if (currentState == STATE_IDLE && !pidEnabled) ledcWrite(0, breathBrightness);
            }
            break;
        case 3: // BLUE breath
            if (now - lastBreathUpdate >= breathInterval) {
                lastBreathUpdate = now;
                breathBrightness += breathDirection * 3;
                if (breathBrightness >= 255) { breathBrightness = 255; breathDirection = -1; }
                else if (breathBrightness <= 0) { breathBrightness = 0; breathDirection = 1; }
                setAllLedsWithBrightness(strip.Color(0,0,255), breathBrightness);
                if (currentState == STATE_IDLE && !pidEnabled) ledcWrite(0, breathBrightness);
            }
            break;
        case 4: // WHITE breath
            if (now - lastBreathUpdate >= breathInterval) {
                lastBreathUpdate = now;
                breathBrightness += breathDirection * 3;
                if (breathBrightness >= 255) { breathBrightness = 255; breathDirection = -1; }
                else if (breathBrightness <= 0) { breathBrightness = 0; breathDirection = 1; }
                setAllLedsWithBrightness(strip.Color(255,255,255), breathBrightness);
                if (currentState == STATE_IDLE && !pidEnabled) ledcWrite(0, breathBrightness);
            }
            break;
        case 5: // RAINBOW cycle
            if (now - lastEffectTime >= 50) {
                lastEffectTime = now;
                hue += 5;
                if (hue >= 360) hue -= 360;
                setAllLeds(hsvToRgb(hue, 1, 1));
            }
            break;
        case 6: // RGB flash
            if (now - lastEffectTime >= 300) {
                lastEffectTime = now;
                static int flashStep = 0;
                flashStep = (flashStep + 1) % 3;
                uint32_t col;
                if (flashStep == 0) col = strip.Color(255,0,0);
                else if (flashStep == 1) col = strip.Color(0,255,0);
                else col = strip.Color(0,0,255);
                setAllLeds(col);
            }
            break;
        case 7: // Cylon red
            if (now - lastEffectTime >= 100) {
                lastEffectTime = now;
                for (int i=0; i<NUM_LEDS; i++) strip.setPixelColor(i, i==pos ? 255,0,0 : 0,0,0);
                strip.show();
                pos += direction;
                if (pos >= NUM_LEDS) { pos = NUM_LEDS-2; direction = -1; }
                else if (pos < 0) { pos = 1; direction = 1; }
            }
            break;
        case 8: // Cylon blue
            if (now - lastEffectTime >= 100) {
                lastEffectTime = now;
                for (int i=0; i<NUM_LEDS; i++) strip.setPixelColor(i, i==pos ? 0,0,255 : 0,0,0);
                strip.show();
                pos += direction;
                if (pos >= NUM_LEDS) { pos = NUM_LEDS-2; direction = -1; }
                else if (pos < 0) { pos = 1; direction = 1; }
            }
            break;
        case 9: // Theater chase
            if (now - lastEffectTime >= 200) {
                lastEffectTime = now;
                step = (step + 1) % 3;
                for (int i=0; i<NUM_LEDS; i++)
                    strip.setPixelColor(i, (i%3)==step ? 255,255,255 : 0,0,0);
                strip.show();
            }
            break;
        case 10: // Fire flicker
            if (now - lastEffectTime >= 100) {
                lastEffectTime = now;
                int flicker = random(50,255);
                setAllLeds(strip.Color(flicker, flicker/2, 0));
            }
            break;
        case 11: // Ocean wave
            if (now - lastEffectTime >= 50) {
                lastEffectTime = now;
                for (int i=0; i<NUM_LEDS; i++) {
                    int intensity = (sin((i*10+step)/10.0)+1)/2 * 255;
                    strip.setPixelColor(i, 0,0, intensity);
                }
                strip.show();
                step++;
                if (step>360) step=0;
            }
            break;
        case 12: // Strobe white
            if (now - lastEffectTime >= 100) {
                lastEffectTime = now;
                strobeOn = !strobeOn;
                setAllLeds(strobeOn ? strip.Color(255,255,255) : strip.Color(0,0,0));
            }
            break;
        case 13: // Strobe RGB
            if (now - lastEffectTime >= 150) {
                lastEffectTime = now;
                strobeIdx = (strobeIdx + 1) % 3;
                uint32_t col;
                if (strobeIdx == 0) col = strip.Color(255,0,0);
                else if (strobeIdx == 1) col = strip.Color(0,255,0);
                else col = strip.Color(0,0,255);
                setAllLeds(col);
            }
            break;
        case 14: // Smooth rainbow
            if (now - lastEffectTime >= 20) {
                lastEffectTime = now;
                hue += 1;
                if (hue >= 360) hue -= 360;
                setAllLeds(hsvToRgb(hue, 1, 1));
            }
            break;
        case 15: // Color wipe
            if (now - lastEffectTime >= 50) {
                lastEffectTime = now;
                if (wipePos == 0) wipeColor = (wipeColor+1)%6;
                uint32_t col;
                switch(wipeColor){
                    case 0: col = strip.Color(255,0,0); break;
                    case 1: col = strip.Color(0,255,0); break;
                    case 2: col = strip.Color(0,0,255); break;
                    case 3: col = strip.Color(255,255,0); break;
                    case 4: col = strip.Color(255,0,255); break;
                    default: col = strip.Color(0,255,255);
                }
                for(int i=0; i<NUM_LEDS; i++)
                    strip.setPixelColor(i, i<=wipePos ? col : 0);
                strip.show();
                wipePos++;
                if(wipePos>=NUM_LEDS){ wipePos=0; delay(200); }
            }
            break;
        case 16: // Sparkle
            if (now - lastEffectTime >= 100) {
                lastEffectTime = now;
                for(int i=0;i<NUM_LEDS;i++) strip.setPixelColor(i,0,0,0);
                int cnt = random(2,5);
                for(int c=0;c<cnt;c++) strip.setPixelColor(random(NUM_LEDS), 255,255,255);
                strip.show();
            }
            break;
        case 17: // Twinkle
            if (now - lastEffectTime >= 200) {
                lastEffectTime = now;
                for(int i=0;i<NUM_LEDS;i++){
                    int brt = random(0,255);
                    strip.setPixelColor(i, brt, brt, brt);
                }
                strip.show();
            }
            break;
        case 18: // BPM
            if (now - lastEffectTime >= 50) {
                lastEffectTime = now;
                static int beat=0;
                beat++;
                int bright = (sin(beat*0.2)+1)*127;
                setAllLeds(strip.Color(bright,0,bright));
            }
            break;
        case 19: // Christmas
            if (now - lastEffectTime >= 200) {
                lastEffectTime = now;
                static bool red=true;
                red = !red;
                setAllLeds(red ? strip.Color(255,0,0) : strip.Color(0,255,0));
            }
            break;
        case 20: // Red solid
            setAllLeds(strip.Color(255,0,0));
            break;
        case 21: // Green solid
            setAllLeds(strip.Color(0,255,0));
            break;
        case 22: // Blue solid
            setAllLeds(strip.Color(0,0,255));
            break;
        case 23: // Yellow solid
            setAllLeds(strip.Color(255,255,0));
            break;
        case 24: // Cyan solid
            setAllLeds(strip.Color(0,255,255));
            break;
        case 25: // Magenta solid
            setAllLeds(strip.Color(255,0,255));
            break;
        case 26: // White solid
            setAllLeds(strip.Color(255,255,255));
            break;
        case 27: // Rainbow pulse
            if (now - lastEffectTime >= 30) {
                lastEffectTime = now;
                hue += 2;
                if (hue >= 360) hue -= 360;
                uint32_t col = hsvToRgb(hue, 1.0, 0.5+0.5*sin(now/300.0));
                setAllLeds(col);
            }
            break;
        case 28: // Red wave
            if (now - lastWave >= 50) {
                lastWave = now;
                int bright = (sin(now/200.0)+1)*127;
                setAllLeds(strip.Color(bright,0,0));
            }
            break;
        case 29: // Green wave
            if (now - lastWave >= 50) {
                lastWave = now;
                int bright = (sin(now/200.0)+1)*127;
                setAllLeds(strip.Color(0,bright,0));
            }
            break;
        case 30: // Blue wave
            if (now - lastWave >= 50) {
                lastWave = now;
                int bright = (sin(now/200.0)+1)*127;
                setAllLeds(strip.Color(0,0,bright));
            }
            break;
        case 31: // RGB strobe fast
            if (now - lastBlink >= 100) {
                lastBlink = now;
                static int idx=0;
                idx = (idx+1)%3;
                uint32_t col;
                if(idx==0) col=strip.Color(255,0,0);
                else if(idx==1) col=strip.Color(0,255,0);
                else col=strip.Color(0,0,255);
                setAllLeds(col);
            }
            break;
        case 32: // Party mode
            if (now - lastEffectTime >= 100) {
                lastEffectTime = now;
                uint32_t col = hsvToRgb(random(360), 1.0, 1.0);
                setAllLeds(col);
            }
            break;
        case 33: // Police lights
            if (now - lastEffectTime >= 200) {
                lastEffectTime = now;
                static bool redBlue = true;
                redBlue = !redBlue;
                setAllLeds(redBlue ? strip.Color(255,0,0) : strip.Color(0,0,255));
            }
            break;
        case 34: // Fire colorful
            if (now - lastEffectTime >= 80) {
                lastEffectTime = now;
                int r = random(200,255);
                int g = random(50,150);
                int b = random(0,100);
                setAllLeds(strip.Color(r,g,b));
            }
            break;
        case 35: // Ice
            setAllLeds(strip.Color(0,100,255));
            break;
        case 36: // Aurora
            if (now - lastEffectTime >= 50) {
                lastEffectTime = now;
                uint8_t g = (sin(now/500.0)+1)*127;
                uint8_t b = (cos(now/700.0)+1)*127;
                setAllLeds(strip.Color(0,g,b));
            }
            break;
        case 37: // Sunset
            if (now - lastEffectTime >= 50) {
                lastEffectTime = now;
                uint8_t r = (sin(now/400.0)+1)*127;
                uint8_t g = (sin(now/600.0)+1)*80;
                setAllLeds(strip.Color(r,g,0));
            }
            break;
        case 38: // Neon
            if (now - lastEffectTime >= 60) {
                lastEffectTime = now;
                float t = now/400.0;
                uint8_t r = (sin(t)+1)*127;
                uint8_t g = (sin(t+2)+1)*127;
                uint8_t b = (sin(t+4)+1)*127;
                setAllLeds(strip.Color(r,g,b));
            }
            break;
        case 39: // Disco
            if (now - lastEffectTime >= 150) {
                lastEffectTime = now;
                uint32_t col = hsvToRgb(random(360), 1.0, 1.0);
                setAllLeds(col);
            }
            break;
        default:
            setAllLeds(strip.Color(0,0,0));
            break;
    }
}
void updateLED() {
    if (startupActive) return;
    unsigned long now = millis();
    switch (currentLedMode) {
        case LED_IDLE_BREATH:
            updateIdleLedEffect();
            break;
        case LED_PID_ACTIVE:
            if (now - lastColorUpdate >= colorUpdateInterval) {
                lastColorUpdate = now;
                setAllLeds(tempToColor(currentTemp, targetTemp));
            }
            break;
        case LED_TUNING_PULSE:
            if (now - lastPulseUpdate >= 20) {
                lastPulseUpdate = now;
                float phase = (now % pulsePeriod) / (float)pulsePeriod;
                pulseBrightness = 127.5 + 127.5 * sin(2 * PI * phase);
                uint8_t brt = (uint8_t)pulseBrightness;
                setAllLeds(strip.Color(brt, brt, brt));
                ledcWrite(0, brt);
            }
            break;
        case LED_NETWORK_CONNECT:
            setAllLeds(strip.Color(0,0,255));
            break;
    }
}
void setLedMode(LedMode mode) {
    currentLedMode = mode;
    if (mode == LED_IDLE_BREATH) {
        breathBrightness = 0;
        breathDirection = 1;
        lastBreathUpdate = millis();
        currentHue = 0;
    } else if (mode == LED_TUNING_PULSE) {
        lastPulseUpdate = millis();
        pulseBrightness = 0;
    }
}

void setButtonLed(ButtonLedState state) {
    currentButtonLed = state;
    if (state == BTN_LED_ON) ledcWrite(0, 255);
    else if (state == BTN_LED_BLINK) { lastBtnBlink = millis(); btnBlinkState = false; ledcWrite(0, 0); }
    else ledcWrite(0, 0);
}
void updateButtonLed() {
    if (currentButtonLed == BTN_LED_BLINK && currentState != STATE_AUTOTUNE) {
        if (millis() - lastBtnBlink >= 500) {
            lastBtnBlink = millis();
            btnBlinkState = !btnBlinkState;
            ledcWrite(0, btnBlinkState ? 255 : 0);
        }
    }
}

void setHeatingPower(int power) {
    power = constrain(power, 0, 255);
    currentHeatingPower = power;
    if (power == 0) { digitalWrite(RELAY_PIN, RELAY_OFF); relay.setPWM(0); }
    else if (power == 255) { digitalWrite(RELAY_PIN, RELAY_ON); relay.setPWM(255); }
    else { relay.setPWM(power); }
}

void readSensor() {
    if (thermocouple.readTemp()) {
        currentTemp = tempFilter.filtered(thermocouple.getTemp());
        if (currentTemp < 0) currentTemp = 0;
        if (currentTemp > 400) currentTemp = 400;
        sensorError = false;
    } else sensorError = true;
}

Preferences prefs;
void saveSettings() {
    prefs.begin("pid_settings", false);
    prefs.putFloat("targetTemp", targetTemp);
    prefs.putFloat("Kp", regulator.Kp);
    prefs.putFloat("Ki", regulator.Ki);
    prefs.putFloat("Kd", regulator.Kd);
    prefs.putInt("idleLedMode", idleLedMode);
    prefs.end();
}
void loadSettings() {
    prefs.begin("pid_settings", true);
    if (prefs.isKey("targetTemp")) {
        targetTemp = prefs.getFloat("targetTemp", 25.0);
        regulator.Kp = prefs.getFloat("Kp", 1.0);
        regulator.Ki = prefs.getFloat("Ki", 0.1);
        regulator.Kd = prefs.getFloat("Kd", 0.05);
        regulator.setpoint = targetTemp;
    }
    if (prefs.isKey("idleLedMode")) {
        idleLedMode = prefs.getInt("idleLedMode", 0);
        if (idleLedMode >= IDLE_LED_MODES_COUNT) idleLedMode = 0;
    } else idleLedMode = 0;
    prefs.end();
}

void runAutotune() {
    unsigned long now = millis();
    switch (autotuneStep) {
        case 0:
            if (autotuneStepStart == 0) { autotuneStepStart = now; setHeatingPower(255); setLedMode(LED_TUNING_PULSE); }
            if (now - autotuneStepStart >= 5000) { autotuneStep = 1; autotuneStepStart = 0; autotuneMaxTemp = -9999; autotuneMinTemp = 9999; }
            break;
        case 1:
            if (autotuneStepStart == 0) { autotuneStepStart = now; setHeatingPower(0); }
            if (now - autotuneStepStart >= 30000) { autotuneStep = 2; autotuneStepStart = 0; autotuneStartTime = now; }
            break;
        case 2:
            if (autotuneStepStart == 0) { autotuneStepStart = now; setHeatingPower(255); }
            if (currentTemp > autotuneMaxTemp) autotuneMaxTemp = currentTemp;
            if (currentTemp >= targetTemp && (now - autotuneStepStart) >= 3000) { autotuneStep = 3; autotuneStepStart = 0; }
            break;
        case 3:
            if (autotuneStepStart == 0) { autotuneStepStart = now; setHeatingPower(0); }
            if (currentTemp < autotuneMinTemp) autotuneMinTemp = currentTemp;
            if (currentTemp <= targetTemp && (now - autotuneStepStart) >= 3000) { autotuneStep = 4; autotuneStepStart = 0; }
            break;
        case 4:
            if (autotuneStepStart == 0) { autotuneStepStart = now; setHeatingPower(255); }
            if (currentTemp > autotuneMaxTemp) { autotuneMaxTemp = currentTemp; autotuneStartTime = now; }
            if (currentTemp >= targetTemp && (now - autotuneStepStart) >= 3000) { autotuneStep = 5; autotuneStepStart = 0; }
            break;
        case 5: {
            autotuneAmplitude = (autotuneMaxTemp - autotuneMinTemp) / 2.0;
            autotunePeriod = (millis() - autotuneStartTime) / 1000.0;
            if (autotuneAmplitude < 0.1) autotuneAmplitude = 0.1;
            if (autotunePeriod < 0.5) autotunePeriod = 0.5;
            float d=0.5, a=autotuneAmplitude;
            float Ku = (4.0*d)/(PI*a);
            float Tu = autotunePeriod;
            float Kp = 0.6*Ku;
            float Ki = 1.2*Ku/Tu;
            float Kd = 0.075*Ku*Tu;
            if (isinf(Kp) || isnan(Kp)) Kp = 1.0;
            if (isinf(Ki) || isnan(Ki)) Ki = 0.1;
            if (isinf(Kd) || isnan(Kd)) Kd = 0.05;
            if (Ki > 10.0) Ki = 10.0;
            if (Ki < 0.0) Ki = 0.0;
            if (Kp < 0.0) Kp = 0.0;
            if (Kd < 0.0) Kd = 0.0;
            regulator.Kp = Kp;
            regulator.Ki = Ki;
            regulator.Kd = Kd;
            Serial.println("=== Autotune finished ===");
            Serial.print("Kp: "); Serial.println(regulator.Kp,4);
            Serial.print("Ki: "); Serial.println(regulator.Ki,4);
            Serial.print("Kd: "); Serial.println(regulator.Kd,4);
            autotuneStep=6; autotuneStepStart=0;
            break;
        }
        case 6:
            setHeatingPower(0);
            currentState = STATE_PID;
            pidEnabled = true;
            autotuneEnabled = false;
            setLedMode(LED_PID_ACTIVE);
            setButtonLed(BTN_LED_ON);
            saveSettings();
            showGainsAfterTuning = true;
            showGainsUntil = millis() + gainsDisplayDuration;
            break;
    }
}

void runStartupAnimation() {
    if (!startupActive) return;
    unsigned long now = millis();
    unsigned long elapsed = now - startupStartTime;
    if (elapsed >= startupDuration) {
        startupActive = false;
        display.clearDisplay();
        display.display();
        setLedMode(LED_IDLE_BREATH);
        updateDisplay();
        runFirstBootAnimation();
        return;
    }
    float progress = (float)elapsed / startupDuration;
    float half = 0.5;
    if (progress < half) {
        float sub = progress / half;
        int leds = (int)(sub * NUM_LEDS);
        for (int i=0;i<NUM_LEDS;i++) strip.setPixelColor(i, i<leds ? 255,255,255 : 0,0,0);
        strip.show();
    } else {
        float sub = (progress - half) / half;
        int pink = (int)(sub * NUM_LEDS);
        for (int i=0;i<NUM_LEDS;i++) strip.setPixelColor(i, i<pink ? 255,100,150 : 255,255,255);
        strip.show();
    }
    display.setFont(&FreeSansBold9pt7b);
    display.setTextSize(1);
    display.setTextWrap(false);
    display.setTextColor(SSD1306_WHITE);
    int16_t x1,y1; uint16_t w,h;
    display.getTextBounds(startupText,0,0,&x1,&y1,&w,&h);
    int textW = w;
    int startX = SCREEN_WIDTH;
    int endX = -textW;
    int offset = startX - (int)(progress * (startX - endX));
    int cursorY = (SCREEN_HEIGHT - h)/2 - y1;
    display.clearDisplay();
    display.setCursor(offset, cursorY);
    display.print(startupText);
    display.display();
}

void runFirstBootAnimation() {
    unsigned long start = millis();
    unsigned long duration = 5000;
    int step = 0;
    unsigned long lastUpdate = 0;
    while(millis()-start<duration){
        if(millis()-lastUpdate>=100){
            lastUpdate=millis();
            for(int i=0;i<NUM_LEDS;i++) strip.setPixelColor(i, i==step ? 255,255,255 : 0,0,0);
            strip.show();
            step++;
            if(step>=NUM_LEDS) step=0;
        }
        delay(10);
    }
    setAllLeds(strip.Color(0,0,0));
    startWiFiManager(false);
}

void updateDisplay() {
    display.clearDisplay();
    display.setTextWrap(false);
    display.setTextColor(SSD1306_WHITE);

    if (inLedModeSubmenu) {
        displayLedModeSubmenu();
        return;
    }

    if (isWiFiConnected && millis() < ipDisplayUntil) {
        display.setFont(&FreeSansBold9pt7b);
        display.setCursor(0,25);
        display.print("IP:");
        display.setCursor(0,45);
        display.print(WiFi.localIP());
        display.display();
        return;
    }
    if (!isWiFiConnected && !startupActive) {
        display.setFont(&FreeSansBold9pt7b);
        display.setCursor(0,28);
        display.print("Connecting...");
        display.display();
        return;
    }
    if (showGainsAfterTuning && millis() < showGainsUntil) {
        display.setFont(&FreeSansBold9pt7b);
        display.setCursor(0,10);
        display.print("PID gains:");
        display.setCursor(0,25);
        display.print("Kp: "); display.println(regulator.Kp,2);
        display.setCursor(0,40);
        display.print("Ki: "); display.println(regulator.Ki,2);
        display.setCursor(0,55);
        display.print("Kd: "); display.println(regulator.Kd,2);
        display.display();
        return;
    } else showGainsAfterTuning = false;

    float dispTemp;
    bool showErr = false;
    if (showSetpointTemp && millis() < setpointDisplayUntil) {
        dispTemp = targetTemp;
    } else {
        if (sensorError) showErr = true;
        else dispTemp = currentTemp;
        if (showSetpointTemp) showSetpointTemp = false;
    }

    display.setFont(&FreeSansBold24pt7b);
    char tmp[10];
    if (showErr) strcpy(tmp, "---");
    else dtostrf(dispTemp, 5, 1, tmp);
    if(!cursorInitialized){
        int16_t x1,y1; uint16_t w,h;
        display.getTextBounds("-99.9",0,0,&x1,&y1,&w,&h);
        fixedCursorX = (SCREEN_WIDTH - w)/2;
        fixedCursorY = (SCREEN_HEIGHT - h)/2 - y1;
        cursorInitialized = true;
    }
    display.setCursor(fixedCursorX, fixedCursorY);
    if (showErr) display.print("---");
    else display.print(tmp);
    display.print(" C");
    display.display();
}

void displayMenu() {
    display.clearDisplay();
    display.setFont(&FreeSansBold9pt7b);
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    int y = 15;
    display.setCursor(10, y); if(menuItem==0) display.print("> "); else display.print("  "); display.println("Autotune");
    y+=16;
    display.setCursor(10, y); if(menuItem==1) display.print("> "); else display.print("  "); display.println("Edit PID");
    y+=16;
    display.setCursor(10, y); if(menuItem==2) display.print("> "); else display.print("  "); display.println("Network");
    y+=16;
    display.setCursor(10, y); if(menuItem==3) display.print("> "); else display.print("  "); display.println("LED Mode");
    display.display();
}
void displayLedModeSubmenu() {
    display.clearDisplay();
    display.setFont(&FreeSansBold9pt7b);
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    int visible = 5;
    int total = IDLE_LED_MODES_COUNT;
    if (ledModeMenuItem < visible/2) ledModeScrollOffset = 0;
    else if (ledModeMenuItem >= total - visible/2) ledModeScrollOffset = total - visible;
    else ledModeScrollOffset = ledModeMenuItem - visible/2;
    if (ledModeScrollOffset < 0) ledModeScrollOffset = 0;
    if (ledModeScrollOffset > total - visible) ledModeScrollOffset = total - visible;
    int y = 15;
    for (int i=0; i<visible && ledModeScrollOffset+i < total; i++) {
        int idx = ledModeScrollOffset + i;
        display.setCursor(10, y);
        if (idx == ledModeMenuItem) display.print(">");
        else display.print(" ");
        display.print(ledModeNames[idx]);
        y += 14;
    }
    display.display();
}
void displayEditMenu() {
    display.clearDisplay();
    display.setFont(&FreeSansBold9pt7b);
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(10, 30);
    if(editItem==0) display.print("> "); else display.print("  ");
    display.print("Kp: "); display.println(tempKp,3);
    display.setCursor(10, 45);
    if(editItem==1) display.print("> "); else display.print("  ");
    display.print("Ki: "); display.println(tempKi,3);
    display.setCursor(10, 60);
    if(editItem==2) display.print("> "); else display.print("  ");
    display.print("Kd: "); display.println(tempKd,3);
    display.display();
}

void stopWebServer() {
    if(server) { server->end(); delete server; server=nullptr; Serial.println("Web server stopped"); }
}
void setupWebServer() {
    if(server) { server->end(); delete server; server=nullptr; }
    server = new AsyncWebServer(80);
    server->on("/", HTTP_GET, [](AsyncWebServerRequest *req){ req->send(200,"text/html",index_html); });
    server->on("/status", HTTP_GET, [](AsyncWebServerRequest *req){
        String json = "{";
        json += "\"temp\":" + String(sensorError?-1:currentTemp,1) + ",";
        json += "\"setpoint\":" + String(targetTemp,1) + ",";
        json += "\"heater\":\"" + String((currentState==STATE_PID && pidEnabled)?"ON":"OFF") + "\",";
        json += "\"state\":\"" + String(currentState==STATE_PID && pidEnabled?"PID ACTIVE":(currentState==STATE_AUTOTUNE?"AUTOTUNING":"IDLE")) + "\"}";
        req->send(200,"application/json",json);
    });
    server->on("/set", HTTP_GET, [](AsyncWebServerRequest *req){
        if(req->hasParam("sp")){
            float ns = req->getParam("sp")->value().toFloat();
            if(ns>=0 && ns<=400){ targetTemp=ns; regulator.setpoint=targetTemp; saveSettings(); req->send(200,"text/plain","OK"); return; }
        }
        req->send(400,"text/plain","Bad Request");
    });
    server->on("/toggle", HTTP_GET, [](AsyncWebServerRequest *req){
        if(currentState!=STATE_AUTOTUNE){
            if(currentState==STATE_PID && pidEnabled){
                currentState=STATE_IDLE; pidEnabled=false; setHeatingPower(0); setLedMode(LED_IDLE_BREATH); setButtonLed(BTN_LED_OFF);
            } else if(currentState==STATE_IDLE){
                currentState=STATE_PID; pidEnabled=true; setLedMode(LED_PID_ACTIVE); setButtonLed(BTN_LED_ON);
            }
        }
        req->send(200,"text/plain","OK");
    });
    server->on("/autotune", HTTP_GET, [](AsyncWebServerRequest *req){
        if(currentState!=STATE_AUTOTUNE) autotuneRequested=true;
        req->send(200,"text/plain","OK");
    });
    server->on("/gains", HTTP_GET, [](AsyncWebServerRequest *req){
        String json = "{";
        json += "\"kp\":" + String(regulator.Kp,3) + ",";
        json += "\"ki\":" + String(regulator.Ki,4) + ",";
        json += "\"kd\":" + String(regulator.Kd,3) + "}";
        req->send(200,"application/json",json);
    });
    server->on("/setgains", HTTP_GET, [](AsyncWebServerRequest *req){
        if(req->hasParam("kp") && req->hasParam("ki") && req->hasParam("kd")){
            regulator.Kp = req->getParam("kp")->value().toFloat();
            regulator.Ki = req->getParam("ki")->value().toFloat();
            regulator.Kd = req->getParam("kd")->value().toFloat();
            saveSettings();
            req->send(200,"text/plain","OK");
            return;
        }
        req->send(400,"text/plain","Bad Request");
    });
    server->begin();
    Serial.println("Web server started on port 80");
}

void startWiFiManager(bool resetSettings) {
    WiFiManager wm;
    if(resetSettings){
        wm.resetSettings(); Serial.println("WiFi settings reset");
        WiFi.disconnect(true); delay(100);
        display.clearDisplay(); display.setFont(&FreeSansBold9pt7b); display.setCursor(0,25); display.print("Resetting WiFi..."); display.display(); delay(1500);
        stopWebServer();
    }
    WiFi.mode(WIFI_AP_STA);
    wm.setConfigPortalTimeout(120);
    bool connected = wm.autoConnect("ExtractionPoint_Setup");
    if(connected){
        Serial.println("Connected, IP: "+WiFi.localIP().toString());
        WiFi.mode(WIFI_STA); isWiFiConnected=true; ipDisplayUntil=millis()+ipDisplayDuration; delay(500);
    } else {
        Serial.println("WiFi setup failed/timeout");
        WiFi.mode(WIFI_STA); isWiFiConnected=false;
    }
    setupWebServer();
}
void handleNetworkMenuItem() {
    menuActive=false;
    stopWebServer();
    setLedMode(LED_NETWORK_CONNECT);
    setAllLeds(strip.Color(0,0,255));
    display.clearDisplay(); display.setFont(&FreeSansBold9pt7b); display.setCursor(0,25); display.print("Starting Wi-Fi"); display.setCursor(0,40); display.print("Portal..."); display.display();
    delay(1500);
    startWiFiManager(true);
    if(currentState==STATE_PID && pidEnabled) setLedMode(LED_PID_ACTIVE);
    else setLedMode(LED_IDLE_BREATH);
    setAllLeds(strip.Color(0,0,0));
    display.clearDisplay(); display.setFont(&FreeSansBold9pt7b);
    if(WiFi.status()==WL_CONNECTED){ display.setCursor(0,25); display.print("Wi-Fi OK!"); display.setCursor(0,45); display.print(WiFi.localIP()); }
    else { display.setCursor(0,30); display.print("Wi-Fi setup"); display.setCursor(0,45); display.print("aborted/timeout"); }
    display.display(); delay(3000);
    updateDisplay();
}

void setup() {
    Serial.begin(115200);
    tempFilter.setCoef(0.1); tempFilter.setStep(10);
    pinMode(RELAY_PIN,OUTPUT); digitalWrite(RELAY_PIN,RELAY_OFF);
    pinMode(LED_BTN_PIN,OUTPUT);
    ledcSetup(0,5000,8); ledcAttachPin(LED_BTN_PIN,0); ledcWrite(0,0);
    pinMode(BTN_POWER_PIN,INPUT_PULLUP); pinMode(BTN_UP_PIN,INPUT_PULLUP); pinMode(BTN_DOWN_PIN,INPUT_PULLUP);
    Wire.begin(I2C_SDA,I2C_SCL);
    if(!display.begin(SSD1306_SWITCHCAPVCC,I2C_ADDRESS)) while(true);
    display.setTextWrap(false);
    strip.begin(); strip.setBrightness(BRIGHTNESS); strip.show();
    loadSettings();
    regulator.setpoint = targetTemp;
    regulator.setDirection(NORMAL);
    regulator.setLimits(0,255);
    setHeatingPower(0);
    display.setFont(&FreeSansBold9pt7b);
    int16_t x1,y1; uint16_t w,h;
    display.getTextBounds(startupText,0,0,&x1,&y1,&w,&h);
    textWidth = w; textHeight = h;
    startupStartTime = millis();
    startupActive = true;
    delay(100);
}
bool wifiStartedOnce = false;

void loop() {
    if (startupActive) { runStartupAnimation(); return; }
    if (!wifiStartedOnce && !isWiFiConnected && !menuActive) wifiStartedOnce = true;
    unsigned long now = millis();

    if (autotuneRequested) {
        autotuneRequested = false;
        if (currentState == STATE_PID || currentState == STATE_IDLE) {
            setHeatingPower(0);
            autotuneEnabled = true; autotuneStep=0; autotuneStepStart=0;
            currentState = STATE_AUTOTUNE; pidEnabled=false;
            setLedMode(LED_TUNING_PULSE);
        }
    }

    if (editMode) {
        if (isinf(tempKp)||isnan(tempKp)) tempKp=0;
        if (isinf(tempKi)||isnan(tempKi)) tempKi=0;
        if (isinf(tempKd)||isnan(tempKd)) tempKd=0;
        bool up = digitalRead(BTN_UP_PIN);
        bool down = digitalRead(BTN_DOWN_PIN);
        if (up != lastUpState) {
            lastDebounceTimeUp = now; lastUpState = up;
            if (up == LOW) {
                if (editItem==0) tempKp+=0.1; else if(editItem==1) tempKi+=0.01; else if(editItem==2) tempKd+=0.01;
                if(tempKp<0) tempKp=0; if(tempKi<0) tempKi=0; if(tempKd<0) tempKd=0;
                editLastActivity=now; editLastUpPressTime=now; editUpFastMode=false; displayEditMenu();
            } else editUpFastMode=false;
        }
        if (up==LOW && (now-editLastUpPressTime)>=300) {
            if(!editUpFastMode){ editUpFastMode=true; editLastUpPressTime=now; }
            unsigned long hold=now-editLastUpPressTime;
            float step=0.1; if(hold>1500) step=1.0; else if(hold>800) step=0.5; else if(hold>300) step=0.2;
            static unsigned long lastStep=0;
            if(now-lastStep>=50){
                lastStep=now;
                if(editItem==0) tempKp+=step; else if(editItem==1) tempKi+=step; else if(editItem==2) tempKd+=step;
                if(tempKp<0) tempKp=0; if(tempKi<0) tempKi=0; if(tempKd<0) tempKd=0;
                editLastActivity=now; displayEditMenu();
            }
        }
        if (down != lastDownState) {
            lastDebounceTimeDown = now; lastDownState = down;
            if (down == LOW) {
                if(editItem==0) tempKp-=0.1; else if(editItem==1) tempKi-=0.01; else if(editItem==2) tempKd-=0.01;
                if(tempKp<0) tempKp=0; if(tempKi<0) tempKi=0; if(tempKd<0) tempKd=0;
                editLastActivity=now; editLastDownPressTime=now; editDownFastMode=false; displayEditMenu();
            } else editDownFastMode=false;
        }
        if (down==LOW && (now-editLastDownPressTime)>=300) {
            if(!editDownFastMode){ editDownFastMode=true; editLastDownPressTime=now; }
            unsigned long hold=now-editLastDownPressTime;
            float step=0.1; if(hold>1500) step=1.0; else if(hold>800) step=0.5; else if(hold>300) step=0.2;
            static unsigned long lastStep=0;
            if(now-lastStep>=50){
                lastStep=now;
                if(editItem==0) tempKp-=step; else if(editItem==1) tempKi-=step; else if(editItem==2) tempKd-=step;
                if(tempKp<0) tempKp=0; if(tempKi<0) tempKi=0; if(tempKd<0) tempKd=0;
                editLastActivity=now; displayEditMenu();
            }
        }
        bool powerState = digitalRead(BTN_POWER_PIN);
        if(powerState != lastPowerState){
            lastDebounceTimePower=now; lastPowerState=powerState;
            if(powerState==LOW){
                editItem++;
                if(editItem>2){
                    editMode=false; regulator.Kp=tempKp; regulator.Ki=tempKi; regulator.Kd=tempKd; saveSettings(); menuActive=false; updateDisplay();
                } else { editLastActivity=now; displayEditMenu(); }
            }
        }
        if(now-editLastActivity >= editTimeout){ editMode=false; menuActive=false; updateDisplay(); }
        updateButtonLed(); return;
    }

    bool powerState = digitalRead(BTN_POWER_PIN);
    if(powerState != lastPowerState){
        lastDebounceTimePower = now; lastPowerState = powerState;
    }
    if((now - lastDebounceTimePower) > debounceDelay){
        if(powerState == LOW && !powerWasPressed){
            powerWasPressed = true; powerPressStart = now; powerLongPressHandled = false; Serial.println("[BTN] Press");
        }
        if(powerState == HIGH && powerWasPressed){
            powerWasPressed = false; Serial.println("[BTN] Release");
            if(!powerLongPressHandled){
                if(menuActive){
                    if(menuItem==0){
                        menuActive=false; setHeatingPower(0); autotuneEnabled=true; autotuneStep=0; autotuneStepStart=0;
                        currentState=STATE_AUTOTUNE; pidEnabled=false; setLedMode(LED_TUNING_PULSE); setButtonLed(BTN_LED_BLINK);
                    } else if(menuItem==1){
                        menuActive=false; editMode=true;
                        tempKp=regulator.Kp; tempKi=regulator.Ki; tempKd=regulator.Kd;
                        if(isinf(tempKp)||isnan(tempKp)) tempKp=0;
                        if(isinf(tempKi)||isnan(tempKi)) tempKi=0;
                        if(isinf(tempKd)||isnan(tempKd)) tempKd=0;
                        editItem=0; editLastActivity=now; displayEditMenu();
                    } else if(menuItem==2){
                        handleNetworkMenuItem();
                    } else if(menuItem==3){
                        menuActive=false; inLedModeSubmenu=true; ledModeMenuItem=idleLedMode; previewLedMode=idleLedMode; lastSubmenuActivity=now; displayLedModeSubmenu();
                        forceResetEffect = true;
                        updateLED();
                    }
                } else if(inLedModeSubmenu){
                    idleLedMode = ledModeMenuItem; saveSettings();
                    inLedModeSubmenu=false; menuActive=false; previewLedMode=-1; forceResetEffect = true;
                    updateLED();
                    updateDisplay();
                } else {
                    if(currentState==STATE_PID && pidEnabled){
                        currentState=STATE_IDLE; pidEnabled=false; setHeatingPower(0); setLedMode(LED_IDLE_BREATH); setButtonLed(BTN_LED_OFF);
                    } else if(currentState==STATE_IDLE){
                        currentState=STATE_PID; pidEnabled=true; setLedMode(LED_PID_ACTIVE); setButtonLed(BTN_LED_ON);
                    }
                }
            }
            powerLongPressHandled = false;
        }
    }
    if(powerState==LOW && powerWasPressed && !powerLongPressHandled && (now - powerPressStart)>=3000){
        powerLongPressHandled = true; Serial.println("[BTN] Long press");
        if(currentState!=STATE_AUTOTUNE && !editMode && !inLedModeSubmenu){
            if(!menuActive){ menuActive=true; menuItem=0; menuLastActivity=now; displayMenu(); }
            else { menuActive=false; }
        }
    }

    if(menuActive){
        bool up=digitalRead(BTN_UP_PIN); bool down=digitalRead(BTN_DOWN_PIN);
        if(up!=lastUpState){ lastDebounceTimeUp=now; lastUpState=up; if(up==LOW){ menuItem--; if(menuItem<0) menuItem=3; menuLastActivity=now; displayMenu(); } }
        if(down!=lastDownState){ lastDebounceTimeDown=now; lastDownState=down; if(down==LOW){ menuItem++; if(menuItem>3) menuItem=0; menuLastActivity=now; displayMenu(); } }
        if(now-menuLastActivity>=menuTimeout) menuActive=false;
        if(menuActive){ updateButtonLed(); return; }
    }

    if(inLedModeSubmenu){
        bool up=digitalRead(BTN_UP_PIN); bool down=digitalRead(BTN_DOWN_PIN);
        if(up!=lastUpState){
            lastDebounceTimeUp=now; lastUpState=up;
            if(up==LOW){
                ledModeMenuItem--;
                if(ledModeMenuItem<0) ledModeMenuItem=IDLE_LED_MODES_COUNT-1;
                previewLedMode=ledModeMenuItem;
                lastSubmenuActivity=now;
                displayLedModeSubmenu();
                forceResetEffect = true;
                updateLED();
            }
        }
        if(down!=lastDownState){
            lastDebounceTimeDown=now; lastDownState=down;
            if(down==LOW){
                ledModeMenuItem++;
                if(ledModeMenuItem>=IDLE_LED_MODES_COUNT) ledModeMenuItem=0;
                previewLedMode=ledModeMenuItem;
                lastSubmenuActivity=now;
                displayLedModeSubmenu();
                forceResetEffect = true;
                updateLED();
            }
        }
        if(now-lastSubmenuActivity>=10000){
            inLedModeSubmenu=false;
            menuActive=true;
            displayMenu();
        }
        updateButtonLed();
        return;
    }

    if (!menuActive && !editMode && !inLedModeSubmenu && currentState != STATE_AUTOTUNE) {
        bool up = digitalRead(BTN_UP_PIN);
        bool down = digitalRead(BTN_DOWN_PIN);
        
        if (up != lastUpState) {
            lastUpState = up;
            if (up == LOW) {
                upPressed = true;
                lastUpPressTime = now;
                upFastMode = false;
                targetTemp += 0.5;
                if (targetTemp < 0) targetTemp = 0;
                regulator.setpoint = targetTemp;
                saveSettings();
                showSetpointTemp = true;
                setpointDisplayUntil = now + 2000;
            } else {
                upPressed = false;
                upFastMode = false;
            }
        }
        if (upPressed) {
            unsigned long duration = now - lastUpPressTime;
            if (!upFastMode && duration >= fastStartDelay) {
                upFastMode = true;
                lastUpPressTime = now;
                targetTemp += 0.5;
                if (targetTemp < 0) targetTemp = 0;
                regulator.setpoint = targetTemp;
                saveSettings();
                showSetpointTemp = true;
                setpointDisplayUntil = now + 2000;
            } else if (upFastMode && duration >= fastRepeatDelay) {
                lastUpPressTime = now;
                targetTemp += 0.5;
                if (targetTemp < 0) targetTemp = 0;
                regulator.setpoint = targetTemp;
                saveSettings();
                showSetpointTemp = true;
                setpointDisplayUntil = now + 2000;
            }
        }
        
        if (down != lastDownState) {
            lastDownState = down;
            if (down == LOW) {
                downPressed = true;
                lastDownPressTime = now;
                downFastMode = false;
                targetTemp -= 0.5;
                if (targetTemp < 0) targetTemp = 0;
                regulator.setpoint = targetTemp;
                saveSettings();
                showSetpointTemp = true;
                setpointDisplayUntil = now + 2000;
            } else {
                downPressed = false;
                downFastMode = false;
            }
        }
        if (downPressed) {
            unsigned long duration = now - lastDownPressTime;
            if (!downFastMode && duration >= fastStartDelay) {
                downFastMode = true;
                lastDownPressTime = now;
                targetTemp -= 0.5;
                if (targetTemp < 0) targetTemp = 0;
                regulator.setpoint = targetTemp;
                saveSettings();
                showSetpointTemp = true;
                setpointDisplayUntil = now + 2000;
            } else if (downFastMode && duration >= fastRepeatDelay) {
                lastDownPressTime = now;
                targetTemp -= 0.5;
                if (targetTemp < 0) targetTemp = 0;
                regulator.setpoint = targetTemp;
                saveSettings();
                showSetpointTemp = true;
                setpointDisplayUntil = now + 2000;
            }
        }
    }

    if(now-lastSensorRead>=sensorInterval){ lastSensorRead=now; readSensor(); }
    if(now-lastDisplayUpdate>=displayInterval && !menuActive && !editMode && !inLedModeSubmenu){ lastDisplayUpdate=now; updateDisplay(); }

    if(currentState==STATE_PID && pidEnabled){
        regulator.input=currentTemp;
        int pwr=regulator.getResultTimer();
        setHeatingPower(pwr);
    } else if(currentState==STATE_AUTOTUNE && autotuneEnabled) runAutotune();
    else if(currentState==STATE_IDLE){ if(currentHeatingPower!=0) setHeatingPower(0); }

    updateLED();
    if(!editMode && !menuActive && !inLedModeSubmenu && currentState!=STATE_AUTOTUNE){
        if(currentState==STATE_PID && pidEnabled) setButtonLed(BTN_LED_ON);
        else if(currentState==STATE_AUTOTUNE) setButtonLed(BTN_LED_BLINK);
        else setButtonLed(BTN_LED_OFF);
    }
    updateButtonLed();
    relay.tick();
}