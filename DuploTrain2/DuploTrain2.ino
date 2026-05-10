#include <Arduino.h>
#include <Lpf2Hub.h>
#include <Boost.h>
#include <LegoinoCommon.h>
#include <PowerFunctions.h>
#include <FastLED.h>

#define LED_TYPE    WS2812B
#define COLOR_ORDER GRB
#define LED_PIN_1     13
#define NUM_LEDS_1    1
#define LED_PIN_2     27
#define NUM_LEDS_2    2

CRGB leds_1[NUM_LEDS_1];
CRGB leds_2[NUM_LEDS_2];

struct TrainCtl;

// --------- Hubs ----------
Lpf2Hub train1;
Lpf2Hub train2;

const char* addr1 = "84:c6:92:4c:4f:37";
const char* addr2 = "58:93:d8:dd:86:96";

byte motorPort = (byte)PoweredUpHubPort::A;

// --------- Pins ----------
const int BTN_CONNECT_T1 = 4;
const int BTN_CONNECT_T2 = 21;

const int BTN_SOUND = 17;
const int BTN_LIGHT = 18;
const int BTN_WATER = 16;
const int BTN_STOP = 15;

const int POT_T1 = 36; // ADC1
const int POT_T2 = 39; // ADC1


// --------- Debounced button helper ----------
struct DebouncedButton {
  int pin;
  bool stable;         // debounced stable state
  bool lastReading;    // last raw reading
  uint32_t lastChange; // time raw reading last changed
};

const uint32_t DEBOUNCE_MS = 25;

bool buttonPressedEvent(DebouncedButton& b) {
  // INPUT_PULLUP => pressed == LOW
  uint32_t now = millis();
  bool reading = digitalRead(b.pin);

  if (reading != b.lastReading) {
    b.lastReading = reading;
    b.lastChange = now;
  }

  if ((now - b.lastChange) > DEBOUNCE_MS && reading != b.stable) {
    b.stable = reading;
    if (b.stable == LOW) return true; // fire once on press
  }
  return false;
}

// --------- Per-train state ----------
enum class HubState { DISCONNECTED, CONNECTING, CONNECTED };

struct TrainCtl {
  Lpf2Hub* hub;
  const char* addr;
  HubState state;
  bool connectRequested;
  Color ledColor; // store desired color
  int lastSentSpeed = 9999;
};

// Create controllers
TrainCtl t1 { &train1, addr1, HubState::DISCONNECTED, false, GREEN };
TrainCtl t2 { &train2, addr2, HubState::DISCONNECTED, false, RED };

// --------- Connection control ----------
void requestConnect(TrainCtl& t) {
  // Only request if not already connected/connecting
  if (t.state == HubState::DISCONNECTED) {
    t.connectRequested = true;
  }
}

void serviceConnect(TrainCtl& t, const char* label) {
  // Start a connection when requested
  if (t.connectRequested && t.state == HubState::DISCONNECTED) {
    Serial.printf("Init %s...\n", label);
    t.hub->init(t.addr);
    t.state = HubState::CONNECTING;
    t.connectRequested = false;
    delay(30); // short breather is ok
  }

  // Step the connection state machine
  if (t.state == HubState::CONNECTING) {
    if (t.hub->isConnecting()) {
      t.hub->connectHub(); // must be called repeatedly
    }
    if (t.hub->isConnected()) {
      Serial.printf("%s connected!\n", label);
      t.state = HubState::CONNECTED;
      t.hub->setLedColor(t.ledColor);
    }
  }

  // Detect disconnect
  if (t.state == HubState::CONNECTED && !t.hub->isConnected()) {
    Serial.printf("%s disconnected.\n", label);
    t.state = HubState::DISCONNECTED;
  }
}

// --------- Motor control ----------
int potToSpeed(int adc) {
  // Map 0..4095 -> -60..+60 with deadzone around center
  const int center = 2048;
  int x = adc - center;
  if (abs(x) < 240) 
  {
    return 0;
  }

  long sp = (long)x * 60 / 2048;
  if (sp > 60) sp = 60;
  if (sp < -60) sp = -60;
  return (int)sp;
}

void setMotorIfConnected(TrainCtl& t, int speed) {
  if (t.state != HubState::CONNECTED) return;
  if (!t.hub->isConnected()) return;

  if (speed == t.lastSentSpeed) return;
  t.lastSentSpeed = speed;

  if (speed == 0){
    t.hub->stopBasicMotor(motorPort);  // COASTS
  }
  else {
    t.hub->setBasicMotorSpeed(motorPort, speed);
  }
}

DebouncedButton bConn1 { BTN_CONNECT_T1, HIGH, HIGH, 0 };
DebouncedButton bConn2 { BTN_CONNECT_T2, HIGH, HIGH, 0 };

DebouncedButton bSound { BTN_SOUND, HIGH, HIGH, 0 };
DebouncedButton bLight { BTN_LIGHT, HIGH, HIGH, 0 };
DebouncedButton bWater { BTN_WATER, HIGH, HIGH, 0 };
DebouncedButton bStop { BTN_STOP, HIGH, HIGH, 0 };


// --------- FastLED ----------
void setupFastLed() {
  FastLED.addLeds<LED_TYPE, LED_PIN_1, COLOR_ORDER>(leds_1, NUM_LEDS_1);
  FastLED.addLeds<LED_TYPE, LED_PIN_2, COLOR_ORDER>(leds_2, NUM_LEDS_2);
  FastLED.setBrightness(64);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, 400);
  FastLED.clear(true);
}

void fastLedTick() {
  static uint32_t lastBlink = 0;
  static bool ledsOn = false;

  uint32_t now = millis();
  if (now - lastBlink < 500) return;
  lastBlink = now;

  ledsOn = !ledsOn;
  if (ledsOn) {
    fill_solid(leds_1, NUM_LEDS_1, CRGB::White);
    fill_solid(leds_2, NUM_LEDS_2, CRGB::White);
  } else {
    fill_solid(leds_1, NUM_LEDS_1, CRGB::Black);
    fill_solid(leds_2, NUM_LEDS_2, CRGB::Black);
  }
  FastLED.show();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("Two-train controller (connect by buttons, independent driving)");

  pinMode(BTN_CONNECT_T1, INPUT_PULLUP);
  pinMode(BTN_CONNECT_T2, INPUT_PULLUP);

  pinMode(BTN_SOUND, INPUT_PULLUP);
  pinMode(BTN_LIGHT, INPUT_PULLUP);
  pinMode(BTN_WATER, INPUT_PULLUP);
  pinMode(BTN_STOP, INPUT_PULLUP);

  analogReadResolution(12);
  analogSetPinAttenuation(POT_T1, ADC_11db);
  analogSetPinAttenuation(POT_T2, ADC_11db);

  setupFastLed();
}

void loop() {
  // Button events
  if (buttonPressedEvent(bConn1)) {
    Serial.println("Connect requested: train1");
    requestConnect(t1);
  }
  if (buttonPressedEvent(bConn2)) {
    Serial.println("Connect requested: train2");
    requestConnect(t2);
  }
  if (buttonPressedEvent(bSound)) {
    Serial.println("Sound pressed");
  }
  if (buttonPressedEvent(bLight)) {
    Serial.println("Light pressed");
  }
  if (buttonPressedEvent(bWater)) {
    Serial.println("water pressed");
  }
  if (buttonPressedEvent(bStop)) {
    Serial.println("Stop pressed");
  }

  // Keep BLE serviced continuously
  serviceConnect(t1, "train1");
  serviceConnect(t2, "train2");

  // Drive trains independently from pots
  static uint32_t lastDrive = 0;
  uint32_t now = millis();
  if (now - lastDrive > 50) {
    lastDrive = now;

    int s1 = potToSpeed(analogRead(POT_T1));
    int s2 = potToSpeed(analogRead(POT_T2));

    setMotorIfConnected(t1, s1);
    setMotorIfConnected(t2, s2);
  }

  delay(2); // keep loop responsive

  fastLedTick();
}
