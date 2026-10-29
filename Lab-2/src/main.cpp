#include <Arduino.h>

const int PIN_LED_RED    = 2;
const int PIN_LED_YELLOW = 4;
const int PIN_LED_GREEN  = 15;
const int PIN_BUTTON     = 32;
const int PIN_BUZZER     = 27;

const unsigned long DURATION_RED_MS        = 10000;
const unsigned long DURATION_RED_YELLOW_MS = 2000;
const unsigned long DURATION_YELLOW_MS     = 2000;
const unsigned long MIN_GREEN_EXTRA_MS     = 5000;

const unsigned int  BUZZER_FREQ_HZ         = 1000;
const unsigned long BUZZER_RED_PERIOD_MS   = 500;
const unsigned long BUZZER_RED_ON_MS       = 250;
const unsigned long BUZZER_GREEN_PERIOD_MS = 2000;
const unsigned long BUZZER_GREEN_ON_MS     = 500;

enum TrafficState {
  STATE_RED,
  STATE_RED_YELLOW,
  STATE_GREEN,
  STATE_YELLOW
};

TrafficState currentState = STATE_RED;
unsigned long stateEnteredTime = 0;

bool pedestrianRequested = false;
unsigned long pedestrianRequestTime = 0;

// Track active buzzer output to prevent redundant tone() calls that cause audio jitter
bool buzzerIsActive = false;

void changeState(TrafficState newState) {
  currentState = newState;
  stateEnteredTime = millis();
  pedestrianRequested = false;

  if (buzzerIsActive) {
    noTone(PIN_BUZZER);
    buzzerIsActive = false;
  }

  switch (currentState) {
    case STATE_RED:
      digitalWrite(PIN_LED_RED, HIGH);
      digitalWrite(PIN_LED_YELLOW, LOW);
      digitalWrite(PIN_LED_GREEN, LOW);
      Serial.println("[STATE] RED (10s)");
      break;

    case STATE_RED_YELLOW:
      digitalWrite(PIN_LED_RED, HIGH);
      digitalWrite(PIN_LED_YELLOW, HIGH);
      digitalWrite(PIN_LED_GREEN, LOW);
      Serial.println("[STATE] RED + YELLOW (2s)");
      break;

    case STATE_GREEN:
      digitalWrite(PIN_LED_RED, LOW);
      digitalWrite(PIN_LED_YELLOW, LOW);
      digitalWrite(PIN_LED_GREEN, HIGH);
      Serial.println("[STATE] GREEN (waiting for button)");
      break;

    case STATE_YELLOW:
      digitalWrite(PIN_LED_RED, LOW);
      digitalWrite(PIN_LED_YELLOW, HIGH);
      digitalWrite(PIN_LED_GREEN, LOW);
      Serial.println("[STATE] YELLOW (2s)");
      break;
  }
}

void updateBuzzer(unsigned long currentTime) {
  bool shouldBeOn = false;
  unsigned long elapsedInState = currentTime - stateEnteredTime;

  switch (currentState) {
    case STATE_RED: {
      unsigned long phase = elapsedInState % BUZZER_RED_PERIOD_MS;
      shouldBeOn = (phase < BUZZER_RED_ON_MS);
      break;
    }

    case STATE_GREEN: {
      unsigned long phase = elapsedInState % BUZZER_GREEN_PERIOD_MS;
      shouldBeOn = (phase < BUZZER_GREEN_ON_MS);
      break;
    }
  }

  if (shouldBeOn && !buzzerIsActive) {
    tone(PIN_BUZZER, BUZZER_FREQ_HZ);
    buzzerIsActive = true;
  } else if (!shouldBeOn && buzzerIsActive) {
    noTone(PIN_BUZZER);
    buzzerIsActive = false;
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000); // Allow Serial Monitor time to connect after reboot

  Serial.println("Traffic Controller initialized");

  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);

  // Button is wired to GND; internal pull-up reads LOW when pressed
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  pinMode(PIN_BUZZER, OUTPUT);

  changeState(STATE_RED);
}

void loop() {
  unsigned long currentTime = millis();
  unsigned long elapsedInState = currentTime - stateEnteredTime;

  switch (currentState) {
    case STATE_RED:
      if (elapsedInState >= DURATION_RED_MS) {
        changeState(STATE_RED_YELLOW);
      }
      break;

    case STATE_RED_YELLOW:
      if (elapsedInState >= DURATION_RED_YELLOW_MS) {
        changeState(STATE_GREEN);
      }
      break;

    case STATE_GREEN:
      if (!pedestrianRequested) {
        if (digitalRead(PIN_BUTTON) == LOW) {
          pedestrianRequested = true;
          pedestrianRequestTime = currentTime;
          Serial.println("[EVENT] Pedestrian button pressed (+5s)");
        }
      } else {
        if (currentTime - pedestrianRequestTime >= MIN_GREEN_EXTRA_MS) {
          changeState(STATE_YELLOW);
        }
      }
      break;

    case STATE_YELLOW:
      if (elapsedInState >= DURATION_YELLOW_MS) {
        changeState(STATE_RED);
      }
      break;
  }

  updateBuzzer(currentTime);
}
