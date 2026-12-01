// ----------- Ultrasonic Sensor Pins -----------
#define TRIG1 9
#define ECHO1 10

// ----------- Pump (L298N) Pins ---------------
#define IN1 7
#define IN2 6
#define ENA 5

// ----------- Tank Parameters -----------------
const float tank1Height = 26.5;   // Tank height (cm)

// ----------- On/Off Control Thresholds -------
const float LEVEL_ON  = 1.0;      // Pump turns ON  when level < 1 cm
const float LEVEL_OFF = 10.0;     // Pump turns OFF when level > 10 cm

// ----------- PI Gains (disabled) -------------
const float Kp = 0;
const float Ki = 0;

// ----------- Control Variables ---------------
const int PWM_MAX = 255;          // Full power when pump is ON
bool pumpState = false;           // Remembers pump state (hysteresis)
float pwmOut = 0;

// ----------------------------------------------
// Read ultrasonic distance
// ----------------------------------------------
float getDistance(int trigPin, int echoPin) {

  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000);

  if (duration == 0) {
    return -1;
  }

  return duration * 0.0343 / 2.0;
}

// ----------------------------------------------
// Calculate water level
// ----------------------------------------------
float getLevel(int trigPin, int echoPin, float height) {

  float distance = getDistance(trigPin, echoPin);

  if (distance < 0 || distance > height) {
    return -1;
  }

  return height - distance;
}

// ----------------------------------------------
// Pump control
// ----------------------------------------------
void pumpON(int pwm) {

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  analogWrite(ENA, pwm);
}

void pumpOFF() {

  analogWrite(ENA, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
}

// ----------------------------------------------
// Setup
// ----------------------------------------------
void setup() {

  Serial.begin(9600);

  pinMode(TRIG1, OUTPUT);
  pinMode(ECHO1, INPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);

  pumpOFF();

  Serial.println("Time,Level1,PumpState,PWM");
}

// ----------------------------------------------
// Main Loop
// ----------------------------------------------
void loop() {

  float timeSec = millis() / 1000.0;

  float level1 = getLevel(TRIG1, ECHO1, tank1Height);

  // Invalid sensor reading -> fail safe: pump OFF
  if (level1 < 0) {

    pumpState = false;
  }

  else {

    // On/off control with hysteresis
    if (level1 > LEVEL_OFF) {
      pumpState = false;            // Tank above 10 cm -> OFF
    }
    else if (level1 < LEVEL_ON) {
      pumpState = true;             // Tank below 1 cm  -> ON
    }
    // Between 1 and 10 cm: keep previous state
  }

  // Apply output
  if (pumpState) {
    pwmOut = PWM_MAX;
    pumpON((int)pwmOut);
  }
  else {
    pwmOut = 0;
    pumpOFF();
  }

  // Serial Monitor Output
  Serial.print(timeSec);
  Serial.print(",");
  Serial.print(level1);
  Serial.print(",");
  Serial.print(pumpState);
  Serial.print(",");
  Serial.println(pwmOut);

  delay(450);
}