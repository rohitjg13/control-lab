// ----------- Ultrasonic Sensor Pins -----------
#define TRIG1 9
#define ECHO1 10

// ----------- Pump (L298N) Pins ---------------
#define IN1 7
#define IN2 6
#define ENA 5

// ----------- Tank Parameters -----------------
const float tank1Height = 26.5;  // Tank height (cm)
const float set_point = 10.0;    // Desired water level (cm)

// ----------- PI Controller Parameters --------
const float Kp = 1.0;
const float Ki = 0.6;

float error = 0;
float acc_error = 0;
float voltage_motor = 0;

// ----------- Control Parameters ---------------
const int PWM_MIN = 0;
const int PWM_MAX = 255;

const float INTEGRAL_LIMIT = 1000.0;

// Sampling time
const float Ts = 0.45;

// ----------- Time-to-setpoint measurement -----
bool timerStarted = false;
bool setpointReached = false;
float startTime = 0;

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
// PI Controller
// ----------------------------------------------
float control_law(float error, float &integral) {

  if (error <= 0) {
    integral = 0;
    return 0;
  }

  integral += error * Ts;

  integral = constrain(integral, 0.0, INTEGRAL_LIMIT);

  float output = Kp * error + Ki * integral;

  output = constrain(output, (float)PWM_MIN, (float)PWM_MAX);

  return output;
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

  Serial.println("Time,Level1,Error,PWM");
}

// ----------------------------------------------
// Main Loop
// ----------------------------------------------
void loop() {

  float timeSec = millis() / 1000.0;

  // Read Tank 1 water level
  float level1 = getLevel(TRIG1, ECHO1, tank1Height);

  // Check sensor reading
  if (level1 < 0 || level1 > tank1Height) {

    error = 0;
    voltage_motor = 0;

    pumpOFF();
  }

  else {

    // Start the timer on the first valid reading
    if (!timerStarted) {
      timerStarted = true;
      startTime = timeSec;
    }

    // Calculate error
    error = set_point - level1;

    // Water level reached setpoint
    if (level1 >= set_point) {

      voltage_motor = 0;
      acc_error = 0;

      pumpOFF();

      // Report the time once, the first time the setpoint is reached
      if (!setpointReached) {
        setpointReached = true;
        Serial.print("# Time to reach setpoint (s): ");
        Serial.println(timeSec - startTime);
      }
    }

    // Water level below setpoint
    else {

      voltage_motor = control_law(error, acc_error);

      pumpON((int)voltage_motor);
    }
  }

  // Serial Monitor Output
  Serial.print(timeSec);
  Serial.print(",");
  Serial.print(level1);
  Serial.print(",");
  Serial.print(error);
  Serial.print(",");
  Serial.println(voltage_motor);

  delay(450);
}