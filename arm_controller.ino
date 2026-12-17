/*
  5-DOF robotic arm - serial servo controller (Arduino Uno)

  Serial protocol: 115200 baud, 8N1, ASCII lines ending in '\n'
    S,<base>,<shoulder>,<elbow>,<wrist>,<gripper>   target angles (degrees)
    H                                               go to HOME pose

  Wiring (USB-TTL on the hardware UART):
    TTL TX  -> Uno RX (D0)
    TTL RX  -> Uno TX (D1)
    TTL GND -> Uno GND
    Do NOT connect the TTL 5V pin if the Uno is powered another way.
    Unplug the D0 wire while uploading through the Uno's own USB port.
  Servos:
    Signal on D3, D5, D6, D9, D10.
    Power from an external 5-6 V supply (NOT the Uno 5V pin),
    with the supply GND tied to the Uno GND.
*/

#include <Servo.h>

const uint8_t NUM_SERVOS = 5;
const uint8_t SERVO_PINS[NUM_SERVOS] = {3, 5, 6, 9, 10};

// Order: base, shoulder, elbow, wrist, gripper
// Safety limits (deg) - tighten these to match your mechanics
const int ANGLE_MIN[NUM_SERVOS] = {  0,   0,   0,   0,  20};
const int ANGLE_MAX[NUM_SERVOS] = {180, 180, 180, 180, 120};
const int HOME_POSE[NUM_SERVOS] = { 90,  90,  90,  90,  60};

const float MAX_SPEED_DEG_PER_S = 120.0;   // slew-rate limit (all servos)
const unsigned long UPDATE_MS   = 10;      // servo update period

Servo servos[NUM_SERVOS];
float currentAngle[NUM_SERVOS];
int   targetAngle[NUM_SERVOS];
int   lastWritten[NUM_SERVOS];

char    rxBuf[48];
uint8_t rxLen = 0;
unsigned long lastUpdate = 0;

void setHome() {
  for (uint8_t i = 0; i < NUM_SERVOS; i++)
    targetAngle[i] = constrain(HOME_POSE[i], ANGLE_MIN[i], ANGLE_MAX[i]);
}

void parseLine(char *line, uint8_t len) {
  if (len == 0) return;

  if (line[0] == 'H') {
    setHome();
    return;
  }

  if (line[0] == 'S' && len > 2 && line[1] == ',') {
    int vals[NUM_SERVOS];
    uint8_t n = 0;
    char *tok = strtok(line + 2, ",");
    while (tok != NULL && n < NUM_SERVOS) {
      vals[n++] = atoi(tok);
      tok = strtok(NULL, ",");
    }
    if (n == NUM_SERVOS) {                       // ignore incomplete packets
      for (uint8_t i = 0; i < NUM_SERVOS; i++)
        targetAngle[i] = constrain(vals[i], ANGLE_MIN[i], ANGLE_MAX[i]);
    }
  }
}

void readSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      rxBuf[rxLen] = '\0';
      parseLine(rxBuf, rxLen);
      rxLen = 0;
    } else if (c != '\r') {
      if (rxLen < sizeof(rxBuf) - 1) rxBuf[rxLen++] = c;
      else rxLen = 0;                            // overflow -> discard line
    }
  }
}

void updateServos() {
  unsigned long now = millis();
  if (now - lastUpdate < UPDATE_MS) return;
  float dt = (now - lastUpdate) / 1000.0;
  if (dt > 0.05) dt = 0.05;
  lastUpdate = now;

  float maxStep = MAX_SPEED_DEG_PER_S * dt;
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    float diff = targetAngle[i] - currentAngle[i];
    if (fabs(diff) <= maxStep) currentAngle[i] = targetAngle[i];
    else currentAngle[i] += (diff > 0) ? maxStep : -maxStep;

    int a = (int)(currentAngle[i] + 0.5);
    if (a != lastWritten[i]) {
      servos[i].write(a);
      lastWritten[i] = a;
    }
  }
}

void setup() {
  Serial.begin(115200);
  setHome();
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    currentAngle[i] = targetAngle[i];
    lastWritten[i]  = targetAngle[i];
    servos[i].attach(SERVO_PINS[i]);
    servos[i].write(targetAngle[i]);
  }
  lastUpdate = millis();
}

void loop() {
  readSerial();
  updateServos();
}
