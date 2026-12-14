#include <DHT.h>

// ---------------- Pins ----------------
#define DHT_PIN        18
#define LDR_PIN        19   // LDR module DO pin (digital)
#define RELAY_LIGHT    26
#define RELAY_EXHAUST  13
#define RELAY_FAN      14
#define RELAY_SPARE    27   // unused for now, kept off
#define FAN_PWM_PIN    25
#define ENTRY_TRIG     32
#define ENTRY_ECHO     33
#define EXIT_TRIG      21
#define EXIT_ECHO      22

// ---------------- Tuning ----------------
#define RELAY_ACTIVE_LOW 1      // 1 = relay board turns ON with a LOW signal
#define LDR_DARK_LEVEL   HIGH   // flip to LOW if light relay is backwards
#define DOOR_CM          60     // closer than this = someone in the doorway
#define LOCKOUT_MS       800    // ignore a door for this long after a count
#define HUM_ON           70
#define HUM_OFF          60
#define TEMP_ON          28
#define TEMP_OFF         26
#define PWM_FREQ         25000
#define PWM_RES          8

#if RELAY_ACTIVE_LOW
  #define RELAY_ON  LOW
  #define RELAY_OFF HIGH
#else
  #define RELAY_ON  HIGH
  #define RELAY_OFF LOW
#endif

DHT dht(DHT_PIN, DHT22);

struct Door {
  uint8_t trig, echo;
  uint8_t hits, clears;
  bool blocked;
  unsigned long lastEvent;
};
Door entrance = {ENTRY_TRIG, ENTRY_ECHO, 0, 0, false, 0};
Door exitDoor = {EXIT_TRIG,  EXIT_ECHO,  0, 0, false, 0};

int  people = 0;
int  lastT = 0, lastH = 0;
bool lightState = false, exhaustState = false, fanState = false;
int  pwmPct = 0;
unsigned long lastScan = 0, lastDht = 0, lastSend = 0;

// ---------------- PWM (works on core 2.x and 3.x) ----------------
void pwmSetup() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(FAN_PWM_PIN, PWM_FREQ, PWM_RES);
#else
  ledcSetup(0, PWM_FREQ, PWM_RES);
  ledcAttachPin(FAN_PWM_PIN, 0);
#endif
}
void pwmWrite(int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(FAN_PWM_PIN, duty);
#else
  ledcWrite(0, duty);
#endif
}

void relayWrite(int pin, bool on) {
  digitalWrite(pin, on ? RELAY_ON : RELAY_OFF);
}

// ---------------- Ultrasonic ----------------
long readCm(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW);  delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  long us = pulseIn(echo, HIGH, 12000);   // ~200 cm max
  if (us == 0) return 0;                  // no echo
  return us * 0.034 / 2;
}

// returns true once each time a new person passes the door
bool checkDoor(Door &d) {
  long cm = readCm(d.trig, d.echo);
  bool nearby = (cm > 0 && cm < DOOR_CM);
  if (nearby) { if (d.hits < 250)   d.hits++;   d.clears = 0; }
  else        { if (d.clears < 250) d.clears++; d.hits = 0; }

  bool event = false;
  if (!d.blocked && d.hits >= 2) {
    d.blocked = true;
    if (millis() - d.lastEvent > LOCKOUT_MS) {
      event = true;
      d.lastEvent = millis();
    }
  }
  if (d.blocked && d.clears >= 3) d.blocked = false;
  return event;
}

void scanDoors() {
  if (millis() - lastScan < 60) return;
  lastScan = millis();
  if (checkDoor(entrance)) { if (people < 200) people++; }
  delay(10);                               // avoid sensor crosstalk
  if (checkDoor(exitDoor)) { if (people > 0) people--; }
}

// ---------------- DHT ----------------
void readDht() {
  if (millis() - lastDht < 2000) return;
  lastDht = millis();
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  if (!isnan(t)) lastT = constrain((int)round(t), 0, 99);   // keep old value on failure
  if (!isnan(h)) lastH = constrain((int)round(h), 0, 100);
}

// ---------------- Control ----------------
int speedFor(int t) {
  if (t < 30) return 40;
  if (t < 33) return 60;
  if (t < 36) return 80;
  return 100;
}

void updateOutputs() {
  if (people <= 0) {                       // nobody inside: everything off
    lightState = exhaustState = fanState = false;
    pwmPct = 0;
  } else {
    lightState = (digitalRead(LDR_PIN) == LDR_DARK_LEVEL);

    if (lastH >= HUM_ON)       exhaustState = true;
    else if (lastH <= HUM_OFF) exhaustState = false;

    if (lastT >= TEMP_ON)       fanState = true;
    else if (lastT <= TEMP_OFF) fanState = false;

    pwmPct = fanState ? speedFor(lastT) : 0;
  }
  relayWrite(RELAY_LIGHT,   lightState);
  relayWrite(RELAY_EXHAUST, exhaustState);
  relayWrite(RELAY_FAN,     fanState);
  relayWrite(RELAY_SPARE,   false);
  pwmWrite(pwmPct * 255 / 100);
}

// ---------------- PC link ----------------
void handleSerial() {                      // a = add person, d = remove, r = reset
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'a' && people < 200)      people++;
    else if (c == 'd' && people > 0)   people--;
    else if (c == 'r')                 people = 0;
  }
}

// frame: 0xFF, temp, humidity, dark(0/1), people, flags, fanPct
void sendStatus() {
  if (millis() - lastSend < 1000) return;
  lastSend = millis();
  uint8_t flags = (lightState ? 1 : 0) | (exhaustState ? 2 : 0) |
                  (fanState ? 4 : 0)   | (people > 0 ? 8 : 0);
  Serial.write(0xFF);
  Serial.write((uint8_t)lastT);
  Serial.write((uint8_t)lastH);
  Serial.write((uint8_t)(digitalRead(LDR_PIN) == LDR_DARK_LEVEL ? 1 : 0));
  Serial.write((uint8_t)people);
  Serial.write(flags);
  Serial.write((uint8_t)pwmPct);
}

void setup() {
  Serial.begin(115200);

  pinMode(RELAY_LIGHT, OUTPUT);   relayWrite(RELAY_LIGHT, false);
  pinMode(RELAY_EXHAUST, OUTPUT); relayWrite(RELAY_EXHAUST, false);
  pinMode(RELAY_FAN, OUTPUT);     relayWrite(RELAY_FAN, false);
  pinMode(RELAY_SPARE, OUTPUT);   relayWrite(RELAY_SPARE, false);

  pinMode(LDR_PIN, INPUT);
  pinMode(ENTRY_TRIG, OUTPUT); pinMode(ENTRY_ECHO, INPUT);
  pinMode(EXIT_TRIG, OUTPUT);  pinMode(EXIT_ECHO, INPUT);

  pwmSetup();
  pwmWrite(0);
  dht.begin();
}

void loop() {
  handleSerial();
  scanDoors();
  readDht();
  updateOutputs();
  sendStatus();
}