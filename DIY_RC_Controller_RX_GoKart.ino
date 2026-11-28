/*
  OPENRC GoKart
  DIY RC Receiver - Servos and ESC motor control
  last change 11/2026

  Feinsteuerung (11/2026):
  - Servos werden mit writeMicroseconds() angesteuert statt write(Grad).
    Dadurch ~1850 statt 180 Stufen; der Stellweg bleibt gleich wie vorher.
  - Totzone (Deadband) um die Joystick-Mitte gegen Zittern in Ruhelage.
  - Exponentielle Glättung der Servo-Ausgänge (SERVO_SMOOTH).
  - Funk wird bei jedem loop()-Durchlauf gelesen (vorher nur alle 200 ms).
  - Failsafe: ohne Paket für FAILSAFE_MS gehen alle Achsen in Mittelstellung.
*/
#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <Servo.h>
#include <elapsedMillis.h>

#define CE_PIN 3
#define CSN_PIN 2

// ================= Feinsteuerung - hier justieren =================
const int DEADBAND = 3;                // Totzone um Mitte 127 (± Rohwert)
const float SERVO_SMOOTH = 0.30;       // 0.05 = sehr weich/träge, 1.0 = keine Glättung
const unsigned long OUTPUT_MS = 10;    // Ausgabetakt für Servos/ESC
const unsigned long FAILSAFE_MS = 1000;  // Signalverlust -> Mittelstellung
// ==================================================================

// Servo-Library: write(0..180) entspricht 544..2400 µs. Mit dieser
// Umrechnung bleiben die bisherigen Grad-Grenzen mechanisch identisch.
#define DEG_TO_US(d) (544 + ((long)(d) * (2400 - 544)) / 180)

const byte thisSlaveAddress[5] = { 'M', 'A', 'R', '2', '3' };
//{ 'R', 'x', 'A', 'A', 'A' };
RF24 radio(CE_PIN, CSN_PIN);
elapsedMillis printTime;
elapsedMillis outputTime;
unsigned long lastRxMillis = 0;
bool linkLost = true;

// create servo object to control the ESC
Servo servo2;  //servo2 = CH2
Servo servo3;
Servo esc1;    //ESC CH9 BEC
Servo esc2;    //ESC CH5

int servo2Value;   // Zielwert in µs
int servo3Value;   // Zielwert in µs
int esc1Value;
int esc2Value;

// Geglättete Servo-Positionen in µs
float servo2Smooth = DEG_TO_US(90);
float servo3Smooth = DEG_TO_US(90);

// Max size of this struct is 32 bytes - NRF24L01 buffer limit
// Muss zum Sender (Frank_DIY_Black_Controller) passen.
struct Data_Package {
  byte j1PotX;
  byte j1PotY;
  byte j1Button;
  byte j2PotX;
  byte j2PotY;
  byte j2Button;
  byte poti1;
  byte poti2;
  byte tSwitch1;
  byte tSwitch2;
  byte button1;
  byte button2;
  byte button3;
  byte button4;
  byte act;
};
Data_Package rdata;  //Create a variable with the above structure

// Joystick-Achse (0..255, Mitte 127) -> Ausgabebereich mit Totzone.
// Außerhalb der Totzone wird neu skaliert, damit es keinen Sprung gibt.
// outMin/outMax dürfen auch vertauscht sein (Richtungsumkehr).
int axisWithDeadband(byte v, int outMin, int outMax) {
  int center = (outMin + outMax) / 2;
  int d = (int)v - 127;
  if (abs(d) <= DEADBAND) return center;
  if (d > 0) return map(d, DEADBAND, 128, center, outMax);
  return map(d, -127, -DEADBAND, outMin, center);
}

// Exponentielle Glättung: nähert sich pro Takt um SERVO_SMOOTH an das Ziel an
float smoothStep(float current, int target) {
  return current + SERVO_SMOOTH * (target - current);
}

void setup() {

  Serial.begin(115200);
  if (!radio.begin()) {
    Serial.println(F("radio hardware is not responding!!"));
    while (1) {}  // hold in infinite loop
  }

  delay(400);
  radio.setAutoAck(true);
  radio.setDataRate(RF24_250KBPS);
  radio.setPALevel(RF24_PA_HIGH);
  //RF24_PA_MIN, RF24_PA_LOW, RF24_PA_HIGH, and RF24_PA_max.
  radio.openReadingPipe(1, thisSlaveAddress);
  delay(200);
  //radio.openReadingPipe(0, thisSlaveAddress);
  radio.startListening();
  delay(300);
  Serial.print("RX Listening on Channel: ");
  Serial.println(radio.getChannel());
  resetData();

  //RX mit 4 Kanälen von CH2 - CH5
  servo2.attach(5);  // D5 - CH2
  servo3.attach(6);  //D6 -  CH3
  esc1.attach(10, 900, 2050); // D10 - CH9 w. BEC
  //esc2.attach(8, 1000, 1500); //  D8  - CH5
  delay(200);

  //initial esc -> calibrate
  servo2.writeMicroseconds(DEG_TO_US(90));
  delay(10);
  servo3.writeMicroseconds(DEG_TO_US(90));
  delay(300);
  esc1.writeMicroseconds(1500);
  delay(300);

  esc1.writeMicroseconds(1000);
  delay(10);
  esc2.writeMicroseconds(2000);
  delay(400);
  esc1.writeMicroseconds(2000);
  delay(10);
  esc2.writeMicroseconds(1000);
  delay(400);
  esc1.write(90);
  //esc1.writeMicroseconds(1500);
}

void loop() {

  // Alle wartenden Pakete lesen, damit immer der neueste Wert gilt
  while (radio.available()) {
    radio.read(&rdata, sizeof(Data_Package));  //Daten vom Sender werden in rdata eingelesen
    lastRxMillis = millis();
    linkLost = false;
  }

  // Failsafe bei Signalverlust
  if (!linkLost && millis() - lastRxMillis > FAILSAFE_MS) {
    linkLost = true;
    resetData();
    Serial.println(F("FAILSAFE: kein Signal"));
  }

  if (printTime >= 1000) {
    printTime = 0;
    Serial.print("J1X: ");
    Serial.print(rdata.j1PotX);
    Serial.print(" J1Y: ");
    Serial.print(rdata.j1PotY);
    Serial.print(" J2X: ");
    Serial.print(rdata.j2PotX);
    Serial.print(" J2Y: ");
    Serial.print(rdata.j2PotY);
    Serial.print(" Poti1: ");
    Serial.print(rdata.poti1);
    Serial.print(" Poti2: ");
    Serial.print(rdata.poti2);
    Serial.print(" TSwitch1: ");
    Serial.print(rdata.tSwitch1);
    Serial.print(" TSwitch2: ");
    Serial.print(rdata.tSwitch2);
    Serial.print(" Servo2us: ");
    Serial.println((int)servo2Smooth);
  }

  //Reset mit Button4
  if (rdata.button4 == 0) {
    resetData();
    Serial.println("RESET");
    delay(400);
    rdata.button4 = 1;
  }

  // Ausgabe in festem Takt, damit die Glättung unabhängig von der Loop-Dauer ist
  if (outputTime < OUTPUT_MS) return;
  outputTime = 0;

  //Begrenzung der Servos mit Toggle Switch2
  if (rdata.tSwitch2 == 1) {
    servo2Value = axisWithDeadband(rdata.j2PotX, DEG_TO_US(30), DEG_TO_US(150));
    servo3Value = map(rdata.poti2, 0, 255, DEG_TO_US(40), DEG_TO_US(140));
    // Gedrosselt: 0..330 statt 0..255 begrenzt den Vollausschlag auf ~1770 µs
    esc1Value = map(rdata.j1PotY, 0, 330, 1000, 2000);
    esc2Value = axisWithDeadband(rdata.j1PotX, 2000, 800);
  } else {
    servo2Value = axisWithDeadband(rdata.j2PotX, DEG_TO_US(0), DEG_TO_US(180));
    servo3Value = map(rdata.poti2, 0, 255, DEG_TO_US(20), DEG_TO_US(160));
    esc1Value = axisWithDeadband(rdata.j1PotY, 1000, 2000);
    esc2Value = axisWithDeadband(rdata.j1PotX, 2500, 800);
  }

  //Controlling servos (geglättet, Mikrosekunden)
  servo2Smooth = smoothStep(servo2Smooth, servo2Value);
  servo3Smooth = smoothStep(servo3Smooth, servo3Value);
  servo2.writeMicroseconds((int)(servo2Smooth + 0.5));
  //servo3.writeMicroseconds((int)(servo3Smooth + 0.5));

  esc1.writeMicroseconds(esc1Value);  // Send the PWM control singal to the ESC
  esc2.writeMicroseconds(esc2Value);  // Send the PWM control singal to the ESC
}

void resetData() {
  // Reset the values when there is no radio connection - Set initial default values
  // Die Ausgänge folgen im nächsten Ausgabetakt (Servos geglättet zur Mitte).
  rdata.j1PotX = 127;
  rdata.j1PotY = 127;
  rdata.j2PotX = 127;
  rdata.j2PotY = 127;
  rdata.button1 = 1;
  rdata.button2 = 1;
  rdata.button3 = 1;
  rdata.button4 = 1;
}
