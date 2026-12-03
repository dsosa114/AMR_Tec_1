/*
=========================================================
 SANDBOX TEST — SENSORES  v2.3 (CAN + encoder 2 fases + IMU robusta)
 Si falla, flashear sensores_can.
 No editar src/sensores/can ni src/sensores/serial.

 v2.3 — Signo del encoder invertido (SIGNO_ENCODER = -1) y aplicado en
        la cuenta: pulsos, dist y vel salen POSITIVOS al avanzar,
        por USB y por CAN.
 v2.2 — IMU: configuración registro por registro con reloj interno,
        comprueba que quede en fusión (NDOF) y reintenta con reset.
        Cada segundo revisa el estado; si cae en error, se reconfigura.
 v2.1 — Encoder de 2 fases (sin Z) en RX/TX, cuadratura x4,
        1024 P/R, relación 5.186 (medida), radio 0.288 m.
 v2.0 — Además del JSON por USB (sin cambios, para ROS2),
        manda encoder + IMU por CAN a la maestra cada 50 ms.
        Bus: 250 kbps, igual que el resto del AMR.
        Si el CAN no inicia, sigue funcionando solo por USB.

 TRAMAS CAN (little-endian, enteros con signo salvo indicado):
   0x400 ENC_A  [0-3] int32 pulsos   [4-7] int32 dist (mm)
   0x401 ENC_B  [0-1] int16 vel (mm/s)
                [2]   uint8 seq (sube 1 cada ciclo, para detectar pérdidas)
                [3]   uint8 calibración BNO055:
                      sys<<6 | gyro<<4 | accel<<2 | mag   (cada uno 0-3)
                [4-7] uint32 timestamp de esta placa (ms)
   0x402 EULER  [0-5] int16 yaw, pitch, roll  (grados × 16)
   0x403 GYRO   [0-5] int16 gx, gy, gz        (°/s × 16)
   0x404 ACCEL  [0-5] int16 ax, ay, az        (m/s² × 100, aceleración lineal)
 Las escalas ×16 y ×100 son las nativas del BNO055: no se pierde resolución.
=========================================================
*/

// =====================================================
// LIBRERIAS
// =====================================================
#include <Wire.h>
#include <SPI.h>
#include <math.h>
#include <Adafruit_BNO055.h>
#include <Adafruit_MCP2515.h>
#include <utility/imumaths.h>

// =====================================================
// CAN
// =====================================================
#define CAN_BAUDRATE   250000
#define CAN_ID_ENC_A   0x400
#define CAN_ID_ENC_B   0x401
#define CAN_ID_EULER   0x402
#define CAN_ID_GYRO    0x403
#define CAN_ID_ACCEL   0x404

Adafruit_MCP2515 mcp(PIN_CAN_CS);
bool canOK = false;
uint8_t canSeq = 0;

// Empaquetado little-endian
void put16(uint8_t *b, int16_t v)  { b[0] = v & 0xFF; b[1] = (v >> 8) & 0xFF; }
void put32(uint8_t *b, int32_t v)  {
  b[0] = v & 0xFF; b[1] = (v >> 8) & 0xFF; b[2] = (v >> 16) & 0xFF; b[3] = (v >> 24) & 0xFF;
}
int16_t a16(double v) {                       // redondea y satura a int16
  if (v >  32767.0) return  32767;
  if (v < -32768.0) return -32768;
  return (int16_t)lround(v);
}
int32_t a32(double v) {
  if (v >  2147483647.0) return  2147483647;
  if (v < -2147483648.0) return (int32_t)-2147483648LL;
  return (int32_t)llround(v);
}

void canSend(uint32_t id, const uint8_t *d, int len) {
  if (!canOK) return;
  mcp.beginPacket(id);
  mcp.write(d, len);
  mcp.endPacket();
}

// Arma las 5 tramas a partir de los mismos valores que van por USB
void enviarCAN(long pulsos, double dist_m, double vel_mps, uint8_t cal,
               unsigned long ts,
               const imu::Vector<3> &euler, const imu::Vector<3> &gyro,
               const imu::Vector<3> &accel, bool imuOK) {
  uint8_t b[8];

  put32(b, (int32_t)pulsos);
  put32(b + 4, a32(dist_m * 1000.0));
  canSend(CAN_ID_ENC_A, b, 8);

  put16(b, a16(vel_mps * 1000.0));
  b[2] = canSeq++;
  b[3] = cal;
  put32(b + 4, (int32_t)ts);
  canSend(CAN_ID_ENC_B, b, 8);

  if (!imuOK) return;   // sin IMU: solo encoder (la maestra verá la IMU como "sin datos")

  put16(b, a16(euler.x() * 16.0)); put16(b + 2, a16(euler.y() * 16.0)); put16(b + 4, a16(euler.z() * 16.0));
  canSend(CAN_ID_EULER, b, 6);

  put16(b, a16(gyro.x() * 16.0));  put16(b + 2, a16(gyro.y() * 16.0));  put16(b + 4, a16(gyro.z() * 16.0));
  canSend(CAN_ID_GYRO, b, 6);

  put16(b, a16(accel.x() * 100.0)); put16(b + 2, a16(accel.y() * 100.0)); put16(b + 4, a16(accel.z() * 100.0));
  canSend(CAN_ID_ACCEL, b, 6);
}

void iniciarCAN() {
  pinMode(PIN_CAN_STANDBY, OUTPUT);
  digitalWrite(PIN_CAN_STANDBY, LOW);
  pinMode(PIN_CAN_RESET, OUTPUT);
  digitalWrite(PIN_CAN_RESET, LOW);
  delay(10);
  digitalWrite(PIN_CAN_RESET, HIGH);
  delay(10);
  canOK = mcp.begin(CAN_BAUDRATE);
}

// =====================================================
// BNO055
// =====================================================
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28);

// =====================================================
// ENCODER PINS
// =====================================================
// Algunas versiones del core no definen TX/RX para esta placa:
// son los mismos pines GPIO0 / GPIO1 del puerto Serial1.
#ifndef TX
#define TX PIN_SERIAL1_TX
#endif
#ifndef RX
#define RX PIN_SERIAL1_RX
#endif

// v2.1 — Encoder de 2 fases (E6B2-CWZ3E sin el cable de la fase Z):
//   cable NEGRO  (fase A) -> RX  (GPIO1)
//   cable BLANCO (fase B) -> TX  (GPIO0)
//   café/rojo -> 5V, azul/negro de tierra -> GND
// Salida del encoder: colector abierto (NPN). El pull-up interno de la
// Feather lleva la señal a 3.3 V. NO poner pull-ups externos a 5 V.
#define ENCODER_A RX
#define ENCODER_B TX

bool imuOK = false;
uint32_t imuReinicios = 0;

// =====================================================
// IMU — configuración robusta (v2.2)
// El BNO055 a veces queda en error (status=1, err=9) y la
// librería no lo saca. Esto lo configura registro por registro
// (igual que el diagnóstico v3 que sí funcionó), comprueba que
// quede en fusión y si no, lo resetea y reintenta.
// =====================================================
#define BNO_ADDR          0x28
#define BNO_CHIP_ID       0x00
#define BNO_PAGE_ID       0x07
#define BNO_SYS_STATUS    0x39
#define BNO_SYS_ERR       0x3A
#define BNO_UNIT_SEL      0x3B
#define BNO_OPR_MODE      0x3D
#define BNO_PWR_MODE      0x3E
#define BNO_SYS_TRIGGER   0x3F
#define BNO_MODO_NDOF     0x0C

bool bnoW8(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(BNO_ADDR);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}
int bnoR8(uint8_t reg) {
  Wire.beginTransmission(BNO_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((uint8_t)BNO_ADDR, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

// Espera hasta 'ms' a que el BNO055 diga "fusión corriendo" (status 5)
bool bnoEsperarFusion(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (bnoR8(BNO_SYS_STATUS) == 5 && bnoR8(BNO_OPR_MODE) == BNO_MODO_NDOF) return true;
    delay(20);
  }
  return false;
}

bool configurarIMU() {
  if (bnoR8(BNO_CHIP_ID) != 0xA0) return false;      // no responde

  for (int intento = 0; intento < 3; intento++) {
    if (intento > 0) {
      // reset completo del BNO055 y esperar a que arranque (hasta ~850 ms)
      bnoW8(BNO_OPR_MODE, 0x00);
      delay(25);
      bnoW8(BNO_SYS_TRIGGER, 0x20);
      delay(700);
      unsigned long t0 = millis();
      while (bnoR8(BNO_CHIP_ID) != 0xA0 && millis() - t0 < 1500) delay(20);
      delay(50);
    }
    bnoW8(BNO_PAGE_ID, 0);
    bnoW8(BNO_OPR_MODE, 0x00);       // CONFIG
    delay(25);
    bnoW8(BNO_PWR_MODE, 0x00);       // normal
    delay(10);
    bnoW8(BNO_UNIT_SEL, 0x00);       // m/s², °/s, grados (las escalas que usa el CAN)
    bnoW8(BNO_SYS_TRIGGER, 0x00);    // reloj INTERNO (el externo dejaba la IMU en 0)
    delay(20);
    bnoW8(BNO_OPR_MODE, BNO_MODO_NDOF);
    delay(30);
    if (bnoEsperarFusion(1000)) return true;
  }
  return false;
}

// =====================================================
// LED
// =====================================================
#define LED_PIN LED_BUILTIN

// =====================================================
// ENCODER VARIABLES
// =====================================================
volatile int32_t contador = 0;     // cuentas x4 desde el arranque
volatile uint8_t estadoAB = 0;     // último estado (A<<1 | B)

long lastCount = 0;

// =====================================================
// WHEEL + ENCODER CONFIG  (mismos valores que prueba_encoder.py)
// =====================================================
const int   PPR_ENCODER       = 1024;   // P/R de la etiqueta (E6B2-CWZ3E)
const int   DECODIFICACION    = 4;      // flancos de A y B (x4)
const float RELACION_ENGRANES = 5.186;  // vueltas del encoder por vuelta de rueda (medido 1 vuelta, 01-dic; afinar con 10)
const float RADIO_RUEDA       = 0.288;  // [m]
const int   SIGNO_ENCODER     = -1;     // v2.3: -1 (en el carro la cuenta bajaba al avanzar)

// metros por cuenta (con signo): 2*pi*R / (1024*4*relación)
float K_DIST = 0;

// =====================================================
// TIMING
// =====================================================
unsigned long lastTime = 0;

// =====================================================
// ENCODER ISR — cuadratura x4
// =====================================================
// Índice = estado anterior (2 bits) << 2 | estado nuevo (2 bits).
// Un paso válido suma o resta 1; los saltos imposibles (A y B cambian
// juntos, normalmente ruido) no cuentan.
const int8_t TABLA_QUAD[16] = {
   0, -1, +1,  0,
  +1,  0,  0, -1,
  -1,  0,  0, +1,
   0, +1, -1,  0
};

void encoderISR() {
  uint8_t ab = (gpio_get(ENCODER_A) << 1) | gpio_get(ENCODER_B);
  contador += SIGNO_ENCODER * TABLA_QUAD[(estadoAB << 2) | ab];   // v2.3: signo en la cuenta
  estadoAB = ab;
}

// =====================================================
// SETUP
// =====================================================
void setup() {

  pinMode(LED_PIN, OUTPUT);

  // --------------------------
  // SERIAL
  // --------------------------
  Serial.begin(115200);

  // --------------------------
  // I2C  ← Wire usa SDA/SCL del Feather por defecto
  // --------------------------
  Wire.begin();

  // --------------------------
  // BNO055
  // --------------------------
  // v2.1: si no hay IMU, el programa SIGUE (antes se quedaba en while(1)
  // y como el aviso salía antes de abrir el puerto, no llegaba nada).
  // v2.2: bno.begin() prepara la librería; configurarIMU() deja la IMU
  // realmente en fusión (y la recupera si quedó trabada en error).
  bno.begin();
  imuOK = configurarIMU();

  // --------------------------
  // ENCODER
  // --------------------------
  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);
  delay(5);
  estadoAB = (gpio_get(ENCODER_A) << 1) | gpio_get(ENCODER_B);

  // Interrupción en los dos flancos de las dos fases (x4)
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B), encoderISR, CHANGE);

  // --------------------------
  // K_DIST
  // --------------------------
  K_DIST = (2.0 * PI * RADIO_RUEDA)          // v2.3: el signo ya va en 'contador'
         / (PPR_ENCODER * DECODIFICACION * RELACION_ENGRANES);

  // --------------------------
  // CAN (v2.0) — si falla, sigue solo por USB
  // --------------------------
  iniciarCAN();

  lastCount = contador;
  lastTime = millis();

  Serial.print("{\"status\":\"SENSORES TEST\",\"fw\":\"sens-v2.3\",\"can\":");
  Serial.print(canOK ? "true" : "false");
  Serial.print(",\"imu\":");
  Serial.print(imuOK ? "true" : "false");
  Serial.println("}");
}

// =====================================================
// LOOP
// =====================================================
void loop() {

  unsigned long now = millis();

  // --------------------------
  // v2.2: vigilar la IMU. Si cae en error o se desconecta y vuelve,
  // se reconfigura sola (el encoder sigue contando por interrupción).
  // --------------------------
  static unsigned long ultRevisionIMU = 0;
  if (now - ultRevisionIMU >= (imuOK ? 1000UL : 3000UL)) {
    ultRevisionIMU = now;
    int st = bnoR8(BNO_SYS_STATUS);
    if (!imuOK || st != 5) {
      bool antes = imuOK;
      imuOK = configurarIMU();
      if (antes || imuOK) imuReinicios++;
      now = millis();
    }
  }

  if (now - lastTime >= 50) {

    // --------------------------
    // LED heartbeat
    // --------------------------
    static bool ledState = false;

    ledState = !ledState;

    digitalWrite(LED_PIN, ledState);

    // --------------------------
    // ENCODER
    // --------------------------
    long current = contador;

    long delta = current - lastCount;

    lastCount = current;

    float dt = (now - lastTime) / 1000.0;

    float dist_m = current * K_DIST;

    float vel_mps = (delta * K_DIST) / dt;

    // --------------------------
    // IMU
    // --------------------------
    imu::Vector<3> euler, gyro, accel;   // quedan en 0 si no hay IMU
    if (imuOK) {
      euler = bno.getVector(Adafruit_BNO055::VECTOR_EULER);
      gyro  = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
      accel = bno.getVector(Adafruit_BNO055::VECTOR_LINEARACCEL);
    }

    // --------------------------
    // CAN (v2.0) — antes del USB, para que un USB lento no lo retrase
    // --------------------------
    uint8_t cSys = 0, cGyr = 0, cAcc = 0, cMag = 0;
    if (imuOK) bno.getCalibration(&cSys, &cGyr, &cAcc, &cMag);
    uint8_t cal = ((cSys & 3) << 6) | ((cGyr & 3) << 4) | ((cAcc & 3) << 2) | (cMag & 3);

    enviarCAN(current, dist_m, vel_mps, cal, now, euler, gyro, accel, imuOK);

    // --------------------------
    // JSON OUTPUT (sin cambios, para ROS2)
    // --------------------------
    Serial.print("{");

    Serial.print("\"pulsos\":");
    Serial.print(current);

    Serial.print(",\"dist\":");
    Serial.print(dist_m, 4);

    Serial.print(",\"vel\":");
    Serial.print(vel_mps, 4);

    Serial.print(",\"ax\":");
    Serial.print(accel.x(), 3);

    Serial.print(",\"ay\":");
    Serial.print(accel.y(), 3);

    Serial.print(",\"az\":");
    Serial.print(accel.z(), 3);

    Serial.print(",\"gx\":");
    Serial.print(gyro.x(), 4);

    Serial.print(",\"gy\":");
    Serial.print(gyro.y(), 4);

    Serial.print(",\"gz\":");
    Serial.print(gyro.z(), 4);

    Serial.print(",\"yaw\":");
    Serial.print(euler.x(), 2);

    Serial.print(",\"pitch\":");
    Serial.print(euler.y(), 2);

    Serial.print(",\"roll\":");
    Serial.print(euler.z(), 2);

    Serial.print(",\"timestamp\":");
    Serial.print(now);

    if (!imuOK) Serial.print(",\"imu\":false");   // v2.1: aviso sin romper el formato

    Serial.println("}");

    lastTime = now;
  }
}