// =============================================================================
// esp32_soporte.ino · Despliegue automático del soporte XINLEI MAP3L con ESP32
// Hardware: 4 × (motor con reductor de tornillo sin fin + DRV8871 + AS5600 en el eje de salida + INA219),
//           multiplexor TCA9548A para los AS5600 (misma dirección 0x36), botones/receptor Zigbee por contacto seco.
// La lógica de control está en control_core.h (probada en el PC con test/host_test.cpp).
// SIN COMPILAR EN HARDWARE: revisar config.h (pines, sentidos, corrientes) antes de la primera prueba, con el soporte
// SIN la TV y a velocidad reducida (ver README.md).
// =============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "config.h"
#include "trayectoria.h"
#include "control_core.h"

using namespace sop;

static Controlador ctl;
static Preferences nvs;
static Entradas in;
static Salidas out;

// ---------------- I2C ----------------
static void tcaCanal(uint8_t ch) { Wire.beginTransmission(TCA9548A_ADDR); Wire.write(1 << ch); Wire.endTransmission(); }

static bool as5600Raw(uint8_t j, uint16_t& raw) {
  tcaCanal(TCA_CANAL[j]);
  Wire.beginTransmission(0x36); Wire.write(0x0B); if (Wire.endTransmission(false) != 0) return false;   // STATUS
  if (Wire.requestFrom((uint8_t)0x36, (uint8_t)1) != 1) return false;
  uint8_t st = Wire.read();
  if (!(st & 0x20)) return false;                                  // MD: imán detectado (bit 5)
  if ((st & 0x10) || (st & 0x08)) return false;                    // ML / MH: imán demasiado débil o fuerte
  Wire.beginTransmission(0x36); Wire.write(0x0C); if (Wire.endTransmission(false) != 0) return false;       // RAW ANGLE
  if (Wire.requestFrom((uint8_t)0x36, (uint8_t)2) != 2) return false;
  raw = ((Wire.read() & 0x0F) << 8) | Wire.read();
  return true;
}

static float anguloArticulacion(uint16_t raw, uint8_t j, float ref) {
  float a = ENC_SIGNO[j] * (raw * 360.0f / 4096.0f - ENC_CERO_DEG[j]);
  while (a - ref > 180) a -= 360;                                  // desenvuelve cerca de la referencia
  while (a - ref < -180) a += 360;
  return a;
}

static void ina219Init(uint8_t addr) {
  Wire.beginTransmission(addr); Wire.write(0x05); Wire.write(0x10); Wire.write(0x00); Wire.endTransmission();   // calibración 4096 → 0,1 mA/LSB con 0,1 Ω
  Wire.beginTransmission(addr); Wire.write(0x00); Wire.write(0x39); Wire.write(0x9F); Wire.endTransmission();   // 32 V, ganancia /8, 12 bit
}
static float ina219Corriente(uint8_t addr) {
  Wire.beginTransmission(addr); Wire.write(0x04); if (Wire.endTransmission(false) != 0) return NAN;
  if (Wire.requestFrom(addr, (uint8_t)2) != 2) return NAN;
  int16_t v = (Wire.read() << 8) | Wire.read();
  return v * 0.0001f;                                              // A (0,1 mA por LSB)
}

// ---------------- PWM del DRV8871 ----------------
static void pwmInit() {
  for (int j = 0; j < N_JOINTS; j++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_IN1[j], PWM_FREQ_HZ, PWM_BITS); ledcAttach(PIN_IN2[j], PWM_FREQ_HZ, PWM_BITS);
#else
    ledcSetup(2 * j, PWM_FREQ_HZ, PWM_BITS); ledcSetup(2 * j + 1, PWM_FREQ_HZ, PWM_BITS);
    ledcAttachPin(PIN_IN1[j], 2 * j); ledcAttachPin(PIN_IN2[j], 2 * j + 1);
#endif
  }
}
static void escribePwm(uint8_t j, float u, bool freno) {
  const uint32_t top = (1u << PWM_BITS) - 1;
  uint32_t a = 0, b = 0;
  if (freno) { a = b = top; }                                      // IN1 = IN2 = 1 → freno
  else if (u > 0) a = (uint32_t)(u * top);
  else if (u < 0) b = (uint32_t)(-u * top);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_IN1[j], a); ledcWrite(PIN_IN2[j], b);
#else
  ledcWrite(2 * j, a); ledcWrite(2 * j + 1, b);
#endif
}

// ---------------- botones ----------------
struct Boton { uint8_t pin; bool prev = false; uint32_t t0 = 0; };
static Boton bDesp{PIN_BTN_DESPLEGAR}, bRep{PIN_BTN_REPLEGAR};
static bool pulsado(Boton& b, uint32_t ahora) {                    // flanco con antirrebote de 40 ms
  bool v = digitalRead(b.pin) == LOW;
  if (v && !b.prev && ahora - b.t0 > 40) { b.t0 = ahora; b.prev = v; return true; }
  if (!v) b.prev = false;
  return false;
}

static void calibra() {                                            // pose replegada actual = primera muestra de la trayectoria
  for (int j = 0; j < N_JOINTS; j++) {
    uint16_t raw; if (!as5600Raw(j, raw)) { Serial.printf("cal: encoder %d sin lectura\n", j); return; }
    ENC_CERO_DEG[j] = raw * 360.0f / 4096.0f - ENC_SIGNO[j] * (TRAJ_CDEG[0][j] / 100.0f);
    char k[8]; snprintf(k, sizeof k, "z%d", j); nvs.putFloat(k, ENC_CERO_DEG[j]);
  }
  Serial.println("cal: cero guardado (pose replegada)");
}

static void informe(uint32_t ahora) {
  static uint32_t t = 0; if (ahora - t < 500) return; t = ahora;
  Serial.printf("%s %s %.0f%% |", nombreEstado(ctl.estado()), ctl.estado() == Estado::FALLO ? nombreFallo(ctl.fallo()) : "", ctl.progreso() * 100);
  for (int j = 0; j < N_JOINTS; j++) Serial.printf(" th%d=%.1f I=%.2fA u=%+.2f", j, in.theta[j], in.corriente[j], out.pwm[j]);
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BTN_DESPLEGAR, INPUT_PULLUP); pinMode(PIN_BTN_REPLEGAR, INPUT_PULLUP); pinMode(PIN_BTN_PARADA, INPUT_PULLUP); pinMode(PIN_LED_ESTADO, OUTPUT);
  Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  pwmInit();
  for (int j = 0; j < N_JOINTS; j++) { escribePwm(j, 0, true); ina219Init(INA219_ADDR[j]); }
  nvs.begin("soporte", false);
  for (int j = 0; j < N_JOINTS; j++) { char k[8]; snprintf(k, sizeof k, "z%d", j); ENC_CERO_DEG[j] = nvs.getFloat(k, ENC_CERO_DEG[j]); }
  ctl.begin(TRAJ_CDEG, TRAJ_N, TRAJ_DT_MS);
  for (int j = 0; j < N_JOINTS; j++) { out.pwm[j] = 0; in.theta[j] = TRAJ_CDEG[0][j] / 100.0f; }
  Serial.println("Comandos: d=desplegar r=replegar p=pausa s=parada x=reset c=calibrar (pose replegada)");
}

void loop() {
  static uint32_t tCtl = 0; uint32_t ahora = millis();
  if (ahora - tCtl < DT_CONTROL_MS) return;
  tCtl = ahora;

  // sensores
  for (int j = 0; j < N_JOINTS; j++) {
    uint16_t raw; in.encoderOk[j] = as5600Raw(j, raw);
    if (in.encoderOk[j]) in.theta[j] = anguloArticulacion(raw, j, in.theta[j]);
    float i = ina219Corriente(INA219_ADDR[j]); in.corriente[j] = isfinite(i) ? i : 0;
  }
  // entradas
  if (digitalRead(PIN_BTN_PARADA) == HIGH) ctl.ordenParada();       // contacto NC abierto = emergencia
  if (pulsado(bDesp, ahora)) { if (ctl.estado() == Estado::DESPLEGANDO || ctl.estado() == Estado::REPLEGANDO) ctl.ordenPausa(); else ctl.ordenDesplegar(); }
  if (pulsado(bRep, ahora))  { if (ctl.estado() == Estado::DESPLEGANDO || ctl.estado() == Estado::REPLEGANDO) ctl.ordenPausa(); else ctl.ordenReplegar(); }
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'd') ctl.ordenDesplegar(); else if (c == 'r') ctl.ordenReplegar(); else if (c == 'p') ctl.ordenPausa();
    else if (c == 's') ctl.ordenParada(); else if (c == 'x') ctl.ordenReset(); else if (c == 'c' && (ctl.estado() == Estado::REPOSO || ctl.estado() == Estado::FALLO)) calibra();
  }
  // control y salida
  ctl.actualizar(ahora, in, out);
  bool parado = ctl.estado() != Estado::DESPLEGANDO && ctl.estado() != Estado::REPLEGANDO;
  for (int j = 0; j < N_JOINTS; j++) escribePwm(j, out.pwm[j], parado && fabsf(out.pwm[j]) < 0.01f);
  digitalWrite(PIN_LED_ESTADO, ctl.estado() == Estado::FALLO ? (ahora / 150) % 2 : (parado ? LOW : HIGH));
  informe(ahora);
}
