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

static void leeSensores() {
  for (int j = 0; j < N_JOINTS; j++) {
    uint16_t raw; in.encoderOk[j] = as5600Raw(j, raw);
    if (in.encoderOk[j]) in.theta[j] = anguloArticulacion(raw, j, in.theta[j]);
    float i = ina219Corriente(INA219_ADDR[j]); in.corriente[j] = isfinite(i) ? i : 0;
  }
}

// ---------------- MODO BANCO: mide cada motor con pulsos suaves y propone valores para config.h ----------------
struct Pulso { bool ok; float dTheta, vel, iMed, iMax; const char* motivo; };
static Pulso pulso(int j, float pwm) {              // pwm con signo
  Pulso r{false, 0, 0, 0, 0, ""};
  leeSensores(); if (!in.encoderOk[j]) { r.motivo = "encoder sin lectura"; return r; }
  float th0 = in.theta[j], thA = th0; uint32_t t0 = millis(); int n = 0; float suma = 0;
  const uint32_t RAMPA = 150;
  while (millis() - t0 < BANCO_T_PULSO_MS) {
    uint32_t ahora = millis(); float f = fminf(1.0f, (ahora - t0) / (float)RAMPA);
    escribePwm(j, pwm * f, false);
    delay(10); leeSensores();
    if (!in.encoderOk[j]) { r.motivo = "encoder perdido"; break; }
    float I = fabsf(in.corriente[j]); if (I > r.iMax) r.iMax = I;
    if (I > I_DURA_A[j]) { r.motivo = "corriente > umbral duro"; break; }
    if (in.theta[j] < LIM_MIN_DEG[j] || in.theta[j] > LIM_MAX_DEG[j]) { r.motivo = "limite mecanico"; break; }
    if (fabsf(in.theta[j] - th0) > BANCO_MAX_GRADOS) { r.motivo = "recorrido maximo del pulso"; break; }
    if (ahora - t0 > RAMPA) { if (n == 0) thA = in.theta[j]; suma += I; n++; }
  }
  escribePwm(j, 0, true); delay(250); leeSensores();     // freno y reposo
  r.dTheta = in.theta[j] - th0;
  r.iMed = n ? suma / n : 0;
  if (n >= 3) { r.vel = (in.theta[j] - thA) / ((n * 10.0f) / 1000.0f); r.ok = true; } else if (!r.motivo[0]) r.motivo = "pulso demasiado corto";
  return r;
}
static void medirMotor(int j) {
  Serial.printf("\n== Medicion del motor %d (P%d) ==\n", j, j);
  leeSensores();
  float dir = (in.theta[j] + BANCO_MAX_GRADOS < LIM_MAX_DEG[j]) ? +1.0f : -1.0f;       // hacia donde hay recorrido libre
  const float P[3] = {BANCO_PWM_PRUEBA, BANCO_PWM_PRUEBA + 0.15f, BANCO_PWM_PRUEBA + 0.30f};
  float xs[3], ys[3]; int m = 0; float iVacio = 0;
  for (int k = 0; k < 3; k++) {
    Pulso r = pulso(j, dir * P[k]);
    Serial.printf("  PWM %+.2f -> %.1f deg/s  dTheta %.1f deg  I media %.2f A  pico %.2f A %s%s\n", dir * P[k], r.vel * dir, r.dTheta * dir, r.iMed, r.iMax, r.motivo[0] ? "· " : "", r.motivo);
    if (k == 0) iVacio = r.iMed;
    if (r.ok && fabsf(r.dTheta) > 0.5f) { xs[m] = P[k]; ys[m] = r.vel * dir; m++; }
    if (r.motivo[0] && strstr(r.motivo, "corriente")) break;
  }
  if (m == 0) { Serial.println("  No se movio: revisa cableado, alimentacion del DRV8871 y el iman del AS5600."); return; }
  if (ys[m - 1] < 0) { Serial.println("  SENTIDO INVERTIDO: con PWM positivo el angulo baja. Cambia IN1/IN2 de este motor (o ENC_SIGNO) antes de seguir."); return; }
  if (m < 2) { Serial.println("  Datos insuficientes para ajustar; sube BANCO_PWM_PRUEBA o BANCO_MAX_GRADOS."); return; }
  float sx = 0, sy = 0, sxx = 0, sxy = 0; for (int k = 0; k < m; k++) { sx += xs[k]; sy += ys[k]; sxx += xs[k] * xs[k]; sxy += xs[k] * ys[k]; }
  float a = (m * sxy - sx * sy) / (m * sxx - sx * sx), b = (sy - a * sx) / m, p0 = -b / a;
  Serial.printf("  Ajuste: velocidad = %.1f deg/s por unidad de PWM, zona muerta ~ %.2f\n", a, p0);
  Serial.printf("  Sugerencia: MOT_RPM_SALIDA[%d] = %.1f / FACTOR_VELOCIDAD   (%.1f rpm medidas con PWM=1)\n", j, a / 6.0f, a / 6.0f);
  Serial.printf("  Sugerencia: PWM_ZONA_MUERTA ~ %.2f   (usa el mayor de los 4 motores)\n", fmaxf(0.0f, p0));
  Serial.printf("  Corriente en vacio ~ %.2f A: la nominal con carga sera mayor; ajusta MOT_I_NOMINAL_A con los picos reales (comando 'v' + desplegar).\n", iVacio);
}
static void modoBanco() {
  Serial.println("MODO BANCO (sin TV). Teclas: 0-3 = medir ese motor · q = salir. Cada prueba son 3 pulsos suaves; el soporte se mueve unos grados.");
  for (;;) {
    for (int j = 0; j < N_JOINTS; j++) escribePwm(j, 0, true);
    if (digitalRead(PIN_BTN_PARADA) == HIGH) { Serial.println("Parada de emergencia activa: cierra el contacto para continuar."); delay(500); continue; }
    if (!Serial.available()) { delay(20); continue; }
    char c = Serial.read();
    if (c == 'q') { Serial.println("Saliendo del modo banco."); return; }
    if (c >= '0' && c < '0' + N_JOINTS) medirMotor(c - '0');
  }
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
  Serial.println("Comandos: d=desplegar r=replegar p=pausa s=parada x=reset c=calibrar b=modo banco v=escala de velocidad 30/60/100 %");
  ctl.escalaVelocidad(0.3f); Serial.println("Arranca con escala de velocidad al 30 % (pulsa v para subir).");
}

void loop() {
  static uint32_t tCtl = 0; uint32_t ahora = millis();
  if (ahora - tCtl < DT_CONTROL_MS) return;
  tCtl = ahora;

  leeSensores();
  // entradas
  if (digitalRead(PIN_BTN_PARADA) == HIGH) ctl.ordenParada();       // contacto NC abierto = emergencia
  if (pulsado(bDesp, ahora)) { if (ctl.estado() == Estado::DESPLEGANDO || ctl.estado() == Estado::REPLEGANDO) ctl.ordenPausa(); else ctl.ordenDesplegar(); }
  if (pulsado(bRep, ahora))  { if (ctl.estado() == Estado::DESPLEGANDO || ctl.estado() == Estado::REPLEGANDO) ctl.ordenPausa(); else ctl.ordenReplegar(); }
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'd') ctl.ordenDesplegar(); else if (c == 'r') ctl.ordenReplegar(); else if (c == 'p') ctl.ordenPausa();
    else if (c == 's') ctl.ordenParada(); else if (c == 'x') ctl.ordenReset(); else if (c == 'c' && (ctl.estado() == Estado::REPOSO || ctl.estado() == Estado::FALLO)) calibra();
    else if (c == 'b' && ctl.estado() == Estado::REPOSO) modoBanco();
    else if (c == 'v') { float e = ctl.escala() < 0.4f ? 0.6f : ctl.escala() < 0.8f ? 1.0f : 0.3f; ctl.escalaVelocidad(e); Serial.printf("escala de velocidad: %.0f %%\n", e * 100); }
  }
  // control y salida
  ctl.actualizar(ahora, in, out);
  bool parado = ctl.estado() != Estado::DESPLEGANDO && ctl.estado() != Estado::REPLEGANDO;
  for (int j = 0; j < N_JOINTS; j++) escribePwm(j, out.pwm[j], parado && fabsf(out.pwm[j]) < 0.01f);
  digitalWrite(PIN_LED_ESTADO, ctl.estado() == Estado::FALLO ? (ahora / 150) % 2 : (parado ? LOW : HIGH));
  static Estado antes = Estado::REPOSO;
  if (antes != ctl.estado() && (ctl.estado() == Estado::DESPLEGADO || ctl.estado() == Estado::REPOSO || ctl.estado() == Estado::FALLO)) {
    Serial.print("PICOS de corriente (A):"); for (int j = 0; j < N_JOINTS; j++) Serial.printf(" P%d=%.2f (blanda %.2f, dura %.2f)", j, ctl.picoCorriente(j), I_BLANDA_A[j], I_DURA_A[j]); Serial.println();
  }
  antes = ctl.estado();
  informe(ahora);
}
