// =============================================================================
// control_core.h · Núcleo del control (sin dependencias de Arduino → se prueba en el PC)
// Reproduce la trayectoria calculada en el visor (pestaña 5) articulación a articulación:
//   · prealimentación de velocidad (la trayectoria ya trae el perfil) + PI sobre el error de ángulo
//   · el avance de la trayectoria SE FRENA cuando alguna articulación se retrasa (las 4 llegan juntas)
//   · límites de corriente, atasco, error de seguimiento, salto del encoder, tiempo máximo
//   · replegar = reproducir la misma trayectoria al revés (mismo camino libre de obstáculos)
// =============================================================================
#pragma once
#include <math.h>
#include <stdint.h>
#include "config.h"

namespace sop {

enum class Estado : uint8_t { REPOSO, DESPLEGANDO, DESPLEGADO, REPLEGANDO, PAUSA, FALLO };
enum class Fallo : uint8_t { NINGUNO, SOBRECORRIENTE, SEGUIMIENTO, ENCODER, ATASCO, LIMITE, TIMEOUT, PARADA, POSE };

inline const char* nombreEstado(Estado e) {
  static const char* n[] = {"REPOSO", "DESPLEGANDO", "DESPLEGADO", "REPLEGANDO", "PAUSA", "FALLO"};
  return n[(int)e];
}
inline const char* nombreFallo(Fallo f) {
  static const char* n[] = {"ninguno", "sobrecorriente", "error de seguimiento", "encoder", "atasco/obstaculo", "limite mecanico", "tiempo excedido", "parada de emergencia", "pose fuera de trayectoria"};
  return n[(int)f];
}

struct Entradas {            // lecturas de un ciclo
  float theta[N_JOINTS];     // ángulo medido (grados)
  float corriente[N_JOINTS]; // A
  bool  encoderOk[N_JOINTS];
};
struct Salidas {
  float pwm[N_JOINTS];       // -1…+1 (el signo es el sentido); 0 = freno
};

class Controlador {
 public:
  void begin(const int16_t (*traj)[4], int n, uint32_t dtMs) {
    traj_ = traj; n_ = n; dtTraj_ = dtMs / 1000.0f; durNominal_ = (n - 1) * dtTraj_;
    estado_ = Estado::REPOSO; fallo_ = Fallo::NINGUNO; reset_();
  }
  // ---- órdenes (desde botones / serie / Zigbee) ----
  void ordenDesplegar() { if (estado_ == Estado::REPOSO || estado_ == Estado::DESPLEGADO || estado_ == Estado::PAUSA) pedido_ = +1; }
  void ordenReplegar()  { if (estado_ == Estado::REPOSO || estado_ == Estado::DESPLEGADO || estado_ == Estado::PAUSA) pedido_ = -1; }
  void ordenPausa()     { if (estado_ == Estado::DESPLEGANDO || estado_ == Estado::REPLEGANDO) { pausaDir_ = dir_; estado_ = Estado::PAUSA; } }
  void ordenParada()    { falla_(Fallo::PARADA); }
  void ordenReset()     { if (estado_ == Estado::FALLO) { fallo_ = Fallo::NINGUNO; estado_ = Estado::REPOSO; reset_(); } }
  // Escala de velocidad (0,1…1): para la puesta en marcha con los motores nuevos. Se aplica al avance de la trayectoria.
  void escalaVelocidad(float e) { escala_ = fmaxf(0.1f, fminf(1.0f, e)); }
  float escala() const { return escala_; }
  // Picos de corriente de la última maniobra (A): sirven para ajustar los umbrales con valores reales.
  float picoCorriente(int j) const { return pico_[j]; }

  Estado estado() const { return estado_; }
  Fallo  fallo()  const { return fallo_; }
  float  progreso() const { return s_ / (n_ - 1); }

  void actualizar(uint32_t ahoraMs, const Entradas& in, Salidas& out) {
    float dt = (ahoraMs - tPrev_) / 1000.0f; tPrev_ = ahoraMs;
    if (dt <= 0 || dt > 0.2f) dt = DT_CONTROL_MS / 1000.0f;
    for (int j = 0; j < N_JOINTS; j++) out.pwm[j] = 0;

    // --- validación de sensores (siempre) ---
    for (int j = 0; j < N_JOINTS; j++) {
      if (!in.encoderOk[j] || !isfinite(in.theta[j])) { falla_(Fallo::ENCODER); break; }
      if (havePrev_ && fabsf(in.theta[j] - prevTheta_[j]) > SALTO_ENC_MAX_DEG) { falla_(Fallo::ENCODER); break; }
      if (in.theta[j] < LIM_MIN_DEG[j] || in.theta[j] > LIM_MAX_DEG[j]) { falla_(Fallo::LIMITE); break; }
    }
    for (int j = 0; j < N_JOINTS; j++) prevTheta_[j] = in.theta[j];
    havePrev_ = true;
    if (estado_ == Estado::FALLO) { decaer_(out, dt); return; }

    // --- arranque de un movimiento pedido ---
    if (pedido_ != 0) {
      int d = pedido_; pedido_ = 0;
      float sObj = d > 0 ? 0.0f : (float)(n_ - 1);     // desde dónde arranca
      float sFin = d > 0 ? (float)(n_ - 1) : 0.0f;
      // si venimos de una pausa se reanuda donde estaba; si no, la pose debe coincidir con el extremo
      if (estado_ == Estado::PAUSA && d == pausaDir_) sObj = s_;
      else if (estado_ == Estado::PAUSA) sObj = s_;        // invertir el sentido desde donde estamos
      else if (!cercaDe_(in.theta, sObj)) { falla_(Fallo::POSE); decaer_(out, dt); return; }
      (void)sFin;
      s_ = sObj; dir_ = d; tMov_ = 0; rampa_ = 0; for (int j = 0; j < N_JOINTS; j++) { pico_[j] = 0; integ_[j] = 0; sinMov_[j] = 0; errT_[j] = 0; refAnt_[j] = in.theta[j]; }
      estado_ = d > 0 ? Estado::DESPLEGANDO : Estado::REPLEGANDO;
    }
    if (estado_ == Estado::REPOSO || estado_ == Estado::DESPLEGADO) { decaer_(out, dt); return; }

    // --- pausa: mantiene la posición (freno) ---
    if (estado_ == Estado::PAUSA) { decaer_(out, dt); return; }

    // --- referencia de la trayectoria ---
    float ref[N_JOINTS], vref[N_JOINTS];
    muestrea_(s_, ref, vref);
    float errMax = 0;
    for (int j = 0; j < N_JOINTS; j++) errMax = fmaxf(errMax, fabsf(ref[j] - in.theta[j]));

    // avance del tiempo de la trayectoria: rampa de salida/llegada y freno si alguna articulación se retrasa
    float restante = dir_ > 0 ? (n_ - 1 - s_) : s_;             // muestras que faltan
    float tRest = restante * dtTraj_;
    float rampaIni = fminf(1.0f, (tMov_ + 0.05f) / T_RAMPA_S);
    float rampaFin = fminf(1.0f, (tRest + 0.05f) / T_RAMPA_S);
    float freno = errMax <= ERR_RALENTIZA_DEG ? 1.0f : errMax >= ERR_PARA_DEG ? 0.0f : (ERR_PARA_DEG - errMax) / (ERR_PARA_DEG - ERR_RALENTIZA_DEG);
    float k = fminf(rampaIni, rampaFin) * freno * escala_;
    rampa_ = k;
    s_ += dir_ * k * dt / dtTraj_;
    tMov_ += dt;
    bool llego = (dir_ > 0 && s_ >= n_ - 1) || (dir_ < 0 && s_ <= 0);
    if (llego) s_ = dir_ > 0 ? (float)(n_ - 1) : 0.0f;
    if (tMov_ > durNominal_ / escala_ * T_MAX_FACTOR + 3.0f) { falla_(Fallo::TIMEOUT); decaer_(out, dt); return; }

    // --- lazo por articulación ---
    for (int j = 0; j < N_JOINTS; j++) {
      float e = ref[j] - in.theta[j];
      float vff = dir_ * k * vref[j];                           // deg/s (la trayectoria viene en el sentido «desplegar»)
      float u = vff / VEL_MAX_DEG_S[j];
      integ_[j] += KI[j] * e * dt;
      integ_[j] = fmaxf(-I_ANTIWINDUP, fminf(I_ANTIWINDUP, integ_[j]));
      u += KP[j] * e + integ_[j];
      // zona muerta del motor: solo si hay error apreciable que corregir
      if (fabsf(e) > 0.3f && fabsf(u) < PWM_ZONA_MUERTA) u = copysignf(PWM_ZONA_MUERTA, e);
      if (fabsf(e) <= 0.3f && fabsf(vff) < 0.5f) u = 0;
      // limitación de corriente: reduce el PWM de forma proporcional entre umbral blando y duro
      float I = fabsf(in.corriente[j]); if (I > pico_[j]) pico_[j] = I;
      if (I > I_BLANDA_A[j]) u *= fmaxf(0.0f, 1.0f - (I - I_BLANDA_A[j]) / (I_DURA_A[j] - I_BLANDA_A[j]));
      u = fmaxf(-PWM_MAX, fminf(PWM_MAX, u));
      // rampa de PWM (arranque suave)
      float du = PWM_SLEW_POR_S * dt;
      u = fmaxf(pwmPrev_[j] - du, fminf(pwmPrev_[j] + du, u));
      out.pwm[j] = u; pwmPrev_[j] = u;

      // --- supervisión ---
      if (I > I_DURA_A[j]) { ocT_[j] += dt * 1000; if (ocT_[j] > T_SOBRECORRIENTE_MS) { falla_(Fallo::SOBRECORRIENTE); break; } } else ocT_[j] = 0;
      if (fabsf(e) > ERR_FALLO_DEG) { errT_[j] += dt * 1000; if (errT_[j] > T_ERR_FALLO_MS) { falla_(Fallo::SEGUIMIENTO); break; } } else errT_[j] = 0;
      if (fabsf(u) > PWM_ATASCO) {
        sinMov_[j] += dt * 1000; if (fabsf(in.theta[j] - refAnt_[j]) > MOV_MIN_ATASCO_DEG) { sinMov_[j] = 0; refAnt_[j] = in.theta[j]; }
        if (sinMov_[j] > T_ATASCO_MS) { falla_(Fallo::ATASCO); break; }
      } else { sinMov_[j] = 0; refAnt_[j] = in.theta[j]; }
    }
    if (estado_ == Estado::FALLO) { for (int j = 0; j < N_JOINTS; j++) out.pwm[j] = 0; return; }

    // --- fin del movimiento: se da por terminado cuando TODAS están dentro de 1° ---
    if (llego) {
      float fin[N_JOINTS], v0[N_JOINTS]; muestrea_(s_, fin, v0);
      bool ok = true; for (int j = 0; j < N_JOINTS; j++) if (fabsf(fin[j] - in.theta[j]) > 1.0f) ok = false;
      if (ok) { estado_ = dir_ > 0 ? Estado::DESPLEGADO : Estado::REPOSO; for (int j = 0; j < N_JOINTS; j++) { out.pwm[j] = 0; pwmPrev_[j] = 0; } }
    }
  }

 private:
  const int16_t (*traj_)[4] = nullptr; int n_ = 0; float dtTraj_ = 0.05f, durNominal_ = 14;
  Estado estado_ = Estado::REPOSO; Fallo fallo_ = Fallo::NINGUNO;
  int dir_ = 0, pedido_ = 0, pausaDir_ = 0; float s_ = 0, tMov_ = 0, rampa_ = 0; uint32_t tPrev_ = 0;
  float integ_[N_JOINTS] = {0}, pwmPrev_[N_JOINTS] = {0}, ocT_[N_JOINTS] = {0}, errT_[N_JOINTS] = {0}, sinMov_[N_JOINTS] = {0}, refAnt_[N_JOINTS] = {0}, prevTheta_[N_JOINTS] = {0};
  bool havePrev_ = false; float escala_ = 1.0f, pico_[N_JOINTS] = {0};

  void reset_() { for (int j = 0; j < N_JOINTS; j++) { integ_[j] = pwmPrev_[j] = ocT_[j] = errT_[j] = sinMov_[j] = 0; } pedido_ = 0; dir_ = 0; s_ = 0; havePrev_ = false; }
  void falla_(Fallo f) { if (estado_ == Estado::FALLO) return; fallo_ = f; estado_ = Estado::FALLO; pedido_ = 0; }
  void decaer_(Salidas& out, float dt) {   // freno: el PWM baja a 0 con rampa (los reductores de tornillo sin fin se autobloquean)
    for (int j = 0; j < N_JOINTS; j++) { float du = PWM_SLEW_POR_S * 2 * dt; float p = pwmPrev_[j]; p = p > 0 ? fmaxf(0.0f, p - du) : fminf(0.0f, p + du); pwmPrev_[j] = p; out.pwm[j] = p; integ_[j] = 0; }
  }
  void muestrea_(float s, float* ref, float* vref) const {
    if (s < 0) s = 0;
    if (s > n_ - 1) s = (float)(n_ - 1);
    int i = (int)s; if (i > n_ - 2) i = n_ - 2; float f = s - i;
    for (int j = 0; j < N_JOINTS; j++) {
      float a = traj_[i][j] / 100.0f, b = traj_[i + 1][j] / 100.0f;
      ref[j] = a + (b - a) * f;
      // velocidad suavizada: diferencia central de ±1 muestra
      int i0 = i > 0 ? i - 1 : 0, i1 = i + 2 < n_ ? i + 2 : n_ - 1;
      vref[j] = ((traj_[i1][j] - traj_[i0][j]) / 100.0f) / ((i1 - i0) * dtTraj_);
    }
  }
  bool cercaDe_(const float* th, float s) const {
    float ref[N_JOINTS], v[N_JOINTS]; muestrea_(s, ref, v);
    for (int j = 0; j < N_JOINTS; j++) if (fabsf(ref[j] - th[j]) > TOL_POSE_INICIAL_DEG) return false;
    return true;
  }
};

}  // namespace sop
