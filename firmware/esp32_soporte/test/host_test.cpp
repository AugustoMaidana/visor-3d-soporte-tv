// Prueba en el PC del núcleo de control con una planta simulada (motor + reductor + fricción + carga).
// Compilar y ejecutar:  g++ -std=c++17 -O2 -I.. host_test.cpp -o host_test && ./host_test
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include "control_core.h"
#include "trayectoria.h"
using namespace sop;

struct Planta {
  float th[N_JOINTS]; float vmaxK[N_JOINTS]; float bloqueo[N_JOINTS]; float iExtra[N_JOINTS]; float cierre;
  void reinicia(bool inicio) { for (int j = 0; j < N_JOINTS; j++) { th[j] = (inicio ? TRAJ_CDEG[0][j] : TRAJ_CDEG[TRAJ_N - 1][j]) / 100.0f; vmaxK[j] = 1; bloqueo[j] = 0; iExtra[j] = 0; } }
  void paso(const Salidas& o, float dt, Entradas& in) {
    for (int j = 0; j < N_JOINTS; j++) {
      float u = o.pwm[j]; float v = 0;
      if (fabsf(u) > 0.05f) v = (u - copysignf(0.05f, u)) / (1 - 0.05f) * VEL_MAX_DEG_S[j] * vmaxK[j];   // fricción estática 5 %
      if (bloqueo[j] > 0) v = 0;
      th[j] += v * dt;
      in.theta[j] = th[j]; in.encoderOk[j] = true;
      in.corriente[j] = 0.15f + 0.6f * fabsf(u) * I_BLANDA_A[j] / 1.6f + iExtra[j] + (bloqueo[j] > 0 ? fabsf(u) * I_DURA_A[j] * 1.3f : 0);
    }
  }
};

static int fallos = 0;
#define CHECK(c, msg, ...) do { if (!(c)) { printf("  ✗ FALLA: " msg "\n", ##__VA_ARGS__); fallos++; } else printf("  ✓ " msg "\n", ##__VA_ARGS__); } while (0)

struct Res { float t; float errMax; Estado est; Fallo f; };
// Ejecuta hasta que el estado final (no en movimiento) o tMax. hook(t, planta) permite inyectar averías.
template <class H> Res corre(Controlador& c, Planta& p, float tMax, H hook) {
  Entradas in; Salidas out; for (int j = 0; j < N_JOINTS; j++) out.pwm[j] = 0;
  uint32_t ms = 1000; float errMax = 0, t = 0; p.paso(out, 0.01f, in); c.actualizar(ms, in, out);
  while (t < tMax) {
    ms += DT_CONTROL_MS; t += DT_CONTROL_MS / 1000.0f;
    hook(t, p); p.paso(out, DT_CONTROL_MS / 1000.0f, in); if (p.cierre > 0) { for (int j = 0; j < N_JOINTS; j++) in.encoderOk[j] = in.encoderOk[j]; }
    c.actualizar(ms, in, out);
    Estado e = c.estado();
    if (e == Estado::DESPLEGANDO || e == Estado::REPLEGANDO) {
      float s = c.progreso() * (TRAJ_N - 1); int i = (int)s; if (i > TRAJ_N - 2) i = TRAJ_N - 2;
      for (int j = 0; j < N_JOINTS; j++) { float r = TRAJ_CDEG[i][j] / 100.0f; errMax = fmaxf(errMax, fabsf(r - p.th[j])); }
    }
    if (e == Estado::DESPLEGADO || e == Estado::REPOSO || e == Estado::FALLO) { if (t > 0.1f) break; }
  }
  return {t, errMax, c.estado(), c.fallo()};
}
static void sinHook(float, Planta&) {}

int main() {
  Controlador c; Planta p;
  const float durNominal = (TRAJ_N - 1) * TRAJ_DT_MS / 1000.0f;
  printf("Trayectoria: %d muestras, %.1f s\n", TRAJ_N, durNominal);

  printf("\n1) Desplegar y replegar sin averías\n");
  c.begin(TRAJ_CDEG, TRAJ_N, TRAJ_DT_MS); p.reinicia(true);
  c.ordenDesplegar(); Res r = corre(c, p, 40, sinHook);
  CHECK(r.est == Estado::DESPLEGADO, "llega a DESPLEGADO (estado %s, t=%.1f s)", nombreEstado(r.est), r.t);
  CHECK(r.t < durNominal + 4, "tarda %.1f s (nominal %.1f s + rampas)", r.t, durNominal);
  CHECK(r.errMax < 3.0f, "error de seguimiento máx. %.2f° (< 3°)", r.errMax);
  float eF = 0; for (int j = 0; j < N_JOINTS; j++) eF = fmaxf(eF, fabsf(p.th[j] - TRAJ_CDEG[TRAJ_N - 1][j] / 100.0f));
  CHECK(eF < 1.0f, "error final %.2f° (< 1°)", eF);
  c.ordenReplegar(); r = corre(c, p, 40, sinHook);
  CHECK(r.est == Estado::REPOSO, "vuelve a REPOSO replegando (estado %s, t=%.1f s)", nombreEstado(r.est), r.t);
  eF = 0; for (int j = 0; j < N_JOINTS; j++) eF = fmaxf(eF, fabsf(p.th[j] - TRAJ_CDEG[0][j] / 100.0f));
  CHECK(eF < 1.0f, "error al replegar %.2f° (< 1°)", eF);

  printf("\n2) Motor lento (P2 al 15 %% de velocidad: 13,5°/s < 16,8°/s que pide la trayectoria): las demás articulaciones esperan\n");
  c.begin(TRAJ_CDEG, TRAJ_N, TRAJ_DT_MS); p.reinicia(true); p.vmaxK[2] = 0.15f;
  c.ordenDesplegar(); r = corre(c, p, 60, sinHook);
  CHECK(r.est == Estado::DESPLEGADO, "llega igualmente (estado %s, t=%.1f s)", nombreEstado(r.est), r.t);
  CHECK(r.t > durNominal + 4, "el avance se frena y tarda %.1f s en vez de ~17 s", r.t);
  CHECK(r.errMax < 8.0f, "error máx. %.2f° (sincronizado por freno del avance)", r.errMax);

  printf("\n3) Pausa y reanudación\n");
  c.begin(TRAJ_CDEG, TRAJ_N, TRAJ_DT_MS); p.reinicia(true);
  c.ordenDesplegar(); bool pausado = false, reanuda = false; float prog = 0;
  r = corre(c, p, 60, [&](float t, Planta&) { if (!pausado && t > 5) { c.ordenPausa(); pausado = true; prog = c.progreso(); } if (pausado && !reanuda && t > 8) { c.ordenDesplegar(); reanuda = true; } });
  CHECK(pausado && reanuda && r.est == Estado::DESPLEGADO, "pausa a %.0f %% y reanuda hasta DESPLEGADO", prog * 100);

  printf("\n4) Obstáculo físico que bloquea P2 a los 6 s\n");
  c.begin(TRAJ_CDEG, TRAJ_N, TRAJ_DT_MS); p.reinicia(true);
  c.ordenDesplegar(); r = corre(c, p, 40, [&](float t, Planta& pl) { if (t > 6) pl.bloqueo[2] = 1; });
  CHECK(r.est == Estado::FALLO, "entra en FALLO (%s) a los %.1f s", nombreFallo(r.f), r.t);
  CHECK(r.f == Fallo::SOBRECORRIENTE || r.f == Fallo::ATASCO || r.f == Fallo::SEGUIMIENTO, "causa detectada: %s", nombreFallo(r.f));
  CHECK(r.t < 10, "se detiene en menos de 4 s tras el bloqueo (t = %.1f s)", r.t);

  printf("\n5) Sobrecorriente en P0\n");
  c.begin(TRAJ_CDEG, TRAJ_N, TRAJ_DT_MS); p.reinicia(true);
  c.ordenDesplegar(); r = corre(c, p, 40, [&](float t, Planta& pl) { if (t > 3) pl.iExtra[0] = 3.0f; });
  CHECK(r.est == Estado::FALLO && r.f == Fallo::SOBRECORRIENTE, "FALLO por %s", nombreFallo(r.f));

  printf("\n6) Encoder con salto imposible\n");
  c.begin(TRAJ_CDEG, TRAJ_N, TRAJ_DT_MS); p.reinicia(true);
  c.ordenDesplegar(); r = corre(c, p, 40, [&](float t, Planta& pl) { static bool hecho = false; if (t > 4 && !hecho) { pl.th[1] += 40; hecho = true; } });
  CHECK(r.est == Estado::FALLO && r.f == Fallo::ENCODER, "FALLO por %s", nombreFallo(r.f));

  printf("\n7) Pose inicial fuera de la trayectoria (alguien movió el soporte a mano)\n");
  c.begin(TRAJ_CDEG, TRAJ_N, TRAJ_DT_MS); p.reinicia(true); p.th[2] += 8;
  c.ordenDesplegar(); r = corre(c, p, 5, sinHook);
  CHECK(r.est == Estado::FALLO && r.f == Fallo::POSE, "se niega a arrancar: %s", nombreFallo(r.f));

  printf("\n8) Parada de emergencia a mitad del movimiento y reinicio\n");
  c.begin(TRAJ_CDEG, TRAJ_N, TRAJ_DT_MS); p.reinicia(true);
  c.ordenDesplegar(); r = corre(c, p, 40, [&](float t, Planta&) { static bool h = false; if (t > 6 && !h) { c.ordenParada(); h = true; } });
  CHECK(r.est == Estado::FALLO && r.f == Fallo::PARADA, "PARADA a los %.1f s", r.t);
  c.ordenReset(); CHECK(c.estado() == Estado::REPOSO, "tras reset vuelve a REPOSO");

  printf("\n9) Escala de velocidad 50 %% (puesta en marcha) y picos de corriente\n");
  c.begin(TRAJ_CDEG, TRAJ_N, TRAJ_DT_MS); p.reinicia(true); c.escalaVelocidad(0.5f);
  c.ordenDesplegar(); r = corre(c, p, 80, sinHook);
  CHECK(r.est == Estado::DESPLEGADO, "llega a DESPLEGADO con escala 50 %% (t=%.1f s)", r.t);
  CHECK(r.t > 2 * durNominal * 0.9f, "tarda ~el doble (%.1f s frente a 17 s)", r.t);
  CHECK(r.errMax < 3.0f, "error de seguimiento máx. %.2f°", r.errMax);
  CHECK(c.picoCorriente(0) > 0.1f && c.picoCorriente(0) < I_BLANDA_A[0], "pico de corriente P0 registrado: %.2f A (< umbral blando %.2f A)", c.picoCorriente(0), I_BLANDA_A[0]);

  printf("\n%s (%d fallos)\n", fallos ? "HAY FALLOS" : "TODO CORRECTO", fallos);
  return fallos ? 1 : 0;
}
