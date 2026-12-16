// =============================================================================
// config.h · Parámetros del control de motorización del soporte XINLEI MAP3L
// Lo único que hay que cambiar al comprar los motores es la tabla «DATOS DE PLACA» (ver DATOS_MOTORES.md).
// Articulaciones: 0 = P0 (anclaje, motor 180 kg·cm), 1 = P1 (codo, motor propio, SIN biela),
//                 2 = P2 (muñeca del brazo), 3 = P3 (giro de la TV, θ3 = α − 90).
// =============================================================================
#pragma once
#include <stdint.h>

#define N_JOINTS 4

// ---------------- Pines (ESP32 DevKit v1; evita los pines de arranque 0, 2, 12, 15) · CONFIRMADOS por el usuario ----------------
#define PIN_SDA 21
#define PIN_SCL 22
static const uint8_t PIN_IN1[N_JOINTS] = {25, 27, 32, 18};   // DRV8871 IN1 (avance)
static const uint8_t PIN_IN2[N_JOINTS] = {26, 14, 33, 19};   // DRV8871 IN2 (retroceso)
#define PIN_BTN_DESPLEGAR 4    // contacto seco a GND (receptor Zigbee / pulsador), INPUT_PULLUP
#define PIN_BTN_REPLEGAR  5
#define PIN_BTN_PARADA    13   // parada de emergencia: contacto NC a GND (abierto = parada)
#define PIN_LED_ESTADO    2

// ---------------- Bus I2C ----------------
#define I2C_HZ         400000
#define TCA9548A_ADDR  0x70                    // multiplexor: cada AS5600 tiene la misma dirección (0x36)
static const uint8_t TCA_CANAL[N_JOINTS]   = {0, 1, 2, 3};
static const uint8_t INA219_ADDR[N_JOINTS] = {0x40, 0x41, 0x44, 0x45};   // A0/A1 de cada INA219
#define INA219_SHUNT_OHM 0.1f                  // shunt de la placa estándar (R100)

// ---------------- Encoder AS5600 sobre el eje de SALIDA de cada articulación (CONFIRMADO por el usuario) ----------------
// theta_deg = SIGNO * (raw*360/4096 - CERO_GRADOS). El CERO se calibra con el comando serie «c» (pose replegada).
static const float ENC_SIGNO[N_JOINTS]  = {+1, +1, +1, +1};
static float       ENC_CERO_DEG[N_JOINTS] = {0, 0, 0, 0};               // se sobreescribe desde NVS tras calibrar

// ---------------- Límites mecánicos blandos de cada articulación (grados), margen sobre la trayectoria ----------------
static const float LIM_MIN_DEG[N_JOINTS] = {-20.0f, -5.0f, -15.0f, -85.0f};
static const float LIM_MAX_DEG[N_JOINTS] = { 50.0f, 35.0f, 165.0f,  35.0f};

// ---------------- DATOS DE PLACA DE LOS MOTORES (RELLENAR AL COMPRARLOS) ----------------
// Hoy hay valores PROVISIONALES (los que usa el visor). Al tener los motores: ver DATOS_MOTORES.md y sustituir SOLO esta tabla;
// velocidades y umbrales de corriente se derivan de ella. El modo banco («b» por serie) mide los valores reales y propone cifras.
//                                         P0     P1     P2     P3
static const float MOT_RPM_SALIDA[N_JOINTS]   = {4.0f,  8.0f, 15.0f, 15.0f};   // rpm en el EJE DE SALIDA a la tensión de trabajo
static const float MOT_I_NOMINAL_A[N_JOINTS]  = {1.07f, 0.6f,  0.6f,  0.4f};   // corriente nominal con carga (A)
static const float MOT_I_BLOQUEO_A[N_JOINTS]  = {6.0f,  3.0f,  3.0f,  2.0f};   // corriente con el rotor bloqueado a la tensión de trabajo (A)
#define FACTOR_VELOCIDAD 1.0f       // fracción de la velocidad de placa si la fuente da menos tensión que la nominal (p. ej. 0,8)

// ---------------- Valores derivados (no tocar: salen de la tabla anterior) ----------------
// Velocidad máxima en la articulación con PWM = 100 % (deg/s). 1 rpm = 6 deg/s.
#define VEL_J(j) (MOT_RPM_SALIDA[j] * 6.0f * FACTOR_VELOCIDAD)
static const float VEL_MAX_DEG_S[N_JOINTS] = {VEL_J(0), VEL_J(1), VEL_J(2), VEL_J(3)};
// Corriente: umbral blando = 1,5 × nominal (reduce PWM); duro = 2,3 × nominal pero nunca más del 70 % del bloqueo (falla si se mantiene).
#define I_BL(j) (1.5f * MOT_I_NOMINAL_A[j])
#define I_DU(j) ((2.3f * MOT_I_NOMINAL_A[j]) < (0.7f * MOT_I_BLOQUEO_A[j]) ? (2.3f * MOT_I_NOMINAL_A[j]) : (0.7f * MOT_I_BLOQUEO_A[j]))
static const float I_BLANDA_A[N_JOINTS] = {I_BL(0), I_BL(1), I_BL(2), I_BL(3)};
static const float I_DURA_A[N_JOINTS]   = {I_DU(0), I_DU(1), I_DU(2), I_DU(3)};
#define T_SOBRECORRIENTE_MS 400
#define PWM_MAX      0.85f          // fracción máxima de PWM (reserva de tensión)
#define PWM_ZONA_MUERTA 0.06f       // PWM mínimo para que el motor arranque (vence la fricción del reductor)
#define PWM_SLEW_POR_S  3.0f        // variación máxima de PWM por segundo (arranque suave)
#define PWM_FREQ_HZ  20000
#define PWM_BITS     10

// ---------------- Lazo de control ----------------
#define DT_CONTROL_MS 10            // 100 Hz
static const float KP[N_JOINTS] = {0.040f, 0.050f, 0.030f, 0.030f};   // PWM por grado de error
static const float KI[N_JOINTS] = {0.020f, 0.020f, 0.015f, 0.015f};   // PWM por grado·s
#define I_ANTIWINDUP   0.25f        // límite del término integral (fracción de PWM)

// ---------------- Seguridad ----------------
#define ERR_RALENTIZA_DEG   2.0f    // a partir de este error la trayectoria se frena (sincroniza las 4 articulaciones)
#define ERR_PARA_DEG        6.0f    // con este error el avance de la trayectoria se detiene
#define ERR_FALLO_DEG       10.0f   // error de seguimiento que dispara el fallo...
#define T_ERR_FALLO_MS      600     // ...si se mantiene este tiempo
#define T_ATASCO_MS         800     // PWM alto sin movimiento = atasco / obstáculo
#define PWM_ATASCO          0.25f
#define MOV_MIN_ATASCO_DEG  0.4f
#define SALTO_ENC_MAX_DEG   15.0f   // salto imposible entre dos lecturas = encoder defectuoso
#define TOL_POSE_INICIAL_DEG 4.0f   // para desplegar/replegar la pose actual debe estar en la trayectoria
#define T_RAMPA_S           1.2f    // rampa de arranque/parada del avance de la trayectoria
#define T_MAX_FACTOR        2.5f    // fallo por tiempo si tarda más de 2,5 × la duración nominal

// ---------------- Modo banco (puesta en marcha; comando «b» por serie, solo en REPOSO) ----------------
#define BANCO_PWM_PRUEBA   0.20f    // PWM de los pulsos de prueba (suave)
#define BANCO_T_PULSO_MS   700
#define BANCO_MAX_GRADOS   12.0f    // recorrido máximo permitido en cada pulso
