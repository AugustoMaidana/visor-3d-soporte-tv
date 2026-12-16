// =============================================================================
// config.h · Parámetros del control de motorización del soporte XINLEI MAP3L
// Todo lo marcado «SUPUESTO» debe confirmarse con la hoja de datos / medición.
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

// ---------------- Motores (del visor: pestaña «4. Esfuerzos» → motorización) ----------------
// Velocidad máxima en la articulación con PWM = 100 % (deg/s). 1 rpm = 6 deg/s.   P1 y P3: SUPUESTO
static const float VEL_MAX_DEG_S[N_JOINTS] = {24.0f, 48.0f, 90.0f, 90.0f};
// Corriente: umbral blando (reduce PWM) y duro (falla si se mantiene) en amperios.   SUPUESTO: ajustar con el motor real
static const float I_BLANDA_A[N_JOINTS] = {1.6f, 0.9f, 0.9f, 0.6f};
static const float I_DURA_A[N_JOINTS]   = {2.5f, 1.4f, 1.4f, 1.0f};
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
