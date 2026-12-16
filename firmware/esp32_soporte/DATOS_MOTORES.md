# Datos de los motores: qué buscar al comprarlos y qué cambiar después

Este documento deja todo listo para el día en que se compren los motores de P1, P2 y P3 (P0 ya está definido: 180 kg·cm). **Mientras tanto `config.h` lleva valores provisionales** y el firmware ya arranca limitado (escala de velocidad al 30 %).

## 1. Requisitos mínimos (salen del visor 3D, pestaña «4. Esfuerzos» → motorización, y de `trayectoria.h`)
Brazos 36,5 / 33,5 / 23,5 cm, soporte 3,29 kg, trayectoria de 14 s con TV hacia el sofá central.

| Articulación | Par pico necesario | Par recomendado (×2) | Velocidad pedida por la trayectoria | Velocidad mínima recomendada del motor |
|---|---|---|---|---|
| P0 anclaje | 4,73 N·m | ≈ 9,5 N·m | 0,93 rpm | ≥ 2 rpm (motor de 180 kg·cm = 17,7 N·m: sobra) |
| P1 codo | 2,31 N·m | ≈ 4,6 N·m | 0,40 rpm | ≥ 1 rpm |
| P2 muñeca | 0,88 N·m | ≈ 1,8 N·m | 2,8 rpm | ≥ 6 rpm |
| P3 giro TV | 0,09 N·m | ≈ 0,2 N·m | 1,7 rpm | ≥ 4 rpm |

Todos los pares son **en el eje de salida** (después del reductor). Los motores con tornillo sin fin suelen indicar el par de salida con rendimiento incluido; si la hoja de datos da el par del motor antes del reductor, multiplicar por la reducción y por el rendimiento (típico 30–50 % en sin fin).
Preferir reductor **autobloqueante** (tornillo sin fin): mantiene la pose sin consumir con el motor parado y justifica el freno por PWM en los fallos.

## 2. Hoja a rellenar (una por motor)
| Dato | P0 | P1 | P2 | P3 |
|---|---|---|---|---|
| Referencia / modelo | | | | |
| Tensión de trabajo (V) | | | | |
| Reducción | | | | |
| **rpm en el eje de salida** a esa tensión | | | | |
| **Par nominal de salida** (N·m) | | | | |
| **Corriente nominal** con carga (A) | | | | |
| **Corriente con el rotor bloqueado** (A) | | | | |
| Juego (backlash) del reductor (°) | | | | |
| ¿Autobloqueante? | | | | |

Comprobaciones antes de comprar:
- El **DRV8871** aguanta 3,6 A de pico y 45 V: si algún motor bloquea por encima, usar otro driver para ese motor.
- Que el eje de salida deje montar el imán del **AS5600** (diametral, 6 × 2,5 mm) a 1–3 mm del sensor.
- Que la fuente dé la corriente de **todos los motores en pico** (no se mueven a la vez al 100 %, pero conviene el 50 % de la suma).

## 3. Qué cambiar en `config.h` (solo la tabla «DATOS DE PLACA»)
```
static const float MOT_RPM_SALIDA[N_JOINTS]  = { ... };   // rpm en el eje de salida
static const float MOT_I_NOMINAL_A[N_JOINTS] = { ... };   // corriente nominal con carga (A)
static const float MOT_I_BLOQUEO_A[N_JOINTS] = { ... };   // corriente con rotor bloqueado (A)
#define FACTOR_VELOCIDAD 1.0f   // si la fuente da menos tensión que la nominal (p. ej. 0,8)
```
De ahí salen solos `VEL_MAX_DEG_S` (rpm × 6), `I_BLANDA_A` (1,5 × nominal) e `I_DURA_A` (2,3 × nominal, máximo 70 % del bloqueo).

## 4. Puesta en marcha con los motores nuevos (sin la TV)
1. Cargar el firmware; arranca con escala de velocidad al **30 %**.
2. Comprobar por serie las 4 lecturas de ángulo y mover el soporte a mano para ver que suben/bajan como en el visor (si no, `ENC_SIGNO`).
3. Pose replegada → comando **`c`** (guarda el cero de los encoders).
4. Comando **`b`** (modo banco), luego `0`, `1`, `2`, `3`: cada motor hace 3 pulsos suaves (≤ 12°) y el firmware imprime velocidad, corriente y **sugerencias** para `MOT_RPM_SALIDA` y `PWM_ZONA_MUERTA`. Si dice «SENTIDO INVERTIDO», intercambiar IN1/IN2 de ese motor. `q` sale.
5. Actualizar la tabla de `config.h` con lo medido y recompilar.
6. Desplegar con **`d`** al 30 %: al terminar imprime `PICOS de corriente` por articulación. Ajustar `MOT_I_NOMINAL_A` para que el pico quede por debajo del umbral blando con margen.
7. Subir la escala con **`v`** (30 → 60 → 100 %) repitiendo el despliegue y vigilando los picos.
8. Ajustar `KP/KI` (subir `KP` hasta que oscile y bajar un 40 %), montar la TV y repetir 6–7: con la carga real los picos suben.
9. Probar los fallos a propósito: pulsar parada de emergencia a mitad, tapar el sensor de un imán, frenar un brazo con la mano (debe saltar «atasco»).

## 5. Lo que sigue siendo provisional
`MOT_RPM_SALIDA`, `MOT_I_NOMINAL_A` y `MOT_I_BLOQUEO_A` (todos), `KP/KI`, y el pulso del modo banco (`BANCO_PWM_PRUEBA`, `BANCO_MAX_GRADOS`).
