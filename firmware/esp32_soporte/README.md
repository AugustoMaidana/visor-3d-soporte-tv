# Firmware ESP32 · despliegue automático del soporte

Reproduce la trayectoria calculada en el visor 3D (pestaña **5. Evitar → Guardar .h**) con 4 motores independientes
(P0, P1, P2, P3; **sin biela**). `trayectoria.h` es un ejemplo real (sin obstáculo, pose final «máxima elongación + TV hacia el sofá central»).

## Archivos
| Archivo | Qué es |
|---|---|
| `control_core.h` | Lógica de control sin dependencias de Arduino (PI + prealimentación de velocidad, sincronización, protecciones, máquina de estados). |
| `config.h` | Pines, sentidos, límites, ganancias y la tabla «DATOS DE PLACA» de los motores (velocidades y corrientes se derivan de ella). |
| `DATOS_MOTORES.md` | Qué comprar, qué datos rellenar y cómo ajustar con los motores reales. |
| `esp32_soporte.ino` | Capa de hardware: AS5600 vía TCA9548A, INA219, DRV8871 (PWM), botones, comandos serie. |
| `trayectoria.h` | Trayectoria exportada desde el visor (50 ms, centésimas de grado). |
| `test/host_test.cpp` | Simulación en el PC con averías inyectadas. `g++ -std=c++17 -O2 -I.. host_test.cpp -o host_test && ./host_test` |

## Cómo funciona el despliegue
1. La referencia de cada articulación es la trayectoria interpolada; la velocidad de la trayectoria se aplica como **prealimentación** y un **PI** corrige el error.
2. El tiempo de la trayectoria **se frena si alguna articulación se retrasa** (a partir de 2° de error, se detiene a 6°): las 4 llegan juntas y el camino sigue siendo el calculado (libre de obstáculos).
3. **Replegar** reproduce la misma trayectoria al revés.
4. Antes de arrancar comprueba que la pose actual coincide con el extremo de la trayectoria (±4°). Si alguien movió el soporte a mano, se niega (`pose fuera de trayectoria`).

## Protecciones (todas llevan el PWM a 0 y frenan; los reductores de tornillo sin fin se autobloquean)
sobrecorriente (blanda: reduce PWM; dura sostenida 400 ms: fallo) · error de seguimiento > 10° durante 0,6 s · atasco (PWM alto sin movimiento 0,8 s) ·
salto imposible o pérdida del imán del AS5600 · límites mecánicos blandos · tiempo máximo (2,5 × nominal) · parada de emergencia (contacto NC) · pose inicial incorrecta.

## Resultados de la simulación (`test/host_test.cpp`)
Desplegar y replegar: 17,2 s, error máx. 1,2°, final < 0,3°. Con P2 al 15 % de velocidad el avance se frena (33,8 s) y el error queda en 4,7°.
Bloqueo de P2 → atasco detectado en < 1 s. Sobrecorriente, salto de encoder, pose inicial incorrecta y parada de emergencia → fallo correcto. 9 pruebas, 0 fallos (incluye escala de velocidad al 50 % y registro de picos de corriente).

## Motores pendientes
Los datos de los motores de P1–P3 se cargarán al comprarlos: ver **`DATOS_MOTORES.md`** (requisitos mínimos de par y velocidad, hoja a rellenar, qué cambiar en `config.h` y procedimiento con **modo banco** `b`, escala de velocidad `v` y registro de picos de corriente).

## Puesta en marcha (en este orden, SIN la TV)
1. Alimentar solo la lógica; comprobar por serie las 4 lecturas de ángulo (`th0..th3`) y que el sentido coincide con el visor (si no, `ENC_SIGNO`).
2. Con el soporte replegado, comando `c` (guarda el cero de los encoders en NVS).
3. Bajar `VEL_MAX_DEG_S` al 30 %, poner `I_BLANDA_A/I_DURA_A` justo sobre la corriente en vacío, y mover cada motor 2–3° con la orden `d` vigilando.
4. Ajustar `KP/KI` (subir KP hasta que oscile y bajar un 40 %), luego subir la velocidad y montar la TV.
5. Comandos serie: `d` desplegar · `r` replegar · `p` pausa · `s` parada · `x` reset · `c` calibrar.

## Pendiente / supuestos
- **Confirmado:** AS5600 en el eje de salida de cada articulación (rango < 360°) y pines de los DRV8871 (25/26, 27/14, 32/33, 18/19).
- Velocidades y corrientes de P1, P2 y P3 (y la capacidad de 1 N·m supuesta en el visor) son provisionales: se medirán con los motores reales (`DATOS_MOTORES.md`).
- Botones/Zigbee: se leen como contactos secos. Un receptor Zigbee o MQTT por Wi-Fi se puede añadir sobre `ordenDesplegar()/ordenReplegar()`.
- No está compilado ni probado en el ESP32 real; solo el núcleo se probó en el PC.
