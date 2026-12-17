# Trayectoria con un obstáculo en X = 80 cm, Z variable

Resultados del planificador de la pestaña **5. Evitar** (visor 3D del soporte XINLEI MAP3L).

## Parámetros (fijos)
| Parámetro | Valor |
|---|---|
| Obstáculo 1 | X = 80 cm, lado 20 cm, altura 250 cm, margen 5 cm (Z variable, ver tabla) |
| 2.º obstáculo | desactivado |
| Criterio | Camino más corto |
| Pose final | Máx. elongación + TV hacia el sofá central |
| Avance mín. / tolerancia de orientación | 15 cm / 10° |
| Soporte | L1/L2/L3 = 36,5 / 33,5 / 23,5 cm; P0 en (2,2; 13,5); VESA a 98 cm |

Para reproducir: pestaña 5, cambiar solo Z y pulsar «Calcular trayectoria». El cálculo es determinista (semilla 0).

## Resultados
| Z | P3 final (X; Z) | θ TV | α | θ0 / θ1 / θ2 finales | Elongación | Central / S2 / S3 | Holgura mín. | Recorrido P3 |
|---|---|---|---|---|---|---|---|---|
| 60 | (54; 90,5) | 22,0° | 100° | 47,8 / 16,0 / -5,8 | 92,8 cm (99 %) | 10° / 9° / 41° | 5,5 cm | 125,3 cm |
| 65 | (64,0; 43,5) | 13,9° | 70° | -15,7 / 45,2 / 66,6 | 68,7 cm (73 %) | 13° / 6° / 42° | 5,1 cm | 29,8 cm |
| 70 | (64; 47,5) | 19,2° | 70° | -15,0 / 51,7 / 54,2 | 70,5 cm (75 %) | 8° / 11° / 37° | 6,3 cm | 33,1 cm |
| 75 | (84; 47,5) | 16,2° | 110° | 6,3 / 13,0 / 34,5 | 88,6 cm (95 %) | 8° / 14° / 38° | 5,4 cm | 48,9 cm |
| 80 | (88,0; 47,5) | 18,1° | 130° | 10,3 / 16,3 / 5,2 | 92,3 cm (99 %) | 5° / 17° / 35° | 8,1 cm | 56,5 cm |
| 85 | (88,0; 47,5) | 18,1° | 130° | 10,3 / 16,3 / 5,2 | 92,3 cm (99 %) | 5° / 17° / 35° | 12,9 cm | 56,5 cm |
| 90 | (88,0; 47,5) | 18,1° | 130° | 10,3 / 16,3 / 5,2 | 92,3 cm (99 %) | 5° / 17° / 35° | 17,7 cm | 56,5 cm |
| 95 | (80; 63,5) | 25,5° | 110° | 23,2 / 11,6 / 9,7 | 92,5 cm (99 %) | 0° / 22° / 31° | 7,6 cm | 57,2 cm |
| 100 | (73; 73,5) | 27,6° | 110° | 31,9 / 15,9 / -5,5 | 92,8 cm (99 %) | 0° / 22° / 31° | 5,7 cm | 59,8 cm |
| 105 | (72; 75,5) | 27,6° | 110° | 37,9 / 7,2 / -2,7 | 93,4 cm (100 %) | 0° / 22° / 31° | 8,9 cm | 60,8 cm |
| 110 | (72; 75,5) | 27,6° | 110° | 37,9 / 7,2 / -2,7 | 93,4 cm (100 %) | 0° / 22° / 31° | 13,3 cm | 60,8 cm |

- Z ≤ 70: el obstáculo está dentro de la zona libre recomendada y la elongación cae al 73–75 %.
- Z = 60 es un caso aparte: llega al 99 % rodeando el obstáculo (recorrido de 125 cm).
- Z = 80–90: pose estable, P3 en (88; 47,5); la holgura crece de 8,1 a 17,7 cm. Z = 85–90 es lo más cómodo.
- Z = 95–105: el planificador adelanta la TV y gana 0,2–1,1 cm de elongación a costa de holgura (5,7–8,9 cm).

`tabla_obstaculo_x80.csv` contiene además el giro de cada articulación, el par estático pico (N·m) por articulación y si el obstáculo cae dentro de la zona libre.
