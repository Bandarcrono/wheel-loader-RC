# Evasión frontal a 70 cm — giro por la derecha (dos lecturas seguidas; si al parar ya no hay nada, sigue la ruta)

Versión de prueba para NUCLEO-F446RE y obstáculos estacionarios de aproximadamente **20 × 20 cm**, alineados con el tramo. Utiliza exclusivamente **Trig A3/PB0 y Echo D9/PC7**. Los sensores laterales no se disparan.

## Comportamiento

1. En `go` hacia adelante, `goto` o `auto`, **dos lecturas frontales seguidas ≤ 70 cm** inician la evasión; una lectura suelta se ignora. No añade evasión a los comandos manuales, `turn`, reversa ni la prueba de PWM `u`.
2. Quita la potencia de los motores, limpia sus PID y espera a que ambos encoders indiquen menos de 3 RPM durante cinco ciclos. Es una parada por rueda libre; la distancia de detención depende del vehículo.
3. Si ya detenido no hay nada a 70 cm o menos (se movió o era un eco suelto), sigue la ruta sin desviarse. Si el obstáculo sigue ahí, calcula un desvío por la **derecha**. Verifica la huella estimada del chasis contra una caja estimada, con margen, y que alcance a regresar antes del punto objetivo. Si no cabe, permanece detenido.
4. Recorre dos arcos para desplazarse a la derecha, un tramo paralelo y otros dos arcos para regresar a la línea original. Velocidad de evasión: **máximo 0.15 m/s**; desplazamiento lateral: **0.55 m**; radio previsto: **0.55 m**. Respeta el límite existente de dirección de 20°.
5. Retoma el destino y el tramo originales. En `auto` conserva el índice del punto; en `go` conserva el destino espacial, por lo que la distancia extra del desvío no acorta el avance pedido.

La trayectoria se sigue con odometría y un punto adelantado de 0.15 m. No depende de tiempos fijos para decidir cuánto girar. El estado de telemetría **8** corresponde a evasión, incluidas su preparación y una eventual parada retenida.

## Alcance de esta prueba

El sensor frontal **no mide el ancho ni la profundidad**, no comprueba los lados y no ve detrás del vehículo. Los 20 × 20 cm son datos suministrados al programa, no dimensiones detectadas. El corredor derecho debe estar despejado y la caja debe ser compatible con este modelo. No es navegación general entre obstáculos desconocidos.

`999` significa **sin eco utilizable**. Puede significar espacio sin retorno, un material que no refleja bien o un sensor desconectado; no demuestra que el camino esté libre. Tras detectar un obstáculo, el programa exige una medida utilizable para iniciar el desvío. Durante el desvío puede haber `999` porque el sensor ya apunta fuera de la caja: se sigue la trayectoria calculada. Por ello, una desconexión en movimiento no se distingue de ausencia de retorno y no queda cubierta como parada automática.

El sensor se consulta cada **60 ms**, y el control cada 10 ms. La primera lectura bajo el umbral puede ser menor que 70 cm; no se garantiza iniciar exactamente a esa distancia ni mantener 70 cm de separación durante todo el rodeo.

La geometría utiliza la posición estimada por los módulos existentes. No se modificó el controlador de orientación. El simulador no reproduce derrape, errores de odometría, campo acústico, latencia del servo ni la electrónica real.

## Parámetros que deben medirse

En `Inc/config.h`, todas las distancias del chasis se refieren al centro del eje trasero, que es el origen del modelo de odometría:

| Parámetro | Valor inicial | Significado |
|---|---:|---|
| `AVOID_OBSTACLE_WIDTH_M` | 0.20 m | Ancho supuesto del obstáculo. |
| `AVOID_OBSTACLE_DEPTH_M` | 0.20 m | Profundidad supuesta del obstáculo. |
| `AVOID_SENSOR_FORWARD_M` | 0.185 m | Distancia longitudinal del eje trasero al sensor, supuesto centrado. **Medir**. |
| `AVOID_BODY_FRONT_M` | 0.28 m | Saliente frontal total desde el eje trasero, incluyendo pala si sobresale. **Medir**. |
| `AVOID_BODY_REAR_M` | 0.10 m | Saliente hacia atrás desde el eje trasero. **Medir**. |
| `AVOID_BODY_HALF_WIDTH_M` | 0.13 m | Mitad del ancho exterior máximo, incluyendo ruedas/pala. **Medir**. |
| `AVOID_CLEARANCE_M` | 0.06 m | Margen geométrico adicional. |
| `AVOID_TRACK_ALLOWANCE_M` | 0.03 m | Margen adicional previsto para error de seguimiento. |
| `AVOID_OFFSET_M` | 0.55 m | Separación hacia la derecha respecto a la línea original. |
| `AVOID_RADIUS_M` | 0.55 m | Radio de los arcos. Debe superar la distancia entre ejes dividida entre tan(20°). |
| `AVOID_SPEED_MPS` | 0.15 m/s | Tope de velocidad durante la evasión. |
| `OBST_STOP_CM` | 70 cm | Distancia para iniciar la parada previa al desvío. |
| `AVOID_EMERGENCY_CM` | 35 cm | Nueva lectura cercana durante la evasión: parada retenida. |

Para cubrir que el eco toque una esquina de la caja, el plan reserva conservadoramente todo el ancho indicado a cada lado del punto de impacto estimado. Las estimaciones de chasis no son medidas del vehículo real. No reduzcas los márgenes para forzar que un plan que no cabe sea aceptado; corrige primero las dimensiones y verifica espacio, radio y distancia de detección.

En la simulación nominal el regreso ocupa aproximadamente **2.2 m hacia adelante desde donde termina la parada inicial**. Si falta espacio antes del próximo punto, se detiene. También rechaza un inicio demasiado desviado de la línea (>10 cm) o del rumbo (>8°). Un obstáculo junto a una esquina del recorrido puede requerir otra estrategia.

## Primera prueba en el vehículo

1. Abrir esta carpeta completa en VS Code. No mezclar el nuevo `nav.c` con un proyecto que no compile `Src/avoidance.c`.
2. Medir y corregir los parámetros del chasis/sensor indicados arriba. Compilar el proyecto y cargar el firmware mediante el procedimiento habitual.
3. Con motores detenidos, enviar `us`. Debe mostrar `front` y `Trig=A3 Echo=D9`. Comparar las lecturas a 100, 70 y 40 cm con una cinta; acercar un objeto al sensor conectado a A3/D9 debe cambiar `front`.
4. Preparar un tramo recto de 5 m con la caja de 20 × 20 cm aproximadamente a 2 m del origen. Dejar despejado el corredor de la derecha y el espacio de regreso. Confirmar primero que un giro a la derecha corresponde al giro físico correcto.
5. Enviar, uno por línea, `speed 25`, `zero`, `go 5`. Esto usa 0.15 m/s también en el tramo normal. `go` tiene la espera inicial de dos segundos existente.
6. Observar la secuencia `avoid: ... stopping`, `avoid: RIGHT` y `back on original segment`. Se puede cancelar en cualquier momento con `s`.
7. Si aparece `avoid HOLD`, queda detenido: leer la causa, enviar `s` e inspeccionar antes de una nueva orden. Una vez en `HOLD` no se libera solo. Antes de empezar el desvío, en cambio, si el obstáculo desaparece el carro sigue la ruta.

No usar `auto` como primera prueba: conserva la ruta larga del proyecto original. Primero comprobar el desvío corto.

## Archivos cambiados

- `Src/ultrasonic.c`: único sensor frontal A3/D9, muestreo cada 60 ms, timeout y control de orden de flancos.
- `Src/avoidance.c`: planificación, comprobación geométrica, seguimiento y paradas de la evasión.
- `Src/nav.c`: activación a 70 cm, conservación del tramo/destino y regreso a navegación.
- `Src/main.c`: potencia cero y reinicio de PID durante parada previa o `HOLD`.
- `Inc/config.h`, `Inc/robot.h`, `CMakeLists.txt`: parámetros e integración.
- `test/`: pruebas de regresión, sensor con registros simulados e integración de evasión.

El resto del código de motores, PID, encoders, orientación, servo, radio y la tabla de ruta conserva su contenido. `README.md` es la documentación general del carro; para sensores y obstáculos prevalece este documento.

## Compilación y pruebas reproducibles

Compilación de firmware, con ARM GCC y CMake instalados:

```sh
cmake -S . -B build/Evasion -G "Unix Makefiles" -DCMAKE_BUILD_TYPE=Debug
cmake --build build/Evasion -j 2
```

La rama conserva archivos de compilaciones anteriores en `build/Debug`. Para esta versión usa una carpeta nueva como `build/Evasion`; no cargues un `.bin` anterior sin recompilar.

También se mantienen los presets de VS Code/Ninja existentes. El resultado de la compilación incluye `.elf`, `.bin` y `.hex`. No se programa la placa automáticamente.

Pruebas en PC, con Python 3 y GCC:

```sh
python3 test/run_tests.py
```

Incluyen comprobaciones de comportamiento indefinido, navegación previa, umbral exacto, continuidad de `go/goto/auto`, orientación de 90°, velocidad menor, falta de espacio, sensor sin eco antes de partir, otro obstáculo cercano y cancelación. El simulador de evasión usa los PID actuales (8, 7, 0.2), motores de primer orden y encoders cuantizados. La prueba histórica conserva sus ganancias de ensayo anteriores.

**Resultado de esta versión:** compilación ARM sin advertencias; pruebas de PC aprobadas. No se ejecutó en la placa ni en el vehículo. La traza, figura y registro de la validación están en `validation/`.
