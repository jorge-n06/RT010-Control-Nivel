# Manual Didáctico de Uso e Interpretación — Panel de Control en Tiempo Real GUNT RT 010

Este manual explica paso a paso **qué hace cada botón, deslizador, parámetro y gráfica** de la interfaz gráfica (`GuntRT010ControlPanel`) para que puedas experimentar con seguridad primero en el **simulador** y luego en la **planta física GUNT RT 010**, sin mover controles a ciegas y sabiendo interpretar cada resultado según la metodología de la tesis.

---

## 0. Cómo abrir la interfaz y regla de seguridad

En la ventana de comandos (**Command Window**) de MATLAB ejecuta:

```matlab
cd('c:\Users\USUARIO\Desktop\EPI\proyecto_control_nivel')
addpath(genpath(pwd))
app = launch_rt010_panel();
```

> [!IMPORTANT]
> **Regla de oro antes de usar la planta real:**
> 1. Cierra el software oficial **`RT0X0.exe`** antes de iniciar en modo físico. Si está abierto, MATLAB bloqueará la conexión con el estado **`BLOQUEADO: RT0X0 ABIERTO`** para evitar conflictos sobre la LabJack U12.
> 2. Practica primero todos tus cambios en **`Simulador Planta Identificada`** (opción por defecto al abrir el panel). Así puedes equivocarte, saturar la bomba o probar ganancias extremas sin derramar agua ni forzar el equipo.
> 3. Si en la planta real ves algo inesperado, presiona inmediatamente **`PARO EMERGENCIA (0 V)`**: detiene el lazo de muestreo (`Ts = 0.2 s`) y envía **`0 V`** tanto a la bomba (`AO0`) como a la válvula (`AO1`).

---

## 1. Mapa completo del panel de control

La parte izquierda reúne los **3 bloques de operación** y la derecha muestra las **7 tarjetas KPI**, las **gráficas en tiempo real**, el **tanque animado** y la **tabla inferior de historial y comparación**.

### Bloque 1 — `1. Conexion, Destino y Modo`

| Control | Opciones / Función | Qué hace exactamente |
| :--- | :--- | :--- |
| **`Planta / Destino`** | **`Simulador Planta Identificada`** *(por defecto)* | Corre el modelo no lineal de la GUNT RT 010 identificado en Fase 1 con los datos reales de Sebastián Aldana (`NRMSE = 91.65%` en validación). Arranca en equilibrio estable (`y0 = 6.0 cm`, válvula `Z = 50%`, bomba `u0 ≈ 38.4%`). |
| | **`Planta Real (GUNT RT 010)`** | Se comunica cada `0.2 s` con tu LabJack U12 (`Serial = 100071252`) mediante `u12_bridge.exe` usando la calibración medida en tu banco. |
| | **`Demo LabJack (--demo)`** | Prueba la tubería de comunicación (`u12_bridge.exe --demo`) sin accionar bomba ni válvula físicas. Útil para verificar software sin tocar el hardware. |
| **`Controlador`** | **`PID Discreto`** / **`FIS Mamdani`** / **`Proporcional P`** / **`Manual (Lazo Abierto)`** | Elige qué algoritmo decide el voltaje de la bomba (`AO0`). Si cambias de modo **con el lazo en ejecución**, el panel cambia automáticamente a la pestaña correspondiente y hace **transferencia sin saltos (*bumpless transfer*)** conservando el nivel actual de bomba `u_last` para evitar golpes bruscos de presión. |
| **`INICIAR`** | Botón principal | Arranca el lazo cerrado cada `Ts = 0.2 s` (5 Hz). |
| **`PARO EMERGENCIA (0 V)`** | Botón rojo de parada | Detiene el temporizador y manda `ZERO` (`AO0 = 0 V`, `AO1 = 0 V`) de inmediato. |
| **`Guardar .dat/.mat`** | Exportación de ensayo | Guarda la corrida actual en `data/raw/gunt_rt0x0/panel_<modo>_<fecha>.dat` (mismo formato tabulador + coma decimal que los ensayos de Sebastián) y en `.mat` listo para análisis en MATLAB. |
| **`Limpiar Graficas`** | Reinicio visual | Borra el trazado dibujado en pantalla y reinicia `ITAE / ||u||_L2`, **conservando intacta** la tabla inferior de comparación histórica (usa **`Limpiar Tabla`** cuando quieras vaciar comparaciones previas). |

---

### Bloque 2 — `2. Consigna R, Perturbacion Z y Manual`

Aquí manipulas **qué quieres que haga el tanque** y **qué tan difícil se lo pones al controlador**:

1. **`Setpoint R [cm]`** (`0` a `20 cm`, valor inicial `10.00 cm`, botones rápidos **`6 cm`**, **`9 cm`**, **`12 cm`**, **`15 cm`**)
   - Es el **nivel de agua deseado** (*referencia*).
   - Si subes `R` de `6 cm` a `12 cm`, le pides al controlador que llene más el tanque (evaluando **seguimiento de referencia**).
   - Si bajas `R`, la bomba reduce su potencia (o se apaga si el error es grande) para que el tanque drene por la válvula hasta alcanzar la nueva referencia.

2. **`Valvula Z [%]`** (`0` a `100%`, valor inicial `50.0%`, botones rápidos **`0%`**, **`30%`**, **`50%`**, **`75%`**, **`100%`**)
   - Controla la **válvula solenoide proporcional de drenaje (`AO1`)** (`0–100%` equivale a `0–5 V`).
   - En términos de teoría de control, **`Z` NO es controlada automáticamente por el PID ni por el FIS**: actúa como la **perturbación de carga del sistema**.
   - **Comportamiento físico medido en tu equipo:** la válvula empieza a dejar pasar agua alrededor de **`10%` (`0.505 V`)**.
   - Si subes `Z` (por ejemplo de `50%` a `75%`), abres más el desagüe: sale más agua, el nivel tiende a caer y obligas al controlador a aumentar la bomba para recuperar el `Setpoint R`.
   - Si pones `Z = 0%` (válvula cerrada), el agua no tiene por dónde salir; recuerda que el tanque no se vacía solo mientras `Z = 0%`.

3. **`Bomba Man [%]`** (`0` a `100%`, actúa sobre `AO0`)
   - **Solo mueve la bomba cuando `Controlador` está en `Manual (Lazo Abierto)`**.
   - Cuando estás en **`PID Discreto`**, **`FIS Mamdani`** o **`Proporcional P`**, es el **algoritmo automático** quien calcula `Bomba U` cada `0.2 s`, por lo que mover `Bomba Man` en esos modos no gobierna la bomba física.
   - **Comportamiento físico medido en tu equipo:** la bomba centrífuga empieza a vencer la columna estática de agua alrededor de **`35%` (`1.771 V`)** (con una zona muerta hidráulica modelada cerca de `27.4%` en el simulador). Por debajo de ese umbral el motor recibe voltaje sin alcanzar a subir agua al tanque. Además, en los lazos automáticos **`PID Discreto`** y **`FIS Mamdani`** se aplica una tasa máxima de cambio (*slew rate*) de **`25 %/s`** (`5%` máximo por cada muestra de `0.2 s`) para proteger la bomba contra saltos bruscos.

4. **Controles inferiores del Bloque 2:**
   - **`Drenar (U=0%, Z=100%)`**: atajo rápido para vaciar el tanque de forma segura; cambia automáticamente el modo a **`Manual (Lazo Abierto)`**, apaga la bomba (`0%`) y abre la válvula al máximo (`100%`).
   - **`Ventana 180s`**: cuando está activado, las gráficas se desplazan mostrando siempre los últimos `180 s` (ideal para sesiones largas); desactivado muestra toda la sesión desde `t = 0`.
   - **`Ruido Sim`**: añade ruido de medición realista (`±0.0465 cm`) cuando usas el **`Simulador Planta Identificada`** para comprobar cómo filtran `PID` y `FIS`. No afecta a la planta real (la planta real ya tiene su propio ruido físico de sensor).

---

## 2. Qué hace cada controlador y qué ocurre si mueves sus parámetros en vivo (Bloque 3)

En la pestaña **`3. Parametros del Controlador (En Vivo)`**, cualquier número o selector que modifiques se aplica **al instante en el siguiente paso de muestreo (`0.2 s`)**, sin tener que detener la corrida. Además, al pulsar cualquier **botón preset** (`Cargar PID-PSO Optimo`, `Cargar PID Base`, `Cargar FIS-PSO Optimo`, `Cargar FIS Nominal`, `Kc = 10 (Sebastian)` o `Kc = 15 (Sebastian)`), el panel **activa automáticamente ese modo controlador** (con transferencia sin saltos si el lazo está corriendo) y abre un nuevo registro en la tabla comparadora.

---

### Pestaña A: `PID` (`PID Discreto`)

La ley de control calcula cuánta bomba `U [%]` aplicar a partir del error `e = R - Y` (lo que falta para llegar al nivel deseado):

$$U = P + I + D$$

* **`Ganancia Kp`** (acción **Proporcional**): empuja la bomba proporcionalmente al tamaño del error actual (`%` de bomba por cada `cm` de error).
  * **Si subes `Kp` en vivo:** el tanque reacciona con más fuerza y sube más rápido, pero si es demasiado alto produce sobrepico (*overshoot*) y oscilaciones en el nivel y en la bomba.
  * **Si bajas `Kp`:** la respuesta se vuelve lenta y perezosa.
* **`Integral Ki [1/s]`** (acción **Integral**): suma el error acumulado en el tiempo. Como la válvula `Z` está botando agua constantemente, alguien tiene que mantener la bomba encendida aunque el error ya sea cero (`e = 0`): **ese trabajo lo hace `Ki`**.
  * **Si pones `Ki = 0`:** la bomba se queda sin memoria de carga y el nivel se estaciona **por debajo del `Setpoint`** (error permanente).
  * **Si subes mucho `Ki`:** corrige muy rápido el error estacionario, pero vuelve lento el asentamiento, genera sobreimpulso (*overshoot*) y puede causar oscilación lenta.
* **`Derivativa Kd [s]`** (acción **Derivativa**): mira **qué tan rápido está cambiando el error**. Actúa como un freno anticipado cuando el agua sube demasiado rápido hacia `R`.
  * **Si subes `Kd` con equilibrio:** amortigua oscilaciones y reduce el sobrepico.
  * **Si subes demasiado `Kd` (o con `Tf` muy pequeño):** amplifica el ruido del sensor de presión y verás la curva roja de la bomba vibrar nerviosamente sin mejorar el nivel.
* **`Filtro Tf [s]`**: filtro paso-bajo de primer orden sobre la parte derivativa (`D_k = (Tf/(Tf+Ts))*D_{k-1} + (Kd/(Tf+Ts))*(e_k - e_{k-1})` en forma discreta).
  * **Si subes `Tf`:** suaviza mucho el ruido en la bomba (señal `U` más limpia), pero hace que la acción derivativa actúe con más retardo.
  * **Si bajas mucho `Tf`:** la derivativa reacciona instantáneamente, pero pasa más ruido del sensor a la bomba.
* **`Anti-Windup`**: qué hace el integrador cuando la bomba llega a su tope físico (`0%` o `100%`):
  * **`backcalc`** *(recomendado / por defecto)*: retroalimenta la diferencia entre la bomba deseada y la saturada para descargar el integrador suavemente y evitar sobreimpulsos gigantes al recuperar el control.
  * **`clamping`**: congela el acumulador integral mientras la bomba está pegada al `0%` o al `100%`.
  * **`none`**: sin protección. Si haces un cambio grande de `Setpoint` que sature la bomba al `100%`, el integrador sigue acumulando error y, aunque el agua ya haya llegado a `R`, la bomba sigue pegada al `100%` provocando un gran sobrepico (**windup**). Ideal para ver didácticamente qué ocurre sin anti-windup.

**Botones rápidos de la pestaña `PID`:**

* **`Cargar PID-PSO Optimo`**: carga las ganancias congeladas tras optimizar con **PSO en Fase 2** (`30` corridas independientes, mejor costo nominal `J = 0.67409`, `ts = 5.0 s`, `Mp = 0.00%`, `ess = 4.65e-7 cm` en escalón `6 -> 11 cm`):
  * `Kp = 19.1601`, `Ki = 0.4016`, `Kd = 0.1812`, `Tf = 1.6079`, `Anti-Windup = backcalc`.
* **`Cargar PID Base`**: carga un punto de partida conservador previo a la optimización por PSO:
  * `Kp = 8.0`, `Ki = 0.25`, `Kd = 2.0`, `Tf = 0.4`, `Anti-Windup = backcalc`. Útil para ver la mejora enorme que logró el algoritmo PSO respecto a un ajuste manual clásico.

---

### Pestaña B: `FIS Mamdani` (Controlador Difuso Mamdani)

#### Cómo funciona internamente el controlador difuso (sin cajas negras)

En vez de multiplicar el error por números fijos como el PID, el **FIS Mamdani** toma decisiones lingüísticas en 3 pasos cada `0.2 s`:

1. **Normaliza dos entradas** al rango `[-1, +1]`:
   * Error normalizado: $e_n = \mathrm{clip}(G_e \cdot e,\,-1,\,1)$
   * Velocidad del error filtrada normalizada: $de_n = \mathrm{clip}(G_{de} \cdot de_f,\,-1,\,1)$ (usando el mismo filtro `Tf` del PID para garantizar equivalencia justa).
2. **Evalúa `7 × 7 = 49` reglas lingüísticas (tabla de MacVicar-Whelan)** con etiquetas desde **Negativo Grande (`NG`)**, **Negativo Mediano (`NM`)**, **Negativo Pequeño (`NP`)**, **Cero (`Z`)**, hasta **Positivo Pequeño (`PP`)**, **Positivo Mediano (`PM`)**, **Positivo Grande (`PG`)**, usando implicación `min`, agregación `max` y defuzzificación por **centroide** (`centroid`).
   * *Ejemplo intuitivo:* si el error es **`PG`** (*falta mucha agua*) y el error casi no cambia (**`Z`**), la regla ordena **subir la bomba fuerte (`PG`)**. Si falta poca agua (**`PP`**) pero ya está subiendo rapidísimo (**`NG`**), la regla ordena **frenar (`NP` o `Z`)** para no pasarse.
3. **Aplica incremento sobre la bomba anterior (*PI-fuzzy incremental*):**
   $$v_k = u_{k-1} + G_u \cdot \Delta u_n \cdot T_s$$
   Este detalle es clave: como **suma incrementos** sobre `u_{k-1}`, el FIS tiene un **integrador interno natural con anti-windup implícito** (cuando la bomba topa en `100%` o `0%`, `u_{k-1}` queda recortado al límite físico), logrando **`ess = 0.00 cm`** aunque la válvula `Z` cambie.

#### Qué hace cada parámetro del `FIS Mamdani` al moverlo en vivo

* **`Escala Error Ge`**: define qué tan grande tiene que ser el error real (en `cm`) para que el FIS lo considere `"Grande"` (`±1`).
  * **Si subes `Ge`:** errores pequeños ya disparan reglas de acción `"Grande"`, haciendo el lazo más agresivo y rápido, con riesgo de sobrepico si te excedes.
  * **Si bajas `Ge`:** se vuelve más suave y conservador cerca del `Setpoint`.
* **`Escala dError Gde`**: sensibilidad a la velocidad con que cambia el error (`cm/s`).
  * **Si subes `Gde`:** detecta antes que el agua viene subiendo rápido y frena con más fuerza (más amortiguamiento). Si es excesivo, vuelve lento el acercamiento o amplifica algo de vibración en `U`.
* **`Ganancia Salida Gu`**: velocidad máxima (en `%/s`) a la que el FIS cambia la bomba en cada paso.
  * **Si subes `Gu`:** la bomba acelera y reacciona mucho más rápido (siempre protegida por el límite físico de `25 %/s`), aunque valores extremos pueden hacer oscilar el nivel.
  * **Si bajas `Gu`:** el tanque responde más lento pero más suave.
* **`Filtro Tf [s]`**: exactamente el mismo filtro derivativo que en el PID, aplicado sobre `de` antes de entrar a `Gde`.
* **`Base de Membresias`**: **¡esta es la diferencia clave entre Fase 1 y Fase 2!**

| Comparación directa | `FIS Nominal (Fase 1)` | `FIS-PSO Optimo (Fase 2)` |
| :--- | :--- | :--- |
| **Qué es** | Diseño experto inicial **antes** de optimizar por computador. | Diseño final **optimizado por PSO** (12 parámetros ajustados juntos en Fase 2). |
| **Forma de los triángulos/trapecios** | Simétricos y espaciados uniformemente a tercios: **`[0.3333, 0.6667, 1.0000]`** (`1/3, 2/3, 1.0`). | Puntos de quiebre asimétricos ajustados por PSO específicamente para la dinámica no lineal del tanque:<br>• `e`: `[0.4238, 0.8319, 0.9293]`<br>• `de`: `[0.3289, 0.7336, 0.9042]`<br>• `du`: `[0.4235, 0.7162, 0.9580]` |
| **Ganancias de su botón preset** | **`Cargar FIS Nominal`**: `Ge = 0.1667` (`1/6`), `Gde = 0.6667` (`1/1.5`), `Gu = 12.0`, `Tf = 0.4000`. | **`Cargar FIS-PSO Optimo`**: `Ge = 0.2428`, `Gde = 0.5325`, `Gu = 48.2148`, `Tf = 0.2000`. |
| **Desempeño nominal Fase 2 (`6->11 cm`)** | Controlador conservador de línea base (lento en comparación con PSO). | `J = 0.68939`, `ts = 5.4 s`, `Mp = 0.00%`, `ess = 0.00 cm`, variación de control `TV_u = 111.77`, `Sat = 0.00%`. |

> [!TIP]
> **¿Por qué existe un botón para cambiar entre `FIS Nominal` y `FIS-PSO Optimo`?**
> En la sustentación te pueden preguntar si el algoritmo PSO realmente sirvió de algo. Cargar primero **`FIS Nominal`** y luego pulsar **`FIS-PSO Optimo`** te permite demostrar **en vivo** la diferencia de velocidad de establecimiento sin perder cero sobrepico (`Mp = 0%`) ni error en estado estable (`ess = 0 cm`).

---

### Pestaña C: `P` (`Proporcional P`)

La pestaña `P` implementa el controlador puramente proporcional usado como referencia histórica del montaje original:

$$U = \mathrm{clip}\big(K_c \cdot (R - Y),\ 0,\ 100\big)$$

* **¿Qué significa `Proporcional P` únicamente?** Que **no tiene acción integral (`Ki = 0`) ni derivativa (`Kd = 0`)**. Solo multiplica el error actual por `Kc`.
* **¿Qué son `Kc = 10 (Sebastian)` y `Kc = 15 (Sebastian)`?**
  * Son exactamente las dos ganancias proporcionales que utilizó **Sebastián Aldana** en los ensayos reales del **`25-08-2026`** (por ejemplo, `z50_1..3` y `w9_1..3` usaron **`Kc = 10`**, mientras que `z50_1 (kp15)`, `w9_1 (kp15)` y el archivo de validación `Datos_Validacion_Kc15_RRandom_ZRandom.dat` usaron **`Kc = 15`**).
  * Están ahí para que puedas **reproducir en vivo los ensayos de Fase 1** y contrastar un controlador `P` clásico frente a `PID-PSO` y `FIS-PSO`.
* **Efecto físico importantísimo que observarás:** como la válvula `Z` está abierta drenando agua, el tanque necesita alrededor de `38%` a `46%` de bomba para mantener el nivel quieto. Pero en un controlador `P` puro, la única forma de que `U` valga ~`42%` es que exista un error positivo permanente:
  $$e_{ss} = R - Y \approx \frac{U_{eq}}{K_c}$$
  Por ejemplo, con `Kc = 15`, si el equilibrio exige ~`42%` de bomba, **el nivel nunca alcanzará `10 cm`**: se quedará estancado unos **`2.8 cm` por debajo (`~7.2 cm`)**; y con `Kc = 10`, el error permanente será todavía mayor (~`4.2 cm` abajo). En cuanto cambies a **`PID Discreto`** o **`FIS Mamdani`**, ese error desaparecerá por completo (`ess -> 0 cm`).

---

### Modo `Manual (Lazo Abierto)`

Desactiva toda corrección automática. Tú mandas directamente el porcentaje de bomba desde el deslizador **`Bomba Man [%]`** y la válvula desde **`Valvula Z [%]`**. Se usa para pruebas de escalón en lazo abierto, calibración o drenaje manual.

---

> [!WARNING]
> **Regla metodológica para pruebas oficiales de tesis (Protocolo de Equivalencia):**
> Mover `Kp`, `Ki`, `Kd`, `Ge`, `Gde` o `Gu` a mano en vivo es excelente para **aprender y explorar** cómo responde la planta.
> Sin embargo, cuando vayas a grabar corridas experimentales para la **comparación estadística entre `PID-PSO` y `FIS-PSO`**, **NO modifiques a mano las ganancias**: usa únicamente los botones congelados **`Cargar PID-PSO Optimo`** y **`Cargar FIS-PSO Optimo`** para garantizar igualdad de condiciones (*fair comparison*).

---

## 3. Cómo interpretar los datos, tarjetas KPI, gráficas y el comparador de estabilización

### A. Las 7 tarjetas KPI superiores

1. **`Nivel Y (AI0)`**: muestra el nivel calibrado en `cm` (`h_cm = 8.140483 * V_AI0 - 5.634608`, `R2 = 0.999959`, `RMSE = 0.0343 cm`) y debajo el voltaje crudo del sensor en `V`.
   * *¿Por qué a veces marca negativo con el tanque vacío?* Porque el `0 cm` calibrado corresponde a `0.6922 V`, mientras que con el tanque totalmente seco el sensor marca cerca de `~0.545 V` (`~ -1.20 cm`). En cuanto echas agua por encima del nivel cero, marca positivamente en `cm`.
2. **`Error (R - Y)`**: cuánto te falta para llegar al `Setpoint`.
   * **Positivo (`+`):** el agua está **por debajo** de `R` (el controlador debe subir la bomba).
   * **Negativo (`-`):** el agua se pasó **por encima** de `R` (*sobrepico / overshoot*, el controlador debe bajar la bomba).
   * **Cerca de `0.00 cm`:** estás en objetivo.
3. **`Bomba U (AO0)`**: porcentaje actual enviado a la bomba (`0%` = `0 V`, `100%` = `5 V`). Recuerda que físicamente empieza a impulsar agua desde `~35%`.
4. **`Valvula Z (AO1)`**: porcentaje actual de apertura de la válvula solenoide (`0%` = cerrada, `100%` = totalmente abierta; físicamente empieza a abrir desde `~10%`).
5. **`Estabilizacion ts`**: cronómetro inteligente en vivo que mide cuánto demora el ajuste actual en estabilizarse dentro de la banda `±2%` (sostenida durante `2.0 s` continuos):
   * **`Mid: X.X s...`** *(ámbar)*: tiempo transcurrido desde el último cambio de consigna, válvula o controlador mientras busca entrar en banda.
   * **`Conf: X.Xs (Y.Ys)`** *(ámbar)*: ya entró en la banda de tolerancia y faltan `Y.Y s` continuos para confirmar que no rebota afuera.
   * **`ts = X.X s (OK)`** *(verde)*: estabilización confirmada; `X.X s` es el instante exacto en que entró definitivamente en la banda.
   * **`No estabilizo`** *(rojo)* o **`Manual (N/A)`** *(gris)*: si detienes el lazo sin entrar en banda (como en `Proporcional P` puro por su error permanente) o si estás en modo `Manual`.
6. **`ITAE / ||u||_L2`**: dos métricas acumuladas en tiempo real desde que limpias o inicias:
   * **`ITAE`** ($\int t\,|e(t)|\,dt$): penaliza errores que persisten mucho tiempo. **Mientras más bajo, mejor y más rápido estabilizó el controlador.**
   * **`||u||_L2`** ($\sqrt{\int u(t)^2\,dt}$): mide el **esfuerzo energético acumulado de la bomba**. Dos controladores pueden tardar lo mismo en llegar a `R`, pero el que tenga menor `||u||_L2` y señal `U` más suave cuida más la bomba.
7. **`Estado del Lazo`**:
   * **`DETENIDO (0 V)`**: seguro, actuadores en cero.
   * **`EJECUTANDO`**: el temporizador de `0.2 s` está corriendo.
   * **`BLOQUEADO: RT0X0 ABIERTO`**: `RT0X0.exe` está abierto; ciérralo antes de usar la planta real.
   * **`INTERLOCK NIVEL ALTO`**: protección automática si el sensor marca **`>= 24.0 cm`**; corta la bomba (`0%`) y abre la válvula (`100%`) para evitar rebose.

### B. Las gráficas y el tanque animado (derecha)

* **Gráfica superior (`Seguimiento de Nivel y Banda ± 2%`):**
  * **Línea negra discontinua (`Referencia R`):** tu objetivo (`Setpoint`).
  * **Línea azul sólida (`Nivel Y`):** el nivel medido (en planta real) o simulado del tanque.
  * **Dos líneas grises punteadas:** banda de tolerancia de `max(±2% de R, 0.10 cm)` alrededor de la referencia actual; visualmente sabes que el controlador "ya se asentó" cuando la curva azul entra y se mantiene dentro de esa banda.
  * **Línea vertical gris discontinua (`t0 > 0`):** marca el instante exacto en que cambiaste `Setpoint R`, `Valvula Z` o la configuración del controlador durante una corrida.
  * **Estrella verde (`Estabilizado (ts)`), caída punteada verde y etiqueta `ts = X.X s`:** señalan visualmente **en qué segundo exacto** se estabilizó cada evento confirmado.
  * **Línea roja discontinua superior (`Seguridad 24 cm`):** límite del interlock anti-rebose.
* **Gráfica inferior (`Senales de Actuadores (Bomba AO0 y Valvula AO1)`):**
  * **Curva roja (`Bomba U [%]`):** qué tan duro está trabajando el controlador. Si la ves oscilar en sierra entre `0%` y `100%`, tus ganancias (`Kp`, `Kd` o `Gu`) están demasiado agresivas. Si la ves pegada arriba mucho tiempo (`100%`), el actuador está saturado.
  * **Curva verde escalonada (`Valvula Z [%]`):** muestra en qué momento introdujiste una perturbación abriendo o cerrando el desagüe.
* **Panel derecho (`Tanque RT 010`):** representación visual en vivo con la columna azul del agua (`Nivel Y`), la línea roja horizontal discontinua del `Setpoint R` y la línea roja punteada de seguridad en `24 cm`.

### C. Panel inferior: `Historial y Comparador de Estabilizacion (banda ±2%, 2.0 s)`

Cada vez que arrancas una corrida, cambias de controlador o mueves `Setpoint R` / `Valvula Z`, el panel abre automáticamente una nueva fila en esta tabla (las más recientes aparecen arriba) para que puedas comparar **lado a lado** todos tus modelos sin perder ensayos anteriores:

| Columna | Qué mide | Cómo interpretarla para comparar |
| :--- | :--- | :--- |
| **`#`** | Número consecutivo del evento | Orden cronológico de tus pruebas en la sesión. |
| **`Configuracion`** | Controlador activo | Detecta automáticamente **`PID-PSO Optimo`**, **`PID Base`**, **`FIS-PSO Optimo`**, **`FIS Nominal`**, **`P (Kc=15.0)`**, etc., o valores editados a mano. |
| **`Evento`** | Qué ocurrió | `Escalon 6.0->11.0 cm`, `Pert. Z 50->75%` o `Cambio Controlador`. |
| **`Reac. tr [s]`** | **Tiempo de subida / reacción** (`10% -> 90%`) | Qué tan rápido arranca y sube el nivel ante un escalón (`--` en perturbaciones donde no hay cambio de consigna). |
| **`Estab. ts [s]`** | **Tiempo de estabilización** (`±2%` sostenido `2.0 s`) | La métrica principal de velocidad completa: **menor `ts` = llega y se queda estable más rápido**. |
| **`Mp / Desv.`** | Sobrepico o desviación máxima | En escalones muestra `Mp X.X%` (ideal cerca de `0%`); en perturbaciones muestra `Desv X.XX` en `cm` (cuánto se alcanzó a caer el nivel antes de recuperarse). |
| **`Error [cm]`** | Error final `R - Y` del segmento | Verifica precisión en estado estable (cerca de `0.00 cm` en PID/FIS; grande y positivo en `P` puro). |
| **`Estado`** | Resultado del detector | `MIDIENDO...`, `ESTABILIZADO`, `NO ESTABILIZO` o `MANUAL`. |

* **Botón azul `Probar Escalon (6->11 cm)`** *(solo habilitado en `Simulador Planta Identificada`)*: atajo de un solo clic para hacer comparaciones 100% justas entre controladores bajo exactamente las mismas condiciones iniciales de Fase 2 (`y0 = 6.0 cm`, `Z = 50%`, escalón a `R = 11.0 cm`), conservando los ensayos previos en la tabla para que veas la comparación inmediata fila por fila.
* **Botón `Limpiar Tabla`**: borra el historial guardado en la tabla comparadora para empezar una nueva serie desde `#1`.

---

## 4. Práctica guiada paso a paso para dominar el panel (en Simulador y en Planta Real)

### Ejercicio A — Comparar modelos lado a lado sin riesgo (`Simulador Planta Identificada`, ~3 minutos)

1. Verifica arriba a la izquierda que `Planta / Destino` esté en **`Simulador Planta Identificada`**.
2. En la pestaña **`P`**, pulsa **`Kc = 15 (Sebastian)`** y luego pulsa el botón azul **`Probar Escalon (6->11 cm)`**. Espera `12` segundos y observa la tabla: **`P (Kc=15.0)`** nunca entra a la banda y al pulsar **`PARO EMERGENCIA (0 V)`** queda marcado como **`NO ESTABILIZO`**.
3. Ahora en la pestaña **`PID`**, pulsa **`Cargar PID-PSO Optimo`** (`Kp = 19.1601, Ki = 0.4016, Kd = 0.1812, Tf = 1.6079`) y pulsa **`Probar Escalon (6->11 cm)`**. Observa en vivo cómo aparece la estrella verde **`ts = ~4.8 s`** en la gráfica, **`Estabilizacion ts`** cambia a verde y la tabla guarda **`Reac. tr ≈ 2.9 s`** y **`Estab. ts ≈ 4.8 s`** justo encima de `P (Kc=15.0)`.
4. **Comparación justa con Fuzzy Optimizado (`FIS-PSO Optimo`):** pasa a la pestaña **`FIS Mamdani`**, pulsa **`Cargar FIS-PSO Optimo`** y pulsa nuevamente **`Probar Escalon (6->11 cm)`**. Sin detenerlo, cuando ya haya confirmado su estrella verde (`ts ≈ 5.0 s`), pulsa **`75%`** en `Valvula Z` para provocar una perturbación: verás una línea gris vertical en el cambio, cómo recupera la altura con su propia segunda estrella verde (**`ts ≈ 3.0 s`**) y la fila de perturbación en la tabla comparadora!
5. *(Opcional)* Pulsa **`Cargar FIS Nominal`** + **`Probar Escalon (6->11 cm)`** o **`Cargar PID Base`** + **`Probar Escalon (6->11 cm)`** para comprobar directamente en la tabla cuánto mejoró el algoritmo **PSO de Fase 2** frente a los diseños iniciales de **Fase 1**.
6. Pulsa **`PARO EMERGENCIA (0 V)`** para finalizar el ensayo simulado.

### Ejercicio B — Pasar a la Planta Real (`GUNT RT 010`)

1. Verifica agua suficiente en el depósito inferior, mangueras firmes y **`RT0X0.exe` CERRADO**.
2. Selecciona `Planta / Destino` = **`Planta Real (GUNT RT 010)`**.
3. Pulsa **`Limpiar Graficas`** (y **`Limpiar Tabla`** si quieres una tabla solo de pruebas físicas), elige **`PID Discreto`** + **`Cargar PID-PSO Optimo`** (o **`FIS Mamdani`** + **`Cargar FIS-PSO Optimo`**), fija un objetivo conservador como **`Setpoint R = 9 cm`** y **`Valvula Z = 50%`**.
4. Pulsa **`INICIAR`**. Comprueba que en la tarjeta **`Estado del Lazo`** aparezca **`EJECUTANDO`** y observa físicamente que la bomba empiece a subir el agua suavemente al superar `~35%`. Cada cambio de `R`, `Z` o modo quedará cronometrado en la tabla inferior.
5. Cuando termines tu secuencia de escalones o perturbaciones, si quieres guardar el registro para la tesis pulsa **`Guardar .dat/.mat`** (el archivo `.mat` incluye automáticamente `log_struct.trial_history` con tus tiempos `tr` y `ts`).
6. Antes de apagar el banco, puedes pulsar **`Drenar (U=0%, Z=100%)`** unos segundos para bajar el nivel del tanque superior y finalmente pulsar **`PARO EMERGENCIA (0 V)`** para dejar ambos canales (`AO0`, `AO1`) en `0 V`.

---

## 5. Calibrador interactivo de Bomba, Válvula y Sensor (`launch_rt010_calibrator`)

Si notas que en la **planta física GUNT RT 010** el nivel estacionario no coincide con el `Setpoint` o con la escala visual del tanque (por ejemplo, si cambió el cero de presión en la manguera, la válvula manual o la respuesta real de la bomba), abre el calibrador dedicado **antes** de repetir los ensayos de control:

```matlab
cd('c:\Users\USUARIO\Desktop\EPI\proyecto_control_nivel')
addpath(genpath(pwd))
app = launch_rt010_calibrator();
```

1. **Practica primero en `Simulador Planta Identificada`** y, cuando estés listo para la planta física, cierra `RT0X0.exe`, selecciona **`Planta Real (GUNT RT 010)`** y pulsa **`CONECTAR / INICIAR`**.
2. **Pestaña `1. Bomba (AO0)`:** cierra la válvula (`0%`) y sube la bomba en lazo abierto (o usa **`Barrido Auto (0->65%)`**) para medir el porcentaje y voltaje exacto donde el agua empieza a subir (`dY/dt > 0`) y pulsar **`Marcar Arranque Actual`**.
3. **Pestaña `2. Valvula (AO1)`:** con agua en el tanque (`>= 5 cm`) y bomba en `0%`, barre la válvula (`Barrido Auto (0->80%)`) o ajusta a mano hasta notar drenaje real (`-dY/dt > 0`) y pulsa **`Marcar Apertura Actual`**.
4. **Pestaña `3. Sensor AI0 (Regla)`:** compara al menos 3 alturas reales de la regla física (ej. `2 cm`, `10 cm`, `18 cm`) escribiendo cada altura en **`Altura regla [cm]`**, pulsando **`Capturar Punto`** y luego **`Ajustar Recta AI0`** para recalibrar al instante $h = m \cdot V_{\mathrm{AI0}} + b$.
5. **Pestaña `4. Equilibrio y Monitor`:** ajusta `Bomba AO0` y `Valvula AO1` manualmente hasta que **`Velocidad dY/dt`** quede cerca de `0.000 cm/s` en la altura deseada y pulsa **`Registrar Equilibrio (h, U, Z)`** para ver cuánta bomba real necesita el banco frente al modelo teórico de Fase 1.
6. Pulsa **`Guardar Calibracion Oficial`** para actualizar `config/rt010_hw_calibration.mat`, que cargará automáticamente la próxima vez que abras `launch_rt010_panel()`.
