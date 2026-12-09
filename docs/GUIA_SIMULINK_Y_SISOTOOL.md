# Guía de Arquitectura Simulink y Sintonización con `sisotool` (GUNT RT 010)

Esta guía explica cómo usar los **4 modelos modulares en bloques Simulink (`.slx`)** y las herramientas nativas **`sisotool` (`controlSystemDesigner`)** y **`pidTuner`** de MATLAB para inspeccionar visualmente cada ecuación física, cada ganancia de Fase 1–2 y sintonizar nuevos compensadores antes de llevarlos al banco físico GUNT RT 010.

---

## 1. Los 4 modelos `.slx` de la carpeta `simulink/`

Para abrir cualquier modelo desde la **Command Window** de MATLAB (con inicialización automática del Workspace):

```matlab
cd('c:\Users\USUARIO\Desktop\EPI\proyecto_control_nivel')
addpath(genpath(pwd))
launch_rt010_simulink(4)   % Cambia 4 por 1, 2, 3 o 4
```

*(Si borras o regeneras un modelo, `build_rt010_simulink_suite()` vuelve a construir los 4 `.slx` automáticamente).*

| Índice | Modelo `.slx` | Qué representa y para qué sirve |
| :---: | :--- | :--- |
| **`1`** | **`RT010_01_Planta_y_Validacion.slx`** | **Fase 1 (Planta):** Excita en lazo abierto (`Escalon_Bomba_U` y `Perturbacion_Z_Paso`) tanto el subsistema no lineal completo **`Planta_No_Lineal_RT010`** (azul) como el modelo lineal FOPTD **`Modelo_Lineal_FOPTD_OP2`** (cian, en `OP2 = 9 cm`), para comparar ambos en `Scope_Validacion_Nivel`. |
| **`2`** | **`RT010_02_Control_PID_y_Sisotool.slx`** | **Control Clásico y Frecuencial:** Permite conmutar mediante `Selector_PID_o_Siso` (`pid_src_sel = 1` o `2`) entre **`Controlador_PID_Discreto`** (verde, bloques explícitos `Kp`, `Ki*Ts`, filtro derivativo `D` con `Tf`, anti-windup `backcalc` con `Kaw*Ts` y limitador `slew rate`) y **`Controlador_Sisotool_LTI`** (amarillo, bloque nativo `LTI System` con `C_siso_d`). |
| **`3`** | **`RT010_03_Control_Difuso_Mamdani.slx`** | **Control Difuso:** Lazo cerrado con **`Controlador_FIS_Mamdani`** (naranja), usando el bloque oficial **`Fuzzy Logic Controller`** (`FIS = fis_active`), normalización `Ge/Gde`, el mismo filtro derivativo `Tf_fis`, incremento `Gu*Ts`, limitador de `25 %/s` y saturación `[0, 100]%`. |
| **`4`** | **`RT010_04_Comparador_Maestro_Fases.slx`** | **Comparador Maestro en Paralelo:** Ejecuta simultáneamente sobre 4 copias idénticas de **`Planta_No_Lineal_RT010`** las cuatro estrategias bajo el mismo `Setpoint_R`, la misma perturbación `Sum_Z` y el mismo ruido: **1. `PID-PSO`** (verde), **2. `FIS-PSO`** (naranja), **3. `Sisotool C_siso_d`** (amarillo) y **4. `Proporcional P Kc=15`** (gris). |

---

## 2. Cómo explorar los subsistemas, ganancias y reglas difusas por dentro

Todos los modelos tienen código de colores homogéneo y **doble clic directo** sobre cada bloque:

* **Bloque Azul (`Planta_No_Lineal_RT010`):** al abrirlo ves exactamente las 3 ramas físicas del modelo identificado:
  * **Rama Bomba:** `Retardo_Transporte` (`tau_delay = 0.4452 s`) $\rightarrow$ `Resta_Deadzone` (`u_dead = 27.41%`) $\rightarrow$ `Pow_Gamma` (`gamma_u = 0.9342`) $\rightarrow$ `Ganancia_k_in` (`0.0425`) $\rightarrow$ `Dinamica_Bomba_qin` (`tau_pump = 0.0739 s`).
  * **Rama Descarga Torricelli:** polinomio $c(Z) = c_0 + c_1 z_n + c_2 z_n^2$ multiplicado por $\sqrt{\max(h + h_{\text{pipe}}, 0)}$ y $\tanh(h / 0.15)$.
  * **Balance de Masa:** $\dot{h} = q_{\text{in}} - q_{\text{out}}$ $\rightarrow$ `Integrador_Nivel_h` + `y0_cm` + `Ruido_Blanco_AI0` (habilitado con `noise_en = 1` en Workspace).
* **Bloque Naranja (`Controlador_FIS_Mamdani`):** si haces doble clic en el bloque **`FIS_Mamdani_Nativo`** dentro del subsistema, se abre **Fuzzy Logic Designer** con las 49 reglas de MacVicar-Whelan y la superficie difusa en 3D. Puedes cambiar en el Workspace entre el difuso optimizado y el nominal con:
  ```matlab
  fis_active = fis_nominal;  % Para ver la respuesta de Fase 1
  fis_active = fis_pso_opt;  % Para volver al FIS-PSO optimo de Fase 2
  ```
* **Variables clave del escenario en Base Workspace:**
  * `r_step_time = 10`, `r_step_final = 11`: escalón `6 -> 11 cm` a los `10 s`.
  * `z_dist_en = 0` *(sin perturbación)* o `z_dist_en = 1` *(activa salto `50% -> 70%` a los `60 s` en `Valvula Z`)*.
  * `noise_en = 0` *(limpio)* o `noise_en = 1` *(añade ruido `±0.0465 cm`)*.

---

## 3. Flujo de trabajo con `sisotool` (`controlSystemDesigner`) y `pidTuner`

1. **Abrir el diseñador gráfico** sobre cualquiera de los 3 puntos de operación (`OP1 = 6 cm`, `OP2 = 9 cm`, `OP3 = 15 cm`), en continuo (aproximación Padé orden 2 para Lugar de Raíces) o discreto (`Ts = 0.2 s`):
   ```matlab
   launch_rt010_sisotool('OP2', 'continuous', 'sisotool')  % Lugar de Raices + Bode
   % O en tiempo discreto / PID Tuner:
   launch_rt010_sisotool('OP2', 'discrete', 'pidtuner')
   ```
2. **Sintonizar gráficamente:** mueve polos, ceros o ganancia en el **Root Locus** y diagrama de **Bode** viendo al instante la respuesta al escalón.
3. **Exportar al Workspace:** en la pestaña *Control System* de la ventana haz clic en **Export**, marca **`C`** y pulsa **Export**.
4. **Inyectar en Simulink, verificar márgenes y comparar:**
   ```matlab
   z_dist_en = 1; % Activa prueba con escalon (10 s) + perturbacion de valvula (60 s)
   info = apply_sisotool_to_simulink(C, true);
   ```
   Este comando:
   * Discretiza `C` a `Ts = 0.2 s` (`C_siso_d`) y lo actualiza en `LTI System`.
   * Calcula **Margen de Ganancia (`GM`)** y **Margen de Fase (`PM`)** frente a **OP1, OP2 y OP3**.
   * Extrae las ganancias equivalentes `Kp, Ki, Kd, Tf` para que puedas copiarlas a la pestaña `PID` de `launch_rt010_panel()` y probarlas si quieres en la planta física.
   * Ejecuta `RT010_04_Comparador_Maestro_Fases.slx` y te entrega la tabla comparativa frente a `PID-PSO`, `FIS-PSO` y `P Kc=15`.

---

## 4. Hallazgo clave verificado al activar la perturbación `Z: 50% -> 70%`

Al simular el **Comparador Maestro** con escalón `6 -> 11 cm` (`10 s`) y perturbación en la válvula `Z: 50% -> 70%` (`60 s`), las curvas en [simulink_comparacion_4_controladores.png](file:///c:/Users/USUARIO/Desktop/EPI/proyecto_control_nivel/figures/simulink_comparacion_4_controladores.png) muestran exactamente por qué el diseño de tesis compara ambos métodos:

* **`FIS Mamdani-PSO`**: recupera la perturbación de carga `Z = 70%` en pocos segundos con **`ess = 3.29e-9 cm`** (`Mp = 1.89%` en el escalón ZOH continuo, `ITAE = 74.69`).
* **`PID-PSO`** *(congelado de Fase 2)*: logra gran seguimiento en el escalón sin perturbación (`Mp = 3.36%`, `ess = 0.00 cm`), pero como fue optimizado solo para un escalón nominal su razón `Ti = Kp/Ki = 19.1601 / 0.4016 ≈ 47.7 s` prácticamente cancela el polo lento de la planta (`Tp = 46.6 s`). Ante un escalón de carga (`Z = 70%`), la recuperación integral residual demora más tiempo (`ess = 0.153 cm` aún remanente a los `50 s` de la perturbación, `ITAE = 927.62`), reproduciendo exactamente lo observado en ensayos previos reales en banco.
* **`Proporcional P (Kc = 15)`**: deja error permanente (`~3.12 cm`) por ausencia de término integral.
