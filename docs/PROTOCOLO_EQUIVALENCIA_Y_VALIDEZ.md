# Protocolo de Equivalencia Experimental y Validez Metodológica (Sección 3.6)

Este documento fija de manera explícita e inmutable las reglas de equivalencia entre el **Controlador PID Digital sintonizado por PSO (PID-PSO)** y el **Controlador Difuso Mamdani optimizado por PSO (FIS-PSO)**, con el fin de eliminar todo sesgo de comparación y garantizar la validez interna y externa de los resultados.

---

## 1. Principio Rector de Comparación Justa

De acuerdo con la Sección 3.6 de la propuesta oficial, ambos controladores compiten bajo **condiciones estrictamente idénticas** en cuatro dimensiones:
1. **Dinámica de planta y tiempo de muestreo:** Misma planta no lineal de nivel calibrada sobre datos reales GUNT RT 010 (`cm`, `%`), mismo periodo de muestreo $T_s = 0.2\text{ s}$ y mismo integrador numérico de paso fijo.
2. **Restricciones físicas del actuador:**
   - Saturación absoluta de bomba: $u[k] \in [u_{\min}, u_{\max}] = [0\%, 100\%]$.
   - Límite de velocidad de actuación (*slew-rate limiter*): $|\Delta u[k]| \le r_{\max} T_s$ con $r_{\max} = 25\%/\text{s}$ ($\pm 5\%$ por muestra a $T_s = 0.2\text{ s}$).
   - Mismo filtrado de la derivada del error: filtro paso bajo discreto de primer orden con constante de tiempo $T_f$ para evitar amplificación de ruido de medición.
   - Mecanismo equivalente de *anti-windup* cuando el actuador alcanza saturación o límite de velocidad.
3. **Arquitectura integral para error estacionario nulo ($e_{ss} \to 0$):**
   - Una planta hidráulica regulada por ley de Torricelli es de **Tipo 0** ($q_{\text{out}}(h_0) > 0$ requiere un caudal de equilibrio $u_0 > 0$).
   - Por tanto, para que el FIS Mamdani alcance error estacionario nulo sin sesgo de punto de equilibrio (como sí logra el término integral del PID), el FIS se implementa en **estructura incremental (PI-difuso)**:
     $$u_{\text{raw}}[k] = u[k-1] + G_u \cdot \Delta u_{\text{FIS}}(e_n[k], \dot{e}_n[k]) \cdot T_s$$
     donde $u[k] = \text{sat}\big(\text{rate\_lim}(u_{\text{raw}}[k], u[k-1])\big)$. Al actualizar el acumulador desde el valor ya limitado $u[k-1]$, el FIS incremental incorpora *anti-windup* exacto de forma nativa.
4. **Igualdad en el proceso de optimización (PSO):**
   - Misma función de costo multiobjetivo normalizada $J$ y mismos pesos $(w_s, w_o, w_u, J_{\text{pen}})$.
   - Misma banda de establecimiento ($\pm 2\%$ del escalón de referencia).
   - Mismo algoritmo PSO, mismo tamaño de enjambre $N_p$, mismo número máximo de iteraciones $N_{\text{iter}}$, mismo presupuesto total de evaluaciones de $J$, mismo criterio de parada y mismo número de corridas independientes ($R \ge 30$) con registro de semillas aleatorias.

---

## 2. Función de Costo Multiobjetivo Normalizada

En correspondencia con la Ecuación (2.5) de la propuesta, se minimiza la función escalarizada:

$$J(\theta) = \frac{\text{ITAE}}{\text{ITAE}_{\text{ref}}} + w_s \frac{t_s}{t_{s,\text{ref}}} + w_o \frac{M_p}{M_{p,\text{ref}}} + w_u \frac{\|u\|_{L_2}^2}{\|u\|_{L_2,\text{ref}}^2} + J_{\text{pen}}(\theta)$$

donde:
- $\text{ITAE} = \sum_k (k T_s) |e[k]| T_s$
- $t_s$: tiempo de establecimiento en banda $\pm 2\%$ respecto al valor final de la consigna (si nunca permanece dentro de la banda al final del ensayo, se asigna $t_s = t_f$ y se activa penalización).
- $M_p = \max\left(0, \frac{\max(y) - r_f}{\Delta r}\right) \times 100\%$ cuando $\Delta r = r_f - r_0 \neq 0$.
- $\|u\|_{L_2} = \sqrt{T_s \sum_k u[k]^2}$ (regla rectangular/trapecio discreta).
- $J_{\text{pen}}$ penaliza: (i) respuestas divergentes o no convergentes, (ii) sobreimpulso por encima de la meta nominal ($M_p > 2\%$), y (iii) saturación sostenida del actuador.
- Las escalas de referencia $(\text{ITAE}_{\text{ref}}, t_{s,\text{ref}}, M_{p,\text{ref}}, \|u\|_{L_2,\text{ref}})$ y los pesos $(w_s, w_o, w_u)$ se fijan **una sola vez** antes de la Fase 2 y son estrictamente idénticos para PID y FIS.

---

## 3. Regla de Congelamiento y Anti-Sobreajuste (*No Peeking*)

1. **Separación Entrenamiento vs. Validación:**
   - La sintonización PSO (Fase 2) utiliza únicamente el escenario nominal de diseño (planta nominal sin incertidumbres paramétricas ni perturbaciones estocásticas E1–E7).
   - Una vez finalizadas las $R \ge 30$ corridas de PSO, se seleccionan los mejores parámetros $\theta_{\text{PID}}^*$ y $\theta_{\text{FIS}}^*$ (mínimo $J$) y se **congelan mediante archivo versionado**.
2. **Prohibición de reajuste posterior:**
   - Queda estrictamente prohibido modificar ganancias, reglas, funciones de membresía o pesos de costo después de observar cualquier resultado de los escenarios de robustez **E1–E7**.
3. **Diseño Pareado y Tasa de Falla:**
   - En cada escenario **E0–E7** se generan exactamente $N = 100$ realizaciones mediante Muestreo por Hipercubo Latino (LHS) con semillas fijas registradas.
   - El PID-PSO y el FIS-PSO se evalúan sobre exactamente las **mismas 100 realizaciones** (mismos parámetros perturbados, misma secuencia de ruido y mismas perturbaciones).
   - Toda corrida que presente divergencia ($h$ fuera de rango físico prolongado o inestabilidad numérica) o saturación permanente se clasifica como **fallida**, se contabiliza en la métrica **tasa de falla (%)** y **nunca se descarta en silencio**.
