# Plan Maestro de Ejecución a 4 Meses (16 Semanas)

Este plan adapta el cronograma metodológico de la propuesta de grado (*Propuesta EPI GRUPO 3*, cinco fases articuladas con **OE1–OE5**) a un horizonte intensivo de **4 meses (16 semanas)**, manteniendo intacto el rigor científico, la reproducibilidad computacional y los indicadores de cumplimiento exigidos para la sustentación ante el Grupo de Investigación EYSI y el Director **Jairo David Cuero Ortega (Ing., Esp., M.Sc.)**.

---

## Resumen por Meses y Fases

| Mes | Semanas | Fase / Objetivo Específico | Meta Principal |
| :--- | :---: | :--- | :--- |
| **Mes 1** | S1 – S4 | **Fase 1 (OE1):** Modelado, identificación y arquitecturas base | Planta GUNT RT 010 caracterizada, modelos FOPTD multipunto validados (NRMSE y análisis de residuos), modelo no lineal ajustado en datos no vistos, PID discreto y FIS Mamdani incremental verificados por pruebas unitarias. |
| **Mes 2** | S5 – S8 | **Fase 2 (OE2):** Motor PSO y sintonización equitativa | Motor PSO propio en MATLAB, función de costo multiobjetivo normalizada $J$ congelada, $R \ge 30$ corridas independientes por controlador con igual presupuesto de evaluaciones, análisis de sensibilidad y **congelamiento estricto** de parámetros. |
| **Mes 3** | S9 – S12 | **Fases 3 y 4 (OE3 – OE4):** Diseño experimental SET e implementación Simulink | Calibración de incertidumbres $W_a(s)$ y $W_m(s)$, chequeo lineal de pequeña ganancia, análisis de potencia estadística ($N=100$), modelos `.slx` en paso fijo y ejecución completa de los **8 escenarios (E0–E7) $\times$ 100 pares = 1,600 simulaciones**. |
| **Mes 4** | S13 – S16 | **Fase 5 (OE5):** Estadística inferencial y entrega final | Diferencias pareadas $d_n$, Shapiro–Wilk, $t$-pareada/Wilcoxon ($\alpha = 0.05$) con corrección de Holm, IC al 95% (paramétrico y *bootstrap BCa*), tamaño del efecto ($d$ de Cohen / $r_{rb}$), mapa de robustez, tesis/artículo y presentación al semillero EYSI. |

---

## Desglose Semanal Detallado

### Mes 1 — Fase 1 (OE1): Modelado, Identificación Real GUNT RT 010 y Controladores Base
- **Semana 1:** Arquitectura reproducible del repositorio, configuración central (`proyecto_config.m` en unidades nativas `cm` y `%`), protocolo de equivalencia (`PROTOCOLO_EQUIVALENCIA_Y_VALIDEZ.md`), cargador robusto para archivos `.dat`/`.csv`/`.txt` de GUNT RT0X0 (`load_gunt_rt0x0.m`), modelo hidrodinámico no lineal (zona muerta de bomba, retardo de transporte y descarga Torricelli dependiente de la válvula $Z$) y pruebas unitarias base.
- **Semana 2:** Integración y preprocesamiento del conjunto experimental real de Sebastián Aldana (`25-08-2026`: 8 corridas de entrenamiento en lazo cerrado con $K_c \in \{10, 15\}$ sobre barridos de referencia $R$ y válvula $Z$, más 1 corrida independiente de validación `Datos_Validacion_Kc15_RRandom_ZRandom.dat`).
- **Semana 3:** Ajuste *gray-box* del modelo no lineal global sobre las 8 corridas reales de entrenamiento, evaluación estricta en el conjunto no visto de validación (NRMSE, RMSE, MAE, autocorrelación $R_{ee}$ y correlación cruzada), e identificación local FOPTD $P(s) = \frac{K e^{-\tau s}}{T_p s + 1}$ con *System Identification Toolbox* (`procest`) en 3 puntos de operación (**OP1 = 5 cm**, **OP2 = 9 cm**, **OP3 = 13 cm**).
- **Semana 4 (Hito M1 — Revisión con Director):** Verificación cruzada del modelo no lineal frente a linealizaciones FOPTD locales, formalización final del PID discreto (filtro derivativo $T_f$, saturación, *rate limiter*, *anti-windup*) y FIS Mamdani incremental ($7 \times 7 = 49$ reglas). **Entregable M1:** Informe técnico de modelado/validación real + tabla FOPTD multipunto.

### Mes 2 — Fase 2 (OE2): Motor PSO y Optimización en Igualdad de Condiciones
- **Semana 5:** Implementación del motor PSO propio en MATLAB (inercia $\omega$ linealmente decreciente, coeficientes $c_1, c_2$, límites de posición y velocidad, criterio de parada común y registro de semillas) y codificación exacta de la función de costo normalizada $J$ (ITAE, $t_s$, $M_p$, $\|u\|_{L_2}^2$, $J_{\text{pen}}$).
- **Semana 6:** Ejecución de $R = 30$ corridas independientes de PSO para **PID discreto** $(K_p, K_i, K_d, T_f)$ con presupuesto fijo $N_{\text{eval}}$; análisis de dispersión entre corridas y convergencia.
- **Semana 7:** Ejecución de $R = 30$ corridas independientes de PSO para **FIS Mamdani incremental** $(G_e, G_{\Delta e}, G_u, \text{puntos de ruptura simétricos de MF})$ bajo idéntica función $J$, restricciones y presupuesto $N_{\text{eval}}$.
- **Semana 8 (Hito M2 — Revisión y Congelamiento):** Análisis de sensibilidad de hiperparámetros de PSO, verificación nominal ($M_p \le 2\%$, $e_{ss} \approx 0$, sin saturación sostenida) y **congelamiento irreversible** de ambos controladores antes de abrir las pruebas de robustez (criterio Sec. 3.6 v). **Entregable M2:** Parámetros óptimos congelados y curvas de convergencia comparadas.

### Mes 3 — Fases 3 y 4 (OE3–OE4): Diseño Experimental SET y Simulación Automatizada
- **Semana 9:** Calibración de funciones de ponderación $W_a(s)$ (incertidumbre aditiva 20%–50%) y $W_m(s)$ (incertidumbre multiplicativa de alta frecuencia y retardo) a partir de la dispersión empírica entre OP1–OP3; verificación analítica del teorema de pequeña ganancia ($\|W_m T\|_\infty < 1$, $\|W_a K S\|_\infty < 1$) para el lazo linealizado PID.
- **Semana 10:** Análisis de potencia estadística para confirmar $N = 100$ realizaciones pareadas ($\alpha = 0.05$, $d \approx 0.3$, potencia $\ge 0.85$), diseño de muestreo por Hipercubo Latino (LHS) y parametrización versionada de los 8 escenarios (**E0–E7**) junto con definición formal de criterios de inestabilidad/tasa de falla.
- **Semana 11:** Construcción y verificación unitaria (frente a solución analítica/discreta) de los modelos de lazo cerrado en **Simulink** con solucionador de paso fijo e idéntico $T_s$ para PID-PSO y FIS-PSO.
- **Semana 12 (Hito M3 — Ejecución Masiva SET):** Ejecución automatizada de la campaña SET completa ($8 \times 100 \times 2 = 1{,}600$ simulaciones), cálculo por corrida de $t_r, t_s, M_p, e_{ss}, \text{IAE}, \text{ITAE}, \|u\|_{L_2}$, variación total $TV_u$, porcentaje de tiempo en saturación y tasa de falla; generación de envolventes temporales (media $\pm$ desviación estándar). **Entregable M3:** Base de datos consolidada de resultados SET.

### Mes 4 — Fase 5 (OE5): Estadística Inferencial, Redacción Científica y Sustentación
- **Semana 13:** Módulo estadístico inferencial en MATLAB sobre diferencias pareadas $d_n = m_n^{\text{FIS}} - m_n^{\text{PID}}$: pruebas de normalidad de Shapiro–Wilk, selección automática de prueba $t$ pareada o Wilcoxon de rangos con signo ($\alpha = 0.05$), y corrección de Holm–Bonferroni por comparaciones múltiples.
- **Semana 14:** Estimación de intervalos de confianza al 95% (paramétricos y *bootstrap BCa* con $\ge 2{,}000$ remuestreos), cálculo de tamaños del efecto ($d$ de Cohen pareado y correlación biserial por rangos $r_{rb}$), y construcción del **mapa de robustez** y análisis del compromiso desempeño vs. esfuerzo energético ($\|u\|_{L_2}$).
- **Semana 15:** Consolidación de figuras finales (300 DPI), tablas LaTeX, redacción del informe final de trabajo de grado / artículo científico y empaquetado final del repositorio de código con manual técnico.
- **Semana 16 (Hito M4 — Cierre y Socialización):** Revisión integral con el Director, ensayo y ejecución de la presentación ejecutiva ante el **Semillero de Investigación EYSI** y entrega final de productos (GNC / NDT / FRH / ASC).

---

## Indicadores de Cumplimiento Verificables (Sec. 4.2 del Proyecto)

1. Modelo identificado y validado con **NRMSE reportado** en puntos de operación múltiples y validación no vista; PID-PSO con $M_p \le 2\%$ y $e_{ss} \approx 0$ en condiciones nominales.
2. **8 escenarios (E0–E7)** con **$N = 100$ realizaciones pareadas** por escenario ejecutados, registrados con semillas fijas y reportando explícitamente cualquier corrida fallida (tasa de falla).
3. **Análisis estadístico inferencial completo** (Shapiro–Wilk, $t$/Wilcoxon pareado, corrección de Holm, IC al 95% y tamaño del efecto) para todas las métricas de desempeño y esfuerzo energético ($\|u\|_{L_2}$, $TV_u$).
4. Paquete de código reproducible validado por pruebas unitarias + manuscrito/tesis + presentación ante el semillero.
