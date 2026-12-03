---
layout: default
title: "6. Resultados"
nav_order: 7
---

# 6. Resultados

El DQN de balance recuperó la posición invertida en los dos ensayos A1 en simulación y mantuvo el péndulo invertido en el QUBE-Servo 3. Las gráficas experimentales muestran el balance medido, la comparación con el modelo no lineal y el filtrado del voltaje. El LQR sirvió como referencia experimental. El barrido paramétrico complementa estas pruebas al evaluar el desempeño del estabilizador ante variaciones de hasta ±2 % en el simulador.

<div class="resumen-grid">
  <div class="resumen-card">
    <span class="valor">200 / 200</span>
    <span class="etiqueta">acciones de MATLAB iguales a las de Python</span>
    <span class="origen origen-sim">Simulación</span>
  </div>
  <div class="resumen-card">
    <span class="valor">99.6 %</span>
    <span class="etiqueta">de éxito en 500 casos Monte Carlo con variaciones de ±15 %</span>
    <span class="origen origen-sim">Simulación</span>
  </div>
  <div class="resumen-card">
    <span class="valor">0.40 s · 0.66 s</span>
    <span class="etiqueta">para volver a la banda de balance tras una desviación de 10° y tras una perturbación</span>
    <span class="origen origen-sim">Simulación</span>
  </div>
  <div class="resumen-card">
    <span class="valor">0.75° · 0.73°</span>
    <span class="etiqueta">de error RMS del modelo en brazo y péndulo frente a lo medido</span>
    <span class="origen origen-fisico">Equipo físico</span>
  </div>
</div>

<details class="indice" open>
<summary>Contenido de esta sección</summary>
<ul>
  <li><a href="#verificacion">6.1 Verificación de la política y resultados de simulación</a></li>
  <li><a href="#respuestas-temporales">6.2 Respuestas temporales del DQN de balance</a></li>
  <li><a href="#qube-fisico">6.3 Comparación en el QUBE-Servo 3</a></li>
  <li><a href="#robustez-simulacion">6.4 Análisis complementario de robustez en simulación</a></li>
  <li><a href="#videos">6.5 Videos del equipo físico</a></li>
</ul>
</details>

Cada resultado indica su procedencia con una etiqueta: <span class="origen origen-sim">Simulación</span> para las pruebas numéricas y <span class="origen origen-fisico">Equipo físico</span> para las mediciones en el QUBE-Servo 3. La secuencia de entrenamientos que llevó a estos resultados, con lo que se observó en cada uno y por qué se cambió, está en el [Anexo A. Proceso de diseño y entrenamientos]({{ '/proceso.html' | relative_url }}).
{: .nota }

## 6.1 Verificación de la política y resultados de simulación
{: #verificacion }

<span class="origen origen-sim">Simulación</span>

| Prueba | Resultado | Qué se evaluó |
|---|---|---|
| Inferencia con los pesos exportados | **200 de 200** acciones coincidentes con el archivo de referencia. | Consistencia de la normalización, las capas de la red y la asignación entre índice y voltaje. |
| Validación durante el entrenamiento en Python | **98.8 %** de éxito registrado en el archivo de configuración de la red exportada. | Desempeño en el conjunto de validación del entrenamiento. |
| Monte Carlo de referencia en MATLAB | **99.6 %** de éxito reportado en 500 casos con variaciones paramétricas de **±15 %**. | Comportamiento en la configuración original del ensayo, con condiciones iniciales variables y ruido en las velocidades estimadas. |
| A2 en Simulink | El modelo virtual ejecutó la política en lazo cerrado con el observador y el habilitador de balance. | Integración de bloques. Las métricas temporales de la tabla de la sección 6.2 corresponden a A1. |

La validación de Python y el Monte Carlo de MATLAB usan configuraciones y criterios de éxito propios. La concordancia de 200 acciones verifica la inferencia para entradas dadas. La estabilidad se examina con las trayectorias completas.
{: .alcance }

## 6.2 Respuestas temporales del DQN de balance
{: #respuestas-temporales }

<span class="origen origen-sim">Simulación</span>

Se analizaron los dos escenarios de la prueba A1. Se conservaron los pesos de **dqn_qube.mat**, el modelo no lineal con los parámetros base de entrenamiento, la cuantización de los encoders y el observador. La planta se integró a 2 ms y el agente seleccionó un voltaje cada 10 ms durante 6 s.

### 6.2.1 Recuperación desde una desviación de 10°

El péndulo inició a $10^\circ$ de la vertical invertida, con el brazo centrado y ambas velocidades nulas. El controlador corrigió el ángulo del péndulo con una excursión transitoria del brazo de aproximadamente **22.62°**. El péndulo se mantuvo cerca de la vertical después del transitorio, mientras que el brazo conservó un pequeño desplazamiento respecto al centro.

![Ángulo del péndulo, ángulo del brazo y voltaje del motor al recuperar el balance desde una desviación inicial de 10 grados]({{ '/assets/images/dqn-a1-desviacion.png' | relative_url }})

Figura 6.1. Prueba A1: recuperación desde una desviación inicial de 10° en el modelo no lineal.
{: .pie-figura }

### 6.2.2 Recuperación ante una perturbación de velocidad

El sistema inició en el equilibrio invertido. En $t=2$ s se añadió un incremento de **2.5 rad/s** a $\dot\alpha$. El DQN recuperó el balance con una excursión del brazo mayor que en el ensayo anterior. En los dos casos, los cambios escalonados de $V_m$ corresponden a la selección entre niveles discretos de voltaje.

![Ángulo del péndulo, ángulo del brazo y voltaje del motor ante una perturbación de velocidad aplicada a los 2 segundos]({{ '/assets/images/dqn-a1-perturbacion.png' | relative_url }})

Figura 6.2. Prueba A1: recuperación ante un incremento de 2.5 rad/s en la velocidad del péndulo en $t=2$ s.
{: .pie-figura }

### 6.2.3 Métricas de los dos ensayos

| Métrica | Desviación inicial de 10° | Perturbación a los 2 s |
|---|---:|---:|
| Máximo absoluto del ángulo del péndulo | 10.00° | 6.52° |
| Máximo absoluto del ángulo del brazo | 22.62° | 36.42° |
| RMS del ángulo del péndulo durante los 6 s | 1.06° | 1.31° |
| Máximo absoluto de voltaje | 6 V | 6 V |
| Tiempo aproximado hasta permanecer en la banda de balance | 0.40 s desde el arranque | 0.66 s desde la perturbación |

Los valores de la tabla proceden de una reproducción numérica del lazo A1. Para medir la recuperación se identificó la entrada a la banda definida por $\lvert\alpha\rvert<3^\circ$ y $\lvert\theta\rvert<15^\circ$ a partir de la cual el sistema permaneció en ella hasta terminar la corrida.
{: .nota }

El incremento de velocidad produjo una excursión del brazo **13.80° mayor** que la desviación inicial, aunque ambos ensayos alcanzaron el mismo máximo de **6 V**. El péndulo presentó un pico angular menor en el ensayo perturbado, pero su RMS durante la corrida aumentó de **1.06° a 1.31°** y el retorno a la banda tomó **0.66 s**. El pico angular representa el alejamiento máximo de la vertical. El RMS incorpora el error de todo el registro y el tiempo de recuperación exige que el brazo y el péndulo vuelvan simultáneamente a sus bandas.

## 6.3 Comparación en el QUBE-Servo 3
{: #qube-fisico }

<span class="origen origen-fisico">Equipo físico</span>

| Controlador | Observación en el laboratorio | Alcance de la evidencia |
|---|---|---|
| **LQR de referencia** | Mantuvo el péndulo en la posición invertida. | Referencia física de balance. |
| **DQN de balance** | El DQN mantuvo el péndulo en la posición invertida en el QUBE-Servo 3. | Balance observado en el equipo físico. |
| **Levantamiento y balance** | El supervisor gestiona la transferencia entre el agente de *swing-up* y el estabilizador al entrar en la región de captura. | El resultado cuantitativo de captura y balance tras la conmutación queda pendiente. |

Las gráficas de la corrida experimental del 1 de diciembre de 2026 muestran el intervalo aproximado de **30.0 a 31.8 s**. En esta ventana, el péndulo se mantiene cerca de la vertical invertida. Se usa $\alpha$ para el ángulo del péndulo, $\theta$ para el ángulo del brazo y $V_m$ para el voltaje del motor.

### 6.3.1 Balance en el equipo físico

![Registro experimental del ángulo del péndulo, el ángulo del brazo y el voltaje del motor]({{ '/assets/images/qube-balance-experimental.jpg' | relative_url }})

Figura 6.3. Respuesta del QUBE-Servo 3 durante el tramo de balance registrado.
{: .pie-figura }

El ángulo del péndulo oscila alrededor de $0^\circ$ y el voltaje medido se mantiene aproximadamente entre **−1 y +1 V** en el intervalo mostrado. La captura presenta como no disponibles el tiempo de subida y el RMS del temblor. La figura documenta el balance observado en la ventana y las señales trazadas.

### 6.3.2 Validación del modelo con el voltaje medido

![Ángulos medidos y estimados por el modelo no lineal al aplicar el voltaje medido]({{ '/assets/images/qube-validacion-modelo.jpg' | relative_url }})

Figura 6.4. Comparación de los ángulos medidos con los del modelo no lineal oficial, alimentado con el voltaje registrado.
{: .pie-figura }

La gráfica reporta un error RMS de **0.75° para el brazo** y **0.73° para el péndulo**. Estas cifras corresponden a la diferencia entre las señales medidas y las del modelo para la prueba con voltaje medido.

### 6.3.3 Comparación en lazo cerrado con la misma red

![Comparación de los ángulos y el voltaje del QUBE físico frente al modelo no lineal con la misma red DQN]({{ '/assets/images/qube-real-vs-modelo-dqn.jpg' | relative_url }})

Figura 6.5. QUBE-Servo 3 real y modelo no lineal oficial bajo la misma política DQN.
{: .pie-figura }

El péndulo permanece cerca de la vertical en ambas trazas. En el tramo mostrado se aprecia una diferencia en la posición del brazo y en la secuencia de voltaje. Esta prueba compara las respuestas en lazo cerrado con la misma red.

### 6.3.4 Voltaje ordenado y voltaje filtrado

![Voltaje ordenado por la red antes del filtro y voltaje filtrado enviado al motor]({{ '/assets/images/qube-voltaje-filtrado.jpg' | relative_url }})

Figura 6.6. Comparación del voltaje ordenado por la red con la señal filtrada enviada al motor.
{: .pie-figura }

Los paneles muestran prácticamente la misma ventana temporal, aunque lleven etiquetas distintas. La figura permite observar cómo se suavizan algunas transiciones del voltaje.

Para comparar cuantitativamente DQN y LQR se requieren registros sincronizados de ambos controladores bajo condiciones equivalentes.
{: .alcance }

## 6.4 Análisis complementario de robustez en simulación
{: #robustez-simulacion }

<span class="origen origen-sim">Simulación</span>

### 6.4.1 Protocolo de sensibilidad a ±2 %

Se realizó un barrido numérico con los **pesos exportados de balance fijos**. Se evaluaron dos conjuntos de referencia, los parámetros base del simulador y los valores del **Cuadro 2** indicados en [Implementación]({{ '/implementacion.html' | relative_url }}#modelo-no-lineal). Para cada conjunto se evaluó el caso sin variaciones, los extremos de −2 % y +2 % de cada uno de los nueve parámetros por separado y un escenario de variación conjunta dentro del intervalo. Se incluyó la gravedad en la evaluación y se recalcularon las inercias cuando cambiaron las masas o longitudes según la formulación del simulador de balance.

Todos los escenarios reutilizaron la misma malla de **81 estados iniciales**, formada por tres niveles de cada componente. El brazo partió de −30°, 0° o +30°, el péndulo de −12°, 0° o +12°, y las velocidades de −1, 0 o +1 rad/s para el brazo y de −2, 0 o +2 rad/s para el péndulo. El escenario conjunto utilizó perturbaciones uniformes independientes con semilla 2026 y los mismos factores relativos para ambas referencias. En total se simularon **3 240 trayectorias** de 5 s.

La simulación conservó la cuantización y la estimación de velocidades, con la acción retenida cada 10 ms y la integración a 2 ms. Se omitió el ruido adicional para aislar la sensibilidad paramétrica. Se contó como éxito si $\lvert\alpha\rvert$ permaneció por debajo de 60° durante toda la corrida y, en los últimos 0.5 s, se cumplieron simultáneamente $\lvert\alpha\rvert<3^\circ$ y $\lvert\theta\rvert<15^\circ$. El ensayo reproduce el lazo numérico de A1. El habilitador angular del montaje de laboratorio pertenece al modelo descrito en Implementación.

### 6.4.2 Resultados del barrido

| Referencia de evaluación | Caso | Éxitos | RMS medio del péndulo en episodios exitosos |
|---|---|---:|---:|
| Base del simulador | Sin variaciones | 74/81 (91.4 %) | 1.442° |
| Base del simulador | Variación conjunta de hasta ±2 % | 74/81 (91.4 %) | 1.455° |
| Valores del Cuadro 2 | Sin variaciones | 69/81 (85.2 %) | 1.592° |
| Valores del Cuadro 2 | Variación conjunta de hasta ±2 % | 69/81 (85.2 %) | 1.602° |

<details class="plegable" markdown="1">
<summary>Ver el resultado de cada parámetro variado por separado (Cuadro 2)</summary>

| Parámetro variado individualmente alrededor del Cuadro 2 | Éxitos con −2 % | Éxitos con +2 % |
|---|---:|---:|
| Resistencia de armadura $R_m$ | 69/81 | 69/81 |
| Constante del motor $k_m$ | 69/81 | 69/81 |
| Masa del brazo $m_r$ | 70/81 | 70/81 |
| Longitud del brazo $L_r$ | 69/81 | 70/81 |
| Amortiguamiento del brazo $D_r$ | 70/81 | 70/81 |
| Masa del péndulo $m_p$ | 69/81 | 70/81 |
| Longitud del péndulo $L_p$ | 71/81 | 70/81 |
| Amortiguamiento del péndulo $D_p$ | 71/81 | 69/81 |
| Gravedad $g$ | 70/81 | 70/81 |

</details>

El barrido individual produjo entre **74 y 75 éxitos** alrededor de la base del simulador y entre **69 y 71** alrededor del Cuadro 2. En la variación conjunta se conservaron exactamente las mismas condiciones iniciales exitosas de cada referencia. El RMS angular aumentó **0.013°** en la base del simulador y **0.010°** en el Cuadro 2. Estos valores corresponden al promedio del RMS de cada episodio exitoso, calculado sobre sus 5 s.

### 6.4.3 Efecto de la condición inicial

| Velocidad inicial del péndulo | Casos por grupo | Éxitos con la base del simulador | Éxitos con el Cuadro 2 |
|---:|---:|---:|---:|
| −2 rad/s | 27 | 23 | 19 |
| 0 rad/s | 27 | 26 | 26 |
| +2 rad/s | 27 | 25 | 24 |
| **Total** | **81** | **74** | **69** |

La tabla compara ambos casos sin variaciones adicionales. Los cinco estados iniciales que pasaron de éxito con la base del simulador a fallo con los valores del Cuadro 2 tenían $\lvert\alpha(0)\rvert=12^\circ$ y $\lvert\dot\alpha(0)\rvert=2$ rad/s. En los cinco, el ángulo y la velocidad tenían el mismo signo, de modo que el péndulo inicialmente se alejaba de la vertical invertida. El cambio de referencia redujo el éxito en **6.2 puntos porcentuales** dentro de la malla evaluada. La coincidencia entre éxito nominal y éxito con variaciones conjuntas se limita a los estados y perturbaciones ensayados.

[Descargar los datos del barrido por escenario (CSV)]({{ '/assets/images/dqn-sensibilidad-2pct.csv' | relative_url }}){: .btn .btn-primary }

### 6.4.4 Alcance para levantamiento y balance

El barrido usa el agente de balance ya entrenado alrededor de la base del simulador con aleatorización paramétrica. Al evaluar en el Cuadro 2 se sustituyeron los valores de sus parámetros dentro de la misma formulación dinámica. Para completar el ensayo formal de la asignatura falta evaluar un agente entrenado específicamente con los parámetros nominales del Cuadro 2 y conservar sus pesos durante las variaciones.

Para cuantificar la robustez del *swing-up*, el ensayo debe iniciar con el péndulo colgante y registrar el instante en que el supervisor transfiere el control. Los indicadores son la proporción de episodios que alcanzan la región de captura, el tiempo hasta la captura, la velocidad de llegada y la proporción que conserva el balance después de conmutar. El barrido reportado cuantifica la robustez del estabilizador en simulación.

## 6.5 Videos del equipo físico
{: #videos }

<span class="origen origen-fisico">Equipo físico</span>

Los dos videos muestran el péndulo del QUBE-Servo 3 controlado por la red. El primero corresponde al control final. El segundo se grabó antes del cuarto entrenamiento de la red y permite comparar el avance entre versiones. La descripción de cada entrenamiento está en el [Anexo A]({{ '/proceso.html' | relative_url }}).

<div class="videos-grid">
  <figure>
    <video controls playsinline preload="metadata" poster="{{ '/assets/images/video-final.jpg' | relative_url }}">
      <source src="{{ '/assets/ResultadoPendulo.mp4' | relative_url }}" type="video/mp4">
    </video>
    <figcaption><strong>Video 6.1.</strong> Control final en el QUBE-Servo 3.</figcaption>
  </figure>
  <figure>
    <video controls playsinline preload="metadata" poster="{{ '/assets/images/video-antes-e4.jpg' | relative_url }}">
      <source src="{{ '/assets/ResultadoAntesCuartoEntrenamiento.mp4' | relative_url }}" type="video/mp4">
    </video>
    <figcaption><strong>Video 6.2.</strong> Resultado en el QUBE-Servo 3 antes del cuarto entrenamiento.</figcaption>
  </figure>
</div>
