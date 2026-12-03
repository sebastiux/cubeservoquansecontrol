---
layout: default
title: "Anexo A. Proceso de diseño"
nav_order: 11
---

# Anexo A. Proceso de diseño y entrenamientos

Este anexo reúne, en orden cronológico, los entrenamientos que se hicieron durante el proyecto. Para cada uno se indica qué se buscaba, qué se observó, qué se concluyó y qué se cambió en el siguiente. Los resultados finales están en la sección [6. Resultados]({{ '/resultados.html' | relative_url }}).

Las cifras llevan su procedencia: <span class="origen origen-sim">Simulación</span> para pruebas numéricas y <span class="origen origen-fisico">Equipo físico</span> para lo observado en el QUBE-Servo 3. Las observaciones en el equipo físico de este anexo son cualitativas, salvo donde se cita una figura.
{: .nota }

<details class="indice" open>
<summary>Contenido de este anexo</summary>
<ul>
  <li><a href="#secuencia">A.1 Secuencia de trabajo</a></li>
  <li><a href="#balance">A.2 Etapas de balance</a></li>
  <li><a href="#levantamiento">A.3 Levantamiento y balance con una sola red</a></li>
  <li><a href="#modelo-oficial">A.4 Modelo no lineal oficial de Quanser</a></li>
  <li><a href="#filtro">A.5 Filtro pasa bajas para proteger el motor</a></li>
  <li><a href="#comparativa">A.6 Comparación de los cuatro entrenamientos de levantamiento</a></li>
  <li><a href="#lecciones">A.7 Criterios que guiaron las decisiones</a></li>
  <li><a href="#reproducir">A.8 Código para reproducir cada etapa</a></li>
</ul>
</details>

## A.1 Secuencia de trabajo
{: #secuencia }

<div class="bitacora">
  <div class="paso descartado">
    <span class="paso-titulo">Imitación de un regulador lineal y ajuste por gradiente</span>
    <p>Primer intento de red de balance, sin aprendizaje por refuerzo. Igualó al regulador de referencia, pero se sustituyó por Q-learning y DQN, que son el enfoque del proyecto.</p>
  </div>
  <div class="paso descartado">
    <span class="paso-titulo">Q-learning tabular</span>
    <p>Mantuvo el péndulo arriba la mayor parte del tiempo, pero con un ciclo límite casi todo-nada. Solo 8 % de éxito con el criterio de balance.</p>
  </div>
  <div class="paso">
    <span class="paso-titulo">DQN de balance</span>
    <p>La primera configuración divergió. Con retornos de varios pasos, red objetivo copiada periódicamente y objetivos acotados alcanzó 98.8 % en validación. Es la red <code>dqn_qube.mat</code> de las secciones 5 y 6.</p>
  </div>
  <div class="paso">
    <span class="paso-titulo">Levantamiento, entrenamiento 1</span>
    <p>Una sola red levanta y balancea. En el equipo subió tras varios intentos y tembló arriba.</p>
  </div>
  <div class="paso">
    <span class="paso-titulo">Levantamiento, entrenamiento 2</span>
    <p>Se aleatorizó lo que el modelo ideal no tenía. En el equipo, con un filtro pasa bajas añadido a la salida, sostuvo el péndulo con una oscilación residual.</p>
  </div>
  <div class="paso">
    <span class="paso-titulo">Levantamiento, entrenamiento 3</span>
    <p>Modelo oficial de Quanser y filtro de 150 rad/s dentro del lazo de entrenamiento. En el equipo fue más suave, pero subía y se caía pronto.</p>
  </div>
  <div class="paso">
    <span class="paso-titulo">Levantamiento, entrenamiento 4</span>
    <p>Se amplió el retardo de lazo considerado y el filtro óptimo pasó a 300 rad/s.</p>
  </div>
</div>

## A.2 Etapas de balance
{: #balance }

### A.2.1 Imitación de un regulador lineal y ajuste por gradiente

<span class="origen origen-descartado">Descartado</span> <span class="origen origen-sim">Simulación</span>

El primer intento entrenó una red de 4-64-64-1 neuronas en dos pasos: imitación del regulador lineal saturado sobre el modelo no lineal, y después un ajuste por gradiente a través de la simulación.

La imitación dio un error cuadrático bajo y, aun así, solo 10 % de éxito. La causa fue un sesgo pequeño de la red en el origen. La ganancia del regulador sobre el ángulo del brazo es de unos 0.32 V/rad, de modo que un sesgo de 0.1 V desplaza el brazo unos 18° en estado estacionario y la prueba falla por la posición del brazo.

La corrección fue hacer la red **impar por construcción**, $u(-x)=-u(x)$, igual que la simetría izquierda-derecha del péndulo. Con eso la salida en el origen es exactamente cero y la imitación igualó al regulador (94.7 % frente a 94.9 % en el mismo conjunto de validación).

Esta línea se abandonó porque no es aprendizaje por refuerzo. De ella se conservó la idea de aprovechar la simetría del péndulo, que los entrenamientos posteriores usan como aumento de datos.

### A.2.2 Q-learning tabular

<span class="origen origen-descartado">Descartado</span> <span class="origen origen-sim">Simulación</span>

El estado se dividió en 7 × 13 × 7 × 11 = 7007 celdas, más finas cerca del equilibrio, con 9 voltajes posibles. Se simularon 512 entornos en paralelo y cada transición se usó también reflejada.

| Medida | Resultado |
|---|---:|
| Episodios en los que el péndulo no cae | ≈ 84 % |
| Éxito con el criterio de balance (péndulo y brazo en su banda) | 11.7 % en validación |
| Éxito en el Monte Carlo de MATLAB (500 casos) | 8.2 % |

La tabla aprendió a sostener el péndulo, pero lo hace alternando voltajes extremos y con oscilaciones amplias del brazo. Con cuatro variables de estado, una malla que quepa en memoria es demasiado gruesa cerca del equilibrio. Por eso se pasó a aproximar la función de valor con una red.

### A.2.3 DQN de balance

<span class="origen origen-sim">Simulación</span>

La primera configuración de DQN, con actualización suave de la red objetivo y cuatro actualizaciones por paso, **divergió**: los valores Q crecieron sin cota (del orden de 10⁵ tras 6 000 pasos) y la política colapsó a elegir siempre ±10 V.

| Cambio | Para qué |
|---|---|
| Retornos de 8 decisiones | Propagar la recompensa 80 ms de una vez. |
| Red objetivo copiada cada 500 actualizaciones | Evitar que el objetivo persiga a la red que se está ajustando. |
| Objetivos acotados al rango de retornos posible | Impedir que un error de arranque se amplifique. |
| Pérdida de Huber y recorte del gradiente | Limitar el efecto de las transiciones cercanas a una caída. |

Con estos cambios la red alcanzó 99.2 % de éxito en validación. Después se sustituyó la estimación de velocidad del entorno por el observador de tercer orden del modelo de laboratorio, integrado igual que en Simulink, y se reentrenó. Esa es la red exportada, con 98.8 % en validación y 99.6 % en el Monte Carlo de MATLAB.

## A.3 Levantamiento y balance con una sola red
{: #levantamiento }

Las secciones 5.3 y 5.4 describen un diseño de dos agentes con un supervisor de transferencia. Los cuatro entrenamientos de este apartado siguen una alternativa más simple: **una sola red** que parte del péndulo colgante, lo levanta y lo mantiene arriba, sin conmutación.
{: .nota }

La red recibe $\sin\alpha$ y $\cos\alpha$ en lugar de $\alpha$, para que no haya salto al pasar por la posición colgante. La velocidad del péndulo se estima dentro del propio bloque de control con el mismo observador de tercer orden, alimentado con el ángulo sin el salto de ±180°. El observador del modelo de laboratorio produce picos de velocidad en ese salto.

### A.3.1 Entrenamiento 1

Red de 5 entradas, dos capas de 256 neuronas y 11 voltajes. Se entrenó con el modelo no lineal del simulador de balance y variaciones de ±15 % en sus parámetros.

| Prueba | Resultado |
|---|---|
| <span class="origen origen-sim">Simulación</span> 1 000 casos con variaciones de ±15 % | 99.7 % de éxito, subida media en 0.83 s |
| <span class="origen origen-sim">Simulación</span> Bloque de Simulink frente a Python, 3 000 pasos | 0 voltajes distintos |
| <span class="origen origen-fisico">Equipo físico</span> Corrida en el QUBE-Servo 3 | Subió tras varios intentos. Arriba, el péndulo osciló entre ±3° y ±8° a unos 13 Hz. |

![Captura del osciloscopio de Simulink con el ángulo del péndulo oscilando alrededor de la vertical]({{ '/assets/images/proceso-e1-osciloscopio-alpha.jpg' | relative_url }}){: .figura-media }

Figura A.1. Entrenamiento 1 en el QUBE-Servo 3: ángulo del péndulo (rad) durante el balance. La oscilación es de unas 13 veces por segundo.
{: .pie-figura }

**Diagnóstico.** En simulación la misma red temblaba 0.3°. Para encontrar la diferencia con el equipo se simuló la red cambiando una sola cosa a la vez:

| Diferencia simulada respecto al modelo | Temblor del péndulo (RMS) | Frecuencia |
|---|---:|---:|
| Ninguna | 0.3° | 1 Hz |
| Fricción seca del brazo | 0.8° a 1.1° | 0.2 a 0.5 Hz |
| Inercia del brazo dividida entre 4 | 1.5°, picos de 4.8° | 16.5 Hz |
| Retardo de 6 ms y motor 1.5 veces más fuerte | 1.8°, picos de 5° | 11 Hz |

Solo una planta que responde más rápido que el modelo reproduce la amplitud y la frecuencia observadas. La fricción produce una deriva lenta del brazo, que no es lo que se vio.

### A.3.2 Entrenamiento 2

Cada episodio usó un QUBE distinto: inercia del brazo entre 0.2 y 1.1 veces la del modelo, motor entre 0.8 y 1.25 veces, retardo de 0 a 8 ms y fricción seca. Además se pasó a 15 voltajes, con niveles finos de ±0.2 V, se penalizaron los cambios bruscos de voltaje y la red recibió el voltaje anterior y dos estimaciones de velocidad (una lenta y una rápida).

| Prueba | Resultado |
|---|---|
| <span class="origen origen-sim">Simulación</span> 1 000 QUBE aleatorios | 99.3 % de éxito, temblor de 0.28° |
| <span class="origen origen-sim">Simulación</span> Brazo con la cuarta parte de la inercia y 4 ms de retardo | Temblor de 0.35° (el entrenamiento 1 daba 1.5°) |
| <span class="origen origen-fisico">Equipo físico</span> Corrida con un filtro pasa bajas de segundo orden (200 rad/s) añadido a la salida | Sostuvo el péndulo de forma estable. Quedó una oscilación residual de tipo todo-nada. |

### A.3.3 Entrenamiento 3

Se cambió la planta de entrenamiento al [modelo oficial de Quanser](#modelo-oficial) y se incluyó el [filtro de salida](#filtro) dentro del lazo de entrenamiento, con el corte de 150 rad/s que resultó óptimo en ese momento. La red recibe también el estado del filtro.

| Prueba | Resultado |
|---|---|
| <span class="origen origen-sim">Simulación</span> 1 000 QUBE aleatorios | 95.9 % de éxito |
| <span class="origen origen-sim">Simulación</span> Modelo oficial sin variaciones | 100 %, subida en 0.76 s |
| <span class="origen origen-fisico">Equipo físico</span> Corrida en el QUBE-Servo 3 | Movimiento más suave, pero el péndulo subía y se caía pronto. |

**Diagnóstico.** Se repitió el método de cambiar una sola cosa a la vez, ahora comparando la red del entrenamiento 2 con el filtro externo frente a la del entrenamiento 3:

| Retardo extra del equipo | Entrenamiento 2 con filtro de 200 rad/s | Entrenamiento 3 (filtro de 150 rad/s) | Entrenamiento 4 (filtro de 300 rad/s) |
|---:|---|---|---|
| 6 ms | Se sostiene | Se sostiene | Se sostiene |
| 10 ms | Se sostiene y oscila 1.3° | Sube y se cae | Se sostiene, 0.40° |
| 14 ms | Se cae | Se cae | Se sostiene, 0.57° |

La inercia, la fuerza del motor, la zona muerta y la fricción seca no distinguen entre las dos redes. El retardo sí, y reproduce lo observado. El filtro de 150 rad/s añade 13 ms y dejaba al lazo sin margen para el retardo del equipo, que por esta prueba se sitúa entre 6 y 14 ms.

<div class="videos-grid">
  <figure>
    <video controls playsinline preload="metadata" poster="{{ '/assets/images/video-antes-e4.jpg' | relative_url }}">
      <source src="{{ '/assets/ResultadoAntesCuartoEntrenamiento.mp4' | relative_url }}" type="video/mp4">
    </video>
    <figcaption><strong>Video A.1.</strong> <span class="origen origen-fisico">Equipo físico</span> Resultado en el QUBE-Servo 3 antes del cuarto entrenamiento.</figcaption>
  </figure>
</div>

### A.3.4 Entrenamiento 4

Se entrenó con retardos extra de 0 a 14 ms y se repitió la selección del filtro con ese rango. El corte óptimo pasó a 300 rad/s.

| Prueba | Resultado |
|---|---|
| <span class="origen origen-sim">Simulación</span> 1 000 QUBE aleatorios | 96.0 % de éxito, subida media en 0.95 s, temblor de 0.57° |
| <span class="origen origen-sim">Simulación</span> Modelo oficial sin variaciones | 100 % |
| <span class="origen origen-sim">Simulación</span> Monte Carlo en MATLAB, 40 casos | 92 % |
| <span class="origen origen-sim">Simulación</span> Bloque de Simulink frente a Python, 3 000 pasos | Diferencia máxima de 0.000001 V |

![Ángulo del péndulo, ángulo del brazo y voltaje durante el levantamiento y el balance simulados con el modelo oficial]({{ '/assets/images/proceso-e4-simulacion.png' | relative_url }})

Figura A.2. Entrenamiento 4 en simulación: levantamiento desde la posición colgante con el modelo oficial (azul) y con 10 ms de retardo extra (rojo).
{: .pie-figura }

## A.4 Modelo no lineal oficial de Quanser
{: #modelo-oficial }

Los dos primeros entrenamientos usaron el modelo del simulador de balance, cuya matriz de inercia aparece en la sección 4.1. Después se localizó el modelo no lineal publicado por Quanser para el QUBE-Servo 3 (*Concept Review: Pendulum State Space Model*, ecuaciones 1.1 a 1.3, en el repositorio *Quanser Academic Resources*).

Las dos formulaciones coinciden término a término salvo en la inercia del brazo:

| Modelo | Inercia en la ecuación del brazo | Aceleración por voltio, linealizado arriba |
|---|---:|---:|
| Oficial de Quanser | $J_r = 2.29\times10^{-4}$ kg·m² | 57 rad/s² por V |
| Simulador de balance | $J_r + m_pL_r^2 = 4.02\times10^{-4}$ kg·m² | 21 rad/s² por V |

El modelo oficial describe un brazo casi tres veces más sensible al voltaje. Esto coincide con el diagnóstico del entrenamiento 1, que había encontrado el temblor del equipo solo al simular un brazo más ligero.

Los entrenamientos 3 y 4 usan el modelo oficial como base y ningún modelo linealizado. La implementación se comprobó de forma independiente con la conservación de la energía: sin voltaje ni fricción, la energía total varía menos de 3 × 10⁻⁶ veces $m_pg\ell$ en 2 s.

## A.5 Filtro pasa bajas para proteger el motor
{: #filtro }

<span class="origen origen-sim">Simulación</span>

La red elige entre voltajes discretos, así que su salida cambia en escalones. Un filtro pasa bajas de segundo orden a la salida suaviza esos escalones, pero añade retraso. La pregunta fue qué corte protege al motor sin perder el control.

### A.5.1 Barrido con una red que no conoce el filtro

Se aplicó cada filtro a la red del entrenamiento 2, que se entrenó sin él.

| Corte del filtro | Retraso | Éxito | Variación del voltaje | Mayor salto de corriente |
|---:|---:|---:|---:|---:|
| Sin filtro | 0 ms | 93 % | 285 V/s | 3.84 A |
| 100 rad/s | 20 ms | 75 % | 47 V/s | 0.29 A |
| 200 rad/s | 10 ms | 81 % | 88 V/s | 0.66 A |
| 400 rad/s | 5 ms | 88 % | 197 V/s | 2.46 A |
| 600 rad/s | 3.3 ms | 88 % | 438 V/s | 5.53 A |

El filtro protege, pero cuesta control, y tiene límites por los dos lados. Por debajo de unos 100 rad/s el retraso tumba el péndulo. Por encima de unos 400 rad/s el filtro, integrado cada 2 ms, deja de proteger.

![Temblor, éxito, variación del voltaje y potencia disipada en función del corte del filtro]({{ '/assets/images/proceso-filtro-barrido.png' | relative_url }})

Figura A.3. Barrido del corte del filtro con una red que no lo conoce, para dos valores de amortiguamiento.
{: .pie-figura }

### A.5.2 Co-diseño: una red entrenada con cada filtro

Se entrenó una red con cada filtro candidato dentro del lazo y se midió cada una con su propio filtro, en los mismos 192 QUBE aleatorios.

![Temblor, éxito y esfuerzo del actuador de las redes entrenadas con cada filtro frente a la red que no lo conoce]({{ '/assets/images/proceso-filtro-codiseno.png' | relative_url }})

Figura A.4. Co-diseño del filtro y la red con retardos de 0 a 6 ms. Entrenar la red con el filtro recupera el control que se pierde al añadirlo después.
{: .pie-figura }

| Retardo de lazo considerado | Corte | Éxito | Temblor | Variación del voltaje | Mayor salto de corriente |
|---|---:|---:|---:|---:|---:|
| 0 a 6 ms | 100 rad/s | 92.7 % | 0.62° | 19 V/s | 0.29 A |
| 0 a 6 ms | **150 rad/s** | **97.9 %** | 0.60° | 42 V/s | 0.51 A |
| 0 a 6 ms | 200 rad/s | 96.4 % | 0.51° | 52 V/s | 0.74 A |
| 0 a 6 ms | 300 rad/s | 95.8 % | 0.53° | 71 V/s | 1.36 A |
| 0 a 14 ms | 150 rad/s | 93.2 % | 0.65° | 33 V/s | 0.48 A |
| 0 a 14 ms | 200 rad/s | 91 a 93 % | 0.55° a 0.64° | 49 a 54 V/s | 1.1 a 1.6 A |
| 0 a 14 ms | **300 rad/s** | **95.8 %** | **0.51°** | 69 V/s | 1.38 A |

**El filtro óptimo depende del retardo del lazo.** Con poco retardo el mejor compromiso fue 150 rad/s. Con el retardo que mostró el equipo, el mejor es 300 rad/s, que es además el que mejor se sostiene en toda la banda de retardo probada. Frente a no filtrar, reduce la variación del voltaje 3.7 veces y el mayor salto de corriente de 3.8 A a 1.4 A.

El filtro protege el motor, pero no reduce el temblor del péndulo. En simulación lo aumenta ligeramente por su retraso.
{: .alcance }

## A.6 Comparación de los cuatro entrenamientos de levantamiento
{: #comparativa }

<div class="tabla-ancha" markdown="1">

| | Entrenamiento 1 | Entrenamiento 2 | Entrenamiento 3 | Entrenamiento 4 |
|---|---|---|---|---|
| Modelo de la planta | Simulador de balance | Simulador de balance | Oficial de Quanser | Oficial de Quanser |
| Entradas de la red | 5 | 8 | 10 | 10 |
| Voltajes disponibles | 11 | 15 | 15 | 15 |
| Inercia del brazo aleatoria | ±15 % | 0.2 a 1.1 veces | 0.7 a 1.9 veces la oficial | 0.7 a 1.9 veces la oficial |
| Retardo extra aleatorio | No | 0 a 8 ms | 0 a 6 ms | 0 a 14 ms |
| Filtro de salida | No | Externo, 200 rad/s | En el lazo, 150 rad/s | En el lazo, 300 rad/s |
| Éxito en simulación | 99.7 % | 99.3 % | 95.9 % | 96.0 % |
| Observación en el equipo | Sube tras varios intentos y tiembla | Se sostiene con el filtro, con oscilación residual | Más suave, pero se cae pronto | No documentada en este anexo |

</div>

Los porcentajes de éxito no son comparables entre columnas: cada entrenamiento se evaluó con su propio conjunto de QUBE aleatorios, y los de los entrenamientos 3 y 4 son más exigentes.
{: .alcance }

## A.7 Criterios que guiaron las decisiones
{: #lecciones }

1. **Comprobar la exportación antes que el control.** Cada red se verificó paso a paso contra Python con el mismo código que se ejecuta en Simulink. Así, un fallo en el equipo no podía deberse a un error de transcripción.
2. **Cuando el equipo no se comporta como la simulación, reproducir el síntoma.** En lugar de reentrenar a ciegas, se simuló cada diferencia posible por separado hasta encontrar la que reproducía la amplitud y la frecuencia observadas. Así se identificaron la inercia del brazo y, después, el retardo.
3. **Aleatorizar lo que no se puede medir.** Las redes se entrenaron con un QUBE distinto en cada episodio dentro de los rangos que el diagnóstico señalaba.
4. **Entrenar con todo lo que estará en el lazo.** El filtro añadido después degradó el control. Incluido en el entrenamiento, la red aprendió a compensarlo.
5. **Aprovechar la simetría.** Cada transición vale también reflejada, lo que duplica los datos y evita sesgos hacia un lado.
6. **Separar lo simulado de lo medido.** Los porcentajes de este anexo proceden de simulación. Las observaciones en el equipo son las que se indican como tales.

## A.8 Código para reproducir cada etapa
{: #reproducir }

El código de los entrenamientos de levantamiento, el estudio del filtro y los diagnósticos está en el repositorio técnico [sebastiux/cubeservoquansecontrol](https://github.com/sebastiux/cubeservoquansecontrol).

| Etapa | Archivo |
|---|---|
| Modelo oficial de Quanser | `python/qube_model_oficial.py`, `matlab/qube_dinamica_oficial.m` |
| Entorno y entrenamiento de levantamiento | `python/rl_env_swingup.py`, `python/train_dqn_swingup.py` |
| Barrido y co-diseño del filtro | `python/analisis_filtro.py` |
| Diagnóstico por diferencias aisladas | `python/diagnostico_robustez.py` |
| Bloque de control de Simulink | `matlab/dqn_swingup_block.m` |
| Prueba en MATLAB sin Simulink | `matlab/prueba_swingup_modelo_no_lineal.m` |
| Registro y análisis de una corrida del equipo | `matlab/analizar_corrida.m` |
| Redes exportadas | `models/dqn_swingup_qube.mat` y `models/dqn_swingup_v2_qube.mat` a `v4` |
