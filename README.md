# Modelación en Espacio de Estados y Control de Doble Lazo PD de un Péndulo Invertido sobre Carro

![MATLAB](https://img.shields.io/badge/MATLAB-R2024b+-0076A8?style=flat&logo=mathworks&logoColor=white)
![Simulink](https://img.shields.io/badge/Simulink-State_Space_&_PD-orange?style=flat)

Modelamiento matemático en espacio de estados, análisis espectral de polos y ceros, y diseño de controladores Proporcional-Derivativo (PD) desacoplados para estabilizar un **péndulo invertido sobre carro** en **MATLAB/Simulink**.

---

## 1. Archivos del Repositorio

* **`pid1.m`**: Script de inicialización en MATLAB que define los parámetros físicos del carro y la varilla (*M*, *m*, *b*, *I*, *g*, *l*) y calcula las matrices linealizadas en espacio de estados (*A*, *B*, *C*, *D*).
* **`pid1simv2.slx`**: Modelo en Simulink que implementa la planta mediante un bloque *State-Space*, la arquitectura de control de doble lazo PD (`PID_angulo` y `PID_posición`) y el registro temporal en *Scope*.
* **`img/`**: Capturas del diagrama de bloques en Simulink y de la respuesta temporal de los estados.

---

## 2. Modelado Dinámico y Caracterización Espectral

El sistema consiste en una varilla rígida articulada sobre un carro móvil impulsado por una fuerza horizontal *F*. Su dinámica linealizada en torno al equilibrio vertical (`θ = 0`) se expresa mediante el vector de estados `x = [x, ẋ, θ, θ̇]ᵀ`:

> **dx/dt = A·x + B·F**  
> **y = C·x + D·F**

### Parámetros Físicos del Sistema

| Parámetro | Símbolo | Valor | Unidad |
| :--- | :---: | :---: | :---: |
| Masa del carro | *M* | 0,5 | kg |
| Masa del péndulo | *m* | 0,2 | kg |
| Longitud del pivote al centro de masa | *l* | 0,3 | m |
| Inercia centroidal del péndulo | *I* | 0,006 | kg·m² |
| Fricción viscosa del carro | *b* | 0,1 | N·s/m |
| Aceleración de gravedad | *g* | 9,81 | m/s² |

### Propiedades Estructurales de la Planta

* **Inestabilidad en lazo abierto:** La matriz *A* presenta un polo real positivo en `s ≈ +6,76 rad/s` (para `b = 0`), lo que hace que la varilla caiga ante cualquier perturbación si no existe realimentación activa.
* **Cero de fase no mínima:** La función de transferencia de posición `X(s)/F(s)` posee un cero en el semiplano derecho ubicado en **`z_RHP = +√(g / l) ≈ +5,72 rad/s`**. Este cero impone una **respuesta inversa** física: para desplazar el carro hacia una referencia positiva (`+x`), el controlador debe impulsarlo inicialmente en sentido contrario (`-x`) para inclinar la varilla hacia adelante antes de acelerar hacia la meta.

---

## 3. Arquitectura de Control en Simulink

Un lazo único sobre el ángulo estabiliza la varilla, pero deja la posición horizontal sin control, provocando que el carro derive indefinidamente sobre el riel. Para gobernar ambas variables con una única fuerza *F*, se implementó una suma de dos controladores PD paralelos con filtro pasa-bajo derivativo (`N = 100`) y ganancia integral nula (`Ki = 0`) para preservar el margen de fase y evitar saturación (*integral windup*):

> **F(t) = PD_ángulo(0 - θ(t)) + PD_posición(x_ref(t) - x(t))**

| Lazo de Control | Señal de Error | *Kp* | *Ki* | *Kd* | Filtro *N* | Función en el Sistema |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **`PID_angulo`** | `e_θ = 0 - θ` | `40` | `0` | `8` | `100` | Lazo rápido de estabilización vertical y amortiguamiento angular. |
| **`PID_posición`** | `e_x = x_ref - x` | `-2` | `0` | `-3` | `100` | Seguimiento de posición; ganancias negativas compensan el cero de fase no mínima. |

![Diagrama de Bloques en Simulink](img/diagrama_simulink.png)

---

## 4. Resultados de Simulación

El protocolo de evaluación parte con una perturbación angular inicial de `θ₀ = 0,1 rad` (`5,73°`) en `t = 0 s` y aplica un escalón de posición de `x_ref = 1 m` en `t = 1 s`:

![Respuesta Temporal en Scope](img/resultados_scope.png)

| Métrica Evaluada | Valor Obtenido | Interpretación Física y de Control |
| :--- | :---: | :--- |
| **Recuperación angular inicial** | 0,35 s | Estabilización dentro de `±0,5°` gracias a la rápida autoridad de `Kp = 40`. |
| **Respuesta inversa de posición** | -0,16 m | Retroceso inicial impuesto por el cero de fase no mínima para inclinar la varilla. |
| **Ángulo máximo ante escalón** | 22° (0,384 rad) | Opera en el límite superior de validez de la aproximación lineal (`sin θ ≈ θ`). |
| **Sobrepaso máximo de posición** | 40% (1,40 m) | Asociado a los polos dominantes lentos del lazo externo (`-0,45 ± 0,74j`). |
| **Tiempo de asentamiento (±2%)** | 9,8 s | Tiempo transcurrido tras el escalón en `t = 1 s` hasta estabilizarse en `1 m`. |
| **Fuerza máxima requerida** | 284 N | Pico instantáneo en `t = 1 s` (`84 N` en `t = 0 s`; `< 55 N` durante el resto). |

---

## 5. Instrucciones de Ejecución

1. Clonar el repositorio y abrir **MATLAB** en la carpeta raíz del proyecto.
2. Ejecutar `pid1.m` para cargar en el *Workspace* los parámetros físicos y las matrices *A*, *B*, *C*, *D*.
3. Abrir `pid1simv2.slx` en **Simulink** y presionar **Run** (`Stop Time = 10`).

---

## Autora

* **Leticia Zapata Acevedo** - Estudiante Ingeniería Civil Eléctrica, Facultad de Ciencias Físicas y Matemáticas (FCFM), Universidad de Chile.
