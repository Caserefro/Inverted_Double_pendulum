# Teoría del Péndulo Invertido y Control LQR

## Introducción al Problema del Carro-Péndulo
El péndulo invertido sobre un carro (Cart-Pole) es un problema clásico de referencia en la teoría de control. El sistema consta de un péndulo de oscilación libre montado sobre un carro motorizado. El carro está restringido a un movimiento lineal a lo largo de un riel. El objetivo es estabilizar el péndulo en su posición de equilibrio vertical e inestable mientras se mantiene el carro dentro de los límites físicos del riel.

## Representación en el Espacio de Estados
Para controlar el sistema, primero definimos su estado matemático. La dinámica del carro-péndulo se puede describir completamente mediante cuatro variables de estado en un instante dado:

1. **$x$**: Posición del carro (metros)
2. **$\dot{x}$ o $v$**: Velocidad del carro (m/s)
3. **$\theta$**: Ángulo del péndulo (radianes)
4. **$\dot{\theta}$ o $\omega$**: Velocidad angular del péndulo (rad/s)

Definimos el vector de estado $X$:

$$
X = \begin{bmatrix} x \\ \dot{x} \\ \theta \\ \dot{\theta} \end{bmatrix}
$$

Cerca del punto de equilibrio vertical ($\theta \approx 0$), las ecuaciones no lineales de movimiento pueden ser linealizadas en una forma estándar de espacio de estados:

$$
\dot{X} = A X + B u
$$

Donde $A$ es la matriz dinámica del sistema, $B$ es la matriz de entrada y $u$ es nuestra entrada de control (PWM del motor).

## Regulador Cuadrático Lineal (LQR)
El Regulador Cuadrático Lineal es una estrategia de control óptimo. Calcula la entrada de control óptima $u$ que minimiza una función de costo cuadrática $J$:

$$
J = \int_{0}^{\infty} (X^T Q X + u^T R u) dt
$$

- **Matriz $Q$**: Penaliza los errores de estado (ej. si queremos evitar severamente que el ángulo caiga, aumentamos el peso dentro de $Q$ para el estado $\theta$).
- **Matriz $R$**: Penaliza el esfuerzo de control (ej. si queremos ahorrar energía o evitar que los motores se saturen, aumentamos la penalización en $R$).

Al resolver la Ecuación Algebraica de Riccati fuera de línea, LQR proporciona una matriz óptima de ganancias de retroalimentación $K = [K_x, K_v, K_\theta, K_\omega]$. En el sistema embebido, la ley de control se convierte en una simple suma ponderada:

$$
u = -K X = -(K_x x + K_v \dot{x} + K_\theta \theta + K_\omega \dot{\theta})
$$

### Agregando un Integrador
Un controlador LQR puro puede sufrir de un error de estado estacionario (ej. deriva) debido a la fricción, dinámicas no modeladas o un riel desnivelado. Para corregir esto, se agrega un estado Integrador al sistema, acumulando el error de posición en el tiempo para forzar que el carro regrese exactamente al centro del riel.

---

## Implementación en el Código del ESP32

En el firmware del ESP32, las variables de estado físico se actualizan continuamente utilizando los codificadores (encoders) de los motores y el sensor de ángulo magnético SPI. Durante el modo `STATE_BALANCE`, el algoritmo LQR se aplica directamente.

A continuación, se muestra el fragmento de código exacto de `Inverted_Double_pendulum.ino` que demuestra el bucle de retroalimentación LQR y el integrador:

```cpp
else if (sysState.pen_state == STATE_BALANCE) {
  // EL INTEGRADOR: Acumular el error de posición del carro en el tiempo
  x_integral += (x * Config::Hardware::DT);
  x_integral = constrain(x_integral, -Config::LQR::IntLimit, Config::LQR::IntLimit);

  // 1. Calcular los términos individuales de retroalimentación LQR (u = -KX)
  debug_term_theta = Config::LQR::Kth * theta;
  debug_term_w = Config::LQR::Kw * w;
  
  // Para mover el carro hacia el centro, primero debemos inclinar el palo hacia el centro.
  // Para inclinar el palo hacia el centro, debemos acelerar el carro LEJOS del centro.
  // ¡Por lo tanto, Kx, Kv e IntK deben tener un signo OPUESTO a Kth y Kw!
  debug_term_x = -Config::LQR::Kx * x;
  debug_term_v = -Config::LQR::Kv * v;
  debug_term_integral = -Config::LQR::IntK * x_integral;

  // 2. Sumar para obtener la salida de control total
  debug_control = debug_term_theta 
                  + debug_term_w 
                  + debug_term_x 
                  + debug_term_v
                  + debug_term_integral;

  // ... (Los límites suaves de riel y la compensación de fricción se aplican después)
```

Al sumar las variables de estado ponderadas, el ESP32 calcula exactamente la salida `debug_control` necesaria para mantener el sistema perfectamente equilibrado en tiempo real.
