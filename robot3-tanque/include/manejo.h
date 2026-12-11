// MANEJO DEL TANQUE: la misma matemática que el simulador web (Simulador-3D.html, moveTank), sin VEX, para que el
// robot físico se maneje igual que el de la web. Se prueba en la PC con pruebas/prueba_manejo.cpp.
//
// Todo va en fracciones de la velocidad máxima (-1 a 1). Positivo: adelante, y giro a la izquierda.
#pragma once
#include <math.h>

namespace manejo {

const double zona_muerta = .08;      // igual que la web: lo que la palanca se mueve sin querer
const double factor_doblar = .6;     // la palanca izquierda de lado dobla al 60 % de un giro completo
// Rampa de los lados: la web acelera 2.5 m/s² hasta 0.6 m/s, o sea llega a fondo en 0.24 s.
const double aceleracion_por_segundo = 2.5 / .6;

inline double limitar(double valor, double minimo, double maximo) {
  return valor < minimo ? minimo : valor > maximo ? maximo : valor;
}

// Después de la zona muerta la salida vuelve a empezar en 0 y llega a 1 a fondo: sin saltos.
inline double reescalar(double magnitud) { return limitar((magnitud - zona_muerta) / (1 - zona_muerta), 0, 1); }

struct palancas {
  double adelante, doblar, girar;  // -1 a 1; doblar y girar positivos = a la izquierda
};

// Palancas del control V5 (-100 a 100: Axis3 arriba +, Axis4 derecha +, Axis1 derecha +) al pedido del robot.
// La palanca izquierda se trata como un solo vector (zona muerta circular), igual que en la web.
inline palancas leer_palancas(int eje3, int eje4, int eje1) {
  const double x = eje4 / 100.0, y = eje3 / 100.0, r = eje1 / 100.0;
  const double magnitud = sqrt(x * x + y * y);
  const double escala = magnitud > 0 ? reescalar(magnitud) / magnitud : 0;
  const double giro = (r > 0 ? 1 : -1) * reescalar(fabs(r));
  return {limitar(y * escala, -1, 1), -limitar(x * escala, -1, 1), -giro};
}

struct lados {
  double izquierda, derecha;
};

// Tanque: lados iguales avanza, distintos dobla, opuestos gira en su sitio. Si un lado pasa de 1, los dos se
// reducen en la misma proporción para conservar la curva.
inline lados mezclar(const palancas& p) {
  const double doblar = factor_doblar * limitar(p.doblar, -1, 1);
  const double izquierda = p.adelante - doblar - p.girar, derecha = p.adelante + doblar + p.girar;
  const double mayor = fmax(1, fmax(fabs(izquierda), fabs(derecha)));
  return {izquierda / mayor, derecha / mayor};
}

// Cada lado se acerca a lo pedido con aceleración limitada (como un motor V5 en modo velocidad con rampa).
inline double acercar(double actual, double pedido, double segundos) {
  const double paso = aceleracion_por_segundo * segundos;
  return actual < pedido ? fmin(pedido, actual + paso) : fmax(pedido, actual - paso);
}
}
