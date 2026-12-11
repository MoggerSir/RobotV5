#pragma once
#include <math.h>

namespace manejo {

const double zona_muerta = .08;
const double factor_doblar = .6;
const double aceleracion_por_segundo = 2.5 / .6;

inline double limitar(double valor, double minimo, double maximo) {
  return valor < minimo ? minimo : valor > maximo ? maximo : valor;
}

inline double reescalar(double magnitud) { return limitar((magnitud - zona_muerta) / (1 - zona_muerta), 0, 1); }

struct palancas {
  double adelante, doblar, girar;
};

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

inline lados mezclar(const palancas& p) {
  const double doblar = factor_doblar * limitar(p.doblar, -1, 1);
  const double izquierda = p.adelante - doblar - p.girar, derecha = p.adelante + doblar + p.girar;
  const double mayor = fmax(1, fmax(fabs(izquierda), fabs(derecha)));
  return {izquierda / mayor, derecha / mayor};
}

inline double acercar(double actual, double pedido, double segundos) {
  const double paso = aceleracion_por_segundo * segundos;
  return actual < pedido ? fmin(pedido, actual + paso) : fmax(pedido, actual - paso);
}
}
