#include <cassert>
#include <cstdio>
#include "manejo.h"

using namespace manejo;

static bool cerca(double a, double b) { return fabs(a - b) < 1e-9; }

int main() {
  lados l = mezclar(leer_palancas(100, 0, 0));
  assert(cerca(l.izquierda, 1) && cerca(l.derecha, 1));
  l = mezclar(leer_palancas(-100, 0, 0));
  assert(cerca(l.izquierda, -1) && cerca(l.derecha, -1));
  l = mezclar(leer_palancas(0, -100, 0));
  assert(cerca(l.izquierda, -.6) && cerca(l.derecha, .6));
  l = mezclar(leer_palancas(100, -60, 0));
  assert(l.derecha > l.izquierda && l.izquierda > 0 && l.derecha <= 1);
  l = mezclar(leer_palancas(0, 0, 100));
  assert(cerca(l.izquierda, 1) && cerca(l.derecha, -1));
  l = mezclar(leer_palancas(7, 3, 7));
  assert(l.izquierda == 0 && l.derecha == 0);
  assert(mezclar(leer_palancas(9, 0, 0)).izquierda < .02);
  l = mezclar(leer_palancas(100, 0, -100));
  assert(cerca(l.derecha, 1) && cerca(l.izquierda, 0));
  double lado = 0;
  int ciclos = 0;
  while (lado < 1) { lado = acercar(lado, 1, .01); ciclos++; }
  assert(ciclos >= 24 && ciclos <= 25);
  assert(cerca(acercar(.5, 0, .01), .5 - .01 * 2.5 / .6));
  printf("OK manejo: recto, atras, doblar, curva, giro en su sitio, zona muerta, saturacion y rampa de 0.24 s\n");
}
