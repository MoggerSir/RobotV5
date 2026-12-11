// Prueba en la PC del manejo: g++ -std=c++11 -Iinclude pruebas/prueba_manejo.cpp -o /tmp/m && /tmp/m
// Los casos repiten lo que se probó en el simulador web con el control simulado.
#include <cassert>
#include <cstdio>
#include "manejo.h"

using namespace manejo;

static bool cerca(double a, double b) { return fabs(a - b) < 1e-9; }

int main() {
  // Palanca izquierda adelante a fondo: los dos lados a 1 (recto).
  lados l = mezclar(leer_palancas(100, 0, 0));
  assert(cerca(l.izquierda, 1) && cerca(l.derecha, 1));
  // Atrás: los dos a -1.
  l = mezclar(leer_palancas(-100, 0, 0));
  assert(cerca(l.izquierda, -1) && cerca(l.derecha, -1));
  // Palanca izquierda solo a la izquierda: gira a la izquierda al 60 % (izquierdo atrás, derecho adelante).
  l = mezclar(leer_palancas(0, -100, 0));
  assert(cerca(l.izquierda, -.6) && cerca(l.derecha, .6));
  // Adelante y un poco a la izquierda: curva, el lado derecho más rápido; nada pasa de 1.
  l = mezclar(leer_palancas(100, -60, 0));
  assert(l.derecha > l.izquierda && l.izquierda > 0 && l.derecha <= 1);
  // Palanca derecha a la derecha: gira en su sitio a la derecha (lados opuestos).
  l = mezclar(leer_palancas(0, 0, 100));
  assert(cerca(l.izquierda, 1) && cerca(l.derecha, -1));
  // Zona muerta: menos de 8 % no mueve; apenas pasarla da casi 0 (sin salto).
  l = mezclar(leer_palancas(7, 3, 7));
  assert(l.izquierda == 0 && l.derecha == 0);
  assert(mezclar(leer_palancas(9, 0, 0)).izquierda < .02);
  // Todo a fondo a la vez: se reduce en proporción, el más rápido queda en 1.
  l = mezclar(leer_palancas(100, 0, -100));
  assert(cerca(l.derecha, 1) && cerca(l.izquierda, 0));
  // Rampa: de 0 a fondo en 0.24 s, como la web (2.5 m/s² hasta 0.6 m/s), en pasos de 10 ms.
  double lado = 0;
  int ciclos = 0;
  while (lado < 1) { lado = acercar(lado, 1, .01); ciclos++; }
  assert(ciclos >= 24 && ciclos <= 25);  // 0.24 s (un ciclo más por redondeo)
  assert(cerca(acercar(.5, 0, .01), .5 - .01 * 2.5 / .6));  // frena con la misma rampa
  printf("OK manejo: recto, atras, doblar, curva, giro en su sitio, zona muerta, saturacion y rampa de 0.24 s\n");
}
