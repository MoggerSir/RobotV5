#include <cassert>
#include <cstdio>
#include <limits>
#include "navegador.h"

using namespace navegacion;

struct obstaculo {
  double x, y, radio, hasta_s;
};

class tanque_simulado : public plataforma {
 public:
  pose real;
  double reloj = 0, ruedas[2] = {0, 0}, velocidad[2] = {0, 0}, pedido[2] = {0, 0}, inercial_cero = 1.234;
  obstaculo bloqueo = {0, 0, 0, -1};
  bool lados_cambiados = false, empujando = false, golpe = false;
  double inercial_hasta = 1e9;
  bool lectura_invalida = false;
  double peor_desvio = 0;
  xy ruta[1024];
  int cuantos = 0;
  void cargar_ruta(int pared) {
    const int cuartos = ((pared - cancha::lado_grabado) % 4 + 4) % 4;
    const xy inicio = girar_lado(cancha::inicio_x_cm, cancha::inicio_y_cm, cuartos, cancha::lado_cm);
    ruta[cuantos++] = inicio;
    for (int i = 0; i < cancha::cantidad_tramos; i++) {
      const cancha::tramo& t = cancha::tramos[i];
      if (t.tipo != cancha::tipo_tramo::adelante && t.tipo != cancha::tipo_tramo::atras) continue;
      for (int k = 0; k < t.cantidad; k++) {
        const cancha::punto& p = cancha::puntos[t.primero + k];
        ruta[cuantos++] = girar_lado(p.x_cm, p.y_cm, cuartos, cancha::lado_cm);
      }
    }
  }
  static double a_segmento(double x, double y, xy a, xy b) {
    const double ux = b.x - a.x, uy = b.y - a.y, largo = ux * ux + uy * uy;
    const double f = largo > 0 ? limitar(((x - a.x) * ux + (y - a.y) * uy) / largo, 0, 1) : 0;
    return hypot(x - a.x - f * ux, y - a.y - f * uy);
  }

  double segundos() override { return reloj; }
  void esperar_ciclo() override {
    const double dt = .01, via = 2 * (13.5 / 2 - 1.1) * 2.54;
    double movido[2];
    for (int l = 0; l < 2; l++) {
      velocidad[l] += (limitar(pedido[lados_cambiados ? 1 - l : l], -80, 80) - velocidad[l]) * dt / .05;
      movido[l] = velocidad[l] * dt;
      ruedas[l] += movido[l];
    }
    const double avance = (movido[0] + movido[1]) / 2, giro = (movido[1] - movido[0]) / (via * 1.3);
    pose siguiente = avanzar(real, avance, real.rumbo + giro);
    const double fx = siguiente.x + 18 * cos(siguiente.rumbo), fy = siguiente.y + 18 * sin(siguiente.rumbo);
    const double antes = hypot(real.x + 18 * cos(real.rumbo) - bloqueo.x, real.y + 18 * sin(real.rumbo) - bloqueo.y);
    const bool choca = reloj < bloqueo.hasta_s && hypot(fx - bloqueo.x, fy - bloqueo.y) < bloqueo.radio &&
                       hypot(fx - bloqueo.x, fy - bloqueo.y) < antes;
    golpe = choca && !empujando;
    empujando = choca;
    if (choca) siguiente = {real.x, real.y, siguiente.rumbo};
    real = siguiente;
    reloj += dt;
    double cerca = 1e9;
    for (int i = 0; i + 1 < cuantos; i++) cerca = fmin(cerca, a_segmento(real.x, real.y, ruta[i], ruta[i + 1]));
    if (cuantos > 1) peor_desvio = fmax(peor_desvio, cerca);
  }
  double avance_cm() override { return (ruedas[0] + ruedas[1]) / 2; }
  double rumbo_medido() override {
    return lectura_invalida ? std::numeric_limits<double>::quiet_NaN() : real.rumbo + inercial_cero;
  }
  double giro_maximo = 0, aceleracion_giro_maxima = 0, giro_previo = 0;
  void mandar_lados(double izquierda, double derecha) override {
    pedido[0] = izquierda, pedido[1] = derecha;
    const double giro = grados((derecha - izquierda) / (2 * (13.5 / 2 - 1.1) * 2.54));
    giro_maximo = fmax(giro_maximo, fabs(giro));
    aceleracion_giro_maxima = fmax(aceleracion_giro_maxima, fabs(giro - giro_previo) / .01);
    giro_previo = giro;
  }
  void frenar() override { pedido[0] = pedido[1] = velocidad[0] = velocidad[1] = giro_previo = 0; }
  double corriente_tren() override { return empujando ? 1.9 : .9; }
  double choque_g() override { return golpe ? 1.2 : .05; }
  bool hay_inercial() override { return reloj < inercial_hasta; }
  void mover_brazo(double) override {}
  void poner_garra(bool) override {}
  bool seguir() override { return reloj < 300; }
};

static xy final_esperado(int pared) {
  const int cuartos = ((pared - cancha::lado_grabado) % 4 + 4) % 4;
  return girar_lado(cancha::fin_x_cm, cancha::fin_y_cm, cuartos, cancha::lado_cm);
}

static tanque_simulado colocar(int pared) {
  tanque_simulado t;
  const int cuartos = ((pared - cancha::lado_grabado) % 4 + 4) % 4;
  const xy inicio = girar_lado(cancha::inicio_x_cm, cancha::inicio_y_cm, cuartos, cancha::lado_cm);
  t.real = {inicio.x, inicio.y, rumbo_hacia_centro(pared)};
  t.cargar_ruta(pared);
  return t;
}

int main() {
  assert(fabs(cancha::lado_cm - 373.38) < 1e-9);
  ajustes a;
  const char* nombres[] = {"abajo", "derecha", "fondo", "izquierda"};
  for (int pared = 0; pared < 4; pared++) {
    tanque_simulado t = colocar(pared);
    navegador n(t, a);
    n.ejecutar(pared, false);
    const xy fin = final_esperado(pared);
    const double error = hypot(t.real.x - fin.x, t.real.y - fin.y);
    printf("pared %d (%s): se aleja de la ruta hasta %.1f cm, termina a %.1f cm del final en %.1f s, %d recuperaciones\n",
           pared, nombres[pared], t.peor_desvio, error, t.reloj, (int)n.recuperaciones);
    printf("  giro pedido: maximo %.0f grados/s, aceleracion de giro maxima %.0f grados/s2\n", t.giro_maximo,
           t.aceleracion_giro_maxima);
    assert(t.giro_maximo <= 101 && t.aceleracion_giro_maxima <= 301);
    const int cuartos = ((pared - cancha::lado_grabado) % 4 + 4) % 4;
    const double rumbo_final = radianes(cancha::fin_rumbo_grados) + cuartos * pi / 2;
    assert(fabs(grados(normalizar(t.real.rumbo - rumbo_final))) < 3);
    assert(error < 4 && n.recuperaciones == 0 && t.peor_desvio < 4);
  }

  for (int pared = 0; pared < 2; pared++) {
    tanque_simulado t = colocar(pared);
    const int cuartos = ((pared - cancha::lado_grabado) % 4 + 4) % 4;
    int indice_largo = 0;
    for (int i = 1; i < cancha::cantidad_tramos; ++i)
      if (cancha::tramos[i].cantidad > cancha::tramos[indice_largo].cantidad) indice_largo = i;
    const cancha::tramo& largo = cancha::tramos[indice_largo];
    assert(largo.cantidad >= 2);
    const cancha::punto& p = cancha::puntos[largo.primero + largo.cantidad / 2];
    const xy cono = girar_lado(p.x_cm, p.y_cm, cuartos, cancha::lado_cm);
    t.bloqueo = {cono.x, cono.y, 8, 1e9};
    ajustes a_cono = a;
    a_cono.intentos = 3;
    navegador n(t, a_cono);
    n.ejecutar(pared);
    const xy fin = final_esperado(pared);
    const double error = hypot(t.real.x - fin.x, t.real.y - fin.y);
    printf("cono fijo (pared %d): %d rodeos, termina a %.1f cm del final en %.1f s\n", pared, (int)n.recuperaciones,
           error, t.reloj);
    assert(n.recuperaciones >= 1 && n.recuperaciones <= 6 && error < 10 && t.reloj < 120);
  }
  const double cortes[] = {0, 1.25};
  for (double hasta : cortes) {
    tanque_simulado t = colocar(0);
    t.inercial_hasta = hasta;
    navegador n(t, a);
    n.ejecutar(0, false);
    assert(t.reloj <= hasta + .011 && t.pedido[0] == 0 && t.pedido[1] == 0);
  }
  {
    tanque_simulado t = colocar(0);
    t.lectura_invalida = true;
    navegador n(t, a);
    n.ejecutar(0, false);
    assert(t.reloj == 0 && t.pedido[0] == 0 && t.pedido[1] == 0);
  }

  {
    tanque_simulado t = colocar(0);
    t.lados_cambiados = true;
    navegador n(t, a);
    n.ejecutar(0);
    const xy fin = final_esperado(0);
    const double error = hypot(t.real.x - fin.x, t.real.y - fin.y);
    printf("lados cambiados: detectado %s, termina a %.1f cm del final\n", n.giro_invertido ? "si" : "NO", error);
    assert(n.giro_invertido && error < 8);
  }
  printf("OK navegacion\n");
}
