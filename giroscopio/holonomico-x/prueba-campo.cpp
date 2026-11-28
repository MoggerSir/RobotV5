#include <cassert>
#include <cmath>
#include <cstdio>

struct movimiento_plano { double adelante, izquierda; };
movimiento_plano rotar(movimiento_plano m, double a) {
  return {m.adelante * cos(a) - m.izquierda * sin(a), m.adelante * sin(a) + m.izquierda * cos(a)};
}

int main() {
  const double angulos[] = {0, 45, 90, 180, 270, 359, 720 + 90, -90};
  const double pedidos[][3] = {
      {100, 0, 0}, {-100, 0, 0}, {0, 100, 0}, {0, -100, 0}, {70, 70, 0}, {-70, 70, 0}, {100, 0, 60}, {50, -80, -100}};
  int casos = 0;
  for (double grados : angulos)
    for (auto& p : pedidos) {
      const double rumbo = grados * M_PI / 180;
      const double adelante = -p[0], lateral = p[1];
      const movimiento_plano en_robot = rotar({-adelante, -lateral}, rumbo);
      double a = -en_robot.adelante, l = -en_robot.izquierda, g = p[2];
      double di = a + l + g, dd = a - l - g, ti = a - l + g, td = a + l - g;
      const double mayor = fmax(fmax(fabs(di), fabs(dd)), fmax(fabs(ti), fabs(td)));
      const double f = mayor > 100 ? 100 / mayor : 1;
      di *= f; dd *= f; ti *= f; td *= f;
      assert(fabs(di) <= 100.0001 && fabs(dd) <= 100.0001 && fabs(ti) <= 100.0001 && fabs(td) <= 100.0001);
      const double ra = (di + dd + ti + td) / 4, rl = (di - dd - ti + td) / 4, rg = (di - dd + ti - td) / 4;
      const movimiento_plano en_cancha = rotar({-ra, -rl}, -rumbo);
      assert(fabs(en_cancha.adelante - p[0] * f) < 1e-6);
      assert(fabs(-en_cancha.izquierda - p[1] * f) < 1e-6);
      assert(fabs(rg - p[2] * f) < 1e-6);
      casos++;
    }
  movimiento_plano r = rotar({100, 0}, M_PI / 2);
  assert(fabs(r.adelante) < 1e-9 && fabs(r.izquierda - 100) < 1e-9);
  assert(fabs(rotar({100, 0}, 359 * M_PI / 180).izquierda - rotar({100, 0}, -1 * M_PI / 180).izquierda) < 1e-9);
  struct { double grados, frente, derecha, x, y; } recorridos[] = {
      {0, 100, 0, 0, 100}, {90, 100, 0, 100, 0}, {180, 100, 0, 0, -100}, {270, 0, 50, 0, 50}, {45, 100, 0, 70.71, 70.71}};
  for (auto& c : recorridos) {
    const double a = -c.frente / sqrt(2), l = c.derecha / sqrt(2);
    const double d[4] = {a + l, a - l, a - l, a + l};
    const double adelante_codigo = (d[0] + d[1] + d[2] + d[3]) / 4 * M_SQRT2, lateral_codigo = (d[0] - d[1] - d[2] + d[3]) / 4 * M_SQRT2;
    const movimiento_plano paso = rotar({-adelante_codigo, -lateral_codigo}, -c.grados * M_PI / 180);
    assert(fabs(-paso.izquierda - c.x) < 0.01 && fabs(paso.adelante - c.y) < 0.01);
  }
  printf("OK %d casos + odometria\n", casos);
}
