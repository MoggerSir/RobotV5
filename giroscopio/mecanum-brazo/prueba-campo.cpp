#include <cassert>
#include <cmath>
#include <cstdio>

struct movimiento_plano { double adelante, izquierda; };
movimiento_plano rotar(movimiento_plano m, double a) {
  return {m.adelante * cos(a) - m.izquierda * sin(a), m.adelante * sin(a) + m.izquierda * cos(a)};
}

int main() {
  const double angulos[] = {0, 45, 90, 110, 180, 270, 359, 720 + 90, -90};
  const double pedidos[][3] = {
      {100, 0, 0}, {-100, 0, 0}, {0, 100, 0}, {0, -100, 0}, {70, 70, 0}, {-70, 70, 0}, {100, 0, 60}, {50, -80, -100}};
  int casos = 0;
  for (double grados : angulos)
    for (auto& p : pedidos) {
      const double rumbo = grados * M_PI / 180;
      const movimiento_plano en_robot = rotar({p[0], -p[1]}, rumbo);
      const double adelante = -(-en_robot.izquierda), lateral = en_robot.adelante;
      const double g = p[2];
      double di = adelante + lateral + g, dd = adelante - lateral - g, ti = adelante - lateral + g, td = adelante + lateral - g;
      const double mayor = fmax(fmax(fabs(di), fabs(dd)), fmax(fabs(ti), fabs(td)));
      const double f = mayor > 100 ? 100 / mayor : 1;
      di *= f; dd *= f; ti *= f; td *= f;
      const double a = (di + dd + ti + td) / 4, l = (di - dd - ti + td) / 4, rg = (di - dd + ti - td) / 4;
      const movimiento_plano en_cancha = rotar({l, a}, -rumbo);
      assert(fabs(en_cancha.adelante - p[0] * f) < 1e-6);
      assert(fabs(-en_cancha.izquierda - p[1] * f) < 1e-6);
      assert(fabs(rg - g * f) < 1e-6);
      casos++;
    }
  printf("OK %d casos\n", casos);
}
