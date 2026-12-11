// NAVEGACION: matemática pura (sin VEX) para moverse por coordenadas de la cancha. La usan el robot y las pruebas.
//
// Cancha (igual que la web): origen en la esquina interior inferior izquierda vista desde el público, X a la derecha,
// Y hacia el fondo. Distancias en cm. Ángulos en radianes por dentro (en grados solo en datos y pantallas),
// 0 = +X, positivo antihorario, continuos (no saltan de 359 a 0).
#pragma once
#include <math.h>

// Datos de la ruta (los genera herramientas/traducir_a_cancha.py en ruta_cancha.h).
namespace cancha {
enum class tipo_tramo { adelante, atras, giro, pausa };
struct punto {
  float x_cm, y_cm, velocidad_cm_s;
};
struct tramo {
  tipo_tramo tipo;
  int primero, cantidad;   // puntos (adelante/atras)
  float rumbo_grados;      // giro: ángulo de la cancha al que se gira
  int pausa_ms;            // pausa
  float brazo_grados;      // a dónde va el brazo durante el tramo (desde abajo)
  bool garra_cerrada;
};
}

namespace navegacion {

const double pi = 3.14159265358979323846;
inline double radianes(double grados) { return grados * pi / 180; }
inline double grados(double rad) { return rad * 180 / pi; }
inline double limitar(double v, double a, double b) { return v < a ? a : v > b ? b : v; }

// Lleva un ángulo a (-pi, pi]: el giro más corto.
inline double normalizar(double a) {
  a = fmod(a + pi, 2 * pi);
  if (a <= 0) a += 2 * pi;
  return a - pi;
}

struct pose {
  double x, y, rumbo;
};

// LADOS DE INICIO: la ruta se grabó desde una pared; para empezar en otra se gira k cuartos de vuelta
// (antihorario) alrededor del centro de la cancha. Paredes: 0 abajo (público), 1 derecha, 2 fondo, 3 izquierda.
struct xy {
  double x, y;
};
inline xy girar_lado(double x, double y, int cuartos, double lado_cm) {
  const double c = lado_cm / 2, dx = x - c, dy = y - c;
  switch (((cuartos % 4) + 4) % 4) {
    case 1: return {c - dy, c + dx};
    case 2: return {c - dx, c - dy};
    case 3: return {c + dy, c - dx};
    default: return {x, y};
  }
}
// Ángulo hacia el centro de la cancha desde cada pared: así se coloca el robot (espalda contra la pared).
inline double rumbo_hacia_centro(int pared) { return radianes(90 + 90 * (((pared % 4) + 4) % 4)); }

// ODOMETRÍA: el ángulo lo da el inercial (o los encoders) y lo avanzado el promedio de los dos lados. Se avanza
// con el ángulo a mitad del ciclo, que es exacto si el robot dobló mientras avanzaba.
inline pose avanzar(pose p, double avance_cm, double rumbo_nuevo) {
  const double medio = (p.rumbo + rumbo_nuevo) / 2;
  return {p.x + avance_cm * cos(medio), p.y + avance_cm * sin(medio), rumbo_nuevo};
}

// PERSECUCIÓN PURA: el robot apunta a un punto de la ruta que está "adelanto" cm más adelante y dobla con la
// curvatura que lo lleva hasta él. Si lo empujan o patina, el siguiente ciclo ya apunta desde donde quedó: la
// ruta se corrige sola. Para ir marcha atrás se hace la cuenta con el robot "volteado".
struct seguimiento {
  int cercano;          // índice del punto de la ruta más cercano (solo avanza)
  double curvatura;     // 1/cm, + = a la izquierda del frente con que se avanza
  double error_rumbo;   // rad, ángulo hacia el punto objetivo respecto al frente del robot
  double restante_cm;   // lo que falta de ruta
  double desvio_cm;     // qué tan lejos está el robot de la ruta
  double velocidad_ref; // velocidad grabada en ese punto (cm/s)
  bool termino;
  bool paso_desviado;   // el final quedó atrás pero el robot está lejos de la línea: NO es llegada
};

inline seguimiento perseguir(const xy* ruta, const float* velocidades, int n, int desde, pose robot, bool atras,
                             double adelanto_cm, double tolerancia_lateral_cm = 5) {
  seguimiento s = {desde, 0, 0, 0, 0, velocidades[desde], false, false};
  // Punto más cercano, buscando solo hacia adelante para no regresar a una parte ya recorrida.
  double mejor = 1e18;
  for (int i = desde; i < n && i < desde + 40; i++) {
    const double d = hypot(ruta[i].x - robot.x, ruta[i].y - robot.y);
    if (d < mejor) mejor = d, s.cercano = i;
  }
  s.desvio_cm = mejor;
  s.velocidad_ref = velocidades[s.cercano];
  s.restante_cm = mejor;
  for (int i = s.cercano; i + 1 < n; i++) s.restante_cm += hypot(ruta[i + 1].x - ruta[i].x, ruta[i + 1].y - ruta[i].y);
  // Punto objetivo: el primero de la ruta a más de "adelanto" del robot; si no hay, el final.
  int objetivo = n - 1;
  for (int i = s.cercano; i < n; i++)
    if (hypot(ruta[i].x - robot.x, ruta[i].y - robot.y) >= adelanto_cm) { objetivo = i; break; }
  const double frente = robot.rumbo + (atras ? pi : 0);
  const double dx = ruta[objetivo].x - robot.x, dy = ruta[objetivo].y - robot.y;
  const double adelante = dx * cos(frente) + dy * sin(frente), izquierda = -dx * sin(frente) + dy * cos(frente);
  const double d2 = dx * dx + dy * dy;
  s.curvatura = d2 > 1e-6 ? 2 * izquierda / d2 : 0;
  s.error_rumbo = d2 > 1e-6 ? atan2(izquierda, adelante) : 0;
  // Terminó al llegar al final, o al pasarlo SOLO si quedó cerca de la línea del último tramo. Pasarlo lejos de la
  // línea no es llegar: se avisa (paso_desviado) para corregir hacia el punto final.
  if (objetivo == n - 1) {
    double lateral = hypot(dx, dy);
    if (n >= 2) {
      const double ux = ruta[n - 1].x - ruta[n - 2].x, uy = ruta[n - 1].y - ruta[n - 2].y, largo = hypot(ux, uy);
      if (largo > 1e-6) lateral = fabs((robot.x - ruta[n - 1].x) * uy - (robot.y - ruta[n - 1].y) * ux) / largo;
    }
    s.termino = hypot(dx, dy) < 2.5 || (adelante < 0 && lateral < tolerancia_lateral_cm);
    s.paso_desviado = !s.termino && adelante < 0;
  }
  return s;
}

// Tanque: con velocidad v (cm/s, siempre >= 0 sobre el frente con que se avanza) y curvatura k, cada lado va a
// v (1 -+ k·vía/2). Marcha atrás, el robot "volteado" tiene los lados cambiados y todo en negativo.
inline void lados_tanque(double v, double curvatura, double via_cm, bool atras, double& izquierda, double& derecha) {
  const double a = v * (1 - curvatura * via_cm / 2), b = v * (1 + curvatura * via_cm / 2);
  if (atras) izquierda = -b, derecha = -a;
  else izquierda = a, derecha = b;
}

// ATASCO U OBSTÁCULO, con tres señales:
//   - choque: el inercial siente un golpe (cambio brusco de aceleración) -> de inmediato;
//   - ruedas frenadas: se pide avanzar y casi no giran;
//   - empujando: se pide avanzar y los motores jalan mucha corriente. Es la que detecta un cono fijo cuando las
//     omni patinan y siguen girando (los encoders no lo notan). Solo cuenta yendo casi recto, porque al girar un
//     tanque también jala mucha corriente.
class detector_atasco {
 public:
  explicit detector_atasco(double tiempo_s = .25) : limite_(tiempo_s) {}
  void reiniciar() { tiempo_ = 0; golpes_ = 0; gracia_ = 0; }
  bool actualizar(double pedido_cm_s, double medido_cm_s, double corriente_a, double limite_corriente_a, bool casi_recto,
                  double choque_g, double limite_choque_g, double dt) {
    // Primeros 0.20 s del tramo: dejar pasar el impulso inicial de arranque sin falsos positivos de choque.
    gracia_ += dt;
    // Desde 4 cm/s: también protege maniobras lentas (antes exigía 15 cm/s y las dejaba sin vigilancia).
    const bool pide = fabs(pedido_cm_s) > 4;
    if (gracia_ > .20) {
      golpes_ = pide && choque_g > limite_choque_g ? golpes_ + 1 : 0;
      if (golpes_ >= 2 || (pide && choque_g > limite_choque_g * 1.5)) return true;
    } else {
      golpes_ = 0;
    }
    // Frenado relativo a lo pedido: a 6 cm/s, medir 1 cm/s ya es estar frenado.
    const bool frenado = fabs(medido_cm_s) < fmax(1.5, .3 * fabs(pedido_cm_s));
    const bool empuja = casi_recto && corriente_a > limite_corriente_a;
    tiempo_ = pide && (frenado || empuja) ? tiempo_ + dt : 0;
    return tiempo_ >= limite_;
  }

 private:
  double limite_, tiempo_ = 0, gracia_ = 0;
  int golpes_ = 0;
};
}
