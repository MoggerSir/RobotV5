// LOCALIZACIÓN: mapa geométrico de la cancha, trazado de rayos para los sensores de distancia y un filtro de
// Kalman extendido (EKF) sobre [x, y, rumbo]. Matemática pura (sin VEX): la usan el robot y las pruebas.
//
// Por qué un EKF de 3 estados y no algo más grande: el inercial ya da el rumbo con poco ruido, los encoders el
// avance, y los dos sensores de distancia solo ven paredes y estructuras fijas. Con eso la posición es observable
// cuando un sensor ve una pared (corrige la distancia a esa pared) y el rumbo casi no necesita corrección. Estados
// extra (sesgos, patinaje) no serían observables con estos sensores. Un filtro de partículas costaría ~100 veces más
// por ciclo sin ganar precisión aquí.
#pragma once
#include <math.h>

namespace localizacion {

const double pi = 3.14159265358979323846;

inline double normalizar(double a) {
  a = fmod(a + pi, 2 * pi);
  if (a <= 0) a += 2 * pi;
  return a - pi;
}

// MAPA: cancha cuadrada (paredes en x = 0, x = lado, y = 0, y = lado) y estructuras fijas circulares (goals). Las
// piezas de juego NO están en el mapa: se mueven, así que nunca sirven de referencia.
struct estructura {
  double x, y, radio, alto;  // cm; el sensor solo la ve si va montado más bajo que "alto"
};

struct mapa {
  double lado = 373.38;   // medida física de la cancha de la universidad
  static const int capacidad = 16;  // 9 goals de Override + espacio para otras canchas
  estructura fijas[capacidad];
  int cuantas = 0;
  bool agregar(const estructura& e) {
    if (cuantas >= capacidad) return false;
    fijas[cuantas++] = e;
    return true;
  }
};

enum class tipo_choque { nada, pared, estructura };

struct impacto {
  double distancia;
  tipo_choque tipo;
  int cual;  // pared 0-3 (abajo, derecha, fondo, izquierda) o índice de estructura
  double coseno;  // qué tan de frente pega el rayo (1 = perpendicular a la superficie)
};

// Trazado de un rayo desde (px, py) con ángulo a: lo primero que tocaría a la altura del sensor. O(paredes + estructuras).
inline impacto trazar(const mapa& m, double px, double py, double a, double altura, double alcance) {
  impacto mejor = {alcance, tipo_choque::nada, -1, 0};
  const double c = cos(a), s = sin(a);
  // Paredes: 0 abajo (y=0), 1 derecha (x=lado), 2 fondo (y=lado), 3 izquierda (x=0).
  const double limites[4] = {0, m.lado, m.lado, 0};
  for (int k = 0; k < 4; k++) {
    const bool vertical = k == 1 || k == 3;
    const double comp = vertical ? c : s;
    if (fabs(comp) < 1e-9) continue;
    const double d = (limites[k] - (vertical ? px : py)) / comp;
    if (d > 0 && d < mejor.distancia) mejor = {d, tipo_choque::pared, k, fabs(comp)};
  }
  for (int i = 0; i < m.cuantas; i++) {
    const estructura& e = m.fijas[i];
    if (altura >= e.alto) continue;
    const double fx = px - e.x, fy = py - e.y, b = fx * c + fy * s, cc = fx * fx + fy * fy - e.radio * e.radio;
    const double disc = b * b - cc;
    if (disc < 0) continue;
    const double d = -b - sqrt(disc);
    if (d > 0 && d < mejor.distancia) {
      const double hx = px + d * c - e.x, hy = py + d * s - e.y;
      mejor = {d, tipo_choque::estructura, i, fabs((hx * c + hy * s) / e.radio)};
    }
  }
  return mejor;
}

// Montaje de un sensor respecto al centro del robot: adelante, izquierda (cm), ángulo (rad, + izquierda), altura (cm).
struct montaje {
  double adelante, izquierda, angulo, altura;
};

// Dónde está el sensor y hacia dónde apunta, dada la pose del robot: p_s = p + R(θ)·d, θ_s = θ + φ.
inline void pose_sensor(double x, double y, double rumbo, const montaje& s, double& sx, double& sy, double& angulo) {
  sx = x + s.adelante * cos(rumbo) - s.izquierda * sin(rumbo);
  sy = y + s.adelante * sin(rumbo) + s.izquierda * cos(rumbo);
  angulo = rumbo + s.angulo;
}

inline impacto esperado(const mapa& m, double x, double y, double rumbo, const montaje& s, double alcance) {
  double sx, sy, a;
  pose_sensor(x, y, rumbo, s, sx, sy, a);
  return trazar(m, sx, sy, a, s.altura, alcance);
}

// EKF sobre [x, y, θ] con matrices fijas de 3x3 (sin memoria dinámica).
struct ekf {
  double x[3] = {0, 0, 0};
  double P[3][3] = {{0}};

  void iniciar(double px, double py, double rumbo, double sigma_xy, double sigma_rumbo) {
    x[0] = px, x[1] = py, x[2] = rumbo;
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) P[i][j] = 0;
    P[0][0] = P[1][1] = sigma_xy * sigma_xy;
    P[2][2] = sigma_rumbo * sigma_rumbo;
  }

  // PREDICCIÓN con lo que avanzaron los encoders (ds) y lo que giró el inercial (dθ), integrando con el rumbo a mitad
  // del paso. Q crece con lo recorrido (patinaje, diámetro de rueda) y con el giro (deriva del inercial).
  // "extra" multiplica el ruido de avance: se sube cuando hay choque o patinaje para desconfiar de los encoders.
  void predecir(double ds, double dtheta, double ruido_avance, double ruido_giro, double extra = 1) {
    const double medio = x[2] + dtheta / 2, c = cos(medio), s = sin(medio);
    x[0] += ds * c;
    x[1] += ds * s;
    x[2] += dtheta;
    const double F[3][3] = {{1, 0, -ds * s}, {0, 1, ds * c}, {0, 0, 1}};
    double FP[3][3], nueva[3][3];
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) {
        FP[i][j] = 0;
        for (int k = 0; k < 3; k++) FP[i][j] += F[i][k] * P[k][j];
      }
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) {
        nueva[i][j] = 0;
        for (int k = 0; k < 3; k++) nueva[i][j] += FP[i][k] * F[j][k];
      }
    const double qa = pow(ruido_avance * extra * fabs(ds), 2) + 1e-4, qg = pow(ruido_giro * fabs(dtheta), 2) + 1e-8;
    // El ruido de avance va a lo largo del rumbo; un poco de lateral por patinaje.
    nueva[0][0] += qa * c * c + .1 * qa * s * s;
    nueva[1][1] += qa * s * s + .1 * qa * c * c;
    nueva[0][1] += .9 * qa * c * s;
    nueva[1][0] += .9 * qa * c * s;
    nueva[2][2] += qg;
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) P[i][j] = (nueva[i][j] + nueva[j][i]) / 2;  // simétrica
  }

  // ACTUALIZACIÓN escalar z = h(x) + v, con Jacobiano H (1x3). Rechaza por distancia de Mahalanobis: ν²/S > umbral
  // (chi-cuadrado, 1 grado de libertad: 6.63 = 99 %). Covarianza con la forma de Joseph para no perder la simetría
  // ni la positividad. Devuelve la distancia de Mahalanobis al cuadrado (o -1 si se rechazó).
  double actualizar(double innovacion, const double H[3], double R, double umbral_chi2 = 6.63) {
    double PH[3];
    for (int i = 0; i < 3; i++) PH[i] = P[i][0] * H[0] + P[i][1] * H[1] + P[i][2] * H[2];
    const double S = H[0] * PH[0] + H[1] * PH[1] + H[2] * PH[2] + R;
    if (!(S > 0)) return -1;
    const double d2 = innovacion * innovacion / S;
    if (d2 > umbral_chi2) return -1;
    double K[3];
    for (int i = 0; i < 3; i++) K[i] = PH[i] / S;
    for (int i = 0; i < 3; i++) x[i] += K[i] * innovacion;
    // Joseph: P = (I - K H) P (I - K H)^T + K R K^T
    double A[3][3], AP[3][3], nueva[3][3];
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) A[i][j] = (i == j ? 1 : 0) - K[i] * H[j];
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) {
        AP[i][j] = 0;
        for (int k = 0; k < 3; k++) AP[i][j] += A[i][k] * P[k][j];
      }
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) {
        nueva[i][j] = K[i] * R * K[j];
        for (int k = 0; k < 3; k++) nueva[i][j] += AP[i][k] * A[j][k];
      }
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) P[i][j] = (nueva[i][j] + nueva[j][i]) / 2;
    return d2;
  }

  double sigma_posicion() const { return sqrt(fmax(P[0][0], P[1][1])); }
};

// Ruido del sensor de distancia VEX (KB): ±15 mm bajo 200 mm, ~5 % arriba. Se usa la mitad como desviación estándar
// y se castiga el ángulo de incidencia (un rayo rasante mide peor). PROVISIONAL hasta medirlo con la herramienta de
// calibración.
inline double ruido_distancia(double cm, double coseno) {
  const double base = cm < 20 ? .75 : .025 * cm;
  return base / fmax(.3, coseno);
}

enum class uso_lectura { sin_dato, corrigio, rechazada_mahalanobis, rechazada_incidencia, posible_obstaculo, fuera_de_mapa };

// Usa una lectura de distancia contra el mapa. Si lo medido es bastante MENOR que lo esperado no se corrige la pose:
// puede ser una pieza, otro robot o un obstáculo (se avisa como posible_obstaculo). Solo corrige con paredes y
// estructuras fijas, con el rayo pegando razonablemente de frente y si la innovación es consistente con la
// incertidumbre (Mahalanobis). El Jacobiano se saca por diferencias finitas sobre el mismo trazado de rayos.
inline uso_lectura usar_lectura(ekf& f, const mapa& m, const montaje& s, double medido_cm, double alcance,
                                double& esperado_cm, double inflar_ruido = 1) {
  const impacto e = esperado(m, f.x[0], f.x[1], f.x[2], s, alcance);
  esperado_cm = e.distancia;
  if (e.tipo == tipo_choque::nada) return uso_lectura::fuera_de_mapa;
  if (e.coseno < .5) return uso_lectura::rechazada_incidencia;
  // Lecturas seguidas contra la misma pared NO son independientes (comparten error de montaje y de la pared):
  // se infla su ruido para que mil lecturas no valgan como mil pruebas distintas.
  const double sigma = ruido_distancia(medido_cm, e.coseno) * inflar_ruido;
  if (medido_cm < e.distancia - fmax(10.0, 4 * sigma + 3 * f.sigma_posicion())) return uso_lectura::posible_obstaculo;
  double H[3];
  const double paso[3] = {.5, .5, .002};
  for (int k = 0; k < 3; k++) {
    double xs[3] = {f.x[0], f.x[1], f.x[2]};
    xs[k] += paso[k];
    const impacto e2 = esperado(m, xs[0], xs[1], xs[2], s, alcance);
    // Si al moverse un poco el rayo cambia de superficie, la medición es ambigua: no se usa.
    if (e2.tipo != e.tipo || e2.cual != e.cual) return uso_lectura::rechazada_incidencia;
    H[k] = (e2.distancia - e.distancia) / paso[k];
  }
  return f.actualizar(medido_cm - e.distancia, H, sigma * sigma) < 0 ? uso_lectura::rechazada_mahalanobis
                                                                      : uso_lectura::corrigio;
}

// DISTANCIA DE FRENADO: d = v²/(2a) + v·latencia + margen. Si un obstáculo inesperado está más cerca que esto delante
// del frente del robot, hay que frenar ya.
inline double distancia_seguridad(double v_cm_s, double desaceleracion, double latencia_s, double margen_cm) {
  const double v = fabs(v_cm_s);
  return v * v / (2 * desaceleracion) + v * latencia_s + margen_cm;
}
}
