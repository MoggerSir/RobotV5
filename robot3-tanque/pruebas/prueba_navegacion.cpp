// Prueba en la PC del autónomo por coordenadas: g++ -std=c++11 -O1 -Iinclude pruebas/prueba_navegacion.cpp -o /tmp/n && /tmp/n
// Corre el MISMO navegador que el robot (include/navegador.h) sobre un tanque simulado en la cancha real (373.38 cm):
//   - cada lado llega a la velocidad pedida con ~50 ms de retraso y no pasa de 80 cm/s (200 rpm, ruedas de 3");
//   - al girar las ruedas patinan: el robot gira 30 % menos de lo que dirían los encoders;
//   - el inercial mide el ángulo real; los encoders, lo que giran las ruedas (con error de escala opcional);
//   - contra un obstáculo las omni PATINAN (los encoders cuentan, el robot no avanza, sube la corriente y el inercial
//     siente el golpe) o, en otro modo, las ruedas se FRENAN sin subir la corriente;
//   - sensores de distancia que miden sobre la pose REAL (paredes, goals y el obstáculo) a ~30 Hz con ruido gaussiano
//     de semilla fija. El navegador nunca ve la pose real: solo encoders, inercial, corriente y distancias.
#include <cassert>
#include <cstdio>
#include <limits>
#include "navegador.h"

using namespace navegacion;

struct obstaculo {
  double x, y, radio, hasta_s;  // el robot no puede entrar en el círculo (medido a su frente), hasta ese segundo
};

// Ruido reproducible: generador congruencial + Box-Muller.
struct azar {
  unsigned long long estado;
  explicit azar(unsigned long long semilla) : estado(semilla * 2654435761ULL + 1) {}
  double uniforme() {
    estado = estado * 6364136223846793005ULL + 1442695040888963407ULL;
    return ((estado >> 11) + .5) / 9007199254740992.0;
  }
  double normal() { return sqrt(-2 * log(uniforme())) * cos(2 * pi * uniforme()); }
};

class tanque_simulado : public plataforma {
 public:
  ajustes a;
  localizacion::mapa mundo = mapa_override(373.38, cancha::lado_cm);
  pose real = {0, 0, 0};
  double reloj = 0, ruedas[2] = {0, 0}, velocidad[2] = {0, 0}, pedido[2] = {0, 0}, inercial_cero = 1.234;
  double escala_encoder = 1, fuerza_motor = 1;
  obstaculo bloqueo = {0, 0, 0, -1};
  bool ruedas_frenan = false;  // contra el obstáculo: true = ruedas frenadas sin subir corriente; false = patinan
  bool lados_cambiados = false, empujando = false, golpe = false;
  int golpes = 0;
  double inercial_hasta = 1e9, sensores_hasta[2] = {-1, -1}, ultima_muestra[2] = {-1, -1}, valor[2] = {0, 0};
  bool lectura_invalida = false;
  azar ruido{1};
  double peor_desvio = 0;
  xy ruta[1024];
  int cuantos = 0;

  static double a_segmento(double x, double y, xy a, xy b) {
    const double ux = b.x - a.x, uy = b.y - a.y, largo = ux * ux + uy * uy;
    const double f = largo > 0 ? limitar(((x - a.x) * ux + (y - a.y) * uy) / largo, 0, 1) : 0;
    return hypot(x - a.x - f * ux, y - a.y - f * uy);
  }

  double segundos() override { return reloj; }
  void esperar_ciclo() override {
    const double dt = .01, via = 2 * (13.5 / 2 - 1.1) * 2.54;
    double movido[2];
    const double ff = reloj < bloqueo.hasta_s ? hypot(real.x + 18 * cos(real.rumbo) - bloqueo.x,
                                                      real.y + 18 * sin(real.rumbo) - bloqueo.y) : 1e9;
    const bool contra = ruedas_frenan && empujando;
    for (int l = 0; l < 2; l++) {
      velocidad[l] += (limitar(pedido[lados_cambiados ? 1 - l : l], -80, 80) * fuerza_motor - velocidad[l]) * dt / .05;
      if (contra && velocidad[l] > 0) velocidad[l] = 0;  // ruedas frenadas contra el obstáculo (no patinan)
      movido[l] = velocidad[l] * dt;
      ruedas[l] += movido[l] * escala_encoder;  // los encoders cuentan aunque patine
    }
    const double avance = (movido[0] + movido[1]) / 2, giro = (movido[1] - movido[0]) / (via * 1.3);
    pose siguiente = avanzar(real, avance, real.rumbo + giro);
    const double fx = siguiente.x + 18 * cos(siguiente.rumbo), fy = siguiente.y + 18 * sin(siguiente.rumbo);
    const double dist = hypot(fx - bloqueo.x, fy - bloqueo.y);
    const bool choca = reloj < bloqueo.hasta_s && dist < bloqueo.radio && dist < ff;
    golpe = choca && !empujando && !ruedas_frenan;
    if (golpe) golpes++;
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
  double giro_maximo = 0, aceleracion_giro_maxima = 0, giro_previo = 0;  // grados/s y grados/s² pedidos
  void mandar_lados(double izquierda, double derecha) override {
    pedido[0] = izquierda, pedido[1] = derecha;
    const double giro = grados((derecha - izquierda) / (2 * (13.5 / 2 - 1.1) * 2.54));
    giro_maximo = fmax(giro_maximo, fabs(giro));
    aceleracion_giro_maxima = fmax(aceleracion_giro_maxima, fabs(giro - giro_previo) / .01);
    giro_previo = giro;
  }
  void frenar() override { pedido[0] = pedido[1] = velocidad[0] = velocidad[1] = giro_previo = 0; }
  double corriente_tren() override { return empujando && !ruedas_frenan ? 1.9 : .9; }
  double choque_g() override { return golpe ? 1.2 : .05; }
  bool hay_inercial() override { return reloj < inercial_hasta; }
  void mover_brazo(double) override {}
  void poner_garra(bool) override {}
  bool seguir() override { return reloj < 300; }

  // Sensor de distancia sobre la pose REAL: paredes, goals y el obstáculo (alto como un cono), muestra nueva ~30 Hz.
  lectura_distancia distancia(int k) override {
    if (reloj >= sensores_hasta[k]) return {false, false, false, 0};
    const bool nueva = reloj - ultima_muestra[k] >= .033;
    if (nueva) {
      ultima_muestra[k] = reloj;
      const localizacion::montaje& m = k == 0 ? a.sensor_frente : a.sensor_lado;
      double sx, sy, ang;
      localizacion::pose_sensor(real.x, real.y, real.rumbo, m, sx, sy, ang);
      localizacion::mapa con_obstaculo = mundo;
      if (reloj < bloqueo.hasta_s) con_obstaculo.agregar({bloqueo.x, bloqueo.y, 8, 30});
      const localizacion::impacto e = localizacion::trazar(con_obstaculo, sx, sy, ang, m.altura, 400);
      valor[k] = e.distancia + ruido.normal() * localizacion::ruido_distancia(e.distancia, 1);
    }
    const bool valida = valor[k] > 2 && valor[k] < 200;
    return {true, valida, nueva && valida, valor[k]};
  }
};

static int cuartos_de(int pared) { return ((pared - cancha::lado_grabado) % 4 + 4) % 4; }

static xy final_esperado(const navegador& n, int pared) {
  return n.a_cancha(cancha::fin_x_cm, cancha::fin_y_cm, cuartos_de(pared));
}

// Coloca el robot en su pose inicial real (con errores opcionales) y carga la ruta para medir el desvío.
static void colocar(tanque_simulado& t, const navegador& n, int pared, bool con_sensores, double error_x = 0,
                    double error_y = 0) {
  t.real = n.pose_inicial(pared);
  t.real.x += error_x, t.real.y += error_y;
  t.sensores_hasta[0] = t.sensores_hasta[1] = con_sensores ? 1e9 : -1;
  t.cuantos = 0;
  t.ruta[t.cuantos++] = {t.real.x, t.real.y};
  for (int i = 0; i < cancha::cantidad_tramos; i++) {
    const cancha::tramo& tr = cancha::tramos[i];
    if (tr.tipo != cancha::tipo_tramo::adelante && tr.tipo != cancha::tipo_tramo::atras) continue;
    for (int k = 0; k < tr.cantidad; k++)
      t.ruta[t.cuantos++] = n.a_cancha(cancha::puntos[tr.primero + k].x_cm, cancha::puntos[tr.primero + k].y_cm,
                                       cuartos_de(pared));
  }
}

struct corrida {
  double error_final, peor_desvio, segundos;
  int recuperaciones, fallidos, golpes, correcciones;
  const char* estado;
};

static corrida correr(int pared, bool con_sensores, double error_x = 0, double error_y = 0, double escala = 1,
                      unsigned semilla = 1, obstaculo obs = {0, 0, 0, -1}, bool frenan = false) {
  tanque_simulado t;
  t.ruido = azar(semilla);
  t.escala_encoder = escala;
  t.bloqueo = obs;
  t.ruedas_frenan = frenan;
  navegador n(t, t.a);
  colocar(t, n, pared, con_sensores, error_x, error_y);
  n.ejecutar(pared);
  const xy fin = final_esperado(n, pared);
  return {hypot(t.real.x - fin.x, t.real.y - fin.y), t.peor_desvio, t.reloj, n.recuperaciones, n.tramos_fallidos,
          t.golpes, n.correcciones, n.estado};
}

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);
  const char* nombres[] = {"abajo", "derecha", "fondo", "izquierda"};

  // 1. Las 4 paredes, sin y con sensores de distancia.
  for (int con = 0; con < 2; con++)
    for (int pared = 0; pared < 4; pared++) {
      const corrida c = correr(pared, con);
      printf("%s sensores, pared %d (%s): fin a %.1f cm, se aleja hasta %.1f cm, %.1f s, %d correcciones, %s\n",
             con ? "con" : "sin", pared, nombres[pared], c.error_final, c.peor_desvio, c.segundos, c.correcciones,
             c.estado);
      assert(c.error_final < 8 && c.peor_desvio < 12 && c.recuperaciones == 0 && c.fallidos == 0);
    }

  // 2. Monte Carlo (semillas fijas): error inicial de colocación de hasta ±8 cm y encoders con error de escala de
  // hasta ±6 %. Compara el error final sin y con sensores de distancia.
  double suma_sin = 0, suma_con = 0, peor_sin = 0, peor_con = 0;
  const int N = 12;
  for (int i = 0; i < N; i++) {
    azar r(100 + i);
    const double ex = (r.uniforme() * 2 - 1) * 8, ey = (r.uniforme() * 2 - 1) * 8, esc = 1 + (r.uniforme() * 2 - 1) * .06;
    const corrida sin = correr(i % 4, false, ex, ey, esc, 7 + i), con = correr(i % 4, true, ex, ey, esc, 7 + i);
    suma_sin += sin.error_final * sin.error_final, suma_con += con.error_final * con.error_final;
    peor_sin = fmax(peor_sin, sin.error_final), peor_con = fmax(peor_con, con.error_final);
  }
  printf("Monte Carlo (%d): error final RMS sin sensores %.1f cm (peor %.1f), con sensores %.1f cm (peor %.1f)\n", N,
         sqrt(suma_sin / N), peor_sin, sqrt(suma_con / N), peor_con);
  assert(sqrt(suma_con / N) < sqrt(suma_sin / N));  // los sensores deben mejorar, no empeorar

  // 3. Cono fijo en la ruta. Sin sensores: lo detecta al chocar y lo rodea. Con sensor frontal: lo ve y frena ANTES.
  {
    tanque_simulado base;
    navegador n(base, base.a);
    int mas_largo = 0;  // el tramo hacia adelante con más puntos: el cono va a la mitad de su recorrido
    for (int i = 0; i < cancha::cantidad_tramos; i++)
      if (cancha::tramos[i].tipo == cancha::tipo_tramo::adelante &&
          cancha::tramos[i].cantidad > cancha::tramos[mas_largo].cantidad) mas_largo = i;
    const cancha::tramo& largo = cancha::tramos[mas_largo];
    const cancha::punto& p = cancha::puntos[largo.primero + largo.cantidad / 2];
    for (int pared = 0; pared < 2; pared++) {
      const xy cono = n.a_cancha(p.x_cm, p.y_cm, cuartos_de(pared));
      for (int con = 0; con < 2; con++) {
        const corrida c = correr(pared, con, 0, 0, 1, 3, {cono.x, cono.y, 8, 1e9});
        printf("cono fijo, pared %d, %s sensores: %d golpes, %d rodeos, fin a %.1f cm en %.1f s, %s\n", pared,
               con ? "con" : "sin", c.golpes, c.recuperaciones, c.error_final, c.segundos, c.estado);
        assert(c.recuperaciones >= 1 && c.error_final < 10 && c.segundos < 140);
        if (con) assert(c.golpes == 0);  // con sensor frontal frena antes de tocarlo
      }
    }
  }

  // 4. Atasco lento SIN golpe ni subida de corriente (ruedas frenadas contra algo): antes, a menos de 15 cm/s, nadie
  // lo vigilaba. La prueba de 1 m va a 25 cm/s y el detector viejo sí la veía; se fuerza el caso a 6 cm/s.
  {
    tanque_simulado t;
    t.fuerza_motor = .25;  // el robot apenas avanza: 25 cm/s pedidos, ~6 cm/s reales
    t.real = {100, 100, 0};
    t.bloqueo = {100 + 18 + 4, 100, 3, 1e9};
    t.ruedas_frenan = true;
    navegador n(t, t.a);
    const resultado r = n.recto_cm(80);
    printf("atasco lento contra algo: resultado %d (0 = llego), %.2f s\n", (int)r, t.reloj);
    assert(r != resultado::llego);
  }

  // 5. Fin de ruta "pasado" lejos de la línea: no debe contar como llegar.
  {
    const xy linea[3] = {{0, 0}, {50, 0}, {100, 0}};
    const float v[3] = {30, 30, 30};
    const seguimiento lejos = perseguir(linea, v, 3, 2, {105, 15, 0}, false, 14, 5);
    const seguimiento cerca = perseguir(linea, v, 3, 2, {103, 2, 0}, false, 14, 5);
    printf("final pasado a 15 cm de la linea: termino=%d desviado=%d; a 2 cm: termino=%d\n", lejos.termino,
           lejos.paso_desviado, cerca.termino);
    assert(!lejos.termino && lejos.paso_desviado && cerca.termino);
  }

  // 6. "recto" sin poder avanzar: antes devolvía "llego" al acabarse el tiempo.
  {
    tanque_simulado t;
    t.fuerza_motor = .02;
    t.real = {180, 180, 0};
    navegador n(t, t.a);
    const resultado r = n.recto_cm(50);
    printf("recto sin avanzar: resultado %d (no debe ser 0 = llego)\n", (int)r);
    assert(r != resultado::llego);
  }

  // 7. Lados del tren cambiados: la comprobación del arranque lo nota.
  {
    tanque_simulado t;
    t.lados_cambiados = true;
    navegador n(t, t.a);
    colocar(t, n, 0, true);
    n.ejecutar(0);
    const double error = hypot(t.real.x - final_esperado(n, 0).x, t.real.y - final_esperado(n, 0).y);
    printf("lados cambiados: detectado %s, fin a %.1f cm\n", n.giro_invertido ? "si" : "NO", error);
    assert(n.giro_invertido && error < 8);
  }

  // 8. Sensor frontal desconectado a mitad de ruta: sigue con el lateral y la odometría.
  {
    tanque_simulado t;
    navegador n(t, t.a);
    colocar(t, n, 0, true);
    t.sensores_hasta[0] = 20;
    n.ejecutar(0);
    const double error = hypot(t.real.x - final_esperado(n, 0).x, t.real.y - final_esperado(n, 0).y);
    printf("sensor frontal perdido a los 20 s: fin a %.1f cm, %s\n", error, n.estado);
    assert(error < 8 && n.tramos_fallidos == 0);
  }

  // 9. Inercial perdido o lectura inválida: el navegador se detiene (no maneja a ciegas).
  {
    tanque_simulado t;
    t.inercial_hasta = 12;
    navegador n(t, t.a);
    colocar(t, n, 0, true);
    n.ejecutar(0);
    printf("inercial perdido a los 12 s: se detuvo a los %.1f s, estado %s\n", t.reloj, n.estado);
    assert(t.reloj < 12.2 && t.velocidad[0] == 0 && t.velocidad[1] == 0);
  }

  printf("OK navegacion\n");
}
