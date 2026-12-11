#pragma once
#include "navegacion.h"
#include "ruta_cancha.h"

namespace navegacion {

class plataforma {
 public:
  virtual double segundos() = 0;
  virtual void esperar_ciclo() = 0;
  virtual double avance_cm() = 0;
  virtual double rumbo_medido() = 0;
  virtual void mandar_lados(double izquierda_cm_s, double derecha_cm_s) = 0;
  virtual void frenar() = 0;
  virtual void mover_brazo(double grados) = 0;
  virtual void poner_garra(bool cerrada) = 0;
  virtual bool seguir() = 0;
  virtual double corriente_tren() = 0;
  virtual double choque_g() = 0;
  virtual bool hay_inercial() = 0;
  virtual void reiniciar_sensores() {}
};

struct ajustes {
  double via_cm = 2 * (13.5 / 2 - 1.1) * 2.54;
  double velocidad_ruta = 0.85;
  double velocidad_maxima = 45;
  double velocidad_minima = 8;
  double aceleracion = 130;
  double adelanto_cm = 14;
  double desvio_lento_cm = 6;
  double aceleracion_lateral = 65;
  double giro_maximo_grados_s = 55;
  double giro_en_ruta_maximo_grados_s = 55;
  double aceleracion_giro = 140;
  double ganancia_giro = 3.2;
  double amortiguacion_giro = 0.18;
  double ganancia_rumbo_ruta = 0.55;
  double tolerancia_giro_grados = 1.2;
  double ancho_robot_cm = 13.5 * 2.54;
  double largo_robot_cm = 14.5 * 2.54;
  double corriente_empuje_a = 1.50;
  double choque_g = .75;
  int intentos = 3;
  double retroceso_cm = 18;
  double rodeo_grados = 55;
  double rodeo_cm = 38;
  double saltar_cm = 45;
};

enum class resultado { llego, atascado, cancelado, tiempo };

class navegador {
 public:
  navegador(plataforma& p, const ajustes& a) : p_(p), a_(a) {}

  void ejecutar(int pared, bool comprobar_lados = true) {
    if (!p_.seguir() || !p_.hay_inercial()) return terminar();
    const double lectura_inicial = p_.rumbo_medido();
    if (!isfinite(lectura_inicial)) return terminar();
    p_.reiniciar_sensores();
    cuartos_ = ((pared - cancha::lado_grabado) % 4 + 4) % 4;
    const xy inicio = girar_lado(cancha::inicio_x_cm, cancha::inicio_y_cm, cuartos_, cancha::lado_cm);
    rumbo_cero_ = lectura_inicial - rumbo_hacia_centro(pared);
    pose_ = {inicio.x, inicio.y, rumbo_hacia_centro(pared)};
    avance_previo_ = p_.avance_cm();
    tiempo_previo_ = p_.segundos();
    dt_ = .01;
    omega_grados_s_ = 0;
    recuperaciones = 0;
    tramo_actual = 0;
    giro_invertido = false;
    if (comprobar_lados && !comprobar_giro()) return terminar();
    if (girar_a(radianes(cancha::inicio_rumbo_grados) + cuartos_ * pi / 2) == resultado::cancelado) return terminar();
    for (int i = 0; i < cancha::cantidad_tramos; i++) {
      tramo_actual = i + 1;
      if (ejecutar_tramo(cancha::tramos[i]) == resultado::cancelado) return terminar();
    }
    terminar();
  }

  void recto_cm(double cm) {
    if (!p_.seguir() || !p_.hay_inercial()) return terminar();
    const double lectura_inicial = p_.rumbo_medido();
    if (!isfinite(lectura_inicial)) return terminar();
    p_.reiniciar_sensores();
    pose_ = {0, 0, 0};
    rumbo_cero_ = lectura_inicial;
    avance_previo_ = p_.avance_cm();
    tiempo_previo_ = p_.segundos();
    dt_ = .01;
    omega_grados_s_ = 0;
    recto(cm);
    terminar();
  }

  pose posicion() const { return pose_; }
  volatile int tramo_actual = 0, recuperaciones = 0;
  volatile bool giro_invertido = false;

 private:
  plataforma& p_;
  ajustes a_;
  pose pose_ = {0, 0, 0};
  int cuartos_ = 0;
  double rumbo_cero_ = 0, avance_previo_ = 0, velocidad_medida_ = 0;
  double tiempo_previo_ = 0, dt_ = .01, omega_grados_s_ = 0, ultimo_choque_g_ = 0;
  double izquierda_ = 0, derecha_ = 0;
  int indice_atasco_ = 0;
  double brazo_ = 0;
  xy ruta_[512];
  float velocidades_[512];

  void terminar() {
    izquierda_ = derecha_ = 0;
    p_.frenar();
  }

  bool ciclo() {
    if (!p_.seguir() || !p_.hay_inercial()) return false;
    p_.mover_brazo(brazo_);
    p_.esperar_ciclo();
    if (!p_.seguir() || !p_.hay_inercial()) return false;
    const double ahora = p_.segundos();
    dt_ = limitar(ahora - tiempo_previo_, .005, .05);
    tiempo_previo_ = ahora;
    const double avance = p_.avance_cm();
    const double rumbo_nuevo = p_.rumbo_medido() - rumbo_cero_;
    if (!isfinite(rumbo_nuevo) || !isfinite(avance)) return false;
    const double omega_inst = grados(rumbo_nuevo - pose_.rumbo) / dt_;
    omega_grados_s_ = omega_grados_s_ * .55 + omega_inst * .45;
    velocidad_medida_ = (avance - avance_previo_) / dt_;
    ultimo_choque_g_ = p_.choque_g();
    pose_ = avanzar(pose_, avance - avance_previo_, rumbo_nuevo);
    avance_previo_ = avance;
    return true;
  }

  void lados(double izquierda, double derecha) {
    const double avance = (izquierda + derecha) / 2, giro = (derecha - izquierda) / 2;
    const double avance_actual = (izquierda_ + derecha_) / 2, giro_actual = (derecha_ - izquierda_) / 2;
    const double paso_avance = a_.aceleracion * dt_;
    const double paso_giro = radianes(a_.aceleracion_giro) * a_.via_cm / 2 * dt_;
    const double nuevo_avance = limitar(avance, avance_actual - paso_avance, avance_actual + paso_avance);
    const double nuevo_giro = limitar(giro, giro_actual - paso_giro, giro_actual + paso_giro);
    izquierda_ = nuevo_avance - nuevo_giro;
    derecha_ = nuevo_avance + nuevo_giro;
    if (giro_invertido) p_.mandar_lados(derecha_, izquierda_);
    else p_.mandar_lados(izquierda_, derecha_);
  }

  double lado_para_girar(double grados_s) const { return radianes(grados_s) * a_.via_cm / 2; }

  void parar() {
    izquierda_ = derecha_ = 0;
    p_.frenar();
  }

  resultado ejecutar_tramo(const cancha::tramo& t) {
    brazo_ = t.brazo_grados;
    p_.poner_garra(t.garra_cerrada);
    switch (t.tipo) {
      case cancha::tipo_tramo::pausa: return esperar(t.pausa_ms / 1000.0);
      case cancha::tipo_tramo::giro: return girar_a(radianes(t.rumbo_grados) + cuartos_ * pi / 2);
      default: {
        const int n = t.cantidad < 512 ? t.cantidad : 512;
        for (int i = 0; i < n; i++) {
          const cancha::punto& q = cancha::puntos[t.primero + i];
          ruta_[i] = girar_lado(q.x_cm, q.y_cm, cuartos_, cancha::lado_cm);
          velocidades_[i] = q.velocidad_cm_s;
        }
        const bool atras = t.tipo == cancha::tipo_tramo::atras;
        const resultado r = seguir_ruta(n, atras);
        return r == resultado::atascado ? recuperar(n, atras, 1) : r;
      }
    }
  }

  resultado esperar(double segundos) {
    parar();
    const double fin = p_.segundos() + segundos;
    while (p_.segundos() < fin)
      if (!ciclo()) return resultado::cancelado;
    return resultado::llego;
  }

  resultado seguir_ruta(int n, bool atras, int desde_indice = -1) {
    detector_atasco atasco;
    int desde = desde_indice >= 0 && desde_indice < n ? desde_indice : 0;
    if (desde_indice < 0)
      for (int i = 1; i < n; i++)
        if (hypot(ruta_[i].x - pose_.x, ruta_[i].y - pose_.y) < hypot(ruta_[desde].x - pose_.x, ruta_[desde].y - pose_.y)) desde = i;
    const double limite = p_.segundos() + 3 + 2 * largo(n) / a_.velocidad_minima;
    while (true) {
      if (!ciclo()) return resultado::cancelado;
      const seguimiento s = perseguir(ruta_, velocidades_, n, desde, pose_, atras, a_.adelanto_cm);
      desde = s.cercano;
      if (s.termino) break;
      if (p_.segundos() > limite) {
        parar();
        return resultado::tiempo;
      }
      double v = limitar(s.velocidad_ref * a_.velocidad_ruta, a_.velocidad_minima, a_.velocidad_maxima);
      v = fmin(v, sqrt(2 * a_.aceleracion * s.restante_cm) + a_.velocidad_minima);
      if (fabs(s.curvatura) > 1e-6) {
        v = fmin(v, fmax(a_.velocidad_minima, sqrt(a_.aceleracion_lateral / fabs(s.curvatura))));
        v = fmin(v, radianes(a_.giro_en_ruta_maximo_grados_s) / fabs(s.curvatura));
      }
      if (fabs(s.error_rumbo) > radianes(25)) v *= fmax(.25, cos(s.error_rumbo));
      if (s.desvio_cm > a_.desvio_lento_cm) v *= .6;
      double izquierda, derecha;
      lados_tanque(v, s.curvatura, a_.via_cm, atras, izquierda, derecha);
      if (p_.hay_inercial()) {
        const double omega_deseada = grados(v * s.curvatura);
        const double corr = lado_para_girar(limitar(a_.ganancia_rumbo_ruta * (omega_deseada - omega_grados_s_), -20, 20));
        izquierda -= corr;
        derecha += corr;
      }
      lados(izquierda, derecha);
      if (a_.intentos > 0 && atascado(atasco, (izquierda_ + derecha_) / 2, fabs(s.curvatura) < 1.0 / 60)) {
        indice_atasco_ = s.cercano;
        parar();
        return resultado::atascado;
      }
    }
    parar();
    return resultado::llego;
  }

  bool atascado(detector_atasco& d, double pedido_cm_s, bool casi_recto) {
    return d.actualizar(pedido_cm_s, velocidad_medida_, p_.corriente_tren(), a_.corriente_empuje_a, casi_recto,
                        ultimo_choque_g_, a_.choque_g, dt_);
  }

  resultado girar_a(double rumbo) {
    const double limite = p_.segundos() + 6;
    int quieto = 0;
    while (true) {
      if (!ciclo()) return resultado::cancelado;
      const double error = grados(normalizar(rumbo - pose_.rumbo));
      quieto = fabs(error) < a_.tolerancia_giro_grados && fabs(omega_grados_s_) < 5 ? quieto + 1 : 0;
      if (quieto >= 10) break;
      if (p_.segundos() > limite) {
        parar();
        return resultado::tiempo;
      }
      double grados_s = a_.ganancia_giro * error - a_.amortiguacion_giro * omega_grados_s_;
      if (fabs(error) >= a_.tolerancia_giro_grados && fabs(grados_s) < 6) grados_s = error > 0 ? 6 : -6;
      grados_s = limitar(grados_s, -a_.giro_maximo_grados_s, a_.giro_maximo_grados_s);
      lados(-lado_para_girar(grados_s), lado_para_girar(grados_s));
    }
    parar();
    return resultado::llego;
  }

  resultado recto(double cm) {
    detector_atasco atasco;
    const double inicio = p_.avance_cm(), rumbo = pose_.rumbo, signo = cm < 0 ? -1 : 1;
    const double limite = p_.segundos() + 2 + fabs(cm) / 15;
    while (fabs(p_.avance_cm() - inicio) < fabs(cm)) {
      if (!ciclo()) return resultado::cancelado;
      if (p_.segundos() > limite) break;
      const double err = grados(normalizar(rumbo - pose_.rumbo));
      const double correccion =
          lado_para_girar(limitar(a_.ganancia_giro * err - a_.amortiguacion_giro * omega_grados_s_, -25, 25));
      lados(signo * 25 - correccion, signo * 25 + correccion);
      if (atascado(atasco, signo * 25, true)) {
        parar();
        return resultado::atascado;
      }
    }
    parar();
    return resultado::llego;
  }

  bool comprobar_giro() {
    giro_invertido = false;
    if (!p_.hay_inercial()) return true;
    const double antes = pose_.rumbo, fin = p_.segundos() + .4;
    while (p_.segundos() < fin) {
      if (!ciclo()) return false;
      lados(-lado_para_girar(40), lado_para_girar(40));
    }
    parar();
    if (esperar(.2) == resultado::cancelado) return false;
    if (pose_.rumbo - antes < -radianes(2)) giro_invertido = true;
    return true;
  }

  static double margen_pared(double x, double y) {
    return fmin(fmin(x, cancha::lado_cm - x), fmin(y, cancha::lado_cm - y));
  }

  resultado recuperar(int n, bool atras, int intento) {
    if (intento > a_.intentos) return resultado::atascado;
    recuperaciones = recuperaciones + 1;
    const double frente = atras ? -1 : 1;
    const int choque = indice_atasco_;
    const double retro = fmin(a_.retroceso_cm * (1 + .5 * (intento - 1)), 36.0);
    if (recto(-frente * retro) == resultado::cancelado) return resultado::cancelado;
    const double rodeo_dist = fmin(a_.rodeo_cm * (1 + .35 * (intento - 1)), 60.0);
    const double ang_izq = pose_.rumbo + radianes(a_.rodeo_grados);
    const double ang_der = pose_.rumbo - radianes(a_.rodeo_grados);
    const double m_izq = margen_pared(pose_.x + frente * rodeo_dist * cos(ang_izq),
                                      pose_.y + frente * rodeo_dist * sin(ang_izq));
    const double m_der = margen_pared(pose_.x + frente * rodeo_dist * cos(ang_der),
                                      pose_.y + frente * rodeo_dist * sin(ang_der));
    const double mejor_lado = m_izq >= m_der ? 1.0 : -1.0;
    const double lado = intento % 2 ? mejor_lado : -mejor_lado;
    if (girar_a(pose_.rumbo + lado * radianes(a_.rodeo_grados)) == resultado::cancelado) return resultado::cancelado;
    const resultado apartarse = recto(frente * rodeo_dist);
    if (apartarse == resultado::cancelado) return resultado::cancelado;
    int reingreso = choque;
    double recorrido = 0;
    while (reingreso + 1 < n && recorrido < a_.saltar_cm * intento) {
      recorrido += hypot(ruta_[reingreso + 1].x - ruta_[reingreso].x, ruta_[reingreso + 1].y - ruta_[reingreso].y);
      reingreso++;
    }
    const resultado r = seguir_ruta(n, atras, reingreso);
    if (r == resultado::atascado) {
      indice_atasco_ = choque;
      return recuperar(n, atras, intento + 1);
    }
    return r;
  }

  double largo(int n) const {
    double total = 0;
    for (int i = 0; i + 1 < n; i++) total += hypot(ruta_[i + 1].x - ruta_[i].x, ruta_[i + 1].y - ruta_[i].y);
    return total;
  }
};
}
