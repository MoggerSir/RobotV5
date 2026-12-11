// NAVEGADOR: ejecuta la ruta por coordenadas. No usa VEX directamente: habla con el robot por "plataforma"
// (inversión de dependencias). El robot la implementa con motores, inercial y sensores de distancia
// (src/autonomo.cpp) y las pruebas con un tanque simulado (pruebas/prueba_navegacion.cpp): así se prueba en la PC el
// mismo código que corre en el Brain.
//
// Posición: filtro de Kalman extendido (include/localizacion.h). Predice con encoders + inercial y se corrige cuando
// un sensor de distancia ve una pared o estructura fija del mapa.
//
// Cada tramo es una orden (patrón comando): adelante/atrás por puntos, girar a un ángulo o esperar. Si en un tramo el
// sensor frontal ve un obstáculo inesperado, el robot frena ANTES de chocar; si choca o se atasca igual, se recupera
// rodeando y vuelve a la ruta más adelante (hasta 3 intentos). Tres tramos fallidos seguidos: parada segura.
#pragma once
#include "localizacion.h"
#include "navegacion.h"
#include "ruta_cancha.h"

namespace navegacion {

// Una lectura de un sensor de distancia. "nueva" = muestra que no se había entregado antes (el sensor se actualiza
// más lento que el ciclo de 10 ms y no se debe usar dos veces la misma).
struct lectura_distancia {
  bool conectado, valida, nueva;
  double cm;
};
enum sensor_distancia { frente = 0, lado = 1 };

class plataforma {
 public:
  virtual double segundos() = 0;                       // reloj
  virtual void esperar_ciclo() = 0;                    // 10 ms
  virtual double avance_cm() = 0;                      // promedio de los dos lados (encoders), acumulado
  virtual double rumbo_medido() = 0;                   // rad, + antihorario, continuo desde el inercial
  virtual void mandar_lados(double izquierda_cm_s, double derecha_cm_s) = 0;
  virtual void frenar() = 0;
  virtual void mover_brazo(double grados) = 0;         // se llama cada ciclo
  virtual void poner_garra(bool cerrada) = 0;
  virtual bool seguir() = 0;                           // false = cancelar ya (cambio de modo o palanca)
  virtual double corriente_tren() = 0;                 // A, promedio de los 4 motores del tren
  virtual double choque_g() = 0;                       // golpe sentido por el inercial (g); 0 si no hay
  virtual bool hay_inercial() = 0;
  virtual void reiniciar_sensores() {}                 // al inicio de cada corrida (reinicia filtro de choque)
  virtual lectura_distancia distancia(int) { return {false, false, false, 0}; }  // sin sensores: no aporta
};

struct ajustes {
  double via_cm = 2 * (13.5 / 2 - 1.1) * 2.54;  // entre centros de ruedas izquierdas y derechas
  double velocidad_ruta = 0.85;                 // 85 % de la velocidad grabada para máxima precisión
  double velocidad_maxima = 45;                 // cm/s: tope suave para no patinar en curvas
  double velocidad_minima = 8;                  // cm/s: permite frenar con precisión antes de girar o llegar
  double velocidad_lado_maxima = 79.8;          // cm/s que da un lado a 200 rpm con ruedas de 3" (saturación conjunta)
  double aceleracion = 130;                     // cm/s²: rampa suave para motores de velocidad
  double adelanto_cm = 14;                      // persecución pura ceñida: no recorta curvas
  double desvio_lento_cm = 6;                   // más desviado que esto: reduce velocidad hasta volver a la línea
  double aceleracion_lateral = 65;              // cm/s²: frena fuerte en curvas cerradas (v² · curvatura <= esto)
  double tolerancia_lateral_final_cm = 5;       // pasar el final más lejos que esto de la línea NO cuenta como llegar
  // GIROS CON AUTOCORRECCIÓN POR INERCIAL (PD + lazo cerrado de velocidad angular)
  double giro_maximo_grados_s = 55;             // girando en su sitio: lento y controlado
  double giro_en_ruta_maximo_grados_s = 55;     // doblando mientras avanza: nunca da latigazos
  double aceleracion_giro = 140;                // grados/s²: entrada y salida de giro muy suaves
  double ganancia_giro = 3.2;                   // Kp: grados/s de giro por cada grado que falta
  double amortiguacion_giro = 0.18;             // Kd: frena con la velocidad angular real del inercial (evita pasarse)
  double ganancia_rumbo_ruta = 0.55;            // corrige en lazo cerrado si las omni patinan al doblar
  double tolerancia_giro_grados = 1.2;          // precisión de llegada en grados
  // OBSTÁCULOS Y DIMENSIONES DEL ROBOT (13.5" ancho = 34.3 cm, 14.5" largo = 36.8 cm)
  // En V5 (11W), 100 % torque = 2.5 A; a 65 % torque el tope del firmware es ~1.625 A.
  double ancho_robot_cm = 13.5 * 2.54;          // 34.29 cm
  double largo_robot_cm = 14.5 * 2.54;          // 36.83 cm
  double corriente_empuje_a = 1.50;             // empuje contra cono/pared con ruedas omni patinando
  double choque_g = .75;                        // golpe medido por el acelerómetro del IMU (2 ciclos, o >1.35g al instante)
  int intentos = 3;                             // hasta 3 rodeos por obstáculo, eligiendo el lado con más espacio
  double retroceso_cm = 18;                     // ~medio largo del robot para despegar el frente antes de girar
  double rodeo_grados = 55;                     // ángulo de salida para esquivar
  double rodeo_cm = 38;                         // a 55° desplaza ~31 cm de lado (supera ancho/2 + radio de cono)
  double saltar_cm = 45;                        // vuelve a la ruta pasado el obstáculo (> largo del robot + cono)
  int fallos_para_parar = 3;                    // tramos fallidos seguidos para la parada segura
  // FRENADO PREDICTIVO con el sensor frontal: d = v²/(2a) + v·latencia + margen (PROVISIONAL: medir a y latencia)
  double desaceleracion_frenado = 150;          // cm/s² que el robot logra frenando
  double latencia_s = .08;                      // sensor (~33 ms) + ciclo + respuesta del motor
  double margen_obstaculo_cm = 6;
  // SENSORES DE DISTANCIA (montaje respecto al centro del robot: CONFIRMAR al instalarlos)
  localizacion::montaje sensor_frente = {14.5 * 2.54 / 2, 0, 0, 10};
  localizacion::montaje sensor_lado = {0, -13.5 * 2.54 / 2, -pi / 2, 10};
  double alcance_cm = 200;                      // VEX: 20-2000 mm; más allá de 2 m el ruido crece mucho
  // FILTRO: ruido de predicción (PROVISIONAL hasta calibrar): 5 % de lo recorrido y 2 % de lo girado
  double ruido_avance = .08, ruido_giro = .02;   // medido en Monte Carlo: mejor RMS que .05
  double sigma_inicio_cm = 8, sigma_inicio_grados = 3;
  double periodo_correccion_s = 0;              // cada sensor corrige como mucho 10 veces por segundo
  double inflar_ruido_sensor = 1;               // lecturas correlacionadas: valen menos que independientes
  // CANCHA REAL (medida en la universidad). La web graba en la suya (cancha::lado_cm); la ruta se traslada para
  // conservar su posición respecto al CENTRO (donde están las estructuras).
  double lado_cancha_cm = 373.38;
};

// Mapa de Override: paredes de la cancha real y los 9 goals de la web (radio y alto de la web), trasladados al centro
// de la cancha real. Las piezas no van: se mueven.
inline localizacion::mapa mapa_override(double lado_real, double lado_web) {
  localizacion::mapa m;
  m.lado = lado_real;
  const double d = (lado_real - lado_web) / 2;
  // x, y (cm en la web) y alto de cada goal (rojo/azul 8.25 cm, neutro 14.65 cm, central 22.27 cm).
  const double goals[9][3] = {{118.51, 58.71, 8.25}, {238.13, 58.71, 14.65}, {58.71, 118.51, 8.25},
                              {297.93, 118.51, 14.65}, {178.32, 178.32, 22.27}, {58.71, 238.13, 14.65},
                              {297.93, 238.13, 8.25}, {118.51, 297.93, 14.65}, {238.13, 297.93, 8.25}};
  for (int i = 0; i < 9; i++) m.agregar({goals[i][0] + d, goals[i][1] + d, 8.19, goals[i][2]});
  return m;
}

enum class resultado { llego, atascado, cancelado, tiempo };

class navegador {
 public:
  navegador(plataforma& p, const ajustes& a)
      : p_(p), a_(a), mapa_(mapa_override(a.lado_cancha_cm, cancha::lado_cm)) {}

  // Punto de la web (girado a la pared elegida) en la cancha real: misma posición respecto al centro.
  xy a_cancha(double x_web, double y_web, int cuartos) const {
    const xy p = girar_lado(x_web, y_web, cuartos, cancha::lado_cm);
    const double d = (a_.lado_cancha_cm - cancha::lado_cm) / 2;
    return {p.x + d, p.y + d};
  }

  // Pose de inicio en la cancha real: la distancia a SU pared se conserva (el robot se coloca contra la pared real),
  // a lo largo de la pared se conserva la posición respecto al centro.
  pose pose_inicial(int pared) const {
    const int cuartos = ((pared - cancha::lado_grabado) % 4 + 4) % 4;
    const xy web = girar_lado(cancha::inicio_x_cm, cancha::inicio_y_cm, cuartos, cancha::lado_cm);
    xy real = a_cancha(cancha::inicio_x_cm, cancha::inicio_y_cm, cuartos);
    const double L = cancha::lado_cm, R = a_.lado_cancha_cm;
    switch (((pared % 4) + 4) % 4) {
      case 0: real.y = web.y; break;
      case 1: real.x = R - (L - web.x); break;
      case 2: real.y = R - (L - web.y); break;
      default: real.x = web.x; break;
    }
    return {real.x, real.y, rumbo_hacia_centro(pared)};
  }

  // Pared donde se coloca el robot (0 abajo, 1 derecha, 2 fondo, 3 izquierda), al centro, espalda a la pared y
  // mirando al centro. Primero gira al ángulo con que empezaba la grabación y luego hace la ruta.
  void ejecutar(int pared, bool comprobar_lados = true) {
    estado = "INICIO";
    if (!preparar(pose_inicial(pared))) return terminar("CANCELADO");
    cuartos_ = ((pared - cancha::lado_grabado) % 4 + 4) % 4;
    recuperaciones = 0;
    tramos_fallidos = 0;
    tramo_actual = 0;
    giro_invertido = false;
    if (comprobar_lados && !comprobar_giro()) return terminar("CANCELADO");
    if (girar_a(radianes(cancha::inicio_rumbo_grados) + cuartos_ * pi / 2) == resultado::cancelado)
      return terminar("CANCELADO");
    int seguidos = 0;
    for (int i = 0; i < cancha::cantidad_tramos; i++) {
      tramo_actual = i + 1;
      const resultado r = ejecutar_tramo(cancha::tramos[i], i);
      if (r == resultado::cancelado) return terminar("CANCELADO");
      // Un tramo que no llegó no se da por bueno: se cuenta, y tres seguidos paran el robot (algo grave pasa:
      // obstáculo imposible, motor caído o posición perdida). El siguiente tramo arranca desde la pose estimada.
      if (r != resultado::llego) {
        tramos_fallidos = tramos_fallidos + 1;
        if (++seguidos >= a_.fallos_para_parar) return terminar("PARADA SEGURA");
      } else {
        seguidos = 0;
      }
    }
    terminar(tramos_fallidos ? "TERMINO CON FALLOS" : "TERMINADA");
  }

  // Prueba de calibración: avanzar recto esa distancia según los encoders (se mide con cinta lo real).
  resultado recto_cm(double cm) {
    if (!preparar({0, 0, 0})) return resultado::cancelado;
    const resultado r = recto(cm);
    terminar(r == resultado::llego ? "TERMINADA" : "FALLO");
    return r;
  }

  pose posicion() const { return pose_; }
  double incertidumbre_cm() const { return filtro_.sigma_posicion(); }
  volatile int tramo_actual = 0, recuperaciones = 0, tramos_fallidos = 0;
  volatile int correcciones = 0, rechazos = 0, obstaculos_vistos = 0;
  volatile bool giro_invertido = false;  // la comprobación del arranque encontró los lados al revés
  // Telemetría de los sensores de distancia: medido y esperado (por el mapa) en cm; -1 = sin dato.
  volatile double medido[2] = {-1, -1}, esperado[2] = {-1, -1};
  const char* volatile estado = "-";

 private:
  plataforma& p_;
  ajustes a_;
  localizacion::mapa mapa_;
  localizacion::ekf filtro_;
  pose pose_ = {0, 0, 0};
  int cuartos_ = 0;
  double rumbo_cero_ = 0, rumbo_crudo_previo_ = 0, avance_previo_ = 0, velocidad_medida_ = 0;
  double tiempo_previo_ = 0, dt_ = .01, omega_grados_s_ = 0, ultimo_choque_g_ = 0;
  double obstaculo_frente_cm_ = -1;     // distancia del frente del robot a un obstáculo inesperado (-1 = nada)
  double ultima_correccion_[2] = {-1e9, -1e9};
  double izquierda_ = 0, derecha_ = 0;  // última orden de cada lado (para limitar la aceleración)
  int indice_atasco_ = 0;               // punto de la ruta donde chocó (para volver más adelante)
  double brazo_ = 0;
  xy ruta_[512];
  float velocidades_[512];

  bool preparar(pose inicio) {
    if (!p_.seguir() || !p_.hay_inercial()) return false;
    const double lectura_inicial = p_.rumbo_medido();
    if (!isfinite(lectura_inicial)) return false;
    p_.reiniciar_sensores();
    rumbo_cero_ = lectura_inicial - inicio.rumbo;
    rumbo_crudo_previo_ = inicio.rumbo;
    pose_ = inicio;
    filtro_.iniciar(inicio.x, inicio.y, inicio.rumbo, a_.sigma_inicio_cm, radianes(a_.sigma_inicio_grados));
    avance_previo_ = p_.avance_cm();
    tiempo_previo_ = p_.segundos();
    dt_ = .01;
    omega_grados_s_ = 0;
    obstaculo_frente_cm_ = -1;
    correcciones = rechazos = obstaculos_vistos = 0;
    ultima_correccion_[0] = ultima_correccion_[1] = -1e9;
    return true;
  }

  void terminar(const char* fin) {
    izquierda_ = derecha_ = 0;
    p_.frenar();
    estado = fin;
  }

  // Cada ciclo: predicción del filtro (encoders + inercial), correcciones con los sensores de distancia, velocidad
  // angular real, brazo y espera. Devuelve false si hay que cancelar.
  bool ciclo() {
    if (!p_.seguir() || !p_.hay_inercial()) return false;
    p_.mover_brazo(brazo_);
    p_.esperar_ciclo();
    if (!p_.seguir() || !p_.hay_inercial()) return false;
    const double ahora = p_.segundos();
    dt_ = limitar(ahora - tiempo_previo_, .005, .05);
    tiempo_previo_ = ahora;
    const double avance = p_.avance_cm();
    const double rumbo_crudo = p_.rumbo_medido() - rumbo_cero_;
    if (!isfinite(rumbo_crudo) || !isfinite(avance)) return false;
    const double giro = rumbo_crudo - rumbo_crudo_previo_;
    rumbo_crudo_previo_ = rumbo_crudo;
    omega_grados_s_ = omega_grados_s_ * .55 + grados(giro) / dt_ * .45;  // filtro suave sobre la velocidad angular
    velocidad_medida_ = (avance - avance_previo_) / dt_;
    ultimo_choque_g_ = p_.choque_g();  // actualiza el promedio de gravedad del IMU en TODOS los ciclos
    // Tras un golpe los encoders mienten (patinan): se desconfía más de lo avanzado.
    const double desconfianza = ultimo_choque_g_ > a_.choque_g * .5 ? 4 : 1;
    filtro_.predecir(avance - avance_previo_, giro, a_.ruido_avance, a_.ruido_giro, desconfianza);
    avance_previo_ = avance;
    usar_sensores();
    pose_ = {filtro_.x[0], filtro_.x[1], filtro_.x[2]};
    return true;
  }

  void usar_sensores() {
    const localizacion::montaje* montajes[2] = {&a_.sensor_frente, &a_.sensor_lado};
    for (int k = 0; k < 2; k++) {
      const lectura_distancia l = p_.distancia(k);
      if (!l.conectado || !l.valida) {
        medido[k] = -1;
        if (k == frente) obstaculo_frente_cm_ = -1;
        continue;
      }
      medido[k] = l.cm;
      if (!l.nueva) continue;  // la misma muestra no se usa dos veces
      if (tiempo_previo_ - ultima_correccion_[k] < a_.periodo_correccion_s) continue;
      ultima_correccion_[k] = tiempo_previo_;
      double esperado_cm;
      const localizacion::uso_lectura uso = localizacion::usar_lectura(filtro_, mapa_, *montajes[k], l.cm,
                                                                       a_.alcance_cm, esperado_cm, a_.inflar_ruido_sensor);
      esperado[k] = esperado_cm;
      if (uso == localizacion::uso_lectura::corrigio) correcciones = correcciones + 1;
      else if (uso != localizacion::uso_lectura::fuera_de_mapa) rechazos = rechazos + 1;
      if (k == frente) {
        // Distancia desde la defensa delantera: el sensor puede no estar justo en el frente.
        const double hasta_frente = a_.largo_robot_cm / 2 - a_.sensor_frente.adelante;
        obstaculo_frente_cm_ = uso == localizacion::uso_lectura::posible_obstaculo ? l.cm - hasta_frente : -1;
        if (obstaculo_frente_cm_ >= 0) obstaculos_vistos = obstaculos_vistos + 1;
      }
    }
  }

  // Lados con aceleración limitada, por separado para AVANZAR y para GIRAR (más suave). Si un lado pasaría del
  // tope del motor, los dos se reducen en la misma proporción: la curvatura pedida se conserva.
  void lados(double izquierda, double derecha) {
    const double avance = (izquierda + derecha) / 2, giro = (derecha - izquierda) / 2;
    const double avance_actual = (izquierda_ + derecha_) / 2, giro_actual = (derecha_ - izquierda_) / 2;
    const double paso_avance = a_.aceleracion * dt_;
    const double paso_giro = radianes(a_.aceleracion_giro) * a_.via_cm / 2 * dt_;  // en cm/s por lado
    const double nuevo_avance = limitar(avance, avance_actual - paso_avance, avance_actual + paso_avance);
    const double nuevo_giro = limitar(giro, giro_actual - paso_giro, giro_actual + paso_giro);
    izquierda_ = nuevo_avance - nuevo_giro;
    derecha_ = nuevo_avance + nuevo_giro;
    const double mayor = fmax(fabs(izquierda_), fabs(derecha_));
    if (mayor > a_.velocidad_lado_maxima) {
      izquierda_ *= a_.velocidad_lado_maxima / mayor;
      derecha_ *= a_.velocidad_lado_maxima / mayor;
    }
    if (giro_invertido) p_.mandar_lados(derecha_, izquierda_);  // los lados del robot están cambiados
    else p_.mandar_lados(izquierda_, derecha_);
  }

  // Velocidad de cada lado (cm/s) para girar a "grados por segundo" sobre su centro.
  double lado_para_girar(double grados_s) const { return radianes(grados_s) * a_.via_cm / 2; }

  void parar() {
    izquierda_ = derecha_ = 0;
    p_.frenar();
  }

  resultado ejecutar_tramo(const cancha::tramo& t, int indice) {
    brazo_ = t.brazo_grados;
    p_.poner_garra(t.garra_cerrada);
    switch (t.tipo) {
      case cancha::tipo_tramo::pausa: return esperar(t.pausa_ms / 1000.0);
      case cancha::tipo_tramo::giro: return girar_a(radianes(t.rumbo_grados) + cuartos_ * pi / 2);
      default: {
        const int n = t.cantidad < 512 ? t.cantidad : 512;
        for (int i = 0; i < n; i++) {
          const cancha::punto& q = cancha::puntos[t.primero + i];
          ruta_[i] = a_cancha(q.x_cm, q.y_cm, cuartos_);
          velocidades_[i] = q.velocidad_cm_s;
        }
        const bool atras = t.tipo == cancha::tipo_tramo::atras;
        // Contacto intencional: si el tramo siguiente cierra la garra, este se acerca a una pieza para agarrarla.
        // Ahí una pieza delante es el objetivo, no un obstáculo: se frena pero no se rodea.
        const bool acerca_pieza = !t.garra_cerrada && indice + 1 < cancha::cantidad_tramos &&
                                  cancha::tramos[indice + 1].garra_cerrada;
        estado = "SIGUIENDO";
        const resultado r = seguir_ruta(n, atras, -1, acerca_pieza);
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

  // Persecución pura por los puntos del tramo, con la velocidad grabada (más lenta al final, en curvas, si se
  // desvió y si hay un obstáculo delante). desde_indice < 0: arranca del punto más cercano de TODO el tramo.
  resultado seguir_ruta(int n, bool atras, int desde_indice = -1, bool acerca_pieza = false) {
    detector_atasco atasco;
    int desde = desde_indice >= 0 && desde_indice < n ? desde_indice : 0;
    if (desde_indice < 0)
      for (int i = 1; i < n; i++)
        if (hypot(ruta_[i].x - pose_.x, ruta_[i].y - pose_.y) < hypot(ruta_[desde].x - pose_.x, ruta_[desde].y - pose_.y)) desde = i;
    const double limite = p_.segundos() + 3 + 2 * largo(n) / a_.velocidad_minima;
    bool corrigio_final = false;
    // Vigilante de progreso: si lo que falta no baja al menos 1 cm en 2.5 s, el tramo falla (no se queda esperando).
    double mejor_restante = 1e18, desde_mejora = p_.segundos();
    while (true) {
      if (!ciclo()) return resultado::cancelado;
      const seguimiento s = perseguir(ruta_, velocidades_, n, desde, pose_, atras, a_.adelanto_cm,
                                      a_.tolerancia_lateral_final_cm);
      desde = s.cercano;
      if (s.termino) break;
      if (s.paso_desviado) {
        // Pasó el final lejos de la línea: un intento de llegar directo al punto final; si no, el tramo falla.
        parar();
        if (corrigio_final) return resultado::tiempo;
        corrigio_final = true;
        const resultado r = ir_a(ruta_[n - 1], atras);
        if (r != resultado::llego) return r;
        continue;
      }
      if (s.restante_cm < mejor_restante - 1) mejor_restante = s.restante_cm, desde_mejora = p_.segundos();
      if (p_.segundos() > limite || p_.segundos() - desde_mejora > 2.5) {
        estado = "SIN PROGRESO";
        indice_atasco_ = s.cercano;
        parar();
        return resultado::tiempo;
      }
      double v = limitar(s.velocidad_ref * a_.velocidad_ruta, a_.velocidad_minima, a_.velocidad_maxima);
      v = fmin(v, sqrt(2 * a_.aceleracion * s.restante_cm) + a_.velocidad_minima);  // frena a tiempo
      if (fabs(s.curvatura) > 1e-6) {
        v = fmin(v, fmax(a_.velocidad_minima, sqrt(a_.aceleracion_lateral / fabs(s.curvatura))));
        // Giro al avanzar = v · curvatura: si la curva haría girar más rápido que el tope, se avanza más lento.
        v = fmin(v, radianes(a_.giro_en_ruta_maximo_grados_s) / fabs(s.curvatura));
      }
      // Si el ángulo del robot está desalineado con la ruta (p. ej. tras patinar), reduce avance para realinearse primero.
      if (fabs(s.error_rumbo) > radianes(25)) v *= fmax(.25, cos(s.error_rumbo));
      if (s.desvio_cm > a_.desvio_lento_cm) v *= .6;                                // vuelve a la línea despacio
      // FRENADO PREDICTIVO: con un obstáculo inesperado delante, la velocidad no pasa de la que permite frenar antes
      // de tocarlo; si ya está dentro del margen, se para y se rodea (o, si es la pieza a agarrar, se arrima lento).
      if (!atras && obstaculo_frente_cm_ >= 0) {
        const double libre = obstaculo_frente_cm_ - a_.margen_obstaculo_cm;
        const double v_frenar = sqrt(2 * a_.desaceleracion_frenado * fmax(0.0, libre)) - a_.latencia_s * v;
        // Ya no cabe ni a paso de hormiga: se para aquí (antes de tocarlo) y se rodea.
        if (!acerca_pieza && (libre < 3 || v_frenar < 3)) {
          estado = "OBSTACULO";
          indice_atasco_ = s.cercano;
          parar();
          return resultado::atascado;
        }
        v = fmin(v, fmax(acerca_pieza ? a_.velocidad_minima : 0.0, v_frenar));
      }
      double izquierda, derecha;
      lados_tanque(v, s.curvatura, a_.via_cm, atras, izquierda, derecha);
      // Autocorrección por inercial en lazo cerrado: si las ruedas omni patinan al doblar y el robot gira menos (o más)
      // de lo que exige la curva, el inercial compensa en tiempo real la diferencia entre los dos lados.
      // En reversa los lados van (-b, -a): el giro sigue siendo v·curvatura, con el mismo signo que de frente.
      const double omega_deseada = grados(v * s.curvatura);
      const double corr = lado_para_girar(limitar(a_.ganancia_rumbo_ruta * (omega_deseada - omega_grados_s_), -20, 20));
      izquierda -= corr;
      derecha += corr;
      lados(izquierda, derecha);
      if (a_.intentos > 0 && atascado(atasco, (izquierda_ + derecha_) / 2, fabs(s.curvatura) < 1.0 / 60)) {
        estado = "ATASCO";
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

  // Ir directo a un punto: girar hacia él (de espaldas si atras) y avanzar recto la distancia.
  resultado ir_a(xy punto, bool atras) {
    const double dx = punto.x - pose_.x, dy = punto.y - pose_.y, d = hypot(dx, dy);
    if (d < 2.5) return resultado::llego;
    const double rumbo = atan2(dy, dx) + (atras ? pi : 0);
    const resultado g = girar_a(rumbo);
    if (g != resultado::llego) return g;
    return recto(atras ? -d : d);
  }

  // Girar en su sitio hasta un ángulo de la cancha, por el lado más corto, con control PD guiado por el inercial.
  resultado girar_a(double rumbo) {
    const double limite = p_.segundos() + 6;
    int quieto = 0;
    while (true) {
      if (!ciclo()) return resultado::cancelado;
      const double error = grados(normalizar(rumbo - pose_.rumbo));
      quieto = fabs(error) < a_.tolerancia_giro_grados && fabs(omega_grados_s_) < 5 ? quieto + 1 : 0;
      if (quieto >= 10) break;  // 100 ms quieto y dentro de la tolerancia
      if (p_.segundos() > limite) {
        parar();
        return resultado::tiempo;
      }
      // Control PD: acelera proporcional al error y frena con la velocidad angular real del IMU para no pasarse.
      double grados_s = a_.ganancia_giro * error - a_.amortiguacion_giro * omega_grados_s_;
      if (fabs(error) >= a_.tolerancia_giro_grados && fabs(grados_s) < 6) grados_s = error > 0 ? 6 : -6;
      grados_s = limitar(grados_s, -a_.giro_maximo_grados_s, a_.giro_maximo_grados_s);
      lados(-lado_para_girar(grados_s), lado_para_girar(grados_s));
    }
    parar();
    return resultado::llego;
  }

  // Recto (hacia atrás si cm < 0) a 25 cm/s manteniendo el ángulo con control PD del inercial. Si choca, se detiene.
  // Si se acaba el tiempo sin recorrer la distancia, devuelve "tiempo" (antes lo daba por bueno).
  resultado recto(double cm) {
    detector_atasco atasco;
    const double inicio = p_.avance_cm(), rumbo = pose_.rumbo, signo = cm < 0 ? -1 : 1;
    const double limite = p_.segundos() + 2 + fabs(cm) / 15;
    while (fabs(p_.avance_cm() - inicio) < fabs(cm)) {
      if (!ciclo()) return resultado::cancelado;
      if (p_.segundos() > limite) {
        parar();
        return resultado::tiempo;
      }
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

  // COMPROBACIÓN DEL ARRANQUE: un giro corto a la izquierda; el inercial debe decir que giró a la izquierda. Si dice
  // lo contrario, los lados del robot están cambiados y se corrige solo (se avisa en la pantalla).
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

  // Distancia libre mínima a los 4 bordes de la cancha para un punto (x, y).
  double margen_pared(double x, double y) const {
    return fmin(fmin(x, a_.lado_cancha_cm - x), fmin(y, a_.lado_cancha_cm - y));
  }

  // RECUPERACIÓN (recursiva) cuando el sensor frontal ve un obstáculo o el IMU/motores detectan un choque:
  // retrocede lo suficiente para despegar el frente, elige el lado de esquive que mantiene el cuerpo más lejos de las
  // paredes, sale de lado para librar el obstáculo y vuelve a la ruta más adelante. Si falla otra vez, intenta por el
  // otro lado (hasta 3 intentos). Cada maniobra que no sale se da por fallida (no se sigue como si nada).
  resultado recuperar(int n, bool atras, int intento) {
    if (intento > a_.intentos) {
      estado = "RECUPERACION FALLIDA";
      return resultado::atascado;
    }
    estado = "RECUPERANDO";
    recuperaciones = recuperaciones + 1;
    const double frente = atras ? -1 : 1;  // hacia donde avanzaba el tramo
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
    const resultado g = girar_a(pose_.rumbo + lado * radianes(a_.rodeo_grados));
    if (g == resultado::cancelado) return g;
    const resultado apartarse = g == resultado::llego ? recto(frente * rodeo_dist) : g;
    if (apartarse == resultado::cancelado) return resultado::cancelado;
    int reingreso = choque;
    double recorrido = 0;
    while (reingreso + 1 < n && recorrido < a_.saltar_cm * intento) {
      recorrido += hypot(ruta_[reingreso + 1].x - ruta_[reingreso].x, ruta_[reingreso + 1].y - ruta_[reingreso].y);
      reingreso++;
    }
    // Si no pudo apartarse (choca también al rodear), no se intenta volver a la ruta desde ahí: otro intento.
    const resultado r = apartarse == resultado::llego ? seguir_ruta(n, atras, reingreso) : resultado::atascado;
    if (r == resultado::atascado || r == resultado::tiempo) {
      indice_atasco_ = choque;  // sigue siendo el mismo obstáculo: el siguiente rodeo cuenta desde ahí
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
