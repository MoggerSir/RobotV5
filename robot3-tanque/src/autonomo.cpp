#include "autonomo.h"
#include "configuracion.h"
#include "manejo.h"
#include "navegador.h"
#include "robot.h"
#include <atomic>

using namespace configuracion;

namespace autonomo {
namespace {
volatile bool pedido = false, activo = false;
volatile modo modo_actual = modo::prueba;
volatile int pared_elegida = 0;
volatile double avance_calibracion = 0;

const double grados_por_cm = 360 / (M_PI * diametro_rueda_cm) * vueltas_motor_por_vuelta_rueda;
vex::inertial sensor_inercial(puerto_inercial - 1, vex::turnType::right);
std::atomic<bool> inercial_calibrado{false};

bool inercial_listo() {
  return inercial_calibrado.load() && sensor_inercial.installed() && !sensor_inercial.isCalibrating();
}

bool modo_permite_movimiento() {
  if (modo_actual == modo::competencia) return Competition.isAutonomous() && Competition.isEnabled();
  const auto p = manejo::leer_palancas(Controller1.Axis3.position(), Controller1.Axis4.position(),
                                      Controller1.Axis1.position());
  return Controller1.installed() && p.adelante == 0 && p.doblar == 0 && p.girar == 0;
}

bool calibrar_inercial(bool arranque) {
  if (inercial_listo()) return true;
  inercial_calibrado = false;
  if (!sensor_inercial.installed()) return false;
  sensor_inercial.calibrate();
  vex::wait(100, vex::msec);
  for (int ms = 100; ms < 5000 && sensor_inercial.isCalibrating(); ms += 20) {
    if (!sensor_inercial.installed() || (!arranque && !modo_permite_movimiento())) return false;
    vex::wait(20, vex::msec);
  }
  const bool listo = sensor_inercial.installed() && !sensor_inercial.isCalibrating() &&
                     isfinite(sensor_inercial.rotation(vex::degrees));
  inercial_calibrado = listo;
  return listo;
}

double grados_lado(vex::motor& delantera, vex::motor& trasera) {
  return (delantera.position(vex::degrees) + trasera.position(vex::degrees)) / 2;
}

class plataforma_vex : public navegacion::plataforma {
 public:
  double segundos() override { return vex::timer::system() / 1000.0; }
  void esperar_ciclo() override { vex::wait(periodo_ms, vex::msec); }

  double avance_cm() override {
    return (grados_lado(delantera_izquierda, trasera_izquierda) + grados_lado(delantera_derecha, trasera_derecha)) / 2 /
           grados_por_cm;
  }

  double rumbo_medido() override {
    return -navegacion::radianes(sensor_inercial.rotation(vex::degrees));
  }

  void reiniciar_sensores() override {
    con_promedio_ = false;
  }

  void mandar_lados(double izquierda_cm_s, double derecha_cm_s) override {
    const double izquierda = manejo::limitar(izquierda_cm_s * grados_por_cm / 6, -rpm_tren, rpm_tren);
    const double derecha = manejo::limitar(derecha_cm_s * grados_por_cm / 6, -rpm_tren, rpm_tren);
    delantera_izquierda.spin(vex::forward, izquierda, vex::velocityUnits::rpm);
    trasera_izquierda.spin(vex::forward, izquierda, vex::velocityUnits::rpm);
    delantera_derecha.spin(vex::forward, derecha, vex::velocityUnits::rpm);
    trasera_derecha.spin(vex::forward, derecha, vex::velocityUnits::rpm);
  }

  void frenar() override {
    delantera_izquierda.stop(vex::brake);
    trasera_izquierda.stop(vex::brake);
    delantera_derecha.stop(vex::brake);
    trasera_derecha.stop(vex::brake);
  }

  void mover_brazo(double grados_brazo) override {
    if (usar_limites_brazo) grados_brazo = manejo::limitar(grados_brazo, 0, recorrido_brazo_grados);
    const double error = grados_brazo * vueltas_motor_por_vuelta_brazo - brazo.position(vex::degrees);
    if (fabs(error) < 6) brazo.stop(vex::hold);
    else brazo.spin(vex::forward, manejo::limitar(ganancia_brazo_pct_por_grado * error, -velocidad_brazo, velocidad_brazo),
                    vex::velocityUnits::pct);
  }

  void poner_garra(bool cerrada) override {
    if (cerrada != garra_cerrada) ::poner_garra(cerrada);
  }

  double corriente_tren() override {
    return (delantera_izquierda.current(vex::amp) + trasera_izquierda.current(vex::amp) +
            delantera_derecha.current(vex::amp) + trasera_derecha.current(vex::amp)) / 4;
  }

  bool hay_inercial() override { return inercial_listo(); }

  double choque_g() override {
    if (!hay_inercial()) return 0;
    const double a[3] = {sensor_inercial.acceleration(vex::axisType::xaxis),
                         sensor_inercial.acceleration(vex::axisType::yaxis),
                         sensor_inercial.acceleration(vex::axisType::zaxis)};
    double cambio = 0;
    for (int i = 0; i < 3; i++) {
      if (!con_promedio_) promedio_[i] = a[i];
      cambio += (a[i] - promedio_[i]) * (a[i] - promedio_[i]);
      promedio_[i] += (a[i] - promedio_[i]) * .05;
    }
    con_promedio_ = true;
    return sqrt(cambio);
  }

  bool seguir() override {
    if (!inercial_listo()) {
      inercial_calibrado = false;
      return false;
    }
    return modo_permite_movimiento();
  }

 private:
  double promedio_[3] = {0, 0, 0};
  bool con_promedio_ = false;
};

plataforma_vex robot_real;
navegacion::ajustes ajustes_ruta() {
  navegacion::ajustes a;
  a.via_cm = via_cm;
  a.velocidad_ruta = velocidad_ruta;
  a.velocidad_maxima = velocidad_maxima_cm_s;
  return a;
}
navegacion::navegador nav(robot_real, ajustes_ruta());

void fuerza_tren(double porcentaje) {
  vex::motor* tren[] = {&delantera_izquierda, &trasera_izquierda, &delantera_derecha, &trasera_derecha};
  for (vex::motor* m : tren) m->setMaxTorque(porcentaje, vex::percent);
}

int hilo_ruta() {
  while (true) {
    if (!sensor_inercial.installed()) inercial_calibrado = false;
    if (pedido) {
      pedido = false;
      robot_real.frenar();
      if (modo_permite_movimiento() && calibrar_inercial(false) && robot_real.seguir()) {
        fuerza_tren(fuerza_tren_autonomo);
        if (modo_actual == modo::calibracion) {
          const double antes = robot_real.avance_cm();
          nav.recto_cm(100);
          avance_calibracion = robot_real.avance_cm() - antes;
        } else {
          nav.ejecutar(pared_elegida, false);
        }
        fuerza_tren(100);
      }
      brazo.stop(vex::hold);
      if (!garra_cerrada) garra.stop(vex::coast);
      else garra.stop(vex::hold);
      activo = false;
    }
    vex::wait(20, vex::msec);
  }
  return 0;
}
}

void iniciar() {
  calibrar_inercial(true);
  static vex::thread hilo(hilo_ruta);
}

void pedir(modo m) {
  if (activo) return;
  modo_actual = m;
  activo = true;
  pedido = true;
}

bool corriendo() { return activo; }
void elegir_pared(int pared) {
  if (!activo) pared_elegida = ((pared % 4) + 4) % 4;
}
int pared() { return pared_elegida; }
const char* nombre_pared(int pared) {
  static const char* nombres[] = {"ABAJO (publico)", "DERECHA", "FONDO", "IZQUIERDA"};
  return nombres[((pared % 4) + 4) % 4];
}
int tramo_actual() { return nav.tramo_actual; }
int total_tramos() { return cancha::cantidad_tramos; }
int recuperaciones() { return nav.recuperaciones; }
void posicion(double& x_cm, double& y_cm, double& rumbo_grados) {
  const navegacion::pose p = nav.posicion();
  x_cm = p.x, y_cm = p.y, rumbo_grados = p.rumbo * 180 / M_PI;
}
const char* estado_inercial() {
  if (!sensor_inercial.installed()) return "SIN CONEXION";
  if (sensor_inercial.isCalibrating()) return "CALIBRANDO, no mover";
  return inercial_listo() ? "listo" : "NO CALIBRADO";
}
double angulo_inercial_grados() {
  return inercial_listo() ? -sensor_inercial.rotation(vex::degrees) : 0;
}
double avance_encoders_cm() { return robot_real.avance_cm(); }
double calibracion_cm() { return avance_calibracion; }
bool giro_invertido() { return nav.giro_invertido; }
}
