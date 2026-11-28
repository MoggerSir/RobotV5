#include "vex.h"
using namespace vex;

brain cerebro;
controller control = controller(primary);
competition competencia;

motor rueda_delantera_izquierda = motor(PORT19, ratio18_1, false);
motor rueda_trasera_izquierda = motor(PORT9, ratio18_1, false);
motor rueda_delantera_derecha = motor(PORT12, ratio18_1, false);
motor rueda_trasera_derecha = motor(PORT2, ratio18_1, false);

motor brazo_primera_mitad = motor(PORT10, ratio36_1, false);
motor brazo_segunda_mitad = motor(PORT11, ratio36_1, false);
motor garra_abrir_cerrar = motor(PORT13, ratio18_1, false);
motor garra_rotar = motor(PORT14, ratio18_1, false);

const int zona_muerta = 8;
const int velocidad_gatillos = 80;
const double velocidad_brazo = 40;
const double fuerza_brazo = 40;
const double velocidad_garra = 50;

const double relacion_delantera_izquierda = 1;
const double relacion_delantera_derecha = 1;
const double relacion_trasera_izquierda = 1;
const double relacion_trasera_derecha = 1;
const double rpm_motor_max = 200;
const double tope_para_autorregular = 0.80;

const double agarre_girando = 0.03;
const double agarre_normal = 0.25;
const double giro_maximo_rad_por_s = 3.2;
const double segundos_por_ciclo = 0.01;

const double ganancia_rumbo = 0.4;
const double correccion_rumbo_maxima = 30;
const double ganancia_rumbo_inercial = 2.0;

const double giro_por_lateral = 0;

const double diametro_rueda_cm = 10.16;
const double escala_giro = 1.0;

volatile bool modo_campo = true;
volatile bool calibrando = false;
volatile double posicion_x_cm = 0, posicion_y_cm = 0, angulo_grados = 0;

int puerto_del_inercial = -1;

int buscar_inercial() {
  V5_DeviceType tipos[32];
  const int puertos = vexDeviceGetStatus(tipos);
  for (int indice = 0; indice < puertos && indice < 21; ++indice)
    if (tipos[indice] == kDeviceTypeImuSensor) return indice;
  return -1;
}

inertial& sensor_inercial() {
  static inertial sensor(puerto_del_inercial);
  return sensor;
}

bool sensor_funciona() { return puerto_del_inercial >= 0 && sensor_inercial().installed() && !calibrando; }

double rumbo_grados() { return sensor_inercial().rotation(degrees) * escala_giro; }

double giro_del_robot(double giro_por_encoders) {
  return sensor_funciona() ? rumbo_grados() : giro_por_encoders;
}

int leer_eje(const vex::controller::axis& eje) {
  const int valor = eje.position(percent);
  return (valor > zona_muerta || valor < -zona_muerta) ? valor : 0;
}

double rpm_maxima_de_rueda(double relacion) { return rpm_motor_max * fabs(relacion); }
const double rpm_rueda_tope = tope_para_autorregular *
    fmin(fmin(rpm_maxima_de_rueda(relacion_delantera_izquierda), rpm_maxima_de_rueda(relacion_delantera_derecha)),
         fmin(rpm_maxima_de_rueda(relacion_trasera_izquierda), rpm_maxima_de_rueda(relacion_trasera_derecha)));

const double relacion_mas_rapida = fmax(fmax(fabs(relacion_delantera_izquierda), fabs(relacion_delantera_derecha)),
                                        fmax(fabs(relacion_trasera_izquierda), fabs(relacion_trasera_derecha)));
void igualar_fuerza(motor& rueda, double relacion) { rueda.setMaxTorque(100 * fabs(relacion) / relacion_mas_rapida, percent); }

double mover_rueda(motor& rueda, double relacion, double porcentaje, bool robot_quieto) {
  if (robot_quieto) {
    rueda.stop(brake);
    return 0;
  }
  if (porcentaje == 0) {
    rueda.stop(coast);
    return 0;
  }
  const double rpm_pedidas = porcentaje / 100 * rpm_rueda_tope / relacion;
  rueda.spin(forward, rpm_pedidas, rpm);
  return rpm_pedidas;
}

void mover_con_botones(motor& pieza, bool hacia_adelante, bool hacia_atras, double velocidad) {
  if (hacia_adelante == hacia_atras) pieza.stop(hold);
  else pieza.spin(hacia_adelante ? forward : reverse, velocidad, percent);
}

volatile double rpm_pedidas_por_rueda[4] = {0, 0, 0, 0};

void mostrar_rueda(const char* nombre, motor& rueda, int puerto, int indice) {
  const int y = 20 + indice * 20;
  if (!rueda.installed()) {
    cerebro.Screen.printAt(10, y, true, "%s P%-2d SIN CONEXION                           ", nombre, puerto);
    return;
  }
  cerebro.Screen.printAt(10, y, true, "%s P%-2d %4.0f/%4.0f rpm %4.2fNm %3.1fA %2.0fC   ", nombre, puerto,
                         rpm_pedidas_por_rueda[indice], rueda.velocity(rpm),
                         rueda.torque(Nm), rueda.current(amp), rueda.temperature(celsius));
}

void mostrar_pieza(const char* nombre, motor& pieza, int puerto, int y) {
  if (!pieza.installed()) cerebro.Screen.printAt(10, y, true, "%-16s P%-2d SIN CONEXION          ", nombre, puerto);
  else cerebro.Screen.printAt(10, y, true, "%-16s P%-2d %6.0f grados %3.1fA %2.0fC   ", nombre, puerto,
                              pieza.position(degrees), pieza.current(amp), pieza.temperature(celsius));
}

const char* nombre_del_modo() {
  if (calibrando) return "CALIBRANDO NO MOVER";
  if (!modo_campo) return "ROBOT";
  return sensor_funciona() ? "CAMPO" : "CAMPO: SIN SENSOR";
}

void mostrar_en_pantallas() {
  cerebro.Screen.clearScreen();
  const char* modo_mostrado = nullptr;
  while (true) {
    mostrar_rueda("DI", rueda_delantera_izquierda, 19, 0);
    mostrar_rueda("DD", rueda_delantera_derecha, 12, 1);
    mostrar_rueda("TI", rueda_trasera_izquierda, 9, 2);
    mostrar_rueda("TD", rueda_trasera_derecha, 2, 3);
    mostrar_pieza("brazo 1a mitad", brazo_primera_mitad, 10, 100);
    mostrar_pieza("brazo 2a mitad", brazo_segunda_mitad, 11, 120);
    mostrar_pieza("garra abrir", garra_abrir_cerrar, 13, 140);
    mostrar_pieza("garra rotar", garra_rotar, 14, 160);
    if (puerto_del_inercial >= 0)
      cerebro.Screen.printAt(10, 185, true, "INERCIAL P%-2d  %-20s", puerto_del_inercial + 1, nombre_del_modo());
    else
      cerebro.Screen.printAt(10, 185, true, "SIN INERCIAL: maneja relativo al robot     ");
    cerebro.Screen.printAt(10, 210, true, "X %6.1f cm  Y %6.1f cm  angulo %7.1f   ", posicion_x_cm, posicion_y_cm, angulo_grados);

    const char* modo = nombre_del_modo();
    if (modo != modo_mostrado) {
      modo_mostrado = modo;
      control.Screen.clearLine(1);
      control.Screen.setCursor(1, 1);
      control.Screen.print("%s", modo);
    }
    control.Screen.setCursor(2, 1);
    control.Screen.print("X%5.0f Y%5.0f %4.0f   ", posicion_x_cm, posicion_y_cm, angulo_grados);
    wait(200, msec);
  }
}

struct cuatro_ruedas {
  double delantera_izquierda, delantera_derecha, trasera_izquierda, trasera_derecha;
};

cuatro_ruedas reducir_hasta_100(cuatro_ruedas ruedas) {
  const double mas_rapida = fmax(fmax(fabs(ruedas.delantera_izquierda), fabs(ruedas.delantera_derecha)),
                                 fmax(fabs(ruedas.trasera_izquierda), fabs(ruedas.trasera_derecha)));
  if (mas_rapida <= 100) return ruedas;
  const double factor = 100 / mas_rapida;
  return {ruedas.delantera_izquierda * factor, ruedas.delantera_derecha * factor,
          ruedas.trasera_izquierda * factor, ruedas.trasera_derecha * factor};
}

struct movimiento_plano {
  double adelante, izquierda;
};

movimiento_plano rotar(movimiento_plano movimiento, double angulo) {
  const double coseno = cos(angulo), seno = sin(angulo);
  return {movimiento.adelante * coseno - movimiento.izquierda * seno,
          movimiento.adelante * seno + movimiento.izquierda * coseno};
}

struct estado_drift {
  double rumbo = 0;
  movimiento_plano inercia_en_piso{0, 0};
};

movimiento_plano movimiento_con_drift(estado_drift& drift, movimiento_plano pedido_al_robot, double giro_porcentaje) {
  if (sensor_funciona()) drift.rumbo = -rumbo_grados() * M_PI / 180;
  else drift.rumbo -= giro_porcentaje / 100 * giro_maximo_rad_por_s * segundos_por_ciclo;
  const double agarre = giro_porcentaje != 0 ? agarre_girando : agarre_normal;
  const movimiento_plano pedido_en_piso = rotar(pedido_al_robot, drift.rumbo);
  drift.inercia_en_piso.adelante += (pedido_en_piso.adelante - drift.inercia_en_piso.adelante) * agarre;
  drift.inercia_en_piso.izquierda += (pedido_en_piso.izquierda - drift.inercia_en_piso.izquierda) * agarre;
  return rotar(drift.inercia_en_piso, -drift.rumbo);
}

double grados_de_rueda(motor& rueda, double relacion) { return rueda.position(degrees) * relacion; }

double giro_medido_por_encoders() {
  return (grados_de_rueda(rueda_delantera_izquierda, relacion_delantera_izquierda) +
          grados_de_rueda(rueda_trasera_izquierda, relacion_trasera_izquierda) -
          grados_de_rueda(rueda_delantera_derecha, relacion_delantera_derecha) -
          grados_de_rueda(rueda_trasera_derecha, relacion_trasera_derecha)) / 4;
}

struct odometria {
  double grados_anteriores[4] = {0, 0, 0, 0};
  double rumbo_anterior = 0;
  movimiento_plano en_cancha{0, 0};
};

void leer_grados_de_ruedas(double grados[4]) {
  grados[0] = grados_de_rueda(rueda_delantera_izquierda, relacion_delantera_izquierda);
  grados[1] = grados_de_rueda(rueda_delantera_derecha, relacion_delantera_derecha);
  grados[2] = grados_de_rueda(rueda_trasera_izquierda, relacion_trasera_izquierda);
  grados[3] = grados_de_rueda(rueda_trasera_derecha, relacion_trasera_derecha);
}

void poner_origen_aqui(odometria& odo) {
  leer_grados_de_ruedas(odo.grados_anteriores);
  odo.rumbo_anterior = 0;
  odo.en_cancha = {0, 0};
}

void actualizar_posicion(odometria& odo, double rumbo) {
  const double cm_por_grado = M_PI * diametro_rueda_cm / 360;
  double ahora[4], d[4];
  leer_grados_de_ruedas(ahora);
  for (int i = 0; i < 4; i++) {
    d[i] = (ahora[i] - odo.grados_anteriores[i]) * cm_por_grado;
    odo.grados_anteriores[i] = ahora[i];
  }
  const double adelante_codigo = (d[0] + d[1] + d[2] + d[3]) / 4;
  const double lateral_codigo = (d[0] - d[1] - d[2] + d[3]) / 4;
  const movimiento_plano en_robot{lateral_codigo, adelante_codigo};
  const double rumbo_medio = (rumbo + odo.rumbo_anterior) / 2 * M_PI / 180;
  odo.rumbo_anterior = rumbo;
  const movimiento_plano paso = rotar(en_robot, -rumbo_medio);
  odo.en_cancha.adelante += paso.adelante;
  odo.en_cancha.izquierda += paso.izquierda;
}

bool recien_presionado(bool presionado_ahora, bool& estaba_presionado) {
  const bool recien = presionado_ahora && !estaba_presionado;
  estaba_presionado = presionado_ahora;
  return recien;
}

void autonomous(void) {}

void usercontrol(void) {
  igualar_fuerza(rueda_delantera_izquierda, relacion_delantera_izquierda);
  igualar_fuerza(rueda_delantera_derecha, relacion_delantera_derecha);
  igualar_fuerza(rueda_trasera_izquierda, relacion_trasera_izquierda);
  igualar_fuerza(rueda_trasera_derecha, relacion_trasera_derecha);
  brazo_primera_mitad.setMaxTorque(fuerza_brazo, percent);
  brazo_segunda_mitad.setMaxTorque(fuerza_brazo, percent);

  puerto_del_inercial = buscar_inercial();
  thread hilo_pantalla(mostrar_en_pantallas);
  if (puerto_del_inercial >= 0) {
    calibrando = true;
    sensor_inercial().calibrate();
    wait(100, msec);
    while (sensor_inercial().isCalibrating()) wait(20, msec);
    calibrando = false;
    control.rumble("-");
  }

  estado_drift drift;
  odometria odo;
  poner_origen_aqui(odo);
  const double ganancia = puerto_del_inercial >= 0 ? ganancia_rumbo_inercial : ganancia_rumbo;
  double giro_de_referencia = giro_del_robot(giro_medido_por_encoders());
  bool x_estaba = false, b_estaba = false;

  while (true) {
    if (recien_presionado(control.ButtonX.pressing(), x_estaba) && sensor_funciona()) {
      sensor_inercial().resetRotation();
      poner_origen_aqui(odo);
      giro_de_referencia = giro_del_robot(giro_medido_por_encoders());
      control.rumble(".");
    }
    if (recien_presionado(control.ButtonB.pressing(), b_estaba)) {
      modo_campo = !modo_campo;
      control.rumble(modo_campo ? "-" : "..");
    }

    if (sensor_funciona()) {
      const double rumbo = rumbo_grados();
      actualizar_posicion(odo, rumbo);
      posicion_x_cm = -odo.en_cancha.izquierda;
      posicion_y_cm = odo.en_cancha.adelante;
      angulo_grados = rumbo;
    }

    double adelante = leer_eje(control.Axis3);
    double lateral = leer_eje(control.Axis4);
    const double giro = leer_eje(control.Axis1);
    const bool gatillo_derecha = control.ButtonR1.pressing();
    const bool gatillo_izquierda = control.ButtonL1.pressing();
    const bool gatillo_activo = gatillo_derecha != gatillo_izquierda;
    if (gatillo_activo) {
      adelante = 0;
      lateral = gatillo_derecha ? velocidad_gatillos : -velocidad_gatillos;
    }
    const bool piloto_pide_algo = adelante != 0 || lateral != 0 || giro != 0;

    if (modo_campo && sensor_funciona() && !gatillo_activo) {
      const movimiento_plano en_robot = rotar({adelante, -lateral}, rumbo_grados() * M_PI / 180);
      adelante = en_robot.adelante;
      lateral = -en_robot.izquierda;
    }

    const double adelante_pedido = adelante;
    adelante = -lateral;
    lateral = adelante_pedido;

    const movimiento_plano movimiento = movimiento_con_drift(drift, {adelante, -lateral}, giro);
    adelante = movimiento.adelante;
    lateral = -movimiento.izquierda;

    double correccion_rumbo = 0;
    const bool se_mueve_sin_pedir_giro = giro == 0 && (fabs(adelante) > 0.5 || fabs(lateral) > 0.5);
    if (se_mueve_sin_pedir_giro) {
      const double giro_no_pedido = giro_del_robot(giro_medido_por_encoders()) - giro_de_referencia;
      correccion_rumbo = fmax(-correccion_rumbo_maxima, fmin(correccion_rumbo_maxima, -ganancia * giro_no_pedido));
      if (!sensor_funciona()) correccion_rumbo += giro_por_lateral * lateral;
    } else {
      giro_de_referencia = giro_del_robot(giro_medido_por_encoders());
    }
    const double giro_total = giro + correccion_rumbo;

    const cuatro_ruedas ruedas = reducir_hasta_100({adelante + lateral + giro_total, adelante - lateral - giro_total,
                                                    adelante - lateral + giro_total, adelante + lateral - giro_total});

    const bool robot_quieto = !piloto_pide_algo && fabs(adelante) < 0.5 && fabs(lateral) < 0.5;
    rpm_pedidas_por_rueda[0] = mover_rueda(rueda_delantera_izquierda, relacion_delantera_izquierda, ruedas.delantera_izquierda, robot_quieto);
    rpm_pedidas_por_rueda[1] = mover_rueda(rueda_delantera_derecha, relacion_delantera_derecha, ruedas.delantera_derecha, robot_quieto);
    rpm_pedidas_por_rueda[2] = mover_rueda(rueda_trasera_izquierda, relacion_trasera_izquierda, ruedas.trasera_izquierda, robot_quieto);
    rpm_pedidas_por_rueda[3] = mover_rueda(rueda_trasera_derecha, relacion_trasera_derecha, ruedas.trasera_derecha, robot_quieto);

    mover_con_botones(brazo_primera_mitad, control.ButtonUp.pressing(), control.ButtonDown.pressing(), velocidad_brazo);
    mover_con_botones(brazo_segunda_mitad, control.ButtonRight.pressing(), control.ButtonLeft.pressing(), velocidad_brazo);
    mover_con_botones(garra_abrir_cerrar, control.ButtonR2.pressing(), control.ButtonL2.pressing(), velocidad_garra);
    mover_con_botones(garra_rotar, control.ButtonA.pressing(), control.ButtonY.pressing(), velocidad_garra);

    wait(10, msec);
  }
}

int main() {
  competencia.autonomous(autonomous);
  competencia.drivercontrol(usercontrol);
  while (true) {
    wait(100, msec);
  }
}
