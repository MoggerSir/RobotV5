#include "vex.h"
using namespace vex;

brain cerebro;
controller control = controller(primary);
competition competencia;

motor rueda_delantera_izquierda = motor(PORT2, ratio18_1, false);
motor rueda_trasera_izquierda = motor(PORT12, ratio18_1, false);
motor rueda_delantera_derecha = motor(PORT9, ratio18_1, true);
motor rueda_trasera_derecha = motor(PORT19, ratio18_1, true);

inertial sensor_inercial = inertial(PORT10);

motor motor_puerto_6 = motor(PORT6, ratio18_1, true);
motor motor_puerto_7 = motor(PORT7, ratio18_1, true);

const int zona_muerta = 10;
const int velocidad_mecanismos = 50;
const int velocidad_atajo_lateral = 80;
const double desviacion_ignorada = 0.35;
const double paso_acelerar = 8;
const double paso_acelerar_empujando = 20;
const double paso_frenar = 20;
const double voltaje_maximo = 12;

const double agarre_drift = 0.03;
const double giro_maximo_rad_por_s = 3.2;
const double segundos_por_ciclo = 0.01;

const double diametro_rueda_cm = 10.5;
const double vueltas_rueda_por_vuelta_motor = 1.0;
const double cm_por_grado_motor = M_PI * diametro_rueda_cm * vueltas_rueda_por_vuelta_motor / 360;
const double escala_giro = 1.0;

volatile bool modo_empuje = false;
volatile bool modo_drift = false;
volatile bool hay_aviso_pendiente = false;
volatile bool modo_campo = true;
volatile bool sensor_funciona = false;
volatile bool sensor_calibrando = false;
volatile double posicion_x_cm = 0, posicion_y_cm = 0, angulo_grados = 0;

bool sensor_listo() {
  return sensor_inercial.installed() && !sensor_inercial.isCalibrating();
}

int leer_eje(const vex::controller::axis& eje) {
  const int valor = eje.position(percent);
  return (valor > zona_muerta || valor < -zona_muerta) ? valor : 0;
}

void mover_rueda(motor& rueda, double porcentaje, bool piloto_solto_todo) {
  if (piloto_solto_todo) rueda.stop(modo_empuje ? hold : brake);
  else if (porcentaje == 0) rueda.stop(coast);
  else rueda.spin(forward, porcentaje * voltaje_maximo / 100, volt);
}

void poner_torque_maximo() {
  motor* ruedas[4] = {&rueda_delantera_izquierda, &rueda_trasera_izquierda, &rueda_delantera_derecha, &rueda_trasera_derecha};
  for (motor* rueda : ruedas) rueda->setMaxTorque(100, percent);
}

void mostrar_avisos() {
  int ciclos_pantalla = 0;
  while (true) {
    if (hay_aviso_pendiente) {
      hay_aviso_pendiente = false;
      control.rumble(modo_empuje || modo_drift ? "--" : ".");
      control.Screen.clearLine(1);
      control.Screen.setCursor(1, 1);
      control.Screen.print("%s%s", modo_empuje ? "EMPUJE " : "", modo_drift ? "DRIFT" : (modo_empuje ? "" : "NORMAL"));
      control.Screen.clearLine(2);
      control.Screen.setCursor(2, 1);
      control.Screen.print(sensor_calibrando ? "CALIBRANDO NO MOVER" : !modo_campo ? "ROBOT" : sensor_funciona ? "CAMPO" : "CAMPO: SIN SENSOR");
    }
    if (++ciclos_pantalla % 5 == 0) {
      control.Screen.setCursor(3, 1);
      control.Screen.print("X%5.0f Y%5.0f %4.0f   ", posicion_x_cm, posicion_y_cm, angulo_grados);
      cerebro.Screen.printAt(10, 40, false, "X %6.1f cm   Y %6.1f cm   angulo %7.1f   ", posicion_x_cm, posicion_y_cm, angulo_grados);
    }
    wait(50, msec);
  }
}

void mover_mecanismo(motor& mecanismo, bool boton_adelante, bool boton_reversa) {
  if (boton_adelante) mecanismo.spin(forward, velocidad_mecanismos, percent);
  else if (boton_reversa) mecanismo.spin(reverse, velocidad_mecanismos, percent);
  else mecanismo.stop(brake);
}

double acercar(double actual, double pedido) {
  const bool acelerando = actual * pedido >= 0 && fabs(pedido) > fabs(actual);
  const double paso_subida = modo_empuje ? paso_acelerar_empujando : paso_acelerar;
  const double paso = acelerando ? paso_subida : paso_frenar;
  if (fabs(pedido - actual) <= paso) return pedido;
  return pedido > actual ? actual + paso : actual - paso;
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

double rumbo_grados() {
  return sensor_inercial.rotation(degrees) * escala_giro;
}

struct odometria {
  double grados_anteriores[4] = {0, 0, 0, 0};
  double rumbo_anterior = 0;
  movimiento_plano en_cancha{0, 0};
};

double grados_rueda(int indice) {
  motor* ruedas[4] = {&rueda_delantera_izquierda, &rueda_delantera_derecha, &rueda_trasera_izquierda, &rueda_trasera_derecha};
  return ruedas[indice]->position(degrees);
}

void poner_origen_aqui(odometria& odo) {
  for (int i = 0; i < 4; i++) odo.grados_anteriores[i] = grados_rueda(i);
  odo.rumbo_anterior = 0;
  odo.en_cancha = {0, 0};
}

void actualizar_posicion(odometria& odo, double rumbo) {
  double d[4];
  for (int i = 0; i < 4; i++) {
    const double ahora = grados_rueda(i);
    d[i] = (ahora - odo.grados_anteriores[i]) * cm_por_grado_motor;
    odo.grados_anteriores[i] = ahora;
  }
  const double adelante_codigo = (d[0] + d[1] + d[2] + d[3]) / 4 * M_SQRT2;
  const double lateral_codigo = (d[0] - d[1] - d[2] + d[3]) / 4 * M_SQRT2;
  const movimiento_plano en_robot{-adelante_codigo, -lateral_codigo};
  const double rumbo_medio = (rumbo + odo.rumbo_anterior) / 2 * M_PI / 180;
  odo.rumbo_anterior = rumbo;
  const movimiento_plano paso = rotar(en_robot, -rumbo_medio);
  odo.en_cancha.adelante += paso.adelante;
  odo.en_cancha.izquierda += paso.izquierda;
}

struct estado_drift {
  double rumbo = 0;
  movimiento_plano inercia_en_piso{0, 0};
};

movimiento_plano movimiento_con_drift(estado_drift& drift, movimiento_plano pedido_al_robot, double giro_porcentaje) {
  drift.rumbo -= giro_porcentaje / 100 * giro_maximo_rad_por_s * segundos_por_ciclo;
  const movimiento_plano pedido_en_piso = rotar(pedido_al_robot, drift.rumbo);
  drift.inercia_en_piso.adelante += (pedido_en_piso.adelante - drift.inercia_en_piso.adelante) * agarre_drift;
  drift.inercia_en_piso.izquierda += (pedido_en_piso.izquierda - drift.inercia_en_piso.izquierda) * agarre_drift;
  return rotar(drift.inercia_en_piso, -drift.rumbo);
}

void autonomous(void) {}

void usercontrol(void) {
  thread hilo_avisos(mostrar_avisos);
  double adelante_actual = 0, lateral_actual = 0, giro_actual = 0;
  bool x_estaba_presionado = false;
  bool y_estaba_presionado = false;
  bool a_estaba_presionado = false;
  bool b_estaba_presionado = false;
  hay_aviso_pendiente = true;
  estado_drift drift;
  odometria odo;
  poner_origen_aqui(odo);
  while (true) {
    const bool x_presionado = control.ButtonX.pressing();
    if (x_presionado && !x_estaba_presionado) {
      modo_empuje = !modo_empuje;
      if (modo_empuje) poner_torque_maximo();
      hay_aviso_pendiente = true;
    }
    x_estaba_presionado = x_presionado;

    const bool y_presionado = control.ButtonY.pressing();
    if (y_presionado && !y_estaba_presionado) {
      modo_drift = !modo_drift;
      drift = estado_drift();
      hay_aviso_pendiente = true;
    }
    y_estaba_presionado = y_presionado;

    const bool a_presionado = control.ButtonA.pressing();
    if (a_presionado && !a_estaba_presionado && sensor_listo()) {
      sensor_inercial.resetRotation();
      poner_origen_aqui(odo);
      hay_aviso_pendiente = true;
    }
    a_estaba_presionado = a_presionado;

    const bool b_presionado = control.ButtonB.pressing();
    if (b_presionado && !b_estaba_presionado) {
      modo_campo = !modo_campo;
      hay_aviso_pendiente = true;
    }
    b_estaba_presionado = b_presionado;

    const bool calibrando_ahora = sensor_inercial.installed() && sensor_inercial.isCalibrating();
    if (calibrando_ahora != sensor_calibrando) {
      sensor_calibrando = calibrando_ahora;
      if (!calibrando_ahora) poner_origen_aqui(odo);
      hay_aviso_pendiente = true;
    }
    if (calibrando_ahora) {
      motor* ruedas[4] = {&rueda_delantera_izquierda, &rueda_trasera_izquierda, &rueda_delantera_derecha, &rueda_trasera_derecha};
      for (motor* rueda : ruedas) rueda->stop(brake);
      wait(10, msec);
      continue;
    }

    const bool sensor_ahora = sensor_listo();
    if (sensor_ahora != sensor_funciona) {
      sensor_funciona = sensor_ahora;
      hay_aviso_pendiente = true;
    }
    if (sensor_funciona) {
      const double rumbo = rumbo_grados();
      actualizar_posicion(odo, rumbo);
      posicion_x_cm = -odo.en_cancha.izquierda;
      posicion_y_cm = odo.en_cancha.adelante;
      angulo_grados = rumbo;
    }

    double adelante = -leer_eje(control.Axis3);
    double lateral = leer_eje(control.Axis4);
    double giro = leer_eje(control.Axis1);

    const bool atajo_derecha = control.ButtonR1.pressing() || control.ButtonR2.pressing();
    const bool atajo_izquierda = control.ButtonL1.pressing() || control.ButtonL2.pressing();
    const bool atajo_activo = atajo_derecha != atajo_izquierda;
    if (atajo_activo) {
      adelante = 0;
      giro = 0;
      lateral = atajo_derecha ? velocidad_atajo_lateral : -velocidad_atajo_lateral;
    }

    if (fabs(lateral) < desviacion_ignorada * fabs(adelante)) lateral = 0;
    else if (fabs(adelante) < desviacion_ignorada * fabs(lateral)) adelante = 0;

    const bool piloto_pide_algo = adelante != 0 || lateral != 0 || giro != 0;

    const bool usar_campo = modo_campo && sensor_funciona && !atajo_activo;

    if (!modo_drift && !usar_campo && giro != 0) {
      adelante = 0;
      lateral = 0;
    }

    if (usar_campo) {
      const double rumbo = rumbo_grados() * M_PI / 180;
      const movimiento_plano en_robot = rotar({-adelante, -lateral}, rumbo);
      adelante = -en_robot.adelante;
      lateral = -en_robot.izquierda;
    }

    adelante_actual = acercar(adelante_actual, adelante);
    lateral_actual = acercar(lateral_actual, lateral);
    giro_actual = acercar(giro_actual, giro);
    adelante = adelante_actual;
    lateral = lateral_actual;
    giro = giro_actual;

    if (modo_drift) {
      const movimiento_plano con_inercia = movimiento_con_drift(drift, {adelante, -lateral}, giro);
      adelante = con_inercia.adelante;
      lateral = -con_inercia.izquierda;
    }

    const cuatro_ruedas ruedas = reducir_hasta_100({adelante + lateral + giro, adelante - lateral - giro,
                                                    adelante - lateral + giro, adelante + lateral - giro});

    const bool ya_se_detuvo = fabs(adelante) < 0.5 && fabs(lateral) < 0.5 && giro == 0;
    const bool piloto_solto_todo = !piloto_pide_algo && ya_se_detuvo;
    mover_rueda(rueda_delantera_izquierda, ruedas.delantera_izquierda, piloto_solto_todo);
    mover_rueda(rueda_delantera_derecha, ruedas.delantera_derecha, piloto_solto_todo);
    mover_rueda(rueda_trasera_izquierda, ruedas.trasera_izquierda, piloto_solto_todo);
    mover_rueda(rueda_trasera_derecha, ruedas.trasera_derecha, piloto_solto_todo);

    mover_mecanismo(motor_puerto_6, control.ButtonDown.pressing(), control.ButtonUp.pressing());
    mover_mecanismo(motor_puerto_7, control.ButtonRight.pressing(), control.ButtonLeft.pressing());

    wait(10, msec);
  }
}

int main() {
  sensor_inercial.calibrate();
  competencia.autonomous(autonomous);
  competencia.drivercontrol(usercontrol);
  while (true) {
    wait(100, msec);
  }
}
