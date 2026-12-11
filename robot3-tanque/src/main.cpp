// ROBOT 3: tanque de 6 ruedas omni (4 motores, las 2 de en medio sin motor), brazo de 4 barras y garra de pinza.
// Se maneja igual que en el simulador web:
//   palanca izquierda: adelante/atrás, y de lado para doblar      palanca derecha: girar en su sitio
//   L1 sube el brazo, R1 lo baja                                   A abre o cierra la garra
//   B sostenido 1 s con las palancas al centro: probar el autónomo (mover una palanca lo cancela)
//   Y sostenido 1 s: calibrar, avanza 1 m recto según los encoders (medir con cinta lo que avanzó)
//   Cruceta izquierda/derecha o tocar la pantalla del Brain (también con el robot deshabilitado antes de jugar):
//   elegir la pared donde empieza el autónomo
#include "vex.h"
#include "autonomo.h"
#include "configuracion.h"
#include "manejo.h"
#include "robot.h"

using namespace vex;
using namespace configuracion;

brain Brain;
controller Controller1(primary);
competition Competition;

// Los puertos del SDK van de 0 a 20; en el Brain se rotulan 1 a 21.
motor delantera_izquierda(puerto_delantera_izquierda - 1, cartucho_tren, invertir_izquierda);
motor trasera_izquierda(puerto_trasera_izquierda - 1, cartucho_tren, invertir_izquierda);
motor delantera_derecha(puerto_delantera_derecha - 1, cartucho_tren, invertir_derecha);
motor trasera_derecha(puerto_trasera_derecha - 1, cartucho_tren, invertir_derecha);
motor brazo(puerto_brazo - 1, cartucho_brazo, invertir_brazo);
motor garra(puerto_garra - 1, cartucho_garra, invertir_garra);

// Los escribe el ciclo de manejo y los lee el hilo de pantalla.
volatile double lado_izquierdo = 0, lado_derecho = 0;
volatile bool garra_cerrada = false;

// Velocidad de cada lado en fracción del tope (-1 a 1). El motor regula solo para mantener esas rpm.
void mover_lado(motor& delantera, motor& trasera, double fraccion) {
  if (fraccion == 0) {
    delantera.stop(brake);
    trasera.stop(brake);
    return;
  }
  delantera.spin(forward, fraccion * rpm_tren, velocityUnits::rpm);
  trasera.spin(forward, fraccion * rpm_tren, velocityUnits::rpm);
}

double grados_brazo() { return brazo.position(degrees) / vueltas_motor_por_vuelta_brazo; }

// L1 sube y R1 baja; suelto, el brazo se queda donde está (hold) para que no caiga con el peso.
// Con límites, no pasa de abajo (donde estaba al encender) ni de lo más alto.
void mover_brazo(bool subir, bool bajar) {
  double pedido = subir == bajar ? 0 : subir ? velocidad_brazo : -velocidad_brazo;
  if (usar_limites_brazo) {
    const double angulo = grados_brazo();
    if (pedido > 0 && angulo >= recorrido_brazo_grados) pedido = 0;
    if (pedido < 0 && angulo <= 0) pedido = 0;
  }
  if (pedido == 0) brazo.stop(hold);
  else brazo.spin(forward, pedido, velocityUnits::pct);
}

// Cerrar: gira con torque limitado y se queda apretando la pieza (el motor se frena contra ella sin forzarse).
// Abrir: vuelve a la posición en que estaba abierta al encender.
void poner_garra(bool cerrar) {
  garra_cerrada = cerrar;
  if (cerrar) garra.spin(forward, velocidad_garra, velocityUnits::pct);
  else garra.spinToPosition(0, degrees, velocidad_garra, velocityUnits::pct, false);
}

void mostrar_motor(int fila, const char* nombre, motor& m, int puerto) {
  const int y = 20 + fila * 20;
  if (!m.installed()) {
    Brain.Screen.printAt(10, y, true, "%-12s P%-2d SIN CONEXION                  ", nombre, puerto);
    return;
  }
  Brain.Screen.printAt(10, y, true, "%-12s P%-2d %6.0f rpm %4.1fA %3.0fC        ", nombre, puerto, m.velocity(rpm),
                       m.current(amp), m.temperature(celsius));
}

// Texto de un sensor de distancia: "123.4 cm", "nada" (no ve objeto o > 2 m) o "SIN CONEX".
const char* texto_distancia(int sensor, char* texto, size_t tamano) {
  if (!autonomo::distancia_conectada(sensor)) snprintf(texto, tamano, "SIN CONEX");
  else {
    const double cm = autonomo::distancia_cm(sensor);
    if (cm < 0) snprintf(texto, tamano, "nada");
    else snprintf(texto, tamano, "%.1f cm", cm);
  }
  return texto;
}

// Pantallas en un hilo aparte: escribir al control va por radio y es lento; así no frena el manejo.
int pantallas() {
  Brain.Screen.clearScreen();
  Controller1.Screen.clearScreen();
  bool izquierda_antes = false, derecha_antes = false, toque_antes = false;
  int renglon_control = 0;
  char texto_frente[16], texto_lado[16];
  while (true) {
    mostrar_motor(0, "tren DI", delantera_izquierda, puerto_delantera_izquierda);
    mostrar_motor(1, "tren TI", trasera_izquierda, puerto_trasera_izquierda);
    mostrar_motor(2, "tren DD", delantera_derecha, puerto_delantera_derecha);
    mostrar_motor(3, "tren TD", trasera_derecha, puerto_trasera_derecha);
    mostrar_motor(4, "brazo", brazo, puerto_brazo);
    mostrar_motor(5, "garra", garra, puerto_garra);
    Brain.Screen.printAt(10, 150, true, "lados: izq %4.0f%%  der %4.0f%%          ", lado_izquierdo * 100, lado_derecho * 100);
    Brain.Screen.printAt(10, 170, true, "brazo %5.1f de %4.1f grados   garra %s      ", grados_brazo(),
                         recorrido_brazo_grados, garra_cerrada ? "CERRADA" : "abierta");
    double x, y, angulo;
    autonomo::posicion(x, y, angulo);
    if (autonomo::corriendo())
      Brain.Screen.printAt(10, 190, true, "RUTA tramo %d/%d  x %5.0f y %5.0f cm  %5.0f gr  rec %d   ", autonomo::tramo_actual(),
                           autonomo::total_tramos(), x, y, angulo, autonomo::recuperaciones());
    else if (autonomo::calibracion_cm() != 0)
      Brain.Screen.printAt(10, 190, true, "CALIBRACION: pidio 100 cm, encoders %.1f cm           ", autonomo::calibracion_cm());
    else
      Brain.Screen.printAt(10, 190, true, "ultima ruta: termino en x %5.0f y %5.0f, %d recuperaciones  ", x, y,
                           autonomo::recuperaciones());
    const double corriente = (delantera_izquierda.current(amp) + trasera_izquierda.current(amp) +
                              delantera_derecha.current(amp) + trasera_derecha.current(amp)) / 4;
    Brain.Screen.printAt(10, 210, true, "IMU P%d:%s %5.1fgr  enc:%5.1fcm  %.1fA   ", puerto_inercial,
                         autonomo::estado_inercial(), autonomo::angulo_inercial_grados(),
                         autonomo::avance_encoders_cm(), corriente);
    Brain.Screen.printAt(10, 230, true, "INICIO: pared %-16s centro, espalda a la pared  ", autonomo::nombre_pared(autonomo::pared()));

    // Selector de pared: cruceta o tocar la pantalla. Corre siempre, también con el robot deshabilitado.
    const bool izquierda = Controller1.ButtonLeft.pressing(), derecha = Controller1.ButtonRight.pressing();
    const bool toque = Brain.Screen.pressing();
    if (izquierda && !izquierda_antes) autonomo::elegir_pared(autonomo::pared() - 1);
    if ((derecha && !derecha_antes) || (toque && !toque_antes)) autonomo::elegir_pared(autonomo::pared() + 1);
    izquierda_antes = izquierda, derecha_antes = derecha, toque_antes = toque;

    Brain.Screen.printAt(10, 250, true, "DIST frente P%d: %-10s  lado P%d: %-10s  ", puerto_distancia_frente,
                         texto_distancia(0, texto_frente, sizeof texto_frente), puerto_distancia_lado,
                         texto_distancia(1, texto_lado, sizeof texto_lado));

    // Control: 3 renglones de 19 letras, uno debajo del otro. Se escribe UN renglón por vuelta: el control va por
    // radio y varias escrituras seguidas se pierden. Cada renglón se refresca cada 600 ms.
    Controller1.Screen.setCursor(renglon_control + 1, 1);
    if (renglon_control == 0) {
      if (autonomo::corriendo()) Controller1.Screen.print("RUTA %2d/%2d rec %d     ", autonomo::tramo_actual(),
                                                          autonomo::total_tramos(), autonomo::recuperaciones());
      else Controller1.Screen.print("Inicio: %-12s", autonomo::nombre_pared(autonomo::pared()));
    } else if (renglon_control == 1) {
      Controller1.Screen.print("Frente: %-11s", texto_distancia(0, texto_frente, sizeof texto_frente));
    } else {
      Controller1.Screen.print("Lado:   %-11s", texto_distancia(1, texto_lado, sizeof texto_lado));
    }
    renglon_control = (renglon_control + 1) % 3;
    wait(200, msec);
  }
  return 0;
}

void pre_auton() {
  // El brazo arranca abajo y la garra abierta: esas posiciones son el cero de sus encoders.
  brazo.resetPosition();
  garra.resetPosition();
  garra.setMaxTorque(fuerza_garra, percent);
}

// La ruta corre en su propio hilo y se detiene sola si el campo sale del autónomo.
void autonomous() { autonomo::pedir(autonomo::modo::competencia); }

void usercontrol() {
  double izquierda = 0, derecha = 0;
  bool a_antes = false;
  int ms_b = 0, ms_y = 0;
  uint32_t antes = timer::system();
  while (true) {
    const uint32_t ahora = timer::system();
    const double segundos = fmin((ahora - antes) / 1000.0, .05);  // si el ciclo se atrasa, no da un salto
    antes = ahora;

    const manejo::palancas p = manejo::leer_palancas(Controller1.Axis3.position(), Controller1.Axis4.position(),
                                                     Controller1.Axis1.position());
    const bool palancas_al_centro = p.adelante == 0 && p.doblar == 0 && p.girar == 0;

    // B sostenido 1 s: probar el autónomo sin control de campo (desde la pared elegida).
    ms_b = Controller1.ButtonB.pressing() && palancas_al_centro && !autonomo::corriendo() ? ms_b + periodo_ms : 0;
    if (ms_b >= 1000) {
      ms_b = 0;
      autonomo::pedir(autonomo::modo::prueba);
    }
    ms_y = Controller1.ButtonY.pressing() && palancas_al_centro && !autonomo::corriendo() ? ms_y + periodo_ms : 0;
    if (ms_y >= 1000) {
      ms_y = 0;
      autonomo::pedir(autonomo::modo::calibracion);
    }
    // Mientras corre la ruta, ella manda a los motores; al terminar, el manejo arranca desde cero.
    if (autonomo::corriendo()) {
      izquierda = derecha = 0;
      wait(periodo_ms, msec);
      continue;
    }

    // Manejo: misma mezcla y misma rampa que la web.
    const manejo::lados pedido = manejo::mezclar(p);
    izquierda = manejo::acercar(izquierda, pedido.izquierda, segundos);
    derecha = manejo::acercar(derecha, pedido.derecha, segundos);
    mover_lado(delantera_izquierda, trasera_izquierda, izquierda);
    mover_lado(delantera_derecha, trasera_derecha, derecha);
    lado_izquierdo = izquierda;
    lado_derecho = derecha;

    mover_brazo(Controller1.ButtonL1.pressing(), Controller1.ButtonR1.pressing());
    const bool a = Controller1.ButtonA.pressing();
    if (a && !a_antes) poner_garra(!garra_cerrada);
    a_antes = a;

    wait(periodo_ms, msec);
  }
}

int main() {
  pre_auton();
  autonomo::iniciar();
  thread hilo_pantallas(pantallas);
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);
  while (true) wait(100, msec);
}
