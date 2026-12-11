#pragma once
#include "vex.h"

namespace configuracion {

const int puerto_delantera_izquierda = 1;
const int puerto_trasera_izquierda = 2;
const int puerto_delantera_derecha = 10;
const int puerto_trasera_derecha = 9;
const bool invertir_izquierda = true;
const bool invertir_derecha = false;
const vex::gearSetting cartucho_tren = vex::ratio18_1;
const double rpm_tren = 200;

const int puerto_brazo = 8;
const bool invertir_brazo = false;
const vex::gearSetting cartucho_brazo = vex::ratio36_1;
const double velocidad_brazo = 60;
const double vueltas_motor_por_vuelta_brazo = 7.0;
const double recorrido_brazo_grados = 69.5;
const bool usar_limites_brazo = true;

const int puerto_garra = 5;
const bool invertir_garra = false;
const vex::gearSetting cartucho_garra = vex::ratio18_1;
const double velocidad_garra = 60;
const double fuerza_garra = 40;

const int periodo_ms = 10;

const int puerto_inercial = 12;
const double inercial_izquierda_cm = 3 * 2.54;

const double diametro_rueda_cm = 3 * 2.54;
const double vueltas_motor_por_vuelta_rueda = 1.0;
const double via_cm = 2 * (13.5 / 2 - 1.1) * 2.54;
const double velocidad_ruta = 0.85;
const double velocidad_maxima_cm_s = 45;
const double fuerza_tren_autonomo = 65;
const double ganancia_brazo_pct_por_grado = 2.0;
}
