// Dispositivos y acciones del robot que comparten el manejo (main.cpp) y el autónomo (autonomo.cpp).
#pragma once
#include "vex.h"

extern vex::brain Brain;
extern vex::controller Controller1;
extern vex::competition Competition;
extern vex::motor delantera_izquierda, trasera_izquierda, delantera_derecha, trasera_derecha, brazo, garra;
extern volatile bool garra_cerrada;

void poner_garra(bool cerrar);
