#pragma once

namespace autonomo {
enum class modo { competencia, prueba, calibracion };
void iniciar();
void pedir(modo m);
bool corriendo();

void elegir_pared(int pared);
int pared();
const char* nombre_pared(int pared);

int tramo_actual();
int total_tramos();
int recuperaciones();
void posicion(double& x_cm, double& y_cm, double& rumbo_grados);
const char* estado_inercial();
double angulo_inercial_grados();
double avance_encoders_cm();
double calibracion_cm();
bool giro_invertido();
}
