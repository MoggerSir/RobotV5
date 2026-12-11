// AUTONOMO POR COORDENADAS: la ruta de la web (ruta_cancha.h) corre en un hilo propio que vive todo el programa y
// espera pedidos. Mientras corre, es el único que manda a los motores; el manejo los deja en paz.
#pragma once

namespace autonomo {
enum class modo { competencia, prueba, calibracion };
void iniciar();            // una vez, desde main: calibra el inercial y arranca el hilo
void pedir(modo m);        // sin efecto si ya hay una ruta en curso
bool corriendo();

// Pared de inicio, elegida antes de jugar: 0 abajo (público), 1 derecha, 2 fondo, 3 izquierda.
void elegir_pared(int pared);
int pared();
const char* nombre_pared(int pared);

int tramo_actual();        // desde 1; 0 si no hay ruta
int total_tramos();
int recuperaciones();      // veces que se atascó y se recuperó en la última ruta
void posicion(double& x_cm, double& y_cm, double& rumbo_grados);
const char* estado_inercial();
double angulo_inercial_grados();   // lectura en vivo del IMU (+ = giro a la izquierda)
double avance_encoders_cm();       // lectura en vivo de los encoders del tren (cm)
double calibracion_cm();           // lo que los encoders creen que avanzó en la prueba de 1 m
bool giro_invertido();             // la comprobación del arranque encontró los lados del tren al revés
// Sensores de distancia en vivo (0 = frente, 1 = lado). distancia_cm: -1 si no ve nada o está fuera de 2-200 cm.
bool distancia_conectada(int sensor);
double distancia_cm(int sensor);
}
