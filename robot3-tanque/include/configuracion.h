// CONFIGURACION DEL ROBOT 3 (tanque de 6 ruedas omni con brazo de 4 barras y garra de pinza)
// Medidas: 14.5" de largo x 13.5" de ancho, ruedas de 3", torre a 15.5" del piso, garra hasta 18.5".
// "CONFIRMAR" = elegido sin ver el robot: revisar y cambiar aquí. La pantalla del Brain muestra cada
// motor con su puerto y "SIN CONEXION" si no está.
#pragma once
#include "vex.h"

namespace configuracion {

// TREN: 4 motores, 2 por lado, todos en control de velocidad. Las 2 ruedas de en medio no tienen motor.
const int puerto_delantera_izquierda = 1;   // CONFIRMAR
const int puerto_trasera_izquierda = 2;     // CONFIRMAR
const int puerto_delantera_derecha = 10;    // CONFIRMAR
const int puerto_trasera_derecha = 9;       // CONFIRMAR
// Con la palanca adelante las 4 ruedas deben avanzar. Normalmente se invierte un lado.
const bool invertir_izquierda = true;       // probado: con false iba al revés
const bool invertir_derecha = false;        // probado: con true iba al revés
const vex::gearSetting cartucho_tren = vex::ratio18_1;  // CONFIRMAR: verde, 200 rpm
const double rpm_tren = 200;                // tope del cartucho; la palanca a fondo pide esto

// BRAZO (4 barras): un motor en la torre mueve el engrane grande.
const int puerto_brazo = 8;                 // CONFIRMAR
const bool invertir_brazo = false;          // CONFIRMAR: con L1 el brazo debe subir
const vex::gearSetting cartucho_brazo = vex::ratio36_1;  // CONFIRMAR: rojo, 100 rpm
const double velocidad_brazo = 60;          // %
// Recorrido del brazo: de abajo (garra casi en el piso) a lo más alto (garra a 18.5"), como en la web:
// de -22 a +47.5 grados = 69.5 grados de brazo. El motor gira más que el brazo por los engranes.
const double vueltas_motor_por_vuelta_brazo = 7.0;  // CONFIRMAR: dientes del engrane grande / dientes del piñón
const double recorrido_brazo_grados = 69.5;
// Al encender, el brazo debe estar ABAJO: esa posición es el cero. Con límites apagados el brazo no se frena solo.
const bool usar_limites_brazo = true;

// GARRA (pinza): A abre y cierra.
const int puerto_garra = 5;                 // CONFIRMAR
const bool invertir_garra = false;          // CONFIRMAR: al cerrar, las mordazas deben juntarse
const vex::gearSetting cartucho_garra = vex::ratio18_1;  // CONFIRMAR
const double velocidad_garra = 60;          // %
const double fuerza_garra = 40;             // % de torque al cerrar: aprieta la pieza sin forzar el motor

const int periodo_ms = 10;

// SENSORES DE DISTANCIA (pendientes de instalar): puertos CONFIRMAR. El montaje (posición, ángulo, altura) está en
// include/navegador.h (ajustes: sensor_frente, sensor_lado).
const int puerto_distancia_frente = 13;     // CONFIRMAR
const int puerto_distancia_lado = 14;       // CONFIRMAR

// SENSOR INERCIAL: da el ángulo del robot para ubicarse en la cancha aunque las ruedas patinen al girar.
// Se calibra al encender con el robot quieto. La ruta requiere el sensor calibrado y conectado.
const int puerto_inercial = 12;
// Montado 3" a la izquierda del centro. En un robot rígido el ángulo medido es el mismo; la aceleración centrípeta/
// tangencial al girar a <=100 grados/s es pequeña (~0.04 g), pero el detector de choque igual filtra picos breves.
const double inercial_izquierda_cm = 3 * 2.54;

// AUTONOMO POR COORDENADAS (ver README). El resto de los ajustes de la ruta está en include/navegador.h (ajustes).
const double diametro_rueda_cm = 3 * 2.54;            // MEDIR: ruedas de 3"
const double vueltas_motor_por_vuelta_rueda = 1.0;    // CALIBRAR con la prueba de 1 m (Y sostenido)
const double via_cm = 2 * (13.5 / 2 - 1.1) * 2.54;    // entre centros de ruedas izquierdas y derechas: 11.3"
const double velocidad_ruta = 0.85;                   // 85 % de la velocidad grabada: más preciso y menos patinaje
const double velocidad_maxima_cm_s = 45;              // tope suave: los motores de velocidad no se descontrolan en curvas
const double fuerza_tren_autonomo = 65;               // % de torque del tren en autónomo (tope ~1.625 A por motor V5)
const double ganancia_brazo_pct_por_grado = 2.0;      // brazo: % de velocidad por grado de motor de error
}
