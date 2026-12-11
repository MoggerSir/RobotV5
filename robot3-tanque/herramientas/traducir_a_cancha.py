#!/usr/bin/env python3
"""Convierte una grabación del simulador Override (robot TANQUE) en una ruta por COORDENADAS de la cancha.

Uso:  python3 herramientas/traducir_a_cancha.py <grabacion.json> [include/ruta_cancha.h]

Cancha (igual que la web): origen en la esquina interior inferior izquierda vista desde el público, X a la derecha,
Y hacia el fondo, ángulos en grados con 0 = +X y positivo antihorario. Distancias en cm.

La grabación se parte en tramos:
  - ADELANTE / ATRAS: lista de puntos (x, y) con la velocidad que llevaba el robot en cada uno; el robot la sigue con
    persecución pura y se corrige solo si se desvía.
  - GIRO: girar en su sitio hasta un ángulo de la cancha.
  - PAUSA: quedarse quieto (las pausas de la grabación).
Cada tramo lleva además a qué grados debe ir el brazo y si la garra va cerrada.
El robot puede empezar en cualquiera de los 4 lados: la ruta se gira alrededor del centro (lo hace el robot).
"""
import json
import math
import sys
from datetime import datetime
from pathlib import Path

PUNTA_GARRA_M = 0.077            # de la base de la pieza al eje de la garra (tipOffset de la web)
AVANZA_M = 0.002                 # por muestra (50 ms): menos que esto no cuenta como avanzar (4 cm/s)
GIRA_RAD = 0.01                  # por muestra: menos que esto no cuenta como girar (11 grados/s)
RACHA_MINIMA = 3                 # muestras: tipos más cortos se funden con el anterior
PAUSA_MINIMA_MS = 100
TOLERANCIA_CM = 1.0              # simplificación de los puntos de cada tramo


def validar_cancha(grabacion):
    campo, muestras = grabacion["field"], grabacion["samples"]
    ancho, alto = campo["inside_width_m"], campo["inside_height_m"]
    if not all(math.isfinite(v) and v > 0 for v in (ancho, alto)) or abs(ancho - alto) > 0.0001:
        raise ValueError("La ruta por paredes requiere una cancha cuadrada con medidas válidas.")
    if grabacion.get("source") == "cancha-tatamis-2d":
        lado_tatamis = campo["tatami_in"] * 0.0254 * campo["tatamis_por_lado"]
        if not math.isclose(ancho, lado_tatamis, rel_tol=0, abs_tol=0.0001):
            raise ValueError("La medida interior no coincide con el tamaño y cantidad de tatamis.")
    if len(muestras) < 2:
        raise ValueError("La grabación debe tener al menos dos muestras.")
    tiempo = -math.inf
    for n, muestra in enumerate(muestras):
        t, x, y, rumbo = (muestra[k] for k in ("t_s", "x_m", "y_m", "theta_rad"))
        if (not all(map(math.isfinite, (t, x, y, rumbo))) or t < 0 or t <= tiempo
                or not 0 <= x <= ancho or not 0 <= y <= alto):
            raise ValueError(f"Muestra {n} fuera de la cancha o con tiempo/pose inválidos.")
        tiempo = t


def grados_brazo(lift_m, modelo):
    def angulo(lift):
        return math.asin((lift + PUNTA_GARRA_M - modelo["pivot_z_m"]) / modelo["link_m"])
    return math.degrees(angulo(lift_m) - angulo(0.012))


def clasificar(muestras):
    """Tipo de cada intervalo: 'adelante', 'atras', 'giro' o 'quieto'."""
    tipos = []
    for a, b in zip(muestras, muestras[1:]):
        dx, dy = b["x_m"] - a["x_m"], b["y_m"] - a["y_m"]
        medio = (a["theta_rad"] + b["theta_rad"]) / 2
        avance = dx * math.cos(medio) + dy * math.sin(medio)
        giro = b["theta_rad"] - a["theta_rad"]
        if abs(avance) > AVANZA_M:
            tipos.append("adelante" if avance > 0 else "atras")
        elif abs(giro) > GIRA_RAD:
            tipos.append("giro")
        else:
            tipos.append("quieto")
    # Rachas muy cortas (un tirón de palanca) se funden con lo que venía haciendo.
    for i in range(1, len(tipos)):
        if tipos[i] != tipos[i - 1]:
            fin = i
            while fin < len(tipos) and tipos[fin] == tipos[i]:
                fin += 1
            if fin - i < RACHA_MINIMA and tipos[i] != "quieto":
                for k in range(i, fin):
                    tipos[k] = tipos[i - 1]
    return tipos


def simplificar(puntos, tolerancia):
    """Ramer-Douglas-Peucker sobre (x, y); conserva la velocidad del punto que queda."""
    def distancia(p, a, b):
        ab = (b[0] - a[0], b[1] - a[1])
        largo = ab[0] ** 2 + ab[1] ** 2
        f = 0 if largo == 0 else max(0, min(1, ((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / largo))
        return math.dist(p[:2], (a[0] + f * ab[0], a[1] + f * ab[1]))

    if len(puntos) <= 2:
        return puntos
    peor, indice = max((distancia(puntos[i], puntos[0], puntos[-1]), i) for i in range(1, len(puntos) - 1))
    if peor <= tolerancia:
        # La velocidad cambia a lo largo de una recta: se deja un punto cada ~10 cm para no perder el perfil.
        largo = math.dist(puntos[0][:2], puntos[-1][:2])
        if largo <= 10:
            return [puntos[0], puntos[-1]]
        indice = len(puntos) // 2
    return simplificar(puntos[: indice + 1], tolerancia)[:-1] + simplificar(puntos[indice:], tolerancia)


def traducir(grabacion):
    muestras = grabacion["samples"]
    modelo = grabacion["mechanism"]["lift_model"]
    cuadros = {round(c["t_s"], 4): c for c in grabacion["mechanism"]["objects"]}
    tipos = clasificar(muestras)
    tramos, i = [], 0
    while i < len(tipos):
        tipo, inicio = tipos[i], i
        while i < len(tipos) and tipos[i] == tipo:
            i += 1
        a, b = muestras[inicio], muestras[i]  # el intervalo inicio..i-1 va de la muestra inicio a la i
        cuadro = cuadros.get(round(b["t_s"], 4))
        brazo = grados_brazo(cuadro["lift_m"], modelo) if cuadro else 0.0
        garra = bool(cuadro and cuadro["closed"])
        if tipo == "quieto":
            ms = round((b["t_s"] - a["t_s"]) * 1000)
            if tramos and ms >= PAUSA_MINIMA_MS:  # la pausa del arranque no se guarda
                tramos.append({"tipo": "PAUSA", "pausa_ms": ms, "brazo": brazo, "garra": garra})
        elif tipo == "giro":
            tramos.append({"tipo": "GIRO", "rumbo": math.degrees(b["theta_rad"]), "brazo": brazo, "garra": garra,
                           "segundos": b["t_s"] - a["t_s"]})
        else:
            puntos = []
            for k in range(inicio, i + 1):
                m = muestras[k]
                anterior, siguiente = muestras[max(k - 1, 0)], muestras[min(k + 1, len(muestras) - 1)]
                dt = siguiente["t_s"] - anterior["t_s"]
                velocidad = math.hypot(siguiente["x_m"] - anterior["x_m"], siguiente["y_m"] - anterior["y_m"]) / dt * 100 if dt else 0
                puntos.append((m["x_m"] * 100, m["y_m"] * 100, velocidad))
            tramos.append({"tipo": "ADELANTE" if tipo == "adelante" else "ATRAS", "puntos": simplificar(puntos, TOLERANCIA_CM),
                           "brazo": brazo, "garra": garra, "segundos": b["t_s"] - a["t_s"]})
    while tramos and tramos[-1]["tipo"] == "PAUSA":  # la pausa del final no sirve
        tramos.pop()
    return tramos


def comprobar(grabacion, tramos):
    """La ruta por puntos debe pasar a menos de 3 cm de todo lo grabado mientras el robot avanzaba."""
    segmentos = []
    for t in tramos:
        if "puntos" in t:
            segmentos += list(zip(t["puntos"], t["puntos"][1:]))

    def a_segmento(p, a, b):
        ab = (b[0] - a[0], b[1] - a[1])
        largo = ab[0] ** 2 + ab[1] ** 2
        f = 0 if largo == 0 else max(0, min(1, ((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / largo))
        return math.dist(p, (a[0] + f * ab[0], a[1] + f * ab[1]))

    return max(min(a_segmento((m["x_m"] * 100, m["y_m"] * 100), a, b) for a, b in segmentos)
               for m in grabacion["samples"])


def lado_de_inicio(x, y, cancha):
    """Pared más cercana al inicio: 0 abajo (público), 1 derecha, 2 fondo, 3 izquierda (antihorario)."""
    return min(range(4), key=lambda k: (y, cancha - x, cancha - y, x)[k])


def escribir(ruta_json, grabacion, tramos, desvio_cm, salida):
    cancha = grabacion["field"]["inside_width_m"] * 100
    inicio = grabacion["samples"][0]
    x0, y0, rumbo0 = inicio["x_m"] * 100, inicio["y_m"] * 100, math.degrees(inicio["theta_rad"])
    fin = grabacion["samples"][-1]
    xf, yf, rumbof = fin["x_m"] * 100, fin["y_m"] * 100, math.degrees(fin["theta_rad"])
    lado = lado_de_inicio(x0, y0, cancha)
    grabada = grabacion.get("recorded_at")
    fecha = datetime.fromisoformat(grabada.replace("Z", "+00:00")).isoformat() if grabada else "fecha no registrada"
    lineas = [
        "// GENERADO por herramientas/traducir_a_cancha.py: no editar a mano, volver a generar desde la grabación.",
        f"// Grabación: {Path(ruta_json).name} ({fecha}).",
        f"// {len(tramos)} tramos; la ruta por puntos pasa a {desvio_cm:.1f} cm como máximo de lo grabado.",
        "#pragma once",
        '#include "navegacion.h"',
        "",
        "namespace cancha {",
        f"const double lado_cm = {cancha:.2f};",
        f"// Inicio grabado: pared {lado} (0 abajo/público, 1 derecha, 2 fondo, 3 izquierda).",
        f"const int lado_grabado = {lado};",
        f"const double inicio_x_cm = {x0:.2f}, inicio_y_cm = {y0:.2f}, inicio_rumbo_grados = {rumbo0:.2f};",
        f"const double fin_x_cm = {xf:.2f}, fin_y_cm = {yf:.2f}, fin_rumbo_grados = {rumbof:.2f};",
        "",
        "// Puntos de los tramos ADELANTE/ATRAS: x cm, y cm, velocidad grabada cm/s.",
        "const punto puntos[] = {",
    ]
    filas, primero = [], 0
    for numero, t in enumerate(tramos, 1):
        if "puntos" in t:
            lineas.append(f"    // Tramo {numero}: {t['tipo'].lower()}, {len(t['puntos'])} puntos, {t['segundos']:.2f} s grabados")
            for x, y, v in t["puntos"]:
                lineas.append(f"    {{{x:.1f}f, {y:.1f}f, {v:.1f}f}},")
            filas.append(f"    {{tipo_tramo::{t['tipo'].lower()}, {primero}, {len(t['puntos'])}, 0.f, 0, "
                         f"{t['brazo']:.1f}f, {'true' if t['garra'] else 'false'}}},")
            primero += len(t["puntos"])
        elif t["tipo"] == "GIRO":
            filas.append(f"    {{tipo_tramo::giro, 0, 0, {t['rumbo']:.1f}f, 0, {t['brazo']:.1f}f, "
                         f"{'true' if t['garra'] else 'false'}}},")
        else:
            filas.append(f"    {{tipo_tramo::pausa, 0, 0, 0.f, {t['pausa_ms']}, {t['brazo']:.1f}f, "
                         f"{'true' if t['garra'] else 'false'}}},")
    lineas += ["};", "", "// Tramos en orden: tipo, primer punto, cantidad, rumbo del giro (grados), pausa (ms), brazo, garra.",
               "const tramo tramos[] = {"] + filas + [
        "};", "const int cantidad_tramos = sizeof(tramos) / sizeof(tramos[0]);", "}", ""]
    with open(salida, "w") as archivo:
        archivo.write("\n".join(lineas))
    return lado


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    ruta_json = sys.argv[1]
    salida = sys.argv[2] if len(sys.argv) > 2 else "include/ruta_cancha.h"
    with open(ruta_json, encoding="utf-8") as archivo:
        grabacion = json.load(archivo)
    if grabacion.get("format") != "vex-override-recording-v1":
        sys.exit(f"Formato desconocido: {grabacion.get('format')}")
    if grabacion.get("robot", {}).get("drive") != "tank":
        sys.exit("Esta grabación no es del robot tanque: elige 'Tanque 6 ruedas · brazo' en el simulador.")
    try:
        validar_cancha(grabacion)
        tramos = traducir(grabacion)
        desvio = comprobar(grabacion, tramos)
    except (ValueError, KeyError, TypeError) as error:
        sys.exit(f"Grabación inválida: {error}")
    if desvio >= 3:
        sys.exit(f"La ruta por puntos se aleja {desvio:.1f} cm de lo grabado.")
    lado = escribir(ruta_json, grabacion, tramos, desvio, salida)
    cuenta = {k: sum(t["tipo"] == k for t in tramos) for k in ("ADELANTE", "ATRAS", "GIRO", "PAUSA")}
    puntos = sum(len(t.get("puntos", [])) for t in tramos)
    print(f"{len(tramos)} tramos {cuenta}, {puntos} puntos -> {salida}")
    print(f"inicio grabado en la pared {lado}; la ruta pasa a {desvio:.2f} cm como máximo de lo grabado")


if __name__ == "__main__":
    main()
