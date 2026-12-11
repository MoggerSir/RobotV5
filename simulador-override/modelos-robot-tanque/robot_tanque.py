"""Robot tanque de 6 ruedas omni para el simulador Override, construido con medidas reales.

Uso (sin interfaz):
  blender -b --python robot_tanque.py -- <salida.glb> [vista.png]

Ejes de Blender: X adelante, Y izquierda, Z arriba; origen en el piso, al centro del chasis.
El exportador glTF los convierte a los de three.js (X adelante, Y arriba, -Z izquierda).

Nodos que el simulador mueve:
  BrazoInferior, BrazoSuperior: origen en su eje de giro, apuntan a +X en reposo (giro 0 = horizontal).
  Acoplador: pieza vertical que une las puntas de los dos brazos; su origen es la punta del brazo inferior.
La garra NO va aquí: el simulador monta la garra de pinza que ya tiene.
"""
import math
import sys

import bpy
import bmesh

PULGADA = 0.0254
LARGO, ANCHO = 14.5, 13.5          # chasis, pulgadas
DIAMETRO_RUEDA = 3.0
ALTO_TORRE = 1.5 + 14.0            # del piso a la punta de la torre (centro de rueda + 14")
PIVOTE_X = -5.0                    # ejes del brazo: atrás del centro
PIVOTE_INFERIOR_Z, SEPARACION_BRAZOS = 8.0, 1.5
LARGO_BRAZO = 12.0
LADO_BRAZO = 5.0                   # el brazo va del lado izquierdo, por dentro de la torre


def pulg(*valores):
    return tuple(v * PULGADA for v in valores)


# MATERIALES
def material(nombre, color, metal=0.0, rugoso=0.5, textura=None):
    m = bpy.data.materials.new(nombre)
    m.use_nodes = True
    m.diffuse_color = (*color, 1)  # el que usa la vista rápida de revisión
    bsdf = m.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (*color, 1)
    bsdf.inputs["Metallic"].default_value = metal
    bsdf.inputs["Roughness"].default_value = rugoso
    if textura:
        nodo = m.node_tree.nodes.new("ShaderNodeTexImage")
        nodo.image = textura
        m.node_tree.links.new(nodo.outputs["Color"], bsdf.inputs["Base Color"])
    return m


def imagen_perforada():
    """Patrón de los canales VEX: agujeros cuadrados cada 0.5" sobre aluminio. Una repetición = 1"."""
    lado = 64
    img = bpy.data.images.new("perforado", lado, lado)
    pixeles = []
    for y in range(lado):
        for x in range(lado):
            cx, cy = (x % 32) - 16, (y % 32) - 16
            hueco = abs(cx) < 6 and abs(cy) < 6
            pixeles += (0.08, 0.09, 0.1, 1) if hueco else (0.72, 0.74, 0.76, 1)
    img.pixels = pixeles
    img.pack()
    return img


bpy.ops.wm.read_factory_settings(use_empty=True)
perforado = imagen_perforada()
ALUMINIO = material("Aluminio", (0.75, 0.77, 0.8), 0.6, 0.38, perforado)
ACERO = material("Acero", (0.45, 0.47, 0.5), 0.7, 0.4, perforado)
NEGRO = material("Motor", (0.03, 0.03, 0.035), 0.1, 0.6)
VERDE = material("Engrane", (0.05, 0.32, 0.12), 0.0, 0.55)
RODILLO = material("Rodillo", (0.16, 0.42, 0.18), 0.0, 0.8)
GRIS = material("Maza", (0.42, 0.44, 0.46), 0.2, 0.5)
ROJO = material("Logo", (0.75, 0.05, 0.08), 0.1, 0.5)


def uv_caja(objeto):
    """UV por proyección de caja en pulgadas: cada pulgada repite el patrón de agujeros."""
    bm = bmesh.new()
    bm.from_mesh(objeto.data)
    capa = bm.loops.layers.uv.new()
    for cara in bm.faces:
        n = cara.normal
        eje = max(range(3), key=lambda i: abs(n[i]))
        u, v = [i for i in range(3) if i != eje]
        for bucle in cara.loops:
            p = objeto.matrix_world @ bucle.vert.co
            bucle[capa].uv = (p[u] / PULGADA, p[v] / PULGADA)
    bm.to_mesh(objeto.data)
    bm.free()


def caja(nombre, centro, medidas, mat, perforar=True):
    bpy.ops.mesh.primitive_cube_add(size=1, location=pulg(*centro))
    o = bpy.context.object
    o.name = nombre
    o.scale = pulg(*medidas)
    bpy.ops.object.transform_apply(scale=True)
    o.data.materials.append(mat)
    if perforar:
        uv_caja(o)
    return o


def cilindro(nombre, centro, radio, largo, mat, eje="Y", lados=20):
    rot = {"Y": (math.pi / 2, 0, 0), "X": (0, math.pi / 2, 0), "Z": (0, 0, 0)}[eje]
    bpy.ops.mesh.primitive_cylinder_add(vertices=lados, radius=radio * PULGADA, depth=largo * PULGADA,
                                        location=pulg(*centro), rotation=rot)
    o = bpy.context.object
    o.name = nombre
    o.data.materials.append(mat)
    return o


def engrane(nombre, centro, radio, dientes, grosor, mat):
    """Engrane plano (eje lateral) con dientes cuadrados."""
    bm = bmesh.new()
    puntos = []
    for i in range(dientes * 4):
        a = 2 * math.pi * i / (dientes * 4)
        r = radio if i % 4 in (1, 2) else radio * 0.88
        puntos.append(bm.verts.new((r * math.cos(a) * PULGADA, 0, r * math.sin(a) * PULGADA)))
    cara = bm.faces.new(puntos)
    hecho = bmesh.ops.extrude_face_region(bm, geom=[cara])
    for v in hecho["geom"]:
        if isinstance(v, bmesh.types.BMVert):
            v.co.y += grosor * PULGADA
    bmesh.ops.translate(bm, verts=bm.verts, vec=(0, -grosor * PULGADA / 2, 0))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    malla = bpy.data.meshes.new(nombre)
    bm.to_mesh(malla)
    bm.free()
    o = bpy.data.objects.new(nombre, malla)
    bpy.context.collection.objects.link(o)
    o.location = pulg(*centro)
    o.data.materials.append(mat)
    return o


def unir(nombre, objetos):
    bpy.ops.object.select_all(action="DESELECT")
    for o in objetos:
        o.select_set(True)
    bpy.context.view_layer.objects.active = objetos[0]
    bpy.ops.object.join()
    unido = bpy.context.object
    unido.name = nombre
    return unido


# CHASIS: rieles exteriores e interiores a cada lado, las ruedas van entre ellos (como en la foto).
eje_z = DIAMETRO_RUEDA / 2
piezas = []
for lado in (-1, 1):
    piezas.append(caja(f"RielExterior{lado}", (0, lado * (ANCHO / 2 - 0.25), eje_z), (LARGO, 0.5, 2.0), ALUMINIO))
    piezas.append(caja(f"RielInterior{lado}", (0, lado * (ANCHO / 2 - 2.0), eje_z), (LARGO - 0.4, 0.5, 2.0), ACERO))
    for x in (-1, 1):  # escuadras de las esquinas entre rieles
        piezas.append(caja(f"Escuadra{lado}{x}", (x * (LARGO / 2 - 0.25), lado * (ANCHO / 2 - 1.1), eje_z + 0.9),
                           (0.5, 1.7, 0.2), ALUMINIO))
for x, ancho_cruce in ((LARGO / 2 - 0.9, 1.6), (-(LARGO / 2 - 0.9), 1.6), (-0.4, 1.0)):
    piezas.append(caja(f"Travesano{x}", (x, 0, eje_z + 0.6), (ancho_cruce, ANCHO - 4.4, 0.2), ACERO))
# Placa central donde van el Brain y la batería.
piezas.append(caja("Placa", (0.4, 0, eje_z + 0.75), (5.0, ANCHO - 4.4, 0.1), ACERO))
chasis = unir("Chasis", piezas)

# Motores (4, junto a los rieles interiores), Brain y batería.
negros = []
for x in (-2.4, 2.6):
    for lado in (-1, 1):
        negros.append(caja(f"Motor{x}{lado}", (x, lado * (ANCHO / 2 - 3.3), eje_z + 0.55), (2.2, 1.9, 2.2), NEGRO, False))
negros.append(caja("Brain", (0.4, 0, eje_z + 1.6), (4.3, 5.5, 1.0), NEGRO, False))
negros.append(caja("Bateria", (-LARGO / 2 + 0.2, 0.5, eje_z + 0.4), (1.2, 5.0, 1.4), NEGRO, False))
electronica = unir("Electronica", negros)

# RUEDAS: 3 omni por lado entre los rieles, con su engrane de transmisión al lado.
# Cada rueda (maza + rodillos + engrane) y cada engrane intermedio es un nodo con origen en su eje, para
# que el simulador las haga girar: RuedaIzq0..2 / RuedaDer0..2 (de atrás hacia adelante) y
# EngraneIzq0..1 / EngraneDer0..1. Las de en medio no tienen motor: ruedan junto con su lado.


def con_origen_en(objeto, punto):
    bpy.ops.object.select_all(action="DESELECT")
    objeto.select_set(True)
    bpy.context.view_layer.objects.active = objeto
    bpy.context.scene.cursor.location = pulg(*punto)
    bpy.ops.object.origin_set(type="ORIGIN_CURSOR")
    return objeto


radio = DIAMETRO_RUEDA / 2
posiciones_ruedas = (-(LARGO / 2 - 1.9), 0.0, LARGO / 2 - 1.9)
ejes = []
for lado, nombre_lado in ((1, "Izq"), (-1, "Der")):
    y = lado * (ANCHO / 2 - 1.1)
    for n, x in enumerate(posiciones_ruedas):
        partes = [cilindro(f"Maza{nombre_lado}{n}", (x, y, eje_z), radio * 0.72, 0.9, GRIS)]
        for i in range(12):  # rodillos alrededor
            a = 2 * math.pi * i / 12
            rodillo = cilindro(f"Rodillo{nombre_lado}{n}{i}", (x + radio * 0.86 * math.cos(a), y, eje_z + radio * 0.86 * math.sin(a)),
                               0.17, 0.42, RODILLO, "X", 8)
            rodillo.rotation_euler = (0, -a, 0)  # eje tangente al aro
            rodillo.location.y = (y + (0.22 if i % 2 else -0.22) * lado) * PULGADA
            partes.append(rodillo)
        partes.append(engrane(f"EngraneRueda{nombre_lado}{n}", (x, y - lado * 0.75, eje_z), 1.2, 24, 0.25, VERDE))
        con_origen_en(unir(f"Rueda{nombre_lado}{n}", partes), (x, y, eje_z))
    for n, x in enumerate((-(LARGO / 2 - 1.9) / 2, (LARGO / 2 - 1.9) / 2)):  # engranes intermedios entre ruedas
        con_origen_en(engrane(f"Engrane{nombre_lado}{n}", (x, y - lado * 0.75, eje_z), 1.2, 24, 0.25, VERDE),
                      (x, y - lado * 0.75, eje_z))
    for x in (*posiciones_ruedas, -(LARGO / 2 - 1.9) / 2, (LARGO / 2 - 1.9) / 2):
        ejes.append(cilindro(f"Eje{nombre_lado}{x}", (x, lado * (ANCHO / 2 - 1.2), eje_z), 0.09, 2.7, GRIS, "Y", 8))
unir("Ejes", ejes)
bpy.context.scene.cursor.location = (0, 0, 0)

# TORRE: canal vertical atrás a la izquierda con escuadra a la base, hasta 15.5" del piso.
base_torre = eje_z + 1.0
torre = [
    caja("Torre", (PIVOTE_X, ANCHO / 2 - 1.1, (base_torre + ALTO_TORRE) / 2), (1.5, 1.0, ALTO_TORRE - base_torre), ALUMINIO),
    caja("PieTorre", (PIVOTE_X + 0.8, ANCHO / 2 - 1.1, base_torre + 0.1), (3.0, 1.5, 0.2), ALUMINIO),
    caja("Refuerzo", (PIVOTE_X + 1.6, ANCHO / 2 - 1.1, base_torre + 2.5), (0.2, 1.0, 5.0), ALUMINIO),
]
logo = caja("Logo", (PIVOTE_X - 0.8, ANCHO / 2 - 1.1, 7.0), (0.3, 0.9, 1.4), ROJO, False)  # el motor del brazo
torre.append(logo)
torre_unida = unir("Torre", torre)


# BRAZO DE 4 BARRAS: dos barras paralelas, cada una es un nodo con origen en su eje.
def barra(nombre, con_engrane, z_eje):
    z = 0
    partes = [caja(nombre + "Barra", (LARGO_BRAZO / 2, LADO_BRAZO, z), (LARGO_BRAZO + 0.8, 0.5, 1.0), ALUMINIO)]
    for x in (0, LARGO_BRAZO):
        partes.append(cilindro(nombre + f"Perno{x}", (x, LADO_BRAZO, z), 0.25, 1.0, GRIS, "Y", 12))
    if con_engrane:  # engrane grande del motor del brazo, gira con la barra
        partes.append(engrane(nombre + "Engrane", (0, LADO_BRAZO + 0.55, z), 2.4, 36, 0.25, VERDE))
    o = unir(nombre, partes)
    # Origen en el eje de giro (la geometría se armó con el eje en el origen): el simulador rota este nodo.
    bpy.context.scene.cursor.location = (0, 0, 0)
    bpy.ops.object.origin_set(type="ORIGIN_CURSOR")
    o.location = pulg(PIVOTE_X, 0, z_eje)
    return o


inferior = barra("BrazoInferior", True, PIVOTE_INFERIOR_Z)
superior = barra("BrazoSuperior", False, PIVOTE_INFERIOR_Z + SEPARACION_BRAZOS)

# Acoplador: une las puntas de las dos barras y sostiene la garra. Origen = punta de la barra inferior.
acoplador = caja("Acoplador", (0.4, LADO_BRAZO - 0.6, SEPARACION_BRAZOS / 2), (1.0, 0.5, SEPARACION_BRAZOS + 1.2), ALUMINIO)
bpy.context.scene.cursor.location = (0, 0, 0)
bpy.ops.object.select_all(action="DESELECT")
acoplador.select_set(True)
bpy.context.view_layer.objects.active = acoplador
bpy.ops.object.origin_set(type="ORIGIN_CURSOR")
acoplador.location = pulg(PIVOTE_X + LARGO_BRAZO, 0, PIVOTE_INFERIOR_Z)

salida = sys.argv[sys.argv.index("--") + 1]
bpy.ops.export_scene.gltf(filepath=salida, export_format="GLB", export_apply=True, export_yup=True,
                          export_image_format="AUTO", export_texcoords=True, export_normals=True)
print("EXPORTADO", salida)

if len(sys.argv) > sys.argv.index("--") + 2:
    # Vista de revisión: brazo a 30 grados, render rápido con Workbench.
    for o in (inferior, superior):
        o.rotation_euler = (0, -math.radians(30), 0)
    acoplador.location = pulg(PIVOTE_X + LARGO_BRAZO * math.cos(math.radians(30)), 0,
                              PIVOTE_INFERIOR_Z + LARGO_BRAZO * math.sin(math.radians(30)))
    escena = bpy.context.scene
    escena.render.engine = "BLENDER_WORKBENCH"
    escena.display.shading.color_type = "MATERIAL"
    escena.display.shading.light = "STUDIO"
    escena.render.resolution_x, escena.render.resolution_y = 1100, 800
    bpy.ops.object.camera_add(location=(0.95, -0.75, 0.62))
    camara = bpy.context.object
    escena.camera = camara
    mira = camara.constraints.new("TRACK_TO")
    objetivo = bpy.data.objects.new("Objetivo", None)
    bpy.context.collection.objects.link(objetivo)
    objetivo.location = pulg(0, 0, 6)
    mira.target = objetivo
    escena.render.filepath = sys.argv[sys.argv.index("--") + 2]
    bpy.ops.render.render(write_still=True)
    camara.location = (0.0, 0.0, 1.3)  # desde arriba, como la foto de la base
    objetivo.location = (0.0001, 0, 0)
    escena.render.filepath = escena.render.filepath.replace(".png", "-arriba.png")
    bpy.ops.render.render(write_still=True)
    print("RENDER", escena.render.filepath)
