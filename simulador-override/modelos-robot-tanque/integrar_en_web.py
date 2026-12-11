#!/usr/bin/env python3
"""Mete el robot tanque en el simulador 3D como segunda opción.

Parte SIEMPRE del original respaldado (respaldo/Simulador-3D-2026-12-04.html), así se puede volver a
correr si cambia el modelo:
  blender -b --python robot_tanque.py -- $PWD/robot-tanque.glb   (regenera el modelo)
  python3 integrar_en_web.py                                       (regenera ../Simulador-3D.html)
"""
import base64
import pathlib
import re

AQUI = pathlib.Path(__file__).resolve().parent
ORIGINAL = AQUI.parent / "respaldo" / "Simulador-3D-2026-12-04.html"
SALIDA = AQUI.parent / "Simulador-3D.html"
MODELO = AQUI / "robot-tanque.glb"

html = ORIGINAL.read_text(encoding="utf-8")
sin_datos = re.sub(r"[A-Za-z0-9+/=]{2000,}", "", html)
for nombre in ["tankModel", "tankSpec", "tankMaxLift", "tankArmAt", "tankGroup", "tankNodes", "tankPose",
               "tankKind", "tankLast", "setRobotKind", "tankWheels", "spinTankWheels", "tankDrive", "moveTank", "trackWheels", "wheelPose", "tankButtons", "reachAt", "robotKinds", "applyRobot", "xdriveSize"]:
    assert not re.search(r"(?<![\w$.])" + nombre + r"(?![\w$])", sin_datos), f"{nombre} ya existe en el código"


def cambiar(original, nuevo, cuantas=1):
    global html
    assert html.count(original) == cuantas, (html.count(original), original[:80])
    html = html.replace(original, nuevo)


# VISTA Y FÍSICA (código empaquetado de OverrideView)
modelo64 = base64.b64encode(MODELO.read_bytes()).decode()
cambiar("var cI=Object.freeze({link:", f'var tankModel=Uint8Array.fromBase64("{modelo64}");var cI=Object.freeze({{link:')

# Brazo de 4 barras del tanque. Medidas del modelo de Blender (robot_tanque.py): eje inferior 5" atrás del
# centro y a 8" del piso, barras de 12". La punta (donde va la garra) está a lift + tipOffset de altura,
# igual que en el DR4B, así la física de la garra no cambia. Lo más alto de la garra llega a 18.5".
cambiar("return{base:E,lower:i,upper:o,tip:D,angle:g,envelope:w}}",
        "return{base:E,lower:i,upper:o,tip:D,angle:g,envelope:w}}"
        "var tankSpec=Object.freeze({pivotX:-5*.0254,pivotZ:8*.0254,link:12*.0254,clawTop:.042,maxHeight:18.5*.0254,wheelRadius:1.5*.0254}),"
        "tankMaxLift=tankSpec.maxHeight-tankSpec.clawTop-cI.tipOffset;"
        "function tankArmAt(Q){let I=Math.max(cI.minLift,Math.min(tankMaxLift,Q))+cI.tipOffset,"
        "g=Math.asin((I-tankSpec.pivotZ)/tankSpec.link);"
        "return{angle:g,tip:[tankSpec.pivotX+tankSpec.link*Math.cos(g),I],envelope:I+tankSpec.clawTop}}")

# Física: la distancia de la garra al centro del robot puede depender de la altura (reachAt).
cambiar("jawOffsets:o=[-WC,WC]}){let D=new wg.World", "jawOffsets:o=[-WC,WC],reachAt:rA=null}){let D=new wg.World")
cambiar("G=A/2+.115,y=E+cI.tipOffset", "G=rA?rA(E):A/2+.115,y=E+cI.tipOffset")
cambiar("QA=so(H,G,0,f+cI.tipOffset)", "QA=so(H,rA?rA(f):G,0,f+cI.tipOffset)")

# Vista: el tanque es un grupo hijo del robot; al elegirlo se esconde el chasis y el DR4B del X-drive,
# pero la garra (z) se queda y va a la punta del brazo.
cambiar("let KI=new Map;",
        'let tankGroup=new Ng,tankNodes=null,tankWheels=null,tankKind="xdrive",tankLast=null;tankGroup.visible=!1;c.add(tankGroup);'
        'new ns().parse(tankModel.buffer.slice(tankModel.byteOffset,tankModel.byteOffset+tankModel.byteLength),"",({scene:p})=>{'
        'tankGroup.add(p);tankNodes=["BrazoInferior","BrazoSuperior","Acoplador"].map(n=>p.getObjectByName(n));'
        'tankWheels=["RuedaIzq","RuedaDer","EngraneIzq","EngraneDer"].map((n,k)=>[0,1,2].slice(0,k<2?3:2).map(i=>p.getObjectByName(n+i)));'
        'tankLast!==null&&tankPose(tankLast);w=!0},C);'
        "function tankPose(p){tankLast=p;let{angle:V,tip:u}=tankArmAt(p);"
        "tankNodes&&(tankNodes[0].rotation.z=V,tankNodes[1].rotation.z=V,tankNodes[2].position.set(u[0],u[1],0));"
        "z.position.set(u[0],u[1],0)}"
        # Ruedas: giran con lo que avanza su lado (rodando, 1 rad por radio recorrido). Los engranes de en medio
        # engranan con los de las ruedas (mismo tamaño), así que giran igual pero al revés.
        "function spinTankWheels(l,r){if(!tankWheels)return;let a=-l/tankSpec.wheelRadius,b=-r/tankSpec.wheelRadius;"
        "tankWheels[0].forEach(o=>o.rotation.z=a),tankWheels[1].forEach(o=>o.rotation.z=b),"
        "tankWheels[2].forEach(o=>o.rotation.z=-a),tankWheels[3].forEach(o=>o.rotation.z=-b),w=!0}"
        "function setRobotKind(k){tankKind=k;for(let ch of c.children)ch!==z&&ch!==tankGroup&&(ch.visible=k===\"xdrive\");"
        'tankGroup.visible=k!=="xdrive";w=!0}'
        "let KI=new Map;")
cambiar("}),TA(p.lift),bA.position.z=p.jawOffsets[0]",
        '}),tankKind==="xdrive"?TA(p.lift):tankPose(p.lift),bA.position.z=p.jawOffsets[0]')
cambiar("return{draw:R,setView:e,worldAt:M}", "return{draw:R,setView:e,worldAt:M,setRobot:setRobotKind,spinWheels:spinTankWheels}")
cambiar("window.OverrideView={create:ZK,", "window.OverrideView={tankArm:tankArmAt,tankMaxLift,create:ZK,")

# APLICACIÓN (script legible)
cambiar("const length = 17.5 * .0254, width = 18 * .0254;\nconst rx = length / 2, ry = width / 2, goalRadius = .0819;",
        "let length = 17.5 * .0254, width = 18 * .0254;\nlet rx = length / 2, ry = width / 2;\nconst goalRadius = .0819;")
cambiar("""function move() {
  const dx""", """// TANQUE: 4 motores con control de velocidad, 2 por lado; las ruedas de en medio no tienen motor y solo ruedan.
// Cada lado llega a la velocidad pedida con aceleración limitada (como un motor V5 en modo velocidad) y el
// robot se mueve como diferencial: lados iguales avanza, distintos dobla, opuestos gira en su sitio. Nunca de lado.
const tankDrive = {left:0,right:0,travelL:0,travelR:0};
const approach = (value,target,delta) => value<target ? Math.min(target,value+delta) : Math.max(target,value-delta);
function moveTank() {
  const vmax = Number($("speed").value);
  // Palanca izquierda: adelante/atrás y de lado para doblar. Palanca derecha: girar en el sitio.
  const forward = clamp(Number(active("KeyW"))-Number(active("KeyS"))+padVector[1],-1,1);
  const steer = .6*clamp(Number(active("KeyA"))-Number(active("KeyD"))-padVector[0],-1,1);
  const spin = clamp(Number(active("KeyQ"))-Number(active("KeyE"))+padVector[2],-1,1);
  let left = forward-steer-spin, right = forward+steer+spin;
  const largest = Math.max(1,Math.abs(left),Math.abs(right));
  tankDrive.left = approach(tankDrive.left,left/largest*vmax,spec.accel*step);
  tankDrive.right = approach(tankDrive.right,right/largest*vmax,spec.accel*step);
  if (!tankDrive.left && !tankDrive.right) { blocked = false; return null; }
  const dl = tankDrive.left*step, dr = tankDrive.right*step;
  const ds = (dl+dr)/2, dth = (dr-dl)/spec.track, mid = robot.theta+dth/2;
  const next = {x:robot.x+ds*Math.cos(mid),y:robot.y+ds*Math.sin(mid),theta:robot.theta+dth};
  blocked = !clear(next);
  if (blocked) { tankDrive.left = tankDrive.right = 0; return false; }
  robot = next;
  return true;
}
// Las ruedas del modelo giran con lo que avanza cada lado; se calcula del cambio de pose para que también
// giren al reproducir una grabación.
let wheelPose = null;
function trackWheels() {
  if (spec.drive!=="tank") { wheelPose = null; return; }
  if (wheelPose) {
    const dx = robot.x-wheelPose.x, dy = robot.y-wheelPose.y, dth = robot.theta-wheelPose.theta;
    if (dx || dy || dth) {
      const mid = wheelPose.theta+dth/2, ds = dx*Math.cos(mid)+dy*Math.sin(mid);
      tankDrive.travelL += ds-dth*spec.track/2;
      tankDrive.travelR += ds+dth*spec.track/2;
      view?.spinWheels(tankDrive.travelL,tankDrive.travelR);
    }
  }
  wheelPose = {...robot};
}
function move() {
  if (spec.drive === "tank") return moveTank();
  const dx""")
cambiar("try { localStorage.setItem(storeKey,JSON.stringify({samples:saved,objects:savedFrames,actions:savedActions})); }",
        "try { localStorage.setItem(storeKey,JSON.stringify({robot:robotKind,samples:saved,objects:savedFrames,actions:savedActions})); }")
cambiar("""    robot:{drive:"x-drive",length_in:17.5,width_in:18,length_m:length,width_m:width},""",
        """    robot:{id:robotKind,drive:spec.drive,length_in:spec.length_in,width_in:spec.width_in,length_m:length,width_m:width},""")
cambiar("""      lift_model:{type:"DR4B",provisional_dimensions:true,max_piece_base_m:maxLift,
        vertical_robot_limit_m:liftSpec.competitionHeight,starting_height_limit_m:liftSpec.startHeight},""",
        """      lift_model:spec.liftModel,""")
cambiar("""const {maxLift,liftSpec,liftGeometry,makeContactWorld,pinHalf,cupHalf,gripOpen}=OverrideView;""",
        """const {maxLift,liftSpec,liftGeometry,makeContactWorld,pinHalf,cupHalf,gripOpen}=OverrideView;
// ROBOTS: el X-drive con DR4B original y el tanque de 6 ruedas con brazo de 4 barras (modelo de Blender).
// Los dos usan la misma garra de pinza; en el tanque va en la punta del brazo.
const xdriveSize = {length:17.5*.0254,width:18*.0254};
const robotKinds = {
  xdrive:{name:"X-drive · DR4B",drive:"x-drive",length_in:17.5,width_in:18,maxLift,
    envelope:(lift)=>liftGeometry(lift).envelope,reachAt:null,
    help:"<kbd>WASD</kbd> mueve · <kbd>Q</kbd> <kbd>E</kbd> gira · <kbd>Espacio</kbd> acciona la garra",
    padHelp:"Izquierda para trasladar, derecha para girar.",
    padButtons:"<kbd>L1</kbd> agarra o suelta · palanca derecha arriba y abajo ajusta la altura.",
    padRecord:"<kbd>B</kbd> graba o detiene · <kbd>X</kbd> reproduce o pausa · <kbd>Y</kbd> cambia la vista · <kbd>R1</kbd> guarda JSON.",
    liftModel:{type:"DR4B",provisional_dimensions:true,max_piece_base_m:maxLift,
      vertical_robot_limit_m:liftSpec.competitionHeight,starting_height_limit_m:liftSpec.startHeight}},
  tanque:{name:"Tanque · brazo",drive:"tank",length_in:14.5,width_in:13.5,maxLift:OverrideView.tankMaxLift,
    envelope:(lift)=>OverrideView.tankArm(lift).envelope,
    // La garra queda delante de la punta del brazo a la misma distancia que en el DR4B.
    reachAt:(lift)=>OverrideView.tankArm(lift).tip[0]+xdriveSize.length/2+.115-liftSpec.towerX,
    help:"<kbd>W</kbd> <kbd>S</kbd> avanza · <kbd>A</kbd> <kbd>D</kbd> dobla · <kbd>Q</kbd> <kbd>E</kbd> gira en su sitio · no va de lado",
    padHelp:"Palanca izquierda: avanzar, retroceder y doblar. Palanca derecha: girar en su sitio.",
    padButtons:"<kbd>L1</kbd> sube la garra · <kbd>R1</kbd> la baja · <kbd>A</kbd> agarra o suelta.",
    padRecord:"<kbd>B</kbd> graba o detiene · <kbd>X</kbd> reproduce o pausa · <kbd>Y</kbd> cambia la vista.",
    track:2*(13.5/2-1.1)*.0254, accel:2.5,
    liftModel:{type:"brazo-4-barras",max_piece_base_m:OverrideView.tankMaxLift,pivot_x_m:-5*.0254,
      pivot_z_m:8*.0254,link_m:12*.0254,max_height_m:18.5*.0254,wheel_diameter_in:3,wheels_per_side:3}}
};
const robotStoreKey = "override-robot-v1";
let robotKind = "xdrive", spec = robotKinds.xdrive;""")
cambiar("""    const next=await makeContactWorld({fieldSize,length,width,goals:goal.map((g,i)=>[...g,goalTop(i)]),
      pieces:world.items.map(piece=>({...piece})),pose:{...robot},lift:world.lift,closed:world.closed,jawOffsets:[...world.jawOffsets]});""",
        """    const next=await makeContactWorld({fieldSize,length,width,goals:goal.map((g,i)=>[...g,goalTop(i)]),
      pieces:world.items.map(piece=>({...piece})),pose:{...robot},lift:world.lift,closed:world.closed,jawOffsets:[...world.jawOffsets],
      reachAt:spec.reachAt});""")
cambiar("f.lift_m>=0&&f.lift_m<=maxLift+.000001", "f.lift_m>=0&&f.lift_m<=spec.maxLift+.000001")
cambiar("try {view = OverrideView.create(canvas,fieldSize,length,width,showRenderError);}",
        "try {view = OverrideView.create(canvas,fieldSize,xdriveSize.length,xdriveSize.width,showRenderError);}")
cambiar("""  $("liftEnvelope").value=(liftGeometry(world.lift).envelope/.0254).toFixed(1)+"″";""",
        """  $("liftEnvelope").value=(spec.envelope(world.lift)/.0254).toFixed(1)+"″";""")
cambiar("const next=clamp(world.lift+direction*.255*step,liftSpec.minLift,maxLift);",
        "const next=clamp(world.lift+direction*.255*step,liftSpec.minLift,spec.maxLift);")
cambiar("const nudge=()=>{world.lift=clamp(world.lift+.012*direction,liftSpec.minLift,maxLift);world.revision++;};",
        "const nudge=()=>{world.lift=clamp(world.lift+.012*direction,liftSpec.minLift,spec.maxLift);world.revision++;};")
cambiar("""  $("resetPieces").disabled=mode!=="idle";""",
        """  $("resetPieces").disabled=mode!=="idle";
  $("robotKind").disabled=mode!=="idle";""")
# Abrir un JSON elige el robot con que se grabó (los de antes no traen id: eran del X-drive).
cambiar("""    if (data.format!=="vex-override-recording-v1" || !validSamples(data.samples)) throw Error();
    if (mode==="rec") return;""",
        """    if (data.format!=="vex-override-recording-v1" || !validSamples(data.samples)) throw Error();
    if (mode==="rec") return;
    applyRobot(data.robot?.id in robotKinds ? data.robot.id : data.robot?.drive==="tank" ? "tanque" : "xdrive");""")
cambiar("""resetWorld(false);
try {
  const stored=JSON.parse(localStorage.getItem(storeKey));""",
        """// Cambiar de robot cambia medidas, manejo y física: se recoloca si no cabe y se limpia la ruta en pantalla
// (la última grabación sigue guardada en este navegador y se puede exportar antes de cambiar).
function applyRobot(kind) {
  if (!(kind in robotKinds)) kind = "xdrive";
  robotKind = kind; spec = robotKinds[kind];
  length = spec.length_in*.0254; width = spec.width_in*.0254; rx = length/2; ry = width/2;
  $("robotKind").value = kind;
  $("driveHelp").innerHTML = spec.help;
  $("padButtons").innerHTML = spec.padButtons;
  $("padRecord").innerHTML = spec.padRecord;
  if (padPreviouslyConnected) $("gamepadHelp").textContent = spec.padHelp;
  tankDrive.left = tankDrive.right = 0;
  wheelPose = null;
  world.lift = clamp(world.lift,liftSpec.minLift,spec.maxLift);
  if (!clear(robot)) robot = {x:.5871,y:.252,theta:Math.PI/2};
  view?.setRobot(kind);
  try {localStorage.setItem(robotStoreKey,kind);} catch (_) {}
  uiDirty = true;
}
$("robotKind").addEventListener("change",({target})=>{
  if (mode!=="idle") {target.value=robotKind;return;}
  applyRobot(target.value);
  samples=[];frames=[];actions=[];cursor=0;picking=false;
  resetWorld();
  setStatus(spec.name+" listo. Las grabaciones guardan qué robot se usó.");
});
resetWorld(false);
try {
  const stored=JSON.parse(localStorage.getItem(storeKey));
  applyRobot(stored?.robot ?? localStorage.getItem(robotStoreKey) ?? "xdrive");""")

# Mando: en el tanque L1/R1 suben y bajan la garra, así que agarrar pasa a A y guardar JSON queda en pantalla.
cambiar("const vexButtons={record:1,play:2,view:3,grip:4,export:5};",
        "const vexButtons={record:1,play:2,view:3,grip:4,export:5}, tankButtons={record:1,play:2,view:3,grip:0,export:-1};")
cambiar("const justPressed=(key)=>pressed[vexButtons[key]]&&!lastButtons[vexButtons[key]];",
        "const buttons=spec.drive===\"tank\"?tankButtons:vexButtons;\n  const justPressed=(key)=>pressed[buttons[key]]&&!lastButtons[buttons[key]];")
cambiar("""  padVector=[x*f,y*f,Math.sign(r)*analog(Math.abs(r)),Math.sign(vertical)*analog(Math.abs(vertical))];""",
        """  padVector=[x*f,y*f,Math.sign(r)*analog(Math.abs(r)),Math.sign(vertical)*analog(Math.abs(vertical))];
  if (spec.drive==="tank") padVector[3]=Number(!!pressed[vexButtons.grip])-Number(!!pressed[vexButtons.export]); // L1 sube, R1 baja""")
cambiar("""$("gamepadHelp").textContent=pad?"Izquierda para trasladar, derecha para girar.":"Conecta el VEX V5 por USB y pulsa un botón.";""",
        """$("gamepadHelp").textContent=pad?spec.padHelp:"Conecta el VEX V5 por USB y pulsa un botón.";""")
cambiar("""  view?.draw(robot,samples,mode==="rec",blocked,picking,world);""",
        """  trackWheels();
  view?.draw(robot,samples,mode==="rec",blocked,picking,world);""")
cambiar("""<p><kbd>L1</kbd> agarra o suelta · palanca derecha arriba y abajo ajusta la altura.</p>""",
        """<p id="padButtons"><kbd>L1</kbd> agarra o suelta · palanca derecha arriba y abajo ajusta la altura.</p>""")
cambiar("""<p><kbd>B</kbd> graba o detiene · <kbd>X</kbd> reproduce o pausa · <kbd>Y</kbd> cambia la vista · <kbd>R1</kbd> guarda JSON.</p>""",
        """<p id="padRecord"><kbd>B</kbd> graba o detiene · <kbd>X</kbd> reproduce o pausa · <kbd>Y</kbd> cambia la vista · <kbd>R1</kbd> guarda JSON.</p>""")

# HTML: selector de robot junto a la velocidad, y la ayuda del teclado cambia según el robot.
cambiar("""<p><kbd>WASD</kbd> mueve · <kbd>Q</kbd> <kbd>E</kbd> gira · <kbd>Espacio</kbd> acciona la garra</p>""",
        """<p id="driveHelp"><kbd>WASD</kbd> mueve · <kbd>Q</kbd> <kbd>E</kbd> gira · <kbd>Espacio</kbd> acciona la garra</p>""")
cambiar("""<div class="settings"><label for="speed">Velocidad simulada</label>""",
        """<div class="settings"><label for="robotKind">Robot</label><select id="robotKind"><option value="xdrive">X-drive · DR4B</option><option value="tanque">Tanque 6 ruedas · brazo</option></select></div>
        <div class="settings"><label for="speed">Velocidad simulada</label>""")

# VELOCIDAD AJUSTABLE: el robot real es más rápido que la web. La velocidad se escribe (0.1 a 5 m/s), se recuerda
# en el navegador, se muestra en el panel de recorrido y se guarda en el JSON (y al abrir un JSON se recupera).
# En el tanque la aceleración crece con la velocidad: siempre llega a fondo en 0.24 s, como antes a 0.6 m/s.
cambiar("""<select id="speed"><option value=".30">0.30 m/s</option><option value=".60" selected>0.60 m/s</option><option value=".80">0.80 m/s</option></select>""",
        """<span class="speed-field"><input id="speed" type="number" min="0.1" max="5" step="0.05" value="0.60" inputmode="decimal" aria-describedby="speedHint"><span>m/s</span></span>""")
cambiar("""<div class="settings"><label for="speed">Velocidad simulada</label>""",
        """<p class="speed-hint" id="speedHint">Pon la velocidad del robot real. Se guarda en el JSON.</p>
        <div class="settings"><label for="speed">Velocidad simulada</label>""")
cambiar("""<span id="sampleCount">0 muestras</span>""", """<span id="speedInfo">0.60 m/s</span><span id="sampleCount">0 muestras</span>""")
cambiar("""select{color:var(--ink);background:var(--base);border:1px solid var(--ring);border-radius:var(--r);padding:5px 7px}""",
        """select{color:var(--ink);background:var(--base);border:1px solid var(--ring);border-radius:var(--r);padding:5px 7px}
.speed-field{display:inline-flex;align-items:center;gap:6px;color:var(--muted);font-size:13px}
.speed-field input{width:5.5em;min-height:40px;color:var(--ink);background:var(--base);border:1px solid var(--ring);border-radius:var(--r);padding:5px 7px;font-variant-numeric:tabular-nums}
.speed-field input:disabled{opacity:.55}
.speed-hint{margin:12px 0 0;font-size:12px;color:var(--muted)}""")
cambiar("""  const distance = Number($("speed").value) * step / Math.max(1,Math.hypot(dx,dy));""",
        """  const distance = simSpeed() * step / Math.max(1,Math.hypot(dx,dy));""")
cambiar("""  const vmax = Number($("speed").value);""", """  const vmax = simSpeed();""")
cambiar("""  tankDrive.left = approach(tankDrive.left,left/largest*vmax,spec.accel*step);
  tankDrive.right = approach(tankDrive.right,right/largest*vmax,spec.accel*step);""",
        """  tankDrive.left = approach(tankDrive.left,left/largest*vmax,tankAccel()*step);
  tankDrive.right = approach(tankDrive.right,right/largest*vmax,tankAccel()*step);""")
cambiar("""const tankDrive = {left:0,right:0,travelL:0,travelR:0};""",
        """const tankDrive = {left:0,right:0,travelL:0,travelR:0};
// Velocidad elegida (m/s), siempre válida. Aceleración del tanque: llega a fondo en 0.24 s a cualquier velocidad.
const speedStoreKey = "override-speed-v1";
function simSpeed() {
  const value = Number($("speed").value);
  return Number.isFinite(value) && value > 0 ? clamp(value,.1,5) : .6;
}
function tankAccel() { return Math.max(spec.accel, simSpeed()/.24); }
function setSpeed(value) {
  $("speed").value = clamp(Number(value)||.6,.1,5).toFixed(2);
  $("speedInfo").textContent = simSpeed().toFixed(2)+" m/s";
  try {localStorage.setItem(speedStoreKey,String(simSpeed()));} catch (_) {}
}""")
cambiar("""    nominal_sample_rate_hz:20,""",
        """    nominal_sample_rate_hz:20,
    simulation:{speed_m_s:simSpeed(),acceleration_m_s2:spec.drive==="tank"?tankAccel():null,
      note:"velocidad máxima con que se manejó en la web; el tanque llega a ella en 0.24 s"},""")
cambiar("""    applyRobot(data.robot?.id in robotKinds ? data.robot.id : data.robot?.drive==="tank" ? "tanque" : "xdrive");""",
        """    applyRobot(data.robot?.id in robotKinds ? data.robot.id : data.robot?.drive==="tank" ? "tanque" : "xdrive");
    if (Number.isFinite(data.simulation?.speed_m_s)) setSpeed(data.simulation.speed_m_s);""")
cambiar("""  $("robotKind").disabled=mode!=="idle";""",
        """  $("robotKind").disabled=mode!=="idle";
  $("speed").disabled=mode==="rec";  // una sola velocidad por grabación: la que queda en el JSON""")
cambiar("""$("robotKind").addEventListener("change",({target})=>{""",
        """$("speed").addEventListener("change",()=>{
  setSpeed($("speed").value);
  setStatus("Velocidad simulada: "+simSpeed().toFixed(2)+" m/s. Las grabaciones la guardan en el JSON.");
});
$("robotKind").addEventListener("change",({target})=>{""")
cambiar("""  applyRobot(stored?.robot ?? localStorage.getItem(robotStoreKey) ?? "xdrive");""",
        """  applyRobot(stored?.robot ?? localStorage.getItem(robotStoreKey) ?? "xdrive");
  setSpeed(localStorage.getItem(speedStoreKey) ?? .6);""")

SALIDA.write_text(html, encoding="utf-8")
print(f"{SALIDA} ({len(html) / 1e6:.1f} MB), modelo del tanque {MODELO.stat().st_size / 1e3:.0f} KB")
