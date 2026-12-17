# Control por mirada con el UR3 real (o URSim)

El panel «Mirada» del simulador puede mover un robot UR de verdad. Para ello, en el ordenador del alumno se abre un
pequeño puente (PuenteMirada.exe) que pasa al robot la velocidad que pide la mirada. El robot aparece en la vista 3D en
la posición real.

```
navegador (simulador)  --WebSocket 8780-->  PuenteMirada  --RTDE 30004-->  robot: programa con mirada.script (Play)
```

Desde la versión 2.0 **es el ordenador el que se conecta al robot** (RTDE, puerto 30004 del robot). El robot no abre
ninguna conexión hacia el PC, así que no hace falta abrir puertos ni tocar el cortafuegos o el antivirus del
ordenador, y `mirada.script` no lleva la IP del PC: es el mismo archivo para cualquier robot, ordenador y ajuste.

## Seguridad (léelo antes de usarlo)
- **Siempre tiene que haber una persona junto al robot con la parada de emergencia a mano.** El control por mirada
  no sustituye a las funciones de seguridad del robot.
- Configura en el robot límites de seguridad prudentes (velocidad de la herramienta, fuerza, planos) antes de empezar.
- El puente limita la velocidad: 70 mm/s y 0,35 rad/s por defecto (`--vmax`, `--wmax`). `mirada.script` tiene además
  un tope propio de 250 mm/s y 1 rad/s.
- El robot para:
  - si el alumno deja de mirar la flecha, cierra los ojos, la cámara deja de ver su cara o se pulsa Esc;
  - si el navegador deja de mandar órdenes durante 0,3 s (`--watchdog`), por ejemplo porque se cierra la pestaña o se cuelga;
  - si el programa del robot deja de recibir el latido del puente durante 0,25 s (cable, PC colgado); si pasan 2 s,
    el programa termina con un aviso;
  - al pulsar «Parar puente» (el puente avisa al programa, que frena y termina).
- Las direcciones de las flechas siguen a la vista 3D del simulador. Gira la vista para que coincida con lo que ve el
  alumno desde su sitio antes de empezar.

## Puesta en marcha (modo Local, programa arrancado con Play)
1. **Una sola vez: el programa del robot.**
   - Descarga **[PuenteMirada.exe](https://github.com/asiersoto-wq/simulador-ur3/releases/download/mirada-latest/PuenteMirada.exe)**
     (Windows, no necesita Python) y ábrelo. Si Windows avisa de que la aplicación no es conocida: «Más información» >
     «Ejecutar de todas formas».
   - Pulsa «Guardar mirada.script…» y cópialo a una memoria USB.
   - En el robot: Nuevo > Programa. En Básico/Avanzado añade un nodo **Script**; en su desplegable elige **Archivo**
     (en lugar de Línea), pulsa el icono de la carpeta y elige `mirada.script` en el USB. Guarda el programa, por
     ejemplo `mirada.urp`. No hace falta ningún otro nodo.
   - Si ya tenías un `mirada.script` antiguo (el que se conectaba al PC), cámbialo por el nuevo.
2. **Cada clase:**
   - Conecta el ordenador a la red del robot. En PuenteMirada escribe la IP del robot, la velocidad máxima y la salida
     de la pinza (si hay) y pulsa «Iniciar puente». La luz Robot se pone en ámbar: «Conectado al robot: pulsa Play».
     Si se queda en rojo, revisa la IP y el cable (el ordenador tiene que poder llegar al puerto 30004 del robot).
   - En el robot, abre `mirada.urp` y pulsa **Play**. La luz Robot se pone en verde. Da igual el orden: si pulsas Play
     antes, el programa espera al puente (a los 15 s muestra un aviso, pero sigue esperando).
   - En el simulador: «Mirada» > Robot: **UR3 real o URSim (puente)**. El panel tiene que mostrar «Puente conectado ·
     robot real conectado». Después: activar cámara, calibrar y «Empezar a mover».
3. Para terminar, «Parar puente» (el programa del robot frena y termina) o Stop en el robot.

Con el robot en modo **Remoto** (Ajustes > Sistema > Control remoto) también vale la opción «Lo envía el puente»: el
puente manda el mismo programa al puerto 30002 y no hace falta el nodo Script. En modo Local el robot rechaza esa vía.

### Con Python (cualquier sistema), en lugar del .exe
`pip install websockets` y
```
python puente_mirada.py --robot 192.168.0.2 [--pinza tool_out[0]] [--vmax 0.05] [--enviar]
```
Deja `mirada.script` junto a él. `--enviar` solo sirve con el robot en modo Remoto.

## Qué usa del robot
El puente escribe por RTDE estos registros (los 24–47 son los libres para el usuario; los 0–23 los usan los buses de
campo, así que no choca con PROFINET o EtherNet/IP):

| Registro | Uso |
|---|---|
| `input_int_register_24` | latido: sube 50 veces por segundo; −1 = el puente se cierra |
| `input_int_register_25` | pinza: −1 sin orden, 0 abrir, 1 cerrar |
| `input_int_register_26` | salida de la pinza: 0 ninguna, 1–2 `tool_out[0–1]`, 10–17 `digital_out[0–7]`, 20–27 `config_out[0–7]` |
| `input_double_register_24…29` | velocidad en la base `[vx, vy, vz, wx, wy, wz]` (m/s, rad/s) |
| `input_double_register_30` | aceleración (m/s²) |
| `output_int_register_24` | lo escribe el programa: el último latido que ha visto (así el puente sabe que está en marcha) |

Lee también `actual_q` (para la vista 3D) y `runtime_state`. Si otro programa ya escribe esos registros por RTDE, el
puente lo dice en el registro («otro programa ya escribe estos registros»).

El puente solo acepta conexiones del simulador de GitHub Pages, de `localhost` y del `index.html` abierto como
archivo (`--cualquier-origen` quita esta comprobación).

## Probado
En URSim 5.26 (UR3e), modo Local, con `mirada.script` dentro de un nodo Script (Archivo) de un programa arrancado con
Play: jog de 50 mm/s durante 1 s → 49 mm; una petición de 1 m/s se queda en 70 mm/s; una sola orden seguida de silencio
→ el robot para a los 0,3 s (15 mm); la pinza en `digital_out[2]` abre y cierra; puente antes o después de Play;
«Parar puente» → el programa termina; puente cerrado de golpe → el programa termina a los 2,1 s. Falta probarlo con un
robot real.
