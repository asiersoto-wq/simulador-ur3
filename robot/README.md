# Control por mirada con el UR3 real (o URSim)

El panel «Mirada» del simulador puede mover un robot UR de verdad. Para ello, en el ordenador del alumno se abre un
pequeño puente (PuenteMirada.exe) que pasa al robot la velocidad que pide la mirada. El robot aparece en la vista 3D en
la posición real.

```
navegador (simulador)  --WebSocket 8780-->  PuenteMirada  <--TCP 50010--  robot: programa con mirada.script (Play)
```

Hay dos formas de conexión (PuenteMirada > Opciones avanzadas > Conexión):
- **El robot se conecta a este ordenador** (por defecto): `mirada.script` abre un socket hacia la IP del PC, puerto 50010.
  El script lleva dentro la IP del ordenador, así que hay que guardarlo **con el cable del robot ya conectado** (o
  escribiendo la IP del PC en Opciones avanzadas) y volver a guardarlo si cambia la IP del PC. Al guardarlo, el
  registro dice a qué IP se conectará el robot: comprueba que es la del ordenador.
- **Este ordenador se conecta al robot (RTDE, puerto 30004)**: para PCs o redes que no dejan entrar la conexión del
  robot (cortafuegos, antivirus, red gestionada). El script no lleva ninguna IP. Ver «Conexión RTDE» más abajo.

El `mirada.script` de un modo no sirve para el otro: guárdalo de nuevo si cambias la conexión o la pinza.

## Seguridad (léelo antes de usarlo)
- **Siempre tiene que haber una persona junto al robot con la parada de emergencia a mano.** El control por mirada
  no sustituye a las funciones de seguridad del robot.
- Configura en el robot límites de seguridad prudentes (velocidad de la herramienta, fuerza, planos) antes de empezar.
- El puente limita la velocidad: 70 mm/s y 0,35 rad/s por defecto (`--vmax`, `--wmax`; máximo 250 mm/s y 1 rad/s).
- El robot para:
  - si el alumno deja de mirar la flecha, cierra los ojos, la cámara deja de ver su cara o se pulsa Esc;
  - si el navegador deja de mandar órdenes durante 0,3 s (`--watchdog`), por ejemplo porque se cierra la pestaña o se cuelga;
  - si el robot no recibe órdenes del puente en 0,25 s; si pasan unos 2 s sin respuesta, su programa termina;
  - al pulsar «Parar puente».
- Las direcciones de las flechas siguen a la vista 3D del simulador. Gira la vista para que coincida con lo que ve el
  alumno desde su sitio antes de empezar.

## Pinza
En PuenteMirada > Pinza:
- **Robotiq (URCap)**: para pinzas Robotiq (2F-85, 2F-140, Hand-E) con el URCap de Robotiq instalado en el robot.
  `mirada.script` llama a `rq_activate_and_wait()` al empezar (si la pinza ya está activada no hace nada) y a
  `rq_close()` / `rq_open()` cuando el alumno elige cerrar o abrir. Esas funciones las añade el URCap a los programas
  de PolyScope, así que **solo funcionan con el nodo Script** (no con «Lo envía el puente»). Si al pulsar Play el robot
  dice que `rq_close` no está definida, comprueba en Instalación > URCaps que la pinza está configurada, o añade antes
  del nodo Script un nodo de la pinza (por ejemplo «Activar») para que PolyScope incluya sus funciones.
- **tool_out[0–1], digital_out[0–7]**: pinza que se abre y se cierra con una salida digital.
- **Sin pinza**: el botón de pinza del tablero no hace nada en el robot.

## Puesta en marcha (modo Local, programa arrancado con Play)
1. Descarga **[PuenteMirada.exe](https://github.com/asiersoto-wq/simulador-ur3/releases/download/mirada-latest/PuenteMirada.exe)**
   (Windows, no necesita Python) y ábrelo. Si Windows avisa de que la aplicación no es conocida: «Más información» >
   «Ejecutar de todas formas». Si el cortafuegos pregunta, permite las redes privadas (el robot se conecta al PC).
2. Conecta el ordenador a la red del robot. Escribe la IP del robot y elige la velocidad máxima y la pinza. Al lado
   de la IP del robot aparece la IP del ordenador que se meterá en el script.
3. Pulsa «Guardar mirada.script…» y cópialo a una memoria USB.
4. En el robot: Nuevo > Programa. Añade un nodo **Script**; en su desplegable elige **Archivo** (en lugar de Línea),
   pulsa el icono de la carpeta y elige `mirada.script` en el USB. Guarda el programa, por ejemplo `mirada.urp`.
   (Con Robotiq, ver «Pinza».)
5. En PuenteMirada pulsa «Iniciar puente»; después, en el robot, **Play**. La luz Robot se pone en verde.
   En el modo clásico hay que iniciar el puente antes de pulsar Play (si no, el robot avisa de que no puede conectar).
6. En el simulador: «Mirada» > Robot: **UR3 real o URSim (puente)**. El panel tiene que mostrar «Puente conectado ·
   robot real conectado». Después: activar cámara, calibrar y «Empezar a mover».

Con el robot en modo **Remoto** (Ajustes > Sistema > Control remoto) también vale «Lo envía el puente»: el puente
manda el programa al puerto 30002 y no hace falta el nodo Script (pero sin pinza Robotiq). En modo Local el robot
rechaza esa vía.

### Con Python (cualquier sistema), en lugar del .exe
`pip install websockets` y
```
python puente_mirada.py --robot 192.168.0.2 [--pinza robotiq | --pinza tool_out[0]] [--ip-pc 192.168.0.10] [--conexion rtde] [--enviar]
```
Deja `mirada.script` junto a él.

## Conexión RTDE (si la red no deja que el robot llegue al PC)
El puente se conecta al puerto 30004 del robot y escribe estos registros (los 24–47 son los libres para el usuario;
los 0–23 los usan los buses de campo, así que no choca con PROFINET o EtherNet/IP):

| Registro | Uso |
|---|---|
| `input_int_register_24` | latido: sube 50 veces por segundo; −1 = el puente se cierra |
| `input_int_register_25` | pinza: −1 sin orden, 0 abrir, 1 cerrar |
| `input_int_register_26` | salida de la pinza: 0 ninguna, 1–2 `tool_out[0–1]`, 10–17 `digital_out[0–7]`, 20–27 `config_out[0–7]`, 99 Robotiq |
| `input_double_register_24…29` | velocidad en la base `[vx, vy, vz, wx, wy, wz]` (m/s, rad/s) |
| `input_double_register_30` | aceleración (m/s²) |
| `output_int_register_24` | lo escribe el programa: el último latido que ha visto (así el puente sabe que está en marcha) |

Aquí el orden da igual: si pulsas Play antes, el programa espera al puente. Frena si no cambia el latido en 0,25 s y
termina a los 2 s o al pulsar «Parar puente».

El puente solo acepta conexiones del simulador de GitHub Pages, de `localhost` y del `index.html` abierto como
archivo (`--cualquier-origen` quita esta comprobación).

## Probado
En URSim 5.26 (UR3e), modo Local, con `mirada.script` en un nodo Script (Archivo) de un programa arrancado con Play,
en las dos conexiones: jog de 50 mm/s durante 1 s → 50–51 mm; una petición de 1 m/s se queda en 70 mm/s; una sola
orden seguida de silencio → el robot para a los 0,3 s (15 mm); «Parar puente» → el programa termina. La pinza Robotiq
se probó con funciones `rq_*` de prueba (URSim no tiene el URCap): `rq_close`/`rq_open` se llaman al cerrar y abrir.
El modo clásico funciona con el robot real del aula; falta probar la pinza Robotiq real.
