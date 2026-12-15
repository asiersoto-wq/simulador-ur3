# Control por mirada con el UR3 real (o URSim)

El panel «Mirada» del simulador puede mover un robot UR de verdad. Para ello, en el ordenador del alumno se abre un
pequeño puente en Python que pasa al robot la velocidad que pide la mirada. El robot aparece en la vista 3D en la
posición real.

```
navegador (simulador)  --WebSocket 8780-->  puente_mirada.py  <--TCP 50010--  programa URScript en el robot
```

## Seguridad (léelo antes de usarlo)
- **Siempre tiene que haber una persona junto al robot con la parada de emergencia a mano.** El control por mirada
  no sustituye a las funciones de seguridad del robot.
- Configura en el robot límites de seguridad prudentes (velocidad de la herramienta, fuerza, planos) antes de empezar.
- El puente limita la velocidad: 70 mm/s y 0,35 rad/s por defecto (`--vmax`, `--wmax`; máximo 250 mm/s y 1 rad/s).
- El robot para:
  - si el alumno deja de mirar la flecha, cierra los ojos, la cámara deja de ver su cara o se pulsa Esc;
  - si el navegador deja de mandar órdenes durante 0,3 s (`--watchdog`), por ejemplo porque se cierra la pestaña o se cuelga;
  - si el robot no recibe órdenes del puente en 0,25 s; si pasan unos 2 s sin respuesta, su programa termina.
- Las direcciones de las flechas siguen a la vista 3D del simulador. Gira la vista para que coincida con lo que ve el
  alumno desde su sitio antes de empezar.

## Puesta en marcha
1. Instala Python 3 y la librería: `pip install websockets`
2. Conecta el ordenador a la red del robot y arranca el puente:
   ```
   python puente_mirada.py --robot 192.168.0.2
   ```
   Opciones útiles: `--ip-pc` (la IP de este ordenador si no se detecta bien), `--pinza tool_out[0]` (salida digital
   que abre y cierra la pinza; sin esta opción el botón de pinza no hace nada en el robot real), `--vmax 0.05`.
3. Arranca el programa en el robot. Puedes hacerlo de dos formas:
   - **Automática**: el puente envía el programa al puerto 30002 al arrancar, o al pulsar «Arrancar el programa del robot» en el panel.
     En un e-Series hay que activar antes *Ajustes > Sistema > Control remoto* y poner el robot en modo **Remoto**.
   - **Manual** (modo Local, recomendado en clase): el puente guarda el programa en `mirada.script`. Cópialo al robot
     con un USB, crea un programa con un nodo **Script** (Archivo) que lo cargue y pulsa Play en el robot. Arranca el
     puente con `--no-enviar`.
4. En el simulador: «Mirada» > Robot: **UR3 real o URSim (puente)**. El panel tiene que mostrar «Puente conectado ·
   robot real conectado». Después: activar cámara, calibrar y «Empezar a mover».

El puente solo acepta conexiones del simulador de GitHub Pages, de `localhost` y del `index.html` abierto como
archivo (`--cualquier-origen` quita esta comprobación).

## Probado
En URSim 5.26 (UR3e): jog de 50 mm/s durante 1 s → 51 mm; una sola orden seguida de silencio → el robot para a los
0,3 s (15 mm a 50 mm/s); una petición de 1 m/s se queda en 70 mm/s; al cerrar el navegador o al parar el puente el
robot se detiene y el programa termina; `--pinza tool_out[0]` activa la salida de herramienta 0. Falta probarlo con
un robot real.
