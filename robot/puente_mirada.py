#!/usr/bin/env python3
"""Puente del control por mirada: simulador web  <->  UR3/UR3e real (o URSim).

El simulador (pestaña «Mirada», opción «UR3 real») se conecta por WebSocket a ws://127.0.0.1:8780 y manda la
velocidad cartesiana de jog que pide el alumno con la mirada. El puente la pasa al robot, que ejecuta un programa
URScript pequeño (mirada.script) que abre un socket hacia este ordenador y en cada ciclo:
  1. manda sus posiciones articulares (el simulador las muestra en 3D),
  2. lee la velocidad y hace speedl() durante 0,06 s.
Si no llega una velocidad en 0,25 s, el robot hace stopl(); si el puente calla 2 s, el programa termina.
El puente también para el robot si el navegador deja de mandar órdenes durante 0,3 s.

Dos formas de arrancar el programa en el robot:
  * automática: el puente lo envía al puerto 30002 (en un e-Series hace falta el modo «Control remoto»);
  * manual (--no-enviar): copia mirada.script en el robot, añádelo con un nodo Script en un programa y pulsa Play.

Uso:  python puente_mirada.py --robot 192.168.0.2 [--ip-pc 192.168.0.10] [--pinza tool_out[0]]
Necesita:  pip install websockets
"""
import argparse, asyncio, json, math, os, re, socket, sys, time

ORIGENES = [None, 'null', 'https://asiersoto-wq.github.io', re.compile(r'http://(localhost|127\.0\.0\.1)(:\d+)?')]
VLIN_MAX, VROT_MAX = 0.25, 1.0  # topes absolutos (m/s, rad/s); se pueden bajar con --vmax/--wmax


def script(ip_pc, puerto, pinza, acel):
    """Programa URScript que corre en el robot."""
    if pinza:
        tipo, num = pinza.rstrip(']').split('[')
        fn = 'set_tool_digital_out' if tipo.startswith('tool') else 'set_configurable_digital_out' if tipo.startswith('config') else 'set_standard_digital_out'
        grip = ('    if v[7] >= 0 and v[7] != pinza:\n      pinza = v[7]\n      %s(%d, pinza > 0.5)\n    end\n' % (fn, int(num)))
    else:
        grip = ''
    return ('''def control_mirada():
  # Control por mirada (simulador UR3): velocidad cartesiana desde el puente %(ip)s:%(p)d
  textmsg("Control por mirada: conectando con %(ip)s:%(p)d")
  if not socket_open("%(ip)s", %(p)d, "mirada"):
    popup("No se puede conectar con el puente de mirada en %(ip)s:%(p)d", "Control por mirada", error=True, blocking=True)
    halt
  end
  textmsg("Control por mirada: conectado")
  pinza = -1
  sin_datos = 0
  while True:
    socket_send_line(str_cat("Q", get_actual_joint_positions()), "mirada")
    v = socket_read_ascii_float(7, "mirada", 0.25)
    if v[0] == 7:
      sin_datos = 0
%(grip)s      if norm([v[1], v[2], v[3]]) > 0.0001 or norm([v[4], v[5], v[6]]) > 0.0001:
        speedl([v[1], v[2], v[3], v[4], v[5], v[6]], %(a)s, 0.06)
      else:
        stopl(%(a)s)
      end
    else:
      stopl(%(a)s)
      sin_datos = sin_datos + 1
      if sin_datos > 8:
        textmsg("Control por mirada: el puente no responde, fin del programa")
        socket_close("mirada")
        halt
      end
    end
  end
end
''' % {'ip': ip_pc, 'p': puerto, 'grip': grip, 'a': repr(acel)})


def ip_hacia(robot):
    """IP de este ordenador en la red del robot."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((robot, 30002))
        return s.getsockname()[0]
    except OSError:
        return '127.0.0.1'
    finally:
        s.close()


class Puente:
    def __init__(self, a, log=print, on_change=None):
        self.a, self.log, self.on_change = a, log, on_change
        self.prog_err = ''
        self.clientes = set()
        self.vel = [0.0] * 6
        self.vel_t = 0.0
        self.pinza = -1
        self.q = None
        self.robot = None  # (reader, writer) del programa del robot
        self.robot_t = 0.0
        self.msg = 'Esperando al robot'

    # ---------- robot ----------
    async def con_robot(self, reader, writer):
        if self.robot:
            self.log('Ya hay un robot conectado; se rechaza otra conexión')
            writer.close()
            return
        self.robot = (reader, writer)
        self.robot_t = time.time()
        self.msg = 'Robot conectado'
        self.log('Robot conectado desde %s' % (writer.get_extra_info('peername'),))
        await self.estado()
        try:
            while True:
                linea = await asyncio.wait_for(reader.readline(), 3)
                if not linea:
                    break
                linea = linea.decode('ascii', 'replace').strip()
                if linea.startswith('Q['):
                    try:
                        self.q = [float(x) for x in linea[2:-1].split(',')]
                    except ValueError:
                        pass
                self.robot_t = time.time()
                v = self.vel if time.time() - self.vel_t < self.a.watchdog else [0.0] * 6
                writer.write(('(%s,%d)\n' % (','.join('%.5f' % x for x in v), self.pinza)).encode())
                await writer.drain()
        except (asyncio.TimeoutError, ConnectionError, OSError):
            pass
        finally:
            self.robot = None
            self.q = None
            self.msg = 'Robot desconectado'
            self.log('Robot desconectado')
            try:
                writer.close()
            except Exception:
                pass
            await self.estado()

    def enviar_programa(self):
        ip = self.a.ip_pc or ip_hacia(self.a.robot)
        prog = script(ip, self.a.puerto_robot, self.a.pinza, self.a.acel)
        try:
            with socket.create_connection((self.a.robot, 30002), 3) as s:
                s.sendall(prog.encode())
            self.prog_err = ''
            self.log('Programa enviado al robot %s (escuchando en %s:%d)' % (self.a.robot, ip, self.a.puerto_robot))
            return True
        except OSError as e:
            self.prog_err = str(e)
            self.log('No se puede enviar el programa al robot %s: %s' % (self.a.robot, e))
            return False

    def parar_robot(self):
        """Parada inmediata desde fuera del programa (stopl en el puerto 30002)."""
        try:
            with socket.create_connection((self.a.robot, 30002), 1) as s:
                s.sendall(b'def parar_mirada():\n  stopl(2.0)\nend\n')
        except OSError:
            pass

    # ---------- navegador ----------
    def cambio(self):
        if self.on_change:
            try:
                self.on_change({'robot': bool(self.robot), 'web': len(self.clientes), 'msg': self.msg, 'err': self.prog_err})
            except Exception:
                pass

    async def estado(self):
        self.cambio()
        m = json.dumps({'t': 'estado', 'robot': bool(self.robot), 'q': self.q, 'msg': self.msg,
                        'vmax': self.a.vmax, 'wmax': self.a.wmax})
        for ws in list(self.clientes):
            try:
                await ws.send(m)
            except Exception:
                self.clientes.discard(ws)

    async def con_web(self, ws, path=None):
        self.clientes.add(ws)
        self.log('Simulador conectado')
        await self.estado()
        try:
            async for m in ws:
                try:
                    d = json.loads(m)
                except ValueError:
                    continue
                t = d.get('t')
                if t == 'vel':
                    v = [float(x) for x in d.get('v', [])][:6]
                    if len(v) == 6 and all(math.isfinite(x) for x in v):
                        lin, rot = math.sqrt(sum(x * x for x in v[:3])), math.sqrt(sum(x * x for x in v[3:]))
                        if lin > self.a.vmax:
                            v[:3] = [x * self.a.vmax / lin for x in v[:3]]
                        if rot > self.a.wmax:
                            v[3:] = [x * self.a.wmax / rot for x in v[3:]]
                        self.vel, self.vel_t = v, time.time()
                elif t == 'stop':
                    self.vel, self.vel_t = [0.0] * 6, time.time()
                elif t == 'pinza' and self.a.pinza:
                    self.pinza = 1 if d.get('cerrar') else 0
                    self.log('Pinza: ' + ('cerrar' if self.pinza else 'abrir'))
                elif t == 'arrancar':
                    if not self.robot:
                        self.enviar_programa()
                        await self.estado()
        except Exception:
            pass  # conexión cerrada de golpe (pestaña cerrada, red caída)
        finally:
            self.clientes.discard(ws)
            self.vel = [0.0] * 6
            self.log('Simulador desconectado: robot parado')

    async def latido(self):
        while True:
            await asyncio.sleep(0.1)
            await self.estado()


async def serve(a, log=print, on_change=None, stop=None):
    """Arranca el puente y lo mantiene hasta que se active 'stop' (asyncio.Event) o se cancele."""
    import websockets
    p = Puente(a, log, on_change)
    try:
        srv_robot = await asyncio.start_server(p.con_robot, '0.0.0.0', a.puerto_robot)
    except OSError as e:
        raise PuenteError('port_busy', 'No se puede abrir el puerto %d (¿hay otro puente abierto?): %s' % (a.puerto_robot, e), port=a.puerto_robot)
    origins = None if a.cualquier_origen else ORIGENES
    try:
        srv_web = await websockets.serve(p.con_web, '127.0.0.1', a.puerto, origins=origins)
    except OSError as e:
        srv_robot.close()
        raise PuenteError('port_busy', 'No se puede abrir el puerto %d (¿hay otro puente abierto?): %s' % (a.puerto, e), port=a.puerto)
    ip = a.ip_pc or ip_hacia(a.robot)
    log('Puente de mirada: simulador en ws://127.0.0.1:%d, robot %s, este ordenador %s:%d' % (a.puerto, a.robot, ip, a.puerto_robot))
    log('Velocidad máxima %.3f m/s y %.2f rad/s; el robot para si no hay órdenes en %.1f s' % (a.vmax, a.wmax, a.watchdog))
    if a.guardar_script:
        try:
            with open(a.guardar_script, 'w', encoding='utf-8') as f:
                # en un nodo Script (Archivo) el contenido se inserta tal cual: hay que llamar a la función
                f.write(script(ip, a.puerto_robot, a.pinza, a.acel) + 'control_mirada()\n')
            log('Programa del robot guardado en %s (para cargarlo a mano en un nodo Script)' % os.path.abspath(a.guardar_script))
        except OSError as e:
            log('No se puede guardar %s: %s' % (a.guardar_script, e))
    p.cambio()
    if not a.no_enviar:
        p.enviar_programa()
        p.cambio()
    lat = asyncio.ensure_future(p.latido())
    try:
        if stop is None:
            await lat
        else:
            await stop.wait()
    finally:
        lat.cancel()
        p.vel = [0.0] * 6
        if p.robot:
            p.parar_robot()
            try:
                p.robot[1].close()
            except Exception:
                pass
        srv_robot.close()
        srv_web.close()
        try:
            await srv_web.wait_closed()
        except Exception:
            pass
        log('Puente parado')


class PuenteError(Exception):
    def __init__(self, code, msg, **kw):
        Exception.__init__(self, msg)
        self.code, self.kw = code, kw


def script_archivo(a):
    """Texto de mirada.script para un nodo Script (Archivo) del robot."""
    return script(a.ip_pc or ip_hacia(a.robot), a.puerto_robot, a.pinza, a.acel) + 'control_mirada()\n'


def args(argv=None):
    ap = argparse.ArgumentParser(description='Puente del control por mirada entre el simulador y un UR real o URSim')
    ap.add_argument('--robot', default='192.168.0.2', help='IP del robot (o de URSim)')
    ap.add_argument('--ip-pc', default='', help='IP de este ordenador vista desde el robot (por defecto se detecta)')
    ap.add_argument('--puerto', type=int, default=8780, help='puerto WebSocket para el simulador')
    ap.add_argument('--puerto-robot', type=int, default=50010, help='puerto TCP al que se conecta el robot')
    ap.add_argument('--vmax', type=float, default=0.07, help='velocidad lineal máxima, m/s (tope %.2f)' % VLIN_MAX)
    ap.add_argument('--wmax', type=float, default=0.35, help='velocidad de giro máxima, rad/s (tope %.1f)' % VROT_MAX)
    ap.add_argument('--acel', type=float, default=0.5, help='aceleración/deceleración lineal, m/s²')
    ap.add_argument('--watchdog', type=float, default=0.3, help='segundos sin órdenes del navegador antes de parar')
    ap.add_argument('--pinza', default='', help='salida que maneja la pinza, p. ej. tool_out[0] o digital_out[2] (vacío: sin pinza)')
    ap.add_argument('--no-enviar', action='store_true', help='no enviar el programa al puerto 30002 (se arranca a mano en el robot)')
    ap.add_argument('--guardar-script', default='mirada.script', help='dónde guardar el programa URScript')
    ap.add_argument('--cualquier-origen', action='store_true', help='aceptar el simulador desde cualquier página web')
    a = ap.parse_args(argv)
    a.vmax = max(0.001, min(a.vmax, VLIN_MAX))
    a.wmax = max(0.01, min(a.wmax, VROT_MAX))
    a.acel = max(0.05, min(a.acel, 2.0))
    if a.pinza and not re.fullmatch(r'(tool_out|digital_out|config_out)\[\d\]', a.pinza):
        ap.error('--pinza tiene que ser tool_out[N], digital_out[N] o config_out[N]')
    return a


if __name__ == '__main__':
    try:
        asyncio.run(serve(args()))
    except KeyboardInterrupt:
        print('Puente parado')
