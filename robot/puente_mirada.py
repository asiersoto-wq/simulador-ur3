#!/usr/bin/env python3
"""Puente del control por mirada: simulador web  <->  UR3/UR3e real (o URSim).

El simulador (pestaña «Mirada», opción «UR3 real») se conecta por WebSocket a ws://127.0.0.1:8780 y manda la
velocidad cartesiana de jog que pide el alumno con la mirada. El puente se conecta al robot por RTDE (puerto 30004
del robot; es el PC el que abre la conexión, así que no hace falta abrir puertos ni tocar el cortafuegos del PC) y
50 veces por segundo escribe en los registros de entrada del robot:
  input_int_register_24     latido (contador que sube en cada envío; -1 = el puente se cierra)
  input_int_register_25     pinza (-1 sin orden, 0 abrir, 1 cerrar)
  input_int_register_26     salida de la pinza (0 ninguna, 1-2 tool_out[0-1], 10-17 digital_out[0-7], 20-27 config_out[0-7])
  input_double_register_24..29  velocidad [vx, vy, vz, wx, wy, wz] en la base (m/s, rad/s)
  input_double_register_30  aceleración (m/s²)
y lee actual_q (el simulador muestra el robot real en 3D) y output_int_register_24 (el programa del robot devuelve
el latido: así se sabe que está en marcha).

En el robot corre mirada.script (siempre el mismo archivo, no depende de IPs ni ajustes) dentro de un nodo Script
de un programa que se arranca con Play en modo Local. En cada ciclo de 0,02 s hace speedl() con la velocidad de los
registros; si el latido no cambia en 0,25 s frena (stopl), y si no cambia en 2 s el programa termina.
El puente también manda velocidad 0 si el navegador deja de mandar órdenes durante 0,3 s.

Con el robot en modo Remoto también se puede enviar el programa desde el puente (puerto 30002, --enviar).

Uso:  python puente_mirada.py --robot 192.168.0.2 [--pinza tool_out[0]] [--guardar-script mirada.script]
Necesita:  pip install websockets
"""
import argparse, asyncio, json, math, os, re, socket, sys, time

import rtde_mirada as R

ORIGENES = [None, 'null', 'https://asiersoto-wq.github.io', re.compile(r'http://(localhost|127\.0\.0\.1)(:\d+)?')]
VLIN_MAX, VROT_MAX = 0.25, 1.0  # topes absolutos (m/s, rad/s); se pueden bajar con --vmax/--wmax
PERIODO = 0.02                   # envío al robot: 50 Hz

SCRIPT = '''def control_mirada():
  # Control por mirada (simulador UR3, PuenteMirada). No necesita la IP del PC: el puente se conecta
  # al robot por RTDE (puerto 30004) y escribe estos registros, que este programa solo lee:
  #   input_int_register_24  latido (sube 50 veces/s; -1 = puente cerrado)
  #   input_int_register_25  pinza (-1 nada, 0 abrir, 1 cerrar)
  #   input_int_register_26  salida de la pinza (0 ninguna, 1-2 tool_out[0-1], 10-17 digital_out, 20-27 config_out)
  #   input_double_register_24..29  velocidad en la base [m/s, rad/s];  input_double_register_30  aceleración
  # El programa devuelve el latido en output_int_register_24.
  # Seguridad: frena si el latido no cambia en 0,25 s y termina si no cambia en 2 s.
  textmsg("Control por mirada: esperando al puente (PuenteMirada en el PC)")
  write_output_integer_register(24, 0)
  ultimo = read_input_integer_register(24)
  esperando = True
  t = 0
  avisado = False
  while esperando:
    sync()
    c = read_input_integer_register(24)
    if c > 0 and c != ultimo:
      esperando = False
    end
    ultimo = c
    t = t + get_steptime()
    if t > 15 and not avisado:
      popup("Esperando al puente de mirada: en el PC abre PuenteMirada, escribe la IP de este robot y pulsa Iniciar puente.", "Control por mirada", warning=True, blocking=False)
      avisado = True
    end
  end
  textmsg("Control por mirada: puente conectado")
  pinza = -1
  edad = 0
  seguir = True
  while seguir:
    c = read_input_integer_register(24)
    if c != ultimo:
      ultimo = c
      edad = 0
    else:
      edad = edad + 0.02
    end
    a = read_input_float_register(30)
    if a < 0.05 or a > 2:
      a = 0.5
    end
    if c < 0:
      seguir = False
      textmsg("Control por mirada: el puente se ha cerrado, fin del programa")
    elif edad > 2:
      seguir = False
      textmsg("Control por mirada: el puente no responde, fin del programa")
      popup("El puente de mirada ha dejado de responder: el programa ha terminado.", "Control por mirada", warning=True, blocking=False)
    elif edad > 0.25:
      speedl([0, 0, 0, 0, 0, 0], 1.5, 0.02)
    else:
      v = [read_input_float_register(24), read_input_float_register(25), read_input_float_register(26), read_input_float_register(27), read_input_float_register(28), read_input_float_register(29)]
      vl = norm([v[0], v[1], v[2]])
      vr = norm([v[3], v[4], v[5]])
      if vl > 0.25:
        v = [v[0] * 0.25 / vl, v[1] * 0.25 / vl, v[2] * 0.25 / vl, v[3], v[4], v[5]]
      end
      if vr > 1.0:
        v = [v[0], v[1], v[2], v[3] / vr, v[4] / vr, v[5] / vr]
      end
      g = read_input_integer_register(25)
      if g >= 0 and g != pinza:
        pinza = g
        s = read_input_integer_register(26)
        if s >= 1 and s <= 2:
          set_tool_digital_out(s - 1, pinza > 0)
        elif s >= 10 and s <= 17:
          set_standard_digital_out(s - 10, pinza > 0)
        elif s >= 20 and s <= 27:
          set_configurable_digital_out(s - 20, pinza > 0)
        end
      end
      if vl > 0.0001 or vr > 0.0001:
        speedl(v, a, 0.02)
      else:
        speedl([0, 0, 0, 0, 0, 0], a, 0.02)
      end
    end
    write_output_integer_register(24, c)
  end
  stopl(1.5)
  write_output_integer_register(24, 0)
end
'''


def script(*_):
    """Programa URScript que corre en el robot (el mismo para todos los robots y ajustes)."""
    return SCRIPT


def ip_hacia(robot):
    """IP de este ordenador en la red del robot (solo informativa)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((robot, R.PUERTO))
        return s.getsockname()[0]
    except OSError:
        return '?'
    finally:
        s.close()


class Puente:
    def __init__(self, a, log=print, on_change=None):
        self.a, self.log, self.on_change = a, log, on_change
        self.prog_err = ''
        self.rtde_err = ''
        self.clientes = set()
        self.vel = [0.0] * 6
        self.vel_t = 0.0
        self.pinza = -1
        self.q = None
        self.rtde = False    # conectado al puerto RTDE del robot
        self.robot = False   # el programa del robot (mirada.script) responde al latido
        self.latido = 0
        self.eco_t = 0.0
        self.cerrando = False
        self.msg = 'Conectando con el robot'

    # ---------- robot (RTDE) ----------
    def valores(self):
        v = self.vel if time.time() - self.vel_t < self.a.watchdog else [0.0] * 6
        lat = -1 if self.cerrando else self.latido
        return [lat, self.pinza, R.codigo_salida(self.a.pinza)] + list(v) + [self.a.acel]

    async def bucle_robot(self):
        """Mantiene la conexión RTDE con el robot y la recupera si se corta."""
        avisado = ''
        while not self.cerrando:
            c = R.Cliente(self.a.robot, self.a.puerto_rtde)
            try:
                await c.conectar(R.SALIDAS, R.ENTRADAS, 1 / PERIODO)
                self.rtde, self.rtde_err, avisado = True, '', ''
                self.msg = 'Conectado al robot; esperando a su programa'
                self.log('Conectado al robot %s por RTDE (puerto %d)' % (self.a.robot, self.a.puerto_rtde))
                await self.estado()
                c.enviar(self.valores())
                while not self.cerrando:
                    q, estado, eco = await c.recibir(1.0)
                    self.q = q
                    if eco > 0 and estado == 2 and abs(self.latido - eco) < 30:
                        self.eco_t = time.time()
                    vivo = time.time() - self.eco_t < 0.5
                    if vivo != self.robot:
                        self.robot = vivo
                        self.msg = 'Programa del robot en marcha' if vivo else 'Conectado al robot; esperando a su programa'
                        self.log('Programa del robot en marcha: el robot obedece a la mirada' if vivo else
                                 'El programa del robot no responde (¿parado?). Pulsa Play en el robot')
                    self.latido = self.latido % 2000000000 + 1
                    c.enviar(self.valores())
                    await c.writer.drain()
            except R.RTDEError as e:
                self.rtde_err = str(e)
            except (OSError, asyncio.TimeoutError, asyncio.IncompleteReadError, ConnectionError) as e:
                self.rtde_err = str(e) or e.__class__.__name__
            finally:
                if self.cerrando and c.writer:
                    # avisar al programa del robot de que el puente se cierra: frena y termina
                    try:
                        for _ in range(10):
                            c.enviar(self.valores())
                            await c.writer.drain()
                            await asyncio.sleep(PERIODO)
                    except Exception:
                        pass
                await c.cerrar()
                if self.rtde:
                    self.log('Conexión RTDE con el robot cortada' + (': ' + self.rtde_err if self.rtde_err and not self.cerrando else ''))
                self.rtde = self.robot = False
                self.q = None
                self.msg = 'Sin conexión con el robot'
            if self.cerrando:
                break
            if self.rtde_err != avisado:
                avisado = self.rtde_err
                self.log('No se puede conectar con el robot %s:%d: %s. Reintentando…' % (self.a.robot, self.a.puerto_rtde, self.rtde_err))
            await self.estado()
            await asyncio.sleep(2)

    def enviar_programa(self):
        """Solo con el robot en modo Remoto: manda mirada.script al puerto 30002 para que se ejecute ya."""
        try:
            with socket.create_connection((self.a.robot, 30002), 3) as s:
                s.sendall(script().encode())
            self.prog_err = ''
            self.log('Programa enviado al robot %s por el puerto 30002' % self.a.robot)
            return True
        except OSError as e:
            self.prog_err = str(e)
            self.log('No se puede enviar el programa al robot %s: %s' % (self.a.robot, e))
            return False

    # ---------- navegador ----------
    def cambio(self):
        if self.on_change:
            try:
                self.on_change({'robot': self.robot, 'rtde': self.rtde, 'web': len(self.clientes), 'msg': self.msg,
                                'err': self.prog_err, 'rtde_err': self.rtde_err})
            except Exception:
                pass

    async def estado(self):
        self.cambio()
        m = json.dumps({'t': 'estado', 'robot': self.robot, 'rtde': self.rtde, 'q': self.q, 'msg': self.msg,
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

    async def latido_web(self):
        while True:
            await asyncio.sleep(0.1)
            await self.estado()


async def serve(a, log=print, on_change=None, stop=None):
    """Arranca el puente y lo mantiene hasta que se active 'stop' (asyncio.Event) o se cancele."""
    import websockets
    p = Puente(a, log, on_change)
    origins = None if a.cualquier_origen else ORIGENES
    try:
        srv_web = await websockets.serve(p.con_web, '127.0.0.1', a.puerto, origins=origins)
    except OSError as e:
        raise PuenteError('port_busy', 'No se puede abrir el puerto %d (¿hay otro puente abierto?): %s' % (a.puerto, e), port=a.puerto)
    log('Puente de mirada: simulador en ws://127.0.0.1:%d, robot %s (RTDE, puerto %d)' % (a.puerto, a.robot, a.puerto_rtde))
    log('Velocidad máxima %.3f m/s y %.2f rad/s; el robot para si no hay órdenes en %.1f s' % (a.vmax, a.wmax, a.watchdog))
    if a.guardar_script:
        try:
            with open(a.guardar_script, 'w', encoding='utf-8') as f:
                f.write(script_archivo(a))
            log('Programa del robot guardado en %s (para cargarlo en un nodo Script)' % os.path.abspath(a.guardar_script))
        except OSError as e:
            log('No se puede guardar %s: %s' % (a.guardar_script, e))
    p.cambio()
    rob = asyncio.ensure_future(p.bucle_robot())
    if a.enviar:
        await asyncio.sleep(1.0)
        p.enviar_programa()
        p.cambio()
    lat = asyncio.ensure_future(p.latido_web())
    try:
        if stop is None:
            await lat
        else:
            await stop.wait()
    finally:
        lat.cancel()
        p.vel = [0.0] * 6
        p.cerrando = True
        try:
            await asyncio.wait_for(rob, 2)
        except Exception:
            rob.cancel()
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


def script_archivo(a=None):
    """Texto de mirada.script para un nodo Script (Archivo) del robot: en el nodo el contenido se inserta tal
    cual dentro del programa, así que hay que llamar a la función al final."""
    return script() + 'control_mirada()\n'


def args(argv=None):
    ap = argparse.ArgumentParser(description='Puente del control por mirada entre el simulador y un UR real o URSim')
    ap.add_argument('--robot', default='192.168.0.2', help='IP del robot (o de URSim)')
    ap.add_argument('--puerto', type=int, default=8780, help='puerto WebSocket para el simulador')
    ap.add_argument('--puerto-rtde', type=int, default=R.PUERTO, help='puerto RTDE del robot')
    ap.add_argument('--vmax', type=float, default=0.07, help='velocidad lineal máxima, m/s (tope %.2f)' % VLIN_MAX)
    ap.add_argument('--wmax', type=float, default=0.35, help='velocidad de giro máxima, rad/s (tope %.1f)' % VROT_MAX)
    ap.add_argument('--acel', type=float, default=0.5, help='aceleración/deceleración lineal, m/s²')
    ap.add_argument('--watchdog', type=float, default=0.3, help='segundos sin órdenes del navegador antes de parar')
    ap.add_argument('--pinza', default='', help='salida que maneja la pinza, p. ej. tool_out[0] o digital_out[2] (vacío: sin pinza)')
    ap.add_argument('--enviar', action='store_true', help='enviar el programa al puerto 30002 al arrancar (robot en modo Remoto)')
    ap.add_argument('--no-enviar', action='store_true', help=argparse.SUPPRESS)  # compatibilidad: ya es lo normal
    ap.add_argument('--ip-pc', default='', help=argparse.SUPPRESS)              # compatibilidad: ya no hace falta
    ap.add_argument('--guardar-script', default='mirada.script', help='dónde guardar el programa URScript (vacío: no guardarlo)')
    ap.add_argument('--cualquier-origen', action='store_true', help='aceptar el simulador desde cualquier página web')
    a = ap.parse_args(argv)
    a.vmax = max(0.001, min(a.vmax, VLIN_MAX))
    a.wmax = max(0.01, min(a.wmax, VROT_MAX))
    a.acel = max(0.05, min(a.acel, 2.0))
    if a.pinza and not re.fullmatch(r'(tool_out\[[01]\]|digital_out\[[0-7]\]|config_out\[[0-7]\])', a.pinza):
        ap.error('--pinza tiene que ser tool_out[0-1], digital_out[0-7] o config_out[0-7]')
    return a


if __name__ == '__main__':
    try:
        asyncio.run(serve(args()))
    except KeyboardInterrupt:
        print('Puente parado')
