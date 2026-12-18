#!/usr/bin/env python3
"""Puente del control por mirada: simulador web  <->  UR3/UR3e real (o URSim).

El simulador (pestaña «Mirada», opción «UR3 real») se conecta por WebSocket a ws://127.0.0.1:8780 y manda la
velocidad cartesiana de jog que pide el alumno con la mirada. El puente la pasa al robot, que ejecuta mirada.script
dentro de un nodo Script (programa arrancado con Play en modo Local). Dos formas de conexión:

* --conexion robot (por defecto): mirada.script abre un socket hacia este ordenador (IP del PC, puerto 50010) y en
  cada ciclo manda sus articulaciones y lee 7 números: velocidad [vx, vy, vz, wx, wy, wz] y pinza. El script lleva
  dentro la IP del PC: hay que guardarlo con el cable ya conectado (o con --ip-pc) y volver a guardarlo si cambia.
  Si no llega una velocidad en 0,25 s el robot hace stopl(); si el puente calla 2 s, el programa termina.
* --conexion rtde: es el PC el que se conecta al robot (RTDE, puerto 30004), para redes o PCs que no dejan entrar
  la conexión del robot. 50 veces por segundo escribe en los registros de entrada del robot:
    input_int_register_24  latido (-1 = el puente se cierra)    input_int_register_25  pinza (-1, 0 abrir, 1 cerrar)
    input_int_register_26  salida de la pinza (0 ninguna, 1-2 tool_out, 10-17 digital_out, 20-27 config_out, 99 Robotiq)
    input_double_register_24..29  velocidad en la base         input_double_register_30  aceleración
  y lee actual_q y output_int_register_24 (eco del latido). Frena a los 0,25 s sin latido y termina a los 2 s.

Pinza: --pinza robotiq usa las funciones del URCap de Robotiq (rq_activate_and_wait, rq_open, rq_close), que solo
existen dentro de un programa de PolyScope con ese URCap instalado; --pinza tool_out[0] etc. usa una salida digital.
El puente también manda velocidad 0 si el navegador deja de mandar órdenes durante 0,3 s.
Con el robot en modo Remoto también se puede enviar el programa desde el puente (puerto 30002, --enviar).

Uso:  python puente_mirada.py --robot 192.168.0.2 [--pinza robotiq] [--guardar-script mirada.script]
Necesita:  pip install websockets
"""
import argparse, asyncio, json, math, os, re, socket, sys, time

import rtde_mirada as R

ORIGENES = [None, 'null', 'https://asiersoto-wq.github.io', re.compile(r'http://(localhost|127\.0\.0\.1)(:\d+)?')]
VLIN_MAX, VROT_MAX = 0.25, 1.0  # topes absolutos (m/s, rad/s); se pueden bajar con --vmax/--wmax
PERIODO = 0.02                   # envío al robot: 50 Hz

SCRIPT_SALIDA = '''def control_mirada():
  # Control por mirada (simulador UR3, PuenteMirada): el robot se conecta al puente en %(ip)s:%(p)d
  textmsg("Control por mirada: conectando con %(ip)s:%(p)d")
%(activar)s  if not socket_open("%(ip)s", %(p)d, "mirada"):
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
'''


SCRIPT_RTDE = '''def control_mirada():
  # Control por mirada (simulador UR3, PuenteMirada). No necesita la IP del PC: el puente se conecta
  # al robot por RTDE (puerto 30004) y escribe estos registros, que este programa solo lee:
  #   input_int_register_24  latido (sube 50 veces/s; -1 = puente cerrado)
  #   input_int_register_25  pinza (-1 nada, 0 abrir, 1 cerrar)
  #   input_int_register_26  salida de la pinza (0 ninguna, 1-2 tool_out[0-1], 10-17 digital_out, 20-27 config_out)
  #   input_double_register_24..29  velocidad en la base [m/s, rad/s];  input_double_register_30  aceleración
  # El programa devuelve el latido en output_int_register_24.
  # Seguridad: frena si el latido no cambia en 0,25 s y termina si no cambia en 2 s.
  textmsg("Control por mirada: esperando al puente (PuenteMirada en el PC)")
%(activar)s  write_output_integer_register(24, 0)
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
%(grip)s      end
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


GRIP_RTDE = """        s = read_input_integer_register(26)
        if s >= 1 and s <= 2:
          set_tool_digital_out(s - 1, pinza > 0)
        elif s >= 10 and s <= 17:
          set_standard_digital_out(s - 10, pinza > 0)
        elif s >= 20 and s <= 27:
          set_configurable_digital_out(s - 20, pinza > 0)
        end
"""


def grip_robotiq(sangria, cerrar):
    """Pinza Robotiq (2F/Hand-E) con las funciones del URCap de Robotiq. Solo existen dentro de un programa de
    PolyScope con el URCap instalado (no en programas enviados al puerto 30002)."""
    i = ' ' * sangria
    return ('%sif %s:\n%s  rq_close()\n%selse:\n%s  rq_open()\n%send\n' % (i, cerrar, i, i, i, i))


ACTIVAR_ROBOTIQ = ('  # pinza Robotiq (URCap): se activa si hace falta (si ya está activada no hace nada)\n'
                   '  rq_activate_and_wait()\n')


def script_salida(ip_pc, puerto, pinza, acel):
    """Programa del modo clásico: el robot abre un socket hacia el PC (ip_pc:puerto)."""
    if pinza == 'robotiq':
        grip = ('      if v[7] >= 0 and v[7] != pinza:\n        pinza = v[7]\n' + grip_robotiq(8, 'pinza > 0.5') + '      end\n')
        activar = ACTIVAR_ROBOTIQ
    elif pinza:
        tipo, num = pinza.rstrip(']').split('[')
        fn = 'set_tool_digital_out' if tipo.startswith('tool') else 'set_configurable_digital_out' if tipo.startswith('config') else 'set_standard_digital_out'
        grip = ('      if v[7] >= 0 and v[7] != pinza:\n        pinza = v[7]\n        %s(%d, pinza > 0.5)\n      end\n' % (fn, int(num)))
        activar = ''
    else:
        grip = activar = ''
    return SCRIPT_SALIDA % {'ip': ip_pc, 'p': puerto, 'grip': grip, 'a': repr(acel), 'activar': activar}


def script(a):
    """Programa URScript que corre en el robot, según el modo de conexión y la pinza."""
    if a.conexion == 'rtde':
        if a.pinza == 'robotiq':
            return SCRIPT_RTDE % {'grip': grip_robotiq(8, 'pinza > 0'), 'activar': ACTIVAR_ROBOTIQ}
        return SCRIPT_RTDE % {'grip': GRIP_RTDE, 'activar': ''}
    return script_salida(a.ip_pc or ip_hacia(a.robot), a.puerto_robot, a.pinza, a.acel)


def ip_hacia(robot):
    """IP de este ordenador en la red del robot (127.0.0.1 si no hay ruta hasta el robot)."""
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

    async def con_robot(self, reader, writer):
        """Modo clásico: el programa del robot se conecta a este ordenador (puerto 50010)."""
        if self.robot:
            self.log('Ya hay un robot conectado; se rechaza otra conexión')
            writer.close()
            return
        self.robot = True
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
                v = self.vel if time.time() - self.vel_t < self.a.watchdog else [0.0] * 6
                writer.write(('(%s,%d)\n' % (','.join('%.5f' % x for x in v), self.pinza)).encode())
                await writer.drain()
        except (asyncio.TimeoutError, ConnectionError, OSError):
            pass
        finally:
            self.robot = False
            self.q = None
            self.msg = 'Robot desconectado'
            self.log('Robot desconectado')
            try:
                writer.close()
            except Exception:
                pass
            await self.estado()

    def parar_robot(self):
        """Parada inmediata desde fuera del programa (solo funciona con el robot en modo Remoto)."""
        try:
            with socket.create_connection((self.a.robot, 30002), 1) as s:
                s.sendall(b'def parar_mirada():\n  stopl(2.0)\nend\n')
        except OSError:
            pass

    def enviar_programa(self):
        """Solo con el robot en modo Remoto: manda mirada.script al puerto 30002 para que se ejecute ya."""
        try:
            with socket.create_connection((self.a.robot, 30002), 3) as s:
                s.sendall(script(self.a).encode())
            self.prog_err = ''
            self.log('Programa enviado al robot %s por el puerto 30002' % self.a.robot)
            if self.a.pinza == 'robotiq':
                self.log('Aviso: las funciones de la pinza Robotiq (URCap) no existen en un programa enviado al puerto 30002; '
                         'con Robotiq usa un nodo Script en el robot')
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
    srv_robot = None
    if a.conexion == 'robot':
        try:
            srv_robot = await asyncio.start_server(p.con_robot, '0.0.0.0', a.puerto_robot)
        except OSError as e:
            srv_web.close()
            raise PuenteError('port_busy', 'No se puede abrir el puerto %d (¿hay otro puente abierto?): %s' % (a.puerto_robot, e), port=a.puerto_robot)
        p.rtde, p.msg = True, 'Esperando al robot'
        ip = a.ip_pc or ip_hacia(a.robot)
        log('Puente de mirada: simulador en ws://127.0.0.1:%d, robot %s; el robot se conecta a este ordenador en %s:%d'
            % (a.puerto, a.robot, ip, a.puerto_robot))
        if ip.startswith('127.') and not a.robot.startswith('127.'):
            log('No se puede saber la IP de este ordenador en la red del robot %s (¿cable desconectado o IP del robot mal escrita?)' % a.robot)
    else:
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
    rob = asyncio.ensure_future(p.bucle_robot()) if a.conexion == 'rtde' else None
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
        if rob:
            try:
                await asyncio.wait_for(rob, 2)
            except Exception:
                rob.cancel()
        if srv_robot:
            if p.robot:
                p.parar_robot()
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


def script_archivo(a=None):
    """Texto de mirada.script para un nodo Script (Archivo) del robot: en el nodo el contenido se inserta tal
    cual dentro del programa, así que hay que llamar a la función al final."""
    return script(a or args([])) + 'control_mirada()\n'


def args(argv=None):
    ap = argparse.ArgumentParser(description='Puente del control por mirada entre el simulador y un UR real o URSim')
    ap.add_argument('--robot', default='192.168.0.2', help='IP del robot (o de URSim)')
    ap.add_argument('--puerto', type=int, default=8780, help='puerto WebSocket para el simulador')
    ap.add_argument('--conexion', choices=['robot', 'rtde'], default='robot',
                    help='robot: el programa del robot se conecta a este ordenador (puerto --puerto-robot); '
                         'rtde: este ordenador se conecta al robot (RTDE, puerto 30004; para redes que bloquean al robot)')
    ap.add_argument('--puerto-robot', type=int, default=50010, help='modo robot: puerto TCP al que se conecta el robot')
    ap.add_argument('--ip-pc', default='', help='modo robot: IP de este ordenador vista desde el robot (por defecto se detecta)')
    ap.add_argument('--puerto-rtde', type=int, default=R.PUERTO, help='puerto RTDE del robot')
    ap.add_argument('--vmax', type=float, default=0.07, help='velocidad lineal máxima, m/s (tope %.2f)' % VLIN_MAX)
    ap.add_argument('--wmax', type=float, default=0.35, help='velocidad de giro máxima, rad/s (tope %.1f)' % VROT_MAX)
    ap.add_argument('--acel', type=float, default=0.5, help='aceleración/deceleración lineal, m/s²')
    ap.add_argument('--watchdog', type=float, default=0.3, help='segundos sin órdenes del navegador antes de parar')
    ap.add_argument('--pinza', default='', help='pinza: robotiq (URCap de Robotiq, rq_open/rq_close) o la salida que la maneja, p. ej. tool_out[0] o digital_out[2] (vacío: sin pinza)')
    ap.add_argument('--enviar', action='store_true', help='enviar el programa al puerto 30002 al arrancar (robot en modo Remoto)')
    ap.add_argument('--no-enviar', action='store_true', help=argparse.SUPPRESS)  # compatibilidad: ya es lo normal
    ap.add_argument('--guardar-script', default='mirada.script', help='dónde guardar el programa URScript (vacío: no guardarlo)')
    ap.add_argument('--cualquier-origen', action='store_true', help='aceptar el simulador desde cualquier página web')
    a = ap.parse_args(argv)
    a.vmax = max(0.001, min(a.vmax, VLIN_MAX))
    a.wmax = max(0.01, min(a.wmax, VROT_MAX))
    a.acel = max(0.05, min(a.acel, 2.0))
    if a.pinza and not re.fullmatch(r'(robotiq|tool_out\[[01]\]|digital_out\[[0-7]\]|config_out\[[0-7]\])', a.pinza):
        ap.error('--pinza tiene que ser robotiq, tool_out[0-1], digital_out[0-7] o config_out[0-7]')
    return a


if __name__ == '__main__':
    try:
        asyncio.run(serve(args()))
    except KeyboardInterrupt:
        print('Puente parado')
