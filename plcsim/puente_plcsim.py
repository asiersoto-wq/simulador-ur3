#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Puente entre S7-PLCSIM Advanced V6 y el simulador web del UR3.

El navegador no puede hablar PROFINET, así que este programa hace de dispositivo
PROFINET del robot con el mismo formato de datos que el robot real (módulos del
GSDML de Universal Robots):

  Robot -> PLC (T2O, 480 bytes, entradas %I del PLC)
    slot 1 T2O State 32 · 2 T2O IO 68 · 3 T2O Joints 104 · 4 T2O TCP 76
    slot 5 T2O Bit Registers 8 · 6 T2O Int Registers 96 · 7 T2O Float Registers 96
  PLC -> Robot (O2T, 224 bytes, salidas %Q del PLC)
    slot 8 O2T IO 24 · 9 O2T Reg 1 100 · 10 O2T Reg 2 100

Cada 20 ms escribe los datos del robot en las entradas del PLC simulado y lee sus
salidas, y se los pasa a la página del simulador por WebSocket (ws://127.0.0.1:8765).

Modos:
  api   (por defecto) API de PLCSIM Advanced: escribe %I y lee %Q de la instancia,
        como haría el dispositivo PROFINET. Necesita pythonnet.
  db    Comunicación S7 (PUT/GET) con python-snap7 sobre un DB no optimizado
        (UR_T2O en los bytes 0-479 y UR_O2T en 480-703).
  demo  Sin PLC: un PLC de prueba dentro del puente, para comprobar la conexión.

Para los alumnos hay una versión con ventanas que no necesita Python:
PuentePLCSIM.exe (puente_gui.py), en las Releases del repositorio.

Si no se indican --ib/--qb, el puente usa las direcciones que tiene el
simulador en Instalación > Bus de campo > PROFINET (100 si no llegan).

Ejemplos:
  python puente_plcsim.py --instancia PLC_robot
  python puente_plcsim.py --instancia PLC_robot --ib 100 --qb 100
  python puente_plcsim.py --instancia PLC_robot --modulos-e 100,132,200,304,380,388,484 --modulos-s 100,124,224
  python puente_plcsim.py --modo db --ip 192.168.0.1 --db 100
  python puente_plcsim.py --modo demo
  python puente_plcsim.py --instancia PLC_robot --mps      (robot y estaciones MPS)
  python puente_plcsim.py --instancia PLC_mps --solo-mps   (solo las estaciones MPS)

Estaciones MPS (puerto 8770): la página manda las direcciones %IB/%QB de cada estación y el puente
escribe sus entradas (sensores y pupitre, 2 bytes) y lee sus salidas (2 bytes) en la instancia.
"""
import argparse, asyncio, glob, json, math, os, struct, sys, time

T2O = [('T2O State', 32), ('T2O IO', 68), ('T2O Joints', 104), ('T2O TCP', 76),
       ('T2O Bit Registers', 8), ('T2O Int Registers', 96), ('T2O Float Registers', 96)]
O2T = [('O2T IO', 24), ('O2T Reg 1', 100), ('O2T Reg 2', 100)]
LEN_T2O = sum(n for _, n in T2O)   # 480
LEN_O2T = sum(n for _, n in O2T)   # 224


class PuenteError(RuntimeError):
    """Error con un código para que la ventana lo traduzca (es/en/eu)."""
    def __init__(self, code, txt, **kw):
        RuntimeError.__init__(self, txt)
        self.code = code; self.kw = kw


def direcciones(lista, inicio, mods):
    """Dirección de cada módulo: la lista dada o seguidas desde 'inicio'."""
    if lista:
        d = [int(x) for x in lista.split(',')]
        if len(d) != len(mods):
            raise SystemExit('Hacen falta %d direcciones, una por módulo: %s'
                             % (len(mods), ', '.join(m for m, _ in mods)))
        return d
    d, a = [], inicio
    for _, n in mods:
        d.append(a); a += n
    return d


def trozos(buf, mods):
    o = 0
    for _, n in mods:
        yield buf[o:o + n]; o += n

# ---------------------------------------------------------------- PLC de prueba
class DemoPLC:
    """PLC de prueba:
       - GP_bool_in[1] parpadea cada segundo;
       - GP_int_in[0] cuenta los flancos de subida de GP_bool_out[0];
       - GP_int_in[1] = GP_int_out[0] + 1;
       - GP_float_in[0] = Z del TCP en mm (lo que llega del robot)."""
    def __init__(self, a):
        self.t = bytearray(LEN_T2O); self.q = bytearray(LEN_O2T); self.cnt = 0; self.prev = 0
    def open(self):
        return self.where()
    def where(self):
        return 'PLC de prueba (modo demo)'
    def state(self):
        return 'RUN'
    def write(self, b):
        self.t[:] = b
        bo0 = b[280] & 1
        if bo0 and not self.prev:
            self.cnt += 1
        self.prev = bo0
    def read(self):
        q = self.q
        q[24] = (q[24] & 0xFD) | ((int(time.time()) & 1) << 1)
        struct.pack_into('>i', q, 28, self.cnt)
        io0 = struct.unpack_from('>i', self.t, 288)[0]
        struct.pack_into('>i', q, 32, io0 + 1)
        z = struct.unpack_from('>f', self.t, 212)[0]
        struct.pack_into('>f', q, 76, 0.0 if math.isnan(z) else z * 1000)
        return bytes(q)
    def close(self): pass


API_BASE = r'C:\Program Files (x86)\Common Files\Siemens\PLCSIMADV\API'


def buscar_dll(dll=None):
    """Ruta de la DLL de la API de PLCSIM Advanced (la versión más nueva instalada)."""
    if dll: return dll
    found = sorted(glob.glob(os.path.join(API_BASE, '*', 'Siemens.Simatic.Simulation.Runtime.Api.x64.dll')),
                   key=lambda p: [int(x) if x.isdigit() else x for x in os.path.basename(os.path.dirname(p)).split('.')])
    if not found:
        raise PuenteError('no_dll', 'No encuentro la DLL de la API de PLCSIM Advanced en ' + API_BASE +
                          '. ¿Está instalado PLCSIM Advanced? Si está en otro sitio, indica la ruta con --dll.', base=API_BASE)
    return found[-1]


def cargar_api(dll=None):
    """Carga la API .NET de PLCSIM Advanced y devuelve SimulationRuntimeManager."""
    path = buscar_dll(dll)
    try:
        import clr  # pythonnet
    except Exception as e:
        raise PuenteError('no_pythonnet', 'No se puede cargar pythonnet (pip install pythonnet): %s' % e, err=str(e))
    clr.AddReference(path)
    from Siemens.Simatic.Simulation.Runtime import SimulationRuntimeManager
    return SimulationRuntimeManager


def listar_instancias(dll=None):
    """Nombres de las instancias de PLCSIM Advanced que hay ahora mismo."""
    return [str(x.Name) for x in cargar_api(dll).RegisteredInstanceInfo]


def apagar_instancias(dll=None, log=print, timeout_ms=60000):
    """Apaga y da de baja todas las instancias de PLCSIM Advanced que haya en marcha
    (así no se queda ninguna corriendo en segundo plano). Devuelve los nombres apagados."""
    api = cargar_api(dll); hechas = []
    for info in list(api.RegisteredInstanceInfo):
        name = str(info.Name)
        try:
            inst = api.CreateInterface(name)
            try: inst.PowerOff(timeout_ms)
            except TypeError: inst.PowerOff()
            except Exception as e: log('PLCSIM: no se pudo apagar «%s»: %s' % (name, e))
            inst.UnregisterInstance()
            hechas.append(name)
        except Exception as e:
            log('PLCSIM: no se pudo cerrar «%s»: %s' % (name, e))
    return hechas


class ApiPLC:
    """API .NET de S7-PLCSIM Advanced (Siemens.Simatic.Simulation.Runtime.Api.x64.dll)."""
    def __init__(self, a):
        self.a = a; self.inst = None
        self.set_dir(a.ib if a.ib is not None else 100, a.qb if a.qb is not None else 100)
    def set_dir(self, ib, qb):
        self.de = direcciones(self.a.modulos_e, ib, T2O)
        self.ds = direcciones(self.a.modulos_s, qb, O2T)
    def where(self):
        return 'PLCSIM Advanced, instancia %s, %%IB%d… y %%QB%d…' % (self.a.instancia, self.de[0], self.ds[0])
    def open(self):
        api = cargar_api(self.a.dll)
        from System import Array, Byte
        self.Array, self.Byte = Array, Byte
        names = [str(x.Name) for x in api.RegisteredInstanceInfo]
        if self.a.instancia not in names:
            raise PuenteError('no_instance', 'No hay ninguna instancia «%s» en marcha en PLCSIM Advanced. Instancias: %s'
                              % (self.a.instancia, ', '.join(names) or 'ninguna'), name=self.a.instancia, names=names)
        self.inst = api.CreateInterface(self.a.instancia)
        return self.where()
    def state(self):
        return str(self.inst.OperatingState)
    def write(self, b):
        for addr, t in zip(self.de, trozos(b, T2O)):
            self.inst.InputArea.WriteBytes(addr, self.Array[self.Byte](list(t)))
    def read(self):
        return b''.join(bytes(self.inst.OutputArea.ReadBytes(addr, n)) for addr, (_, n) in zip(self.ds, O2T))
    def close(self):
        self.inst = None


class Snap7PLC:
    """Comunicación S7 (PUT/GET) con un DB no optimizado: UR_T2O en 0-479, UR_O2T en 480-703."""
    def __init__(self, a):
        self.a = a; self.c = None
    def open(self):
        try:
            import snap7
        except Exception as e:
            raise PuenteError('no_snap7', 'No se puede cargar python-snap7 (pip install python-snap7): %s' % e, err=str(e))
        self.c = snap7.client.Client()
        try:
            self.c.connect(self.a.ip, self.a.rack, self.a.slot)
        except Exception as e:
            raise PuenteError('no_connect', 'No conecta con %s: %s' % (self.a.ip, e), ip=self.a.ip, err=str(e))
        if not self.c.get_connected():
            raise PuenteError('no_connect', 'No conecta con %s' % self.a.ip, ip=self.a.ip, err='')
        return self.where()
    def where(self):
        return 'S7 a %s, DB%d (PUT/GET)' % (self.a.ip, self.a.db)
    def state(self):
        try:
            s = str(self.c.get_cpu_state())
            return 'RUN' if 'Run' in s else 'STOP' if 'Stop' in s else s
        except Exception:
            return 'RUN'
    def write(self, b):
        self.c.db_write(self.a.db, 0, bytearray(b))
    def read(self):
        return bytes(self.c.db_read(self.a.db, LEN_T2O, LEN_O2T))
    def close(self):
        try: self.c.disconnect()
        except Exception: pass

# ---------------------------------------------------------------- servidor
ORIGENES = [None, 'null', 'https://asiersoto-wq.github.io', 'http://localhost', 'http://127.0.0.1']


class Bridge:
    """Un robot: servidor WebSocket para la página + bucle de intercambio con el PLC.

    log(txt) recibe los mensajes del registro y on_change(estado) se llama cada vez
    que cambia algo, con un dict: plc ('wait' | 'run' | 'stop' | 'err'), txt, err
    (la excepción si la hay), clients (páginas conectadas), dev, where, cycles."""
    def __init__(self, a, log=print, on_change=None):
        self.a = a; self.log = log or (lambda *_: None); self.on_change = on_change
        self.plc = {'demo': DemoPLC, 'api': ApiPLC, 'db': Snap7PLC}[a.modo](a)
        self.ok = False; self.run = False; self.info = 'Conectando con el PLC…'; self.err = None
        self.clients = set(); self.last_in = None; self.last_tx = 0; self.pending = None; self.dev = ''
        self.st = None; self.cycles = 0

    def estado(self):
        plc = 'err' if self.err is not None else 'wait' if not self.ok else 'run' if self.run else 'stop'
        return {'plc': plc, 'txt': self.info, 'err': self.err, 'clients': len(self.clients), 'dev': self.dev,
                'where': self.plc.where() if self.ok or self.a.modo != 'api' else '', 'cpu': self.st or '',
                'cycles': self.cycles,
                'ib': self.plc.de[0] if isinstance(self.plc, ApiPLC) else None,
                'qb': self.plc.ds[0] if isinstance(self.plc, ApiPLC) else None}

    def changed(self):
        if self.on_change:
            try: self.on_change(self.estado())
            except Exception: pass

    async def send_all(self, msg):
        data = json.dumps(msg)
        for ws in list(self.clients):
            try: await ws.send(data)
            except Exception: self.clients.discard(ws)

    async def status(self):
        self.changed()
        await self.send_all({'t': 'info', 'ok': self.ok and self.run, 'txt': self.info, 'dev': self.dev})

    async def plc_loop(self):
        while True:
            if not self.ok:
                try:
                    txt = self.plc.open()
                    self.ok = True; self.err = None; self.info = txt; self.log('PLC: ' + txt)
                except Exception as e:
                    msg = 'sin PLC: %s' % e
                    if msg != self.info: self.log(msg)
                    self.info = msg; self.run = False; self.err = e
                    await self.status(); await asyncio.sleep(2); continue
            try:
                if self.pending is not None:
                    self.plc.write(self.pending); self.pending = None
                b = self.plc.read()
                st = self.plc.state(); self.st = st
                run = 'Run' in st or st == 'RUN'
                info = self.info.split(' · ')[0] + ('' if run else ' · CPU en %s' % st)
                self.cycles += 1
                if info != self.info or run != self.run:
                    self.info = info; self.run = run; await self.status()
                    self.log('CPU en RUN' if run else 'CPU en %s' % st)
                now = time.monotonic()
                if b != self.last_in or now - self.last_tx > 0.2:
                    self.last_in = b; self.last_tx = now
                    await self.send_all({'t': 'in', 'b': list(b)})
                    self.changed()
            except Exception as e:
                self.log('Error con el PLC: %s' % e)
                self.ok = False; self.run = False; self.err = e; self.info = 'se perdió el PLC: %s' % e
                self.plc.close(); await self.status(); await asyncio.sleep(2)
            await asyncio.sleep(0.02)

    async def handler(self, ws, path=None):
        self.clients.add(ws); self.log('Simulador conectado'); self.changed()
        await ws.send(json.dumps({'t': 'info', 'ok': self.ok and self.run, 'txt': self.info, 'dev': self.dev}))
        try:
            async for raw in ws:
                try: m = json.loads(raw)
                except ValueError: continue
                if not isinstance(m, dict): continue
                if m.get('t') == 'hola':
                    if m.get('ver', 1) < 2:
                        await ws.send(json.dumps({'t': 'err', 'txt': 'Este puente es para el simulador nuevo (mapa de UR de 480/224 bytes). Recarga la página.'}))
                    self.dev = str(m.get('dev', ''))[:40]
                    self.log('Dispositivo PROFINET: ' + self.dev)
                    # direcciones de la pantalla PROFINET del simulador (si no se fijaron a mano)
                    if isinstance(self.plc, ApiPLC) and not (self.a.modulos_e or self.a.modulos_s):
                        try:
                            ib = int(m['ib']) if self.a.ib is None else self.a.ib
                            qb = int(m['qb']) if self.a.qb is None else self.a.qb
                            if 0 <= ib < 65536 and 0 <= qb < 65536 and (ib, qb) != (self.plc.de[0], self.plc.ds[0]):
                                self.plc.set_dir(ib, qb)
                                self.log('Direcciones del simulador: %%IB%d… y %%QB%d…' % (ib, qb))
                                if self.ok: self.info = self.plc.where()
                        except (KeyError, TypeError, ValueError):
                            pass
                    await self.status()
                if m.get('t') == 'out' and isinstance(m.get('b'), list):
                    self.pending = bytes(int(x) & 255 for x in m['b'][:LEN_T2O]).ljust(LEN_T2O, b'\0')
        except Exception:
            pass  # el navegador cerró la página
        finally:
            self.clients.discard(ws); self.log('Simulador desconectado'); self.changed()


async def serve(a, log=print, on_change=None, stop=None, bridge=None):
    """Arranca un puente y lo mantiene hasta que se active 'stop' (asyncio.Event) o se cancele."""
    try:
        import websockets
    except ImportError:
        raise PuenteError('no_websockets', 'Falta la librería websockets: pip install websockets')
    br = bridge or Bridge(a, log, on_change)
    origins = None if a.cualquier_origen else ORIGENES + list(a.origen)
    try:
        server = await websockets.serve(br.handler, '127.0.0.1', a.puerto, origins=origins)
    except OSError as e:
        raise PuenteError('port_busy', 'No se puede abrir el puerto %d (¿hay otro puente abierto?): %s'
                          % (a.puerto, e), port=a.puerto, err=str(e))
    log('Puente escuchando en ws://127.0.0.1:%d' % a.puerto)
    if a.modo == 'api':
        log('Entradas (T2O): ' + ', '.join('%s %%IB%d' % (n, d) for (n, _), d in zip(T2O, br.plc.de)))
        log('Salidas  (O2T): ' + ', '.join('%s %%QB%d' % (n, d) for (n, _), d in zip(O2T, br.plc.ds)))
    task = asyncio.ensure_future(br.plc_loop())
    try:
        if stop is None:
            await task
        else:
            await stop.wait()
    finally:
        task.cancel()
        try: await task
        except (asyncio.CancelledError, Exception): pass
        server.close()
        try: await server.wait_closed()
        except Exception: pass
        br.plc.close()
        log('Puente del puerto %d parado' % a.puerto)


# ---------------------------------------------------------------- estaciones MPS (puerto 8770)
class MpsDemo:
    """PLC de prueba para las estaciones: el piloto de MARCHA (Q1.0) parpadea y la cinta (Q0.0)
    avanza mientras se pulsa MARCHA (I1.0). En los maestros IO-Link, las luces se ponen verdes si algún
    sensor da SSC1 (si no, ámbar intermitente). Sirve para comprobar la conexión sin TIA Portal."""
    def __init__(self, a): self.i = {}
    def open(self, inst=None): return 'PLC de prueba (modo demo)'
    def state(self, inst=None): return 'RUN'
    def write(self, inst, addr, b): self.i[addr] = bytes(b)
    def read(self, inst, addr, n, ib=None):
        i = self.i.get(ib, b'\0\0')
        q = bytearray(n)
        if n > 1: q[1] = int(time.time() * 2) & 1
        q[0] = 1 if len(i) > 1 and i[1] & 1 else 0
        if n >= 18 and (n - 2) % 4 == 0 and len(i) == n:
            # maestro IO-Link del simulador (v36): las luces en verde si algún sensor da SSC1; si no, ámbar intermitente
            on = any(i[4 + 4 * k] & 1 for k in range((n - 2) // 4))
            q[0] = 0
            for k in range((n - 2) // 4): q[2 + 4 * k] = 4 if on else (2 | 64)
        return bytes(q)
    def close(self): pass


class MpsApi:
    """API de PLCSIM Advanced para las estaciones: cada estación puede usar su instancia (o la del puente).
    Si el PLC tiene alarmas de proceso (OB40) en entradas digitales, al cambiar esa entrada el puente dispara la alarma
    con ProcessEvent: PLCSIM Advanced no las lanza solo con escribir la entrada."""
    def __init__(self, a, log=print):
        self.a = a; self.api = None; self.inst = {}; self.ev = {}; self.img = {}; self.log = log or (lambda *_: None)

    def eventos(self, name):
        """[(byte, bit, hwid, canal, tipo)] de las alarmas de proceso configuradas en la instancia."""
        try: conf = list(self.inst[name].GetConfiguredProcessEvents())
        except Exception: return []
        mapa = getattr(self.a, 'eventos', None) or []
        res = []
        for e in conf:
            tipo = str(e.ProcessEventType)
            if tipo not in ('RisingEdge', 'FallingEdge'): continue
            c = int(e.Channel)
            m = next((x for x in mapa if int(x['canal']) == c and x['flanco'] == tipo), None) \
                or next((x for x in mapa if int(x['canal']) == c), None)
            byte, bit = (int(m['byte']), int(m['bit'])) if m else (c // 8, c % 8)
            res.append((byte, bit, e.HardwareIdentifier, e.Channel, e.ProcessEventType))
            self.log('Alarma de proceso: %%I%d.%d (%s) → se dispara al cambiar la entrada' % (byte, bit, tipo))
        return res

    def disparar(self, name, addr, b):
        evs = self.ev.get(name)
        if not evs: return
        img = self.img.setdefault(name, {})
        for byte, bit, hwid, ch, tipo in evs:
            if not (addr <= byte < addr + len(b)): continue
            nuevo = (b[byte - addr] >> bit) & 1; viejo = img.get(byte)
            if viejo is None: continue
            viejo = (viejo >> bit) & 1
            if (nuevo, viejo) == ((1, 0) if str(tipo) == 'RisingEdge' else (0, 1)):
                try:
                    try: self.inst[name].ProcessEvent(hwid, ch, tipo, 0)  # el último es «out» (número de secuencia)
                    except TypeError: self.inst[name].ProcessEvent(hwid, ch, tipo)
                except Exception as e:
                    self.log('No se pudo disparar la alarma de %%I%d.%d: %s' % (byte, bit, e))
        for i, x in enumerate(b): img[addr + i] = x
    def open(self, inst=None):
        if self.api is None:
            self.api = cargar_api(self.a.dll)
            from System import Array, Byte
            self.Array, self.Byte = Array, Byte
        name = inst or self.a.instancia
        if name not in self.inst:
            names = [str(x.Name) for x in self.api.RegisteredInstanceInfo]
            if name not in names:
                raise PuenteError('no_instance', 'No hay ninguna instancia «%s» en marcha en PLCSIM Advanced. Instancias: %s'
                                  % (name, ', '.join(names) or 'ninguna'), name=name, names=names)
            self.inst[name] = self.api.CreateInterface(name)
            self.ev[name] = self.eventos(name); self.img.pop(name, None)
        return 'PLCSIM Advanced, instancia %s' % name
    def state(self, inst=None):
        return str(self.inst[inst or self.a.instancia].OperatingState)
    def write(self, inst, addr, b):
        name = inst or self.a.instancia
        self.inst[name].InputArea.WriteBytes(addr, self.Array[self.Byte](list(b)))
        self.disparar(name, addr, bytes(b))
    def read(self, inst, addr, n, ib=None):
        return bytes(self.inst[inst or self.a.instancia].OutputArea.ReadBytes(addr, n))
    def close(self): self.inst = {}; self.ev = {}; self.img = {}


class MpsBridge:
    """Estaciones MPS del simulador: la página manda {t:'hola', kind:'mps', st:[{id, inst, ib, qb, ni, nq}]}
    y {t:'out', st:{id:[bytes de entradas]}}; el puente escribe esas entradas en %IB<ib>… del PLC y
    devuelve {t:'in', st:{id:[bytes de %QB<qb>…]}}. Mismo formato de estado que Bridge."""
    def __init__(self, a, log=print, on_change=None):
        self.a = a; self.log = log or (lambda *_: None); self.on_change = on_change
        if a.modo == 'db':
            self.log('Las estaciones MPS necesitan PLCSIM Advanced (modo api) o el modo de prueba: con S7 PUT/GET se usa el PLC de prueba')
        self.plc = MpsApi(a, self.log) if a.modo == 'api' else MpsDemo(a)
        self.st = []; self.inb = {}; self.clients = set(); self.ok = False; self.run = False
        self.info = 'Esperando a la página del simulador…'; self.err = None; self.cycles = 0; self.last = None; self.last_tx = 0
        self.dev = ''; self.cpu = ''

    def estado(self):
        plc = 'err' if self.err is not None else 'wait' if not self.ok else 'run' if self.run else 'stop'
        return {'plc': plc, 'txt': self.info, 'err': self.err, 'clients': len(self.clients), 'dev': self.dev,
                'where': self.info if self.ok else '', 'cpu': self.cpu, 'cycles': self.cycles, 'ib': None, 'qb': None,
                'n': len(self.st)}

    def changed(self):
        if self.on_change:
            try: self.on_change(self.estado())
            except Exception: pass

    async def send_all(self, msg):
        data = json.dumps(msg)
        for ws in list(self.clients):
            try: await ws.send(data)
            except Exception: self.clients.discard(ws)

    async def status(self):
        self.changed()
        await self.send_all({'t': 'info', 'ok': self.ok and self.run, 'txt': self.info, 'cpu': self.cpu})

    async def plc_loop(self):
        while True:
            if not self.st:
                await asyncio.sleep(0.2); continue
            try:
                where = [self.plc.open(s.get('inst') or None) for s in self.st]
                if not self.ok:
                    self.ok = True; self.err = None; self.info = where[0]
                    self.log('PLC: ' + '; '.join(sorted(set(where)))); await self.status()
                out = {}; run = True; cpu = ''
                for s in self.st:
                    inst = s.get('inst') or None
                    b = self.inb.get(s['id'])
                    if b is not None: self.plc.write(inst, s['ib'], b)
                    out[s['id']] = list(self.plc.read(inst, s['qb'], s['nq'], s['ib']))
                    c = self.plc.state(inst); cpu = cpu or c
                    if not ('Run' in c or c == 'RUN'): run = False; cpu = c
                self.cycles += 1
                if run != self.run or cpu != self.cpu:
                    self.run = run; self.cpu = cpu
                    self.info = self.info.split(' · ')[0] + ('' if run else ' · CPU en %s' % cpu)
                    self.log('CPU en RUN' if run else 'CPU en %s' % cpu); await self.status()
                now = time.monotonic()
                if out != self.last or now - self.last_tx > 0.2:
                    self.last = out; self.last_tx = now
                    await self.send_all({'t': 'in', 'st': out}); self.changed()
            except Exception as e:
                msg = 'sin PLC: %s' % e
                if msg != self.info: self.log(msg)
                self.ok = False; self.run = False; self.err = e; self.info = msg
                self.plc.close(); await self.status(); await asyncio.sleep(2); continue
            await asyncio.sleep(0.02)

    async def handler(self, ws, path=None):
        self.clients.add(ws); self.log('Simulador conectado (estaciones MPS)'); self.changed()
        await ws.send(json.dumps({'t': 'info', 'ok': self.ok and self.run, 'txt': self.info, 'cpu': self.cpu}))
        try:
            async for raw in ws:
                try: m = json.loads(raw)
                except ValueError: continue
                if not isinstance(m, dict): continue
                if m.get('t') == 'hola' and m.get('kind') == 'mps' and isinstance(m.get('st'), list):
                    st = []
                    for s in m['st'][:32]:
                        try:
                            st.append({'id': str(s['id'])[:16], 'name': str(s.get('name', ''))[:40], 'inst': str(s.get('inst') or '')[:64],
                                       'ib': max(0, min(65535, int(s['ib']))), 'qb': max(0, min(65535, int(s['qb']))),
                                       'ni': max(1, min(64, int(s.get('ni', 2)))), 'nq': max(1, min(64, int(s.get('nq', 2))))})
                        except (KeyError, TypeError, ValueError):
                            pass
                    self.st = st; self.dev = ', '.join(s['name'] or s['id'] for s in st)
                    for s in st:
                        self.log('Estación %s: %%IB%d… y %%QB%d…%s' % (s['name'] or s['id'], s['ib'], s['qb'],
                                 ' (instancia %s)' % s['inst'] if s['inst'] else ''))
                    self.ok = False; await self.status()
                if m.get('t') == 'out' and isinstance(m.get('st'), dict):
                    for k, v in m['st'].items():
                        if isinstance(v, list):
                            n = next((s['ni'] for s in self.st if s['id'] == k), 2)
                            self.inb[str(k)] = bytes(int(x) & 255 for x in v[:n]).ljust(n, b'\0')
        except Exception:
            pass
        finally:
            self.clients.discard(ws); self.log('Simulador desconectado (estaciones MPS)'); self.changed()


async def serve_mps(a, log=print, on_change=None, stop=None):
    """Como serve(), pero para las estaciones MPS (puerto a.puerto_mps, 8770 por defecto)."""
    try:
        import websockets
    except ImportError:
        raise PuenteError('no_websockets', 'Falta la librería websockets: pip install websockets')
    br = MpsBridge(a, log, on_change)
    origins = None if a.cualquier_origen else ORIGENES + list(a.origen)
    try:
        server = await websockets.serve(br.handler, '127.0.0.1', a.puerto_mps, origins=origins)
    except OSError as e:
        raise PuenteError('port_busy', 'No se puede abrir el puerto %d (¿hay otro puente abierto?): %s'
                          % (a.puerto_mps, e), port=a.puerto_mps, err=str(e))
    log('Estaciones MPS: puente escuchando en ws://127.0.0.1:%d' % a.puerto_mps)
    task = asyncio.ensure_future(br.plc_loop())
    try:
        if stop is None: await task
        else: await stop.wait()
    finally:
        task.cancel()
        try: await task
        except (asyncio.CancelledError, Exception): pass
        server.close()
        try: await server.wait_closed()
        except Exception: pass
        br.plc.close()
        log('Puente de las estaciones MPS parado')


def opciones(argv=None):
    p = argparse.ArgumentParser(description='Puente PLCSIM Advanced <-> simulador UR3 (mapa PROFINET de UR)')
    p.add_argument('--modo', choices=['api', 'db', 'demo'], default='api')
    p.add_argument('--instancia', default='PLC_robot', help='nombre de la instancia de PLCSIM Advanced (modo api)')
    p.add_argument('--dll', help='ruta de Siemens.Simatic.Simulation.Runtime.Api.x64.dll si no se encuentra sola')
    p.add_argument('--ib', type=int, help='primer byte de entradas (%%IB): los 7 módulos T2O seguidos (por defecto, el del simulador)')
    p.add_argument('--qb', type=int, help='primer byte de salidas (%%QB): los 3 módulos O2T seguidos (por defecto, el del simulador)')
    p.add_argument('--modulos-e', help='direcciones %%IB de los 7 módulos T2O separadas por comas (si no van seguidas)')
    p.add_argument('--modulos-s', help='direcciones %%QB de los 3 módulos O2T separadas por comas (si no van seguidas)')
    p.add_argument('--ip', default='192.168.0.1', help='IP de la instancia (modo db)')
    p.add_argument('--rack', type=int, default=0); p.add_argument('--slot', type=int, default=1)
    p.add_argument('--db', type=int, default=100, help='número del DB (modo db)')
    p.add_argument('--puerto', type=int, default=8765)
    p.add_argument('--mps', action='store_true', help='también las estaciones MPS (puerto --puerto-mps)')
    p.add_argument('--solo-mps', action='store_true', help='solo las estaciones MPS, sin robot')
    p.add_argument('--puerto-mps', type=int, default=8770)
    p.add_argument('--origen', action='append', default=[], help='otra página web permitida (p. ej. https://midominio)')
    p.add_argument('--cualquier-origen', action='store_true', help='aceptar cualquier página (no recomendado)')
    return p.parse_args(argv)


if __name__ == '__main__':
    a = opciones()
    print('Ctrl+C para salir')
    async def todo():
        if a.solo_mps: await serve_mps(a)
        elif a.mps: await asyncio.gather(serve(a), serve_mps(a))
        else: await serve(a)
    try:
        asyncio.run(todo())
    except KeyboardInterrupt:
        pass
    except PuenteError as e:
        sys.exit(str(e))
