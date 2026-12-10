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

Ejemplos:
  python puente_plcsim.py --instancia PLC_robot --ib 100 --qb 100
  python puente_plcsim.py --instancia PLC_robot --modulos-e 100,132,200,304,380,388,484 --modulos-s 100,124,224
  python puente_plcsim.py --modo db --ip 192.168.0.1 --db 100
  python puente_plcsim.py --modo demo
"""
import argparse, asyncio, glob, json, math, os, struct, sys, time

T2O = [('T2O State', 32), ('T2O IO', 68), ('T2O Joints', 104), ('T2O TCP', 76),
       ('T2O Bit Registers', 8), ('T2O Int Registers', 96), ('T2O Float Registers', 96)]
O2T = [('O2T IO', 24), ('O2T Reg 1', 100), ('O2T Reg 2', 100)]
LEN_T2O = sum(n for _, n in T2O)   # 480
LEN_O2T = sum(n for _, n in O2T)   # 224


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


class ApiPLC:
    """API .NET de S7-PLCSIM Advanced (Siemens.Simatic.Simulation.Runtime.Api.x64.dll)."""
    def __init__(self, a):
        self.a = a; self.inst = None
        self.de = direcciones(a.modulos_e, a.ib, T2O)
        self.ds = direcciones(a.modulos_s, a.qb, O2T)
    def _dll(self):
        if self.a.dll: return self.a.dll
        base = r'C:\Program Files (x86)\Common Files\Siemens\PLCSIMADV\API'
        found = sorted(glob.glob(os.path.join(base, '*', 'Siemens.Simatic.Simulation.Runtime.Api.x64.dll')),
                       key=lambda p: [int(x) if x.isdigit() else x for x in os.path.basename(os.path.dirname(p)).split('.')])
        if not found:
            raise RuntimeError('No encuentro la DLL de la API en ' + base + '. Indica la ruta con --dll.')
        return found[-1]
    def open(self):
        try:
            import clr  # pythonnet
        except ImportError:
            raise RuntimeError('Falta pythonnet: pip install pythonnet')
        dll = self._dll()
        clr.AddReference(dll)
        from Siemens.Simatic.Simulation.Runtime import SimulationRuntimeManager
        from System import Array, Byte
        self.Array, self.Byte = Array, Byte
        names = [str(x.Name) for x in SimulationRuntimeManager.RegisteredInstanceInfo]
        if self.a.instancia not in names:
            raise RuntimeError('No hay ninguna instancia «%s» en marcha en PLCSIM Advanced. Instancias: %s'
                               % (self.a.instancia, ', '.join(names) or 'ninguna'))
        self.inst = SimulationRuntimeManager.CreateInterface(self.a.instancia)
        return 'PLCSIM Advanced, instancia %s, %%IB%d… y %%QB%d…' % (self.a.instancia, self.de[0], self.ds[0])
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
        except ImportError:
            raise RuntimeError('Falta python-snap7: pip install python-snap7')
        self.c = snap7.client.Client()
        self.c.connect(self.a.ip, self.a.rack, self.a.slot)
        if not self.c.get_connected():
            raise RuntimeError('No conecta con %s' % self.a.ip)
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
class Bridge:
    def __init__(self, a):
        self.a = a
        self.plc = {'demo': DemoPLC, 'api': ApiPLC, 'db': Snap7PLC}[a.modo](a)
        self.ok = False; self.info = 'Conectando con el PLC…'; self.clients = set()
        self.last_in = None; self.last_tx = 0; self.pending = None; self.dev = ''

    async def send_all(self, msg):
        data = json.dumps(msg)
        for ws in list(self.clients):
            try: await ws.send(data)
            except Exception: self.clients.discard(ws)

    async def status(self):
        await self.send_all({'t': 'info', 'ok': self.ok and self.run, 'txt': self.info, 'dev': self.dev})

    run = False

    async def plc_loop(self):
        while True:
            if not self.ok:
                try:
                    txt = self.plc.open()
                    self.ok = True; self.info = txt; print('PLC:', txt)
                except Exception as e:
                    msg = 'sin PLC: %s' % e
                    if msg != self.info: print(msg)
                    self.info = msg; self.run = False
                    await self.status(); await asyncio.sleep(2); continue
            try:
                if self.pending is not None:
                    self.plc.write(self.pending); self.pending = None
                b = self.plc.read()
                st = self.plc.state()
                run = 'Run' in st or st == 'RUN'
                info = self.info.split(' · ')[0] + ('' if run else ' · CPU en %s' % st)
                if info != self.info or run != self.run:
                    self.info = info; self.run = run; await self.status()
                now = time.monotonic()
                if b != self.last_in or now - self.last_tx > 0.2:
                    self.last_in = b; self.last_tx = now
                    await self.send_all({'t': 'in', 'b': list(b)})
            except Exception as e:
                print('Error con el PLC:', e)
                self.ok = False; self.run = False; self.info = 'se perdió el PLC: %s' % e
                self.plc.close(); await self.status(); await asyncio.sleep(2)
            await asyncio.sleep(0.02)

    async def handler(self, ws, path=None):
        self.clients.add(ws); print('Simulador conectado')
        await ws.send(json.dumps({'t': 'info', 'ok': self.ok and self.run, 'txt': self.info, 'dev': self.dev}))
        try:
            async for raw in ws:
                try: m = json.loads(raw)
                except ValueError: continue
                if m.get('t') == 'hola':
                    if m.get('ver', 1) < 2:
                        await ws.send(json.dumps({'t': 'err', 'txt': 'Este puente es para el simulador nuevo (mapa de UR de 480/224 bytes). Recarga la página.'}))
                    self.dev = str(m.get('dev', ''))[:40]
                    print('Dispositivo PROFINET:', self.dev)
                    await self.status()
                if m.get('t') == 'out' and isinstance(m.get('b'), list):
                    self.pending = bytes(int(x) & 255 for x in m['b'][:LEN_T2O]).ljust(LEN_T2O, b'\0')
        except Exception:
            pass  # el navegador cerró la página
        finally:
            self.clients.discard(ws); print('Simulador desconectado')


async def main(a):
    try:
        import websockets
    except ImportError:
        sys.exit('Falta la librería websockets: pip install websockets')
    br = Bridge(a)
    origins = None if a.cualquier_origen else [None, 'null', 'https://asiersoto-wq.github.io',
                                               'http://localhost', 'http://127.0.0.1'] + a.origen
    async with websockets.serve(br.handler, '127.0.0.1', a.puerto, origins=origins):
        print('Puente escuchando en ws://127.0.0.1:%d  (Ctrl+C para salir)' % a.puerto)
        if a.modo == 'api':
            print('Entradas (T2O):', ', '.join('%s %%IB%d' % (n, d) for (n, _), d in zip(T2O, br.plc.de)))
            print('Salidas  (O2T):', ', '.join('%s %%QB%d' % (n, d) for (n, _), d in zip(O2T, br.plc.ds)))
        await br.plc_loop()


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Puente PLCSIM Advanced <-> simulador UR3 (mapa PROFINET de UR)')
    p.add_argument('--modo', choices=['api', 'db', 'demo'], default='api')
    p.add_argument('--instancia', default='PLC_robot', help='nombre de la instancia de PLCSIM Advanced (modo api)')
    p.add_argument('--dll', help='ruta de Siemens.Simatic.Simulation.Runtime.Api.x64.dll si no se encuentra sola')
    p.add_argument('--ib', type=int, default=100, help='primer byte de entradas (%%IB): los 7 módulos T2O seguidos')
    p.add_argument('--qb', type=int, default=100, help='primer byte de salidas (%%QB): los 3 módulos O2T seguidos')
    p.add_argument('--modulos-e', help='direcciones %%IB de los 7 módulos T2O separadas por comas (si no van seguidas)')
    p.add_argument('--modulos-s', help='direcciones %%QB de los 3 módulos O2T separadas por comas (si no van seguidas)')
    p.add_argument('--ip', default='192.168.0.1', help='IP de la instancia (modo db)')
    p.add_argument('--rack', type=int, default=0); p.add_argument('--slot', type=int, default=1)
    p.add_argument('--db', type=int, default=100, help='número del DB (modo db)')
    p.add_argument('--puerto', type=int, default=8765)
    p.add_argument('--origen', action='append', default=[], help='otra página web permitida (p. ej. https://midominio)')
    p.add_argument('--cualquier-origen', action='store_true', help='aceptar cualquier página (no recomendado)')
    a = p.parse_args()
    try:
        asyncio.run(main(a))
    except KeyboardInterrupt:
        pass
