#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Puente entre S7-PLCSIM Advanced V6 y el simulador web del UR3.

El navegador no puede hablar PROFINET, así que este programa hace de
"dispositivo" del robot: cada 20 ms escribe los datos del robot en las
entradas del PLC simulado y lee sus salidas, y se los pasa a la página del
simulador por WebSocket (ws://127.0.0.1:8765).

Modos:
  api   (por defecto) API de PLCSIM Advanced: escribe %IB y lee %QB de la
        instancia, como haría un dispositivo PROFINET. Necesita pythonnet.
  db    Comunicación S7 (PUT/GET) con python-snap7 sobre un DB no optimizado.
        Necesita la instancia en modo TCP/IP y PUT/GET permitido.
  demo  Sin PLC: un PLC de prueba dentro del puente, para comprobar la conexión.

Ejemplos:
  python puente_plcsim.py --instancia PLC_robot
  python puente_plcsim.py --modo db --ip 192.168.0.1 --db 100
  python puente_plcsim.py --modo demo
"""
import argparse, asyncio, glob, json, os, sys, time

LEN = 24  # bytes en cada sentido (ver la tabla en README.md)

# ---------------------------------------------------------------- PLC backends
class DemoPLC:
    """PLC de prueba: DI0 parpadea cada segundo, el registro de entrada 0 cuenta
    los flancos de DO0 del robot y el registro 1 devuelve el registro de salida 0 + 1."""
    def __init__(self, a):
        self.q = bytearray(LEN); self.i = bytearray(LEN); self.cnt = 0; self.prev = 0
    def open(self):
        return 'PLC de prueba (modo demo)'
    def state(self):
        return 'RUN'
    def write(self, b):
        self.i[:] = b
        do0 = b[0] & 1
        if do0 and not self.prev: self.cnt = (self.cnt + 1) & 0x7FFF
        self.prev = do0
    def read(self):
        q = self.q
        q[0] = (q[0] & 0xFE) | (int(time.time()) & 1)
        q[4:6] = self.cnt.to_bytes(2, 'big', signed=True)
        r0 = int.from_bytes(self.i[4:6], 'big', signed=True)
        q[6:8] = max(-32768, min(32767, r0 + 1)).to_bytes(2, 'big', signed=True)
        return bytes(q)
    def close(self): pass


class ApiPLC:
    """API .NET de S7-PLCSIM Advanced (Siemens.Simatic.Simulation.Runtime.Api.x64.dll)."""
    def __init__(self, a):
        self.a = a; self.inst = None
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
        return 'PLCSIM Advanced, instancia %s (%s), %%IB%d y %%QB%d' % (
            self.a.instancia, os.path.basename(os.path.dirname(dll)), self.a.ib, self.a.qb)
    def state(self):
        return str(self.inst.OperatingState)
    def write(self, b):
        self.inst.InputArea.WriteBytes(self.a.ib, self.Array[self.Byte](list(b)))
    def read(self):
        return bytes(self.inst.OutputArea.ReadBytes(self.a.qb, LEN))
    def close(self):
        self.inst = None


class Snap7PLC:
    """Comunicación S7 (PUT/GET) con un DB no optimizado: bytes 0-23 robot -> PLC, 24-47 PLC -> robot."""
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
        return bytes(self.c.db_read(self.a.db, LEN, LEN))
    def close(self):
        try: self.c.disconnect()
        except Exception: pass

# ---------------------------------------------------------------- servidor
class Bridge:
    def __init__(self, a):
        self.a = a
        self.plc = {'demo': DemoPLC, 'api': ApiPLC, 'db': Snap7PLC}[a.modo](a)
        self.ok = False; self.info = 'Conectando con el PLC…'; self.clients = set()
        self.last_in = None; self.last_tx = 0; self.pending = None

    async def send_all(self, msg):
        data = json.dumps(msg)
        for ws in list(self.clients):
            try: await ws.send(data)
            except Exception: self.clients.discard(ws)

    async def status(self):
        await self.send_all({'t': 'info', 'ok': self.ok, 'txt': self.info})

    async def plc_loop(self):
        while True:
            if not self.ok:
                try:
                    txt = self.plc.open()
                    self.ok = True; self.info = txt; print('PLC:', txt)
                except Exception as e:
                    msg = 'Sin PLC: %s' % e
                    if msg != self.info: print(msg)
                    self.info = msg
                    await self.status(); await asyncio.sleep(2); continue
                await self.status()
            try:
                if self.pending is not None:
                    self.plc.write(self.pending); self.pending = None
                b = self.plc.read()
                st = self.plc.state()
                info = self.info.split(' · ')[0] + ('' if 'Run' in st or st == 'RUN' else ' · CPU en %s' % st)
                if info != self.info:
                    self.info = info; await self.status()
                now = time.monotonic()
                if b != self.last_in or now - self.last_tx > 0.2:
                    self.last_in = b; self.last_tx = now
                    await self.send_all({'t': 'in', 'b': list(b)})
            except Exception as e:
                print('Error con el PLC:', e)
                self.ok = False; self.info = 'Se perdió el PLC: %s' % e
                self.plc.close(); await self.status(); await asyncio.sleep(2)
            await asyncio.sleep(0.02)

    async def handler(self, ws, path=None):
        self.clients.add(ws); print('Simulador conectado')
        await ws.send(json.dumps({'t': 'info', 'ok': self.ok, 'txt': self.info}))
        try:
            async for raw in ws:
                try: m = json.loads(raw)
                except ValueError: continue
                if m.get('t') == 'out' and isinstance(m.get('b'), list):
                    b = bytes(int(x) & 255 for x in m['b'][:LEN]).ljust(LEN, b'\0')
                    self.pending = b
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
        await br.plc_loop()


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Puente PLCSIM Advanced <-> simulador UR3')
    p.add_argument('--modo', choices=['api', 'db', 'demo'], default='api')
    p.add_argument('--instancia', default='PLC_robot', help='nombre de la instancia de PLCSIM Advanced (modo api)')
    p.add_argument('--dll', help='ruta de Siemens.Simatic.Simulation.Runtime.Api.x64.dll si no se encuentra sola')
    p.add_argument('--ib', type=int, default=100, help='primer byte de entradas del PLC (%%IB) para el robot')
    p.add_argument('--qb', type=int, default=100, help='primer byte de salidas del PLC (%%QB) para el robot')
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
