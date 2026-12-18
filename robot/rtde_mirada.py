#!/usr/bin/env python3
"""Cliente RTDE mínimo (protocolo 2, puerto 30004 del robot UR) para el puente de mirada, y un robot de prueba.

Solo usa la biblioteca estándar. El PC abre la conexión hacia el robot, así que no hace falta abrir ningún
puerto de entrada en el ordenador (cortafuegos, antivirus, red gestionada).
Referencia: https://docs.universal-robots.com/tutorials/communication-protocol-tutorials/rtde-guide.html
"""
import asyncio, struct

PUERTO = 30004
V, O, I, S, P, U, M = 86, 79, 73, 83, 80, 85, 77  # versión, salidas, entradas, start, pause, datos, texto
TIPOS = {'DOUBLE': 'd', 'INT32': 'i', 'UINT32': 'I', 'UINT64': 'Q', 'UINT8': 'B', 'BOOL': '?',
         'VECTOR6D': '6d', 'VECTOR3D': '3d', 'VECTOR6INT32': '6i', 'VECTOR6UINT32': '6I'}

# Registros que usan el puente y mirada.script (24-47: los libres para el usuario; 0-23 son para buses de campo)
REG_LATIDO = 24      # input_int_register_24: contador que sube 50 veces por segundo; -1 = el puente se cierra
REG_PINZA = 25       # input_int_register_25: -1 sin orden, 0 abrir, 1 cerrar
REG_SALIDA = 26      # input_int_register_26: qué salida maneja la pinza (ver codigo_salida)
REG_VEL = 24         # input_double_register_24..29: velocidad cartesiana [vx, vy, vz, wx, wy, wz] (m/s, rad/s)
REG_ACEL = 30        # input_double_register_30: aceleración lineal (m/s²)
REG_ECO = 24         # output_int_register_24: el programa del robot devuelve el último latido que ha visto

ENTRADAS = (['input_int_register_%d' % REG_LATIDO, 'input_int_register_%d' % REG_PINZA, 'input_int_register_%d' % REG_SALIDA]
            + ['input_double_register_%d' % (REG_VEL + i) for i in range(6)] + ['input_double_register_%d' % REG_ACEL])
SALIDAS = ['actual_q', 'runtime_state', 'output_int_register_%d' % REG_ECO]


def codigo_salida(pinza):
    """'tool_out[1]' -> 2, 'digital_out[3]' -> 13, 'config_out[0]' -> 20, '' -> 0 (sin pinza)."""
    if not pinza:
        return 0
    if pinza == 'robotiq':
        return 99  # pinza Robotiq: mirada.script llama a rq_open()/rq_close() del URCap
    tipo, num = pinza.rstrip(']').split('[')
    return {'tool_out': 1, 'digital_out': 10, 'config_out': 20}[tipo] + int(num)


class RTDEError(Exception):
    pass


def _paquete(tipo, datos=b''):
    return struct.pack('>HB', len(datos) + 3, tipo) + datos


async def _leer(reader):
    cab = await reader.readexactly(3)
    n, tipo = struct.unpack('>HB', cab)
    return tipo, await reader.readexactly(n - 3)


class Cliente:
    """Conexión RTDE: una receta de salidas (robot -> PC) y una de entradas (PC -> robot)."""

    def __init__(self, host, port=PUERTO):
        self.host, self.port = host, port
        self.reader = self.writer = None

    async def _pedir(self, tipo, datos=b''):
        self.writer.write(_paquete(tipo, datos))
        await self.writer.drain()
        while True:
            t, d = await asyncio.wait_for(_leer(self.reader), 3)
            if t == tipo:
                return d
            # mensajes de texto u otros paquetes mientras se negocia: se ignoran

    async def conectar(self, salidas, entradas, frecuencia=50.0):
        self.reader, self.writer = await asyncio.wait_for(asyncio.open_connection(self.host, self.port), 3)
        if not (await self._pedir(V, struct.pack('>H', 2)))[0]:
            raise RTDEError('el robot no acepta el protocolo RTDE 2 (¿software demasiado antiguo?)')
        d = await self._pedir(O, struct.pack('>d', frecuencia) + ','.join(salidas).encode())
        self.id_sal, tipos = d[0], d[1:].decode().split(',')
        malos = [n for n, t in zip(salidas, tipos) if t not in TIPOS]
        if malos:
            raise RTDEError('el robot no tiene estas variables RTDE: ' + ', '.join(malos))
        self.fmt_sal = '>' + ''.join(TIPOS[t] for t in tipos)
        self.tipos_sal = tipos
        d = await self._pedir(I, ','.join(entradas).encode()) if entradas else b'\x00'
        self.id_ent, tipos = d[0], (d[1:].decode().split(',') if entradas else [])
        ocupados = [n for n, t in zip(entradas, tipos) if t == 'IN_USE']
        if ocupados:
            raise RTDEError('otro programa ya escribe estos registros del robot (¿otro puente abierto?): ' + ', '.join(ocupados))
        malos = [n for n, t in zip(entradas, tipos) if t not in TIPOS]
        if malos:
            raise RTDEError('el robot no tiene estos registros RTDE: ' + ', '.join(malos))
        self.fmt_ent = '>B' + ''.join(TIPOS[t] for t in tipos)
        if not (await self._pedir(S))[0]:
            raise RTDEError('el robot no deja arrancar el intercambio RTDE')

    async def recibir(self, timeout=1.0):
        """Siguiente paquete de salidas del robot, como lista de valores (los vectores, como listas)."""
        while True:
            t, d = await asyncio.wait_for(_leer(self.reader), timeout)
            if t == U and d and d[0] == self.id_sal:
                plano = list(struct.unpack(self.fmt_sal, d[1:]))
                out = []
                for tp in self.tipos_sal:
                    k = int(TIPOS[tp][0]) if TIPOS[tp][0].isdigit() else 1
                    out.append(plano[:k] if k > 1 else plano[0])
                    del plano[:k]
                return out

    def enviar(self, valores):
        self.writer.write(_paquete(U, struct.pack(self.fmt_ent, self.id_ent, *valores)))

    async def cerrar(self):
        if self.writer:
            try:
                self.writer.write(_paquete(P))
                await self.writer.drain()
            except Exception:
                pass
            try:
                self.writer.close()
            except Exception:
                pass
            self.writer = None


# ---------------------------------------------------------------- robot de prueba (para --autotest y pruebas)
class RobotFalso:
    """Servidor RTDE de juguete que se porta como un robot con mirada.script en marcha: devuelve el latido en
    output_int_register_24 y mueve actual_q[0] con la velocidad vx. Guarda lo último que ha recibido."""

    def __init__(self, programa=True):
        self.programa = programa
        self.reg = {}
        self.q = [0.1, -1.5, 1.5, -1.5, -1.5, 0.2]
        self.conexiones = 0

    async def atender(self, reader, writer):
        self.conexiones += 1
        sal, ent, fmt_ent, corriendo = [], [], '', False
        try:
            while True:
                try:
                    t, d = await asyncio.wait_for(_leer(reader), 0.02 if corriendo else 5)
                except asyncio.TimeoutError:
                    t = None
                if t == V:
                    writer.write(_paquete(V, b'\x01'))
                elif t == O:
                    sal = d[8:].decode().split(',')
                    writer.write(_paquete(O, b'\x01' + ','.join(
                        'VECTOR6D' if n == 'actual_q' else 'INT32' for n in sal).encode()))
                elif t == I:
                    ent = d.decode().split(',')
                    tipos = ['INT32' if 'int' in n else 'DOUBLE' for n in ent]
                    fmt_ent = '>B' + ''.join(TIPOS[x] for x in tipos)
                    writer.write(_paquete(I, b'\x02' + ','.join(tipos).encode()))
                elif t == S:
                    corriendo = True
                    writer.write(_paquete(S, b'\x01'))
                elif t == P:
                    corriendo = False
                    writer.write(_paquete(P, b'\x01'))
                elif t == U:
                    vals = struct.unpack(fmt_ent, d)[1:]
                    self.reg.update(zip(ent, vals))
                if corriendo and t is None:
                    lat = self.reg.get('input_int_register_24', 0)
                    self.q[0] += 0.02 * self.reg.get('input_double_register_24', 0.0)
                    vals = []
                    fmt = '>B'
                    for n in sal:
                        if n == 'actual_q':
                            vals += self.q; fmt += '6d'
                        elif n == 'runtime_state':
                            vals.append(2 if self.programa else 1); fmt += 'i'
                        elif n == 'output_int_register_24':
                            vals.append(lat if self.programa else 0); fmt += 'i'
                        else:
                            vals.append(0); fmt += 'i'
                    writer.write(_paquete(U, struct.pack(fmt, 1, *vals)))
                await writer.drain()
        except (asyncio.IncompleteReadError, ConnectionError, OSError):
            pass
        finally:
            writer.close()
