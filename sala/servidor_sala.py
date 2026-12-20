#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Servidor de la sala del simulador (varios alumnos a la vez en la misma célula).

Lo arranca el profesor en un PC del aula. Los alumnos abren el simulador web con
?sala=IP:PUERTO (o desde la página http://IP:PUERTO/ que sirve este servidor) y:

  - todos ven la misma célula (la distribución la publica el profesor);
  - cada alumno reserva una o varias máquinas (UR3, CR5, estaciones Festo MPS) y el
    servidor las bloquea para que nadie más las coja;
  - cada máquina la simula el navegador de quien la tiene reservada, conectado con su
    TIA Portal / PLCSIM Advanced local por el Puente PLCSIM; los demás ven su estado;
  - las piezas pasan de una máquina a otra aunque sean de alumnos distintos;
  - acopladores PN/PN virtuales: N bytes de salidas %Q del PLC de una máquina llegan a
    las entradas %I del PLC de la otra y al revés (como un acoplador PN/PN de Siemens).

Las máquinas que no ha reservado nadie las simula el «anfitrión»: el profesor si está
conectado o, si no, el primer alumno que entró.

  python servidor_sala.py                (puerto 8800)
  python servidor_sala.py --puerto 8800 --clave 1234

Protocolo (JSON por WebSocket), resumen:
  página -> sala: hola {name, token, key?} · mundo {world} · coger {m} · soltar {m} · liberar {m}
                  est {m, s} · give {m, ...} · take {m, ...} · pn {id, side, b} · acop {op, ...} · profe {key}
  sala -> página: bien {me, base, teacher, world, snaps} · estado {...} · mundo {world} · est {m, s}
                  give/take (reenviados al que simula esa máquina) · pn {id, side, b} · aviso {txt}
"""
import argparse, asyncio, json, os, random, socket, sys, time
from http import HTTPStatus

VERSION = '1.0'
SIM_URL = 'https://asiersoto-wq.github.io/simulador-ur3/'
GRACE = 90.0          # segundos que se guarda la reserva de un alumno que se desconecta (recargar la página)
MAX_MSG = 2 ** 20


def ips_locales():
    """IPs de este PC en la red del aula (la primera es la de la ruta por defecto)."""
    out = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('10.255.255.255', 1)); out.append(s.getsockname()[0]); s.close()
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip not in out and not ip.startswith('127.'): out.append(ip)
    except OSError:
        pass
    return out or ['127.0.0.1']


def enlace(ip, puerto):
    return '%s?sala=%s:%d' % (SIM_URL, ip, puerto)


class Sala:
    """Estado de la sala. log(txt) recibe el registro y on_change() se llama cuando cambia algo."""
    def __init__(self, clave=None, log=print, on_change=None):
        self.clave = clave or '%04d' % random.randint(0, 9999)
        self.log = log or (lambda *_: None); self.on_change = on_change
        self.cli = {}            # cid -> {ws, name, token, teacher, t0}
        self.ncid = 0
        self.world = None        # distribución publicada (dict de la página)
        self.maq = {}            # id -> {name, kind, owner: token|None, oname, since}
        self.snaps = {}          # id -> último estado de la máquina
        self.links = []          # acopladores PN/PN {id, a, b, n}
        self.nlink = 0
        self.gone = {}           # token -> hora de desconexión
        self.t_start = time.time()

    # ---------------- utilidades
    def changed(self):
        if self.on_change:
            try: self.on_change()
            except Exception: pass

    def by_token(self, tok):
        return next((c for c, o in self.cli.items() if o['token'] == tok), None)

    def host(self):
        prof = [c for c, o in self.cli.items() if o['teacher']]
        if prof: return min(prof)
        return min(self.cli) if self.cli else None

    def sim(self, m):
        """Quién simula la máquina m (cid) o None si nadie (dueño desconectado)."""
        o = self.maq.get(m)
        if o is None: return None
        if o['owner']: return self.by_token(o['owner'])
        return self.host()

    def estado(self):
        cl = [{'cid': c, 'name': o['name'], 'teacher': o['teacher']} for c, o in sorted(self.cli.items())]
        mq = {}
        for m, o in self.maq.items():
            ow = self.by_token(o['owner']) if o['owner'] else None
            mq[m] = {'name': o['name'], 'kind': o['kind'], 'owner': ow, 'oname': o['oname'] if o['owner'] else '',
                     'away': bool(o['owner']) and ow is None, 'sim': self.sim(m)}
        return {'t': 'estado', 'host': self.host(), 'clients': cl, 'maq': mq, 'links': self.links}

    def resumen(self):
        """Para la ventana del servidor."""
        return {'clients': [(c, o['name'], o['teacher']) for c, o in sorted(self.cli.items())],
                'maq': [(m, o['name'], o['oname'] if o['owner'] else '', bool(o['owner']) and self.by_token(o['owner']) is None)
                        for m, o in self.maq.items() if m != '*'],
                'links': list(self.links), 'world': self.world is not None}

    async def send(self, cid, msg):
        o = self.cli.get(cid)
        if not o: return
        try: await o['ws'].send(msg if isinstance(msg, str) else json.dumps(msg))
        except Exception: pass

    async def bcast(self, msg, skip=None):
        data = msg if isinstance(msg, str) else json.dumps(msg)
        for c in list(self.cli):
            if c != skip: await self.send(c, data)

    async def push_estado(self):
        await self.bcast(self.estado()); self.changed()

    def set_world(self, w):
        self.world = w
        old = self.maq; self.maq = {}
        for e in w.get('m', []):
            try: mid, name, kind = str(e[0])[:16], str(e[1])[:60], str(e[2])[:8]
            except (IndexError, TypeError): continue
            p = old.get(mid)
            self.maq[mid] = {'name': name, 'kind': kind, 'owner': p['owner'] if p else None,
                             'oname': p['oname'] if p else '', 'since': p['since'] if p else 0}
        self.maq['*'] = {'name': 'Piezas sueltas', 'kind': 'free', 'owner': None, 'oname': '', 'since': 0}
        for m in list(self.snaps):
            if m not in self.maq: del self.snaps[m]
        self.links = [l for l in self.links if l['a'] in self.maq and l['b'] in self.maq]

    def purge(self):
        """Libera las reservas de quien se fue hace más de GRACE segundos."""
        now = time.time(); ch = False
        for tok, t in list(self.gone.items()):
            if self.by_token(tok) is not None: del self.gone[tok]; continue
            if now - t > GRACE:
                del self.gone[tok]
                for m, o in self.maq.items():
                    if o['owner'] == tok:
                        self.log('%s: reserva de %s caducada (no ha vuelto)' % (o['name'], o['oname'])); o['owner'] = None; ch = True
        return ch

    # ---------------- conexión de una página
    async def handler(self, ws):
        self.ncid += 1; cid = self.ncid
        me = {'ws': ws, 'name': 'Alumno %d' % cid, 'token': '', 'teacher': False, 't0': time.time(), 'ok': False}
        try:
            async for raw in ws:
                try: m = json.loads(raw)
                except ValueError: continue
                if not isinstance(m, dict): continue
                t = m.get('t')
                if not me['ok']:
                    if t != 'hola': continue
                    me['name'] = (str(m.get('name') or '').strip() or me['name'])[:40]
                    me['token'] = str(m.get('token') or 'c%d' % cid)[:64]
                    me['teacher'] = bool(m.get('key')) and str(m.get('key')) == self.clave
                    old = self.by_token(me['token'])
                    if old is not None:  # la misma página abierta dos veces: la vieja se va
                        try: await self.cli[old]['ws'].close()
                        except Exception: pass
                        self.cli.pop(old, None)
                    me['ok'] = True; self.cli[cid] = me; self.gone.pop(me['token'], None)
                    for o in self.maq.values():
                        if o['owner'] == me['token']: o['oname'] = me['name']
                    self.log('Entra %s%s' % (me['name'], ' (profesor)' if me['teacher'] else ''))
                    await self.send(cid, {'t': 'bien', 'me': cid, 'base': cid * 100000, 'teacher': me['teacher'], 'ver': VERSION,
                                          'world': self.world, 'snaps': self.snaps, 'badkey': bool(m.get('key')) and not me['teacher']})
                    await self.push_estado(); continue
                await self.msg(cid, me, t, m)
        except Exception:
            pass
        finally:
            if self.cli.get(cid) is me:
                del self.cli[cid]; self.gone[me['token']] = time.time()
                self.log('Sale %s' % me['name'])
                await self.push_estado()

    async def msg(self, cid, me, t, m):
        if t == 'est':
            k = str(m.get('m'))
            if k in self.maq and self.sim(k) == cid and isinstance(m.get('s'), dict):
                self.snaps[k] = m['s']
                await self.bcast(json.dumps({'t': 'est', 'm': k, 's': m['s'], 'by': cid}), skip=cid)
        elif t in ('give', 'take'):
            k = str(m.get('m')); c = self.sim(k)
            if c is not None:
                m['from'] = cid; await self.send(c, m)
        elif t == 'pn':
            l = next((x for x in self.links if x['id'] == m.get('id')), None)
            if l and m.get('side') in ('a', 'b') and isinstance(m.get('b'), list):
                src = l[m['side']]
                if self.sim(src) != cid: return
                other = 'b' if m['side'] == 'a' else 'a'; c = self.sim(l[other])
                if c is not None:
                    await self.send(c, {'t': 'pn', 'id': l['id'], 'side': other, 'b': [int(x) & 255 for x in m['b'][:l['n']]]})
        elif t == 'mundo':
            if (me['teacher'] or self.world is None) and isinstance(m.get('world'), dict):
                self.set_world(m['world']); self.snaps = {k: v for k, v in self.snaps.items() if k in self.maq} if not m.get('reset') else {}
                self.log('%s publica la distribución de la célula (%d máquinas)' % (me['name'], len(self.maq) - 1))
                await self.bcast({'t': 'mundo', 'world': self.world, 'by': cid}); await self.push_estado()
        elif t == 'coger':
            k = str(m.get('m')); o = self.maq.get(k)
            if not o or k == '*': return
            if o['owner'] and o['owner'] != me['token']:
                await self.send(cid, {'t': 'aviso', 'k': 'ocupada', 'm': k, 'who': o['oname']}); return
            o['owner'] = me['token']; o['oname'] = me['name']; o['since'] = time.time()
            self.log('%s reserva %s' % (me['name'], o['name'])); await self.push_estado()
        elif t == 'soltar' or (t == 'liberar' and me['teacher']):
            k = str(m.get('m')); o = self.maq.get(k)
            if not o or not o['owner']: return
            if t == 'soltar' and o['owner'] != me['token']: return
            if t == 'liberar' and o['owner'] != me['token']:
                c = self.by_token(o['owner'])
                if c is not None: await self.send(c, {'t': 'aviso', 'k': 'liberada', 'm': k, 'who': me['name']})
            self.log('%s deja %s' % (o['oname'] if t == 'soltar' else me['name'] + ' libera', o['name']))
            o['owner'] = None; await self.push_estado()
        elif t == 'acop':
            op = m.get('op')
            if op == 'add':
                a, b = str(m.get('a')), str(m.get('b'))
                try: n = max(1, min(64, int(m.get('n', 8))))
                except (TypeError, ValueError): n = 8
                if a == b or a not in self.maq or b not in self.maq or '*' in (a, b): return
                if not (me['teacher'] or self.sim(a) == cid or self.sim(b) == cid): return
                if any({l['a'], l['b']} == {a, b} for l in self.links):
                    await self.send(cid, {'t': 'aviso', 'k': 'acop_ya'}); return
                self.nlink += 1
                self.links.append({'id': 'PN%d' % self.nlink, 'a': a, 'b': b, 'n': n})
                self.log('%s crea un acoplador PN/PN %s ⇄ %s (%d bytes)' % (me['name'], self.maq[a]['name'], self.maq[b]['name'], n))
                await self.push_estado()
            elif op == 'del':
                l = next((x for x in self.links if x['id'] == m.get('id')), None)
                if l and (me['teacher'] or self.sim(l['a']) == cid or self.sim(l['b']) == cid):
                    self.links.remove(l); self.log('%s quita el acoplador %s' % (me['name'], l['id'])); await self.push_estado()
        elif t == 'profe':
            if str(m.get('key')) == self.clave:
                me['teacher'] = True; self.log('%s entra como profesor' % me['name'])
                await self.send(cid, {'t': 'profe', 'ok': True}); await self.push_estado()
            else:
                await self.send(cid, {'t': 'profe', 'ok': False})
        elif t == 'nombre':
            me['name'] = (str(m.get('name') or '').strip() or me['name'])[:40]
            for o in self.maq.values():
                if o['owner'] == me['token']: o['oname'] = me['name']
            await self.push_estado()

    async def liberar(self, m):
        """Desde la ventana del servidor: libera una máquina reservada."""
        o = self.maq.get(m)
        if not o or not o['owner']: return
        c = self.by_token(o['owner'])
        if c is not None: await self.send(c, {'t': 'aviso', 'k': 'liberada', 'm': m, 'who': 'Sala'})
        self.log('Se libera %s (era de %s)' % (o['name'], o['oname'])); o['owner'] = None
        await self.push_estado()

    # ---------------- página de bienvenida (http://IP:PUERTO/)
    def pagina(self, host):
        sala = host or '%s:%d' % (ips_locales()[0], 8800)
        url = '%s?sala=%s' % (SIM_URL, sala)
        libres = sum(1 for k, o in self.maq.items() if k != '*' and not o['owner'])
        return ('<!DOCTYPE html><html lang="es"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">'
                '<title>Sala del simulador</title><style>body{font:17px system-ui,sans-serif;max-width:640px;margin:40px auto;padding:0 16px;color:#1d2430}'
                'a.b{display:inline-block;background:#0b63a6;color:#fff;padding:12px 20px;border-radius:8px;text-decoration:none;font-weight:600}'
                'code{background:#eef2f6;padding:2px 6px;border-radius:4px}small{color:#5b6573}</style></head><body>'
                '<h1>Sala del simulador de robótica</h1>'
                '<p>Alumnos conectados: <b>%d</b> · máquinas libres: <b>%d</b></p>'
                '<p><a class="b" href="%s">Entrar en la sala</a></p>'
                '<p><small>Usa Chrome o Edge. Si el navegador pregunta si la página puede acceder a dispositivos de la red local, pulsa <b>Permitir</b>.'
                ' Dirección de la sala: <code>%s</code></small></p>'
                '<hr><p><small>Sartu gelan · Join the room: <a href="%s">%s</a></small></p></body></html>'
                % (len(self.cli), libres, url, sala, url, url))


async def serve(port=8800, clave=None, log=print, on_change=None, stop=None, sala=None, cert=None, key=None):
    from websockets.asyncio.server import serve as ws_serve
    from websockets.http11 import Response
    from websockets.datastructures import Headers
    S = sala or Sala(clave, log, on_change)

    def process_request(conn, req):
        if (req.headers.get('Upgrade') or '').lower() == 'websocket':
            return None
        body = S.pagina(req.headers.get('Host')).encode('utf-8')
        return Response(HTTPStatus.OK.value, 'OK', Headers([('Content-Type', 'text/html; charset=utf-8'),
                                                            ('Content-Length', str(len(body))), ('Cache-Control', 'no-store')]), body)

    ssl_ctx = None
    if cert:
        import ssl
        ssl_ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER); ssl_ctx.load_cert_chain(cert, key)
    try:
        server = await ws_serve(S.handler, '0.0.0.0', port, process_request=process_request, max_size=MAX_MSG,
                                ping_interval=10, ping_timeout=20, ssl=ssl_ctx)
    except OSError as e:
        raise RuntimeError('No se puede abrir el puerto %d (¿hay otra sala abierta?): %s' % (port, e))
    ips = ips_locales()
    log('Sala abierta en el puerto %d. Clave del profesor: %s' % (port, S.clave))
    for ip in ips:
        log('  Alumnos: %s   (o http://%s:%d/)' % (enlace(ip, port), ip, port))

    async def limpieza():
        while True:
            await asyncio.sleep(5)
            if S.purge(): await S.push_estado()
    task = asyncio.ensure_future(limpieza())
    try:
        if stop is None: await asyncio.Future()
        else: await stop.wait()
    finally:
        task.cancel(); server.close()
        try: await server.wait_closed()
        except Exception: pass
        log('Sala cerrada')


def main(argv=None):
    p = argparse.ArgumentParser(description='Sala del simulador UR3: varios alumnos a la vez')
    p.add_argument('--puerto', type=int, default=8800)
    p.add_argument('--clave', help='clave del profesor (por defecto, 4 cifras al azar)')
    p.add_argument('--cert', help='certificado TLS (para wss://, opcional)')
    p.add_argument('--key', help='clave privada del certificado TLS')
    a = p.parse_args(argv)
    print('Ctrl+C para cerrar la sala')
    try:
        asyncio.run(serve(a.puerto, a.clave, cert=a.cert, key=a.key))
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        sys.exit(str(e))


if __name__ == '__main__':
    main()
