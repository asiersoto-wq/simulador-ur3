#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Puente PLCSIM: versión con ventana de puente_plcsim.py para los alumnos.

Se distribuye como PuentePLCSIM.exe (PyInstaller, ver .github/workflows/puente-exe.yml),
así que no hace falta instalar Python. La ventana está en castellano, inglés y euskera.

  python puente_gui.py          (para probarla con Python)
"""
import argparse, asyncio, json, os, queue, re, sys, threading, time, webbrowser
import tkinter as tk
from tkinter import ttk, scrolledtext, filedialog

import puente_plcsim as P

VERSION = '1.1'
SIM_URL = 'https://asiersoto-wq.github.io/simulador-ur3/'
HELP_URL = 'https://github.com/asiersoto-wq/simulador-ur3/blob/main/plcsim/README.md'
BASE_PORT = 8765

# ------------------------------------------------------------------ textos
TXT = {
 'es': {
  'title': 'Puente PLCSIM – Simulador UR3',
  'sub': 'Hace de robot PROFINET en S7-PLCSIM Advanced y lo une con el simulador web.',
  'lang': 'Idioma', 'mode': 'Conexión con el PLC',
  'm_api': 'PLCSIM Advanced (recomendado)', 'm_db': 'S7 PUT/GET con un DB', 'm_demo': 'Prueba sin PLC',
  'm_api_h': 'Escribe las entradas %I y lee las salidas %Q de la instancia, como el robot real.',
  'm_db_h': 'Lee y escribe un DB no optimizado (UR_T2O en 0–479, UR_O2T en 480–703). La CPU tiene que permitir PUT/GET.',
  'm_demo_h': 'Un PLC de prueba dentro del puente, para comprobar que el simulador conecta.',
  'robot': 'Robot {n}', 'robot2': 'Usar un segundo robot',
  'inst': 'Instancia de PLCSIM', 'find': 'Buscar', 'auto': 'Usar las direcciones del simulador',
  'ib': 'Primera entrada %IB', 'qb': 'Primera salida %QB', 'ip': 'IP de la CPU', 'db': 'Número de DB',
  'port': 'Dirección para el simulador',
  'plc': 'PLC', 'sim': 'Simulador',
  'st_off': 'Parado', 'st_wait': 'Buscando el PLC…', 'st_run': 'Conectado, CPU en RUN',
  'st_stop': 'Conectado, pero la CPU está en {cpu}', 'st_err': 'Sin conexión',
  'sim_none': 'Sin conectar: abre el simulador y pulsa Habilitar en PROFINET',
  'sim_on': 'Conectado ({dev})', 'sim_on2': 'Conectado',
  'addr': 'Direcciones: %IB{ib}… y %QB{qb}…',
  'start': '▶  Iniciar puente', 'stop': '■  Parar puente',
  'open_sim': 'Abrir el simulador', 'help': 'Ayuda', 'log': 'Registro', 'clear': 'Borrar',
  'adv': 'Opciones avanzadas', 'dll': 'DLL de la API (vacío = buscarla sola)', 'browse': 'Examinar…',
  'rack': 'Rack', 'slot': 'Slot', 'any_origin': 'Aceptar cualquier página web (no recomendado)',
  'found': 'Instancias de PLCSIM Advanced en marcha: {names}', 'found0': 'No hay ninguna instancia de PLCSIM Advanced en marcha. Ábrela en el panel de PLCSIM Advanced y pulsa Start.',
  'e_no_dll': 'No encuentro PLCSIM Advanced en este PC ({base}). ¿Está instalado? Si está en otra carpeta, indica la DLL en Opciones avanzadas.',
  'e_no_pythonnet': 'No se puede cargar .NET para hablar con PLCSIM Advanced: {err}',
  'e_no_instance': 'No hay ninguna instancia «{name}» en marcha en PLCSIM Advanced. Instancias abiertas: {names}. Crea la instancia con ese nombre y pulsa Start, o elige otra con Buscar.',
  'e_no_snap7': 'No se puede cargar la librería S7: {err}',
  'e_no_connect': 'No conecta con la CPU {ip}. Comprueba la IP, que la instancia esté en modo TCP/IP y que la CPU permita PUT/GET. {err}',
  'e_port_busy': 'El puerto {port} ya está ocupado. ¿Hay otro puente abierto? Ciérralo y vuelve a iniciar.',
  'e_other': 'Error: {err}', 'none': 'ninguna',
  'l_listen': 'Robot {n}: esperando al simulador en {url}', 'l_stop': 'Robot {n}: puente parado',
  'l_plc': 'Robot {n}: PLC conectado ({where})', 'l_run': 'Robot {n}: CPU en RUN', 'l_cpu': 'Robot {n}: CPU en {cpu}',
  'l_simon': 'Robot {n}: simulador conectado', 'l_simoff': 'Robot {n}: simulador desconectado',
  'l_dev': 'Robot {n}: nombre del dispositivo PROFINET «{dev}»', 'l_addr': 'Robot {n}: direcciones del simulador %IB{ib}… y %QB{qb}…',
  'l_lost': 'Robot {n}: se perdió el PLC', 'demo': 'PLC de prueba',
  'help_t': 'Cómo se usa',
  'help_b': ('1. En TIA Portal, carga el proyecto en la instancia de PLCSIM Advanced (por ejemplo PLC_robot) y pon la CPU en RUN.\n\n'
             '2. Aquí, elige «PLCSIM Advanced», escribe el nombre de la instancia (o pulsa Buscar) y pulsa «Iniciar puente».\n\n'
             '3. Pulsa «Abrir el simulador». En el robot ve a Instalación > Bus de campo > PROFINET y pulsa Habilitar. '
             'Pon allí las mismas direcciones %IB/%QB que en TIA Portal: el puente las usa solas.\n\n'
             '4. Las dos luces de este programa se ponen en verde cuando todo está conectado. El LED de la pantalla PROFINET del simulador también.\n\n'
             'Si Windows avisa de que la aplicación no es conocida: «Más información» > «Ejecutar de todas formas».\n'
             'No cierres esta ventana mientras uses el simulador con el PLC.'),
  'help_more': 'Instrucciones completas', 'close': 'Cerrar',
  'kill_exit': 'Al cerrar el puente, apagar todas las instancias de PLCSIM Advanced',
  'l_kill': 'Apagando las instancias de PLCSIM Advanced: {names}', 'l_kill0': 'No hay instancias de PLCSIM Advanced que apagar',
  'quit_q': 'El puente está en marcha. ¿Pararlo y salir?', 'yes': 'Sí', 'no': 'No',
  'mps': 'Estaciones MPS y acopladores PN/PN de la sala (puerto 8770)', 'mps_t': 'MPS',
  'mps_h': 'Las estaciones usan la instancia del robot 1, o la que tengan puesta en el simulador (pestaña PLC / PROFINET).',
  'mps_none': 'Sin conectar: en el simulador abre MPS > PLC / PROFINET y marca «Conectar con el Puente PLCSIM»',
  'mps_on': 'Conectado: {dev}', 'l_mps_listen': 'Estaciones MPS: esperando al simulador en {url}', 'l_mps_stop': 'Estaciones MPS: puente parado',
  'l_mps_plc': 'Estaciones MPS: PLC conectado ({where})', 'l_mps_run': 'Estaciones MPS: CPU en RUN', 'l_mps_cpu': 'Estaciones MPS: CPU en {cpu}',
  'l_mps_simon': 'Estaciones MPS: simulador conectado', 'l_mps_simoff': 'Estaciones MPS: simulador desconectado',
 },
 'en': {
  'title': 'PLCSIM Bridge – UR3 Simulator',
  'sub': 'Acts as the PROFINET robot in S7-PLCSIM Advanced and links it to the web simulator.',
  'lang': 'Language', 'mode': 'Connection to the PLC',
  'm_api': 'PLCSIM Advanced (recommended)', 'm_db': 'S7 PUT/GET with a DB', 'm_demo': 'Test without a PLC',
  'm_api_h': 'Writes the %I inputs and reads the %Q outputs of the instance, like the real robot.',
  'm_db_h': 'Reads and writes a non-optimized DB (UR_T2O at 0–479, UR_O2T at 480–703). The CPU must allow PUT/GET.',
  'm_demo_h': 'A test PLC inside the bridge, to check that the simulator connects.',
  'robot': 'Robot {n}', 'robot2': 'Use a second robot',
  'inst': 'PLCSIM instance', 'find': 'Search', 'auto': 'Use the addresses set in the simulator',
  'ib': 'First input %IB', 'qb': 'First output %QB', 'ip': 'CPU IP address', 'db': 'DB number',
  'port': 'Address for the simulator',
  'plc': 'PLC', 'sim': 'Simulator',
  'st_off': 'Stopped', 'st_wait': 'Looking for the PLC…', 'st_run': 'Connected, CPU in RUN',
  'st_stop': 'Connected, but the CPU is in {cpu}', 'st_err': 'Not connected',
  'sim_none': 'Not connected: open the simulator and press Enable in PROFINET',
  'sim_on': 'Connected ({dev})', 'sim_on2': 'Connected',
  'addr': 'Addresses: %IB{ib}… and %QB{qb}…',
  'start': '▶  Start bridge', 'stop': '■  Stop bridge',
  'open_sim': 'Open the simulator', 'help': 'Help', 'log': 'Log', 'clear': 'Clear',
  'adv': 'Advanced options', 'dll': 'API DLL (empty = find it automatically)', 'browse': 'Browse…',
  'rack': 'Rack', 'slot': 'Slot', 'any_origin': 'Accept any web page (not recommended)',
  'found': 'PLCSIM Advanced instances running: {names}', 'found0': 'No PLCSIM Advanced instance is running. Create it in the PLCSIM Advanced panel and press Start.',
  'e_no_dll': 'PLCSIM Advanced was not found on this PC ({base}). Is it installed? If it is in another folder, choose the DLL in Advanced options.',
  'e_no_pythonnet': 'Cannot load .NET to talk to PLCSIM Advanced: {err}',
  'e_no_instance': 'There is no instance “{name}” running in PLCSIM Advanced. Open instances: {names}. Create the instance with that name and press Start, or pick another one with Search.',
  'e_no_snap7': 'Cannot load the S7 library: {err}',
  'e_no_connect': 'Cannot connect to the CPU {ip}. Check the IP, that the instance is in TCP/IP mode and that the CPU allows PUT/GET. {err}',
  'e_port_busy': 'Port {port} is already in use. Is another bridge open? Close it and start again.',
  'e_other': 'Error: {err}', 'none': 'none',
  'l_listen': 'Robot {n}: waiting for the simulator at {url}', 'l_stop': 'Robot {n}: bridge stopped',
  'l_plc': 'Robot {n}: PLC connected ({where})', 'l_run': 'Robot {n}: CPU in RUN', 'l_cpu': 'Robot {n}: CPU in {cpu}',
  'l_simon': 'Robot {n}: simulator connected', 'l_simoff': 'Robot {n}: simulator disconnected',
  'l_dev': 'Robot {n}: PROFINET device name “{dev}”', 'l_addr': 'Robot {n}: addresses from the simulator %IB{ib}… and %QB{qb}…',
  'l_lost': 'Robot {n}: the PLC was lost', 'demo': 'test PLC',
  'help_t': 'How to use it',
  'help_b': ('1. In TIA Portal, download the project to the PLCSIM Advanced instance (for example PLC_robot) and set the CPU to RUN.\n\n'
             '2. Here, choose “PLCSIM Advanced”, type the instance name (or press Search) and press “Start bridge”.\n\n'
             '3. Press “Open the simulator”. On the robot go to Installation > Fieldbus > PROFINET and press Enable. '
             'Enter the same %IB/%QB addresses as in TIA Portal there: the bridge uses them automatically.\n\n'
             '4. Both lights in this program turn green when everything is connected. So does the LED on the simulator PROFINET screen.\n\n'
             'If Windows warns that the app is not recognized: “More info” > “Run anyway”.\n'
             'Keep this window open while you use the simulator with the PLC.'),
  'help_more': 'Full instructions', 'close': 'Close',
  'kill_exit': 'When the bridge closes, shut down every PLCSIM Advanced instance',
  'l_kill': 'Shutting down the PLCSIM Advanced instances: {names}', 'l_kill0': 'No PLCSIM Advanced instances to shut down',
  'quit_q': 'The bridge is running. Stop it and quit?', 'yes': 'Yes', 'no': 'No',
  'mps': 'MPS stations and room PN/PN couplers (port 8770)', 'mps_t': 'MPS',
  'mps_h': 'The stations use the instance of robot 1, or the one set in the simulator (PLC / PROFINET tab).',
  'mps_none': 'Not connected: in the simulator open MPS > PLC / PROFINET and tick “Connect to the PLCSIM Bridge”',
  'mps_on': 'Connected: {dev}', 'l_mps_listen': 'MPS stations: waiting for the simulator at {url}', 'l_mps_stop': 'MPS stations: bridge stopped',
  'l_mps_plc': 'MPS stations: PLC connected ({where})', 'l_mps_run': 'MPS stations: CPU in RUN', 'l_mps_cpu': 'MPS stations: CPU in {cpu}',
  'l_mps_simon': 'MPS stations: simulator connected', 'l_mps_simoff': 'MPS stations: simulator disconnected',
 },
 'eu': {
  'title': 'PLCSIM zubia – UR3 simulagailua',
  'sub': 'PROFINET robot gisa jokatzen du S7-PLCSIM Advanced-en eta web simulagailuarekin lotzen du.',
  'lang': 'Hizkuntza', 'mode': 'PLCarekiko konexioa',
  'm_api': 'PLCSIM Advanced (gomendatua)', 'm_db': 'S7 PUT/GET DB batekin', 'm_demo': 'Proba PLCrik gabe',
  'm_api_h': 'Instantziaren %I sarrerak idazten ditu eta %Q irteerak irakurtzen ditu, benetako robotak bezala.',
  'm_db_h': 'Optimizatu gabeko DB bat irakurtzen eta idazten du (UR_T2O 0–479an, UR_O2T 480–703an). PUZak PUT/GET onartu behar du.',
  'm_demo_h': 'Proba-PLC bat zubiaren barruan, simulagailua konektatzen dela egiaztatzeko.',
  'robot': '{n}. robota', 'robot2': 'Bigarren robot bat erabili',
  'inst': 'PLCSIM instantzia', 'find': 'Bilatu', 'auto': 'Simulagailuko helbideak erabili',
  'ib': 'Lehen sarrera %IB', 'qb': 'Lehen irteera %QB', 'ip': 'PUZaren IPa', 'db': 'DB zenbakia',
  'port': 'Simulagailurako helbidea',
  'plc': 'PLC', 'sim': 'Simulagailua',
  'st_off': 'Geldituta', 'st_wait': 'PLCa bilatzen…', 'st_run': 'Konektatuta, PUZa RUN moduan',
  'st_stop': 'Konektatuta, baina PUZa {cpu} moduan dago', 'st_err': 'Konexiorik gabe',
  'sim_none': 'Konektatu gabe: ireki simulagailua eta sakatu Gaitu PROFINETen',
  'sim_on': 'Konektatuta ({dev})', 'sim_on2': 'Konektatuta',
  'addr': 'Helbideak: %IB{ib}… eta %QB{qb}…',
  'start': '▶  Abiarazi zubia', 'stop': '■  Gelditu zubia',
  'open_sim': 'Ireki simulagailua', 'help': 'Laguntza', 'log': 'Erregistroa', 'clear': 'Garbitu',
  'adv': 'Aukera aurreratuak', 'dll': 'APIaren DLLa (hutsik = bakarrik bilatu)', 'browse': 'Arakatu…',
  'rack': 'Rack', 'slot': 'Slot', 'any_origin': 'Edozein web orri onartu (ez da gomendatzen)',
  'found': 'Martxan dauden PLCSIM Advanced instantziak: {names}', 'found0': 'Ez dago PLCSIM Advanced instantziarik martxan. Sortu PLCSIM Advanced panelean eta sakatu Start.',
  'e_no_dll': 'Ez dut PLCSIM Advanced aurkitu PC honetan ({base}). Instalatuta al dago? Beste karpeta batean badago, adierazi DLLa Aukera aurreratuetan.',
  'e_no_pythonnet': 'Ezin da .NET kargatu PLCSIM Advanced-ekin hitz egiteko: {err}',
  'e_no_instance': 'Ez dago «{name}» instantziarik martxan PLCSIM Advanced-en. Irekitako instantziak: {names}. Sortu izen horretako instantzia eta sakatu Start, edo aukeratu beste bat Bilatu botoiarekin.',
  'e_no_snap7': 'Ezin da S7 liburutegia kargatu: {err}',
  'e_no_connect': 'Ezin da {ip} PUZarekin konektatu. Egiaztatu IPa, instantzia TCP/IP moduan dagoela eta PUZak PUT/GET onartzen duela. {err}',
  'e_port_busy': '{port} ataka hartuta dago. Beste zubi bat irekita al dago? Itxi eta abiarazi berriro.',
  'e_other': 'Errorea: {err}', 'none': 'bat ere ez',
  'l_listen': '{n}. robota: simulagailuaren zain hemen: {url}', 'l_stop': '{n}. robota: zubia geldituta',
  'l_plc': '{n}. robota: PLCa konektatuta ({where})', 'l_run': '{n}. robota: PUZa RUN moduan', 'l_cpu': '{n}. robota: PUZa {cpu} moduan',
  'l_simon': '{n}. robota: simulagailua konektatuta', 'l_simoff': '{n}. robota: simulagailua deskonektatuta',
  'l_dev': '{n}. robota: PROFINET gailuaren izena «{dev}»', 'l_addr': '{n}. robota: simulagailuko helbideak %IB{ib}… eta %QB{qb}…',
  'l_lost': '{n}. robota: PLCa galdu da', 'demo': 'proba-PLCa',
  'help_t': 'Nola erabili',
  'help_b': ('1. TIA Portalen, kargatu proiektua PLCSIM Advanced instantzian (adibidez PLC_robot) eta jarri PUZa RUN moduan.\n\n'
             '2. Hemen, aukeratu «PLCSIM Advanced», idatzi instantziaren izena (edo sakatu Bilatu) eta sakatu «Abiarazi zubia».\n\n'
             '3. Sakatu «Ireki simulagailua». Robotean joan Instalazioa > Eremu-busa > PROFINET atalera eta sakatu Gaitu. '
             'Jarri han TIA Portaleko %IB/%QB helbide berak: zubiak bakarrik erabiltzen ditu.\n\n'
             '4. Programa honetako bi argiak berde jartzen dira dena konektatuta dagoenean. Simulagailuaren PROFINET pantailako LEDa ere bai.\n\n'
             'Windowsek aplikazioa ezezaguna dela ohartarazten badu: «Informazio gehiago» > «Exekutatu hala ere».\n'
             'Ez itxi leiho hau simulagailua PLCarekin erabiltzen duzun bitartean.'),
  'help_more': 'Argibide osoak', 'close': 'Itxi',
  'kill_exit': 'Zubia ixtean, PLCSIM Advanced-eko instantzia guztiak itzali',
  'l_kill': 'PLCSIM Advanced-eko instantziak itzaltzen: {names}', 'l_kill0': 'Ez dago PLCSIM Advanced-eko instantziarik itzaltzeko',
  'quit_q': 'Zubia martxan dago. Gelditu eta irten?', 'yes': 'Bai', 'no': 'Ez',
  'mps': 'MPS estazioak eta gelako PN/PN akoplagailuak (8770 ataka)', 'mps_t': 'MPS',
  'mps_h': 'Estazioek 1. robotaren instantzia erabiltzen dute, edo simulagailuan jarrita dutena (PLC / PROFINET fitxa).',
  'mps_none': 'Konektatu gabe: simulagailuan ireki MPS > PLC / PROFINET eta markatu «Konektatu PLCSIM zubiarekin»',
  'mps_on': 'Konektatuta: {dev}', 'l_mps_listen': 'MPS estazioak: simulagailuaren zain hemen: {url}', 'l_mps_stop': 'MPS estazioak: zubia geldituta',
  'l_mps_plc': 'MPS estazioak: PLCa konektatuta ({where})', 'l_mps_run': 'MPS estazioak: PUZa RUN moduan', 'l_mps_cpu': 'MPS estazioak: PUZa {cpu} moduan',
  'l_mps_simon': 'MPS estazioak: simulagailua konektatuta', 'l_mps_simoff': 'MPS estazioak: simulagailua deskonektatuta',
 },
}
LANGS = [('es', 'Español'), ('en', 'English'), ('eu', 'Euskara')]

COL = {'off': '#9e9e9e', 'wait': '#f4b400', 'run': '#1e9e48', 'stop': '#f4b400', 'err': '#d93025'}


def lang_default():
    try:
        import locale
        loc = (locale.getlocale()[0] or os.environ.get('LANG', '')).lower()
    except Exception:
        loc = ''
    if loc.startswith(('eu', 'basque')): return 'eu'
    if loc.startswith(('en', 'english')): return 'en'
    return 'es'


def cfg_path():
    base = os.environ.get('APPDATA') or os.path.expanduser('~')
    return os.path.join(base, 'PuentePLCSIM', 'config.json')


DEFAULTS = {'lang': None, 'mode': 'api', 'robot2': False, 'mps': False, 'dll': '', 'rack': 0, 'slot': 1, 'any_origin': False, 'kill_exit': True,
            'r': [{'inst': 'PLC_robot', 'auto': True, 'ib': 100, 'qb': 100, 'ip': '192.168.0.1', 'db': 100},
                  {'inst': 'PLC_robot2', 'auto': True, 'ib': 100, 'qb': 100, 'ip': '192.168.0.2', 'db': 100}]}


def cfg_load():
    c = json.loads(json.dumps(DEFAULTS))
    try:
        with open(cfg_path(), encoding='utf-8') as f:
            d = json.load(f)
        for k in c:
            if k == 'r' and isinstance(d.get('r'), list):
                for i, r in enumerate(d['r'][:2]):
                    if isinstance(r, dict): c['r'][i].update({k2: r[k2] for k2 in c['r'][i] if k2 in r})
            elif k in d:
                c[k] = d[k]
    except Exception:
        pass
    if c['lang'] not in TXT: c['lang'] = lang_default()
    return c


def cfg_save(c):
    try:
        os.makedirs(os.path.dirname(cfg_path()), exist_ok=True)
        with open(cfg_path(), 'w', encoding='utf-8') as f:
            json.dump(c, f, indent=1)
    except Exception:
        pass


# ------------------------------------------------------------------ hilo del puente
class Worker:
    """Bucle asyncio en un hilo aparte: los puentes no bloquean la ventana."""
    def __init__(self, q):
        self.q = q
        self.loop = asyncio.new_event_loop()
        self.th = threading.Thread(target=self._run, daemon=True); self.th.start()
        self.stops = {}

    def _run(self):
        asyncio.set_event_loop(self.loop); self.loop.run_forever()

    def start(self, i, args, fn=None):
        fn = fn or P.serve
        def go():
            stop = asyncio.Event(); self.stops[i] = stop
            async def task():
                try:
                    await fn(args, log=lambda t: self.q.put(('log', i, t)),
                                  on_change=lambda s: self.q.put(('st', i, s)), stop=stop)
                except Exception as e:
                    self.q.put(('fatal', i, e))
                finally:
                    self.q.put(('ended', i, None))
            asyncio.ensure_future(task())
        self.loop.call_soon_threadsafe(go)

    def stop(self, i):
        def go():
            s = self.stops.pop(i, None)
            if s: s.set()
        self.loop.call_soon_threadsafe(go)


# ------------------------------------------------------------------ ventana
class Led(tk.Canvas):
    def __init__(self, master, size=16):
        tk.Canvas.__init__(self, master, width=size, height=size, highlightthickness=0, bd=0,
                           bg=master.winfo_toplevel().cget('bg'))
        self.o = self.create_oval(2, 2, size - 2, size - 2, fill=COL['off'], outline='#666')
    def set(self, st):
        self.itemconfigure(self.o, fill=COL.get(st, COL['off']))


class RobotPanel:
    def __init__(self, app, parent, i):
        self.app, self.i = app, i
        c = app.cfg['r'][i]
        self.v_inst = tk.StringVar(value=c['inst']); self.v_auto = tk.BooleanVar(value=c['auto'])
        self.v_ib = tk.StringVar(value=str(c['ib'])); self.v_qb = tk.StringVar(value=str(c['qb']))
        self.v_ip = tk.StringVar(value=c['ip']); self.v_db = tk.StringVar(value=str(c['db']))
        self.st = None; self.running = False; self.last = {}

        f = self.frame = ttk.LabelFrame(parent, padding=8)
        f.columnconfigure(1, weight=1)
        # PLCSIM Advanced
        self.api = ttk.Frame(f); self.api.columnconfigure(1, weight=1)
        self.l_inst = ttk.Label(self.api); self.l_inst.grid(row=0, column=0, sticky='w', padx=(0, 8))
        self.cb_inst = ttk.Combobox(self.api, textvariable=self.v_inst, width=24)
        self.cb_inst.grid(row=0, column=1, sticky='we')
        self.b_find = ttk.Button(self.api, command=self.find); self.b_find.grid(row=0, column=2, padx=(6, 0))
        g = ttk.Frame(self.api); g.grid(row=1, column=0, columnspan=3, sticky='w', pady=(6, 0))
        self.c_auto = ttk.Checkbutton(g, variable=self.v_auto, command=self.sync); self.c_auto.pack(side='left', padx=(0, 18))
        self.l_ib = ttk.Label(g); self.l_ib.pack(side='left')
        self.e_ib = ttk.Spinbox(g, from_=0, to=65000, width=7, textvariable=self.v_ib); self.e_ib.pack(side='left', padx=(6, 18))
        self.l_qb = ttk.Label(g); self.l_qb.pack(side='left')
        self.e_qb = ttk.Spinbox(g, from_=0, to=65000, width=7, textvariable=self.v_qb); self.e_qb.pack(side='left', padx=(6, 0))
        # S7 PUT/GET
        self.dbf = ttk.Frame(f)
        self.l_ip = ttk.Label(self.dbf); self.l_ip.pack(side='left')
        self.e_ip = ttk.Entry(self.dbf, textvariable=self.v_ip, width=16); self.e_ip.pack(side='left', padx=(6, 18))
        self.l_db = ttk.Label(self.dbf); self.l_db.pack(side='left')
        self.e_db = ttk.Spinbox(self.dbf, from_=1, to=60000, width=7, textvariable=self.v_db); self.e_db.pack(side='left', padx=(6, 0))
        # estado
        s = ttk.Frame(f); s.grid(row=2, column=0, columnspan=2, sticky='we', pady=(6, 0)); s.columnconfigure(2, weight=1)
        self.l_port = ttk.Label(s, foreground='#555'); self.l_port.grid(row=3, column=0, columnspan=3, sticky='w', pady=(2, 0))
        self.led_plc = Led(s); self.led_plc.grid(row=1, column=0, pady=(4, 0))
        self.l_plc = ttk.Label(s, font=('Segoe UI', 9, 'bold')); self.l_plc.grid(row=1, column=1, sticky='w', padx=(4, 6), pady=(4, 0))
        self.t_plc = ttk.Label(s, wraplength=520, justify='left'); self.t_plc.grid(row=1, column=2, sticky='w', pady=(4, 0))
        self.led_sim = Led(s); self.led_sim.grid(row=2, column=0, pady=(2, 0))
        self.l_sim = ttk.Label(s, font=('Segoe UI', 9, 'bold')); self.l_sim.grid(row=2, column=1, sticky='w', padx=(4, 6), pady=(2, 0))
        self.t_sim = ttk.Label(s, wraplength=520, justify='left'); self.t_sim.grid(row=2, column=2, sticky='w', pady=(2, 0))
        self.t_addr = ttk.Label(s, foreground='#555'); self.t_addr.grid(row=4, column=0, columnspan=3, sticky='w')

    def tr(self, k, **kw):
        return self.app.tr(k, **kw)

    def texts(self):
        self.frame.configure(text=' ' + self.tr('robot', n=self.i + 1) + ' ')
        self.l_inst.configure(text=self.tr('inst')); self.b_find.configure(text=self.tr('find'))
        self.c_auto.configure(text=self.tr('auto'))
        self.l_ib.configure(text=self.tr('ib')); self.l_qb.configure(text=self.tr('qb'))
        self.l_ip.configure(text=self.tr('ip')); self.l_db.configure(text=self.tr('db'))
        self.l_port.configure(text='%s: ws://127.0.0.1:%d' % (self.tr('port'), BASE_PORT + self.i))
        self.l_plc.configure(text=self.tr('plc')); self.l_sim.configure(text=self.tr('sim'))
        self.show()

    def sync(self):
        mode = self.app.v_mode.get(); run = self.running
        self.api.grid_forget(); self.dbf.grid_forget()
        if mode == 'api': self.api.grid(row=0, column=0, columnspan=2, sticky='we')
        if mode == 'db': self.dbf.grid(row=0, column=0, columnspan=2, sticky='w')
        st = 'disabled' if run else 'normal'
        for w in (self.cb_inst, self.b_find, self.c_auto, self.e_ip, self.e_db):
            w.configure(state=st)
        man = 'disabled' if run or self.v_auto.get() else 'normal'
        self.e_ib.configure(state=man); self.e_qb.configure(state=man)

    def find(self):
        self.b_find.configure(state='disabled')
        dll = self.app.v_dll.get().strip() or None
        def go():
            try:
                names = P.listar_instancias(dll); self.app.q.put(('found', self.i, names))
            except Exception as e:
                self.app.q.put(('found', self.i, e))
        threading.Thread(target=go, daemon=True).start()

    def found(self, res):
        self.b_find.configure(state='normal' if not self.running else 'disabled')
        if isinstance(res, Exception):
            self.app.log(self.app.err_text(res), 'err'); return
        self.cb_inst.configure(values=res)
        if res:
            self.app.log(self.tr('found', names=', '.join(res)))
            if self.v_inst.get() not in res:
                self.v_inst.set(res[min(self.i, len(res) - 1)])
        else:
            self.app.log(self.tr('found0'), 'err')

    def args(self):
        a = P.opciones([])
        a.modo = self.app.v_mode.get(); a.puerto = BASE_PORT + self.i
        a.instancia = self.v_inst.get().strip() or 'PLC_robot'
        a.dll = self.app.v_dll.get().strip() or None
        if not self.v_auto.get():
            a.ib = int(self.v_ib.get() or 0); a.qb = int(self.v_qb.get() or 0)
        a.ip = self.v_ip.get().strip(); a.db = int(self.v_db.get() or 1)
        a.rack = int(self.app.v_rack.get() or 0); a.slot = int(self.app.v_slot.get() or 1)
        a.cualquier_origen = self.app.v_any.get()
        return a

    def save(self, c):
        try:
            c.update(inst=self.v_inst.get().strip(), auto=self.v_auto.get(), ib=int(self.v_ib.get() or 0),
                     qb=int(self.v_qb.get() or 0), ip=self.v_ip.get().strip(), db=int(self.v_db.get() or 1))
        except ValueError:
            pass

    def update(self, s):
        """Estado nuevo del puente: actualizar luces y escribir en el registro lo que cambió."""
        old = self.last or {}; self.last = s; n = self.i + 1
        if s.get('plc') != old.get('plc') or s.get('cpu') != old.get('cpu'):
            if s['plc'] == 'run': self.app.log(self.tr('l_run', n=n), 'ok')
            elif s['plc'] == 'stop' and s.get('cpu'): self.app.log(self.tr('l_cpu', n=n, cpu=s['cpu']), 'warn')
        e = s.get('err'); eo = old.get('err')
        if e is not None and (eo is None or str(e) != str(eo)):
            self.app.log(self.tr('robot', n=n) + ': ' + self.app.err_text(e), 'err')
        if s.get('clients', 0) != old.get('clients', 0):
            self.app.log(self.tr('l_simon' if s.get('clients', 0) > old.get('clients', 0) else 'l_simoff', n=n))
        if s.get('dev') and s.get('dev') != old.get('dev'):
            self.app.log(self.tr('l_dev', n=n, dev=s['dev']))
        if s.get('ib') is not None and old.get('ib') is not None and (s['ib'], s['qb']) != (old['ib'], old['qb']):
            self.app.log(self.tr('l_addr', n=n, ib=s['ib'], qb=s['qb']))
            if self.v_auto.get(): self.v_ib.set(str(s['ib'])); self.v_qb.set(str(s['qb']))
        self.show()

    def show(self):
        s = self.last if self.running else {}
        plc = s.get('plc', 'off') if self.running else 'off'
        self.led_plc.set(plc)
        if plc == 'off': t = self.tr('st_off')
        elif plc == 'err': t = self.tr('st_err') + ' – ' + self.app.err_text(s.get('err'))
        elif plc == 'stop': t = self.tr('st_stop', cpu=s.get('cpu') or 'STOP')
        else: t = self.tr('st_' + plc)
        self.t_plc.configure(text=t)
        nc = s.get('clients', 0)
        self.led_sim.set('off' if not self.running else 'run' if nc else 'wait')
        self.t_sim.configure(text=self.tr('st_off') if not self.running else
                             (self.tr('sim_on', dev=s['dev']) if s.get('dev') else self.tr('sim_on2')) if nc else self.tr('sim_none'))
        if self.running and s.get('ib') is not None:
            self.t_addr.configure(text=self.tr('addr', ib=s['ib'], qb=s['qb']))
        elif self.running and self.app.v_mode.get() == 'demo':
            self.t_addr.configure(text=self.tr('demo'))
        else:
            self.t_addr.configure(text='')


class App:
    def __init__(self, root):
        self.root = root; self.cfg = cfg_load(); self.q = queue.Queue(); self.worker = Worker(self.q)
        self.lang = self.cfg['lang']; self.running = set()
        root.minsize(700, 520)
        try:
            root.iconbitmap(default=os.path.join(getattr(sys, '_MEIPASS', os.path.dirname(os.path.abspath(__file__))), 'puente.ico'))
        except Exception:
            pass
        st = ttk.Style()
        if 'vista' in st.theme_names(): st.theme_use('vista')
        st.configure('Big.TButton', font=('Segoe UI', 11, 'bold'), padding=(14, 8))
        st.configure('H.TLabel', font=('Segoe UI', 14, 'bold'))

        self.v_mode = tk.StringVar(value=self.cfg['mode'] if self.cfg['mode'] in ('api', 'db', 'demo') else 'api')
        self.v_r2 = tk.BooleanVar(value=bool(self.cfg['robot2']))
        self.v_dll = tk.StringVar(value=self.cfg['dll']); self.v_any = tk.BooleanVar(value=bool(self.cfg['any_origin']))
        self.v_kill = tk.BooleanVar(value=bool(self.cfg.get('kill_exit', True)))
        self.v_rack = tk.StringVar(value=str(self.cfg['rack'])); self.v_slot = tk.StringVar(value=str(self.cfg['slot']))
        self.v_lang = tk.StringVar()

        m = ttk.Frame(root, padding=12); m.pack(fill='both', expand=True); m.columnconfigure(0, weight=1)
        top = ttk.Frame(m); top.grid(row=0, column=0, sticky='we'); top.columnconfigure(0, weight=1)
        self.l_title = ttk.Label(top, style='H.TLabel'); self.l_title.grid(row=0, column=0, sticky='w')
        self.l_sub = ttk.Label(top, foreground='#555'); self.l_sub.grid(row=1, column=0, sticky='w')
        lf = ttk.Frame(top); lf.grid(row=0, column=1, rowspan=2, sticky='ne')
        self.l_lang = ttk.Label(lf); self.l_lang.pack(side='left', padx=(0, 6))
        self.cb_lang = ttk.Combobox(lf, textvariable=self.v_lang, values=[n for _, n in LANGS], state='readonly', width=9)
        self.cb_lang.pack(side='left'); self.cb_lang.bind('<<ComboboxSelected>>', self.set_lang)

        self.f_mode = ttk.LabelFrame(m, padding=8); self.f_mode.grid(row=1, column=0, sticky='we', pady=(10, 0))
        self.rb = {}
        for j, k in enumerate(('api', 'db', 'demo')):
            self.rb[k] = ttk.Radiobutton(self.f_mode, value=k, variable=self.v_mode, command=self.sync)
            self.rb[k].grid(row=0, column=j, sticky='w', padx=(0, 16))
        self.l_mode_h = ttk.Label(self.f_mode, foreground='#555', wraplength=600, justify='left')
        self.l_mode_h.grid(row=1, column=0, columnspan=3, sticky='w', pady=(4, 0))

        rf = ttk.Frame(m); rf.grid(row=2, column=0, sticky='we', pady=(10, 0)); rf.columnconfigure(0, weight=1)
        self.robots = [RobotPanel(self, rf, 0), RobotPanel(self, rf, 1)]
        self.robots[0].frame.grid(row=0, column=0, sticky='we')
        self.c_r2 = ttk.Checkbutton(rf, variable=self.v_r2, command=self.sync); self.c_r2.grid(row=1, column=0, sticky='w', pady=(6, 0))
        self.rf = rf
        # estaciones MPS (Festo): otro puente en el puerto 8770
        self.v_mps = tk.BooleanVar(value=bool(self.cfg.get('mps'))); self.mps_last = {}; self.mps_run = False
        mf = ttk.Frame(rf); mf.grid(row=3, column=0, sticky='we', pady=(6, 0)); mf.columnconfigure(2, weight=1)
        self.c_mps = ttk.Checkbutton(mf, variable=self.v_mps, command=self.sync); self.c_mps.grid(row=0, column=0, columnspan=3, sticky='w')
        self.led_mps = Led(mf); self.led_mps.grid(row=1, column=0, padx=(22, 0))
        self.t_mps = ttk.Label(mf, wraplength=560, justify='left'); self.t_mps.grid(row=1, column=1, columnspan=2, sticky='w', padx=(4, 0))
        self.l_mps_h = ttk.Label(mf, foreground='#555', wraplength=600, justify='left'); self.l_mps_h.grid(row=2, column=0, columnspan=3, sticky='w', padx=(22, 0))

        # opciones avanzadas (plegadas)
        self.adv_open = False
        self.b_adv = ttk.Button(m, command=self.toggle_adv, style='Toolbutton'); self.b_adv.grid(row=3, column=0, sticky='w', pady=(6, 0))
        self.f_adv = ttk.Frame(m, padding=(16, 4, 0, 0)); self.f_adv.columnconfigure(1, weight=1)
        self.l_dll = ttk.Label(self.f_adv); self.l_dll.grid(row=0, column=0, sticky='w', padx=(0, 6))
        ttk.Entry(self.f_adv, textvariable=self.v_dll).grid(row=0, column=1, sticky='we')
        self.b_dll = ttk.Button(self.f_adv, command=self.pick_dll); self.b_dll.grid(row=0, column=2, padx=(6, 0))
        rs = ttk.Frame(self.f_adv); rs.grid(row=1, column=0, columnspan=3, sticky='w', pady=(4, 0))
        self.l_rack = ttk.Label(rs); self.l_rack.pack(side='left')
        ttk.Spinbox(rs, from_=0, to=7, width=4, textvariable=self.v_rack).pack(side='left', padx=(6, 14))
        self.l_slot = ttk.Label(rs); self.l_slot.pack(side='left')
        ttk.Spinbox(rs, from_=0, to=31, width=4, textvariable=self.v_slot).pack(side='left', padx=(6, 14))
        self.c_any = ttk.Checkbutton(self.f_adv, variable=self.v_any); self.c_any.grid(row=2, column=0, columnspan=3, sticky='w', pady=(4, 0))
        self.c_kill = ttk.Checkbutton(self.f_adv, variable=self.v_kill, command=self.save); self.c_kill.grid(row=3, column=0, columnspan=3, sticky='w', pady=(4, 0))

        bt = ttk.Frame(m); bt.grid(row=5, column=0, sticky='we', pady=(12, 0))
        self.b_start = ttk.Button(bt, style='Big.TButton', command=self.toggle); self.b_start.pack(side='left')
        self.b_sim = ttk.Button(bt, command=lambda: webbrowser.open(SIM_URL)); self.b_sim.pack(side='left', padx=(10, 0), ipady=4)
        self.b_help = ttk.Button(bt, command=self.help); self.b_help.pack(side='left', padx=(10, 0), ipady=4)

        lg = ttk.Frame(m); lg.grid(row=6, column=0, sticky='nswe', pady=(12, 0)); m.rowconfigure(6, weight=1)
        lg.columnconfigure(0, weight=1); lg.rowconfigure(1, weight=1)
        self.l_log = ttk.Label(lg, font=('Segoe UI', 9, 'bold')); self.l_log.grid(row=0, column=0, sticky='w')
        self.b_clear = ttk.Button(lg, style='Toolbutton', command=lambda: self.txt.delete('1.0', 'end')); self.b_clear.grid(row=0, column=1, sticky='e')
        self.txt = scrolledtext.ScrolledText(lg, height=6, wrap='word', font=('Consolas', 9))
        self.txt.grid(row=1, column=0, columnspan=2, sticky='nswe')
        self.txt.tag_configure('err', foreground='#c5221f'); self.txt.tag_configure('ok', foreground='#137333')
        self.txt.tag_configure('warn', foreground='#b06000')
        self.txt.bind('<Key>', lambda e: None if (e.state & 4 and e.keysym.lower() in ('c', 'a')) else 'break')

        self.v_lang.set(dict(LANGS)[self.lang]); self.texts(); self.sync()
        root.protocol('WM_DELETE_WINDOW', self.quit)
        root.after(100, self.poll)

    # --- textos
    def tr(self, k, **kw):
        t = TXT[self.lang].get(k) or TXT['es'].get(k, k)
        return t.format(**kw) if kw else t

    def err_text(self, e):
        if e is None: return ''
        if isinstance(e, P.PuenteError) and 'e_' + e.code in TXT['es']:
            kw = dict(e.kw)
            if 'names' in kw: kw['names'] = ', '.join(kw['names']) or self.tr('none')
            return self.tr('e_' + e.code, **kw)
        return self.tr('e_other', err=str(e))

    def set_lang(self, _=None):
        name = self.v_lang.get()
        self.lang = next((k for k, n in LANGS if n == name), 'es'); self.texts(); self.save()

    def texts(self):
        self.root.title(self.tr('title') + '  v' + VERSION)
        self.l_title.configure(text=self.tr('title')); self.l_sub.configure(text=self.tr('sub'))
        self.l_lang.configure(text=self.tr('lang')); self.f_mode.configure(text=' ' + self.tr('mode') + ' ')
        for k, w in self.rb.items(): w.configure(text=self.tr('m_' + k))
        self.c_r2.configure(text=self.tr('robot2')); self.c_mps.configure(text=self.tr('mps')); self.l_mps_h.configure(text=self.tr('mps_h'))
        self.b_adv.configure(text=('▾ ' if self.adv_open else '▸ ') + self.tr('adv'))
        self.l_dll.configure(text=self.tr('dll')); self.b_dll.configure(text=self.tr('browse'))
        self.l_rack.configure(text=self.tr('rack')); self.l_slot.configure(text=self.tr('slot'))
        self.c_any.configure(text=self.tr('any_origin')); self.c_kill.configure(text=self.tr('kill_exit'))
        self.b_start.configure(text=self.tr('stop' if self.running else 'start'))
        self.b_sim.configure(text=self.tr('open_sim')); self.b_help.configure(text=self.tr('help'))
        self.l_log.configure(text=self.tr('log')); self.b_clear.configure(text=self.tr('clear'))
        self.l_mode_h.configure(text=self.tr('m_%s_h' % self.v_mode.get()))
        for r in self.robots: r.texts()

    # --- estado de los controles
    def sync(self):
        run = bool(self.running)
        for w in list(self.rb.values()) + [self.c_r2, self.c_mps]: w.configure(state='disabled' if run else 'normal')
        self.mps_show()
        if self.v_r2.get(): self.robots[1].frame.grid(row=2, column=0, sticky='we', pady=(8, 0))
        else: self.robots[1].frame.grid_forget()
        self.l_mode_h.configure(text=self.tr('m_%s_h' % self.v_mode.get()))
        for r in self.robots: r.sync(); r.show()

    def toggle_adv(self):
        self.adv_open = not self.adv_open
        if self.adv_open: self.f_adv.grid(row=4, column=0, sticky='we')
        else: self.f_adv.grid_forget()
        self.texts()

    def pick_dll(self):
        p = filedialog.askopenfilename(filetypes=[('Siemens.Simatic.Simulation.Runtime.Api.x64.dll', '*.dll')],
                                       initialdir=P.API_BASE if os.path.isdir(P.API_BASE) else None)
        if p: self.v_dll.set(p)

    def save(self):
        c = self.cfg
        c.update(lang=self.lang, mode=self.v_mode.get(), robot2=self.v_r2.get(), mps=self.v_mps.get(), dll=self.v_dll.get().strip(),
                 any_origin=self.v_any.get(), kill_exit=self.v_kill.get())
        try: c.update(rack=int(self.v_rack.get()), slot=int(self.v_slot.get()))
        except ValueError: pass
        for r in self.robots: r.save(c['r'][r.i])
        cfg_save(c)

    # --- marcha / paro
    def toggle(self):
        if self.running:
            for i in list(self.running): self.worker.stop(i)
            self.b_start.configure(state='disabled')
            return
        self.save()
        n = 2 if self.v_r2.get() else 1
        try:
            args = [self.robots[i].args() for i in range(n)]
        except ValueError as e:
            self.log(self.tr('e_other', err=e), 'err'); return
        for i in range(n):
            r = self.robots[i]; r.running = True; r.last = {}
            self.running.add(i); self.worker.start(i, args[i])
            self.log(self.tr('l_listen', n=i + 1, url='ws://127.0.0.1:%d' % (BASE_PORT + i)))
        if self.v_mps.get():
            a = self.robots[0].args(); self.mps_run = True; self.mps_last = {}
            self.running.add(2); self.worker.start(2, a, P.serve_mps)
            self.log(self.tr('l_mps_listen', url='ws://127.0.0.1:%d' % a.puerto_mps))
        self.b_start.configure(text=self.tr('stop')); self.sync()

    def ended(self, i):
        if i == 2:
            self.mps_run = False; self.mps_last = {}; self.running.discard(i); self.log(self.tr('l_mps_stop'))
        else:
            r = self.robots[i]; r.running = False; r.last = {}
            self.running.discard(i); self.log(self.tr('l_stop', n=i + 1))
        if not self.running:
            self.b_start.configure(text=self.tr('start'), state='normal')
        self.sync()

    # --- registro y cola
    def log(self, t, tag=None):
        self.txt.insert('end', time.strftime('%H:%M:%S  ') + t + '\n', tag or ())
        self.txt.see('end')

    def poll(self):
        try:
            while True:
                k, i, v = self.q.get_nowait()
                if k == 'st' and i == 2: self.mps_update(v)
                elif k == 'st': self.robots[i].update(v)
                elif k == 'found': self.robots[i].found(v)
                elif k == 'fatal':
                    self.log((self.tr('mps_t') if i == 2 else self.tr('robot', n=i + 1)) + ': ' + self.err_text(v), 'err')
                    for j in list(self.running):
                        if j != i: self.worker.stop(j)
                elif k == 'ended': self.ended(i)
                elif k == 'log':
                    if v.startswith('PLC: ') and i == 2:
                        self.log(self.tr('l_mps_plc', where=v[5:]), 'ok')
                    elif v.startswith('Estación ') and i == 2:
                        self.log('MPS · ' + v)
                    elif v.startswith('PLC: '):
                        self.log(self.tr('l_plc', n=i + 1, where=v[5:]), 'ok')
                    elif v.startswith('Error con el PLC'):
                        self.log(self.tr('l_lost', n=i + 1), 'err')
        except queue.Empty:
            pass
        self.root.after(100, self.poll)

    # --- estaciones MPS
    def mps_update(self, s):
        old = self.mps_last or {}; self.mps_last = s
        if s.get('plc') != old.get('plc') or s.get('cpu') != old.get('cpu'):
            if s['plc'] == 'run': self.log(self.tr('l_mps_run'), 'ok')
            elif s['plc'] == 'stop' and s.get('cpu'): self.log(self.tr('l_mps_cpu', cpu=s['cpu']), 'warn')
        e = s.get('err'); eo = old.get('err')
        if e is not None and (eo is None or str(e) != str(eo)):
            self.log(self.tr('mps_t') + ': ' + self.err_text(e), 'err')
        if s.get('clients', 0) != old.get('clients', 0):
            self.log(self.tr('l_mps_simon' if s.get('clients', 0) > old.get('clients', 0) else 'l_mps_simoff'))
        self.mps_show()

    def mps_show(self):
        if not hasattr(self, 'led_mps'): return
        on = self.v_mps.get()
        for w in (self.led_mps, self.t_mps, self.l_mps_h):
            if on: w.grid()
            else: w.grid_remove()
        s = self.mps_last if self.mps_run else {}
        plc = s.get('plc', 'off') if self.mps_run else 'off'
        if self.mps_run and not s.get('clients'): plc = 'wait'
        self.led_mps.set(plc)
        if not self.mps_run: t = self.tr('st_off')
        elif not s.get('clients'): t = self.tr('mps_none')
        elif plc == 'err': t = self.tr('st_err') + ' – ' + self.err_text(s.get('err'))
        elif plc == 'stop': t = self.tr('st_stop', cpu=s.get('cpu') or 'STOP')
        elif plc == 'run': t = self.tr('mps_on', dev=s.get('dev') or '') + ' · ' + self.tr('st_run')
        else: t = self.tr('st_wait')
        self.t_mps.configure(text=t)

    # --- ayuda y salida
    def help(self):
        w = tk.Toplevel(self.root); w.title(self.tr('help_t')); w.transient(self.root); w.resizable(False, False)
        f = ttk.Frame(w, padding=16); f.pack(fill='both')
        ttk.Label(f, text=self.tr('help_t'), style='H.TLabel').pack(anchor='w')
        ttk.Label(f, text=self.tr('help_b'), wraplength=520, justify='left').pack(anchor='w', pady=(8, 12))
        b = ttk.Frame(f); b.pack(fill='x')
        ttk.Button(b, text=self.tr('help_more'), command=lambda: webbrowser.open(HELP_URL)).pack(side='left')
        ttk.Button(b, text=self.tr('close'), command=w.destroy).pack(side='right')
        w.grab_set()

    def shutdown_plcsim(self):
        """Al salir: apaga y da de baja las instancias de PLCSIM Advanced (si está marcada la opción)."""
        if not self.v_kill.get() or self.v_mode.get() != 'api': return
        try:
            names = P.apagar_instancias(self.v_dll.get().strip() or None, log=lambda t: self.log(t, 'warn'))
            self.log(self.tr('l_kill', names=', '.join(names)) if names else self.tr('l_kill0'))
        except Exception as e:
            self.log(self.tr('e_other', err=e), 'err')

    def bye(self):
        self.save(); self.shutdown_plcsim(); self.root.destroy()

    def quit(self):
        if not self.running:
            self.bye(); return
        w = tk.Toplevel(self.root); w.title(self.tr('title')); w.transient(self.root); w.resizable(False, False)
        f = ttk.Frame(w, padding=16); f.pack()
        ttk.Label(f, text=self.tr('quit_q')).pack(pady=(0, 12))
        b = ttk.Frame(f); b.pack()
        def yes():
            for i in list(self.running): self.worker.stop(i)
            self.save(); self.root.after(400, self.bye)
        ttk.Button(b, text=self.tr('yes'), command=yes).pack(side='left', padx=6)
        ttk.Button(b, text=self.tr('no'), command=w.destroy).pack(side='left', padx=6)
        w.grab_set()


def autotest(path):
    """Comprobación sin ventana (la usa GitHub Actions con el .exe ya compilado):
    carga .NET (pythonnet) y snap7, y hace un intercambio con el puente en modo demo."""
    import traceback
    out = []
    try:
        import clr  # noqa: F401  (arranca .NET Framework)
        from System import Array, Byte
        out.append('pythonnet OK: %d' % len(Array[Byte]([1, 2, 3])))
        import snap7
        snap7.client.Client(); out.append('snap7 OK')
        try:
            P.listar_instancias()
        except P.PuenteError as e:
            out.append('API PLCSIM: ' + e.code)  # en GitHub no está PLCSIM: tiene que ser no_dll
        import websockets

        async def go():
            a = P.opciones(['--modo', 'demo', '--puerto', '8799'])
            stop = asyncio.Event()
            task = asyncio.ensure_future(P.serve(a, log=lambda t: None, stop=stop))
            await asyncio.sleep(1)
            async with websockets.connect('ws://127.0.0.1:8799') as ws:
                await ws.send(json.dumps({'t': 'hola', 'ver': 2, 'dev': 'test', 'ib': 100, 'qb': 100}))
                b = [0] * P.LEN_T2O; b[280] = 1
                await ws.send(json.dumps({'t': 'out', 'b': b}))
                got = None
                for _ in range(20):
                    m = json.loads(await asyncio.wait_for(ws.recv(), 5))
                    if m.get('t') == 'in' and m['b'][31] == 1:
                        got = m; break
                assert got, 'el PLC de prueba no contestó'
            stop.set(); await task
        asyncio.run(go()); out.append('puente demo OK')

        async def go_mps():
            a = P.opciones(['--modo', 'demo', '--puerto-mps', '8798'])
            stop = asyncio.Event()
            task = asyncio.ensure_future(P.serve_mps(a, log=lambda t: None, stop=stop))
            await asyncio.sleep(1)
            async with websockets.connect('ws://127.0.0.1:8798') as ws:
                await ws.send(json.dumps({'t': 'hola', 'kind': 'mps', 'ver': 1, 'st': [{'id': 'M1', 'name': 'test', 'inst': '', 'ib': 0, 'qb': 0, 'ni': 2, 'nq': 2}]}))
                await ws.send(json.dumps({'t': 'out', 'st': {'M1': [0, 1]}}))
                got = None
                for _ in range(20):
                    m = json.loads(await asyncio.wait_for(ws.recv(), 5))
                    if m.get('t') == 'in' and m['st']['M1'][0] == 1:
                        got = m; break
                assert got, 'el PLC de prueba de las estaciones no contestó'
            stop.set(); await task
        asyncio.run(go_mps()); out.append('puente MPS demo OK')
        code = 0
    except BaseException:
        out.append(traceback.format_exc()); code = 1
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(out) + '\n')
    return code


def main():
    # Opciones para pruebas: --modo demo --iniciar --idioma eu ; --autotest fichero.txt
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument('--modo', choices=['api', 'db', 'demo']); p.add_argument('--iniciar', action='store_true')
    p.add_argument('--idioma', choices=list(TXT)); p.add_argument('--autotest')
    o, _ = p.parse_known_args()
    if o.autotest:
        sys.exit(autotest(o.autotest))
    if sys.platform == 'win32':
        try:
            import ctypes; ctypes.windll.shcore.SetProcessDpiAwareness(1)  # letra nítida en pantallas con escala
        except Exception:
            pass
    root = tk.Tk(); app = App(root)
    if o.idioma: app.v_lang.set(dict(LANGS)[o.idioma]); app.set_lang()
    if o.modo: app.v_mode.set(o.modo); app.sync()
    if o.iniciar: root.after(200, app.toggle)
    root.mainloop()


if __name__ == '__main__':
    main()
