#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Puente de mirada: versión con ventana de puente_mirada.py para el aula.

Se distribuye como PuenteMirada.exe (PyInstaller, ver .github/workflows/puente-mirada-exe.yml),
así que no hace falta instalar Python. La ventana está en castellano, inglés y euskera.

  python puente_mirada_gui.py          (para probarla con Python)
"""
import argparse, asyncio, json, os, queue, sys, threading, time, webbrowser
import tkinter as tk
from tkinter import ttk, scrolledtext, filedialog

import puente_mirada as P

VERSION = '2.1'
SIM_URL = 'https://asiersoto-wq.github.io/simulador-ur3/'
HELP_URL = 'https://github.com/asiersoto-wq/simulador-ur3/blob/main/robot/README.md'
LANGS = [('es', 'Castellano'), ('en', 'English'), ('eu', 'Euskara')]
PINZAS = ['', 'robotiq', 'tool_out[0]', 'tool_out[1]'] + ['digital_out[%d]' % i for i in range(8)]
COL = {'off': '#9aa0a6', 'wait': '#f9ab00', 'ok': '#1e8e3e', 'err': '#d93025'}

TXT = {
 'es': {
  'title': 'Puente de mirada – UR3', 'sub': 'Deja que el control por mirada del simulador mueva el UR3 real (o URSim).',
  'lang': 'Idioma', 'robot': 'Robot', 'ip': 'IP del robot', 'mine': 'IP de este ordenador: {ip}',
  'vmax': 'Velocidad máxima (mm/s)', 'pinza': 'Pinza', 'nopinza': 'Sin pinza', 'robotiq': 'Robotiq (URCap)',
  'how': 'Programa del robot', 'h_send': 'Lo envía el puente (robot en modo Remoto)',
  'h_manual': 'Lo arranco yo en el robot con un nodo Script (modo Local)',
  'save': 'Guardar mirada.script…', 'saved': 'Guardado: {f}. Cópialo al robot con un USB y cárgalo en un nodo Script (Archivo).', 'saved_ip': 'El robot se conectará a este ordenador en {ip}:50010. Si cambia la IP del ordenador, vuelve a guardarlo.',
  'e_noip': 'No encuentro la IP de este ordenador en la red del robot {ip}. Conecta el cable del robot y comprueba su IP (o escribe la IP del ordenador en Opciones avanzadas) antes de guardar mirada.script.',
  'start': '▶  Iniciar puente', 'stop': '■  Parar puente', 'open_sim': 'Abrir el simulador', 'help': 'Ayuda',
  'log': 'Registro', 'clear': 'Borrar', 'sim': 'Simulador', 'rob': 'Robot',
  'st_off': 'Parado', 'sim_none': 'Sin conectar: en el simulador abre «Mirada» y elige Robot: UR3 real',
  'sim_on': 'Conectado', 'rob_wait': 'Conectado al robot; esperando a que arranque su programa',
  'rob_wait_m': 'Conectado al robot: pulsa Play en el robot (programa con mirada.script)',
  'rob_wait_c': 'Esperando a que el programa del robot se conecte', 'rob_wait_cm': 'Esperando: pulsa Play en el robot (programa con mirada.script)',
  'rob_conn': 'Conectando con el robot {ip} (puerto 30004)…', 'rob_noconn': 'No se puede conectar con el robot {ip}: comprueba la IP, el cable y que el robot esté encendido ({err})',
  'rob_on': 'Conectado: el robot obedece a la mirada', 'rob_err': 'No se puede enviar el programa: {err}',
  'adv': 'Opciones avanzadas', 'pc': 'IP de este ordenador (vacío = detectarla)', 'wmax': 'Giro máximo (°/s)',
  'conn': 'Conexión', 'c_robot': 'El robot se conecta a este ordenador (puerto 50010)', 'c_rtde': 'Este ordenador se conecta al robot (RTDE, puerto 30004)',
  'acel': 'Aceleración (mm/s²)', 'any': 'Aceptar cualquier página web (no recomendado)',
  'e_port': 'El puerto {port} ya está ocupado. ¿Hay otro puente abierto? Ciérralo y vuelve a iniciar.',
  'e_ip': 'Escribe la IP del robot, por ejemplo 192.168.0.2.', 'e_other': 'Error: {err}',
  'help_t': 'Cómo se usa',
  'help_b': ('Seguridad: siempre tiene que haber una persona junto al robot con la parada de emergencia a mano. '
             'El puente limita la velocidad y el robot se para si deja de recibir órdenes.\n\n'
             '1. Conecta este ordenador a la red del robot y escribe la IP del robot.\n\n'
             '2. Elige cómo se arranca el programa del robot:\n'
             '   · Lo envía el puente: en el robot activa Ajustes > Sistema > Control remoto y pon el modo Remoto.\n'
             '   · Con un nodo Script (modo Local): con el cable del robot ya conectado pulsa «Guardar mirada.script…» (lleva dentro la IP de este ordenador), cópialo al robot con un USB, crea un programa con un nodo Script (Archivo) que lo cargue y pulsa Play después de iniciar el puente.\n\n'
             '   · Pinza Robotiq: elige «Robotiq (URCap)»; el programa usa rq_open/rq_close del URCap de Robotiq, así que solo funciona con el nodo Script.\n\n'
             '3. Pulsa «Iniciar puente» y después «Abrir el simulador». En el simulador: «Mirada» > Robot: UR3 real o URSim.\n\n'
             '4. Las dos luces se ponen en verde cuando todo está conectado. Calibra la mirada y pulsa «Empezar a mover».\n\n'
             'Si Windows avisa de que la aplicación no es conocida: «Más información» > «Ejecutar de todas formas». '
             'Si el cortafuegos pregunta, permite el acceso en redes privadas: el robot se conecta a este ordenador. Si la red no deja entrar al robot, en Opciones avanzadas elige que este ordenador se conecte al robot (RTDE).'),
  'help_more': 'Instrucciones completas', 'close': 'Cerrar',
  'quit_q': 'El puente está en marcha. ¿Pararlo y salir?', 'yes': 'Sí', 'no': 'No',
 },
 'en': {
  'title': 'Gaze bridge – UR3', 'sub': 'Lets the simulator gaze control move the real UR3 (or URSim).',
  'lang': 'Language', 'robot': 'Robot', 'ip': 'Robot IP', 'mine': 'This computer\'s IP: {ip}',
  'vmax': 'Maximum speed (mm/s)', 'pinza': 'Gripper', 'nopinza': 'No gripper', 'robotiq': 'Robotiq (URCap)',
  'how': 'Robot program', 'h_send': 'The bridge sends it (robot in Remote mode)',
  'h_manual': 'I start it on the robot with a Script node (Local mode)',
  'save': 'Save mirada.script…', 'saved': 'Saved: {f}. Copy it to the robot with a USB stick and load it in a Script node (File).', 'saved_ip': 'The robot will connect to this computer at {ip}:50010. If the computer IP changes, save it again.',
  'e_noip': 'Cannot find this computer\'s IP on the network of robot {ip}. Plug in the robot cable and check its IP (or type the computer IP in Advanced options) before saving mirada.script.',
  'start': '▶  Start bridge', 'stop': '■  Stop bridge', 'open_sim': 'Open the simulator', 'help': 'Help',
  'log': 'Log', 'clear': 'Clear', 'sim': 'Simulator', 'rob': 'Robot',
  'st_off': 'Stopped', 'sim_none': 'Not connected: in the simulator open «Gaze» and choose Robot: real UR3',
  'sim_on': 'Connected', 'rob_wait': 'Connected to the robot; waiting for its program to start',
  'rob_wait_m': 'Connected to the robot: press Play on the robot (program with mirada.script)',
  'rob_wait_c': 'Waiting for the robot program to connect', 'rob_wait_cm': 'Waiting: press Play on the robot (program with mirada.script)',
  'rob_conn': 'Connecting to the robot {ip} (port 30004)…', 'rob_noconn': 'Cannot connect to the robot {ip}: check the IP, the cable and that the robot is on ({err})',
  'rob_on': 'Connected: the robot follows the gaze', 'rob_err': 'Cannot send the program: {err}',
  'adv': 'Advanced options', 'pc': 'This computer\'s IP (empty = detect)', 'wmax': 'Maximum rotation (°/s)',
  'conn': 'Connection', 'c_robot': 'The robot connects to this computer (port 50010)', 'c_rtde': 'This computer connects to the robot (RTDE, port 30004)',
  'acel': 'Acceleration (mm/s²)', 'any': 'Accept any web page (not recommended)',
  'e_port': 'Port {port} is already in use. Is another bridge open? Close it and start again.',
  'e_ip': 'Type the robot IP, for example 192.168.0.2.', 'e_other': 'Error: {err}',
  'help_t': 'How to use it',
  'help_b': ('Safety: there must always be a person next to the robot with the emergency stop at hand. '
             'The bridge limits the speed and the robot stops if it stops receiving commands.\n\n'
             '1. Connect this computer to the robot network and type the robot IP.\n\n'
             '2. Choose how the robot program starts:\n'
             '   · The bridge sends it: on the robot enable Settings > System > Remote Control and switch to Remote mode.\n'
             '   · With a Script node (Local mode): with the robot cable plugged in press «Save mirada.script…» (it contains this computer\'s IP), copy it to the robot with a USB stick, create a program with a Script node (File) that loads it and press Play after starting the bridge.\n\n'
             '   · Robotiq gripper: choose «Robotiq (URCap)»; the program uses rq_open/rq_close from the Robotiq URCap, so it only works with the Script node.\n\n'
             '3. Press «Start bridge» and then «Open the simulator». In the simulator: «Gaze» > Robot: real UR3 or URSim.\n\n'
             '4. Both lights turn green when everything is connected. Calibrate the gaze and press «Start moving».\n\n'
             'If Windows warns that the app is not recognised: «More info» > «Run anyway». '
             'If the firewall asks, allow access on private networks: the robot connects to this computer. If the network does not let the robot in, choose in Advanced options that this computer connects to the robot (RTDE).'),
  'help_more': 'Full instructions', 'close': 'Close',
  'quit_q': 'The bridge is running. Stop it and exit?', 'yes': 'Yes', 'no': 'No',
 },
 'eu': {
  'title': 'Begirada-zubia – UR3', 'sub': 'Simulagailuaren begirada bidezko kontrolak benetako UR3a (edo URSim) mugi dezan.',
  'lang': 'Hizkuntza', 'robot': 'Robota', 'ip': 'Robotaren IPa', 'mine': 'Ordenagailu honen IPa: {ip}',
  'vmax': 'Abiadura maximoa (mm/s)', 'pinza': 'Atzaparra', 'nopinza': 'Atzaparrik gabe', 'robotiq': 'Robotiq (URCap)',
  'how': 'Robotaren programa', 'h_send': 'Zubiak bidaltzen du (robota urruneko moduan)',
  'h_manual': 'Nik abiarazten dut robotean Script nodo batekin (tokiko modua)',
  'save': 'Gorde mirada.script…', 'saved': 'Gordeta: {f}. Kopiatu robotera USB batekin eta kargatu Script nodo batean (Fitxategia).', 'saved_ip': 'Robota ordenagailu honetara konektatuko da, {ip}:50010 helbidean. Ordenagailuaren IPa aldatzen bada, gorde berriro.',
  'e_noip': 'Ez dut aurkitzen ordenagailu honen IPa {ip} robotaren sarean. Konektatu robotaren kablea eta egiaztatu bere IPa (edo idatzi ordenagailuaren IPa Aukera aurreratuetan) mirada.script gorde aurretik.',
  'start': '▶  Abiarazi zubia', 'stop': '■  Gelditu zubia', 'open_sim': 'Ireki simulagailua', 'help': 'Laguntza',
  'log': 'Erregistroa', 'clear': 'Ezabatu', 'sim': 'Simulagailua', 'rob': 'Robota',
  'st_off': 'Geldituta', 'sim_none': 'Konektatu gabe: simulagailuan ireki «Begirada» eta aukeratu Robota: benetako UR3a',
  'sim_on': 'Konektatuta', 'rob_wait': 'Robotera konektatuta; bere programa abiarazi arte zain',
  'rob_wait_m': 'Robotera konektatuta: sakatu Play robotean (mirada.script duen programa)',
  'rob_wait_c': 'Robotaren programa konektatu arte zain', 'rob_wait_cm': 'Zain: sakatu Play robotean (mirada.script duen programa)',
  'rob_conn': '{ip} robotera konektatzen (30004 ataka)…', 'rob_noconn': 'Ezin da {ip} robotera konektatu: egiaztatu IPa, kablea eta robota piztuta dagoela ({err})',
  'rob_on': 'Konektatuta: robotak begirada jarraitzen du', 'rob_err': 'Ezin da programa bidali: {err}',
  'adv': 'Aukera aurreratuak', 'pc': 'Ordenagailu honen IPa (hutsik = detektatu)', 'wmax': 'Biraketa maximoa (°/s)',
  'conn': 'Konexioa', 'c_robot': 'Robota ordenagailu honetara konektatzen da (50010 ataka)', 'c_rtde': 'Ordenagailu hau robotera konektatzen da (RTDE, 30004 ataka)',
  'acel': 'Azelerazioa (mm/s²)', 'any': 'Onartu edozein web orri (ez da gomendatzen)',
  'e_port': '{port} ataka okupatuta dago. Beste zubi bat irekita al dago? Itxi eta abiarazi berriro.',
  'e_ip': 'Idatzi robotaren IPa, adibidez 192.168.0.2.', 'e_other': 'Errorea: {err}',
  'help_t': 'Nola erabili',
  'help_b': ('Segurtasuna: beti egon behar du pertsona batek robotaren ondoan larrialdi-geldialdia eskura duela. '
             'Zubiak abiadura mugatzen du eta robota gelditu egiten da aginduak jasotzeari uzten badio.\n\n'
             '1. Konektatu ordenagailu hau robotaren sarera eta idatzi robotaren IPa.\n\n'
             '2. Aukeratu nola abiarazten den robotaren programa:\n'
             '   · Zubiak bidaltzen du: robotean aktibatu Ezarpenak > Sistema > Urruneko kontrola eta jarri urruneko modua.\n'
             '   · Script nodo batekin (tokiko modua): robotaren kablea konektatuta dagoela sakatu «Gorde mirada.script…» (ordenagailu honen IPa darama), kopiatu robotera USB batekin, sortu programa bat hura kargatzen duen Script nodo batekin (Fitxategia) eta sakatu Play zubia abiarazi ondoren.\n\n'
             '   · Robotiq atzaparra: aukeratu «Robotiq (URCap)»; programak Robotiq URCaparen rq_open/rq_close erabiltzen ditu, beraz Script nodoarekin bakarrik dabil.\n\n'
             '3. Sakatu «Abiarazi zubia» eta gero «Ireki simulagailua». Simulagailuan: «Begirada» > Robota: benetako UR3a edo URSim.\n\n'
             '4. Bi argiak berde jartzen dira dena konektatuta dagoenean. Kalibratu begirada eta sakatu «Hasi mugitzen».\n\n'
             'Windowsek aplikazioa ezezaguna dela abisatzen badu: «Informazio gehiago» > «Exekutatu hala ere». '
             'Suebakiak galdetzen badu, baimendu sare pribatuetan: robota ordenagailu honetara konektatzen da. Sareak robota sartzen uzten ez badu, Aukera aurreratuetan aukeratu ordenagailu hau robotera konektatzea (RTDE).'),
  'help_more': 'Argibide osoak', 'close': 'Itxi',
  'quit_q': 'Zubia martxan dago. Gelditu eta irten?', 'yes': 'Bai', 'no': 'Ez',
 },
}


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
    return os.path.join(os.environ.get('APPDATA') or os.path.expanduser('~'), 'PuenteMirada', 'config.json')


DEFAULTS = {'lang': None, 'conn': 'robot', 'ip': '192.168.0.2', 'vmax': 70, 'pinza': '', 'send': False, 'pc': '', 'wmax': 20, 'acel': 500, 'any': False}


def cfg_load():
    c = dict(DEFAULTS)
    try:
        with open(cfg_path(), encoding='utf-8') as f:
            d = json.load(f)
        c.update({k: d[k] for k in c if k in d})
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


class Worker:
    """Bucle asyncio en un hilo aparte: el puente no bloquea la ventana."""
    def __init__(self, q):
        self.q, self.stop_ev = q, None
        self.loop = asyncio.new_event_loop()
        threading.Thread(target=lambda: (asyncio.set_event_loop(self.loop), self.loop.run_forever()), daemon=True).start()

    def start(self, a):
        def go():
            self.stop_ev = asyncio.Event()
            async def task():
                try:
                    await P.serve(a, log=lambda t: self.q.put(('log', t)), on_change=lambda s: self.q.put(('st', s)), stop=self.stop_ev)
                except Exception as e:
                    self.q.put(('fatal', e))
                finally:
                    self.q.put(('ended', None))
            asyncio.ensure_future(task())
        self.loop.call_soon_threadsafe(go)

    def stop(self):
        self.loop.call_soon_threadsafe(lambda: self.stop_ev and self.stop_ev.set())


class Led(tk.Canvas):
    def __init__(self, master, size=16):
        tk.Canvas.__init__(self, master, width=size, height=size, highlightthickness=0, bd=0, bg=master.winfo_toplevel().cget('bg'))
        self.o = self.create_oval(2, 2, size - 2, size - 2, fill=COL['off'], outline='#666')

    def set(self, st):
        self.itemconfigure(self.o, fill=COL.get(st, COL['off']))


class App:
    def __init__(self, root):
        self.root, self.cfg, self.q = root, cfg_load(), queue.Queue()
        self.worker = Worker(self.q)
        self.lang, self.running, self.st = self.cfg['lang'], False, {}
        root.minsize(640, 560)
        try:
            root.iconbitmap(default=os.path.join(getattr(sys, '_MEIPASS', os.path.dirname(os.path.abspath(__file__))), 'mirada.ico'))
        except Exception:
            pass
        s = ttk.Style()
        if 'vista' in s.theme_names(): s.theme_use('vista')
        s.configure('Big.TButton', font=('Segoe UI', 11, 'bold'), padding=(14, 8))
        s.configure('H.TLabel', font=('Segoe UI', 14, 'bold'))
        c = self.cfg
        self.v_ip = tk.StringVar(value=c['ip']); self.v_vmax = tk.StringVar(value=str(c['vmax']))
        self.v_pinza = tk.StringVar(); self.v_send = tk.BooleanVar(value=bool(c['send'])); self.v_conn = tk.StringVar(value=c['conn'])
        self.v_pc = tk.StringVar(value=c['pc']); self.v_wmax = tk.StringVar(value=str(c['wmax']))
        self.v_acel = tk.StringVar(value=str(c['acel'])); self.v_any = tk.BooleanVar(value=bool(c['any'])); self.v_lang = tk.StringVar()

        m = ttk.Frame(root, padding=12); m.pack(fill='both', expand=True); m.columnconfigure(0, weight=1)
        top = ttk.Frame(m); top.grid(row=0, column=0, sticky='we'); top.columnconfigure(0, weight=1)
        self.l_title = ttk.Label(top, style='H.TLabel'); self.l_title.grid(row=0, column=0, sticky='w')
        self.l_sub = ttk.Label(top, foreground='#555'); self.l_sub.grid(row=1, column=0, sticky='w')
        lf = ttk.Frame(top); lf.grid(row=0, column=1, rowspan=2, sticky='ne')
        self.l_lang = ttk.Label(lf); self.l_lang.pack(side='left', padx=(0, 6))
        self.cb_lang = ttk.Combobox(lf, textvariable=self.v_lang, values=[n for _, n in LANGS], state='readonly', width=9)
        self.cb_lang.pack(side='left'); self.cb_lang.bind('<<ComboboxSelected>>', self.set_lang)

        self.f_rob = ttk.LabelFrame(m, padding=8); self.f_rob.grid(row=1, column=0, sticky='we', pady=(10, 0)); self.f_rob.columnconfigure(1, weight=1)
        self.l_ip = ttk.Label(self.f_rob); self.l_ip.grid(row=0, column=0, sticky='w', padx=(0, 8))
        self.e_ip = ttk.Entry(self.f_rob, textvariable=self.v_ip, width=18); self.e_ip.grid(row=0, column=1, sticky='w')
        self.l_mine = ttk.Label(self.f_rob, foreground='#555'); self.l_mine.grid(row=0, column=2, sticky='e')
        self.l_vmax = ttk.Label(self.f_rob); self.l_vmax.grid(row=1, column=0, sticky='w', pady=(6, 0))
        self.s_vmax = ttk.Spinbox(self.f_rob, from_=10, to=250, increment=10, width=8, textvariable=self.v_vmax); self.s_vmax.grid(row=1, column=1, sticky='w', pady=(6, 0))
        self.l_pinza = ttk.Label(self.f_rob); self.l_pinza.grid(row=2, column=0, sticky='w', pady=(6, 0))
        self.cb_pinza = ttk.Combobox(self.f_rob, textvariable=self.v_pinza, state='readonly', width=16); self.cb_pinza.grid(row=2, column=1, sticky='w', pady=(6, 0))
        self.f_how = ttk.LabelFrame(m, padding=8); self.f_how.grid(row=2, column=0, sticky='we', pady=(10, 0)); self.f_how.columnconfigure(0, weight=1)
        self.r_send = ttk.Radiobutton(self.f_how, variable=self.v_send, value=True); self.r_send.grid(row=0, column=0, sticky='w')
        self.r_man = ttk.Radiobutton(self.f_how, variable=self.v_send, value=False); self.r_man.grid(row=1, column=0, sticky='w')
        self.b_save = ttk.Button(self.f_how, command=self.save_script); self.b_save.grid(row=1, column=1, sticky='e')

        self.adv_open = False
        self.b_adv = ttk.Button(m, command=self.toggle_adv, style='Toolbutton'); self.b_adv.grid(row=3, column=0, sticky='w', pady=(6, 0))
        self.f_adv = ttk.Frame(m, padding=(16, 4, 0, 0)); self.f_adv.columnconfigure(1, weight=1)
        self.l_conn = ttk.Label(self.f_adv); self.l_conn.grid(row=0, column=0, sticky='nw', padx=(0, 6))
        cf = ttk.Frame(self.f_adv); cf.grid(row=0, column=1, sticky='w')
        self.r_crob = ttk.Radiobutton(cf, variable=self.v_conn, value='robot', command=self.show_ip); self.r_crob.pack(anchor='w')
        self.r_crtde = ttk.Radiobutton(cf, variable=self.v_conn, value='rtde', command=self.show_ip); self.r_crtde.pack(anchor='w')
        self.l_pc = ttk.Label(self.f_adv); self.l_pc.grid(row=5, column=0, sticky='w', padx=(0, 6), pady=(4, 0))
        self.e_pc = ttk.Entry(self.f_adv, textvariable=self.v_pc, width=18); self.e_pc.grid(row=5, column=1, sticky='w', pady=(4, 0))
        self.l_wmax = ttk.Label(self.f_adv); self.l_wmax.grid(row=1, column=0, sticky='w', pady=(4, 0))
        ttk.Spinbox(self.f_adv, from_=2, to=57, increment=2, width=8, textvariable=self.v_wmax).grid(row=1, column=1, sticky='w', pady=(4, 0))
        self.l_acel = ttk.Label(self.f_adv); self.l_acel.grid(row=2, column=0, sticky='w', pady=(4, 0))
        ttk.Spinbox(self.f_adv, from_=100, to=2000, increment=100, width=8, textvariable=self.v_acel).grid(row=2, column=1, sticky='w', pady=(4, 0))
        self.c_any = ttk.Checkbutton(self.f_adv, variable=self.v_any); self.c_any.grid(row=3, column=0, columnspan=2, sticky='w', pady=(4, 0))

        sf = ttk.Frame(m); sf.grid(row=5, column=0, sticky='we', pady=(10, 0)); sf.columnconfigure(2, weight=1)
        self.led_sim = Led(sf); self.led_sim.grid(row=0, column=0)
        self.l_sim = ttk.Label(sf, font=('Segoe UI', 9, 'bold')); self.l_sim.grid(row=0, column=1, sticky='w', padx=(4, 8))
        self.t_sim = ttk.Label(sf, wraplength=480, justify='left'); self.t_sim.grid(row=0, column=2, sticky='w')
        self.led_rob = Led(sf); self.led_rob.grid(row=1, column=0, pady=(4, 0))
        self.l_rob = ttk.Label(sf, font=('Segoe UI', 9, 'bold')); self.l_rob.grid(row=1, column=1, sticky='w', padx=(4, 8), pady=(4, 0))
        self.t_rob = ttk.Label(sf, wraplength=480, justify='left'); self.t_rob.grid(row=1, column=2, sticky='w', pady=(4, 0))

        bt = ttk.Frame(m); bt.grid(row=6, column=0, sticky='we', pady=(12, 0))
        self.b_start = ttk.Button(bt, style='Big.TButton', command=self.toggle); self.b_start.pack(side='left')
        self.b_sim = ttk.Button(bt, command=lambda: webbrowser.open(SIM_URL)); self.b_sim.pack(side='left', padx=(10, 0), ipady=4)
        self.b_help = ttk.Button(bt, command=self.help); self.b_help.pack(side='left', padx=(10, 0), ipady=4)

        lg = ttk.Frame(m); lg.grid(row=7, column=0, sticky='nswe', pady=(12, 0)); m.rowconfigure(7, weight=1)
        lg.columnconfigure(0, weight=1); lg.rowconfigure(1, weight=1)
        self.l_log = ttk.Label(lg, font=('Segoe UI', 9, 'bold')); self.l_log.grid(row=0, column=0, sticky='w')
        self.b_clear = ttk.Button(lg, style='Toolbutton', command=lambda: self.txt.delete('1.0', 'end')); self.b_clear.grid(row=0, column=1, sticky='e')
        self.txt = scrolledtext.ScrolledText(lg, height=6, wrap='word', font=('Consolas', 9))
        self.txt.grid(row=1, column=0, columnspan=2, sticky='nswe')
        self.txt.tag_configure('err', foreground='#c5221f'); self.txt.tag_configure('ok', foreground='#137333')
        self.txt.bind('<Key>', lambda e: None if (e.state & 4 and e.keysym.lower() in ('c', 'a')) else 'break')

        self.v_lang.set(dict(LANGS)[self.lang]); self.texts(); self.show()
        self.v_ip.trace_add('write', lambda *_: self.show_ip()); self.v_pc.trace_add('write', lambda *_: self.show_ip())
        root.protocol('WM_DELETE_WINDOW', self.quit)
        root.after(100, self.poll)

    def tr(self, k, **kw):
        t = TXT[self.lang].get(k) or TXT['es'][k]
        return t.format(**kw) if kw else t

    def set_lang(self, _=None):
        self.lang = {n: c for c, n in LANGS}[self.v_lang.get()]; self.texts(); self.show(); self.save()

    def texts(self):
        tr = self.tr
        self.root.title(tr('title') + '  v' + VERSION)
        for w, k in ((self.l_title, 'title'), (self.l_sub, 'sub'), (self.l_lang, 'lang'), (self.l_ip, 'ip'), (self.l_vmax, 'vmax'),
                     (self.l_pinza, 'pinza'), (self.r_send, 'h_send'), (self.r_man, 'h_manual'), (self.b_save, 'save'),
                     (self.l_conn, 'conn'), (self.r_crob, 'c_robot'), (self.r_crtde, 'c_rtde'), (self.l_pc, 'pc'), (self.l_wmax, 'wmax'), (self.l_acel, 'acel'), (self.c_any, 'any'), (self.b_sim, 'open_sim'),
                     (self.b_help, 'help'), (self.l_log, 'log'), (self.b_clear, 'clear'), (self.l_sim, 'sim'), (self.l_rob, 'rob')):
            w.configure(text=tr(k))
        self.f_rob.configure(text=tr('robot')); self.f_how.configure(text=tr('how'))
        self.b_adv.configure(text=('▾ ' if self.adv_open else '▸ ') + tr('adv'))
        self.pinza_vals = vals = [tr('nopinza'), tr('robotiq')] + PINZAS[2:]
        self.cb_pinza.configure(values=vals); self.v_pinza.set(vals[PINZAS.index(self.cfg['pinza']) if self.cfg['pinza'] in PINZAS else 0])
        self.show_ip()

    def show_ip(self):
        ip = self.v_ip.get().strip()
        if self.v_conn.get() == 'rtde':
            self.l_mine.configure(text='')
        else:
            self.l_mine.configure(text=self.tr('mine', ip=(self.v_pc.get().strip() or P.ip_hacia(ip)) if ip else '—'))

    def toggle_adv(self):
        self.adv_open = not self.adv_open
        if self.adv_open: self.f_adv.grid(row=4, column=0, sticky='we')
        else: self.f_adv.grid_remove()
        self.texts()

    def num(self, v, d):
        try:
            return float(v.get().replace(',', '.'))
        except ValueError:
            return d

    def save(self):
        p = self.v_pinza.get(); vals = getattr(self, 'pinza_vals', [])
        p = PINZAS[vals.index(p)] if p in vals else ''
        self.cfg.update({'lang': self.lang, 'conn': self.v_conn.get() if self.v_conn.get() in ('robot', 'rtde') else 'robot',
                         'ip': self.v_ip.get().strip(), 'vmax': self.num(self.v_vmax, 70), 'pinza': p,
                         'send': bool(self.v_send.get()), 'pc': self.v_pc.get().strip(), 'wmax': self.num(self.v_wmax, 20),
                         'acel': self.num(self.v_acel, 500), 'any': bool(self.v_any.get())})
        cfg_save(self.cfg)

    def args(self, script_path=''):
        self.save(); c = self.cfg
        l = ['--robot', c['ip'], '--vmax', str(c['vmax'] / 1000), '--wmax', str(c['wmax'] * 3.14159265 / 180), '--acel', str(c['acel'] / 1000),
             '--guardar-script', script_path]
        if c['pinza']: l += ['--pinza', c['pinza']]
        if c['pc']: l += ['--ip-pc', c['pc']]
        l += ['--conexion', c['conn']]
        if c['send']: l.append('--enviar')
        if c['any']: l.append('--cualquier-origen')
        return P.args(l)

    def save_script(self):
        if not self.v_ip.get().strip():
            self.log(self.tr('e_ip'), 'err'); return
        try:
            a = self.args()
        except SystemExit:
            self.log(self.tr('e_ip'), 'err'); return
        ip = a.ip_pc or P.ip_hacia(a.robot)
        if a.conexion == 'robot' and ip.startswith('127.') and not a.robot.startswith('127.'):
            self.log(self.tr('e_noip', ip=a.robot), 'err'); return
        f = filedialog.asksaveasfilename(defaultextension='.script', initialfile='mirada.script', filetypes=[('URScript', '*.script')])
        if not f: return
        try:
            with open(f, 'w', encoding='utf-8') as h:
                h.write(P.script_archivo(a))
            self.log(self.tr('saved', f=f) + (' ' + self.tr('saved_ip', ip=ip) if a.conexion == 'robot' else ''), 'ok')
        except Exception as e:
            self.log(self.tr('e_other', err=e), 'err')

    def toggle(self):
        if self.running:
            self.worker.stop(); self.b_start.configure(state='disabled'); return
        if not self.v_ip.get().strip():
            self.log(self.tr('e_ip'), 'err'); return
        try:
            a = self.args()
        except SystemExit:
            self.log(self.tr('e_ip'), 'err'); return
        self.running = True; self.st = {}; self.worker.start(a); self.show()

    def show(self):
        tr, s = self.tr, self.st
        self.b_start.configure(text=tr('stop' if self.running else 'start'), state='normal')
        for w in (self.e_ip, self.s_vmax, self.r_send, self.r_man, self.r_crob, self.r_crtde, self.e_pc):
            w.configure(state='disabled' if self.running else 'normal')
        self.cb_pinza.configure(state='disabled' if self.running else 'readonly')
        if not self.running:
            self.led_sim.set('off'); self.led_rob.set('off'); self.t_sim.configure(text=tr('st_off')); self.t_rob.configure(text=tr('st_off')); return
        self.led_sim.set('ok' if s.get('web') else 'wait'); self.t_sim.configure(text=tr('sim_on') if s.get('web') else tr('sim_none'))
        if s.get('robot'):
            self.led_rob.set('ok'); self.t_rob.configure(text=tr('rob_on'))
        elif not s.get('rtde'):
            err = s.get('rtde_err')
            self.led_rob.set('err' if err else 'wait')
            self.t_rob.configure(text=tr('rob_noconn', ip=self.cfg['ip'], err=err) if err else tr('rob_conn', ip=self.cfg['ip']))
        elif s.get('err') and self.cfg['send']:
            self.led_rob.set('err'); self.t_rob.configure(text=tr('rob_err', err=s['err']))
        else:
            k = ('rob_wait' if self.cfg['send'] else 'rob_wait_m') if self.cfg['conn'] == 'rtde' else ('rob_wait_c' if self.cfg['send'] else 'rob_wait_cm')
            self.led_rob.set('wait'); self.t_rob.configure(text=tr(k))

    def log(self, t, tag=None):
        self.txt.insert('end', time.strftime('%H:%M:%S  ') + t + '\n', tag or ())
        self.txt.see('end')

    def poll(self):
        try:
            while True:
                k, v = self.q.get_nowait()
                if k == 'st':
                    old = self.st; self.st = v
                    if v != old: self.show()
                elif k == 'log':
                    self.log(v, 'ok' if v.startswith(('Conectado al robot', 'Robot conectado', 'Programa del robot en marcha', 'Simulador conectado', 'Programa enviado')) else 'err' if v.startswith('No se puede') else None)
                elif k == 'fatal':
                    code = getattr(v, 'code', '')
                    self.log(self.tr('e_port', port=v.kw.get('port')) if code == 'port_busy' else self.tr('e_other', err=v), 'err')
                elif k == 'ended':
                    self.running = False; self.show()
        except queue.Empty:
            pass
        self.root.after(100, self.poll)

    def help(self):
        w = tk.Toplevel(self.root); w.title(self.tr('help_t')); w.transient(self.root); w.resizable(False, False)
        f = ttk.Frame(w, padding=16); f.pack(fill='both')
        ttk.Label(f, text=self.tr('help_t'), style='H.TLabel').pack(anchor='w')
        ttk.Label(f, text=self.tr('help_b'), wraplength=540, justify='left').pack(anchor='w', pady=(8, 12))
        b = ttk.Frame(f); b.pack(fill='x')
        ttk.Button(b, text=self.tr('help_more'), command=lambda: webbrowser.open(HELP_URL)).pack(side='left')
        ttk.Button(b, text=self.tr('close'), command=w.destroy).pack(side='right')
        w.grab_set()

    def quit(self):
        if not self.running:
            self.save(); self.root.destroy(); return
        w = tk.Toplevel(self.root); w.title(self.tr('title')); w.transient(self.root); w.resizable(False, False)
        f = ttk.Frame(w, padding=16); f.pack()
        ttk.Label(f, text=self.tr('quit_q')).pack(pady=(0, 12))
        b = ttk.Frame(f); b.pack()
        def yes():
            self.worker.stop(); self.save(); self.root.after(400, self.root.destroy)
        ttk.Button(b, text=self.tr('yes'), command=yes).pack(side='left', padx=6)
        ttk.Button(b, text=self.tr('no'), command=w.destroy).pack(side='left', padx=6)
        w.grab_set()


def autotest(path):
    """Comprobación sin ventana (la usa GitHub Actions con el .exe ya compilado): un robot de prueba con servidor
    RTDE hace de robot con mirada.script en marcha y un cliente WebSocket hace de simulador."""
    import traceback
    import rtde_mirada as R
    out = []
    try:
        import websockets

        async def go():
            rob = R.RobotFalso()
            srv = await asyncio.start_server(rob.atender, '127.0.0.1', 30097)
            a = P.args(['--robot', '127.0.0.1', '--conexion', 'rtde', '--puerto-rtde', '30097', '--puerto', '8797', '--pinza', 'tool_out[0]', '--guardar-script', ''])
            stop = asyncio.Event(); estados = []
            task = asyncio.ensure_future(P.serve(a, log=lambda t: None, on_change=estados.append, stop=stop))
            await asyncio.sleep(1.5)
            assert rob.conexiones == 1, 'el puente no se conecta al robot por RTDE'
            assert rob.reg.get('input_int_register_24', 0) > 10, 'no sube el latido'
            assert rob.reg.get('input_double_register_24') == 0, 'velocidad inicial distinta de 0'
            assert rob.reg.get('input_int_register_26') == 1, 'código de la salida de la pinza'
            async with websockets.connect('ws://127.0.0.1:8797') as ws:
                m = json.loads(await asyncio.wait_for(ws.recv(), 3))
                assert m['t'] == 'estado' and m['robot'], 'el simulador no ve el programa del robot'
                await ws.send(json.dumps({'t': 'vel', 'v': [1.0, 0, 0, 0, 0, 0]}))
                await ws.send(json.dumps({'t': 'pinza', 'cerrar': True}))
                await asyncio.sleep(0.1)
                vx = rob.reg['input_double_register_24']
                assert abs(vx - 0.07) < 1e-6, 'no se limita la velocidad: %r' % vx
                assert rob.reg['input_int_register_25'] == 1, 'no llega la orden de la pinza'
                await asyncio.sleep(0.5)
                assert rob.reg['input_double_register_24'] == 0, 'el watchdog no para'
                for _ in range(10):
                    m = json.loads(await asyncio.wait_for(ws.recv(), 3))
                    if m.get('q'): break
                assert m.get('q') and abs(m['q'][1] + 1.5) < 1e-9, 'no llegan las articulaciones'
            stop.set(); await task
            assert rob.reg['input_int_register_24'] == -1, 'al parar, el puente no avisa al robot'
            assert any(e.get('robot') for e in estados)
            srv.close()
        async def clasico():
            a = P.args(['--robot', '127.0.0.1', '--puerto', '8798', '--puerto-robot', '50097', '--pinza', 'robotiq', '--guardar-script', ''])
            stop = asyncio.Event(); estados = []
            task = asyncio.ensure_future(P.serve(a, log=lambda t: None, on_change=estados.append, stop=stop))
            await asyncio.sleep(1)
            r, w = await asyncio.open_connection('127.0.0.1', 50097)

            async def ciclo():
                w.write(b'Q[0.1, -1.5, 1.5, -1.5, -1.5, 0.2]\n'); await w.drain()
                return (await asyncio.wait_for(r.readline(), 3)).decode().strip()
            assert (await ciclo()).startswith('(0.00000'), 'velocidad inicial distinta de 0'
            async with websockets.connect('ws://127.0.0.1:8798') as ws:
                m = json.loads(await asyncio.wait_for(ws.recv(), 3))
                assert m['t'] == 'estado' and m['robot'], 'el simulador no ve al robot'
                await ws.send(json.dumps({'t': 'vel', 'v': [1.0, 0, 0, 0, 0, 0]}))
                await ws.send(json.dumps({'t': 'pinza', 'cerrar': True}))
                await asyncio.sleep(0.05)
                line = await ciclo()
                vals = line.strip('()').split(',')
                assert abs(float(vals[0]) - 0.07) < 1e-6, 'no se limita la velocidad: ' + line
                assert vals[6] == '1', 'no llega la orden de la pinza: ' + line
                await asyncio.sleep(0.4)
                line = await ciclo()
                assert float(line.strip('()').split(',')[0]) == 0, 'el watchdog no para: ' + line
                for _ in range(10):
                    m = json.loads(await asyncio.wait_for(ws.recv(), 3))
                    if m.get('q'): break
                assert m.get('q') and abs(m['q'][0] - 0.1) < 1e-9, 'no llegan las articulaciones'
            w.close(); stop.set(); await task
            assert any(e.get('robot') for e in estados)
        asyncio.run(go()); out.append('puente de mirada OK, conexión RTDE (robot de prueba, tope de velocidad, watchdog, pinza, articulaciones)')
        asyncio.run(clasico()); out.append('puente de mirada OK, el robot se conecta al PC (tope de velocidad, watchdog, pinza, articulaciones)')
        txt = P.script_archivo(P.args(['--robot', '127.0.0.1', '--conexion', 'rtde']))
        assert 'control_mirada()' in txt and 'socket_open' not in txt and 'read_input_integer_register(24)' in txt and 'rq_' not in txt
        txt = P.script_archivo(P.args(['--robot', '127.0.0.1', '--ip-pc', '10.1.2.3', '--pinza', 'robotiq']))
        assert 'socket_open("10.1.2.3", 50010' in txt and 'rq_close()' in txt and 'rq_activate_and_wait()' in txt
        txt = P.script_archivo(P.args(['--robot', '127.0.0.1', '--ip-pc', '10.1.2.3', '--pinza', 'digital_out[2]']))
        assert 'set_standard_digital_out(2, pinza > 0.5)' in txt and 'rq_' not in txt
        out.append('mirada.script OK (dos conexiones, Robotiq y salida digital)')
        code = 0
    except BaseException:
        out.append(traceback.format_exc()); code = 1
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(out) + '\n')
    return code


def main():
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument('--idioma', choices=list(TXT)); p.add_argument('--autotest'); p.add_argument('--iniciar', action='store_true')
    o, _ = p.parse_known_args()
    if o.autotest:
        sys.exit(autotest(o.autotest))
    if sys.platform == 'win32':
        try:
            import ctypes; ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass
    root = tk.Tk(); app = App(root)
    if o.idioma: app.v_lang.set(dict(LANGS)[o.idioma]); app.set_lang()
    if o.iniciar: app.toggle()
    root.mainloop()


if __name__ == '__main__':
    main()
