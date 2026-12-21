# -*- coding: utf-8 -*-
"""
Simular en PLCSIM Advanced — todo con un clic (TIA Portal V19 + PLCSIM Advanced V6)

  1. Abre el proyecto de TIA Portal (o se engancha al TIA Portal donde ya está abierto).
  2. Si el proyecto es de un S7-1200, lo convierte antes a S7-1500 (copia «_1500»).
  3. Deja la protección lista para simular (simulación al compilar, sin control de acceso) y compila.
  4. Crea y enciende la instancia de PLCSIM Advanced (Softbus).
  5. Carga el programa en la instancia y la pone en RUN.
  6. Arranca el puente (estaciones MPS, puerto 8770).
  7. Abre el Simulador Grafcet en el ejercicio elegido, conectado al PLC.
Al pulsar «Parar» o cerrar la ventana: para el puente y apaga la instancia de PLCSIM Advanced.

Usa los módulos que van en la misma carpeta: convertir_1200_a_1500.py y puente_plcsim.py.
"""
import asyncio
import json
import os
import sys
import tempfile
import threading
import time
import traceback
import webbrowser

# junto al .exe (compilado) o junto a este .py
AQUI = os.path.dirname(sys.executable if getattr(sys, 'frozen', False) else os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import convertir_1200_a_1500 as CV  # noqa: E402

VERSION = '2.2'
EJERCICIOS = [('garaje', '1 · Puerta de garaje'), ('vaiven', '2 · Vaivén (husillo)'), ('cilindros', '3 · Dos cilindros'),
              ('caucho', '4 · Mezcladora de caucho'), ('pintza', '5 · Pinza de ruedas'),
              ('libre', 'Simulación libre 2D'), ('libre3d', 'Simulación libre 3D')]
CFG = os.path.join(os.environ.get('APPDATA') or os.path.expanduser('~'), 'SimularPLCSIM', 'config.json')


def cfg_load():
    c = {'proyecto': '', 'ejercicio': 'garaje', 'instancia': 'PLC_SIM', 'html': os.path.join(AQUI, 'Simulador Grafcet.html'),
         'convertir': True, 'cpu': '1511', 'ver_tia': True}
    try:
        with open(CFG, encoding='utf-8') as f:
            c.update(json.load(f))
    except Exception:
        pass
    return c


def cfg_save(c):
    try:
        os.makedirs(os.path.dirname(CFG), exist_ok=True)
        with open(CFG, 'w', encoding='utf-8') as f:
            json.dump(c, f, ensure_ascii=False, indent=1)
    except Exception:
        pass


def enum_or(a, b):
    try:
        return a | b
    except Exception:
        import System
        return System.Enum.ToObject(a.GetType(), int(System.Convert.ToInt32(a)) | int(System.Convert.ToInt32(b)))


def enum_names(v):
    import System
    return list(System.Enum.GetNames(v.GetType()))


def enum_set(obj, attr, pref, log, quien):
    """Pone en obj.attr el valor del enum cuyo nombre contenga el primero de 'pref' que exista."""
    import System
    cur = getattr(obj, attr)
    nombres = enum_names(cur)
    # primero el nombre exacto (para no elegir «NonTrusted» cuando se busca «Trusted»), luego el que empiece igual
    for p in pref:
        for n in sorted(nombres, key=lambda n: (n.lower() != p.lower(), not n.lower().startswith(p.lower()))):
            if p.lower() in n.lower() and not (n.lower().startswith('non') and not p.lower().startswith('non')):
                setattr(obj, attr, System.Enum.Parse(cur.GetType(), n))
                log('    %s: %s' % (quien, n)); return True
    log('    %s: dejo %s (opciones: %s)' % (quien, cur, ', '.join(nombres)))
    return False


class Lanzador:
    def __init__(self, log, paso):
        self.log = log; self.paso = paso
        self.SE = None; self.tia = None; self.tia_propio = False; self.proyecto = None
        self.api = None; self.inst = None; self.nombre_inst = None
        self.ver_tia = True; self.op = None; self._dest = None; self._legitimar = None; self.tia_ui = False
        self.loop = None; self.stop_evt = None; self.hilo_puente = None

    # ---------------------------------------------------------------- TIA Portal
    def abrir_tia(self, ruta, ui=False):
        SE = self.SE = CV.cargar_openness(self.log)
        from System.IO import FileInfo
        ruta_n = os.path.normcase(os.path.abspath(ruta))
        try:
            for p in SE.TiaPortal.GetProcesses():
                try:
                    pp = p.ProjectPath
                    if pp is not None and os.path.normcase(str(pp.FullName)) == ruta_n:
                        self.log('El proyecto ya está abierto en TIA Portal: me engancho a esa ventana (acepta el permiso).')
                        self.tia = p.Attach(); self.tia_propio = False; self.tia_ui = True
                        self.proyecto = next(iter(self.tia.Projects))
                        return
                except Exception:
                    pass
        except Exception:
            pass
        self.log('Abriendo TIA Portal%s …' % (' con el proyecto' if ui else ' sin ventana'))
        try:
            modo = SE.TiaPortalMode.WithUserInterface if ui else SE.TiaPortalMode.WithoutUserInterface
            self.tia = SE.TiaPortal(modo); self.tia_propio = True; self.tia_ui = ui
        except Exception as e:
            if 'Siemens TIA Openness' in str(e):
                raise CV.GrupoOpennessError(CV.TXT_GRUPO)
            raise
        try:
            self.proyecto = self.tia.Projects.Open(FileInfo(ruta))
        except Exception as e:
            try:
                self.proyecto = self.tia.Projects.OpenWithUpgrade(FileInfo(ruta))
            except Exception:
                raise CV.ConversionError('No se pudo abrir el proyecto (¿está abierto en otro TIA Portal?): %s' % CV.mensaje(e))

    def cerrar_tia(self, dejar_abierto=False):
        if dejar_abierto and self.tia_ui:
            # TIA Portal con ventana: se queda abierto para seguir mirando el programa; solo suelto la conexión
            self.tia = None; self.proyecto = None; return
        try:
            if self.tia_propio and self.proyecto is not None: self.proyecto.Close()
        except Exception: pass
        try:
            if self.tia is not None: self.tia.Dispose()
        except Exception: pass
        self.tia = None; self.proyecto = None

    def cpu_1500(self):
        plcs = CV.plcs_del_proyecto(self.SE, self.proyecto)
        no1200 = [p for p in plcs if not CV.es_1200(p[1])]
        no1200.sort(key=lambda p: 0 if str(p[0].Name) == CV.NUEVO_NOMBRE else 1)
        return plcs, (no1200[0] if no1200 else None)

    def preparar_proyecto(self, ruta, convertir, cpu):
        self.paso('tia', 'run')
        if not os.path.isfile(ruta):
            import re
            d = os.path.dirname(ruta); orig_d = re.sub(r'_1500(_\d+)?$', '', d)
            orig = os.path.join(orig_d, os.path.basename(ruta))
            if orig_d != d and os.path.isfile(orig):
                self.log('La copia convertida ya no existe: vuelvo al proyecto original ' + orig)
                ruta = orig
            else:
                raise CV.ConversionError('No encuentro el proyecto: %s' % ruta)
        self.abrir_tia(ruta)
        plcs, c15 = self.cpu_1500()
        self.log('CPUs: ' + (', '.join('%s (%s)' % (it.Name, CV.orden_de(it).replace('OrderNumber:', '')) for _, it, _ in plcs) or 'ninguna'))
        if c15 is None:
            if not any(CV.es_1200(p[1]) for p in plcs):
                raise CV.ConversionError('El proyecto no tiene ninguna CPU.')
            if not convertir:
                raise CV.ConversionError('El proyecto es de un S7-1200: marca «Convertir a S7-1500» o conviértelo antes.')
            if not self.tia_propio:
                raise CV.ConversionError('El proyecto es de un S7-1200 y está abierto en TIA Portal: ciérralo para poder convertirlo.')
            self.cerrar_tia(dejar_abierto=False); self.paso('tia', 'ok')
            self.paso('conv', 'run')
            nueva, avisos, errores = CV.convertir(ruta, cpu, False, self.log)
            self.paso('conv', 'warn' if (avisos or errores) else 'ok')
            ruta = nueva
            self.paso('tia', 'run'); self.abrir_tia(ruta)
            plcs, c15 = self.cpu_1500()
            if c15 is None:
                raise CV.ConversionError('Después de convertir no encuentro la CPU S7-1500.')
        else:
            self.paso('conv', 'skip')
        dev, item, sw = c15
        self.log('CPU para simular: %s (%s)' % (item.Name, CV.orden_de(item).replace('OrderNumber:', '')))
        avisos = []
        CV.configurar_proyecto(self.proyecto, self.log, avisos)
        CV.quitar_protecciones(item, self.log, avisos)
        CV.configurar_acceso(item, self.log, avisos)
        for a in avisos: self.log('  ⚠ ' + a)
        self.log('Compilando …')
        for obj, que in ((item, 'hardware'), (sw, 'programa')):
            r = CV.compilar(self.SE, obj, self.log, que)
            if not r: continue
            for linea in r[1]: self.log(linea)
            if r[0].ErrorCount:
                errs = [x.strip() for x in r[1] if 'ERROR' in x and len(x.split(']', 1)[-1].strip()) > 30]
                carpeta = os.path.dirname(os.path.abspath(ruta))
                if ('not defined' in ' '.join(r[1]).lower() or 'no definid' in ' '.join(r[1]).lower()) and '_1500' in os.path.basename(carpeta):
                    raise CV.ConversionError('Faltan bloques en el programa convertido:\n\n%s\n\nSuele pasar con los DB de los temporizadores '
                                             '(TON, TOF…) de proyectos convertidos con una versión anterior de este programa. Cierra TIA Portal, '
                                             'borra la carpeta\n%s\ny vuelve a pulsar Iniciar: se convertirá de nuevo desde el proyecto del S7-1200.'
                                             % ('\n'.join(errs[:6]), carpeta))
                if any('confidential' in x.lower() or 'confidencial' in x.lower() for x in r[1]):
                    raise CV.ConversionError('La CPU sigue pidiendo la contraseña de los datos confidenciales de la configuración '
                                             'y no se pudo quitar desde el programa (mira el registro).\n\nEn TIA Portal: CPU > Protection & Security > '
                                             '«Protection of confidential PLC configuration data» > desmarcar la protección (o poner una contraseña), '
                                             'guardar y volver a pulsar Iniciar.')
                raise CV.ConversionError('Hay errores de compilación (%s):\n\n%s\n\nCorrígelos en TIA Portal y vuelve a pulsar Iniciar.'
                                         % (que, '\n'.join(errs[:6]) or 'mira el registro'))
        try: self.proyecto.Save()
        except Exception: pass
        try: self.eventos = CV.eventos_hw(dev, self.log)
        except Exception as e:
            self.eventos = []; self.log('  (no pude leer las alarmas de proceso: %s)' % CV.mensaje(e))
        self.paso('tia', 'ok')
        return ruta, item

    # ---------------------------------------------------------------- PLCSIM Advanced
    def arrancar_plcsim(self, nombre):
        self.paso('sim', 'run')
        import puente_plcsim as P
        self.api = P.cargar_api(None)
        from Siemens.Simatic.Simulation.Runtime import ECommunicationInterface
        nombres = [str(x.Name) for x in self.api.RegisteredInstanceInfo]
        if nombre in nombres:
            self.log('PLCSIM Advanced: la instancia «%s» ya existe, la uso.' % nombre)
            self.inst = self.api.CreateInterface(nombre)
        else:
            self.log('PLCSIM Advanced: creando la instancia «%s» …' % nombre)
            self.inst = self.api.RegisterInstance(nombre)
        self.nombre_inst = nombre
        if str(self.inst.OperatingState) == 'Off':
            try:
                self.log('  comunicación: %s' % self.inst.CommunicationInterface)
                if 'softbus' not in str(self.inst.CommunicationInterface).lower():
                    self.inst.CommunicationInterface = ECommunicationInterface.Softbus
            except Exception as e:
                self.log('  (no pude poner Softbus: %s)' % CV.mensaje(e))
            self.log('  encendiendo …')
            try: self.inst.PowerOn(60000)
            except TypeError: self.inst.PowerOn()
        for _ in range(60):
            if str(self.inst.OperatingState) not in ('Off', 'Booting', 'Unknown'): break
            time.sleep(0.5)
        self.log('  estado: %s' % self.inst.OperatingState)
        self.paso('sim', 'ok')

    def ip_del_proyecto(self, item):
        """(ip, máscara) de la interfaz PROFINET de la CPU en el proyecto."""
        cls = CV.clase_openness('NetworkInterface')
        pila = list(item.DeviceItems)
        while pila:
            it = CV.real(pila.pop(0))
            ni = CV.servicio(it, cls) if cls is not None else None
            if ni is not None:
                for nodo in ni.Nodes:
                    try:
                        ip = str(nodo.GetAttribute('Address')); mask = str(nodo.GetAttribute('SubnetMask'))
                        if ip and ip != '0.0.0.0': return ip, mask or '255.255.255.0'
                    except Exception:
                        pass
            pila.extend(it.DeviceItems)
        return '192.168.0.1', '255.255.255.0'

    def poner_ip(self, item):
        """Una instancia recién creada no tiene dirección IP: le pongo la del proyecto para que TIA Portal la encuentre."""
        ip, mask = self.ip_del_proyecto(item)
        try:
            from Siemens.Simatic.Simulation.Runtime import SIPSuite4
            self.inst.SetIPSuite(0, SIPSuite4(ip, mask, '0.0.0.0'), True)
            self.log('  instancia: IP %s / %s' % (ip, mask))
        except Exception as e:
            self.log('  (no pude poner la IP %s en la instancia: %s)' % (ip, CV.mensaje(e)))

    def cargar(self, item):
        self.paso('carga', 'run')
        self.poner_ip(item)
        from Siemens.Engineering.Download import DownloadProvider, DownloadOptions, DownloadConfigurationDelegate
        dp = CV.servicio(item, DownloadProvider)
        if dp is None:
            raise CV.ConversionError('Esta CPU no admite la carga desde Openness.')
        cfg = dp.Configuration
        modo = cfg.Modes.Find('PN/IE') or next(iter(cfg.Modes), None)
        pci = None
        if modo is not None:
            try: pci = modo.PcInterfaces.Find('PLCSIM', 1)
            except Exception: pci = None
            if pci is None:
                pci = next((x for x in modo.PcInterfaces if 'plcsim' in str(x.Name).lower()), None)
        if pci is None:
            todos = ['%s/%s' % (m.Name, x.Name) for m in cfg.Modes for x in m.PcInterfaces]
            raise CV.ConversionError('No encuentro la interfaz «PLCSIM» para cargar. Interfaces: ' + ', '.join(todos))
        tgt = next((t for t in pci.TargetInterfaces if 'x1' in str(t.Name).lower()), None) or next(iter(pci.TargetInterfaces), None)
        if tgt is None:
            raise CV.ConversionError('La interfaz PLCSIM no ofrece ningún destino: ¿está encendida la instancia?')
        self._dest = (str(modo.Name), str(pci.Name), str(tgt.Name))
        self.log('Cargando por %s / %s / %s …' % (modo.Name, pci.Name, tgt.Name))
        log = self.log

        def responder(c):
            c = CV.real(c); tn = c.GetType().Name
            try:
                if hasattr(c, 'CurrentSelection'):
                    pref = {'StopModules': ['StopAll', 'Stop'], 'StartModules': ['StartModule', 'Start'],
                            'TlsVerificationConfiguration': ['Trusted'],
                            'OverwriteSystemData': ['Overwrite'], 'ConsistentBlocksDownload': ['Consistent'],
                            'DataBlockReinitialization': ['Reinitialize', 'StopPlc']}.get(
                        tn, ['Overwrite', 'Consistent', 'StopAll', 'StartModule', 'Download', 'Continue', 'Accept', 'Apply'])
                    enum_set(c, 'CurrentSelection', pref, log, tn)
                elif hasattr(c, 'Checked'):
                    c.Checked = True; log('    %s: marcado' % tn)
                else:
                    log('    %s: %s' % (tn, getattr(c, 'Message', '')))
            except Exception as e:
                log('    %s: %s' % (tn, CV.mensaje(e)))
        # Certificado del PLC: desde el firmware 2.9 TIA Portal pregunta si se confía en él antes de conectar
        # (ConnectionConfiguration.OnlineLegitimation → TlsVerificationConfiguration). La instancia es nuestra: Trusted.
        def legitimar(*args):
            def tratar(o, prof=0):
                if o is None or prof > 3: return
                o = CV.real(o)
                if hasattr(o, 'CurrentSelection'):
                    responder(o); return
                try:
                    for x in o: tratar(x, prof + 1)
                except TypeError:
                    pass
            for a in args:
                try: tratar(a)
                except Exception as e: log('    (certificado: %s)' % CV.mensaje(e))
        self._legitimar = legitimar
        try:
            cfg.OnlineLegitimation += legitimar
            self.log('  (aceptaré el certificado de la instancia si TIA Portal lo pide)')
        except Exception as e:
            self.log('  (esta versión de Openness no avisa del certificado: %s)' % CV.mensaje(e))
        opts = enum_or(DownloadOptions.Hardware, DownloadOptions.Software)
        res = None
        for intento in range(3):
            try:
                res = dp.Download(tgt, DownloadConfigurationDelegate(responder), DownloadConfigurationDelegate(responder), opts)
                break
            except Exception as e:
                if intento == 2 or 'connect' not in str(e).lower():
                    raise CV.ConversionError('No se pudo conectar con la instancia para cargar (%s).\n\nComprueba en el '
                                             'Control Panel de PLCSIM Advanced que «Online Access» está en «PLCSIM» (no TCP/IP) '
                                             'y vuelve a pulsar Iniciar.' % CV.mensaje(e)[:300])
                self.log('  no conecta todavía, reintento en 5 s …'); time.sleep(5)
        self.log('  carga: %s · %d errores · %d avisos' % (res.State, res.ErrorCount, res.WarningCount))
        if res.ErrorCount:
            for m in res.Messages:
                self.log('    ' + str(m.Message))
            raise CV.ConversionError('La carga ha fallado.')
        try:
            if 'run' not in str(self.inst.OperatingState).lower():
                self.log('  poniendo la CPU en RUN …')
                try: self.inst.Run(60000)
                except TypeError: self.inst.Run()
        except Exception as e:
            self.log('  (no pude poner RUN: %s)' % CV.mensaje(e))
        self.log('  estado: %s' % self.inst.OperatingState)
        self.paso('carga', 'ok')

    def mostrar_tia(self, ruta, item):
        """Al final: abre TIA Portal CON ventana solo con el proyecto del S7-1500 y lo pone online."""
        self.paso('online', 'run')
        nombre = str(item.Name)
        if not self.tia_ui:
            self.cerrar_tia()  # el TIA Portal sin ventana usado para preparar y cargar
            self.abrir_tia(ruta, ui=True)
            item = next((it for d, it, s in CV.plcs_del_proyecto(self.SE, self.proyecto) if str(it.Name) == nombre), None)
            if item is None:
                self.log('  (no encuentro la CPU «%s» en TIA Portal)' % nombre); self.paso('online', 'warn'); return
        self.online(item)

    def online(self, item):
        """Pone TIA Portal online con la instancia y abre el Main [OB1], para ver el programa funcionando."""
        if not self.ver_tia or self.tia is None or self._dest is None:
            return
        self.paso('online', 'run')
        from Siemens.Engineering.Online import OnlineProvider
        op = CV.servicio(item, OnlineProvider)
        if op is None:
            self.log('  (esta CPU no admite ir online desde Openness)'); self.paso('online', 'warn'); return
        cfg = op.Configuration
        modo = cfg.Modes.Find(self._dest[0])
        pci = None
        try: pci = modo.PcInterfaces.Find(self._dest[1], 1)
        except Exception: pass
        pci = pci or next((x for x in modo.PcInterfaces if str(x.Name) == self._dest[1]), None)
        tgt = next((t for t in pci.TargetInterfaces if str(t.Name) == self._dest[2]), None) if pci is not None else None
        if tgt is None:
            self.log('  (no encuentro la interfaz para ir online)'); self.paso('online', 'warn'); return
        try:
            cfg.ApplyConfiguration(tgt)
        except Exception as e:
            self.log('  (configuración online: %s)' % CV.mensaje(e))
        if self._legitimar is not None:
            try: cfg.OnlineLegitimation += self._legitimar
            except Exception: pass
        try:
            op.GoOnline(); self.op = op
            self.log('TIA Portal: online con «%s»' % self.nombre_inst)
        except Exception as e:
            self.log('  (no se pudo ir online: %s). Hazlo en TIA Portal con «Establecer conexión online».' % CV.mensaje(e))
            self.paso('online', 'warn'); return
        try:
            sw = next((s for d, it, s in CV.plcs_del_proyecto(self.SE, self.proyecto) if str(it.Name) == str(item.Name)), None)

            def bloques(g):
                for b in g.Blocks: yield CV.real(b)
                for sg in g.Groups: yield from bloques(sg)
            ob1 = next((b for b in bloques(sw.BlockGroup) if b.GetType().Name == 'OB' and int(b.Number) == 1), None)
            if ob1 is not None:
                ob1.ShowInEditor()
                self.log('TIA Portal: abierto «%s». Pulsa las gafas (Activar/desactivar observación) para ver el programa en vivo.' % ob1.Name)
        except Exception as e:
            self.log('  (no pude abrir el OB1: %s)' % CV.mensaje(e))
        self.paso('online', 'ok')

    # ---------------------------------------------------------------- puente y simulador
    def arrancar_puente(self, nombre):
        self.paso('puente', 'run')
        import puente_plcsim as P
        a = P.opciones(['--modo', 'api', '--solo-mps', '--instancia', nombre])
        a.eventos = getattr(self, 'eventos', None) or []  # alarmas de proceso (OB40) que el puente debe disparar
        listo = threading.Event(); err = []

        def hilo():
            self.loop = asyncio.new_event_loop(); asyncio.set_event_loop(self.loop)
            self.stop_evt = asyncio.Event()
            self.loop.call_later(1.0, listo.set)
            try:
                self.loop.run_until_complete(P.serve_mps(a, log=lambda t: self.log('  puente: ' + t), stop=self.stop_evt))
            except Exception as e:
                err.append(e); listo.set()
        self.hilo_puente = threading.Thread(target=hilo, daemon=True); self.hilo_puente.start()
        listo.wait(5)
        if err:
            raise CV.ConversionError('No se pudo arrancar el puente: %s (¿está abierto PuentePLCSIM.exe? ciérralo)' % err[0])
        self.paso('puente', 'ok')

    def abrir_simulador(self, html, ejercicio, nombre):
        self.paso('web', 'run')
        if not os.path.isfile(html):
            raise CV.ConversionError('No encuentro el simulador: %s' % html)
        url = 'file:///' + os.path.abspath(html).replace('\\', '/').replace(' ', '%20') + '#%s?plc=%s' % (ejercicio, nombre)
        # Windows pierde el «#…» al abrir un archivo: se abre una página puente que redirige
        tmp = os.path.join(tempfile.gettempdir(), 'abrir_simulador_grafcet.html')
        with open(tmp, 'w', encoding='utf-8') as f:
            f.write('<!DOCTYPE html><meta charset="utf-8"><title>Simulador Grafcet</title>'
                    '<script>location.replace(%s)</script><a href=%s>Abrir el simulador</a>' % (json.dumps(url), json.dumps(url)))
        webbrowser.open('file:///' + tmp.replace('\\', '/'))
        self.log('Simulador abierto: ' + url)
        self.paso('web', 'ok')

    # ---------------------------------------------------------------- parar
    def parar(self):
        if self.loop is not None and self.stop_evt is not None:
            try: self.loop.call_soon_threadsafe(self.stop_evt.set)
            except Exception: pass
        if self.hilo_puente is not None:
            self.hilo_puente.join(3)
        self.loop = None; self.stop_evt = None; self.hilo_puente = None
        if self.inst is not None:
            self.log('Apagando la instancia «%s» de PLCSIM Advanced …' % self.nombre_inst)
            try:
                try: self.inst.PowerOff(60000)
                except TypeError: self.inst.PowerOff()
            except Exception as e:
                self.log('  (%s)' % CV.mensaje(e))
            try: self.inst.UnregisterInstance()
            except Exception: pass
            self.inst = None
        if self.op is not None:
            try: self.op.GoOffline()
            except Exception: pass
            self.op = None
        self.cerrar_tia(dejar_abierto=True)


# ------------------------------------------------------------------ ventana
def ventana():
    import tkinter as tk
    from tkinter import ttk, filedialog, scrolledtext, messagebox
    c = cfg_load()
    root = tk.Tk(); root.title('Simular en PLCSIM Advanced  v' + VERSION); root.geometry('820x700')
    f = ttk.Frame(root, padding=14); f.pack(fill='both', expand=True); f.columnconfigure(1, weight=1); f.rowconfigure(9, weight=1)
    ttk.Label(f, text='Simular un proyecto de TIA Portal con el gemelo digital', font=('Segoe UI', 13, 'bold')).grid(row=0, column=0, columnspan=3, sticky='w')
    ttk.Label(f, text='Arranca PLCSIM Advanced, carga el programa, arranca el puente y abre el simulador conectado.',
              wraplength=760).grid(row=1, column=0, columnspan=3, sticky='w', pady=(2, 10))
    v = {k: tk.StringVar(value=c[k]) for k in ('proyecto', 'instancia', 'html')}
    v_ej = tk.StringVar(value=dict(EJERCICIOS).get(c['ejercicio'], EJERCICIOS[0][1]))
    v_conv = tk.BooleanVar(value=c['convertir']); v_ver = tk.BooleanVar(value=c.get('ver_tia', True))
    v_cpu = tk.StringVar(value=CV.CPUS.get(c['cpu'], CV.CPUS['1511'])[0])

    def fila(r, txt, var, tipos=None):
        ttk.Label(f, text=txt).grid(row=r, column=0, sticky='w', pady=2)
        ttk.Entry(f, textvariable=var).grid(row=r, column=1, sticky='we', padx=6, pady=2)
        if tipos:
            ttk.Button(f, text='Examinar…', command=lambda: var.set(filedialog.askopenfilename(filetypes=tipos) or var.get())).grid(row=r, column=2)
    fila(2, 'Proyecto (.ap19)', v['proyecto'], [('Proyecto TIA Portal', '*.ap*')])
    ttk.Label(f, text='Ejercicio').grid(row=3, column=0, sticky='w', pady=2)
    ttk.Combobox(f, textvariable=v_ej, values=[e[1] for e in EJERCICIOS], state='readonly', width=30).grid(row=3, column=1, sticky='w', padx=6)
    fila(4, 'Instancia PLCSIM', v['instancia'])
    fila(5, 'Simulador (.html)', v['html'], [('Simulador Grafcet', '*.html')])
    cf = ttk.Frame(f); cf.grid(row=6, column=1, sticky='w', padx=6, pady=(4, 0))
    ttk.Checkbutton(cf, text='Si es un S7-1200, convertirlo a', variable=v_conv).pack(side='left')
    ttk.Combobox(cf, textvariable=v_cpu, values=[x[0] for x in CV.CPUS.values()], state='readonly', width=16).pack(side='left', padx=6)
    ttk.Checkbutton(f, text='Abrir TIA Portal y ponerlo online para ver el programa', variable=v_ver).grid(row=7, column=1, sticky='w', padx=6, pady=(2, 0))

    pasos = [('tia', 'Abrir el proyecto, preparar la protección y compilar'), ('conv', 'Convertir S7-1200 → S7-1500'),
             ('sim', 'Crear y encender la instancia de PLCSIM Advanced'), ('carga', 'Cargar el programa y poner en RUN'),
             ('online', 'TIA Portal online con el Main [OB1] abierto'),
             ('puente', 'Arrancar el puente (puerto 8770)'), ('web', 'Abrir el simulador conectado')]
    pf = ttk.Frame(f); pf.grid(row=8, column=0, columnspan=3, sticky='we', pady=(10, 0))
    lab = {}
    for i, (k, t) in enumerate(pasos):
        lab[k] = ttk.Label(pf, text='○  ' + t, font=('Segoe UI', 10)); lab[k].grid(row=i, column=0, sticky='w')
    ICON = {'run': ('◐', '#b06000'), 'ok': ('✔', '#137333'), 'warn': ('✔', '#b06000'), 'err': ('✖', '#c5221f'), 'skip': ('–', '#888'), 'wait': ('○', '#000')}
    txt = scrolledtext.ScrolledText(f, height=12, wrap='word', font=('Consolas', 9)); txt.grid(row=9, column=0, columnspan=3, sticky='nswe', pady=(10, 0))
    bf = ttk.Frame(f); bf.grid(row=10, column=0, columnspan=3, pady=(10, 0))
    b_go = ttk.Button(bf, text='▶  Iniciar todo'); b_go.pack(side='left', padx=4)
    b_stop = ttk.Button(bf, text='■  Parar y apagar PLCSIM', state='disabled'); b_stop.pack(side='left', padx=4)
    b_web = ttk.Button(bf, text='Abrir otra vez el simulador', state='disabled'); b_web.pack(side='left', padx=4)
    st = {'lz': None, 'busy': False, 'actual': None}

    def log(t): root.after(0, lambda: (txt.insert('end', time.strftime('%H:%M:%S  ') + t + '\n'), txt.see('end')))

    def paso(k, estado):
        def f2():
            ic, col = ICON[estado]; lab[k].configure(text='%s  %s' % (ic, dict(pasos)[k]), foreground=col)
            if estado == 'run': st['actual'] = k
        root.after(0, f2)

    def guardar():
        c.update(proyecto=v['proyecto'].get().strip(), instancia=v['instancia'].get().strip() or 'PLC_SIM', html=v['html'].get().strip(),
                 ejercicio=next(k for k, n in EJERCICIOS if n == v_ej.get()), convertir=v_conv.get(), ver_tia=v_ver.get(),
                 cpu=next(k for k, x in CV.CPUS.items() if x[0] == v_cpu.get()))
        cfg_save(c)

    def tarea():
        lz = st['lz']
        try:
            ruta, item = lz.preparar_proyecto(c['proyecto'], c['convertir'], c['cpu'])
            if ruta != c['proyecto']:
                c['proyecto'] = ruta; root.after(0, lambda: v['proyecto'].set(ruta)); cfg_save(c)
            lz.arrancar_plcsim(c['instancia'])
            lz.cargar(item)
            if c.get('ver_tia', True): lz.mostrar_tia(c['proyecto'], item)
            else: paso('online', 'skip')
            lz.arrancar_puente(c['instancia'])
            lz.abrir_simulador(c['html'], c['ejercicio'], c['instancia'])
            log('Todo en marcha. Al terminar pulsa «Parar y apagar PLCSIM» (o cierra esta ventana).')
            root.after(0, lambda: b_web.configure(state='normal'))
        except CV.GrupoOpennessError as e:
            if st['actual']: paso(st['actual'], 'err')
            log('ERROR: ' + str(e)); root.after(0, lambda: CV.ofrecer_grupo(messagebox))
        except Exception as e:
            if st['actual']: paso(st['actual'], 'err')
            log('ERROR: ' + (str(e) if isinstance(e, CV.ConversionError) else CV.mensaje(e)))
            if not isinstance(e, CV.ConversionError): log(traceback.format_exc())
            m = str(e) if isinstance(e, CV.ConversionError) else CV.mensaje(e)
            root.after(0, lambda: messagebox.showerror('No se pudo completar', m))
        finally:
            st['busy'] = False
            root.after(0, lambda: b_stop.configure(state='normal'))

    def iniciar():
        guardar()
        if not c['proyecto']:
            messagebox.showwarning('Falta el proyecto', 'Elige el archivo .ap19.'); return
        for k, _ in pasos: paso(k, 'wait')
        txt.delete('1.0', 'end'); b_go.configure(state='disabled'); b_stop.configure(state='disabled'); b_web.configure(state='disabled')
        st['lz'] = Lanzador(log, paso); st['lz'].ver_tia = c.get('ver_tia', True); st['busy'] = True
        threading.Thread(target=tarea, daemon=True).start()

    def parar(salir=False):
        lz = st['lz']
        b_stop.configure(state='disabled'); b_web.configure(state='disabled')

        def t2():
            if lz: lz.parar()
            log('Parado.')
            root.after(0, (lambda: root.destroy()) if salir else (lambda: b_go.configure(state='normal')))
        threading.Thread(target=t2, daemon=True).start()

    def al_cerrar():
        if st['busy']:
            if not messagebox.askyesno('Simular en PLCSIM', 'Todavía está trabajando. ¿Salir de todas formas?'): return
        if st['lz'] is not None: parar(True)
        else: root.destroy()
    b_go.configure(command=iniciar); b_stop.configure(command=parar)
    b_web.configure(command=lambda: st['lz'] and st['lz'].abrir_simulador(c['html'], c['ejercicio'], c['instancia']))
    root.protocol('WM_DELETE_WINDOW', al_cerrar)
    root.mainloop()


def autotest(ruta):
    """Prueba del .exe compilado: pythonnet, websockets y el puente (modo demo) funcionan, sin TIA ni PLCSIM."""
    try:
        import clr  # noqa: F401
        import System
        import websockets  # noqa: F401
        import puente_plcsim as P
        a = P.opciones(['--modo', 'demo', '--solo-mps'])

        async def prueba():
            stop = asyncio.Event()
            asyncio.get_running_loop().call_later(1.5, stop.set)
            await P.serve_mps(a, log=lambda t: None, stop=stop)
        asyncio.run(prueba())
        with open(ruta, 'w', encoding='utf-8') as f:
            f.write('OK pythonnet %s · lanzador %s · conversor %s · puente MPS demo\n' % (System.Environment.Version, VERSION, CV.VERSION))
        return 0
    except Exception as e:
        with open(ruta, 'w', encoding='utf-8') as f:
            f.write('FALLO %s\n%s' % (e, traceback.format_exc()))
        return 1


if __name__ == '__main__':
    if '--autotest' in sys.argv:
        sys.exit(autotest(sys.argv[sys.argv.index('--autotest') + 1]))
    if '--convertir' in sys.argv:
        CV.ventana()
    else:
        ventana()
