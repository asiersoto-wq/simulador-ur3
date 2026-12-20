#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Sala del simulador: versión con ventana de servidor_sala.py para el profesor.

Se distribuye como SalaSimulador.exe (PyInstaller, ver .github/workflows/sala-exe.yml).
La ventana está en castellano, inglés y euskera.

  python sala_gui.py                 (para probarla con Python)
  python sala_gui.py --autotest f    (prueba sin ventana: abre la sala, entra un alumno y reserva una máquina)
"""
import argparse, asyncio, json, os, queue, sys, threading, time, webbrowser

import servidor_sala as SV

VERSION = '1.0'
HELP_URL = 'https://github.com/asiersoto-wq/simulador-ur3/blob/main/sala/README.md'

TXT = {
 'es': {'title': 'Sala del simulador', 'sub': 'Varios alumnos a la vez en la misma célula: cada uno reserva una máquina y la programa con su TIA Portal.',
        'lang': 'Idioma', 'port': 'Puerto', 'key': 'Clave del profesor', 'start': '▶  Abrir la sala', 'stop': '■  Cerrar la sala',
        'link': 'Enlace para los alumnos', 'copy': 'Copiar', 'copied': 'Enlace copiado', 'open': 'Entrar como profesor', 'help': 'Ayuda',
        'machines': 'Máquinas', 'm_name': 'Máquina', 'm_who': 'Alumno', 'free': 'Liberar', 'students': 'Alumnos conectados', 'log': 'Registro',
        'libre': 'libre', 'away': '(desconectado)', 'closed': 'La sala está cerrada.', 'open_ok': 'Sala abierta. Comparte el enlace con los alumnos.',
        'noworld': 'Todavía no hay distribución: la pone el primero que entra (mejor el profesor).',
        'fw': 'Si Windows pregunta, permite el acceso en redes privadas (firewall) para que los alumnos puedan entrar.'},
 'en': {'title': 'Simulator room', 'sub': 'Several students in the same cell at once: each one reserves a machine and programs it with their TIA Portal.',
        'lang': 'Language', 'port': 'Port', 'key': 'Teacher key', 'start': '▶  Open the room', 'stop': '■  Close the room',
        'link': 'Link for the students', 'copy': 'Copy', 'copied': 'Link copied', 'open': 'Join as teacher', 'help': 'Help',
        'machines': 'Machines', 'm_name': 'Machine', 'm_who': 'Student', 'free': 'Release', 'students': 'Connected students', 'log': 'Log',
        'libre': 'free', 'away': '(disconnected)', 'closed': 'The room is closed.', 'open_ok': 'Room open. Share the link with the students.',
        'noworld': 'No layout yet: the first one to join sets it (better the teacher).',
        'fw': 'If Windows asks, allow access on private networks (firewall) so that the students can join.'},
 'eu': {'title': 'Simulagailuaren gela', 'sub': 'Ikasle batzuk aldi berean gelaxka berean: bakoitzak makina bat erreserbatzen du eta bere TIA Portalekin programatzen du.',
        'lang': 'Hizkuntza', 'port': 'Ataka', 'key': 'Irakaslearen gakoa', 'start': '▶  Ireki gela', 'stop': '■  Itxi gela',
        'link': 'Ikasleentzako esteka', 'copy': 'Kopiatu', 'copied': 'Esteka kopiatuta', 'open': 'Sartu irakasle gisa', 'help': 'Laguntza',
        'machines': 'Makinak', 'm_name': 'Makina', 'm_who': 'Ikaslea', 'free': 'Askatu', 'students': 'Konektatutako ikasleak', 'log': 'Erregistroa',
        'libre': 'librea', 'away': '(deskonektatuta)', 'closed': 'Gela itxita dago.', 'open_ok': 'Gela irekita. Partekatu esteka ikasleekin.',
        'noworld': 'Oraindik ez dago banaketarik: lehenengo sartzen denak jartzen du (hobe irakasleak).',
        'fw': 'Windowsek galdetzen badu, baimendu sarbidea sare pribatuetan (suebakia) ikasleak sartu ahal izateko.'},
}


def cfg_path():
    base = os.environ.get('APPDATA') or os.path.expanduser('~')
    return os.path.join(base, 'SalaSimulador', 'config.json')


def load_cfg():
    try:
        with open(cfg_path(), encoding='utf-8') as f: return json.load(f)
    except (OSError, ValueError): return {}


def save_cfg(c):
    try:
        os.makedirs(os.path.dirname(cfg_path()), exist_ok=True)
        with open(cfg_path(), 'w', encoding='utf-8') as f: json.dump(c, f)
    except OSError: pass


class App:
    def __init__(self, root):
        import tkinter as tk
        from tkinter import ttk, scrolledtext
        self.tk, self.ttk = tk, ttk
        self.root = root; self.q = queue.Queue(); self.loop = None; self.stop_ev = None; self.sala = None; self.th = None
        c = load_cfg()
        self.lang = tk.StringVar(value=c.get('lang') or 'es')
        self.port = tk.StringVar(value=str(c.get('port') or 8800))
        self.key = tk.StringVar(value=c.get('key') or '%04d' % __import__('random').randint(0, 9999))
        root.title('%s %s' % (TXT[self.lang.get()]['title'], VERSION)); root.geometry('760x640'); root.minsize(620, 520)
        try:
            ico = os.path.join(getattr(sys, '_MEIPASS', os.path.dirname(__file__)), 'sala.ico')
            if os.path.exists(ico): root.iconbitmap(ico)
        except Exception: pass
        f = ttk.Frame(root, padding=12); f.pack(fill='both', expand=True)
        top = ttk.Frame(f); top.pack(fill='x')
        self.l_title = ttk.Label(top, font=('Segoe UI', 15, 'bold')); self.l_title.pack(side='left')
        ttk.Combobox(top, textvariable=self.lang, values=['es', 'en', 'eu'], width=4, state='readonly').pack(side='right')
        self.lang.trace_add('write', lambda *_: self.texts())
        self.l_sub = ttk.Label(f, wraplength=720); self.l_sub.pack(fill='x', pady=(2, 8))
        row = ttk.Frame(f); row.pack(fill='x')
        self.l_port = ttk.Label(row); self.l_port.pack(side='left')
        ttk.Entry(row, textvariable=self.port, width=7).pack(side='left', padx=(4, 14))
        self.l_key = ttk.Label(row); self.l_key.pack(side='left')
        ttk.Entry(row, textvariable=self.key, width=10).pack(side='left', padx=(4, 14))
        self.b_start = ttk.Button(row, command=self.toggle); self.b_start.pack(side='left')
        self.b_help = ttk.Button(row, command=lambda: webbrowser.open(HELP_URL)); self.b_help.pack(side='right')
        lk = ttk.Frame(f); lk.pack(fill='x', pady=(10, 0))
        self.l_link = ttk.Label(lk); self.l_link.pack(side='left')
        self.link = tk.StringVar(value='')
        e = ttk.Entry(lk, textvariable=self.link, state='readonly'); e.pack(side='left', fill='x', expand=True, padx=6)
        self.b_copy = ttk.Button(lk, command=self.copy); self.b_copy.pack(side='left')
        self.b_open = ttk.Button(lk, command=self.open_teacher); self.b_open.pack(side='left', padx=(6, 0))
        self.l_state = ttk.Label(f, foreground='#0b63a6'); self.l_state.pack(fill='x', pady=(6, 0))
        self.l_fw = ttk.Label(f, foreground='#5b6573', wraplength=720); self.l_fw.pack(fill='x')
        mid = ttk.Frame(f); mid.pack(fill='both', expand=True, pady=(8, 0))
        lf = ttk.LabelFrame(mid, padding=6); lf.pack(side='left', fill='both', expand=True); self.lf_m = lf
        self.tv = ttk.Treeview(lf, columns=('who',), height=8); self.tv.pack(fill='both', expand=True)
        self.tv.column('#0', width=220); self.tv.column('who', width=160)
        self.b_free = ttk.Button(lf, command=self.free); self.b_free.pack(anchor='e', pady=(4, 0))
        rf = ttk.LabelFrame(mid, padding=6); rf.pack(side='left', fill='both', padx=(8, 0)); self.lf_s = rf
        self.lb = tk.Listbox(rf, width=26, height=10); self.lb.pack(fill='both', expand=True)
        self.lf_l = ttk.LabelFrame(f, padding=6); self.lf_l.pack(fill='both', expand=True, pady=(8, 0))
        self.log_w = scrolledtext.ScrolledText(self.lf_l, height=8, state='disabled', font=('Consolas', 9)); self.log_w.pack(fill='both', expand=True)
        self.texts(); root.protocol('WM_DELETE_WINDOW', self.quit); root.after(150, self.poll)
        self.toggle()  # se abre sola al arrancar

    def T(self, k): return TXT.get(self.lang.get(), TXT['es'])[k]

    def texts(self):
        T = self.T
        self.root.title('%s %s' % (T('title'), VERSION)); self.l_title.config(text=T('title')); self.l_sub.config(text=T('sub'))
        self.l_port.config(text=T('port')); self.l_key.config(text=T('key')); self.b_start.config(text=T('stop') if self.loop else T('start'))
        self.b_help.config(text=T('help')); self.l_link.config(text=T('link')); self.b_copy.config(text=T('copy')); self.b_open.config(text=T('open'))
        self.lf_m.config(text=T('machines')); self.lf_s.config(text=T('students')); self.lf_l.config(text=T('log')); self.b_free.config(text=T('free'))
        self.tv.heading('#0', text=T('m_name')); self.tv.heading('who', text=T('m_who')); self.l_fw.config(text=T('fw'))
        self.refresh(); self.save()

    def save(self):
        try: port = int(self.port.get())
        except ValueError: port = 8800
        save_cfg({'lang': self.lang.get(), 'port': port, 'key': self.key.get().strip()})

    def log(self, txt): self.q.put(('log', time.strftime('%H:%M:%S ') + txt))

    def toggle(self):
        if self.loop: self.stop(); return
        try: port = int(self.port.get())
        except ValueError: port = 8800; self.port.set('8800')
        key = self.key.get().strip() or None
        self.save()
        self.sala = SV.Sala(key, self.log, lambda: self.q.put(('ch', None)))
        self.key.set(self.sala.clave)
        ip = SV.ips_locales()[0]; self.link.set(SV.enlace(ip, port)); self.port_n = port

        def run():
            loop = asyncio.new_event_loop(); asyncio.set_event_loop(loop); self.loop = loop; self.stop_ev = asyncio.Event()
            try: loop.run_until_complete(SV.serve(port, log=self.log, stop=self.stop_ev, sala=self.sala))
            except Exception as e: self.log(str(e))
            finally:
                self.loop = None; self.q.put(('ch', None))
        self.th = threading.Thread(target=run, daemon=True); self.th.start()
        time.sleep(0.2); self.texts()

    def stop(self):
        if self.loop and self.stop_ev: self.loop.call_soon_threadsafe(self.stop_ev.set)

    def copy(self):
        self.root.clipboard_clear(); self.root.clipboard_append(self.link.get()); self.l_state.config(text=self.T('copied'))

    def open_teacher(self):
        if not self.loop: return
        webbrowser.open('%s?sala=127.0.0.1:%d' % (SV.SIM_URL, self.port_n))

    def free(self):
        sel = self.tv.selection()
        if sel and self.loop and self.sala:
            asyncio.run_coroutine_threadsafe(self.sala.liberar(sel[0]), self.loop)

    def refresh(self):
        T = self.T
        if not self.loop or not self.sala:
            self.l_state.config(text=T('closed')); self.tv.delete(*self.tv.get_children()); self.lb.delete(0, 'end'); return
        r = self.sala.resumen()
        self.l_state.config(text=T('open_ok') if r['world'] else T('noworld'))
        sel = self.tv.selection(); self.tv.delete(*self.tv.get_children())
        for m, name, who, away in r['maq']:
            self.tv.insert('', 'end', iid=m, text=name, values=((who + (' ' + T('away') if away else '')) if who else T('libre'),))
        if sel and sel[0] in self.tv.get_children(): self.tv.selection_set(sel[0])
        self.lb.delete(0, 'end')
        for cid, name, teacher in r['clients']: self.lb.insert('end', name + (' ★' if teacher else ''))

    def poll(self):
        ch = False
        try:
            while True:
                k, v = self.q.get_nowait()
                if k == 'log':
                    self.log_w.config(state='normal'); self.log_w.insert('end', v + '\n'); self.log_w.see('end'); self.log_w.config(state='disabled')
                else: ch = True
        except queue.Empty: pass
        if ch: self.texts()
        self.root.after(200, self.poll)

    def quit(self):
        self.stop(); self.root.after(300, self.root.destroy)


def autotest(path):
    """Prueba para la compilación: abre la sala, entra un alumno con websockets, publica la célula y reserva una máquina."""
    out = []; ok = False
    async def t():
        from websockets.asyncio.client import connect
        stop = asyncio.Event(); S = SV.Sala('1234', out.append)
        task = asyncio.ensure_future(SV.serve(18800, sala=S, log=out.append, stop=stop))
        await asyncio.sleep(0.5)
        async with connect('ws://127.0.0.1:18800') as ws:
            await ws.send(json.dumps({'t': 'hola', 'name': 'Prueba', 'token': 'x', 'key': '1234'}))
            b = json.loads(await ws.recv()); assert b['t'] == 'bien' and b['teacher'], b
            await ws.send(json.dumps({'t': 'mundo', 'world': {'m': [['M1', 'Festo · Distribución', 'mps']]}}))
            await ws.send(json.dumps({'t': 'coger', 'm': 'M1'}))
            for _ in range(10):
                m = json.loads(await asyncio.wait_for(ws.recv(), 3))
                if m['t'] == 'estado' and m['maq'].get('M1', {}).get('owner') == b['me']: break
            else: raise AssertionError('sin reserva')
        stop.set(); await task
    try:
        asyncio.run(t()); ok = True; out.append('AUTOTEST OK')
    except Exception as e:
        out.append('AUTOTEST FALLO: %r' % e)
    with open(path, 'w', encoding='utf-8') as f: f.write('\n'.join(out) + '\n')
    return ok


def main():
    p = argparse.ArgumentParser(); p.add_argument('--autotest'); a = p.parse_args()
    if a.autotest: sys.exit(0 if autotest(a.autotest) else 1)
    import tkinter as tk
    root = tk.Tk(); App(root); root.mainloop()


if __name__ == '__main__':
    main()
