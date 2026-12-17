# -*- coding: utf-8 -*-
"""
Convertir 1200 → 1500 (TIA Portal V19, con TIA Portal Openness)

Hace una COPIA del proyecto, añade una CPU S7-1500 y copia en ella, desde el S7-1200,
los tipos de datos PLC, las tablas de variables y todos los bloques (manteniendo las
carpetas). Después compila el 1500 y escribe un informe con lo que no se haya podido pasar.
El proyecto original no se toca.

Requisitos (una sola vez en cada PC):
  · TIA Portal V19 instalado con la opción «TIA Portal Openness».
  · El usuario de Windows dentro del grupo «Siemens TIA Openness» (y cerrar sesión una vez).
  · Python 3 de 64 bits y pythonnet:  py -m pip install pythonnet
La primera vez TIA Portal pregunta si permite el acceso a este programa: «Sí a todo».

Uso:  doble clic en «Convertir 1200 a 1500.bat», o  py convertir_1200_a_1500.py
      también sin ventana:  py convertir_1200_a_1500.py "C:\\ruta\\Proyecto.ap19" [--cpu 1513] [--borrar-1200]
"""
import glob
import os
import shutil
import sys
import tempfile
import threading
import time
import traceback

VERSION = '2.4'

# CPUs S7-1500 que se pueden elegir (sin E/S integradas). Firmware V3.0: lo admiten TIA V18 y V19.
# Para cada CPU se prueban, en orden, estas referencias/firmware hasta que TIA Portal acepte una.
# Firmware V3.1 primero (pantalla «Access control» de TIA Portal V19); la protección de datos confidenciales
# que exige TIA Portal se quita después con PlcMasterSecretConfigurator.Unprotect().
CPUS = {
    '1511': ('CPU 1511-1 PN', ['6ES7 511-1AL03-0AB0/V3.1', '6ES7 511-1AL03-0AB0/V3.0',
                               '6ES7 511-1AK02-0AB0/V2.9', '6ES7 511-1AK02-0AB0/V2.8']),
    '1513': ('CPU 1513-1 PN', ['6ES7 513-1AM03-0AB0/V3.1', '6ES7 513-1AM03-0AB0/V3.0',
                               '6ES7 513-1AL02-0AB0/V2.9', '6ES7 513-1AL02-0AB0/V2.8']),
    '1515': ('CPU 1515-2 PN', ['6ES7 515-2AN03-0AB0/V3.1', '6ES7 515-2AN03-0AB0/V3.0',
                               '6ES7 515-2AM02-0AB0/V2.9', '6ES7 515-2AM02-0AB0/V2.8']),
}
NUEVO_NOMBRE = 'PLC_1500'


class ConversionError(Exception):
    pass


class GrupoOpennessError(ConversionError):
    pass


GRUPO = 'Siemens TIA Openness'
TXT_GRUPO = ('Tu usuario de Windows no está en el grupo «%s», que TIA Portal exige para que un programa '
             'lo maneje.' % GRUPO)
SIN_VENTANA = 0x08000000  # CREATE_NO_WINDOW


def usuario_windows():
    return '%s\\%s' % (os.environ.get('USERDOMAIN', ''), os.environ.get('USERNAME', ''))


def anadir_al_grupo():
    """Añade el usuario al grupo de Openness pidiendo permiso de administrador (UAC). True si quedó añadido."""
    import subprocess
    ps = ("Start-Process -FilePath net.exe -ArgumentList 'localgroup','\"%s\"','\"%s\"','/add' "
          "-Verb RunAs -Wait -WindowStyle Hidden" % (GRUPO, usuario_windows()))
    try:
        subprocess.run(['powershell', '-NoProfile', '-Command', ps], creationflags=SIN_VENTANA, timeout=300)
    except Exception:
        pass
    try:
        out = subprocess.run(['net', 'localgroup', GRUPO], capture_output=True, text=True, creationflags=SIN_VENTANA).stdout
    except Exception:
        return False
    return os.environ.get('USERNAME', '').lower() in out.lower()


def ofrecer_grupo(messagebox):
    """Diálogo: añadir el usuario al grupo y cerrar sesión para que Windows lo aplique."""
    import subprocess
    if not messagebox.askyesno('Permiso de TIA Portal Openness',
                               TXT_GRUPO + '\n\n¿Lo añado ahora? Windows pedirá permiso de administrador.'):
        return
    if anadir_al_grupo():
        if messagebox.askyesno('Permiso de TIA Portal Openness',
                               'Usuario añadido al grupo. Windows solo lo aplica al iniciar sesión: hay que cerrar la sesión '
                               'y volver a entrar (solo esta vez).\n\nGuarda lo que tengas abierto. ¿Cerrar sesión ahora?'):
            subprocess.run(['shutdown', '/l'], creationflags=SIN_VENTANA)
    else:
        messagebox.showerror('Permiso de TIA Portal Openness',
                             'No se pudo añadir el usuario. Pídelo a quien administre el PC:\n\n'
                             'net localgroup "%s" "%s" /add' % (GRUPO, usuario_windows()))


# ------------------------------------------------------------------ Openness
def buscar_openness():
    pats = [r'C:\Program Files\Siemens\Automation\Portal V19\PublicAPI\V19\Siemens.Engineering.dll',
            r'C:\Program Files\Siemens\Automation\Portal V19\PublicAPI\V19\*\Siemens.Engineering.dll',
            r'C:\Program Files\Siemens\Automation\Portal V*\PublicAPI\V*\Siemens.Engineering.dll',
            r'C:\Program Files\Siemens\Automation\Portal V*\PublicAPI\V*\*\Siemens.Engineering.dll']
    for p in pats:
        f = sorted(glob.glob(p))
        if f:
            return f[-1]
    raise ConversionError('No encuentro Siemens.Engineering.dll. ¿Está instalado TIA Portal V19 con la opción '
                          '«TIA Portal Openness»? (Instalación de TIA Portal > Modificar > TIA Portal Openness)')


def cargar_openness(log):
    try:
        import clr  # pythonnet
    except Exception as e:
        raise ConversionError('Falta pythonnet. Abre una consola y escribe:  py -m pip install pythonnet\n(%s)' % e)
    dll = buscar_openness()
    carpeta = os.path.dirname(dll)
    log('Openness: ' + dll)
    import System
    from System.Reflection import Assembly

    # dependencias de Siemens.Engineering: búscalas en la misma carpeta y en la de TIA Portal
    raiz = os.path.dirname(os.path.dirname(os.path.dirname(carpeta)))
    dirs = [carpeta, os.path.join(raiz, 'Bin'), os.path.join(raiz, 'Bin', 'PublicAPI')]

    def resolver(sender, args):
        nombre = args.Name.split(',')[0] + '.dll'
        for d in dirs:
            p = os.path.join(d, nombre)
            if os.path.isfile(p):
                return Assembly.LoadFrom(p)
        return None
    System.AppDomain.CurrentDomain.AssemblyResolve += System.ResolveEventHandler(resolver)
    sys.path.append(carpeta)
    clr.AddReference(dll)
    import Siemens.Engineering as SE
    return SE


# ------------------------------------------------------------------ utilidades
def real(o):
    """pythonnet 3 devuelve los objetos con el tipo declarado: esto da el objeto con su tipo real."""
    return getattr(o, '__implementation__', o) if o is not None else None


def servicio(obj, tipo):
    try:
        return real(obj.GetService[tipo]())
    except Exception:
        return None


def plcs_del_proyecto(SE, proyecto):
    """[(device, device_item, plc_software)] de todas las CPUs del proyecto."""
    from Siemens.Engineering.HW.Features import SoftwareContainer
    res = []

    def mirar(dev, items):
        for it in items:
            sc = servicio(it, SoftwareContainer)
            sw = real(sc.Software) if sc is not None else None
            if sw is not None and sw.GetType().Name == 'PlcSoftware':
                res.append((dev, it, sw))
            mirar(dev, it.DeviceItems)
    for dev in proyecto.Devices:
        mirar(dev, dev.DeviceItems)
    for grp in proyecto.DeviceGroups:
        for dev in grp.Devices:
            mirar(dev, dev.DeviceItems)
    return res


def orden_de(item):
    try:
        return str(item.TypeIdentifier)
    except Exception:
        return ''


def es_1200(item):
    t = orden_de(item).replace(' ', '')
    return '6ES721' in t or '6ES7212' in t


def compilar(SE, sw, log, titulo):
    from Siemens.Engineering.Compiler import ICompilable
    comp = servicio(sw, ICompilable)
    if comp is None:
        log('  (no se puede compilar %s desde Openness)' % titulo)
        return None
    r = comp.Compile()
    log('  %s: %s · %d errores · %d avisos' % (titulo, r.State, r.ErrorCount, r.WarningCount))
    lineas = []

    def recorrer(msgs, nivel=0):
        for m in msgs:
            st = str(m.State)
            if st in ('Error', 'Warning') and m.Description:
                lineas.append(('    ' * (nivel + 1)) + '[%s] %s %s' % ('ERROR' if st == 'Error' else 'aviso', m.Path or '', m.Description))
            recorrer(m.Messages, nivel + 1)
    recorrer(r.Messages)
    return r, lineas


def atributos(obj):
    """{nombre: valor} de los atributos que se pueden leer de un objeto de Openness."""
    out = {}
    try:
        infos = obj.GetAttributeInfos()
    except Exception:
        return out
    for inf in infos:
        n = str(inf.Name)
        try: out[n] = obj.GetAttribute(n)
        except Exception: pass
    return out


def poner(obj, nombre, valor, log, avisos, que):
    try:
        obj.SetAttribute(nombre, valor)
        log('  %s: %s = %s' % (que, nombre, valor)); return True
    except Exception as e:
        avisos.append('No se pudo poner %s.%s = %s: %s' % (que, nombre, valor, mensaje(e))); return False


def configurar_proyecto(proyecto, log, avisos):
    """Propiedades del proyecto > Protección: «Support simulation during block compilation» y
    «Enable usage of S7-1500 blocks in virtual PLCs» marcadas."""
    at = atributos(proyecto); hechos = []
    for n, v in at.items():
        nl = n.lower()
        if isinstance(v, bool) and ('simulation' in nl or 'virtual' in nl):
            if v is True or poner(proyecto, n, True, log, avisos, 'Proyecto'):
                hechos.append(n)
    if not any('simulationduringblockcompilation' in h.lower() for h in hechos):
        if not poner(proyecto, 'IsSimulationDuringBlockCompilationEnabled', True, log, avisos, 'Proyecto'):
            avisos.append('Marca a mano: Propiedades del proyecto > Protección > «Support simulation during block compilation».')
    if not any('virtual' in h.lower() for h in hechos):
        avisos.append('No encontré en Openness la opción «Enable usage of S7-1500 blocks in virtual PLCs». '
                      'Atributos del proyecto: ' + ', '.join(sorted(at)))
    return hechos


def clase_openness(nombre):
    for ns in ('Siemens.Engineering.HW.Features', 'Siemens.Engineering.HW', 'Siemens.Engineering.Safety', 'Siemens.Engineering'):
        try:
            mod = __import__(ns, fromlist=[nombre])
            if hasattr(mod, nombre): return getattr(mod, nombre)
        except Exception:
            pass
    return None


def quitar_protecciones(cpu_item, log, avisos):
    """Para simular no hacen falta contraseñas: quita la «protección de datos confidenciales de la configuración
    del PLC» (PlcMasterSecretConfigurator.Unprotect) y deja el nivel de acceso en «acceso completo»."""
    ok = True
    cls = clase_openness('PlcMasterSecretConfigurator')
    svc = servicio(cpu_item, cls) if cls is not None else None
    if svc is None:
        avisos.append('Openness no ofrece la protección de datos confidenciales en esta CPU.'); ok = False
    else:
        try:
            svc.Unprotect(); log('  CPU: protección de datos confidenciales del PLC desactivada')
        except Exception as e:
            if 'not configured' in str(e).lower():
                log('  CPU: sin protección de datos confidenciales'); return ok
            ok = False
            avisos.append('No pude quitar la protección de datos confidenciales del PLC: %s. Hazlo a mano: CPU > '
                          'Protection & Security > Protection of confidential PLC configuration data > desmarcar.' % mensaje(e))
    cls = clase_openness('PlcAccessLevelProvider')
    svc = servicio(cpu_item, cls) if cls is not None else None
    if svc is not None:
        try:
            cur = svc.PlcProtectionAccessLevel
            if 'full' not in str(cur).lower():
                enum = cur.GetType()
                import System
                svc.PlcProtectionAccessLevel = System.Enum.Parse(enum, 'FullAccess')
                log('  CPU: nivel de acceso = FullAccess')
        except Exception as e:
            log('  (nivel de acceso: %s)' % mensaje(e))
    return ok


def candidatos_acceso(c):
    return [x for x in c if 'access' in x.lower() or 'umac' in x.lower()]


def configurar_acceso(cpu_item, log, avisos):
    """CPU > Protection & Security > Access control: «Disable access control» (y sin niveles de acceso heredados)."""
    at = atributos(cpu_item); hecho = False; candidatos = []
    for n, v in at.items():
        nl = n.lower()
        if 'access' not in nl and 'protection' not in nl and 'umac' not in nl:
            continue
        candidatos.append('%s=%s' % (n, v))
        if isinstance(v, bool) and 'accesscontrol' in nl.replace('_', '') and 'legacy' not in nl:
            hecho = (v is False) or poner(cpu_item, n, False, log, avisos, 'CPU') or hecho
        elif isinstance(v, bool) and 'legacy' in nl:
            if v: poner(cpu_item, n, False, log, avisos, 'CPU')
        elif 'accesscontrol' in nl.replace('_', '') and not isinstance(v, bool):
            # p. ej. PlcAccessControlConfiguration = EnabledWithAccessControl → Disabled…
            try:
                import System
                tipo = v.GetType(); nombres = list(System.Enum.GetNames(tipo))
                off = [x for x in nombres if 'disab' in x.lower() or x.lower() in ('none', 'off', 'noaccesscontrol')]
                if 'disab' in str(v).lower():
                    hecho = True
                elif off:
                    hecho = poner(cpu_item, n, System.Enum.Parse(tipo, off[0]), log, avisos, 'CPU') or hecho
                else:
                    candidatos.append('(%s: %s)' % (n, ', '.join(nombres)))
            except Exception as e:
                candidatos.append('(%s: %s)' % (n, mensaje(e)))
        elif 'accesslevel' in nl.replace('_', '') and not isinstance(v, bool):
            try:
                tipo = v.GetType()
                import System
                full = [x for x in System.Enum.GetNames(tipo) if 'full' in x.lower() and 'protection' not in x.lower()]
                if full:
                    hecho = poner(cpu_item, n, System.Enum.Parse(tipo, full[0]), log, avisos, 'CPU') or hecho
            except Exception:
                pass
    if not hecho and not candidatos_acceso(candidatos):
        log('  CPU: sin control de acceso que desactivar (firmware anterior a V3.1: acceso completo por defecto)')
        return True
    if not hecho:
        avisos.append('No pude desactivar el control de acceso de la CPU desde Openness: hazlo a mano '
                      '(CPU > Protection & Security > Access control > «Disable access control»). '
                      'Atributos encontrados: ' + (', '.join(candidatos) or 'ninguno'))
    return hecho


def crear_cpu(tia, proyecto, nombre_cpu, candidatos, log):
    """Crea la CPU probando las referencias conocidas; si ninguna vale, la busca en el catálogo de TIA Portal."""
    probadas = []
    for c in candidatos:
        tid = 'OrderNumber:' + c
        try:
            d = proyecto.Devices.CreateWithItem(tid, NUEVO_NOMBRE, NUEVO_NOMBRE)
            log('  creada con ' + c); return d
        except Exception:
            probadas.append(c)
    # catálogo de hardware (TIA Portal Openness V16 o posterior)
    try:
        entradas = [real(e) for e in tia.HardwareCatalog.Find(nombre_cpu)]
        tids = sorted({str(e.TypeIdentifier) for e in entradas if str(e.TypeIdentifier).startswith('OrderNumber:')},
                      key=lambda t: [int(x) if x.isdigit() else x for x in t.replace('/V', '.').replace('-', '.').split('.')],
                      reverse=True)
        log('  en el catálogo: ' + (', '.join(t.replace('OrderNumber:', '') for t in tids[:8]) or 'nada'))
        for tid in tids:
            try:
                d = proyecto.Devices.CreateWithItem(tid, NUEVO_NOMBRE, NUEVO_NOMBRE)
                log('  creada con ' + tid.replace('OrderNumber:', '')); return d
            except Exception:
                probadas.append(tid.replace('OrderNumber:', ''))
    except Exception as e:
        log('  (no se pudo consultar el catálogo: %s)' % mensaje(e))
    raise ConversionError('TIA Portal no acepta ninguna referencia para la %s. Probadas: %s' % (nombre_cpu, ', '.join(probadas)))


def ruta_grupo(grupos):
    return [str(g.Name) for g in grupos]


# ------------------------------------------------------------------ exportar
def exportar(SE, sw, carpeta, log, avisos):
    """Exporta tipos, tablas de variables y bloques del 1200 a XML, guardando la carpeta de cada uno."""
    from System.IO import FileInfo
    opts = SE.ExportOptions.WithDefaults
    lista = {'tipos': [], 'tablas': [], 'bloques': [], 'recrear': []}
    n = [0]

    def fich(tipo, nombre):
        n[0] += 1
        seguro = ''.join(c if c.isalnum() or c in '-_' else '_' for c in nombre)[:60]
        return os.path.join(carpeta, '%s_%04d_%s.xml' % (tipo, n[0], seguro))

    def exp(obj, tipo, grupo, clase='', extra=None):
        nombre = str(obj.Name)
        p = fich(tipo, nombre)
        item = {'file': p, 'name': nombre, 'group': grupo, 'kind': clase}
        item.update(extra or {})
        try:
            obj.Export(FileInfo(p), opts)
            lista[tipo].append(item)
        except Exception as e:
            if clase == 'InstanceDB' and item.get('of'):
                lista['recrear'].append(item)  # DB de instancia (p. ej. de un TON): se vuelve a crear en el 1500
            else:
                avisos.append('No se pudo exportar %s «%s»: %s' % (tipo[:-1], nombre, mensaje(e)))

    def tipos(grp, ruta):
        for t in grp.Types:
            exp(t, 'tipos', ruta)
        for g in grp.Groups:
            tipos(g, ruta + [str(g.Name)])

    def tablas(grp, ruta):
        for t in grp.TagTables:
            exp(t, 'tablas', ruta)
        for g in grp.Groups:
            tablas(g, ruta + [str(g.Name)])

    def bloques(grp, ruta):
        for b in grp.Blocks:
            b = real(b); clase = b.GetType().Name  # OB, FB, FC, GlobalDB, InstanceDB, ArrayDB…
            try:
                if b.IsKnowHowProtected:
                    avisos.append('El bloque «%s» tiene protección de know-how: no se puede copiar.' % b.Name)
                    continue
            except Exception:
                pass
            extra = {}
            if clase == 'InstanceDB':
                try:
                    extra['of'] = str(b.InstanceOfName)
                except Exception:
                    try: extra['of'] = str(b.GetAttribute('InstanceOfName'))
                    except Exception: pass
                try: extra['num'] = int(b.Number)
                except Exception: pass
            exp(b, 'bloques', ruta, clase, extra)
        for g in grp.Groups:
            bloques(g, ruta + [str(g.Name)])

    tipos(sw.TypeGroup, [])
    tablas(sw.TagTableGroup, [])
    bloques(sw.BlockGroup, [])

    def sistema(grp):
        # «Bloques de sistema > Recursos de programa»: aquí guarda TIA Portal los DB de los TON/TOF/CTU… («T1»)
        try: subs = list(grp.SystemBlockGroups)
        except Exception: subs = []
        for g in subs:
            for b in g.Blocks:
                b = real(b)
                if b.GetType().Name != 'InstanceDB':
                    continue
                it = {'name': str(b.Name), 'group': [], 'kind': 'InstanceDB'}
                p = fich('sistema', it['name'])
                try:
                    b.Export(FileInfo(p), opts); it['file'] = p
                except Exception as e:
                    it['err'] = mensaje(e)
                for at in ('InstanceOfName',):
                    try: it['of'] = str(getattr(b, at))
                    except Exception:
                        try: it['of'] = str(b.GetAttribute(at))
                        except Exception: pass
                try: it['num'] = int(b.Number)
                except Exception: pass
                lista['recrear'].append(it)
            sistema(g)
        for g in grp.Groups:
            sistema(g)
    try:
        sistema(sw.BlockGroup)
    except Exception as e:
        avisos.append('No se pudieron leer los bloques de sistema: %s' % mensaje(e))
    if lista['recrear']:
        log('  DB de temporizadores/contadores en «Recursos de programa»: %s' % ', '.join(it['name'] for it in lista['recrear']))
    log('  exportados: %d tipos, %d tablas de variables, %d bloques' % (len(lista['tipos']), len(lista['tablas']), len(lista['bloques'])))
    return lista


def mensaje(e):
    s = str(e)
    try:
        if getattr(e, 'InnerException', None) is not None:
            s += ' · ' + str(e.InnerException.Message)
    except Exception:
        pass
    return s.strip().replace('\r', ' ').replace('\n', ' ')[:400]


# ------------------------------------------------------------------ importar
def grupo_destino(raiz, ruta):
    g = raiz
    for nombre in ruta:
        sub = g.Groups.Find(nombre)
        g = sub if sub is not None else g.Groups.Create(nombre)
    return g


def importar(SE, sw, lista, log, avisos, proyecto=None, sw12=None):
    from System.IO import FileInfo
    over = SE.ImportOptions.Override
    try:
        from Siemens.Engineering.SW import SWImportOptions
        swo = SWImportOptions.IgnoreMissingReferencedObjects | SWImportOptions.IgnoreStructuralChanges
    except Exception:
        swo = None

    def imp(comp, item):
        if swo is not None:
            try:
                return comp.Import(FileInfo(item['file']), over, swo)
            except TypeError:
                pass
        return comp.Import(FileInfo(item['file']), over)

    def por_pasadas(items, destino, etiqueta):
        """Importa en varias pasadas: lo que depende de algo que aún no existe se reintenta."""
        pend = list(items); ok = 0
        for _ in range(6):
            fallos = []
            for it in pend:
                try:
                    imp(destino(it), it); ok += 1
                except Exception as e:
                    it['err'] = mensaje(e); fallos.append(it)
            if not fallos or len(fallos) == len(pend):
                pend = fallos; break
            pend = fallos
        for it in pend:
            if it.get('kind') == 'InstanceDB':
                continue  # se intenta crear de nuevo más abajo
            avisos.append('No se pudo copiar «%s» (%s): %s' % (it['name'], etiqueta, it.get('err', '')))
        log('  %s: %d de %d copiados' % (etiqueta, ok, len(items)))
        return pend

    por_pasadas(lista['tipos'], lambda it: grupo_destino(sw.TypeGroup, it['group']).Types, 'tipos de datos PLC')
    por_pasadas(lista['tablas'], lambda it: grupo_destino(sw.TagTableGroup, it['group']).TagTables, 'tablas de variables')
    orden = {'FC': 0, 'FB': 0, 'GlobalDB': 1, 'ArrayDB': 1, 'InstanceDB': 2, 'OB': 3}
    bl = sorted(lista['bloques'], key=lambda it: orden.get(it['kind'], 1))
    # Primero los DB de instancia que el programa usa pero que no vienen como bloque normal (p. ej. «T1» de un TON)
    nombres = set(it['name'] for it in bl)
    faltan = [it for it in lista.get('recrear', []) if it['name'] not in nombres]
    vistos = set(it['name'] for it in faltan)
    for it in instancias_usadas(lista['bloques']):
        if it['name'] not in nombres and it['name'] not in vistos:
            faltan.append(it); vistos.add(it['name'])
    def copiar(it, comp):
        """Copiar y pegar del S7-1200 al S7-1500 mediante una copia maestra de la librería del proyecto."""
        b = buscar_bloque(sw12, it['name']) if sw12 is not None else None
        if b is None or proyecto is None:
            raise ConversionError('no está entre los bloques del S7-1200')
        mcs = proyecto.ProjectLibrary.MasterCopyFolder.MasterCopies
        mc = mcs.Create(real(b))
        try:
            comp.CreateFrom(mc)
        finally:
            try: mc.Delete()
            except Exception: pass

    resto = recrear_instancias(sw, faltan, log, avisos, final=False, imp=imp, copiar=copiar)
    pend = por_pasadas(bl, lambda it: grupo_destino(sw.BlockGroup, it['group']).Blocks, 'bloques')
    recrear_instancias(sw, [it for it in pend if it.get('kind') == 'InstanceDB'] + resto, log, avisos, imp=imp, copiar=copiar)


def buscar_bloque(sw, nombre):
    """Busca un bloque por nombre en todas las carpetas, también en «Bloques de sistema»."""
    def en(grp):
        try:
            b = grp.Blocks.Find(nombre)
            if b is not None: return b
        except Exception:
            pass
        subs = []
        for at in ('Groups', 'SystemBlockGroups'):
            try: subs += list(getattr(grp, at))
            except Exception: pass
        for g in subs:
            b = en(g)
            if b is not None: return b
        return None
    return en(sw.BlockGroup)


def instancias_usadas(bloques):
    """Busca en el XML de los bloques las llamadas con DB de instancia global (TON «T1», FB «FB1_DB»…)."""
    import re, html
    pats = [re.compile(r'<Part\b[^>]*\bName="([^"]+)"[^>]*>\s*<Instance\b[^>]*Scope="GlobalVariable"[^>]*>\s*<Component\b[^>]*\bName="([^"]+)"'),
            re.compile(r'<CallInfo\b[^>]*\bName="([^"]+)"[^>]*>\s*<Instance\b[^>]*Scope="GlobalVariable"[^>]*>\s*<Component\b[^>]*\bName="([^"]+)"')]
    out = []
    for b in bloques:
        if b.get('kind') not in ('OB', 'FC', 'FB'):
            continue
        try:
            txt = open(b['file'], encoding='utf-8-sig').read()
        except Exception:
            continue
        for p in pats:
            for tipo, inst in p.findall(txt):
                out.append({'name': html.unescape(inst), 'group': [], 'kind': 'InstanceDB', 'call': html.unescape(tipo)})
    return out


def tipos_candidatos(it):
    c = []
    tim = (it.get('call') or '').upper() in ('TON', 'TOF', 'TP', 'TONR')
    cnt = (it.get('call') or '').upper() in ('CTU', 'CTD', 'CTUD')
    for t in (it.get('of'), 'IEC_TIMER' if tim else 'IEC_COUNTER' if cnt else None, it.get('call')):
        if t and t not in c: c.append(t)
    base = (it.get('call') or it.get('of') or '').upper()
    if base in ('TON', 'TOF', 'TP', 'TONR', 'IEC_TIMER') or base.startswith(('TON_', 'TOF_', 'TP_', 'TONR_')):
        extra = ['IEC_TIMER', base.split('_')[0] + '_TIME' if base != 'IEC_TIMER' else 'TON_TIME']
    elif base in ('CTU', 'CTD', 'CTUD', 'IEC_COUNTER') or base.startswith(('CTU_', 'CTD_', 'CTUD_')):
        extra = ['IEC_COUNTER', base.split('_')[0] + '_INT' if base != 'IEC_COUNTER' else 'CTU_INT']
    else:
        extra = []
    for t in extra:
        if t not in c: c.append(t)
    return c


XML_IDB = '''<?xml version="1.0" encoding="utf-8"?>
<Document>
  <Engineering version="V19" />
  <SW.Blocks.InstanceDB ID="0">
    <AttributeList>
      <HeaderAuthor />
      <HeaderFamily />
      <HeaderName />
      <HeaderVersion>0.1</HeaderVersion>
      <InstanceOfName>%(of)s</InstanceOfName>%(tipo)s
      <Interface><Sections xmlns="http://www.siemens.com/automation/Openness/SW/Interface/v5">
%(secciones)s
      </Sections></Interface>
      <MemoryLayout>Optimized</MemoryLayout>
      <Name>%(name)s</Name>
      <Namespace />
      <Number>%(num)d</Number>
      <ProgrammingLanguage>DB</ProgrammingLanguage>
    </AttributeList>
    <ObjectList />
  </SW.Blocks.InstanceDB>
</Document>
'''
SECCIONES = {
    'timer': '''  <Section Name="Input"><Member Name="IN" Datatype="Bool" /><Member Name="PT" Datatype="Time" /></Section>
  <Section Name="Output"><Member Name="Q" Datatype="Bool" /><Member Name="ET" Datatype="Time" /></Section>
  <Section Name="InOut" /><Section Name="Static" />''',
    'counter': '''  <Section Name="Input"><Member Name="CU" Datatype="Bool" /><Member Name="CD" Datatype="Bool" /><Member Name="R" Datatype="Bool" /><Member Name="LD" Datatype="Bool" /><Member Name="PV" Datatype="Int" /></Section>
  <Section Name="Output"><Member Name="QU" Datatype="Bool" /><Member Name="QD" Datatype="Bool" /><Member Name="CV" Datatype="Int" /></Section>
  <Section Name="InOut" /><Section Name="Static" />''',
}


def xml_instancia(it, of, tipo, carpeta):
    """Escribe el XML (SimaticML) de un DB de instancia de un temporizador/contador para importarlo."""
    import html, tempfile
    clase = 'counter' if 'COUNT' in of.upper() or of.upper().startswith('CT') else 'timer'
    p = os.path.join(carpeta, 'idb_%s_%s_%s.xml' % (''.join(c if c.isalnum() else '_' for c in it['name']), of, tipo or 'x'))
    with open(p, 'w', encoding='utf-8') as f:
        f.write(XML_IDB % {'of': html.escape(of), 'name': html.escape(it['name']), 'num': it.get('num') or (900 + sum(map(ord, it['name'])) % 99),
                           'tipo': ('\n      <InstanceOfType>%s</InstanceOfType>' % tipo) if tipo else '',
                           'secciones': SECCIONES[clase]})
    return p


def recrear_instancias(sw, items, log, avisos, final=True, imp=None, copiar=None):
    """DB de instancia que no se pudieron copiar (típico: los de TON/TOF/TP/CTU… del S7-1200, como «T1»):
    se crean vacíos en el S7-1500 con el mismo nombre, número y tipo, que es lo que haría TIA Portal al llamar al temporizador."""
    import re
    quedan = []
    for it in items:
        of = it.get('of')
        if not of and os.path.isfile(it.get('file', '')):
            try:
                m = re.search(r'<InstanceOfName>([^<]+)</InstanceOfName>', open(it['file'], encoding='utf-8-sig').read())
                of = m.group(1) if m else None
            except Exception:
                pass
        if of: it['of'] = of
        cands = tipos_candidatos(it)
        if not cands:
            if final: avisos.append('No se pudo copiar el DB de instancia «%s»: %s' % (it['name'], it.get('err', '')))
            else: quedan.append(it)
            continue
        comp = grupo_destino(sw.BlockGroup, it['group']).Blocks
        try:
            if comp.Find(it['name']) is not None:
                continue
        except Exception:
            pass
        hecho = False; err = ''; probados = []
        # a) copiar y pegar desde el S7-1200 (copia maestra): así lo haría uno a mano y vale para TON/CTU
        if copiar is not None:
            try:
                copiar(it, comp); hecho = True
                log('  DB de instancia «%s» copiado del S7-1200 al S7-1500' % it['name'])
            except ConversionError as e:
                probados.append('copiar: %s' % e)
            except Exception as e:
                probados.append('copiar: ' + mensaje(e)[:200])
                if 'disposed' in str(e).lower(): raise
        # b) el XML exportado del propio S7-1200 (si se pudo exportar)
        if imp and not hecho and it.get('file') and os.path.isfile(it['file']):
            try:
                imp(comp, it); hecho = True
                log('  DB de instancia «%s» importado del XML del S7-1200' % it['name'])
            except Exception as e:
                probados.append('XML del 1200: ' + mensaje(e)[:160])
        for of in ([] if hecho else cands):
            for auto, num in ((False, it.get('num') or 1), (True, 1)):
                try:
                    comp.CreateInstanceDB(it['name'], auto, num, of)
                    log('  DB de instancia «%s» (%s) creado en el S7-1500' % (it['name'], of)); hecho = True; break
                except Exception as e:
                    err = mensaje(e)
            if hecho: break
        if not hecho: probados.append('CreateInstanceDB: ' + err[:160])
        of = cands[0]
        if not hecho and not final:
            quedan.append(it)
        elif not hecho:
            avisos.append('No se pudo crear el DB de instancia «%s» (%s). Intentos: %s. En TIA Portal: clic derecho sobre la llamada '
                          'al temporizador > «Crear DB de instancia» con el nombre «%s».' % (it['name'], of, ' | '.join(probados), it['name']))
    return quedan


# ------------------------------------------------------------------ conversión completa
def convertir(ruta_ap, cpu='1511', borrar_1200=False, log=print):
    t0 = time.time()
    ruta_ap = os.path.abspath(ruta_ap)
    if not os.path.isfile(ruta_ap) or not ruta_ap.lower().endswith(tuple('.ap%d' % v for v in range(13, 30))):
        raise ConversionError('Elige el archivo del proyecto de TIA Portal (.ap19).')
    nombre_cpu, tipo_cpu = CPUS.get(cpu, CPUS['1511'])

    SE = cargar_openness(log)
    from System.IO import FileInfo
    avisos = []
    log('Abriendo TIA Portal sin ventana (la primera vez pide permiso: «Sí a todo») …')
    try:
        tia = SE.TiaPortal(SE.TiaPortalMode.WithoutUserInterface)
    except Exception as e:
        if 'Siemens TIA Openness' in str(e) or 'Security' in type(e).__name__:
            raise GrupoOpennessError(TXT_GRUPO)
        raise ConversionError('No se pudo arrancar TIA Portal: %s' % mensaje(e))
    proyecto = None
    try:
        # 1) copia del proyecto completo: el original no se toca
        dir_orig = os.path.dirname(ruta_ap)
        dir_nuevo = dir_orig.rstrip('\\/') + '_1500'
        i = 2
        while os.path.exists(dir_nuevo):
            dir_nuevo = dir_orig.rstrip('\\/') + '_1500_%d' % i; i += 1
        log('Copiando el proyecto en ' + dir_nuevo + ' …')
        try:
            shutil.copytree(dir_orig, dir_nuevo)
        except Exception as e:
            raise ConversionError('No se pudo copiar el proyecto (¿está abierto en TIA Portal? ciérralo antes): %s' % e)
        ruta_copia = os.path.join(dir_nuevo, os.path.basename(ruta_ap))

        try:
            proyecto = tia.Projects.Open(FileInfo(ruta_copia))
        except Exception as e:
            log('  el proyecto es de una versión anterior: actualizándolo a V19 …')
            try:
                proyecto = tia.Projects.OpenWithUpgrade(FileInfo(ruta_copia))
            except Exception:
                raise ConversionError('No se pudo abrir el proyecto: %s' % mensaje(e))
        plcs = plcs_del_proyecto(SE, proyecto)
        log('CPUs en el proyecto: ' + (', '.join('%s (%s)' % (it.Name, orden_de(it).replace('OrderNumber:', '')) for _, it, _ in plcs) or 'ninguna'))
        origen = [p for p in plcs if es_1200(p[1])]
        if not origen:
            raise ConversionError('No encuentro ninguna CPU S7-1200 en el proyecto.')
        if len(origen) > 1:
            log('  hay %d S7-1200: convierto el primero (%s)' % (len(origen), origen[0][1].Name))
        dev12, it12, sw12 = origen[0]
        if any(str(d.Name) == NUEVO_NOMBRE for d, _, _ in plcs):
            raise ConversionError('El proyecto ya tiene un dispositivo «%s»: ¿ya estaba convertido?' % NUEVO_NOMBRE)

        log('Compilando el S7-1200 «%s» (para poder exportar los bloques) …' % sw12.Name)
        r = compilar(SE, sw12, log, 'S7-1200')
        if r and r[0].ErrorCount:
            avisos.append('El programa del S7-1200 ya tenía %d errores de compilación antes de convertir.' % r[0].ErrorCount)

        tmp = tempfile.mkdtemp(prefix='conv1200_')
        log('Exportando el programa del S7-1200 …')
        lista = exportar(SE, sw12, tmp, log, avisos)

        log('Añadiendo la %s («%s») …' % (nombre_cpu, NUEVO_NOMBRE))
        dev15 = crear_cpu(tia, proyecto, nombre_cpu, tipo_cpu, log)
        cpu15 = next(((it, s) for d, it, s in plcs_del_proyecto(SE, proyecto) if str(d.Name) == NUEVO_NOMBRE), None)
        if cpu15 is None:
            raise ConversionError('Se creó la CPU S7-1500 pero no encuentro su programa.')
        it15, sw15 = cpu15

        log('Configurando la protección (simulación, contraseñas y control de acceso) …')
        configurar_proyecto(proyecto, log, avisos)
        quitar_protecciones(it15, log, avisos)
        configurar_acceso(it15, log, avisos)

        log('Copiando en el S7-1500 …')
        importar(SE, sw15, lista, log, avisos, proyecto, sw12)

        log('Compilando el S7-1500 …')
        errores = []
        for obj, que in ((it15, 'S7-1500 (hardware)'), (sw15, 'S7-1500 (programa)')):
            r = compilar(SE, obj, log, que)
            if r: errores += r[1]

        if borrar_1200:
            log('Borrando el S7-1200 de la copia …')
            try: dev12.Delete()
            except Exception as e: avisos.append('No se pudo borrar el S7-1200: %s' % mensaje(e))

        proyecto.Save()
        shutil.rmtree(tmp, ignore_errors=True)

        # informe
        inf = os.path.join(dir_nuevo, 'Informe conversion 1200 a 1500.txt')
        with open(inf, 'w', encoding='utf-8') as f:
            f.write('Conversión S7-1200 → S7-1500  (%s)\n' % time.strftime('%Y-%m-%d %H:%M'))
            f.write('Proyecto original: %s\nCopia convertida:  %s\nNueva CPU: %s «%s»\n\n' % (ruta_ap, ruta_copia, nombre_cpu, NUEVO_NOMBRE))
            f.write('Exportados: %d tipos, %d tablas de variables, %d bloques\n\n' % (len(lista['tipos']), len(lista['tablas']), len(lista['bloques'])))
            f.write('AVISOS\n' + ('\n'.join('- ' + a for a in avisos) if avisos else '- ninguno') + '\n\n')
            f.write('COMPILACIÓN DEL S7-1500\n' + ('\n'.join(errores) if errores else '- sin errores ni avisos') + '\n\n')
            f.write('Siguiente paso: cargar el PLC_1500 en PLCSIM Advanced.\n')
        for a in avisos:
            log('  ⚠ ' + a)
        for e in errores[:40]:
            log(e)
        log('Hecho en %.0f s. Proyecto convertido: %s' % (time.time() - t0, ruta_copia))
        log('Informe: ' + inf)
        return ruta_copia, avisos, errores
    finally:
        try:
            if proyecto is not None: proyecto.Close()
        except Exception:
            pass
        try: tia.Dispose()
        except Exception: pass


# ------------------------------------------------------------------ ventana
def ventana():
    import tkinter as tk
    from tkinter import ttk, filedialog, scrolledtext, messagebox
    root = tk.Tk(); root.title('Convertir S7-1200 a S7-1500  v' + VERSION); root.geometry('760x520')
    f = ttk.Frame(root, padding=14); f.pack(fill='both', expand=True); f.columnconfigure(1, weight=1); f.rowconfigure(5, weight=1)
    ttk.Label(f, text='Convertir un proyecto de S7-1200 a S7-1500', font=('Segoe UI', 13, 'bold')).grid(row=0, column=0, columnspan=3, sticky='w')
    ttk.Label(f, text='Se crea una copia del proyecto con una CPU S7-1500 y el mismo programa. El original no se toca. '
                      'Cierra el proyecto en TIA Portal antes de empezar.', wraplength=700).grid(row=1, column=0, columnspan=3, sticky='w', pady=(4, 10))
    v_ruta = tk.StringVar(); v_cpu = tk.StringVar(value=CPUS['1511'][0]); v_borrar = tk.BooleanVar(value=False)
    ttk.Label(f, text='Proyecto (.ap19)').grid(row=2, column=0, sticky='w')
    ttk.Entry(f, textvariable=v_ruta).grid(row=2, column=1, sticky='we', padx=6)
    ttk.Button(f, text='Examinar…', command=lambda: v_ruta.set(filedialog.askopenfilename(filetypes=[('Proyecto TIA Portal', '*.ap*')]) or v_ruta.get())).grid(row=2, column=2)
    ttk.Label(f, text='CPU S7-1500').grid(row=3, column=0, sticky='w', pady=(6, 0))
    ttk.Combobox(f, textvariable=v_cpu, values=[c[0] for c in CPUS.values()], state='readonly', width=20).grid(row=3, column=1, sticky='w', padx=6, pady=(6, 0))
    ttk.Checkbutton(f, text='Quitar el S7-1200 de la copia (si no, quedan los dos)', variable=v_borrar).grid(row=4, column=1, sticky='w', padx=6, pady=(6, 0))
    txt = scrolledtext.ScrolledText(f, height=14, wrap='word', font=('Consolas', 9)); txt.grid(row=5, column=0, columnspan=3, sticky='nswe', pady=(10, 0))
    b = ttk.Button(f, text='▶  Convertir'); b.grid(row=6, column=0, columnspan=3, pady=(10, 0))

    def log(t):
        root.after(0, lambda: (txt.insert('end', t + '\n'), txt.see('end')))

    def tarea():
        cpu = next(k for k, c in CPUS.items() if c[0] == v_cpu.get())
        try:
            ruta, avisos, errores = convertir(v_ruta.get(), cpu, v_borrar.get(), log)
            msg = 'Proyecto convertido:\n%s\n\n' % ruta
            msg += ('Sin errores de compilación.' if not errores else 'Hay mensajes de compilación: mira el informe.')
            if avisos: msg += '\n\nHay avisos (mira el informe): alguno puede pedir un paso a mano.'
            root.after(0, lambda: messagebox.showinfo('Hecho', msg))
        except GrupoOpennessError as e:
            log('ERROR: ' + str(e)); root.after(0, lambda: ofrecer_grupo(messagebox))
        except ConversionError as e:
            log('ERROR: ' + str(e)); root.after(0, lambda: messagebox.showerror('No se pudo convertir', str(e)))
        except Exception as e:
            log('ERROR: ' + mensaje(e)); log(traceback.format_exc())
            root.after(0, lambda: messagebox.showerror('Error', mensaje(e)))
        finally:
            root.after(0, lambda: b.configure(state='normal'))

    def empezar():
        if not v_ruta.get():
            messagebox.showwarning('Falta el proyecto', 'Elige el archivo .ap19 del proyecto.'); return
        b.configure(state='disabled'); txt.delete('1.0', 'end')
        threading.Thread(target=tarea, daemon=True).start()
    b.configure(command=empezar)
    root.mainloop()


def autotest(ruta):
    """Prueba del .exe compilado: pythonnet carga y el módulo funciona (sin TIA Portal)."""
    try:
        import clr  # noqa: F401
        import System
        with open(ruta, 'w', encoding='utf-8') as f:
            f.write('OK pythonnet %s · conversor %s\n' % (System.Environment.Version, VERSION))
        return 0
    except Exception as e:
        with open(ruta, 'w', encoding='utf-8') as f:
            f.write('FALLO %s\n%s' % (e, traceback.format_exc()))
        return 1


if __name__ == '__main__':
    if '--autotest' in sys.argv:
        sys.exit(autotest(sys.argv[sys.argv.index('--autotest') + 1]))
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    if args:
        cpu = '1511'
        if '--cpu' in sys.argv:
            cpu = sys.argv[sys.argv.index('--cpu') + 1]; args = [a for a in args if a != cpu]
        try:
            convertir(args[0], cpu, '--borrar-1200' in sys.argv)
        except ConversionError as e:
            print('ERROR:', e); sys.exit(1)
    else:
        ventana()
