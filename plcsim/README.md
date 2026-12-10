# PROFINET con un S7-1500 en S7-PLCSIM Advanced V6

El simulador se comporta como el **dispositivo PROFINET E/S** de un robot UR con PolyScope 5. La pantalla es **Instalación > Bus de campo > PROFINET**, con Habilitar/Deshabilitar, el LED de estado y la acción del programa si se pierde la conexión. Los datos tienen el mismo formato que los módulos del archivo GSDML oficial de Universal Robots. Así, el programa que hagas en TIA Portal para el simulador sirve para un robot real.

El navegador no puede hablar PROFINET. Por eso `puente_plcsim.py` hace de robot: cada 20 ms escribe los 480 bytes del robot en las entradas de la CPU simulada y lee sus 224 bytes de salidas. Después se los pasa a la página por WebSocket (`ws://127.0.0.1:8765`).

```
Simulador (navegador)  ⇄  WebSocket  ⇄  puente_plcsim.py  ⇄  API de PLCSIM Advanced  ⇄  CPU S7-1500 simulada (%I / %Q)
```

## Archivos oficiales de Universal Robots (descárgalos tú)

Están en la [guía PROFINET de UR (artículo 20596)](https://www.universal-robots.com/articles/ur/interface-communication/profinet-how-to-guide-e-series/):

- **GSDML**: `GSDML-V2.45-UR-PROFIsafe-20251201.xml` ([zip](https://s3-eu-west-1.amazonaws.com/ur-support-site/160022/GSDML-V2.45-UR-PROFIsafe-20251201.xml.zip)). URSim no trae el GSDML.
- **Tipos de datos para S7-1200/1500**: `UR_datastruct.udt` ([descarga](https://s3-eu-west-1.amazonaws.com/ur-support-site/160022/UR_datastruct.udt)). Contiene los tipos `UR_T2O` y `UR_O2T`.
- **Mapa de bytes**: `pn-iomessage.pdf` ([descarga](https://s3-eu-west-1.amazonaws.com/ur-support-site/160022/pn-iomessage.pdf)).

## Módulos (slots del GSDML)

T2O = robot → PLC (entradas %I del PLC). O2T = PLC → robot (salidas %Q del PLC).

| Slot | Módulo | Bytes | Dirección con `--ib 100 --qb 100` | Simulado |
|---|---|---|---|---|
| 1 | T2O State | 32 | %IB100–131 | sí |
| 2 | T2O IO | 68 | %IB132–199 | sí |
| 3 | T2O Joints | 104 | %IB200–303 | sí |
| 4 | T2O TCP | 76 | %IB304–379 | sí (fuerza = 0) |
| 5 | T2O Bit Registers | 8 | %IB380–387 | sí |
| 6 | T2O Int Registers | 96 | %IB388–483 | sí |
| 7 | T2O Float Registers | 96 | %IB484–579 | sí |
| 8 | O2T IO | 24 | %QB100–123 | sí |
| 9 | O2T Reg 1 | 100 | %QB124–223 | sí |
| 10 | O2T Reg 2 | 100 | %QB224–323 | sí |
| 11 | PROFIsafe | — | — | no |
| 12 | Robot profile | 256/256 | — | no |
| 13 | T2O Auxiliary Robot Information | 88 | — | no |
| 14 | O2T Control | 40 | — | no |

Los datos son big-endian, como en S7. Los REAL son de 32 bits, aunque en el robot los registros flotantes sean de 64 bits. En los registros booleanos, el registro 0 es el bit 0 del primer byte.

## Datos principales

Desplazamientos dentro de `UR_T2O` y `UR_O2T` (súmales la dirección inicial).

**Robot → PLC (`UR_T2O`)**

| Byte | Dato | Tipo |
|---|---|---|
| 0, 1 | Versión del controlador (5, 26) | USInt |
| 4 | Modo del robot: 2 arrancando, 3 apagado, 5 inactivo, 7 en marcha (frenos liberados) | USInt |
| 16 | bit0 PW encendido, bit1 PR programa en marcha, bit2 TB freedrive | Bool |
| 20 | Fracción de velocidad | Real |
| 24 | Modo de seguridad: 1 normal, 2 reducido, 3 parada de protección, 4 recuperación, 5 parada de salvaguarda, 6 parada de emergencia | USInt |
| 28 | bit0 NO, bit1 RD, bit2 PS, bit3 RC, bit4 SS, bit5 SES, bit6 RES, bit7 ES | Bool |
| 32 / 33 | Entradas digitales DI0–7 / configurables CI0–7 | USInt |
| 34 / 35 | Salidas digitales DO0–7 / configurables CO0–7 | USInt |
| 100–123 | Posición de las 6 articulaciones [rad] | Real |
| 196–201 | Modo de cada articulación: 253 en marcha, 255 inactiva, 239 apagada | USInt |
| 204–224 | TCP X, Y, Z [m] y RX, RY, RZ [rad] (vector de rotación, sistema Base) | Real |
| 280–287 | Registros booleanos de salida 0–63 | Bool |
| 288–383 | Registros enteros de salida 0–23 | DInt |
| 384–479 | Registros flotantes de salida 0–23 | Real |

**PLC → robot (`UR_O2T`)**

| Byte | Dato | Tipo |
|---|---|---|
| 0 | bit0 SSM: usar la fracción de velocidad del PLC | Bool |
| 4 | Fracción de velocidad (0–1) | Real |
| 8 / 9 | Máscara de DO / de CO: solo se cambian las salidas con su bit a 1 | USInt |
| 10 / 11 | Valor de DO0–7 / CO0–7 | USInt |
| 12, 13, 16, 20 | Máscara y tipo de salidas analógicas, valor 0–1 | USInt / Real |
| 14 / 15 | Máscara / valor de las salidas de herramienta | USInt |
| 24–27 | Registros booleanos de entrada 0–31 | Bool |
| 28–75 | Registros enteros de entrada 0–11 | DInt |
| 76–123 | Registros flotantes de entrada 0–11 | Real |
| 124–127 | Registros booleanos de entrada 32–63 | Bool |
| 128–175 | Registros enteros de entrada 12–23 | DInt |
| 176–223 | Registros flotantes de entrada 12–23 | Real |

Como en el robot real, el PLC **no** escribe las entradas DI/CI: esas vienen del cableado. El PLC manda órdenes con los registros.

## En el robot (simulador)

- **Arrancar, parar o pausar desde el PLC:** en Instalación > General > Configuración de E/S elige la vista «Registro booleano de entrada». Asigna una acción a un registro, por ejemplo GP_bool_in[0] = Iniciar programa. Se dispara con el flanco de subida.
- **Leer en el programa:** en Esperar o Asignación usa `read_input_boolean_register(n)`, `read_input_integer_register(n)` o `read_input_float_register(n)`.
- **Escribir al PLC:** nodo Ajustar con el tipo «Registro booleano/entero/flotante de salida», o en un nodo Script `write_output_integer_register(n, valor)`. También hay versiones `boolean` y `float`.
- **Pérdida de conexión:** en la pantalla PROFINET elige Nada, Pausar o Detener para cada módulo.

Los registros 0–63 (booleanos) y 0–23 (enteros y flotantes) son los del bus de campo. Los superiores, hasta 127 y 47, existen en el robot pero no van por PROFINET.

## TIA Portal paso a paso

1. Crea un proyecto con una CPU S7-1500. En sus propiedades marca **Protección > Permitir la simulación** («Support simulation during block compilation»).
2. **Opciones > Administrar archivos de descripción de dispositivos (GSD)** e instala el GSDML de UR. En el catálogo aparece en *Otros dispositivos de campo > PROFINET IO > I/O > Universal Robots A/S > Collaborative Robot*.
3. Arrastra el robot a la vista de redes y conéctalo a la interfaz PROFINET de la CPU. Ponle como nombre de dispositivo el que aparece en el simulador (por defecto `ur3-sim`; puedes cambiarlo en la pantalla PROFINET).
4. En la vista de dispositivos inserta los módulos de los slots 1 a 10 en orden. Da direcciones seguidas que empiecen en %IB100 y %QB100: la tabla de la pantalla PROFINET del simulador muestra cuáles. Si usas otras direcciones, pon las mismas en la pantalla PROFINET y en el puente (`--ib`, `--qb` o `--modulos-e`/`--modulos-s`).
5. **Fuentes externas > Agregar nueva fuente externa** con `UR_datastruct.udt` y luego **Generar bloques**. Después crea dos variables en la tabla de variables: `Robot_E` de tipo `"UR_T2O"` en %I100.0 y `Robot_S` de tipo `"UR_O2T"` en %Q100.0.
6. Importa `Robot_ejemplo.scl` de esta carpeta de la misma forma y llama a la FB desde el OB1:
   ```
   "Robot_ejemplo_DB"(Marcha := ..., E := "Robot_E", S := "Robot_S");
   ```
7. En el panel de PLCSIM Advanced crea una instancia `PLC_robot` y pulsa **Start**. Carga el proyecto y pon la CPU en RUN. En PLCSIM el robot no existe en la red, así que la CPU puede indicar un error del dispositivo. Aun así, las entradas que escribe el puente llegan al programa.
8. En el PC (Python 3.9 o posterior, 64 bits):
   ```
   pip install websockets pythonnet
   python puente_plcsim.py --instancia PLC_robot --ib 100 --qb 100
   ```
   El puente busca la DLL de la API en `C:\Program Files (x86)\Common Files\Siemens\PLCSIMADV\API\<versión>\`. Si no la encuentra, indícala con `--dll`.
9. Abre el simulador desde [GitHub Pages](https://asiersoto-wq.github.io/simulador-ur3/) o desde el `index.html` descargado, no dentro de Claude. Ve a **Instalación > Bus de campo > PROFINET** y pulsa **Habilitar**. El LED se pone amarillo mientras espera al PLC y verde cuando la CPU está en RUN. Los datos se ven en vivo en **E/S > Externo > PROFINET**. Chrome puede pedir permiso para acceder a la red local.

Para probar sin PLC: `python puente_plcsim.py --modo demo`. En este modo:

- GP_bool_in[1] parpadea cada segundo.
- GP_int_in[0] cuenta los flancos de GP_bool_out[0].
- GP_int_in[1] vale GP_int_out[0] + 1.
- GP_float_in[0] es la Z del TCP en mm.

## Modo `db` (S7 PUT/GET, sin la API)

Usa un DB **no optimizado** con `UR_T2O` en los bytes 0–479 y `UR_O2T` en 480–703. La instancia tiene que estar en modo TCP/IP y la CPU tiene que permitir PUT/GET.

```
python puente_plcsim.py --modo db --ip 192.168.0.1 --db 100
```

## Dos robots

Cada brazo usa su propio puerto y su propio nombre de dispositivo. Arranca un puente por robot, cada uno con su instancia de PLCSIM (o con otras direcciones en la misma CPU):

```
python puente_plcsim.py --instancia PLC_robot                    # robot 1, ws://127.0.0.1:8765
python puente_plcsim.py --instancia PLC_robot2 --puerto 8766     # robot 2, ws://127.0.0.1:8766
```

## Qué no se simula

- PROFIsafe.
- Los módulos Robot profile, Auxiliary Robot Information y Control.
- El DCP y la asignación de nombre desde TIA: el nombre se pone a mano en el simulador.
- El tiempo de ciclo real de 1 ms: el puente trabaja a unos 20–40 ms.

## Seguridad

El puente solo escucha en `127.0.0.1` y solo acepta la página de GitHub Pages y archivos locales. Para otra web, usa `--origen https://...`.
