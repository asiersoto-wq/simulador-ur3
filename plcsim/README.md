# Comunicación con S7-PLCSIM Advanced V6

El simulador web intercambia datos con un PLC simulado en **S7-PLCSIM Advanced V6.0** (TIA Portal V19). El navegador no puede hablar PROFINET, así que `puente_plcsim.py` hace de dispositivo del robot. Cada 20 ms escribe los datos del robot en las entradas del PLC y lee sus salidas. Después se los pasa a la página por WebSocket (`ws://127.0.0.1:8765`).

```
Simulador (navegador)  ⇄  WebSocket  ⇄  puente_plcsim.py  ⇄  API de PLCSIM Advanced  ⇄  CPU simulada (%I / %Q)
```

Es una simulación del intercambio cíclico de E/S, no una pila PROFINET real: no hay archivo GSDML ni dispositivo en la vista de red. En el PLC los datos aparecen en la imagen de proceso, igual que los de un dispositivo PROFINET.

## Requisitos (en el PC con PLCSIM Advanced)

- Windows con S7-PLCSIM Advanced V6.0 y TIA Portal.
- Python 3.9 o posterior (64 bits).
- `pip install websockets pythonnet`
- Solo para el modo `db`: `pip install python-snap7`

## Pasos (modo `api`, recomendado)

1. En TIA Portal, crea una CPU S7-1500. En sus propiedades marca **Protección > Permitir la simulación** («Support simulation during block compilation»).
2. Importa `Robot_ejemplo.scl` (Fuentes externas > Generar bloques) y llama a la FB desde el OB1. También puedes usar directamente las direcciones de la tabla.
3. En el panel de PLCSIM Advanced, crea una instancia con el nombre `PLC_robot` (modo PLCSIM o TCP/IP) y pulsa **Start**.
4. Carga el proyecto en la instancia y ponla en RUN.
5. Arranca el puente:
   ```
   python puente_plcsim.py --instancia PLC_robot
   ```
   Busca la DLL de la API en `C:\Program Files (x86)\Common Files\Siemens\PLCSIMADV\API\<versión>\`. Si está en otro sitio, indícalo con `--dll`.
6. Abre el simulador desde GitHub Pages (https://asiersoto-wq.github.io/simulador-ur3/) o desde el `index.html` descargado.
7. Ve a **Instalación > Bus de campo > PROFINET (PLCSIM)** y pulsa **Conectar**. Los datos se ven en vivo en **E/S > Externo**.

La versión del simulador que se abre dentro de Claude no puede conectarse con el PC. Chrome puede preguntar si la página puede acceder a dispositivos de la red local; responde que sí.

Para probar sin PLC: `python puente_plcsim.py --modo demo`. En este modo:

- DI0 parpadea cada segundo.
- El registro de entrada 0 cuenta los flancos de DO0.
- El registro de entrada 1 es el registro de salida 0 + 1.

## Modo `db` (comunicación S7 PUT/GET)

Úsalo si prefieres un bloque de datos en vez de la imagen de proceso:

- La instancia en modo **TCP/IP** (adaptador virtual de PLCSIM) con una IP.
- **Permitir acceso PUT/GET** en la CPU.
- Un DB100 **no optimizado** de 48 bytes, por ejemplo `Array[0..47] of Byte`:
  - bytes 0–23: robot → PLC;
  - bytes 24–47: PLC → robot (mismo orden que la tabla).

```
python puente_plcsim.py --modo db --ip 192.168.0.1 --db 100
```

## Mapa de datos (24 bytes en cada sentido, enteros INT big-endian como en S7)

### Robot → PLC (por defecto %IB100…%IB123)

| Byte | Dato |
|---|---|
| 100 | DO0–DO7 del robot (bit 0 = DO0) |
| 101 | Salidas configurables CO0–CO7 |
| 102 | bit0 TDO0, bit1 TDO1, bit2 programa en marcha, bit3 en pausa, bit4 pieza en la pinza, bit5 pinza cerrada, bit6 robot encendido, bit7 fallo |
| 103 | Contador de vida (cambia en cada envío) |
| 104–111 | Registros de salida 0–3 (INT). El robot los escribe con `write_output_integer_register(n, valor)` en un nodo Script |
| 112–117 | TCP X, Y, Z en décimas de mm (INT) |
| 118 | Velocidad del robot (%) |
| 119 | bit0 Cam Locate encontró pieza, bit1 hay una pieza localizada en la imagen |
| 120 | Piezas en la mesa |
| 121 | Puntuación del último Cam Locate (%) |

### PLC → robot (por defecto %QB100…%QB123)

| Byte | Dato |
|---|---|
| 100 | DI0–DI7 del robot. En los programas: `get_standard_digital_in(n)` |
| 101 | Entradas configurables CI0–CI7: `get_configurable_digital_in(n)` |
| 102 | Órdenes por flanco: bit0 arrancar/reanudar, bit1 pausa, bit2 parar, bit3 rearmar fallo. Bits 4–7 son los registros booleanos 0–3: `read_input_boolean_register(n)` |
| 103 | Velocidad 5–100 %; 0 no la cambia |
| 104–111 | Registros de entrada 0–3 (INT): `read_input_integer_register(n)` |

Las direcciones de inicio se cambian con `--ib` y `--qb`.

## Ejemplos en el programa del robot

- **Esperar el permiso del PLC:** nodo Esperar con la expresión `get_standard_digital_in(0)`.
- **Mandar al PLC las piezas cogidas:** nodo Script con `write_output_integer_register(0, piezas_cogidas)`.
- **Leer un dato del PLC:** nodo Asignación con `n = read_input_integer_register(0)`.

## Seguridad

El puente solo escucha en `127.0.0.1` y solo acepta la página de GitHub Pages y archivos locales. Para otra web, usa `--origen https://...`.

## Dos robots

Si añades el robot 2 (Instalación > Escena > Robots), cada brazo usa su propio puerto. Arranca un puente por robot, cada uno con su instancia de PLCSIM:

```
python puente_plcsim.py --instancia PLC_robot                    # robot 1, ws://127.0.0.1:8765
python puente_plcsim.py --instancia PLC_robot2 --puerto 8766     # robot 2, ws://127.0.0.1:8766
```

Así, más adelante, los dos PLC pueden intercambiar datos entre ellos (por ejemplo con PUT/GET o I-Device) y coordinar los dos brazos.
