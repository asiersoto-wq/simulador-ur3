# PROFINET con un S7-1500 en S7-PLCSIM Advanced V6

El simulador se comporta como el **dispositivo PROFINET E/S** de un robot UR con PolyScope 5. La pantalla es **Instalación > Bus de campo > PROFINET**, con Habilitar/Deshabilitar, el LED de estado y la acción del programa si se pierde la conexión. Los datos tienen el mismo formato que los módulos del archivo GSDML oficial de Universal Robots. Así, el programa que hagas en TIA Portal para el simulador sirve para un robot real.

El navegador no puede hablar PROFINET. Por eso el **Puente PLCSIM** (`PuentePLCSIM.exe`, o `puente_plcsim.py` con Python) hace de robot: cada 20 ms escribe los 480 bytes del robot en las entradas de la CPU simulada y lee sus 224 bytes de salidas. Después se los pasa a la página por WebSocket (`ws://127.0.0.1:8765`).

```
Simulador (navegador)  ⇄  WebSocket  ⇄  Puente PLCSIM  ⇄  API de PLCSIM Advanced  ⇄  CPU S7-1500 simulada (%I / %Q)
```

## Para los alumnos: Puente PLCSIM (sin Python)

**[Descargar PuentePLCSIM.exe](https://github.com/asiersoto-wq/simulador-ur3/releases/download/puente-latest/PuentePLCSIM.exe)** (Windows 10/11 de 64 bits, el mismo PC que PLCSIM Advanced). No hay que instalar nada: es un solo archivo.

1. Guarda `PuentePLCSIM.exe` donde quieras (por ejemplo en el escritorio) y ábrelo con doble clic.
   La primera vez Windows puede decir «Windows protegió su PC», porque el programa no está firmado. Pulsa **Más información > Ejecutar de todas formas**.
2. En TIA Portal carga el proyecto en la instancia de PLCSIM Advanced (por ejemplo `PLC_robot`) y pon la CPU en RUN.
3. En el Puente PLCSIM:
   - Deja marcado **PLCSIM Advanced**.
   - Escribe el nombre de la instancia o pulsa **Buscar** para elegirla de la lista.
   - Deja marcado **Usar las direcciones del simulador**.
   - Pulsa **Iniciar puente**.
4. Abre el simulador con el botón **Abrir el simulador** (o el `index.html` descargado). En el robot ve a **Instalación > Bus de campo > PROFINET**. Escribe la primera entrada %IB y la primera salida %QB que tienen los módulos en TIA Portal y pulsa **Habilitar**.
5. Las dos luces del Puente PLCSIM se ponen en verde:
   - **PLC**: conectado con la instancia y CPU en RUN (amarillo: CPU en STOP o buscando la instancia; rojo: error, el motivo sale al lado y en el registro).
   - **Simulador**: la página está conectada (amarillo: falta pulsar Habilitar en la página).

   El LED de la pantalla PROFINET del simulador también se pone en verde.

No cierres la ventana del puente mientras trabajes. El programa recuerda la configuración (se guarda en `%APPDATA%\PuentePLCSIM`).

Otras opciones de la ventana:

- **Idioma**: castellano, English o euskara.
- **Usar un segundo robot**: el robot 2 del simulador se conecta a `ws://127.0.0.1:8766`, normalmente con otra instancia (`PLC_robot2`).
- **S7 PUT/GET con un DB**: el modo `db` explicado más abajo (IP de la CPU y número de DB).
- **Prueba sin PLC**: comprueba que el simulador conecta, sin TIA Portal ni PLCSIM (ver «modo demo» más abajo).
- **Opciones avanzadas**: ruta de la DLL de la API si PLCSIM Advanced está instalado en otra carpeta, rack/slot del modo DB.

Si algo falla, el registro de la ventana lo explica. Los casos más habituales:

| Mensaje | Qué hacer |
|---|---|
| No hay ninguna instancia «…» en marcha | En el panel de PLCSIM Advanced crea la instancia con ese nombre y pulsa Start, o pulsa Buscar. |
| No encuentro PLCSIM Advanced en este PC | Instala PLCSIM Advanced V6, o indica la DLL en Opciones avanzadas. |
| Conectado, pero la CPU está en STOP | Pon la CPU en RUN desde TIA Portal o el panel de PLCSIM. |
| El puerto 8765 ya está ocupado | Ya hay otro puente abierto (quizá minimizado). Ciérralo. |
| El LED del simulador sigue en amarillo | Abre el simulador desde GitHub Pages o el `index.html` descargado (no dentro de Claude). Chrome puede pedir permiso para acceder a la red local: acéptalo. |

Algunos antivirus desconfían de los programas hechos con PyInstaller. Si lo borran, pide al profesor que lo añada a las excepciones o usa la versión de Python (paso 8 de abajo).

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
8. Abre `PuentePLCSIM.exe` y pulsa **Iniciar puente** (ver la sección de los alumnos). Con Python (3.9 o posterior, 64 bits) es lo mismo:
   ```
   pip install -r requirements.txt
   python puente_plcsim.py --instancia PLC_robot
   ```
   El puente busca la DLL de la API en `C:\Program Files (x86)\Common Files\Siemens\PLCSIMADV\API\<versión>\`. Si no la encuentra, indícala con `--dll`. Sin `--ib`/`--qb` toma las direcciones de la pantalla PROFINET del simulador; con ellas, las fijas tú (por ejemplo `--ib 200 --qb 200`).
9. Abre el simulador desde [GitHub Pages](https://asiersoto-wq.github.io/simulador-ur3/) o desde el `index.html` descargado, no dentro de Claude. Ve a **Instalación > Bus de campo > PROFINET** y pulsa **Habilitar**. El LED se pone amarillo mientras espera al PLC y verde cuando la CPU está en RUN. Los datos se ven en vivo en **E/S > Externo > PROFINET**. Chrome puede pedir permiso para acceder a la red local.

Para probar sin PLC: **Prueba sin PLC** en la ventana, o `python puente_plcsim.py --modo demo`. En este modo:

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

Cada brazo usa su propio puerto y su propio nombre de dispositivo. En la ventana marca **Usar un segundo robot**. Con Python, arranca un puente por robot, cada uno con su instancia de PLCSIM (o con otras direcciones en la misma CPU):

```
python puente_plcsim.py --instancia PLC_robot                    # robot 1, ws://127.0.0.1:8765
python puente_plcsim.py --instancia PLC_robot2 --puerto 8766     # robot 2, ws://127.0.0.1:8766
```

## Qué no se simula

- PROFIsafe.
- Los módulos Robot profile, Auxiliary Robot Information y Control.
- El DCP y la asignación de nombre desde TIA: el nombre se pone a mano en el simulador.
- El tiempo de ciclo real de 1 ms: el puente trabaja a unos 20–40 ms.

## Cómo se hace el .exe

`puente_gui.py` es la ventana (tkinter) y usa `puente_plcsim.py`. El workflow [`.github/workflows/puente-exe.yml`](../.github/workflows/puente-exe.yml) lo compila con PyInstaller en Windows cada vez que cambia algo en `plcsim/`. Después prueba el `.exe` (`PuentePLCSIM.exe --autotest salida.txt`: carga .NET y snap7 y hace un intercambio en modo demo) y lo sube a la release [`puente-latest`](https://github.com/asiersoto-wq/simulador-ur3/releases/tag/puente-latest). También se puede lanzar a mano desde la pestaña Actions (*Run workflow*).

Para compilarlo en un PC con Windows:

```
pip install -r requirements.txt pyinstaller
pyinstaller --onefile --windowed --name PuentePLCSIM --icon puente.ico --add-data "puente.ico;." --collect-all pythonnet --collect-all clr_loader --collect-all snap7 puente_gui.py
```

## Seguridad

El puente solo escucha en `127.0.0.1` y solo acepta la página de GitHub Pages y archivos locales. Para otra web, usa `--origen https://...`.

## Estaciones MPS de Festo

El simulador tiene la **estación de distribución/cinta 8034566** (MPS-D). Se abre con el botón **MPS** de la cabecera o con un clic en la estación. En **Control** se elige quién la maneja: el GRAFCET de la página, un **PLC** (TIA Portal + PLCSIM Advanced) o **Manual**.

Igual que en la estación real, el PLC solo ve sus entradas y salidas: 16 entradas (byte 0 = estación, byte 1 = pupitre) y 16 salidas. El Puente PLCSIM las copia cada 20 ms:

```
Estación (navegador)  ⇄  ws://127.0.0.1:8770  ⇄  Puente PLCSIM  ⇄  API de PLCSIM Advanced  ⇄  %IB n, n+1 / %QB m, m+1
```

### Direcciones (tabla de ocupación de contactos del manual 8034662)

| PLC (con %IB0/%QB0) | Festo | Símbolo | Significado | SysLink |
|---|---|---|---|---|
| %I0.0 | I0 | B_inicio | Pieza al inicio de la cinta (delante del separador) | 13 |
| %I0.1 | I1 | B_medio | Pieza en posición intermedia (donde entrega el almacén) | 14 |
| %I0.2 | I2 | B_fin_libre | La pieza **no** está al final de la cinta (barrera de luz) | 15 |
| %I0.3 | I3 | — | libre | 16 |
| %I0.4 | I4 | Corredera_atras | Corredera retraída | 17 |
| %I0.5 | I5 | Corredera_delante | Corredera extendida | 18 |
| %I0.6 | I6 | Almacen_vacio | Almacén vacío | 19 |
| %I0.7 | I7 | Sig_lista | Estación siguiente lista (*señal del simulador*) | 20 |
| %I1.0 | — | Marcha | Pupitre: MARCHA (NA) | — |
| %I1.1 | — | Paro | Pupitre: PARO (NC, 0 = pulsado) | — |
| %I1.2 | — | Auto | Pupitre: llave AUTO/MAN (1 = automático) | — |
| %I1.3 | — | Rearme | Pupitre: REARME | — |
| %I1.5 | — | Seta | Parada de emergencia (1 = desenclavada; el manual la puentea al bit 1.5) | — |
| %Q0.0 | Q0 | Cinta_adelante | Cinta avanza | 1 |
| %Q0.1 | Q1 | Cinta_atras | Cinta retrocede (con Q0.0 a la vez: parada rápida del controlador de motor) | 2 |
| %Q0.2 | Q2 | Separador | Avance del separador (retiene la pieza) | 3 |
| %Q0.4 | Q4 | Corredera | Avance de la corredera (válvula 5/2 monoestable) | 5 |
| %Q0.7 | Q7 | Lista | Estación lista para recibir (*señal del simulador*) | 8 |
| %Q1.0 | — | L_marcha | Piloto de MARCHA | — |
| %Q1.1 | — | L_rearme | Piloto de REARME | — |
| %Q1.2 / %Q1.3 | — | L_Q1 / L_Q2 | Pilotos Q1 y Q2 | — |

### Estación Pick&Place (8034567)

Por defecto en **%IB2/%IB3** y **%QB2/%QB3** (se puede cambiar en la pestaña PLC / PROFINET). El byte del pupitre es igual que en la distribución. Ejemplo: `PickPlace_ejemplo.scl`.

| Dirección | Manual | Símbolo | Significado |
|---|---|---|---|
| %I2.0 | I0 | B_inicio | Pieza (carcasa) al inicio de la cinta |
| %I2.1 | I1 | B_medio | Pieza delante del separador |
| %I2.2 | I2 | B_fin_libre | La pieza **no** está al final de la cinta |
| %I2.3 | I3 | Sig_lista | Estación siguiente lista (*señal del simulador*) |
| %I2.4 | I4 | Brazo_atras | Corredera retraída (sobre la rampa) |
| %I2.5 | I5 | Brazo_delante | Corredera extendida (sobre la cinta) |
| %I2.6 | I6 | Ventosa_arriba | Ventosa arriba |
| %I2.7 | I7 | Pieza_aspirada | Presostato de vacío |
| %Q2.0 | Q0 | Cinta_adelante | Cinta avanza |
| %Q2.1 | Q1 | Cinta_atras | Cinta retrocede |
| %Q2.2 | Q2 | Separador | Separador extendido (retiene la pieza) |
| %Q2.3 | Q3 | Lista | Estación lista para recibir (*señal del simulador*) |
| %Q2.4 | Q4 | Retraer_brazo | Retraer corredera (válvula biestable) |
| %Q2.5 | Q5 | Avanzar_brazo | Avanzar corredera (válvula biestable) |
| %Q2.6 | Q6 | Bajar_ventosa | Bajar ventosa |
| %Q2.7 | Q7 | Vacio | Vacío |

### Estación de separación

Por defecto en **%IB4/%IB5**, **%IW6** (sensor de distancia analógico, 0–10 V = 0…27648) y **%QB4/%QB5**. Ejemplo: `Separacion_ejemplo.scl`.

| Dirección | Manual | Símbolo | Significado |
|---|---|---|---|
| %I4.0 | I0 | B_inicio | Pieza al inicio de la cinta 1 |
| %I4.1 | I1 | B_medio | Pieza delante del tope |
| %I4.2 | I2 | B_fin_libre | NO hay pieza al final de la cinta 1 (punto de recogida) |
| %I4.3 | I3 | Sensor_distancia | Sensor de distancia, salida de conmutación (1 = carcasa con inserto) |
| %I4.4 | I4 | Cinta2_inicio | Pieza al inicio de la cinta 2 (barrera de luz) |
| %I4.5 | I5 | Cinta2_fin | Pieza al final de la cinta 2 |
| %I4.7 | — | Sig_lista | Estación siguiente lista (*señal del simulador*) |
| %IW6 | AIn0 | — | Sensor de distancia, salida analógica |
| %Q4.0 / %Q4.1 | Q0 / Q1 | Cinta_adelante / Cinta_atras | Cinta 1 |
| %Q4.2 | Q2 | Desviador | Avance del desviador (a la cinta 2) |
| %Q4.3 | Q3 | Tope | Activar el tope |
| %Q4.4 / %Q4.5 | Q4 / Q5 | Cinta2_adelante / Cinta2_atras | Cinta 2 |
| %Q4.7 | — | Lista | Estación lista para recibir (*señal del simulador*) |

### Estación de clasificación

Por defecto en **%IB8/%IB9** y **%QB8/%QB9**. Ejemplo: `Clasificacion_ejemplo.scl`. Roja → rampa del principio (desviador 1), metálica → rampa del centro (desviador 2), negra → rampa del final.

| Dirección | Manual | Símbolo | Significado |
|---|---|---|---|
| %I8.0 | I0 | B_inicio | Pieza al inicio de la cinta (barrera de horquilla) |
| %I8.1 | I1 | Desviador1_fuera | Desviador 1 extendido |
| %I8.2 | I2 | Rampa_llena | Rampa llena (barrera réflex sobre las tres rampas) |
| %I8.3 | I3 | Desviador2_fuera | Desviador 2 extendido |
| %I8.4 | I4 | Pieza_detectada | Pieza en el módulo de detección |
| %I8.5 | I5 | No_negra | Pieza no negra (óptico: roja o metálica) |
| %I8.6 | I6 | Metalica | Pieza metálica (inductivo) |
| %Q8.0 | Q0 | Cinta_adelante | Cinta avanza |
| %Q8.1 | Q1 | Desviador1 | Extender el desviador 1 |
| %Q8.2 | Q2 | Desviador2 | Extender el desviador 2 |
| %Q8.3 | Q3 | Retirar_tope | Retirar el tope (deja pasar la pieza) |
| %Q8.7 | — | Lista | Estación lista para recibir (*señal del simulador*) |

### Estación de medición

Por defecto en **%IB10/%IB11**, **%IW12** (sensor de distancia analógico, 0–10 V = 0…27648) y **%QB10/%QB11**. Ejemplo: `Medicion_ejemplo.scl`. Mide la altura en la mesa de medición: con inserto, correcta (sigue al final de la cinta); sin inserto, demasiado baja (a la rampa).

| Dirección | Manual | Símbolo | Significado |
|---|---|---|---|
| %I10.0 | I0 | B_inicio | Pieza al inicio de la cinta |
| %I10.1 | I1 | B_medio | Pieza en el tope |
| %I10.2 | I2 | B_fin_libre | NO hay pieza al final de la cinta |
| %I10.3 | I3 | Altura_ok | Sensor de distancia, salida de conmutación (1 = altura correcta) |
| %I10.4 | I4 | Pinza_abierta | Pinza abierta |
| %I10.5 | I5 | Pinza_arriba | Pinza arriba |
| %I10.6 | I6 | En_cinta | Módulo giratorio en la cinta |
| %I10.7 | I7 | En_mesa | Módulo giratorio en la mesa de medición |
| %I11.4 | — | Sig_lista | Estación siguiente lista (*señal del simulador*; el byte 0 está lleno) |
| %IW12 | AIn0 | — | Sensor de distancia, salida analógica |
| %Q10.0 / %Q10.1 | Q0 / Q1 | Cinta_adelante / Cinta_atras | Cinta |
| %Q10.2 | Q2 | Expulsor | Separador eléctrico (expulsa a la rampa) |
| %Q10.3 | Q3 | Tope | Activar el tope |
| %Q10.4 | Q4 | Abrir_pinza | Abrir la pinza |
| %Q10.5 | Q5 | Bajar_pinza | Bajar la pinza |
| %Q10.6 | Q6 | Girar_a_mesa | Girar a la mesa de medición |
| %Q10.7 | — | Lista | Estación lista para recibir (*señal del simulador*) |

### Paso a paso

1. En TIA Portal, en la CPU 1512C-1 PN, abre las propiedades de la **DI 16/DQ 16** integrada y pon la dirección inicial de entradas y de salidas en **0**. Así valen las direcciones de Festo. Si usas otra CPU, una ET 200SP u otras direcciones, escribe las tuyas en la pestaña **PLC / PROFINET** de la estación. (Los módulos del robot UR empiezan en 200 y no se pisan.)
2. Importa `Distribucion_ejemplo.scl` (Fuentes externas > Agregar nueva fuente externa > Generar bloques) y llámalo desde el OB1 como dice su cabecera. Hace lo mismo que el GRAFCET de ejemplo.
3. Carga el programa en la instancia de PLCSIM Advanced y pon la CPU en RUN.
4. En `PuentePLCSIM.exe` marca **Estaciones MPS** y pulsa **Iniciar puente**. Las estaciones usan la instancia del robot 1, o la que tengan escrita en la pestaña PLC / PROFINET (así cada estación puede tener su PLC).
5. En el simulador: **MPS > Control: PLC** y marca **Conectar con el Puente PLCSIM**. El estado pasa a «PLC conectado».
6. Mete piezas en el almacén, pulsa **REARME** y después **MARCHA** en el pupitre (en la vista 3D o en los botones de debajo).

Con Python: `python puente_plcsim.py --instancia PLC_robot --mps` (robot y estaciones) o `--solo-mps`.

Protocolo (por si quieres hacer otro puente): la página manda `{"t":"hola","kind":"mps","st":[{"id":"M1","inst":"","ib":0,"qb":0,"ni":2,"nq":2}]}` y cada vez que cambian las entradas `{"t":"out","st":{"M1":[IB0,IB1]}}`; el puente contesta `{"t":"in","st":{"M1":[QB0,QB1]}}` y `{"t":"info","ok":true,"txt":"…","cpu":"RUN"}`.

### Maestro IO-Link en las estaciones (v36)

En la pestaña **IO-Link** de cada estación se monta un maestro IO-Link (4 u 8 puertos) con sensores capacitivos e inductivos, columnas luminosas, indicadores RGB o pilotos de 24 V. Para el PLC el maestro es un módulo más, con sus propias direcciones (por defecto **%IB400…/%QB400…** en la estación 1, **%IB440…** en la 2, etc.; se cambian en la pestaña). El puente lo trata como una estación más (aparece en su lista como «<estación> · IO-Link»), así que en TIA Portal no hay que configurar nada: se leen y escriben esas direcciones.

| Byte | Entradas (%IB) | Salidas (%QB) |
|---|---|---|
| +0 | PQI: bit k = el puerto X(k+1) tiene datos IO-Link válidos | DQ: pin 4 de los puertos en modo DQ (bit k = X(k+1)) |
| +1 | DI: pin 4 de los puertos en modo DI (SIO) | — |
| +2+4k, +3+4k | Sensor del puerto X(k+1): valor de proceso, INT 0…1000 (se lee con %IW) | Luz del puerto X(k+1): bit 0 rojo · 1 ámbar · 2 verde · 3 azul · 4 blanco · 5 zumbador · 6 intermitente (RGB: bit 0 rojo · 1 verde · 2 azul · 6 intermitente) |
| +4+4k | Sensor: bit 0 SSC1, bit 1 SSC2 | — |

Con el «ejemplo» de la pestaña en la estación 1: columna en **%QB402**, capacitivo en **%IW406** / **%I408.0** / **%I408.1**, inductivo en **%IW410** / **%I412.0**, RGB en **%QB414**. Ejemplo: `IOLink_ejemplo.scl`. Esta distribución de bytes es la del simulador; con un maestro real se añade su GSDML, se elige la longitud de datos de cada puerto y la de cada dispositivo se mira en su IODD.

El PLC de prueba del puente (`--modo demo`) pone las luces de los maestros IO-Link en verde cuando algún sensor da SSC1 y en ámbar intermitente si no. El puente acepta hasta 32 módulos (estaciones, maestros IO-Link y acopladores); los puentes anteriores, 16.

## Sala: acopladores PN/PN entre alumnos (v35)

En la sala del aula ([../sala/README.md](../sala/README.md)) cada alumno simula su máquina con su propio PLCSIM. Un **acoplador PN/PN virtual** une dos PLC: el simulador lo manda al puente como una «estación» más del puerto 8770, con `ni`/`nq` bytes en las direcciones que el alumno elige (por defecto `%IB300`/`%QB300`). Marca **«Estaciones MPS y acopladores PN/PN de la sala»** en `PuentePLCSIM.exe` aunque tu máquina sea un robot. En la sala el puente solo recibe las estaciones que ha reservado ese alumno.
