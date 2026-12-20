# Sala del simulador: varios alumnos a la vez

Todos los alumnos ven **la misma célula** (brazos UR3, Dobot CR5 y estaciones Festo MPS). Cada alumno **reserva** una o varias máquinas y la sala las **bloquea** para que no las coja otro. Cada máquina se programa como siempre: el UR3 con PolyScope o con su PLC por PROFINET, el CR5 con DobotStudio, las estaciones con GRAFCET o con **el TIA Portal / PLCSIM Advanced del propio alumno** (Puente PLCSIM). Las piezas pasan de la máquina de un alumno a la de otro, y dos PLC de alumnos distintos se pueden unir con un **acoplador PN/PN virtual**.

## Profesor

1. Descarga **[SalaSimulador.exe](https://github.com/asiersoto-wq/simulador-ur3/releases/download/sala-latest/SalaSimulador.exe)** (Windows, sin instalar nada) y ábrelo en un PC del aula. Si Windows (SmartScreen) avisa, «Más información › Ejecutar de todas formas». Si el firewall pregunta, **permite el acceso en redes privadas**.
2. La sala se abre sola en el puerto 8800 y muestra:
   - el **enlace para los alumnos**, por ejemplo `https://asiersoto-wq.github.io/simulador-ur3/?sala=192.168.1.10:8800` (también vale que abran `http://192.168.1.10:8800/`, que tiene un botón «Entrar en la sala»);
   - la **clave del profesor** (4 cifras; se puede cambiar).
3. Entra tú primero («Entrar como profesor», o el enlace + 👥 Sala › Clave del profesor). En la vista general, **✥ Mover equipos** coloca la célula como la del aula; cada cambio se publica a todos (o «Publicar mi distribución de la célula» en el panel 👥 Sala).
4. En la ventana de la sala ves qué alumno tiene cada máquina y puedes **liberar** una (por ejemplo, si un alumno se ha ido). En el panel 👥 Sala del simulador el profesor también puede liberar máquinas y abrir cualquiera para mirarla.

Con Python: `pip install websockets` y `python sala/servidor_sala.py --puerto 8800 --clave 1234` (o `python sala/sala_gui.py` para la ventana).

## Alumno

1. Abre el enlace del profesor en **Chrome o Edge**. Si el navegador pregunta si la página puede acceder a **dispositivos de tu red local**, pulsa **Permitir** (lo necesita para hablar con la sala y con el Puente PLCSIM).
2. Escribe tu nombre (botón 👥 Sala de la vista general, o el aviso abajo a la derecha).
3. En **Máquinas**, pulsa **Reservar** en la tuya. En la vista general verás ✔ tuya, 🔒 el nombre de quien la tiene o «libre». Solo se puede abrir el entorno de programación de las máquinas propias; las demás se ven moverse («solo ver»).
4. Prográmala como siempre. Para usar tu PLC: abre **PuentePLCSIM.exe** en tu PC, con **«Estaciones MPS y acopladores PN/PN de la sala»** marcado si tu máquina es una estación o si usas un acoplador. El puente solo manda a tu PLC las máquinas que **tú** has reservado.
5. **Soltar** deja la máquina libre. Si cierras o recargas la página, la reserva se guarda 90 s.

En la sala trabajas en un **espacio aparte** del navegador: tus programas de siempre no se tocan. «Traer mis programas a la sala» copia a la sala lo que tienes guardado fuera; «Salir de la sala» vuelve a tu simulador de siempre.

## Acoplador PN/PN virtual (dos PLC de alumnos)

Como el acoplador PN/PN de Siemens (6ES7158-3AD10-0XA0), que une dos redes PROFINET con dos controladores: lo que un PLC escribe en sus salidas aparece en las entradas del otro.

- Panel 👥 Sala › **Acopladores PN/PN**: elige tu máquina, la del compañero y el número de bytes (1–64) y pulsa **Crear**.
- Cada alumno pone **sus** direcciones (por defecto `%IB300…` y `%QB300…`). En TIA Portal no hace falta configurar nada en el hardware: PLCSIM Advanced recibe los bytes en esas direcciones. Si quieres que el proyecto se parezca al real, añade un acoplador PN/PN en la configuración de dispositivos con las mismas direcciones.
- `%QB300` de A → `%IB300` de B, y `%QB300` de B → `%IB300` de A. El panel muestra en vivo los bytes que van y vienen.
- Ejemplo: la estación de distribución (alumno A) avisa con `%Q300.0 := "pieza_lista"` y el robot (alumno B, programa en su PLC) espera `%I300.0` antes de ir a cogerla; B contesta con `%Q300.1` «pieza cogida».
- Va a través del servidor de la sala (unos 20–50 ms en la red del aula). Sirve para enclavamientos y avisos entre máquinas, no para tiempo real.

PLCSIM Advanced no hace PROFINET IO entre instancias, por eso el acoplador se simula así. Entre dos PLCSIM Advanced en PCs distintos también se puede usar comunicación abierta (TSEND_C/TRCV_C) o PUT/GET por la red real con el adaptador virtual en modo TCP/IP; eso no pasa por la sala.

## Cómo funciona

- Cada máquina la **simula el navegador de quien la tiene reservada**; manda su estado unas 20 veces por segundo y los demás la dibujan igual. Las máquinas sin reservar las simula el **anfitrión** (★ en la lista: el profesor, o si no hay profesor el primero que entró); así la línea sigue funcionando aunque no estén todas cogidas.
- Las piezas pasan de una máquina a otra (final de una cinta → principio de la siguiente, o un robot que coge de una estación y deja en otra) aunque las simulen navegadores distintos.
- La distribución de la célula es la que publica el profesor. Si tiene otras estaciones, la página del alumno se recarga una vez para ponerlas.

## Límites

- El cableado de E/S dentro del simulador (Instalación › Cableado) solo une máquinas del mismo alumno; entre alumnos se usa el acoplador PN/PN.
- Las piezas de la cámara del UR3 (mesa del robot 1) y los cubos del CR5 se ven, pero solo los mueve quien tiene esa máquina.
- El escáner de seguridad y la persona simulada son de cada navegador.
- Firefox no deja abrir `ws://` hacia la red local desde una página `https`: usad Chrome o Edge.
- Para una sala por internet (fuera del aula) hace falta `wss://` con certificado: `servidor_sala.py --cert … --key …`.

Código: `servidor_sala.py` (servidor), `sala_gui.py` (ventana), `../src/sala.js` y `../src/sala_boot.js` (página).
