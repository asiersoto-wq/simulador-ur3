# Simulador UR3 + Wrist Camera

Simulador 3D en el navegador de un robot colaborativo UR3 con una cámara Robotiq Wrist Camera en la muñeca. La interfaz de programación sigue el esquema de una consola de robot (teach pendant), sin logotipos ni marcas del fabricante. Es material de formación y el modelo está simplificado.

**Uso:** abre `index.html` en un navegador. No hace falta instalar nada; three.js se carga desde jsDelivr. También se puede publicar con GitHub Pages (Settings → Pages → rama `main`, carpeta raíz).

## Qué incluye
- Cinemática directa del UR3 con sus parámetros DH oficiales y cinemática inversa numérica. Las poses están en el sistema Base de la consola.
- Wrist Camera en la brida: sensor desplazado 35,7 mm, cono de visión, zona que ve sobre la mesa e imagen de la cámara. El campo es el del manual con UR3: de 100 × 75 a 360 × 270 mm.
- Pestañas Ejecutar, Programa, Instalación, Mover, E/S y Registro, con barra inferior de encendido, velocidad, play, paso a paso y stop.
- Árbol de programa con subir, bajar, deshacer, rehacer, cortar, copiar, pegar, eliminar y suprimir.
- Nodos:
  - **Básico:** Mover (MoveJ, MoveL y MoveP con velocidad y aceleración), Punto de paso (fijo, relativo o variable; parar o mezclar con radio; Hasta), Dirección + Hasta, Esperar, Ajustar, Mensaje, Detener, Comentario, Carpeta y Ajustar carga.
  - **Avanzado:** Bucle, SubProg, Asignación, Si / Sino si / Sino, Script, Evento, Hilo, Switch, Temporizador e Inicio.
  - **Plantillas:** Buscar, Fuerza, Paletizado, Seguimiento de cinta y Atornillado. Fuerza, Seguimiento de cinta y Atornillado no se simulan físicamente.
  - **URCaps:** Cam Locate (localiza piezas con un error de ±2 mm) y Pinza.
- Configuración de Cam Locate como en el asistente del URCap:
  - Asistente de enseñanza: posición de foto y selección del objeto con un clic en la imagen.
  - Pantalla «Probar / Modificar»: probar localización, umbral de detección (−/+), puntuación de detección, «Definir nueva posición» y «Guardar y cerrar».
  - Cada Cam Locate crea una característica (`snapshot_1`, …). Los Move con esa característica siguen a la pieza; los que usan Base, no.
  - Puntuación simulada: baja si cambia la distancia respecto a la enseñada, con la cámara inclinada, cerca del borde, si la pinza tapa la pieza o si hay otra pieza pegada.
  - Instalación → Wrist Camera muestra la imagen en directo con la puntuación de cada pieza.
- Pestañas E/S, Registro e Instalación con el aspecto de la consola:
  - E/S: entradas y salidas configurables, digitales, analógicas y de herramienta.
  - Registro: lecturas, carga de las articulaciones (valores simulados), registro por fecha con filtros y archivo de soporte.
  - Instalación: menú General, Seguridad, Características, Bus de campo, URCaps y Escena. Panel TCP con brida de herramienta, Home configurable y variables de instalación.
- PROFINET como en PolyScope 5.26 (Instalación > Bus de campo > PROFINET: Habilitar/Deshabilitar, LED, acción al perder la conexión) con el mismo formato de datos que los módulos del GSDML de Universal Robots: 480 bytes robot → PLC (estado, E/S, articulaciones, TCP, registros de salida) y 224 bytes PLC → robot (salidas con máscara, velocidad, registros de entrada). Registros booleanos, enteros y flotantes en URScript, en el nodo Ajustar y con acciones (iniciar, detener, pausar) en Configuración de E/S. Se prueba con un S7-1500 en S7-PLCSIM Advanced V6 a través de un puente local en Python. Ver [plcsim/README.md](plcsim/README.md).
- Segundo brazo opcional (Instalación > Escena > Robots). Se elige el brazo con un clic en la vista 3D o en la barra superior. Cada brazo tiene su programa, su instalación, sus E/S y su puerto PROFINET (8765 y 8766). En Cableado de E/S se conectan salidas de un robot a entradas del otro, o a 4 pulsadores y 4 luces de una botonera.
- Basado en el manual de usuario del UR3e (software 5.21): inicialización (Apagado, Inactivo, Normal; «No se puede continuar»), modo Automático/Manual, suma de control de seguridad, gestor de archivos (Nuevo/Abrir/Guardar de programa e instalación), menú con Ayuda, Acerca de (General/Versión/Legal), Ajustes (contraseñas de modo y seguridad) y Apagar robot. Seguridad con contraseña obligatoria, robot apagado mientras está desbloqueada, Aplicar y reiniciar / Revertir y confirmación en unidades SI; límites del robot (fábrica o personalizado, Normal/Reducido), límites articulares con muñeca 3 sin restricción, hasta 8 planos (Normal, Reducido, Activar modo reducido) dibujados en 3D, posición y dirección de la herramienta, E/S de seguridad que funcionan (parada de emergencia, parada de protección, reducido, modo, 3PE y salidas), hardware e inicio seguro; modo de recuperación. Ejecutar con variables (descripción y favoritas desde Programa e Instalación) y control Ejecutar/Pausa/Reanudar; «Mover robot a posición»; en Manual, ejecutar desde la selección. Mover con característica Vista, Home con «Auto», editor de pose y Freedrive con LED. Registro con infracciones y origen.
- Ajustado comparándolo con URSim 5.26 (sin copiar imágenes ni logotipos): ventana Primeros pasos al arrancar; Inicializar con los 5 pasos (Encendido, Arranque completo, Robot activo, Frenos liberados, Normal), botones ENCENDER/INICIAR y APAGAR y paneles Carga útil y Robot; suma de control de 8 cifras en dos filas; Nuevo…/Abrir…/Guardar…; Ejecutar con botones redondos (sin los de la barra inferior); Instalación con un solo grupo abierto y nuevo grupo Movimiento (Transición suave Dura/Suave, Versión de movimiento, Límites de movimiento); Seguridad con aviso PELIGRO, barra inferior «Contraseña de seguridad · Desbloquear · Bloquear · Aplicar», PROFIsafe, Tres posiciones, Inicio seguro con Sincronizar desde Home/Borrar, y valores por defecto de URSim (300 W / 25 kg·m/s / 400 ms / 500 mm / 1500 mm/s / 150 N; reducido 200/10/300/300/750/120; velocidades articulares 191/371 °/s; config_in[0,1] = Reinicio de protección).
- Varias piezas en la mesa (Instalación → Piezas), con un programa de ejemplo que hace Cam Locate y paletizado de 3 × 2.
- Interfaz en castellano, inglés y euskera (selector ES/EN/EU en la barra superior o en Ajustes > Preferencias). Los nombres que pone el usuario no se traducen.
- Importar programas de UR (Abrir… > Importar programa de UR): lee archivos `.urp` de PolyScope 5 (o el `.zip` que exporta el simulador) y los convierte en nodos del simulador: Move y puntos de paso fijos (con mezcla y parámetros propios), Esperar, Ajustar DO, Mensaje, Detener, Comentario, Carpeta, Bucle, Asignación, Si/Sino si/Sino, Script, Secuencia previa, Subprogramas e Hilos. Los nodos que no existen en el simulador se cambian por comentarios y se avisa.
- Puntos de paso enlazados como en PolyScope: en el panel del punto de paso, el botón de cadena enlaza el punto con otro (o con la posición Home de la instalación) eligiéndolo en el desplegable del nombre; volver a pulsarlo lo desenlaza y le da un nombre nuevo. El lápiz cambia el nombre (no admite nombres repetidos). Los puntos enlazados comparten la posición, el tipo queda bloqueado y se exportan e importan enlazados en el `.urp`.
- Exportar para el robot (Guardar… > Exportar para el robot UR, o botón en el nodo Programa): genera un programa `.urp` de PolyScope 5 y un `.script` de URScript para cargarlos en el robot con una memoria USB. El `.urp` usa nodos nativos (Move con puntos de paso fijos en ángulos articulares, Esperar, Ajustar DO, Mensaje, Detener, Comentario, Carpeta, Bucle, Asignación, Si/Sino si/Sino, Script, Secuencia previa, Subprogramas e Hilos); lo que necesita URCaps (Cam Locate, pinza Robotiq) o no existe en PolyScope sin ellos (paletizado del simulador, Dirección, Temporizador…) se exporta como Script y el diálogo lo avisa. Probado en URSim 5.26: el `.urp` se abre sin errores y se ejecuta, y el `.script` compila y llega a las mismas posiciones articulares. La instalación (TCP, carga, seguridad) no se exporta. En el artefacto de Claude se descarga un `.zip` con los dos archivos; en GitHub Pages se pueden bajar sueltos.

## Limitaciones
- No hay dinámica.
- Solo se detectan las colisiones con la mesa.
- Fuerza, Seguimiento de cinta y Atornillado se simplifican.
- El brazo usa los parámetros DH del UR3 (CB3). En un UR3e las mismas posiciones articulares dan un TCP unos 2 cm distinto; por eso el `.urp` y el `.script` guardan los puntos de paso como ángulos articulares.
- Hay un eje de la cámara configurable (de 0 a 30°) porque el manual no es claro sobre la «línea de visión a 30°».

## Código fuente
`src/` contiene las piezas con las que se genera `index.html`: `sh src/build3.sh <url de three.min.js> > index.html`. Hay que ejecutarlo desde `src/`.
