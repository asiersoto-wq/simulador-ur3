# Simular en PLCSIM Advanced

Dos programas para Windows (TIA Portal V19 + S7-PLCSIM Advanced V6.0). No necesitan Python.

- **SimularPLCSIM.exe** — con un clic: abre el proyecto de TIA Portal (si es de un S7-1200 lo convierte a S7-1500),
  lo prepara para simular y compila, crea y enciende la instancia de PLCSIM Advanced, carga el programa y la pone en RUN,
  abre TIA Portal online con el Main [OB1], arranca el puente (estaciones, puerto 8770) y abre el simulador web conectado.
  «Parar» apaga la instancia.
- **Convertir1200a1500.exe** — solo la conversión: copia el proyecto en «…_1500» con una CPU S7-1500 y el mismo programa.
  También activa las marcas de sistema y de ciclo en los mismos bytes que en el S7-1200 (FirstScan, Clock_1Hz…),
  añade al S7-1500 un módulo de entradas DI 16x24VDC HF y uno de salidas DQ 16x24VDC HF en las direcciones del 1200,
  y copia las alarmas de proceso (OB40) de las entradas. El puente las dispara en PLCSIM Advanced al cambiar la entrada.

Descarga: release [`simular-latest`](../../releases/tag/simular-latest).

## Requisitos del PC

- TIA Portal V19 con la opción **TIA Portal Openness** y S7-PLCSIM Advanced V6.0.
- El usuario de Windows en el grupo **Siemens TIA Openness**. Si no lo está, el programa lo detecta, lo añade
  (pide permiso de administrador) y propone cerrar sesión una vez para que Windows lo aplique.
- El simulador web (`Simulador Grafcet.html`) en la misma carpeta que el .exe, o elegido en la ventana.

Código: `lanzador_plcsim.py`, `convertir_1200_a_1500.py` y el puente `../plcsim/puente_plcsim.py`.
