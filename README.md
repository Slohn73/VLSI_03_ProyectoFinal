# Robot Móvil Seguidor de Luz con Evasión de Obstáculos - Proyecto Final

**Universidad Nacional Autónoma de México (UNAM) – Facultad de Ingeniería**
Diseño Digital VLSI, Grupo 03
Semestre: 2027-1
Profesor: Ing. Karol Joshua Martínez Rosete

### Integrantes:
* Alvarez Salgado Eduardo Antonio
* Cortés Guillén Pável Francisco
* Gómez Meza Jorge Angel
* Ponce de León Reyes Bruno

---

## Descripción del Proyecto

El objetivo principal de este proyecto es diseñar e implementar un robot móvil autónomo controlado íntegramente mediante una tarjeta **FPGA** (programada en VHDL), sin el uso de microcontroladores.

El robot está diseñado para desplazarse dentro de una arena de 1 m x 1.7 m con dimensiones máximas de 20 cm x 20 cm x 20 cm. Su tarea consiste en localizar una fuente luminosa (meta) y avanzar hacia ella de manera autónoma, esquivando los obstáculos en su camino y recuperándose en caso de quedar atascado.

---

## Herramientas Utilizadas

* **Lenguaje de Descripción de Hardware:** VHDL
* **Síntesis y Simulación:** Quartus Prime Lite
* **Control de Versiones:** Git y GitHub

---

## Estructura del repositorio

```text
├── src/                      # Códigos fuente en VHDL de los módulos del robot
├── docs/            # Diagramas, datasheets y reporte
├── Robot_Movil_Proyecto.qpf  # Archivo principal del proyecto en Quartus Prime Lite
├── Robot_Movil_Proyecto.qsf  # Configuración del proyecto y asignación de pines de la FPGA
├── .gitignore                # Exclusión de archivos temporales y de compilación
└── README.md                 # Descripción general e instrucciones del proyecto
```

---

## Instrucciones para reproducir el proyecto

### 1. Clonar el repositorio
Descargar el proyecto ejecutando:

```bash
git clone https://github.com/Slohn73/VLSI_03_ProyectoFinal
```

### 2. Compilar y programar la FPGA en Quartus Prime Lite
1. Abrir **Quartus Prime Lite** y seleccionar **File > Open Project...** para cargar el archivo `.qpf`.
2. En el panel **Project Navigator**, verificar que todos los archivos fuente en VHDL de `src/` estén cargados y que la entidad principal esté definida como *Top-Level Entity*.
3. Ejecutar la compilación completa en **Processing > Start Compilation** para generar el archivo de programación (`.pof`).
4. Conectar la tarjeta FPGA por USB, abre **Tools > Programmer**, verifica que aparezca el archivo `.pof` generado y presiona **Start** para cargar el diseño en la memoria de la tarjeta.

### 3. Montaje y calibración en hardware
1. Realizar las conexiones físicas entre la FPGA, los 5 sensores de luz (LDR), los 6 sensores ultrasónicos (HC-SR04), el driver de puente H y los motores DC.
2. Verificar que la alimentación de potencia de los motores esté separada de los niveles lógicos de 3.3 V de la FPGA, manteniendo una tierra común (`GND`).
3. Calibrar los potenciómetros de los módulos LDR bajo la iluminación del entorno de prueba para evitar falsas detecciones con luz ambiental antes de iniciar el recorrido en la arena.