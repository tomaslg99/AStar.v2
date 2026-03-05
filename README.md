# A* NAVIGATOR - 8-BIT PATHFINDING SYSTEM

Sistema de navegacion autonoma con algoritmo A*.
Interfaz grafica de escritorio con estetica retro 8-bit.
Un unico archivo Python sin dependencias externas.

---

## Requisitos

- Python 3.10 o superior
- tkinter (incluido en Python por defecto, no requiere pip install)

Para comprobar que tienes tkinter disponible:

```bash
python -m tkinter
```

Si se abre una ventana pequeña, esta listo.

---

## Como ejecutar

```bash
python astar_navigator.py
```

O desde Visual Studio Code: abre el archivo y pulsa el boton Run (triangulo verde) o usa F5.

No hace falta instalar nada, levantar ningun servidor ni abrir el navegador.

---

## Controles

| Accion               | Como                                                  |
|----------------------|-------------------------------------------------------|
| Colocar inicio       | Selecciona INICIO en el pincel, luego click en celda  |
| Colocar destino      | Selecciona DESTINO en el pincel, luego click en celda |
| Pintar una celda     | Click sobre el mapa                                   |
| Pintar varias celdas | Click y arrastra sobre el mapa                        |
| Ejecutar algoritmo   | Panel derecho > EJECUTAR                              |
| Comparar los tres    | Panel derecho > COMPARAR LOS 3                        |
| Cargar escenario 1   | Boton [1] o tecla 1                                   |
| Cargar escenario 2   | Boton [2] o tecla 2                                   |
| Cargar escenario 3   | Boton [3] o tecla 3                                   |
| Crear mapa nuevo     | Introduce tamano N en el spinbox y pulsa CREAR MAPA   |
| Limpiar mapa         | Boton LIMPIAR TODO                                    |

---

## Tipos de celda

| Tipo   | Coste    | Descripcion                   |
|--------|----------|-------------------------------|
| LIBRE  | 1.0      | Calle normal, transitable     |
| MURO   | infinito | Edificio, no transitable      |
| LENTO  | 3.0      | Zona de obras o trafico denso |
| RAPIDO | 0.5      | Autopista o via rapida        |

El coste diagonal multiplica el coste base por sqrt(2), reflejando la distancia real recorrida.

---

## Algoritmos disponibles

**A* (A-Star)**

Busqueda informada que combina el coste real acumulado con una estimacion heuristica.
Es el mas eficiente porque descarta ramas que no pueden llevar a la solucion optima.

```
f(n) = g(n) + h(n)

g(n) = coste real desde el inicio hasta n
h(n) = estimacion heuristica de n al destino
f(n) = estimacion del coste total del camino
```

**Dijkstra**

Igual que A* pero con h(n) = 0. Garantiza la solucion optima pero explora mas nodos
al no tener informacion sobre la direccion del destino.

**BFS (Breadth-First Search)**

Exploracion en anchura sin costes ni heuristica. Encuentra el camino con menos pasos,
no necesariamente el de menor coste. Util como referencia de comparacion.

---

## Heuristicas (solo para A*)

| Heuristica | Formula           | Apta para 8 direcciones |
|------------|-------------------|-------------------------|
| Euclidiana | sqrt(dr^2 + dc^2) | Si - recomendada        |
| Chebyshev  | max(dr, dc)       | Si                      |
| Manhattan  | dr + dc           | No - sobreestima        |

Se recomienda la heuristica Euclidiana porque nunca sobreestima el coste restante,
lo que garantiza que A* encuentre siempre la ruta optima.

---

## Escenarios predefinidos

**Escenario 1 - Sin obstaculos**

Mapa 12x12 vacio. Demuestra el movimiento diagonal puro: A* traza
la diagonal perfecta de esquina a esquina.

**Escenario 2 - Laberinto**

Mapa 15x15 con muros verticales y horizontales con huecos estrategicos.
Fuerza al algoritmo a encontrar caminos con giros y rodeos.

**Escenario 3 - Costes variables**

Mapa 15x15 con autopista diagonal (coste 0.5), zona de obras en el centro (coste 3)
y varios edificios. Demuestra que A* prefiere rodear las obras y usar la autopista
aunque implique mas pasos.

---

## Tabla comparativa

Al pulsar COMPARAR LOS 3, los tres algoritmos se ejecutan sobre el mismo mapa
y los resultados aparecen en la tabla del panel derecho:

| Columna | Descripcion                                        |
|---------|----------------------------------------------------|
| Coste   | Coste total acumulado del camino encontrado        |
| Pasos   | Numero de celdas del camino sin contar el inicio   |
| Expl.   | Nodos explorados durante la busqueda               |
| ms      | Tiempo de ejecucion en milisegundos                |

Los valores resaltados en verde son el mejor resultado de esa columna.
A* normalmente explora entre 2 y 5 veces menos nodos que Dijkstra y BFS.

---

## Estructura del codigo

El archivo esta organizado en cinco bloques:

**Paleta de colores y fuentes**
Todas las constantes visuales en un diccionario central para facil modificacion.

**GridMap**
Clase que representa el mapa como una matriz NxN. Gestiona tipos de celda,
costes de movimiento y validacion de coordenadas.

**Algoritmos**
Implementacion desde cero de A*, Dijkstra y BFS con soporte de 8 direcciones.
Incluye heapq nativo de Python y las tres heuristicas.

**Escenarios**
Funcion que construye los tres mapas de prueba predefinidos.

**AStarApp**
Clase principal de tkinter. Gestiona la ventana, el canvas, los paneles,
los eventos del raton y la animacion frame a frame del camino.

---

## Detalles de implementacion

- Movimiento en 8 direcciones: horizontal, vertical y diagonal
- Animacion del camino celda a celda con velocidad proporcional a la longitud
- Los nodos explorados se muestran como puntos verdes sobre el mapa
- Las flechas de direccion se dibujan sobre el camino encontrado
- Texturas pixel-art por tipo de celda: ladrillos para muros, rayas para obras, lineas para autopista
- Notificaciones flotantes que aparecen y desaparecen automaticamente

---

## Referencias

- Hart, Nilsson y Raphael (1968). A Formal Basis for the Heuristic Determination of Minimum Cost Paths. IEEE Transactions on Systems Science and Cybernetics.
- Russell y Norvig (2020). Artificial Intelligence: A Modern Approach, 4th ed. Pearson.
- Amit Patel. Introduction to A*. https://www.redblobgames.com/pathfinding/a-star/introduction.html
