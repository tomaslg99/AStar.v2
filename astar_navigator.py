"""
astar_navigator.py
==================
Sistema de navegacion autonoma con algoritmo A*.
Estetica 8-bit / retro.

Ejecutar:
    python astar_navigator.py

Requiere solo la libreria estandar de Python (tkinter incluido).
No necesita pip install ni localhost.
"""

import tkinter as tk
from tkinter import ttk, messagebox
import heapq
import math
import time
from collections import deque


# ══════════════════════════════════════════════════════════════
#  PALETA DE COLORES  (inspirada en NES / Game Boy Color)
# ══════════════════════════════════════════════════════════════

C = {
    "bg":        "#080810",
    "panel":     "#0d0d1a",
    "border":    "#2a2a4a",
    "green":     "#00ff88",
    "green2":    "#00cc66",
    "cyan":      "#00e5ff",
    "yellow":    "#ffee00",
    "red":       "#ff2255",
    "purple":    "#cc00ff",
    "white":     "#dde0ff",
    "gray":      "#44446a",
    "gray2":     "#222233",

    # Celdas del mapa
    "cell_free":     "#141e14",
    "cell_blocked":  "#0a0a0a",
    "cell_slow":     "#1e1400",
    "cell_fast":     "#001408",
    "cell_path":     "#0a2050",
    "cell_explored": "#0a140a",
    "cell_start":    "#440010",
    "cell_goal":     "#220044",
    "cell_grid":     "#1a1a2a",
}

FONT_TITLE  = ("Courier New", 10, "bold")
FONT_LABEL  = ("Courier New", 8,  "bold")
FONT_SMALL  = ("Courier New", 7)
FONT_MONO   = ("Courier New", 9,  "bold")
FONT_BIG    = ("Courier New", 13, "bold")


# ══════════════════════════════════════════════════════════════
#  MODELO DEL MAPA
# ══════════════════════════════════════════════════════════════

CELL_COST = {0: 1.0, 1: math.inf, 2: 3.0, 3: 0.5}
CELL_LABEL = {0: "LIBRE", 1: "MURO", 2: "LENTO x3", 3: "RAPIDO x0.5"}


class GridMap:
    MIN, MAX = 5, 30

    def __init__(self, n: int):
        n = int(n)
        if not (self.MIN <= n <= self.MAX):
            raise ValueError(f"Tamano debe estar entre {self.MIN} y {self.MAX}.")
        self.n = n
        self.grid = [[0] * n for _ in range(n)]

    def set_cell(self, r, c, t):
        if not self.in_bounds(r, c):
            raise ValueError(f"({r},{c}) fuera del mapa.")
        if t not in CELL_COST:
            raise ValueError(f"Tipo invalido: {t}")
        self.grid[r][c] = t

    def reset(self):
        self.grid = [[0] * self.n for _ in range(self.n)]

    def in_bounds(self, r, c):
        return 0 <= r < self.n and 0 <= c < self.n

    def is_blocked(self, r, c):
        return self.grid[r][c] == 1

    def move_cost(self, r, c, diagonal=False):
        base = CELL_COST[self.grid[r][c]]
        return base * (math.sqrt(2) if diagonal else 1.0)

    def validate(self, r, c, label="Posicion"):
        if not self.in_bounds(r, c):
            raise ValueError(f"{label} ({r},{c}) fuera del mapa.")
        if self.is_blocked(r, c):
            raise ValueError(f"{label} ({r},{c}) esta bloqueada.")


# ══════════════════════════════════════════════════════════════
#  ALGORITMOS
# ══════════════════════════════════════════════════════════════

DIRS = [
    (-1, 0, False), (1, 0, False), (0, -1, False), (0, 1, False),
    (-1,-1, True),  (-1, 1, True), (1, -1, True),  (1, 1, True),
]


def _reconstruct(came_from, node):
    path = []
    while node in came_from:
        path.append(node)
        node = came_from[node]
    path.append(node)
    return path[::-1]


def _result(path, cost, explored, ms, algo):
    if path is None:
        return dict(found=False, path=[], cost=None, steps=0,
                    explored=explored, n_explored=len(explored),
                    ms=round(ms, 2), algo=algo)
    return dict(found=True, path=path, cost=round(cost, 3),
                steps=len(path) - 1, explored=explored,
                n_explored=len(explored), ms=round(ms, 2), algo=algo)


# ── Heuristicas ────────────────────────────────────────────

def h_euclidean(a, b):
    return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)

def h_chebyshev(a, b):
    return max(abs(a[0]-b[0]), abs(a[1]-b[1]))

def h_manhattan(a, b):
    return abs(a[0]-b[0]) + abs(a[1]-b[1])

HEURISTICS = {"Euclidiana": h_euclidean, "Chebyshev": h_chebyshev, "Manhattan": h_manhattan}


# ── A* ────────────────────────────────────────────────────

def run_astar(gmap, start, goal, heuristic="Euclidiana"):
    h = HEURISTICS.get(heuristic, h_euclidean)
    t0 = time.perf_counter()
    heap = []
    came_from = {}
    g = {start: 0.0}
    explored = []
    heapq.heappush(heap, (h(start, goal), 0.0, start))

    while heap:
        f, gc, cur = heapq.heappop(heap)
        if gc > g.get(cur, math.inf):
            continue
        explored.append(cur)
        if cur == goal:
            return _result(_reconstruct(came_from, cur), g[goal],
                           explored, (time.perf_counter()-t0)*1000, "A*")
        for dr, dc, diag in DIRS:
            nb = (cur[0]+dr, cur[1]+dc)
            if not gmap.in_bounds(*nb) or gmap.is_blocked(*nb):
                continue
            new_g = g[cur] + gmap.move_cost(*nb, diag)
            if new_g < g.get(nb, math.inf):
                g[nb] = new_g
                came_from[nb] = cur
                heapq.heappush(heap, (new_g + h(nb, goal), new_g, nb))

    return _result(None, math.inf, explored, (time.perf_counter()-t0)*1000, "A*")


# ── Dijkstra ──────────────────────────────────────────────

def run_dijkstra(gmap, start, goal):
    t0 = time.perf_counter()
    heap = [(0.0, start)]
    came_from = {}
    g = {start: 0.0}
    explored = []

    while heap:
        gc, cur = heapq.heappop(heap)
        if gc > g.get(cur, math.inf):
            continue
        explored.append(cur)
        if cur == goal:
            return _result(_reconstruct(came_from, cur), g[goal],
                           explored, (time.perf_counter()-t0)*1000, "Dijkstra")
        for dr, dc, diag in DIRS:
            nb = (cur[0]+dr, cur[1]+dc)
            if not gmap.in_bounds(*nb) or gmap.is_blocked(*nb):
                continue
            new_g = g[cur] + gmap.move_cost(*nb, diag)
            if new_g < g.get(nb, math.inf):
                g[nb] = new_g
                came_from[nb] = cur
                heapq.heappush(heap, (new_g, nb))

    return _result(None, math.inf, explored, (time.perf_counter()-t0)*1000, "Dijkstra")


# ── BFS ───────────────────────────────────────────────────

def run_bfs(gmap, start, goal):
    t0 = time.perf_counter()
    queue = deque([(start, [start])])
    visited = {start}
    explored = []
    g = {start: 0.0}

    while queue:
        cur, path = queue.popleft()
        explored.append(cur)
        if cur == goal:
            for i in range(1, len(path)):
                pr, pc = path[i-1]; cr, cc = path[i]
                diag = abs(cr-pr) == 1 and abs(cc-pc) == 1
                g[(cr, cc)] = g.get((pr, pc), 0.0) + gmap.move_cost(cr, cc, diag)
            return _result(path, g[goal],
                           explored, (time.perf_counter()-t0)*1000, "BFS")
        for dr, dc, _ in DIRS:
            nb = (cur[0]+dr, cur[1]+dc)
            if gmap.in_bounds(*nb) and not gmap.is_blocked(*nb) and nb not in visited:
                visited.add(nb)
                queue.append((nb, path + [nb]))

    return _result(None, math.inf, explored, (time.perf_counter()-t0)*1000, "BFS")


# ══════════════════════════════════════════════════════════════
#  ESCENARIOS PREDEFINIDOS
# ══════════════════════════════════════════════════════════════

def build_scenario(sid):
    if sid == 1:
        return GridMap(12)

    elif sid == 2:
        n, gmap = 15, GridMap(15)
        for r in range(n):
            if r != 3:  gmap.set_cell(r, 4, 1)
            if r != 8:  gmap.set_cell(r, 9, 1)
            if r != 12: gmap.set_cell(r, 12, 1)
        for c in range(3, 9):
            if c != 6: gmap.set_cell(7, c, 1)
        return gmap

    elif sid == 3:
        gmap = GridMap(15)
        for i in range(6, 14):
            gmap.set_cell(i, i-4, 3)
        for r in range(5, 10):
            for c in range(5, 10):
                gmap.set_cell(r, c, 2)
        for r, c in [(2,2),(2,3),(3,2),(10,12),(11,12),(12,12)]:
            gmap.set_cell(r, c, 1)
        return gmap

    raise ValueError(f"Escenario {sid} no existe.")


# ══════════════════════════════════════════════════════════════
#  INTERFAZ GRAFICA (tkinter)
# ══════════════════════════════════════════════════════════════

class AStarApp(tk.Tk):

    CELL_PX  = 36   # tamaño de cada celda en píxeles
    ANIM_MS  = 30   # ms entre frames de animacion

    def __init__(self):
        super().__init__()
        self.title("A* NAVIGATOR  —  8-BIT PATHFINDING SYSTEM")
        self.configure(bg=C["bg"])
        self.resizable(True, True)

        # Estado
        self.gmap    = GridMap(15)
        self.start   = (0, 0)
        self.goal    = (14, 14)
        self.path    = []
        self.explored = []
        self.tool    = tk.StringVar(value="1")   # tipo de celda a pintar
        self.algo    = tk.StringVar(value="A*")
        self.heur    = tk.StringVar(value="Euclidiana")
        self.painting = False
        self._anim_queue = []
        self._anim_after = None

        self._build_ui()
        self._draw_map()

    # ── Construccion de la UI ─────────────────────────────

    def _build_ui(self):
        # Barra de titulo simulada
        self._build_header()

        # Contenedor central
        center = tk.Frame(self, bg=C["bg"])
        center.pack(fill=tk.BOTH, expand=True)

        self._build_left_panel(center)
        self._build_canvas(center)
        self._build_right_panel(center)

        # Footer
        self._build_footer()

    def _build_header(self):
        hdr = tk.Frame(self, bg=C["panel"], height=48)
        hdr.pack(fill=tk.X)
        hdr.pack_propagate(False)

        tk.Frame(hdr, bg=C["green"], width=4).pack(side=tk.LEFT, fill=tk.Y)

        tk.Label(hdr, text=">>", bg=C["panel"], fg=C["green"],
                 font=FONT_BIG).pack(side=tk.LEFT, padx=(10, 4), pady=6)

        left_hdr = tk.Frame(hdr, bg=C["panel"])
        left_hdr.pack(side=tk.LEFT, pady=6)
        tk.Label(left_hdr, text="A* NAVIGATOR", bg=C["panel"], fg=C["green"],
                 font=FONT_TITLE).pack(anchor=tk.W)
        tk.Label(left_hdr, text="AUTONOMOUS PATHFINDING SYSTEM v1.0",
                 bg=C["panel"], fg=C["gray"], font=FONT_SMALL).pack(anchor=tk.W)

        right_hdr = tk.Frame(hdr, bg=C["panel"])
        right_hdr.pack(side=tk.RIGHT, padx=14)
        tk.Label(right_hdr, text="SISTEMA: LISTO", bg=C["panel"],
                 fg=C["cyan"], font=FONT_SMALL).pack(anchor=tk.E)
        tk.Label(right_hdr, text="INSERT COIN TO PLAY", bg=C["panel"],
                 fg=C["gray"], font=FONT_SMALL).pack(anchor=tk.E)

        tk.Frame(hdr, bg=C["green"], height=3).pack(side=tk.BOTTOM, fill=tk.X)

    def _build_footer(self):
        ftr = tk.Frame(self, bg=C["panel"], height=26)
        ftr.pack(fill=tk.X, side=tk.BOTTOM)
        ftr.pack_propagate(False)
        tk.Frame(ftr, bg=C["border"], height=2).pack(side=tk.TOP, fill=tk.X)
        tk.Label(ftr, text="CLICK: pintar celda  |  DRAG: pintar varias  |  [1..3]: escenarios",
                 bg=C["panel"], fg=C["gray"], font=FONT_SMALL).pack(side=tk.LEFT, padx=12)
        self.lbl_coords = tk.Label(ftr, text="COORDS: [0, 0]",
                                   bg=C["panel"], fg=C["cyan"], font=FONT_SMALL)
        self.lbl_coords.pack(side=tk.LEFT, padx=20)
        tk.Label(ftr, text="A* NAVIGATOR 2025  —  AUTONOMOUS VEHICLE SYSTEMS",
                 bg=C["panel"], fg=C["green2"], font=FONT_SMALL).pack(side=tk.RIGHT, padx=12)

    # ── Panel izquierdo ───────────────────────────────────

    def _build_left_panel(self, parent):
        lp = tk.Frame(parent, bg=C["panel"], width=210)
        lp.pack(side=tk.LEFT, fill=tk.Y, padx=0)
        lp.pack_propagate(False)
        tk.Frame(lp, bg=C["border"], width=2).pack(side=tk.RIGHT, fill=tk.Y)

        # Config mapa
        s = self._section(lp, "CONFIG MAPA")
        tk.Label(s, text="TAMANO N x N (5-30)", bg=C["panel"],
                 fg=C["gray"], font=FONT_SMALL).pack(anchor=tk.W)
        self.inp_n = tk.Spinbox(s, from_=5, to=30, width=6,
                                bg=C["bg"], fg=C["cyan"],
                                buttonbackground=C["border"],
                                font=FONT_LABEL, bd=0,
                                highlightthickness=1,
                                highlightbackground=C["border"],
                                highlightcolor=C["cyan"])
        self.inp_n.delete(0, tk.END)
        self.inp_n.insert(0, "15")
        self.inp_n.pack(anchor=tk.W, pady=(2, 6))
        self._btn(s, "► CREAR MAPA",    C["green"],  self._create_map)
        self._btn(s, "✕ LIMPIAR TODO",  C["red"],    self._reset_map, small=True)

        # Escenarios
        s = self._section(lp, "ESCENARIOS")
        self._btn(s, "[1] SIN OBSTACULOS",   C["cyan"], lambda: self._load_scenario(1), small=True)
        self._btn(s, "[2] LABERINTO",         C["cyan"], lambda: self._load_scenario(2), small=True)
        self._btn(s, "[3] COSTES VARIABLES",  C["cyan"], lambda: self._load_scenario(3), small=True)

        # Pincel
        s = self._section(lp, "PINCEL")
        tools = [
            ("s", "INICIO",       C["red"]),
            ("g", "DESTINO",      C["purple"]),
            ("0", "LIBRE",        C["white"]),
            ("1", "MURO",         C["red"]),
            ("2", "LENTO x3",     C["yellow"]),
            ("3", "RAPIDO x0.5",  C["green"]),
        ]
        grid_f = tk.Frame(s, bg=C["panel"])
        grid_f.pack(fill=tk.X)
        for i, (val, lbl, col) in enumerate(tools):
            rb = tk.Radiobutton(
                grid_f, text=lbl, variable=self.tool, value=val,
                bg=C["bg"], fg=col, selectcolor=C["border"],
                activebackground=C["border"], activeforeground=col,
                font=FONT_SMALL, bd=1, relief=tk.FLAT,
                highlightthickness=1, highlightbackground=C["border"],
                indicatoron=False, width=9, pady=4,
            )
            rb.grid(row=i//2, column=i%2, padx=2, pady=2, sticky=tk.W+tk.E)

        # Leyenda
        s = self._section(lp, "LEYENDA")
        legends = [
            (C["cell_free"],     C["green2"],  "LIBRE — coste x1"),
            (C["cell_blocked"],  "#333",       "MURO — no transitable"),
            (C["cell_slow"],     C["yellow"],  "LENTO — coste x3"),
            (C["cell_fast"],     C["green"],   "RAPIDO — coste x0.5"),
            (C["cell_path"],     C["cyan"],    "CAMINO OPTIMO"),
            (C["cell_explored"], C["green2"],  "NODO EXPLORADO"),
            (C["cell_start"],    C["red"],     "INICIO"),
            (C["cell_goal"],     C["purple"],  "DESTINO"),
        ]
        for bg, border, text in legends:
            row = tk.Frame(s, bg=C["panel"])
            row.pack(anchor=tk.W, pady=1)
            sq = tk.Canvas(row, width=12, height=12,
                           bg=bg, highlightthickness=1,
                           highlightbackground=border)
            sq.pack(side=tk.LEFT, padx=(0, 6))
            tk.Label(row, text=text, bg=C["panel"],
                     fg=C["gray"], font=FONT_SMALL).pack(side=tk.LEFT)

    # ── Canvas del mapa ───────────────────────────────────

    def _build_canvas(self, parent):
        frame = tk.Frame(parent, bg=C["bg"])
        frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=10, pady=10)

        n  = self.gmap.n
        px = self.CELL_PX
        self.canvas = tk.Canvas(
            frame,
            width=n * px, height=n * px,
            bg=C["cell_grid"],
            highlightthickness=2,
            highlightbackground=C["border"],
            cursor="crosshair",
        )
        self.canvas.pack(expand=True)

        self.canvas.bind("<Button-1>",        self._on_click)
        self.canvas.bind("<B1-Motion>",       self._on_drag)
        self.canvas.bind("<ButtonRelease-1>", lambda e: setattr(self, "painting", False))
        self.canvas.bind("<Motion>",          self._on_motion)

        # Teclas de escenario
        self.bind("1", lambda e: self._load_scenario(1))
        self.bind("2", lambda e: self._load_scenario(2))
        self.bind("3", lambda e: self._load_scenario(3))

    # ── Panel derecho ─────────────────────────────────────

    def _build_right_panel(self, parent):
        rp = tk.Frame(parent, bg=C["panel"], width=250)
        rp.pack(side=tk.RIGHT, fill=tk.Y)
        rp.pack_propagate(False)
        tk.Frame(rp, bg=C["border"], width=2).pack(side=tk.LEFT, fill=tk.Y)

        # Algoritmo
        s = self._section(rp, "ALGORITMO")
        tk.Label(s, text="SELECCION", bg=C["panel"],
                 fg=C["gray"], font=FONT_SMALL).pack(anchor=tk.W)
        for algo in ("A*", "Dijkstra", "BFS"):
            col = {"A*": C["green"], "Dijkstra": C["cyan"], "BFS": C["yellow"]}[algo]
            tk.Radiobutton(
                s, text=algo, variable=self.algo, value=algo,
                bg=C["bg"], fg=col, selectcolor=C["border"],
                activebackground=C["border"], activeforeground=col,
                font=FONT_LABEL, bd=1, relief=tk.FLAT,
                highlightthickness=1, highlightbackground=C["border"],
                indicatoron=False, width=10, pady=3,
                command=self._toggle_heuristic,
            ).pack(anchor=tk.W, pady=2, fill=tk.X)

        self.heur_frame = tk.Frame(s, bg=C["panel"])
        self.heur_frame.pack(fill=tk.X, pady=(4, 0))
        tk.Label(self.heur_frame, text="HEURISTICA", bg=C["panel"],
                 fg=C["gray"], font=FONT_SMALL).pack(anchor=tk.W)
        for h in ("Euclidiana", "Chebyshev", "Manhattan"):
            tk.Radiobutton(
                self.heur_frame, text=h, variable=self.heur, value=h,
                bg=C["bg"], fg=C["white"], selectcolor=C["border"],
                activebackground=C["border"], activeforeground=C["white"],
                font=FONT_SMALL, bd=1, relief=tk.FLAT,
                highlightthickness=1, highlightbackground=C["border"],
                indicatoron=False, width=10, pady=2,
            ).pack(anchor=tk.W, pady=1, fill=tk.X)

        self._btn(s, "► EJECUTAR",    C["green"],  self._solve, pady=6)
        self._btn(s, "⇌ COMPARAR LOS 3", C["yellow"], self._compare, small=True)

        # Resultados
        s = self._section(rp, "RESULTADOS")
        self.stat_vars = {}
        stats = [
            ("algo",     "ALGORITMO"),
            ("found",    "RUTA HALLADA"),
            ("cost",     "COSTE TOTAL"),
            ("steps",    "PASOS"),
            ("explored", "NODOS EXPL."),
            ("time",     "TIEMPO"),
        ]
        for key, label in stats:
            row = tk.Frame(s, bg=C["panel"])
            row.pack(fill=tk.X, pady=1)
            tk.Frame(row, bg=C["border"], height=1).pack(fill=tk.X, side=tk.BOTTOM)
            tk.Label(row, text=label, bg=C["panel"],
                     fg=C["gray"], font=FONT_SMALL, width=12, anchor=tk.W).pack(side=tk.LEFT)
            var = tk.StringVar(value="---")
            col = C["green"] if key in ("found", "cost") else C["cyan"]
            tk.Label(row, textvariable=var, bg=C["panel"],
                     fg=col, font=FONT_LABEL, anchor=tk.E).pack(side=tk.RIGHT)
            self.stat_vars[key] = var

        # Tabla comparativa
        s = self._section(rp, "COMPARATIVA")
        cols = ("Algo", "Coste", "Pasos", "Expl.", "ms")
        self.tree = ttk.Treeview(s, columns=cols, show="headings", height=4)
        style = ttk.Style()
        style.theme_use("default")
        style.configure("Treeview",
                        background=C["bg"],
                        foreground=C["white"],
                        fieldbackground=C["bg"],
                        font=FONT_SMALL,
                        rowheight=18)
        style.configure("Treeview.Heading",
                        background=C["panel"],
                        foreground=C["yellow"],
                        font=FONT_SMALL,
                        relief="flat")
        style.map("Treeview", background=[("selected", C["border"])])
        for col in cols:
            self.tree.heading(col, text=col)
            self.tree.column(col, width=42, anchor=tk.CENTER)
        self.tree.column("Algo", width=60)
        self.tree.pack(fill=tk.X)

        # Teoria
        s = self._section(rp, "TEORIA A*")
        teoria = (
            "f(n) = g(n) + h(n)",
            "",
            "g(n) = coste real acumulado",
            "h(n) = estimacion heuristica",
            "f(n) = estimacion total",
            "",
            "DIAGONAL: coste x sqrt(2)",
            "",
            "8 DIRECCIONES:",
            "↑ ↓ ← → ↖ ↗ ↙ ↘",
        )
        for line in teoria:
            col = C["cyan"] if line.startswith("f(") else C["gray"]
            tk.Label(s, text=line, bg=C["panel"],
                     fg=col, font=FONT_SMALL, anchor=tk.W).pack(anchor=tk.W)

    # ── Widgets helpers ───────────────────────────────────

    def _section(self, parent, title):
        outer = tk.Frame(parent, bg=C["panel"], pady=4, padx=6)
        outer.pack(fill=tk.X, padx=6, pady=4)
        tk.Frame(outer, bg=C["border"], height=1).pack(fill=tk.X)
        tk.Label(outer, text=f"  {title}  ", bg=C["panel"],
                 fg=C["cyan"], font=FONT_SMALL).pack(anchor=tk.W, pady=(2, 4))
        inner = tk.Frame(outer, bg=C["panel"])
        inner.pack(fill=tk.X)
        return inner

    def _btn(self, parent, text, color, command, small=False, pady=2):
        f = tk.Frame(parent, bg=color, pady=1)
        f.pack(fill=tk.X, pady=pady)
        font = FONT_SMALL if small else FONT_LABEL
        b = tk.Button(
            f, text=text, command=command,
            bg=C["bg"], fg=color, activebackground=C["border"],
            activeforeground=color, font=font,
            bd=0, relief=tk.FLAT, pady=4, cursor="hand2",
        )
        b.pack(fill=tk.X, padx=1, pady=1)
        b.bind("<Enter>", lambda e: b.configure(bg=C["gray2"]))
        b.bind("<Leave>", lambda e: b.configure(bg=C["bg"]))

    def _toggle_heuristic(self):
        if self.algo.get() == "A*":
            self.heur_frame.pack(fill=tk.X, pady=(4, 0))
        else:
            self.heur_frame.pack_forget()

    # ── Dibujo del mapa en canvas ─────────────────────────

    def _cell_color(self, r, c):
        t = self.gmap.grid[r][c]
        if (r, c) == self.start:    return C["cell_start"]
        if (r, c) == self.goal:     return C["cell_goal"]
        if (r, c) in self.path:     return C["cell_path"]
        if (r, c) in self.explored: return C["cell_explored"]
        return {0: C["cell_free"], 1: C["cell_blocked"],
                2: C["cell_slow"], 3: C["cell_fast"]}[t]

    def _draw_map(self):
        self.canvas.delete("all")
        px = self.CELL_PX
        n  = self.gmap.n

        # Reconstruir canvas si cambia el tamaño
        self.canvas.config(width=n * px, height=n * px)

        path_set     = set(self.path)
        explored_set = set(self.explored)

        for r in range(n):
            for c in range(n):
                x1, y1 = c * px, r * px
                x2, y2 = x1 + px, y1 + px
                pos = (r, c)
                t   = self.gmap.grid[r][c]

                # Color base
                if pos == self.start:
                    bg = C["cell_start"]
                elif pos == self.goal:
                    bg = C["cell_goal"]
                elif pos in path_set:
                    bg = C["cell_path"]
                elif pos in explored_set:
                    bg = C["cell_explored"]
                else:
                    bg = {0: C["cell_free"], 1: C["cell_blocked"],
                          2: C["cell_slow"], 3: C["cell_fast"]}[t]

                self.canvas.create_rectangle(
                    x1, y1, x2, y2,
                    fill=bg, outline=C["cell_grid"], width=1,
                )

                # Textura interior
                if t == 1 and pos != self.start and pos != self.goal:
                    # Patron de ladrillo
                    bh = max(4, px // 4)
                    for by in range(y1, y2, bh):
                        self.canvas.create_line(x1, by, x2, by,
                                                fill="#1a1a1a", width=1)
                    self.canvas.create_line(x1, y1, x1, y2,
                                            fill="#1a1a1a", width=1)

                elif t == 2 and pos not in path_set and pos != self.start and pos != self.goal:
                    # Rayas diagonales lentas
                    for d in range(0, px*2, 6):
                        self.canvas.create_line(
                            x1+d, y1, x1, y1+d,
                            fill="#2a1e00", width=1,
                        )

                elif t == 3 and pos not in path_set and pos != self.start and pos != self.goal:
                    # Lineas horizontales rapidas
                    for ly in range(y1+3, y2, 5):
                        self.canvas.create_line(
                            x1+3, ly, x2-3, ly,
                            fill="#002a10", width=1,
                        )

                # Punto en nodos explorados
                if pos in explored_set and pos not in path_set \
                        and pos != self.start and pos != self.goal:
                    cx, cy = x1 + px//2, y1 + px//2
                    d = max(2, px // 7)
                    self.canvas.create_rectangle(
                        cx-d, cy-d, cx+d, cy+d,
                        fill="#00aa44", outline="",
                    )

                # Icono de inicio / destino
                if pos == self.start:
                    self.canvas.create_text(
                        x1+px//2, y1+px//2, text="S",
                        fill=C["red"], font=FONT_MONO,
                    )
                elif pos == self.goal:
                    self.canvas.create_text(
                        x1+px//2, y1+px//2, text="G",
                        fill=C["purple"], font=FONT_MONO,
                    )

        # Flechas del camino
        self._draw_arrows(px)

    def _draw_arrows(self, px):
        if len(self.path) < 2:
            return
        half = px // 2
        for i in range(1, len(self.path)):
            pr, pc = self.path[i-1]
            cr, cc = self.path[i]
            if (cr, cc) == self.goal:
                continue
            x1 = pc * px + half
            y1 = pr * px + half
            x2 = cc * px + half
            y2 = cr * px + half
            self.canvas.create_line(
                x1, y1, x2, y2,
                fill=C["cyan"], width=2, arrow=tk.LAST,
                arrowshape=(8, 10, 4),
            )

    # ── Eventos del canvas ────────────────────────────────

    def _canvas_cell(self, event):
        px = self.CELL_PX
        r  = event.y // px
        c  = event.x // px
        if self.gmap.in_bounds(r, c):
            return r, c
        return None

    def _on_motion(self, event):
        cell = self._canvas_cell(event)
        if cell:
            self.lbl_coords.config(text=f"COORDS: [{cell[0]}, {cell[1]}]")

    def _on_click(self, event):
        self.painting = True
        self._apply_tool(event)

    def _on_drag(self, event):
        if self.painting:
            tool = self.tool.get()
            if tool not in ("s", "g"):
                self._apply_tool(event)

    def _apply_tool(self, event):
        cell = self._canvas_cell(event)
        if cell is None:
            return
        r, c = cell
        tool = self.tool.get()
        self._clear_results()

        if tool == "s":
            self.start = (r, c)
        elif tool == "g":
            self.goal = (r, c)
        else:
            self.gmap.set_cell(r, c, int(tool))

        self._draw_map()

    # ── Acciones ──────────────────────────────────────────

    def _create_map(self):
        try:
            n = int(self.inp_n.get())
            self.gmap  = GridMap(n)
            self.start = (0, 0)
            self.goal  = (n-1, n-1)
            self._clear_results()
            self._draw_map()
            self._notify(f"MAPA {n}x{n} CREADO")
        except ValueError as e:
            messagebox.showerror("Error", str(e))

    def _reset_map(self):
        self.gmap.reset()
        self._clear_results()
        self._draw_map()
        self._notify("MAPA LIMPIADO")

    def _load_scenario(self, sid):
        self.gmap  = build_scenario(sid)
        n          = self.gmap.n
        self.start = (0, 0)
        self.goal  = (n-1, n-1)
        self._clear_results()
        self._draw_map()
        self._notify(f"ESCENARIO {sid} CARGADO")

    def _solve(self):
        try:
            self.gmap.validate(*self.start, "Inicio")
            self.gmap.validate(*self.goal,  "Destino")
        except ValueError as e:
            messagebox.showerror("Error", str(e))
            return

        self._clear_results()
        algo = self.algo.get()
        h    = self.heur.get()

        if algo == "A*":
            res = run_astar(self.gmap, self.start, self.goal, h)
        elif algo == "Dijkstra":
            res = run_dijkstra(self.gmap, self.start, self.goal)
        else:
            res = run_bfs(self.gmap, self.start, self.goal)

        self.explored = res["explored"]
        self._update_stats(res)

        if res["found"]:
            self._animate_path(res["path"])
        else:
            self._draw_map()
            self._notify("SIN CAMINO DISPONIBLE", error=True)

    def _compare(self):
        try:
            self.gmap.validate(*self.start, "Inicio")
            self.gmap.validate(*self.goal,  "Destino")
        except ValueError as e:
            messagebox.showerror("Error", str(e))
            return

        self._clear_results()
        h = self.heur.get()

        ra = run_astar(self.gmap, self.start, self.goal, h)
        rd = run_dijkstra(self.gmap, self.start, self.goal)
        rb = run_bfs(self.gmap, self.start, self.goal)

        self.explored = ra["explored"]
        self._update_stats(ra)
        self._update_table([ra, rd, rb])

        if ra["found"]:
            self._animate_path(ra["path"])
        else:
            self._draw_map()
            self._notify("SIN CAMINO (A*)", error=True)

    # ── Animacion del camino ──────────────────────────────

    def _animate_path(self, full_path):
        if self._anim_after:
            self.after_cancel(self._anim_after)
        self.path = []
        self._anim_queue = full_path[:]
        self._anim_step()

    def _anim_step(self):
        if not self._anim_queue:
            self._notify("RUTA ENCONTRADA — COSTE: " +
                         str(self.stat_vars["cost"].get()))
            return
        self.path.append(self._anim_queue.pop(0))
        self._draw_map()
        delay = max(15, min(60, 900 // max(1, len(self.path) + len(self._anim_queue))))
        self._anim_after = self.after(delay, self._anim_step)

    # ── Stats y tabla ─────────────────────────────────────

    def _update_stats(self, res):
        self.stat_vars["algo"].set(res["algo"])
        self.stat_vars["found"].set("SI" if res["found"] else "NO")
        self.stat_vars["cost"].set(f"{res['cost']:.2f}" if res["found"] else "N/A")
        self.stat_vars["steps"].set(res["steps"] if res["found"] else "N/A")
        self.stat_vars["explored"].set(res["n_explored"])
        self.stat_vars["time"].set(f"{res['ms']:.2f} ms")

    def _update_table(self, results):
        for item in self.tree.get_children():
            self.tree.delete(item)
        costs = [r["cost"] for r in results if r["found"]]
        nodes = [r["n_explored"] for r in results]
        min_c = min(costs) if costs else None
        min_n = min(nodes) if nodes else None

        for res in results:
            cost_str = f"{res['cost']:.2f}" if res["found"] else "N/A"
            tag = "best" if (res["found"] and min_c and
                             abs(res["cost"] - min_c) < 0.001) else ""
            self.tree.insert("", tk.END,
                             values=(res["algo"], cost_str,
                                     res["steps"] if res["found"] else "---",
                                     res["n_explored"],
                                     f"{res['ms']:.1f}"),
                             tags=(tag,))

        self.tree.tag_configure("best", foreground=C["green"])

    def _clear_results(self):
        self.path     = []
        self.explored = []
        if self._anim_after:
            self.after_cancel(self._anim_after)
            self._anim_after = None
        for var in self.stat_vars.values():
            var.set("---")
        for item in self.tree.get_children():
            self.tree.delete(item)

    # ── Notificacion ──────────────────────────────────────

    def _notify(self, msg, error=False):
        color = C["red"] if error else C["green"]
        top = tk.Toplevel(self)
        top.overrideredirect(True)
        top.configure(bg=color)
        top.attributes("-topmost", True)

        # Centrar en la ventana principal
        self.update_idletasks()
        x = self.winfo_x() + self.winfo_width()//2 - 160
        y = self.winfo_y() + 68
        top.geometry(f"320x30+{x}+{y}")

        tk.Label(top, text=msg, bg=C["panel"], fg=color,
                 font=FONT_LABEL, pady=6).pack(fill=tk.BOTH,
                 padx=2, pady=2)
        top.after(2800, top.destroy)


# ══════════════════════════════════════════════════════════════
#  PUNTO DE ENTRADA
# ══════════════════════════════════════════════════════════════

if __name__ == "__main__":
    app = AStarApp()
    app.mainloop()
