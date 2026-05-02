"""
Actividad 1 - Razonamiento y Planificación Automática
Algoritmo A* para robot de almacén Amazon
Autor: Jose Benito Ibarria Topete
"""

import heapq #Libreria de monticulo minimo

"""
heapq nos va a ayudar cada vez que metamos un nodo a abiertos, heapq lo ubicará automaticamente en la posicion
correcta segun su f mas bajo, y cada vez que saquemos un nodo, entonces nueva_columna heapq nos entregará el de menor f sin que tengamos
que buscar por ejemplo en una lista o set. 
"""

# Creamos la Grilla de 4 filas X 4 columnas
FILAS = 4
COLUMNAS = 4

# Creamos las paredes, estas serán las celdas bloqueadas
PAREDES = {(0, 1), (1, 1)}

# Posiciones objetivo de cada inventario
OBJETIVOS = {
    'M1': (3, 3),
    'M2': (3, 2),
    'M3': (3, 1),
}

"""
 ESTADO
 El estado es una tupla inmutable con toda
 la nueva información necesaria para representar
 una situación del problema:
   (robot_fila, robot_col,
    m1_fila, m1_col,
    m2_fila, m2_col,
    m3_fila, m3_col,
    carga)          <- None | 'M1' | 'M2' | 'M3'
"""

def estado_inicial():
    """Retorna el estado inicial del problema."""
    return (
        2, 2,      # El robot está en [2,2]
        0, 0,      # El Inventario M1 está en [0,0]
        2, 0,      # El inventario M2 está en [2,0]
        0, 3,      # El Inventario M3 está en [0,3]
        None       # robot sin carga
    )


def es_objetivo(estado): # Verificamos si el estado actual coincide con el estado objetivo (Si los inventarios están donde deben de estar)
    _, _, inventario_1_fila, inventario_1_columna, inventario_2_fila, inventario_2_columna, inventario_3_fila, inventario_3_columna, carga = estado
    return (
        (inventario_1_fila, inventario_1_columna) == OBJETIVOS['M1'] and
        (inventario_2_fila, inventario_2_columna) == OBJETIVOS['M2'] and
        (inventario_3_fila, inventario_3_columna) == OBJETIVOS['M3'] and
        carga is None   # robot debe terminar sin carga
    )


def pos_inventario(estado, inv):
    """Retorna la posición (fila, col) del inventario indicado."""
    _, _, inventario_1_fila, inventario_1_columna, inventario_2_fila, inventario_2_columna, inventario_3_fila, inventario_3_columna, _ = estado
    if inv == 'M1': return (inventario_1_fila, inventario_1_columna)
    if inv == 'M2': return (inventario_2_fila, inventario_2_columna)
    if inv == 'M3': return (inventario_3_fila, inventario_3_columna)


def celda_valida(fila, col):  
    """Verifica que una celda esté dentro del grid y no sea pared."""
    return (
        0 <= fila < FILAS and
        0 <= col < COLUMNAS and
        (fila, col) not in PAREDES
    )

def heuristica(estado): #Calculamos h(n) como la suma de distancias manhattan
    """
    h(n) = suma de distanueva_columnaias Manhattan de cada
    inventario a su celda objetivo.
    """
    _, _, inventario_1_fila, inventario_1_columna, inventario_2_fila, inventario_2_columna, inventario_3_fila, inventario_3_columna, _ = estado

    def manhattan(fila_1, columna_1, nombre_inventario): # Calcula la distancia Manhattan entre dos puntos en la grilla.    
        fila_2, columna_2 = OBJETIVOS[nombre_inventario]
        return abs(fila_1 - fila_2) + abs(columna_1 - columna_2)

    return (
        manhattan(inventario_1_fila, inventario_1_columna, 'M1') +
        manhattan(inventario_2_fila, inventario_2_columna, 'M2') +
        manhattan(inventario_3_fila, inventario_3_columna, 'M3')
    )


# ─────────────────────────────────────────────
# SUCESORES
# Genera todos los estados hijos válidos desde
# un estado dado, con la acción que los originó.
# Acciones posibles:
#   1. mover   — robot se mueve a celda adyacente
#                (arrastra el inventario si lleva uno)
#   2. cargar  — robot recoge inventario en su celda
#   3. descargar — robot deja inventario en su celda
# ─────────────────────────────────────────────

def sucesores(estado):
    """
    Retorna lista de tuplas (accion_str, nuevo_estado).
    Costo de cada acción = 1.
    """
    robot_fila, robot_columna, inventario_1_fila, inventario_1_columna, inventario_2_fila, inventario_2_columna, inventario_3_fila, inventario_3_columna, carga = estado # Desempaqueto los 9 elementos de estado
    hijos = [] #En esta lista vacia vamos agregando los estados que se van generando

    # Sección 1: MOVER
    # El robot se mueve en las 4 direcciones posibles.
    # Si lleva un inventario, este lo acompaña.
    direcciones = [(-1, 0, 'arriba'), (1, 0, 'abajo'), #Definimos las 4 direcciones posibles
                   (0, -1, 'izquierda'), (0, 1, 'derecha')]
    
    #Iteramos sobre cada direccion
    for movimiento_fila, movimiento_columna, nombre_inventario_dir in direcciones:
        # Ejemplo: Si el robot está en [2, 2] y la dirección es arriba: movimiento_fila, movimiento_columna = -1, 0
        # nueva_fila, nueva_columna = 2 + (-1), 2 + 0 = 1, 2
        nueva_fila, nueva_columna = robot_fila + movimiento_fila, robot_columna + movimiento_columna
        if not celda_valida(nueva_fila, nueva_columna):  # Si no es válida, salta a la siguiente dirección
            continue

        # Copia las posiciones actuales de TODOS los inventarios
        nueva_fila_m1, nueva_columna_m1 = inventario_1_fila, inventario_1_columna
        nueva_fila_m2, nueva_columna_m2 = inventario_2_fila, inventario_2_columna
        nueva_fila_m3, nueva_columna_m3 = inventario_3_fila, inventario_3_columna

        # Si el robot lleva un inventario, entonces actualiza la posición
        if carga == 'M1': nueva_fila_m1, nueva_columna_m1 = nueva_fila, nueva_columna
        if carga == 'M2': nueva_fila_m2, nueva_columna_m2 = nueva_fila, nueva_columna
        if carga == 'M3': nueva_fila_m3, nueva_columna_m3 = nueva_fila, nueva_columna
        
        # Se construye el nuevo estado
        nuevo = (nueva_fila, nueva_columna, nueva_fila_m1, nueva_columna_m1, nueva_fila_m2, nueva_columna_m2, nueva_fila_m3, nueva_columna_m3, carga)
        # Generamos la impresion en pantalla de la descripción de la acción
        accion = f"Mover robot de [{robot_fila},{robot_columna}] a [{nueva_fila},{nueva_columna}]"        # Y agregamos el hijo a la lista
        hijos.append((accion, nuevo))

    # Seccion 2: CARGAR 
    # Solo si el robot no lleva nada y hay un inventario en su celda actual.
    if carga is None: # Solo puede cargar si no lleva nada
        # Itera sobre los 3 inventarios, en cada iteracion nombre del inventario (inv) y posicion de ese inventario (if, ic)
        for inv, (if_, ic) in [('M1', (inventario_1_fila, inventario_1_columna)),
                                ('M2', (inventario_2_fila, inventario_2_columna)),
                                ('M3', (inventario_3_fila, inventario_3_columna))]:
            if (if_, ic) == (robot_fila, robot_columna): # Verificamos si el robot está en la misma celda que el inventario
                # Si es "True" entonces generamos el nuevo estado, lo unioo que cambia es "carga" de "None" pasa a "M1, "M2" o "M3" dependiendo
                nuevo = (robot_fila, robot_columna, inventario_1_fila, inventario_1_columna, inventario_2_fila, inventario_2_columna, inventario_3_fila, inventario_3_columna, inv)
                # Aquí generamos la acción
                accion = f"Robot cargando {inv} desde fila: {robot_fila} y columna: {robot_columna}"
                hijos.append((accion, nuevo))

    # Sección 3: DESCARGAR 
    # Solo si el robot lleva un inventario. No puede descargar en una celda ocupada por otro inventario.
    if carga is not None: # Solo puede descargar si lleva algo
        otras_pos = [] #Construimos una lista de posiciones ocupadas por OTROS inventarios
        #Ejemplo, si el robot está cargando "M1" "otras_pos[]" contendrá las posiciones de "M2" y "M3", no de "M1", así no descargariamos
        # "M1" encima de "M2" o "M3", colisionando.
        if carga != 'M1': otras_pos.append((inventario_1_fila, inventario_1_columna))
        if carga != 'M2': otras_pos.append((inventario_2_fila, inventario_2_columna))
        if carga != 'M3': otras_pos.append((inventario_3_fila, inventario_3_columna))

        if (robot_fila, robot_columna) not in otras_pos: # Verificamos que la celda no esté ocupada
            # Copiamos las posiciones y actualizamos la del inventario descargado
            nueva_fila_m1, nueva_columna_m1 = inventario_1_fila, inventario_1_columna
            nueva_fila_m2, nueva_columna_m2 = inventario_2_fila, inventario_2_columna
            nueva_fila_m3, nueva_columna_m3 = inventario_3_fila, inventario_3_columna

            if carga == 'M1': nueva_fila_m1, nueva_columna_m1 = robot_fila, robot_columna
            if carga == 'M2': nueva_fila_m2, nueva_columna_m2 = robot_fila, robot_columna
            if carga == 'M3': nueva_fila_m3, nueva_columna_m3 = robot_fila, robot_columna
            # El robot está en posicion con el inventario cargado
            nuevo = (robot_fila, robot_columna, nueva_fila_m1, nueva_columna_m1, nueva_fila_m2, nueva_columna_m2, nueva_fila_m3, nueva_columna_m3, None)
            accion = f"descargar Inventario {carga} en fila{robot_fila} columna{robot_columna}"
            hijos.append((accion, nuevo))
    
    # Retorna la lista con todos los estados hijos generados.
    # Entre 0 y 4 movimientos (según obstáculos), Entre 0 y 3 cargas (si está vacío y sobre inventarios), 
    # 0 o 1 descarga (si lleva algo y la celda está libre), Máximo teórico: 4 + 3 + 1 = 8 hijos por estado.
    return hijos


# ─────────────────────────────────────────────
# NODO DEL ÁRBOL DE BÚSQUEDA
# ─────────────────────────────────────────────

class Nodo:
    """
    Representa un nodo en el árbol de búsqueda A*.
    Contiene el estado, costos g/h/f, padre y acción.
    """
    def __init__(self, estado, g=0, padre=None, accion=None):
        self.estado  = estado
        self.g       = g                      # costo real acumulado
        self.h       = heuristica(estado)     # estimación heurística
        self.f       = g + self.h             # columna de evaluación
        self.padre   = padre                  # nodo padre
        self.accion  = accion                 # acción que generó este nodo

    # Para que heapq pueda comparar nodos por f
    def __lt__(self, otro):
        return self.f < otro.f

    def __repr__(self):
        robot_fila, robot_columna, *_, carga = self.estado
        return (f"Nodo(f={self.f}, g={self.g}, h={self.h}, "
                f"robot=[{robot_fila},{robot_columna}], carga={carga})")


# ─────────────────────────────────────────────
# ALGORITMO A*
# ─────────────────────────────────────────────

def astar():
    """
    Ejecuta el algoritmo A* desde el estado inicial.
    Retorna la lista de acciones del plan óptimo,
    o None si no hay solución.
    """
    nodo_inicial = Nodo(estado_inicial(), g=0)

    # ABIERTOS: heap ordenado por f (min-heap)
    abiertos = []
    heapq.heappush(abiertos, nodo_inicial)

    # Registro de f mínimo por estado en abiertos
    # (para detectar si ya existe una ruta mejor)
    abiertos_dict = {nodo_inicial.estado: nodo_inicial.f}

    # CERRADOS: estados ya expandidos
    cerrados = set()

    iteracion = 0

    print("=" * 60)
    print("  ALGORITMO A* — Robot Amazon")
    print("=" * 60)

    while abiertos:
        # Extraer nodo con menor f
        nodo = heapq.heappop(abiertos)

        # Si este estado ya fue expandido con un f menor, lo ignoramos
        if nodo.estado in cerrados:
            continue

        iteracion += 1
        robot_fila, robot_columna, inventario_1_fila, inventario_1_columna, inventario_2_fila, inventario_2_columna, inventario_3_fila, inventario_3_columna, carga = nodo.estado

        print(f"\n[Iter {iteracion}] Expandiendo: f={nodo.f} "
              f"(g={nodo.g} + h={nodo.h})")
        print(f"  Robot=[{robot_fila},{robot_columna}]  "
              f"M1=[{inventario_1_fila},{inventario_1_columna}]  M2=[{inventario_2_fila},{inventario_2_columna}]  "
              f"M3=[{inventario_3_fila},{inventario_3_columna}]  Carga={carga}")

        # ¿Estado objetivo?
        if es_objetivo(nodo.estado):
            print(f"\n{'=' * 60}")
            print(f"  ✓ OBJETIVO ALCANZADO en iteración {iteracion}")
            print(f"  Costo total g = {nodo.g} acciones")
            print(f"{'=' * 60}")
            return reconstruir_plan(nodo)

        # Mover a CERRADOS
        cerrados.add(nodo.estado)

        # Generar sucesores
        for accion, estado_hijo in sucesores(nodo.estado):
            if estado_hijo in cerrados:
                continue

            g_hijo = nodo.g + 1
            hijo   = Nodo(estado_hijo, g=g_hijo, padre=nodo, accion=accion)

            # Solo agregar si mejora la ruta conocida
            if estado_hijo not in abiertos_dict or g_hijo < abiertos_dict[estado_hijo]:
                abiertos_dict[estado_hijo] = hijo.f
                heapq.heappush(abiertos, hijo)

    print("Sin solución enueva_columnaontrada.")
    return None


def reconstruir_plan(nodo):
    """
    Recorre padres y devuelve secuencia de acciones
    """
    acciones = []
    actual = nodo
    while actual.accion is not None:
        acciones.append(actual.accion)
        actual = actual.padre
    acciones.reverse()
    return acciones

if __name__ == "__main__":
    print("Estado inicial:")
    estado_ini = estado_inicial()
    print(f"  Robot=[{estado_ini[0]},{estado_ini[1]}]")
    print(f"  M1=[{estado_ini[2]},{estado_ini[3]}]")
    print(f"  M2=[{estado_ini[4]},{estado_ini[5]}]")
    print(f"  M3=[{estado_ini[6]},{estado_ini[7]}]")
    print(f"  Carga={estado_ini[8]}\n")
    plan = astar()

    if plan:
        print(f"\n{'=' * 60}")
        print(f"  PLAN ÓPTIMO — {len(plan)} acciones")
        print(f"{'=' * 60}")
        for i, accion in enumerate(plan, 1):
            print(f"  {i:3}. {accion}")
