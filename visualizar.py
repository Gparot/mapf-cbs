with open("mapa_abierto.txt") as f:
    numeros = f.read().split()

alto = int(numeros[0])
ancho = int(numeros[1])

libre = []
for valor in numeros[2:]:              # las celdas empiezan en la posición 2
    libre.append(int(valor) == 4)      # True si es camino, False si es pared

print(alto, ancho)
print(libre)

with open("solucion.txt") as f:
    lineas = f.readlines()

n = int(lineas[0])


caminos = []
for linea in lineas[1:]:
    camino = []
    for valor in linea.split():
        camino.append(int(valor))
    caminos.append(camino)

print(n)
print (caminos)



def posicion(camino, t):
    if t < len(camino):
        return camino[t]
    return camino[-1]              # ya llegó: sigue en su meta

def fila_col(celda, ancho):
    return celda // ancho, celda % ancho

for i in range(n):
    c = posicion(caminos[i], 2)
    print("Robot", i, "celda", c, "->", fila_col(c, ancho))


import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

colores = ["tab:blue", "tab:orange", "tab:green", "tab:red", "tab:purple"]

def dibujar(ax, t):
    ax.clear()
    # 1. Mapa: un cuadrado por celda
    for celda in range(alto * ancho):
        fila, col = fila_col(celda, ancho)
        color = "white" if libre[celda] else "black"
        ax.add_patch(Rectangle((col, fila), 1, 1, facecolor=color, edgecolor="gray"))

    # 2. Metas (X) y robots (círculos)
    for i in range(n):
        fm, cm = fila_col(caminos[i][-1], ancho)           # meta = última celda
        ax.plot(cm + 0.5, fm + 0.5, "x", color=colores[i % len(colores)], markersize=15)

        fr, cr = fila_col(posicion(caminos[i], t), ancho)  # robot en el instante t
        ax.add_patch(Circle((cr + 0.5, fr + 0.5), 0.35, color=colores[i % len(colores)]))

    # 3. Ajustes de la vista
    ax.set_xlim(0, ancho)
    ax.set_ylim(alto, 0)          # invertido: la fila 0 arriba, como en tu archivo
    ax.set_aspect("equal")
    ax.set_xticks([]); ax.set_yticks([])
    ax.set_title(f"t = {t}")

fig, ax = plt.subplots()
dibujar(ax, 2)
plt.savefig("fotogramaabierto.png")

from matplotlib.animation import FuncAnimation, PillowWriter

tFin = max(len(c) for c in caminos)            # duración: el camino más largo

fig, ax = plt.subplots()
anim = FuncAnimation(fig, lambda t: dibujar(ax, t), frames=tFin + 1)   # +1: un fotograma extra al final
anim.save("solucionabierto.gif", writer=PillowWriter(fps=2))                  # 2 fotogramas por segundo
