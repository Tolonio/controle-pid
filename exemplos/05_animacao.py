"""
05 · Animação: o eixo do motor seguindo o setpoint.

À esquerda, o eixo visto de frente (laranja = ângulo real, tracejado = ângulo desejado).
À direita, o gráfico dos dois ao longo do tempo. O setpoint muda a cada 1,5 s.

Rode:  py exemplos/05_animacao.py   (gera imagens/05_animacao.gif)
"""
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

from estilo import LARANJA, CINZA, IMAGENS, RAIZ
from pid import PID, simular

ALVOS = np.radians([90, -45, 180, 30])        # sequência de ângulos desejados
TROCA = 1.5                                    # segundos em cada alvo
T_FINAL = TROCA * len(ALVOS)
setpoint = lambda t: ALVOS[min(int(t // TROCA), len(ALVOS) - 1)]

r = simular(PID(Kp=12, Ki=16, Kd=1.2), setpoint=setpoint, t_final=T_FINAL)
FPS = 25
indices = np.linspace(0, len(r["t"]) - 1, int(T_FINAL * FPS)).astype(int)

fig, (eixo_m, eixo_g) = plt.subplots(1, 2, figsize=(10, 4.2), gridspec_kw={"width_ratios": [1, 1.6]})
eixo_m.set_xlim(-1.3, 1.3)
eixo_m.set_ylim(-1.3, 1.3)
eixo_m.set_aspect("equal")
eixo_m.axis("off")
eixo_m.add_patch(plt.Circle((0, 0), 1, color="#e5e7eb"))
eixo_m.add_patch(plt.Circle((0, 0), 0.12, color="#374151"))
alvo_linha, = eixo_m.plot([], [], "--", color="k", lw=1.5)
ponteiro, = eixo_m.plot([], [], color=LARANJA, lw=6, solid_capstyle="round")
texto = eixo_m.text(0, -1.25, "", ha="center", fontsize=10)

eixo_g.plot(r["t"], np.degrees(r["setpoint"]), "--", color="k", lw=1, label="desejado")
curva, = eixo_g.plot([], [], color=LARANJA, lw=2, label="real")
marcador = eixo_g.axvline(0, color=CINZA, lw=1)
eixo_g.set_xlim(0, T_FINAL)
eixo_g.set_ylim(-80, 220)
eixo_g.set_xlabel("tempo (s)")
eixo_g.set_ylabel("ângulo (°)")
eixo_g.legend(loc="upper right", fontsize=9)
fig.tight_layout()


def desenhar(q):
    i = indices[q]
    a, sp = r["angulo"][i], r["setpoint"][i]
    # ângulo 0° apontando para a direita, crescendo no sentido anti-horário
    alvo_linha.set_data([0, 1.1 * np.cos(sp)], [0, 1.1 * np.sin(sp)])
    ponteiro.set_data([0, 0.9 * np.cos(a)], [0, 0.9 * np.sin(a)])
    texto.set_text(f"real {np.degrees(a):6.1f}°   ·   desejado {np.degrees(sp):.0f}°")
    curva.set_data(r["t"][: i + 1], np.degrees(r["angulo"][: i + 1]))
    marcador.set_xdata([r["t"][i]])
    return alvo_linha, ponteiro, texto, curva, marcador


anim = FuncAnimation(fig, desenhar, frames=len(indices), interval=1000 / FPS)

if __name__ == "__main__":
    caminho = IMAGENS / "05_animacao.gif"
    anim.save(caminho, writer=PillowWriter(fps=FPS), dpi=75)
    print("salvo:", caminho.relative_to(RAIZ))
