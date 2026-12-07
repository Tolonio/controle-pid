"""
02 · Girando os botões: o que cada ganho faz.

Três gráficos. Em cada um, só UM ganho muda e os outros ficam fixos.
  Kp ↑ → mais rápido e mais agressivo (mais overshoot e oscilação)
  Ki ↑ → elimina o erro com carga mais rápido, mas oscila mais (e demais fica instável)
  Kd ↑ → mais amortecido (menos overshoot), porém lento se exagerar

Rode:  py exemplos/02_ganhos.py
"""
import numpy as np
import matplotlib.pyplot as plt

from estilo import salvar
from pid import PID, simular

ALVO = np.radians(90)
carga = lambda t: 8.0 if t >= 2.5 else 0.0
base = {"Kp": 12.0, "Ki": 16.0, "Kd": 1.2}
varreduras = {
    "Kp": [4, 12, 30, 60],
    "Ki": [0, 16, 50, 120],
    "Kd": [0.3, 1.2, 3.0, 6.0],
}
explicacao = {
    "Kp": "mais Kp → mais rápido, mais oscilação",
    "Ki": "mais Ki → corrige a carga mais rápido, mas balança",
    "Kd": "mais Kd → mais amortecido, até ficar lento",
}

fig, eixos = plt.subplots(1, 3, figsize=(13, 4.2), sharey=True)
for eixo, (ganho, valores) in zip(eixos, varreduras.items()):
    cores = plt.cm.viridis(np.linspace(0.1, 0.85, len(valores)))
    for v, cor in zip(valores, cores):
        g = {**base, ganho: v}
        r = simular(PID(**g), setpoint=lambda t: ALVO, carga=carga, t_final=6)
        destaque = v == base[ganho]
        eixo.plot(r["t"], np.degrees(r["angulo"]), color=cor, lw=2.4 if destaque else 1.4,
                  label=f"{ganho} = {v:g}" + ("  (padrão)" if destaque else ""))
    eixo.axhline(90, color="k", ls="--", lw=0.8)
    eixo.axvline(2.5, color="gray", ls=":", lw=1)
    eixo.set_title(explicacao[ganho], fontsize=10)
    eixo.set_xlabel("tempo (s)")
    eixo.legend(fontsize=8, loc="lower right")
eixos[0].set_ylabel("ângulo (°)")
eixos[0].set_ylim(0, 160)
fig.suptitle(f"Mudando um ganho por vez (os outros fixos em Kp={base['Kp']:g}, Ki={base['Ki']:g}, Kd={base['Kd']:g})".replace(".", ","),
             fontweight="bold")
fig.tight_layout()
salvar(fig, "02_ganhos.png")

if __name__ == "__main__":
    plt.show()
