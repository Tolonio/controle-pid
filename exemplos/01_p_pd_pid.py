"""
01 · P, PD e PID: o papel de cada letra.

Cenário: o eixo precisa ir de 0° para 90°. Em t = 2,5 s alguém pendura uma CARGA no eixo
(uma perturbação constante, como um peso puxando para baixo).

O que observar:
  P   → chega rápido, mas oscila bastante. Com a carga, para ABAIXO do alvo (erro que não some).
  PD  → o D funciona como um freio: quase sem oscilação. Mas o erro com carga continua.
  PID → o I percebe que "faz tempo que está faltando" e aumenta a tensão até zerar o erro.

Rode:  py exemplos/01_p_pd_pid.py
"""
import numpy as np
import matplotlib.pyplot as plt

from estilo import AZUL, LARANJA, VERDE, CINZA, salvar
from pid import PID, simular

ALVO = np.radians(90)
CARGA_EM = 2.5
carga = lambda t: 8.0 if t >= CARGA_EM else 0.0          # perturbação (em rad/s equivalentes)

casos = [
    ("P    (Kp=12)", PID(Kp=12), AZUL),
    ("PD   (Kp=12, Kd=1,2)", PID(Kp=12, Kd=1.2), VERDE),
    ("PID  (Kp=12, Ki=16, Kd=1,2)", PID(Kp=12, Ki=16, Kd=1.2), LARANJA),
]

fig, (eixo_a, eixo_u) = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True, gridspec_kw={"height_ratios": [2, 1]})
for nome, controlador, cor in casos:
    r = simular(controlador, setpoint=lambda t: ALVO, carga=carga, t_final=6)
    eixo_a.plot(r["t"], np.degrees(r["angulo"]), color=cor, lw=2, label=nome)
    eixo_u.plot(r["t"], r["tensao"], color=cor, lw=1.4)
    print(f"{nome:28s} ângulo final = {np.degrees(r['angulo'][-1]):6.2f}°")

eixo_a.axhline(90, color="k", ls="--", lw=1)
eixo_a.text(5.95, 91.5, "alvo: 90°", ha="right", fontsize=9)
for eixo in (eixo_a, eixo_u):
    eixo.axvline(CARGA_EM, color=CINZA, ls=":", lw=1.2)
eixo_a.annotate("carga pendurada no eixo", (CARGA_EM, 60), xytext=(CARGA_EM + 0.25, 40),
                arrowprops={"arrowstyle": "->", "color": "gray"}, fontsize=9, color="gray")
eixo_a.annotate("P e PD ficam\nabaixo do alvo", (5.5, 81), xytext=(4.2, 50),
                arrowprops={"arrowstyle": "->", "color": "gray"}, fontsize=9, color="gray")
eixo_a.set_ylabel("ângulo do eixo (°)")
eixo_a.set_ylim(0, 150)
eixo_a.legend(loc="upper right", fontsize=9)
eixo_a.set_title("Cada letra do PID resolve um problema diferente", fontweight="bold")
eixo_u.set_ylabel("tensão (V)")
eixo_u.set_xlabel("tempo (s)")
eixo_u.set_ylim(-13, 13)
eixo_u.text(5.95, 9.5, "limite da fonte: ±12 V", ha="right", fontsize=8, color="gray")
eixo_u.axhline(12, color="gray", lw=0.8, ls=":")
eixo_u.axhline(-12, color="gray", lw=0.8, ls=":")
salvar(fig, "01_p_pd_pid.png")

if __name__ == "__main__":
    plt.show()
