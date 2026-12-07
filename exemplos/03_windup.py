"""
03 · Windup: quando o integrador "enche" e estraga tudo.

A fonte só fornece ±12 V. Num movimento grande (0° → 360°), o motor fica muitos
décimos de segundo no limite. Enquanto isso, o erro continua grande e o integrador
continua acumulando, mesmo sem poder ajudar (a tensão já está no máximo).

Quando o eixo finalmente chega no alvo, o integrador está "cheio" e continua empurrando:
o eixo passa MUITO do ponto até o integrador "esvaziar".

Anti-windup: congelar o integrador enquanto a saída está saturada.

Rode:  py exemplos/03_windup.py
"""
import numpy as np
import matplotlib.pyplot as plt

from estilo import AZUL, LARANJA, salvar
from pid import PID, simular

ALVO = np.radians(360)
ganhos = {"Kp": 12, "Ki": 16, "Kd": 1.2}

fig, (eixo_a, eixo_u) = plt.subplots(2, 1, figsize=(10, 6), sharex=True, gridspec_kw={"height_ratios": [2, 1]})
for nome, anti, cor in [("sem anti-windup", False, AZUL), ("com anti-windup", True, LARANJA)]:
    r = simular(PID(**ganhos, anti_windup=anti), setpoint=lambda t: ALVO, t_final=5)
    pico = np.degrees(r["angulo"].max())
    eixo_a.plot(r["t"], np.degrees(r["angulo"]), color=cor, lw=2, label=f"{nome}  ·  pico {pico:.0f}°")
    eixo_u.plot(r["t"], r["tensao"], color=cor, lw=1.4)
    print(f"{nome:16s} pico = {pico:.1f}°")

eixo_a.axhline(360, color="k", ls="--", lw=1)
eixo_a.set_ylabel("ângulo (°)")
eixo_a.legend(fontsize=9, loc="lower right")
eixo_a.set_title("Volta completa (0° → 360°) com a fonte limitada a ±12 V", fontweight="bold")
eixo_u.axhspan(11.9, 12.1, color="gray", alpha=0.3)
eixo_u.axhspan(-12.1, -11.9, color="gray", alpha=0.3)
eixo_u.set_ylabel("tensão (V)")
eixo_u.set_xlabel("tempo (s)")
eixo_u.text(4.95, 9.5, "no limite (saturado)", ha="right", fontsize=8, color="gray")
salvar(fig, "03_windup.png")

if __name__ == "__main__":
    plt.show()
