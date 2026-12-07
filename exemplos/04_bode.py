"""
04 · Resposta em frequência (Bode): o elo com a série de Fourier.

Pela série de Fourier, qualquer sinal é uma soma de senoides. Então, se soubermos o que
o sistema faz com CADA senoide, sabemos o que ele faz com qualquer sinal.

Para um sistema linear, uma senoide de frequência ω que entra sai como uma senoide
de MESMA frequência, só que:
  - multiplicada por um ganho |H(jω)|   (o gráfico de cima, em dB)
  - atrasada por uma fase ∠H(jω)        (o gráfico de baixo, em graus)

H(s) é a função de transferência da malha fechada (do setpoint até o ângulo):
  G(s) = K / (s·(tau·s + 1))                    (motor)
  C(s) = Kp + Ki/s + Kd·s/(tf·s + 1)            (PID com filtro na derivada)

  Detalhe importante: o nosso PID deriva a MEDIÇÃO, não o erro (para evitar o "chute"
  quando o setpoint salta). Então o termo D não "vê" o setpoint, só o ângulo medido:
      H = (Kp + Ki/s)·G / (1 + C·G)
  Se usássemos a fórmula de livro H = C·G/(1 + C·G), a curva NÃO bateria com a simulação
  nas frequências altas. Teoria e código precisam descrever o MESMO controlador.

Para conferir que a teoria bate com a simulação, colocamos senoides de verdade no setpoint,
simulamos e medimos a amplitude de saída (os pontos). Eles caem em cima da curva.

Rode:  py exemplos/04_bode.py
"""
import numpy as np
import matplotlib.pyplot as plt

from estilo import AZUL, LARANJA, salvar
from pid import PID, Motor, simular

Kp, Ki, Kd, tf = 12.0, 16.0, 1.2, 0.01
m = Motor()

w = np.logspace(-1, 2.5, 400)               # frequências de 0,1 a ~300 rad/s
s = 1j * w                                   # s = jω: é aqui que o "Laplace" vira "Fourier"
G = m.K / (s * (m.tau * s + 1))
C = Kp + Ki / s + Kd * s / (tf * s + 1)
H = (Kp + Ki / s) * G / (1 + C * G)     # D só age na medição (veja o comentário no topo)

ganho_db = 20 * np.log10(np.abs(H))
fase = np.degrees(np.unwrap(np.angle(H)))
banda = w[np.argmax(ganho_db < -3)]          # largura de banda: onde o ganho cai 3 dB

# --- conferência por simulação: senoide pequena no setpoint (pequena para não saturar a fonte)
pontos_w, pontos_db = [], []
for wt in [0.3, 1, 3, 6, 10, 20, 40]:
    periodo = 2 * np.pi / wt
    t_final = max(8.0, 12 * periodo)
    r = simular(PID(Kp=Kp, Ki=Ki, Kd=Kd, tf=tf), setpoint=lambda t, wt=wt: 0.05 * np.sin(wt * t), t_final=t_final, dt=5e-4)
    final = r["t"] > t_final - 4 * periodo          # só depois do transitório
    amp = (r["angulo"][final].max() - r["angulo"][final].min()) / 2
    pontos_w.append(wt)
    pontos_db.append(20 * np.log10(amp / 0.05))

fig, (eixo_g, eixo_f) = plt.subplots(2, 1, figsize=(9, 6.5), sharex=True)
eixo_g.semilogx(w, ganho_db, color=AZUL, lw=2, label="teoria: |H(jω)|")
eixo_g.semilogx(pontos_w, pontos_db, "o", color=LARANJA, ms=7, label="simulação com senoides")
eixo_g.axhline(-3, color="gray", ls=":", lw=1)
eixo_g.axvline(banda, color="gray", ls=":", lw=1)
eixo_g.text(banda * 1.08, 2, f"largura de banda ≈ {banda:.1f} rad/s\n(≈ {banda / (2 * np.pi):.1f} Hz)", fontsize=8)
eixo_g.set_ylabel("ganho (dB)")
eixo_g.set_ylim(-40, 8)
eixo_g.legend(fontsize=9, loc="lower left")
eixo_g.set_title("Malha fechada: o que o sistema faz com cada frequência", fontweight="bold")

eixo_f.semilogx(w, fase, color=AZUL, lw=2)
eixo_f.set_ylabel("fase (°)")
eixo_f.set_xlabel("frequência ω (rad/s)")
eixo_f.set_yticks([0, -45, -90, -135, -180])
salvar(fig, "04_bode.png")
print(f"largura de banda ≈ {banda:.2f} rad/s")

if __name__ == "__main__":
    plt.show()
