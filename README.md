# Controle PID na prática: um motor simulado, explicado passo a passo

<p align="center">
  <img src="imagens/05_animacao.gif" alt="Eixo de motor seguindo o ângulo desejado" width="720">
</p>

O **PID** é o controlador mais usado no mundo. Ele está no piloto automático de carros, em drones, impressoras 3D, fornos industriais e no ar-condicionado. Este repositório simula um motor girando um eixo e mostra, com gráficos, **o que cada letra do PID faz**, como escolher os ganhos e o que dá errado na prática. Tudo em Python, com o código comentado linha a linha.

---

## 1. O problema

Queremos que o eixo de um motor vá para um ângulo (o **setpoint**, ex.: 90°) e **fique lá**, mesmo que alguém pendure um peso nele.

O motor só entende **tensão** (volts). O controlador olha o **erro**, ou seja, quanto falta para chegar, e decide a tensão:

```
             erro              tensão              ângulo
 setpoint ──►(+)──► [ PID ] ─────────► [ MOTOR ] ──────┬──► 
              ▲ −                                       │
              └─────────────── sensor ◄─────────────────┘
```

Isso é uma **malha fechada**: o resultado (ângulo) volta para o começo e corrige a próxima decisão.

## 2. As três letras

$$
u(t) = \underbrace{K_p \, e(t)}_{\text{P: presente}}
     + \underbrace{K_i \int_0^t e(\tau)\,d\tau}_{\text{I: passado}}
     + \underbrace{K_d \, \frac{de}{dt}}_{\text{D: futuro}}
$$

| Termo | Pergunta que ele faz | Efeito | Se exagerar |
|---|---|---|---|
| **P** · $K_p$ | "Quão longe estou **agora**?" | empurra proporcional ao erro | oscila muito |
| **I** · $K_i$ | "Há quanto tempo estou errando?" | acumula o erro e zera o que sobra | balança e pode ficar instável |
| **D** · $K_d$ | "Estou chegando rápido demais?" | freia antes de passar do ponto | fica lento e amplifica ruído |

![P, PD e PID com uma carga no eixo](imagens/01_p_pd_pid.png)

O que o gráfico mostra:
- **Só P (azul):** chega rápido mas oscila feio, passando 58% do alvo. Quando a carga entra em t = 2,5 s, ele **para 10° abaixo do alvo** e não sai de lá.
- **PD (verde):** o D funciona como amortecedor e a oscilação some. Mas com a carga o erro de 10° **continua**.
- **PID (laranja):** o I percebe que "faz tempo que falta um pouco" e vai aumentando a tensão até voltar a **90,0°**.

Por que o P sozinho não resolve a carga? Para segurar o peso, o motor precisa de uma tensão constante (≈ 2 V, veja o gráfico de baixo). Com só P, tensão = $K_p \times$ erro, então **só existe tensão se existir erro**. O integrador consegue manter a tensão mesmo com erro zero, porque ele "lembra" do passado.

---

## 3. O motor (a "planta")

Em [`pid.py`](pid.py), o motor é uma equação de física (2ª lei de Newton para rotação):

$$\tau\,\ddot\theta + \dot\theta = K\,u - \text{carga}$$

- $K = 4$ rad/s por volt: quanto o motor "corre" por volt.
- $\tau = 0{,}25$ s: a inércia, ou quanto ele demora para ganhar velocidade.
- A fonte só fornece **±12 V** (saturação).

O computador resolve a equação em passos de 1 ms (método de Euler):

```python
def passo(self, u, dt, carga=0.0):
    u = np.clip(u, -self.u_max, self.u_max)              # a fonte não passa de ±12 V
    aceleracao = (self.K * u - carga - self.velocidade) / self.tau
    self.velocidade += aceleracao * dt                    # integra aceleração → velocidade
    self.angulo += self.velocidade * dt                   # integra velocidade → ângulo
```

E a malha fechada é só um laço:

```python
for i in range(n):
    u[i] = pid.calcular(setpoint(t[i]), motor.angulo, dt)   # controlador decide
    ang[i] = motor.passo(u[i], dt, carga(t[i]))             # motor reage
```

## 4. O PID de verdade (não o do livro)

O PID "de livro" tem três problemas na prática, e o código trata os três:

```python
# 1) D sobre a MEDIÇÃO, não sobre o erro:
#    se o setpoint pula de 0° para 90°, a derivada do erro seria infinita ("derivative kick")
derivada = -(medida - self._medida_anterior) / dt

# 2) Filtro passa-baixa no D: derivar amplifica ruído do sensor
self._d_filtrado += alfa * (derivada - self._d_filtrado)

# 3) Anti-windup: se a fonte já está no limite, não adianta continuar integrando
saturado = abs(u) > self.u_max and np.sign(u) == np.sign(erro)
if not saturado:
    self._integral = integral_nova
```

---

## 5. Girando os botões

![Variando Kp, Ki e Kd](imagens/02_ganhos.png)

Cada painel muda **um** ganho e mantém os outros fixos:
- **Kp:** baixo deixa a resposta lenta e "mole". Alto deixa rápida, mas agressiva.
- **Ki = 0:** o erro da carga nunca some (linha de baixo no painel do meio). Ki muito alto deixa a resposta oscilando.
- **Kd:** pouco deixa oscilar. Muito deixa tudo lento e "travado".

Não existe ganho perfeito. Sempre há um **compromisso** entre rapidez, oscilação e robustez.

## 6. Windup: quando o integrador "enche"

![Com e sem anti-windup](imagens/03_windup.png)

Pedindo uma volta inteira (0° → 360°), o motor passa um bom tempo no limite de 12 V. **Sem anti-windup**, o integrador continua acumulando erro nesse tempo, mesmo sem poder ajudar. Quando o eixo chega, o integrador está "cheio" e empurra o eixo até **444°**. **Com anti-windup** (congelar o integrador enquanto a fonte está saturada), o pico cai para **379°**.

---

## 7. Resposta em frequência: o elo com Fourier

> Pela [série de Fourier](https://github.com/Tolonio/serie-de-fourier), qualquer sinal é uma soma de senoides. Então, se soubermos o que o sistema faz com **cada senoide**, sabemos o que ele faz com **qualquer sinal**.

Num sistema linear, uma senoide que entra sai com a **mesma frequência**, apenas multiplicada por um ganho e atrasada por uma fase. O **diagrama de Bode** mostra esses dois números para cada frequência:

![Diagrama de Bode da malha fechada](imagens/04_bode.png)

- **Até ~12 rad/s (2 Hz):** o eixo acompanha bem o comando (ganho ≈ 0 dB, ou seja, ×1). É a **largura de banda**.
- **Acima disso:** o motor não dá conta e a resposta despenca. A 40 rad/s ele só se move ~14% do que foi pedido.

A curva vem da teoria, com a função de transferência calculada em $s = j\omega$:

```python
s = 1j * w                                  # s = jω: aqui "Laplace" vira "Fourier"
G = K / (s * (tau * s + 1))                 # motor
C = Kp + Ki / s + Kd * s / (tf * s + 1)     # PID
H = (Kp + Ki / s) * G / (1 + C * G)         # malha fechada (D só na medição!)
```

Os **pontos laranja** vêm da simulação: colocamos senoides de verdade no setpoint e medimos a saída. Eles caem em cima da curva.

**Lição de engenharia:** a fórmula de livro seria $H = CG/(1+CG)$. Com ela, os pontos **não** batiam nas frequências altas. Como o nosso D age só na medição, o termo D sai do numerador. Teoria e código precisam descrever **o mesmo** controlador.

---

## Como rodar

```bash
git clone https://github.com/Tolonio/controle-pid.git
cd controle-pid
pip install -r requirements.txt

python pid.py                       # resumo: P × PD × PID com carga
python exemplos/01_p_pd_pid.py      # o papel de cada letra
python exemplos/02_ganhos.py        # varrendo Kp, Ki e Kd
python exemplos/03_windup.py        # saturação e anti-windup
python exemplos/04_bode.py          # resposta em frequência (teoria × simulação)
python exemplos/05_animacao.py      # gera o GIF do eixo
```

Para brincar com seus próprios ganhos:

```python
from pid import PID, simular, metricas
import numpy as np

r = simular(PID(Kp=20, Ki=10, Kd=2), setpoint=lambda t: np.radians(45), t_final=4)
print(metricas(r))     # overshoot, tempo de acomodação, erro final
```

```
controle-pid/
├─ pid.py        Motor (física) + PID (com anti-windup e filtro) + simulação
├─ exemplos/     um script por gráfico
└─ imagens/      gráficos e animação gerados
```

## Desafios
1. Coloque **ruído no sensor** (`medida + np.random.normal(0, 0.01)`). O que acontece com Kd alto? E com `tf` maior?
2. Troque a carga constante por uma carga **senoidal**. Em que frequência o PID tem mais dificuldade de rejeitar? Compare com o Bode.
3. Ache "na mão" ganhos que levem o eixo a 90° com **menos de 5% de overshoot** e acomodação em **menos de 0,5 s**. Use `metricas()`.

---

Licença MIT.
