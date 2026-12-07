"""
pid.py: um controlador PID e um motor simulado, explicados linha a linha.

O PROBLEMA
----------
Queremos que o eixo de um motor vá para um ângulo (o "setpoint") e fique lá,
mesmo que alguém empurre o eixo (uma "perturbação", como uma carga extra).

O motor só entende TENSÃO (volts). O controlador olha o ERRO
(quanto falta para chegar no ângulo desejado) e decide a tensão:

    erro(t) = setpoint(t) − ângulo(t)

    u(t) =  Kp · erro                 (P: proporcional ao erro AGORA)
          + Ki · ∫ erro dt            (I: soma o erro do PASSADO)
          + Kd · d(erro)/dt           (D: olha a tendência, prevê o FUTURO)

  P: "estou longe → empurro forte". Sozinho, oscila ou para antes do alvo se houver carga.
  I: "faz tempo que estou errando → empurro cada vez mais". Elimina o erro que sobra.
  D: "estou chegando rápido demais → freio". Amortece as oscilações.
"""

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Motor:
    """
    Motor de corrente contínua controlando a POSIÇÃO de um eixo (modelo simplificado).

    Física (2ª lei de Newton para rotação):
        J · θ'' = torque do motor − atrito − carga
        J · θ'' = kt·u − b·θ' − carga

    Dividindo por b, ficamos com dois parâmetros intuitivos:
        tau · θ'' + θ' = K·u − carga/b
      K   = velocidade final por volt (rad/s por V): quanto o motor "corre" por volt
      tau = constante de tempo (s): quanto ele demora para ganhar velocidade (inércia)

    Em Laplace, isso é a função de transferência  G(s) = K / (s·(tau·s + 1)).
    """
    K: float = 4.0
    tau: float = 0.25
    u_max: float = 12.0          # a fonte só fornece ±12 V (saturação)
    angulo: float = 0.0          # θ (rad)
    velocidade: float = 0.0      # θ' (rad/s)

    def passo(self, u, dt, carga=0.0):
        """Avança a simulação dt segundos com tensão u. Retorna o novo ângulo."""
        u = float(np.clip(u, -self.u_max, self.u_max))      # a fonte não passa de ±12 V
        aceleracao = (self.K * u - carga - self.velocidade) / self.tau
        self.velocidade += aceleracao * dt                    # integra a aceleração → velocidade
        self.angulo += self.velocidade * dt                   # integra a velocidade → ângulo
        return self.angulo


@dataclass
class PID:
    """
    Controlador PID "de verdade", com os três cuidados que aparecem na prática:

    1) Derivada da MEDIÇÃO, não do erro: quando o setpoint dá um salto, a derivada do erro
       seria infinita ("derivative kick"). Derivando só o ângulo medido, isso some.
    2) Filtro na derivada: derivar amplifica ruído. Um filtro passa-baixa (constante tf)
       suaviza o termo D.
    3) Anti-windup: se o motor está no limite (12 V), não adianta o integrador continuar
       acumulando erro. Senão ele "enche" e depois causa um overshoot enorme.
    """
    Kp: float = 0.0
    Ki: float = 0.0
    Kd: float = 0.0
    tf: float = 0.01             # constante do filtro da derivada (s)
    u_max: float = 12.0
    anti_windup: bool = True
    _integral: float = field(default=0.0, repr=False)
    _d_filtrado: float = field(default=0.0, repr=False)
    _medida_anterior: float | None = field(default=None, repr=False)

    def calcular(self, setpoint, medida, dt):
        erro = setpoint - medida

        # --- P: reage ao erro de agora
        p = self.Kp * erro

        # --- D: taxa de variação da medida (com sinal trocado: medida subindo = erro caindo)
        if self._medida_anterior is None:
            self._medida_anterior = medida
        derivada = -(medida - self._medida_anterior) / dt
        self._medida_anterior = medida
        alfa = dt / (self.tf + dt)                        # filtro passa-baixa de 1ª ordem
        self._d_filtrado += alfa * (derivada - self._d_filtrado)
        d = self.Kd * self._d_filtrado

        # --- I: acumula o erro ao longo do tempo
        integral_nova = self._integral + erro * dt
        u = p + self.Ki * integral_nova + d

        # anti-windup ("integração condicional"): se a saída está saturada E o erro
        # empurraria ainda mais para a saturação, congela o integrador
        saturado = abs(u) > self.u_max and np.sign(u) == np.sign(erro)
        if not (self.anti_windup and saturado):
            self._integral = integral_nova
        u = p + self.Ki * self._integral + d
        return float(np.clip(u, -self.u_max, self.u_max))


def simular(pid, motor=None, setpoint=None, carga=None, t_final=5.0, dt=1e-3):
    """
    Roda a malha fechada:  setpoint → PID → tensão → motor → ângulo → (volta para o PID)

    setpoint(t) e carga(t) são funções do tempo. Retorna um dicionário de arrays.
    """
    motor = motor or Motor()
    setpoint = setpoint or (lambda t: np.pi / 2)          # padrão: ir para 90°
    carga = carga or (lambda t: 0.0)
    n = int(t_final / dt)
    t = np.arange(n) * dt
    ang, ref, u = np.zeros(n), np.zeros(n), np.zeros(n)
    for i in range(n):
        ref[i] = setpoint(t[i])
        u[i] = pid.calcular(ref[i], motor.angulo, dt)     # controlador decide a tensão
        ang[i] = motor.passo(u[i], dt, carga(t[i]))       # motor reage
    return {"t": t, "angulo": ang, "setpoint": ref, "tensao": u}


def metricas(r):
    """Números que engenheiros usam para comparar respostas a um degrau."""
    t, y, alvo = r["t"], r["angulo"], r["setpoint"][-1]
    overshoot = max(0.0, (y.max() - alvo) / alvo * 100)
    fora = np.where(np.abs(y - alvo) > 0.02 * abs(alvo))[0]          # faixa de ±2%
    acomodacao = t[fora[-1]] if len(fora) else 0.0
    return {"overshoot_%": overshoot, "acomodacao_s": acomodacao, "erro_final": alvo - y[-1]}


if __name__ == "__main__":
    carga = lambda t: 8.0 if t >= 2.5 else 0.0             # carga pendurada no eixo em t = 2,5 s
    for nome, c in [("P", PID(Kp=12)), ("PD", PID(Kp=12, Kd=1.2)), ("PID", PID(Kp=12, Ki=16, Kd=1.2))]:
        m = metricas(simular(c, carga=carga, t_final=6))
        print(f"{nome:4s} overshoot {m['overshoot_%']:5.1f}%   acomoda em {m['acomodacao_s']:.2f} s   erro final {np.degrees(m['erro_final']):+.2f}°")
