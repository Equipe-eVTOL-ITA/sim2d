"""
Janela grafica do simulador.

Isolada do resto de proposito: o `no.py` so a importa quando `grafico:=true`.
Assim o modo headless e o modo lote nao carregam matplotlib nem precisam de
display -- que e o que permite rodar cinquenta simulacoes em segundos, e rodar
no CI.

O QUE ELA MOSTRA, e por que cada coisa importa:

  paredes           em preto, derivadas do mapa
  raios do LIDAR    em cinza claro, so os que retornaram
  drone VERDADEIRO  em azul, onde ele esta
  drone ESTIMADO    em laranja, onde a missao ACHA que ele esta

Os dois circulos separados sao o ponto da janela. Ver a laranja descolar da azul
e ver a deriva acontecer -- e ver a missao corrigi-la de volta e a unica forma
direta de saber que a correcao por LIDAR esta fazendo alguma coisa.
"""

from __future__ import annotations

import math


class Vista:

    def __init__(self, mundo):
        import matplotlib  # noqa: F401  (garante que a falta vire erro claro)
        import matplotlib.pyplot as plt

        # Backend interativo so se houver display. Sem isto, rodar sem X11
        # levanta uma excecao obscura em vez de dizer o que falta.
        self.plt = plt
        self.mundo = mundo

        self.fig, self.ax = plt.subplots(figsize=(7, 7))
        self.ax.set_aspect("equal")
        self.fig.canvas.manager.set_window_title("sim2d")

        x0, y0, x1, y1 = mundo.mapa.limites()
        margem = 0.5
        # Eixos do MAPA: x para o norte, y para o leste. Na tela, y horizontal e
        # x vertical -- que e como a planta do edital esta desenhada.
        self.ax.set_xlim(y0 - margem, y1 + margem)
        self.ax.set_ylim(x0 - margem, x1 + margem)
        self.ax.set_xlabel("y (leste) [m]")
        self.ax.set_ylabel("x (norte) [m]")

        for seg in mundo.segmentos:
            self.ax.plot([seg.y1, seg.y2], [seg.x1, seg.x2],
                         color="black", linewidth=2.5)

        for c in mundo.mapa.comodos:
            cx, cy = c.centro
            self.ax.text(cy, cx, c.nome, ha="center", va="center",
                         fontsize=7, color="#999999")

        self.raios, = self.ax.plot([], [], ".", color="#cccccc", markersize=1)
        self.verdadeiro, = self.ax.plot([], [], "o", color="tab:blue",
                                        markersize=9, label="verdade")
        self.estimado, = self.ax.plot([], [], "o", color="tab:orange",
                                      markersize=9, alpha=0.7, label="estimada")
        self.proa, = self.ax.plot([], [], "-", color="tab:blue", linewidth=2)
        self.ax.legend(loc="upper right", fontsize=8)

        self.titulo = self.ax.set_title("")
        plt.ion()
        plt.show(block=False)

    def desenhar(self) -> None:
        m = self.mundo
        v, e = m.verdade, m.estimada

        alcances, ang_min, inc = m.scan()
        xs, ys = [], []
        for i, d in enumerate(alcances):
            if math.isinf(d):
                continue
            # `yaw - a`: a mesma convencao anti-horaria de Mundo.scan().
            ang = v.yaw - (ang_min + i * inc)
            xs.append(v.y + d * math.sin(ang))
            ys.append(v.x + d * math.cos(ang))
        self.raios.set_data(xs, ys)

        self.verdadeiro.set_data([v.y], [v.x])
        self.estimado.set_data([e.y], [e.x])

        # Um risco na direcao da proa: sem ele nao da para ver a guinada, que e
        # justamente o erro que mais custa neste labirinto.
        L = 0.25
        self.proa.set_data([v.y, v.y + L * math.sin(v.yaw)],
                           [v.x, v.x + L * math.cos(v.yaw)])

        comodo = m.comodo_atual()
        self.titulo.set_text(
            f"{'COLIDIU' if m.colidiu else (comodo.nome if comodo else 'fora')}"
            f"   |  erro de localizacao: {m.erro_de_localizacao:.3f} m"
            f"   |  percorrido: {m.distancia_percorrida:.2f} m")

        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()
