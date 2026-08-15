"""
O mundo do Gazebo, gerado a partir do MESMO mapa.

POR QUE GERAR EM VEZ DE DESENHAR

A planta do labirinto ja e lida por dois programas: a missao (`casa.hpp`) e este
simulador (`mapa.py`). Desenhar o mundo do Gazebo a mao criaria uma TERCEIRA
copia das dimensoes -- e a que menos gente olha, porque um `.sdf` so e
conferido quando alguem repara que o drone bate onde nao devia.

As tres divergindo produzem o pior sintoma possivel: a missao acerta no sim2d,
erra no Gazebo, e nada aponta para a causa, porque cada arquivo esta certo
sozinho.

OS EIXOS MUDAM, E ESSA E A PARTE QUE ERRA

O mapa usa a convencao do voo: x para o NORTE, y para o LESTE (o plano x-y do
FRD). O Gazebo usa ENU: x para o LESTE, y para o NORTE. Trocar os dois nao da
erro nenhum -- da um labirinto espelhado, que parece plausivel na tela e poe
todas as janelas do lado errado.

    sdf.x = mapa.y        (leste)
    sdf.y = mapa.x        (norte)
    sdf.z para cima

O `test_sdf.py` trava isso com um comodo assimetrico, porque num quadrado a
troca e invisivel.
"""

from __future__ import annotations

import math
from xml.sax.saxutils import escape

from .mapa import Mapa


def gerar_sdf(mapa: Mapa, nome: str = "labirinto", altura: float = 1.50,
              espessura: float = 0.05, escuro: bool = True) -> str:
    """
    Devolve o texto de um mundo SDF com as paredes derivadas do mapa.

    `altura` e `espessura` sao SUPOSICOES, como as dimensoes dos comodos: o
    edital nao as informa. A altura importa pouco para um LIDAR 2D e muito para
    a camera e para o efeito de solo; a espessura entra na folga das janelas, e
    portanto no unico numero que decide se a travessia e viavel.
    """
    corpos = []
    for i, seg in enumerate(mapa.segmentos()):
        corpos.append(_parede(i, seg, altura, espessura))

    # Escuro de proposito: a prova acontece sem iluminacao, e um mundo claro
    # esconderia justamente a razao de esta fase usar LIDAR em vez de camera.
    # A luz fica declarada e fraca, em vez de ausente, para o Gazebo ainda
    # renderizar alguma coisa para quem estiver olhando.
    intensidade = 0.05 if escuro else 0.8

    return f"""<?xml version="1.0" ?>
<!--
  GERADO por `ros2 run sim2d gerar_sdf`. NAO EDITE A MAO.

  As dimensoes vem do mesmo YAML que a missao e o sim2d leem. Editar aqui cria
  uma terceira copia da planta, e a divergencia aparece como "funciona no sim2d
  e bate no Gazebo", sem nada apontando para a causa.

  Eixos: o mapa usa x=norte, y=leste (FRD do voo); o Gazebo usa ENU. A conversao
  esta em sim2d/sdf.py e tem teste proprio.
-->
<sdf version="1.9">
  <world name="{escape(nome)}">
    <!--
      Os valores do mundo `default` do PX4, e nao inventados: e com eles que o
      lockstep do SITL foi ajustado.
    -->
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>

    <!--
      A LISTA COMPLETA DE PLUGINS DE SENSOR, e nao so os quatro obvios.

      Cada sensor do drone precisa do SISTEMA correspondente carregado NO
      MUNDO. Sem eles o sensor existe no modelo, nao produz dado nenhum, e o
      PX4 recusa armar com uma mensagem que nao menciona o mundo:

          Preflight Fail: Accel Sensor 0 missing
          Preflight Fail: barometer 0 missing
          Preflight Fail: Gyro Sensor 0 missing
          Arming denied: Resolve system health failures first

      A primeira versao deste gerador trazia so Physics, UserCommands,
      SceneBroadcaster e Sensors. Isso bastava para o mundo carregar, para o
      `gz sdf -k` dizer "Valid" e para o LIDAR publicar. Tudo isso passou, e o
      drone nao armava.

      (Sem travessao duplo em comentario de XML: ele e ilegal. Errei isso hoje
      no package.xml do sim2d e de novo aqui; da segunda vez o teste de XML
      valido pegou na hora.)
    -->
    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system"
            name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system"
            name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system"
            name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-magnetometer-system"
            name="gz::sim::systems::Magnetometer"/>
    <plugin filename="gz-sim-navsat-system"
            name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-contact-system"
            name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-apply-link-wrench-system"
            name="gz::sim::systems::ApplyLinkWrench"/>
    <plugin filename="gz-sim-sensors-system"
            name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <!--
      Sem isto o NavSat nao tem de onde tirar latitude e longitude, e o GPS
      simulado nao existe. Os valores sao os do mundo `default` do PX4.
    -->
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg>
      <longitude_deg>8.546163739800146</longitude_deg>
      <elevation>0</elevation>
    </spherical_coordinates>

    <light type="directional" name="sol">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>{intensidade} {intensidade} {intensidade} 1</diffuse>
      <specular>0 0 0 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>

    <model name="chao">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <material>
            <ambient>0.2 0.2 0.2 1</ambient>
            <diffuse>0.3 0.3 0.3 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

{chr(10).join(corpos)}
  </world>
</sdf>
"""


def _parede(i: int, seg, altura: float, espessura: float) -> str:
    """Um segmento do mapa vira uma caixa estatica."""
    # Centro e comprimento no referencial do MAPA.
    cx = (seg.x1 + seg.x2) / 2.0
    cy = (seg.y1 + seg.y2) / 2.0
    comprimento = math.hypot(seg.x2 - seg.x1, seg.y2 - seg.y1)
    # Angulo da parede no mapa, medido do norte para o leste.
    ang_mapa = math.atan2(seg.y2 - seg.y1, seg.x2 - seg.x1)

    # MAPA -> GAZEBO. x=norte,y=leste  ->  x=leste,y=norte.
    #
    # A posicao troca de componente. A guinada tambem inverte de sinal: no mapa
    # o angulo cresce do norte para o leste, e no ENU cresce do leste para o
    # norte. Sao a mesma rotacao vista de convencoes com maos trocadas.
    sx, sy = cy, cx
    yaw = math.pi / 2.0 - ang_mapa
    caixa = f"{comprimento:.4f} {espessura:.4f} {altura:.4f}"

    return f"""    <model name="parede_{i:03d}">
      <static>true</static>
      <pose>{sx:.4f} {sy:.4f} {altura / 2.0:.4f} 0 0 {yaw:.6f}</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{caixa}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{caixa}</size></box></geometry>
          <material>
            <ambient>0.35 0.32 0.28 1</ambient>
            <diffuse>0.45 0.42 0.38 1</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def main(args=None) -> int:
    import argparse
    import sys

    from .lote import _resolver_mapa
    from .mapa import carregar

    ap = argparse.ArgumentParser(
        description="gera o mundo do Gazebo a partir do mapa do labirinto")
    ap.add_argument("mapa", help="YAML da planta, ou `pacote:arquivo`")
    ap.add_argument("-o", "--saida", help="arquivo .sdf (padrao: stdout)")
    ap.add_argument("--nome", default="labirinto")
    ap.add_argument("--altura", type=float, default=1.50,
                    help="altura das paredes, em metros (SUPOSICAO)")
    ap.add_argument("--espessura", type=float, default=0.05,
                    help="espessura das paredes; entra na folga das janelas")
    ap.add_argument("--claro", action="store_true",
                    help="mundo iluminado; o padrao e escuro, como a prova")
    ns = ap.parse_args(args)

    mapa = carregar(_resolver_mapa(ns.mapa))
    texto = gerar_sdf(mapa, ns.nome, ns.altura, ns.espessura, escuro=not ns.claro)

    if ns.saida:
        with open(ns.saida, "w", encoding="utf-8") as f:
            f.write(texto)
        print(f"{len(mapa.segmentos())} paredes -> {ns.saida}", file=sys.stderr)
    else:
        print(texto)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
