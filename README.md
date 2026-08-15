# sim2d

Simulador 2D que **se faz passar pelo PX4**.

A missão não sabe que está num simulador: ela fala com a classe `Drone` como
sempre, a `Drone` fala com o que acredita ser o PX4, e quem responde é o `sim2d`.
O binário da fase roda **sem uma linha de diferença** — o mesmo que vai para o
Gazebo e para o drone.

É a mesma razão pela qual a `vision_geometry` foi extraída do nó ROS: testar o
programa que vai voar, e não uma cópia dele que pode divergir.

```
       ┌─────────────┐  /fmu/in/trajectory_setpoint   ┌───────┐
       │   missão    │ ─────────────────────────────▶ │       │
       │  (binário   │  /fmu/in/vehicle_command       │ sim2d │
       │   real)     │ ◀───────────────────────────── │       │
       └─────────────┘  /fmu/out/vehicle_odometry     └───────┘
                        /fmu/out/vehicle_status          │
                        /fmu/out/timesync_status         │ mapa YAML
                        /scan                            ▼
                                                    ray casting
```

## Para que serve

Para responder, **antes de haver LIDAR e antes de haver arena**, se a travessia
do labirinto é possível e sob que condições ela deixa de ser.

O que ele **não** testa: a cadeia de localização real
(`slam_toolbox → adaptador → slam_bridge → PX4`). O `sim2d` *fabrica* a
odometria — é justamente o que lhe permite mentir de propósito. Essa cadeia só se
valida no Gazebo com LIDAR simulado, e depois no drone.

## Rodando

```bash
# Com janela gráfica.
ros2 launch sim2d sim2d.launch.py

# Sem janela, e com a odometria derivando 2 cm por metro percorrido.
ros2 launch sim2d sim2d.launch.py grafico:=false deriva_por_metro:=0.02

# A missão de referência (malha aberta, não lê o LIDAR) noutro terminal.
ros2 run sim2d missao_reta --ros-args -p pontos:="[1.0,0.60, 2.40,0.60]"

# O mapa de uma FASE mora no pacote da fase, e não aqui.
ros2 launch sim2d sim2d.launch.py \
    mapa:=$(ros2 pkg prefix fase4)/share/fase4/maps/cbr2026_fase4.yaml
```

Na janela, dois círculos: **azul** onde o drone está, **laranja** onde a missão
*acha* que está. Vê-los se separarem é ver a deriva acontecer.

## O modo lote

```bash
# Auto-teste do simulador, sem depender de missão nenhuma (~1 min).
ros2 run sim2d lote $(ros2 pkg prefix sim2d)/share/sim2d/lotes/exemplo.yaml

# A bateria de uma fase mora no pacote da fase.
ros2 run sim2d lote $(ros2 pkg prefix fase4)/share/fase4/lotes/fase4.yaml
```

"Funcionou" não é um resultado. Num labirinto de cômodos de 0,95 m com um drone
de 40 cm, uma travessia que dá certo uma vez costuma ser sorte. O lote roda N
execuções variando parâmetros e imprime a taxa de sucesso por combinação — e a
pergunta útil não é se a missão aguenta 2 cm/m de deriva, é **a partir de quanto
ela quebra**.

Sai com código diferente de zero se alguma execução falhar, então serve de portão
de CI sem ninguém ter de ler a tabela.

**Ele aborta se o binário da missão for recompilado no meio.** Um `colcon build`
durante a bateria reescreve o executável enquanto ele está sendo lançado: as
execuções seguintes morrem em dois segundos sem sair do lugar, e nada na tabela
denuncia isso. Custou duas rodadas de conclusão errada — *"a fase quebra a partir
de 0,05 de deriva"* — até a mesma bateria, sem ninguém recompilar, dar 100% em
todas as colunas. Um lote que mede um binário que muda não está medindo nada.

**E ele guarda a saída das execuções que não deram sucesso**, em `lote_logs/`
por padrão. A primeira versão mandava tudo para `/dev/null` e o lote virava um
oráculo: três execuções falhavam e não havia como saber por quê.

### O que ele já mediu

As duas baterias da fase 4 (ambas em `fase4/lotes/`), no mapa preliminar do
labirinto. O piso é a **malha aberta** — a `missao_reta`, que não lê o LIDAR e
não corrige nada:

| deriva da odometria | malha aberta | navegação por LIDAR |
|---|---|---|
| 0 | 3/3 | 3/3 |
| 0,01 m/m | 1/3 | **3/3** |
| 0,02 m/m | 0/3 | **3/3** |
| 0,05 m/m | 0/3 | **3/3** |

As duas colunas vêm do **mesmo** detector de colisão. A primeira medição usou o
detector por raios, que não enxerga as quinas dos batentes e era otimista em até
2 cm; refeitas com a distância ponto-segmento, a coluna do LIDAR não mudou e a da
malha aberta piorou.

**A malha aberta quebra já em 1 cm por metro percorrido**, e quebra com poucos
centímetros de erro acumulado: uma janela de 60 cm com um drone de 40 cm
deixa 10 cm de folga por lado, e o percurso tem 10 m. As colisões se concentram
no `corredor_1`, a quarta travessia, ~6,5 m adentro — onde o erro alcança a
folga pela primeira vez.

Com o LIDAR corrigindo, as quatro colunas ficam em 100%. É a resposta à única
pergunta que decide se a correção paga o próprio custo.

> A coluna de 0,05 m/m deu **0/3** numa primeira medição, e era mentira: eu
> tinha recompilado a missão no meio da bateria. É a razão de o lote hoje
> abortar nesse caso.

## Por que a odometria pode mentir

Se o simulador publicasse odometria perfeita, a missão acertaria sempre e o teste
não diria nada sobre voo real — onde, sem GPS e no escuro, a odometria deriva. É
para corrigir essa deriva que o LIDAR existe nesta fase.

| parâmetro | o que faz |
|---|---|
| `deriva_por_metro` | erro acumulado por metro percorrido, em direção fixa por execução |
| `deriva_yaw_por_rad` | o mesmo para a guinada — o erro que mais custa num corredor |
| `ruido_odom` | jitter instantâneo; atrapalha bem menos que a deriva |
| `lidar_ruido` | desvio padrão dos alcances |

A deriva tem **direção sorteada uma vez por execução**, e não a cada passo: uma
deriva que sorteia direção a cada amostra se cancela na média e não testa nada.

E o veredito de sucesso é medido contra a **verdade**, nunca contra a estimada.
Julgar pela estimada faria a taxa de sucesso subir quanto pior fosse a odometria
— o lote mediria o próprio erro e chamaria de acerto.

## O mapa

Os mapas das **fases** moram no pacote da fase, e não aqui: um mapa é dado da
missão, e uma cópia dele no simulador seria uma segunda planta para discordar da
primeira. O `sim2d` aceita `pacote:arquivo` e resolve pelo `ament_index`. O que
mora aqui é o `maps/exemplo.yaml`, para o simulador ter o que rodar sozinho.

Paredes **derivadas** de cômodos e janelas, não listadas à mão. Cada janela tem
`offset` ao longo da parede, porque o edital descreve janelas *"no canto
esquerdo"* e *"na metade inferior"* — um grafo que só guardasse 0/1 mandaria o
drone para o meio de uma parede sólida.

Ao carregar, o mapa **dispara um raio pelo meio de cada janela declarada** e
levanta erro se estiver bloqueado. É o que pega o vizinho que esqueceu de
declarar a mesma abertura: sem essa checagem, a parede dele continua no mapa e
tapa o vão, sem nenhum aviso, e o drone tenta atravessar parede.

> **As dimensões do mapa do labirinto (em `fase4/maps/`) são preliminares.** O edital dá
> áreas (0,9 m², 3,7 m²) e não as medidas dos lados; os 0,95 m de lado e os
> 0,60 m de largura de janela são suposições. **Confira com a planta oficial** —
> sobretudo antes de concluir qualquer coisa sobre folga entre drone e parede.

## Os arquivos

| arquivo | o que é |
|---|---|
| `sim2d/mapa.py` | cômodos, janelas, paredes derivadas, ray casting. Puro. |
| `sim2d/mundo.py` | física, colisão, LIDAR, e a separação verdade/estimada. Puro. |
| `sim2d/no.py` | o nó ROS que personifica o PX4 |
| `sim2d/vista.py` | a janela gráfica; só é importada com `grafico:=true` |
| `sim2d/lote.py` | a bateria de execuções |
| `sim2d/missao_reta.py` | missão de referência em malha aberta |
| `maps/exemplo.yaml` | duas salas com janela fora do centro, para o simulador rodar sozinho |

`mapa.py` e `mundo.py` não importam ROS. Mil passos de simulação cabem num teste
de milissegundos, e é por isso que a suíte inteira roda em menos de um segundo.
