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
ros2 run sim2d missao_reta --ros-args -p pontos:="[4.175,0.475, 3.50,0.475]"
```

Na janela, dois círculos: **azul** onde o drone está, **laranja** onde a missão
*acha* que está. Vê-los se separarem é ver a deriva acontecer.

## O modo lote

```bash
ros2 run sim2d lote $(ros2 pkg prefix sim2d)/share/sim2d/lotes/travessia_reta.yaml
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

### O piso já medido

`lotes/travessia_reta.yaml`, com a missão de referência em **malha aberta** (não
lê o LIDAR, não corrige nada), no mapa preliminar:

| deriva | sucesso | onde falhou |
|---|---|---|
| 0 | 3/3 | — |
| 0,01 m/m | 2/3 | `corredor_1` |
| 0,02 m/m | 0/3 | `corredor_1` (3×) |
| 0,05 m/m | 0/3 | `estrangulamento_1`, `salao` |

**A malha aberta quebra entre 1 e 2 cm por metro percorrido.** E quebra com
apenas **7 cm** de erro de localização acumulado — porque uma janela de 60 cm
com um drone de 40 cm deixa 10 cm de folga por lado, e o percurso tem 10 m.

As colisões se concentram no `corredor_1`, a quarta travessia, ~6,5 m adentro:
é onde o erro acumulado alcança a folga pela primeira vez.

Isto é o **piso**, não a meta. É contra estes números que a navegação por LIDAR
tem de ser comparada — se ela não subir a coluna de 0,02 m/m para perto de 100%,
não está pagando o próprio custo.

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

Paredes **derivadas** de cômodos e janelas, não listadas à mão. Cada janela tem
`offset` ao longo da parede, porque o edital descreve janelas *"no canto
esquerdo"* e *"na metade inferior"* — um grafo que só guardasse 0/1 mandaria o
drone para o meio de uma parede sólida.

Ao carregar, o mapa **dispara um raio pelo meio de cada janela declarada** e
levanta erro se estiver bloqueado. É o que pega o vizinho que esqueceu de
declarar a mesma abertura: sem essa checagem, a parede dele continua no mapa e
tapa o vão, sem nenhum aviso, e o drone tenta atravessar parede.

> **As dimensões em `maps/cbr2026_fase4.yaml` são preliminares.** O edital dá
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

`mapa.py` e `mundo.py` não importam ROS. Mil passos de simulação cabem num teste
de milissegundos, e é por isso que a suíte inteira roda em menos de um segundo.
