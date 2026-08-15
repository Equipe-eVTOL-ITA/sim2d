"""
Modo lote: N execucoes variando parametros, e a taxa de sucesso no fim.

O QUE ISTO EXISTE PARA RESPONDER

"Funcionou" nao e um resultado. Uma travessia que da certo uma vez pode ser
sorte -- e num labirinto de comodos de 0,95 m com um drone de 40 cm, quase
sempre e. O numero que decide se a fase esta pronta e "47 de 50", e a coluna que
importa e onde ele DEIXA de ser 47.

Por isso o lote varre parametros em vez de repetir o mesmo caso: a pergunta util
nao e se a missao aguenta 2 cm/m de deriva, e sim a partir de quanto ela quebra.

COMO FUNCIONA

Cada execucao sobe dois processos -- o simulador e o binario da missao -- num
ROS_DOMAIN_ID proprio, e espera o veredito. O simulador escreve um JSON e
encerra assim que ha desfecho, entao uma execucao que bate no primeiro segundo
custa um segundo, e nao o timeout inteiro.

O dominio proprio nao e detalhe: sem ele, um processo sobrevivente da execucao
anterior conversa com a seguinte, e o lote passa a medir uma mistura das duas
sem dar nenhum sinal de que fez isso.

O ARQUIVO DE LOTE

    missao: ["ros2", "run", "fase4", "fase4"]
    mapa: cbr2026_fase4.yaml
    timeout: 120
    repeticoes: 5
    fixos:
      inicio_x: 4.17
      alvo_x: 0.5
    varia:
      deriva_por_metro: [0.0, 0.01, 0.02, 0.05]
      lidar_ruido: [0.005, 0.02]

`varia` e o produto cartesiano: 4 x 2 x 5 repeticoes = 40 execucoes.
"""

from __future__ import annotations

import argparse
import itertools
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import yaml


def _combinacoes(varia: dict) -> list[dict]:
    """Produto cartesiano de `varia`. Sem `varia`, uma unica combinacao vazia."""
    if not varia:
        return [{}]
    nomes = list(varia)
    return [dict(zip(nomes, vs)) for vs in itertools.product(*(varia[n] for n in nomes))]


def _args_ros(params: dict) -> list[str]:
    fora = ["--ros-args"]
    for k, v in params.items():
        if isinstance(v, bool):
            v = "true" if v else "false"
        fora += ["-p", f"{k}:={v}"]
    return fora


def uma_execucao(missao: list[str], params: dict, timeout: float,
                 dominio: int, pasta_logs: str | None = None,
                 rotulo: str = "run") -> dict:
    """
    Sobe simulador + missao, espera o veredito, devolve o que aconteceu.

    CADA EXECUCAO VAI PARA O SEU PROPRIO GRUPO DE PROCESSOS, e e o GRUPO que se
    mata no fim. Isto nao e zelo: `ros2 run` e um lancador que executa o no como
    FILHO seu, entao encerrar o `ros2 run` deixa o no vivo. Sem o grupo, o lote
    acumula um simulador e uma missao orfaos por execucao -- eles continuam
    conversando entre si, comendo CPU, e se dois calharem no mesmo dominio a
    execucao seguinte recebe odometria de um mundo que nao e o dela.

    O sintoma seria uma taxa de sucesso que piora conforme o lote avanca, sem
    nenhuma relacao com o parametro que se pensa estar medindo.

    A SAIDA DOS DOIS PROCESSOS E GUARDADA quando o desfecho nao e sucesso.

    A primeira versao mandava tudo para /dev/null, e o lote virou um oraculo:
    tres execucoes falhavam e nao havia como saber por que. Custou uma rodada
    inteira de suposicoes ate perceber que a resposta estava sendo jogada fora
    a cada execucao. Um lote que esconde o motivo da falha nao se depura.
    """
    env = dict(os.environ, ROS_DOMAIN_ID=str(dominio))
    fd, saida = tempfile.mkstemp(suffix=".json", prefix="sim2d_")
    os.close(fd)
    os.unlink(saida)

    log_sim = tempfile.NamedTemporaryFile(
        mode="w+", suffix=".log", prefix="sim2d_sim_", delete=False)
    log_missao = tempfile.NamedTemporaryFile(
        mode="w+", suffix=".log", prefix="sim2d_missao_", delete=False)

    p_sim = p_missao = None
    r: dict = {"veredito": "timeout"}   # o finally le isto; excecao antes da hora
    inicio = time.monotonic()
    try:
        p_sim = subprocess.Popen(
            ["ros2", "run", "sim2d", "sim2d"]
            + _args_ros({**params, "grafico": False, "resultado_json": saida}),
            env=env, stdout=log_sim, stderr=subprocess.STDOUT,
            start_new_session=True)

        # Uma folga para o simulador anunciar os topicos. Sem ela, a missao pode
        # comecar a comandar antes de haver quem escute, e o setpoint inicial se
        # perde -- uma falha que se parece com bug de navegacao e nao e.
        time.sleep(1.5)

        p_missao = subprocess.Popen(
            missao, env=env, stdout=log_missao, stderr=subprocess.STDOUT,
            start_new_session=True)

        while time.monotonic() - inicio < timeout:
            if p_sim.poll() is not None:
                break
            if p_missao.poll() is not None:
                # A missao terminou antes do veredito: da meio segundo para o
                # simulador registrar um sucesso que acabou de acontecer.
                time.sleep(0.5)
                break
            time.sleep(0.1)

        duracao = time.monotonic() - inicio
        if os.path.exists(saida):
            with open(saida, encoding="utf-8") as f:
                r = json.load(f)
        else:
            r = {"veredito": "timeout"}
        r["duracao"] = duracao
        r["saida_da_missao"] = _codigo(p_missao)
        r["saida_do_simulador"] = _codigo(p_sim)
        return r
    finally:
        for p in (p_missao, p_sim):
            if p is None:
                continue
            _matar_grupo(p)
        log_sim.close()
        log_missao.close()

        # Guarda os logs so quando ha o que investigar. Guardar sempre encheria
        # o disco num lote de cinquenta execucoes que deram certo.
        guardar = pasta_logs is not None and r.get("veredito") != "sucesso"
        for origem, nome in ((log_missao.name, "missao"), (log_sim.name, "sim")):
            if guardar:
                os.makedirs(pasta_logs, exist_ok=True)
                shutil.copyfile(origem, os.path.join(pasta_logs,
                                                     f"{rotulo}_{nome}.log"))
            os.unlink(origem)
        if os.path.exists(saida):
            os.unlink(saida)


def _codigo(p: subprocess.Popen | None) -> int | None:
    """Codigo de saida, ou None se o processo ainda estava vivo."""
    return None if p is None else p.poll()


def _matar_grupo(p: subprocess.Popen) -> None:
    """
    SIGTERM no grupo inteiro, SIGKILL no que sobrar.

    `os.killpg` e nao `p.terminate()`: e o filho do `ros2 run` que precisa
    morrer, e ele nao e o processo que o Popen conhece.
    """
    try:
        gid = os.getpgid(p.pid)
    except ProcessLookupError:
        return

    for sinal, espera in ((signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
        try:
            os.killpg(gid, sinal)
        except ProcessLookupError:
            return
        try:
            p.wait(timeout=espera)
            # O lancador saiu; o resto do grupo pode nao ter. Um SIGKILL de
            # varredura custa nada e fecha o caso.
            if sinal is signal.SIGTERM:
                continue
            return
        except subprocess.TimeoutExpired:
            continue

    try:
        os.killpg(gid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def _pacote_da_missao(missao: list[str]) -> str | None:
    """O pacote ROS que a missao usa, quando da para saber."""
    if len(missao) >= 3 and missao[0] == "ros2" and missao[1] == "run":
        return missao[2]
    return None


def _impressao_do_binario(pacote: str | None) -> float | None:
    """
    Devolve a marca de tempo mais recente sob o prefixo instalado do pacote.

    Serve para uma coisa so: perceber que alguem recompilou a missao NO MEIO do
    lote.
    """
    if pacote is None:
        return None
    try:
        from ament_index_python.packages import get_package_prefix
        raiz = get_package_prefix(pacote)
    except Exception:
        return None

    mais_recente = 0.0
    for pasta, _, arquivos in os.walk(raiz):
        for a in arquivos:
            try:
                mais_recente = max(mais_recente, os.path.getmtime(
                    os.path.join(pasta, a)))
            except OSError:
                continue
    return mais_recente or None


def _resolver_mapa(nome: str) -> str:
    """
    Caminho absoluto, aceitando `pacote:arquivo`.

    Os mapas das FASES moram no pacote da fase, e nao aqui: um mapa e dado da
    missao, e ter uma copia dele no simulador seria ter duas plantas para
    discordar entre si. `fase4:cbr2026_fase4.yaml` resolve pelo ament_index.
    """
    if os.path.isabs(nome) or os.path.exists(nome):
        return os.path.abspath(nome)

    from ament_index_python.packages import get_package_share_directory
    pacote, _, arquivo = nome.rpartition(":")
    if not pacote:
        pacote, arquivo = "sim2d", nome
    return os.path.join(get_package_share_directory(pacote), "maps", arquivo)


def main(args=None) -> int:
    ap = argparse.ArgumentParser(description="bateria de simulacoes do sim2d")
    ap.add_argument("config", help="YAML do lote")
    ap.add_argument("--json", help="grava o resultado bruto de cada execucao")
    ap.add_argument("--logs", metavar="DIR",
                    help="guarda a saida dos processos das execucoes que NAO "
                         "deram sucesso (padrao: ./lote_logs)",
                    default="lote_logs")
    ns = ap.parse_args(args)

    # Sem isto, um lote de meia hora nao imprime uma linha ate o fim quando a
    # saida e um arquivo ou um pipe, e nao ha como saber se ele esta andando.
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except AttributeError:
        pass

    with open(ns.config, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    missao = cfg["missao"]
    if isinstance(missao, str):
        missao = missao.split()
    timeout = float(cfg.get("timeout", 120))
    repeticoes = int(cfg.get("repeticoes", 1))
    fixos = dict(cfg.get("fixos") or {})
    fixos["mapa"] = _resolver_mapa(cfg["mapa"])

    # A IMPRESSAO DO BINARIO, tirada antes da primeira execucao.
    #
    # Recompilar a missao no meio de um lote invalida tudo o que vier depois: o
    # `colcon build` reescreve o executavel enquanto ele esta sendo lancado, e
    # as execucoes seguintes morrem em dois segundos sem sair do lugar.
    #
    # Custou duas rodadas de conclusao errada -- "a fase quebra a partir de
    # 0.05 de deriva" -- ate a mesma bateria, rodada sem ninguem recompilar,
    # dar 100% em todas as colunas. Um lote que mede um binario que muda nao
    # esta medindo nada, e por isso isto ABORTA em vez de avisar.
    pacote = _pacote_da_missao(missao)
    impressao = _impressao_do_binario(pacote)

    combos = _combinacoes(cfg.get("varia") or {})
    total = len(combos) * repeticoes
    print(f"{total} execucoes: {len(combos)} combinacoes x {repeticoes} "
          f"repeticoes, timeout {timeout:g}s\n")

    brutos, resumo = [], []
    n = 0
    for combo in combos:
        contagem: dict[str, int] = {}
        for r in range(repeticoes):
            n += 1
            # Semente distinta por repeticao: repetir a mesma seria rodar a
            # mesma execucao N vezes e chamar de amostra.
            agora = _impressao_do_binario(pacote)
            if impressao is not None and agora is not None and agora > impressao + 1.0:
                print(f"\n::ABORTADO:: o pacote '{pacote}' foi recompilado "
                      f"durante o lote, na execucao {n}. Os resultados a partir "
                      f"daqui mediriam um binario diferente dos anteriores.",
                      flush=True)
                return 2

            params = {**fixos, **combo, "semente": 1000 + n}
            # Dominios 1..101 em rodizio: o ROS 2 so aceita 0..101, e o 0 e o
            # que todo mundo usa por padrao -- inclusive um Gazebo aberto ao
            # lado, que envenenaria o lote.
            rotulo = f"{n:03d}_" + "_".join(
                f"{k}{v}" for k, v in combo.items()).replace(".", "p") or f"{n:03d}"
            res = uma_execucao(missao, params, timeout, dominio=1 + (n % 100),
                               pasta_logs=ns.logs, rotulo=rotulo)
            res["params"] = combo
            brutos.append(res)
            v = res["veredito"]
            contagem[v] = contagem.get(v, 0) + 1
            extra = ""
            if v != "sucesso":
                extra = (f"   (missao saiu com {res.get('saida_da_missao')}, "
                         f"log em {ns.logs}/{rotulo}_missao.log)")
            print(f"  [{n:>3}/{total}] {_rotulo(combo):<40} {v:<8} "
                  f"{res['duracao']:>5.1f}s{extra}", flush=True)

        resumo.append((combo, contagem))

    print()
    _tabela(resumo, repeticoes)

    if ns.json:
        with open(ns.json, "w", encoding="utf-8") as f:
            json.dump(brutos, f, indent=2)
        print(f"\nbruto em {ns.json}")

    # Codigo de saida diferente de zero se algo falhou, para o lote poder virar
    # portao de CI sem ninguem ter que ler a tabela.
    return 0 if all(c.get("sucesso", 0) == repeticoes for _, c in resumo) else 1


def _rotulo(combo: dict) -> str:
    return ", ".join(f"{k}={v}" for k, v in combo.items()) or "(padrao)"


def _tabela(resumo: list, repeticoes: int) -> None:
    largura = max((len(_rotulo(c)) for c, _ in resumo), default=10)
    print(f"{'combinacao':<{largura}}  {'sucesso':>9}  desfechos")
    print("-" * (largura + 32))
    for combo, contagem in resumo:
        ok = contagem.get("sucesso", 0)
        outros = ", ".join(f"{k}:{v}" for k, v in sorted(contagem.items())
                           if k != "sucesso")
        print(f"{_rotulo(combo):<{largura}}  {ok:>3}/{repeticoes:<3} "
              f"{100 * ok / repeticoes:>4.0f}%  {outros}")


if __name__ == "__main__":
    sys.exit(main())
