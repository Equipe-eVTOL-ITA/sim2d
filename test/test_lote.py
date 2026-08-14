"""
Testes do modo lote.

Nao sobem ROS: o que se testa aqui e a varredura de parametros e o controle dos
processos, e ambos sao independentes do que a missao faz.
"""

import os
import subprocess
import time

from sim2d.lote import _combinacoes, _matar_grupo


# ── Varredura ───────────────────────────────────────────────────────────────

def test_sem_varia_roda_uma_vez():
    assert _combinacoes({}) == [{}]


def test_produto_cartesiano():
    combos = _combinacoes({"a": [1, 2], "b": [10, 20, 30]})
    assert len(combos) == 6
    assert {"a": 1, "b": 10} in combos
    assert {"a": 2, "b": 30} in combos


def test_um_parametro_varia_sozinho():
    assert _combinacoes({"deriva": [0.0, 0.05]}) == [
        {"deriva": 0.0}, {"deriva": 0.05}]


# ── O vazamento de processo ─────────────────────────────────────────────────

def test_matar_grupo_leva_o_neto_junto():
    """
    O defeito que este teste existe para impedir de voltar.

    `ros2 run` e um lancador: o no roda como FILHO dele. Matar so o processo que
    o Popen conhece deixa o no vivo, e o lote acumula um simulador e uma missao
    orfaos por execucao -- que continuam conversando entre si e envenenam as
    execucoes seguintes.

    O sintoma seria uma taxa de sucesso que piora ao longo do lote, sem relacao
    com o parametro que se pensa estar medindo. Aqui o `sh` faz o papel do
    `ros2 run` e o `sleep` o papel do no.
    """
    p = subprocess.Popen(
        ["sh", "-c", "sleep 300 & echo $!; wait"],
        stdout=subprocess.PIPE, text=True, start_new_session=True)
    neto = int(p.stdout.readline().strip())

    assert _vivo(neto), "o neto precisa estar vivo para o teste valer"
    _matar_grupo(p)

    for _ in range(50):
        if not _vivo(neto):
            break
        time.sleep(0.1)
    assert not _vivo(neto), f"o processo {neto} sobreviveu -- vazamento de volta"


def test_matar_grupo_aceita_processo_ja_morto():
    p = subprocess.Popen(["true"], start_new_session=True)
    p.wait()
    _matar_grupo(p)   # nao pode levantar


def _vivo(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except (ProcessLookupError, PermissionError):
        return False
    return True
