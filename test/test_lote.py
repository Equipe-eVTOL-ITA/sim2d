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


# ── A recompilação no meio do lote ──────────────────────────────────────────

def test_o_pacote_da_missao_sai_do_comando():
    from sim2d.lote import _pacote_da_missao
    assert _pacote_da_missao(["ros2", "run", "fase4", "fase4"]) == "fase4"
    assert _pacote_da_missao(["ros2", "run", "sim2d", "missao_reta", "-x"]) == "sim2d"
    # Comando que nao e `ros2 run`: nao da para saber, e nao ha o que vigiar.
    assert _pacote_da_missao(["python3", "minha_missao.py"]) is None
    assert _pacote_da_missao([]) is None


def test_a_impressao_muda_quando_um_arquivo_muda(tmp_path, monkeypatch):
    """
    A impressao que detecta recompilacao no meio do lote.

    O DEFEITO QUE ELA IMPEDE: recompilar a missao durante uma bateria reescreve
    o executavel enquanto ele esta sendo lancado, e as execucoes seguintes
    morrem em dois segundos sem sair do lugar. O lote passa a medir um binario
    diferente do que mediu ate ali, e nada na tabela denuncia isso.

    Custou duas rodadas de conclusao errada -- "a fase quebra a partir de 0.05
    de deriva" -- ate a mesma bateria, sem ninguem recompilar, dar 100%.
    """
    import sim2d.lote as lote

    prefixo = tmp_path / "prefixo"
    (prefixo / "lib").mkdir(parents=True)
    alvo = prefixo / "lib" / "missao"
    alvo.write_text("v1")

    monkeypatch.setattr(
        "ament_index_python.packages.get_package_prefix",
        lambda _p: str(prefixo))

    antes = lote._impressao_do_binario("qualquer")
    assert antes is not None

    os.utime(alvo, (antes + 10, antes + 10))
    depois = lote._impressao_do_binario("qualquer")
    assert depois > antes


def test_sem_pacote_nao_ha_o_que_vigiar():
    from sim2d.lote import _impressao_do_binario
    assert _impressao_do_binario(None) is None
