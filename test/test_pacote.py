"""
Teste do proprio package.xml.

O DEFEITO QUE ELE IMPEDE DE VOLTAR

Um `package.xml` malformado nao quebra a construcao. O colcon nao consegue
le-lo, REBAIXA o pacote de `ros.ament_python` para `python` puro, constroi,
instala tudo no lugar certo -- e nao gera os ganchos do ament. O resultado e
`ros2 run sim2d sim2d` respondendo "Package not found" com o pacote inteiro
visivel no disco, e nenhuma mensagem de erro em lugar nenhum.

Aconteceu por um travessao duplo dentro de um comentario XML, que e ilegal.
Custou uma sessao de depuracao no lugar errado.
"""

import pathlib

RAIZ = pathlib.Path(__file__).resolve().parent.parent


def test_o_package_xml_e_xml_valido():
    import xml.dom.minidom
    xml.dom.minidom.parse(str(RAIZ / "package.xml"))


def test_o_colcon_reconhece_o_pacote_como_ament_python():
    """
    O que realmente importa: nao basta ser XML valido, tem de ser um pacote ROS.

    Se este teste falhar com o de cima passando, o `package.xml` perdeu o
    `<build_type>` ou alguma tag obrigatoria -- e o sintoma em uso seria o
    pacote sumir do `ros2 run`.
    """
    from catkin_pkg.package import parse_package
    pacote = parse_package(str(RAIZ / "package.xml"))
    assert pacote.name == "sim2d"
    assert pacote.get_build_type() == "ament_python"
