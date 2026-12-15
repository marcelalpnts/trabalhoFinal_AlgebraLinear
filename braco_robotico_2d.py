"""
Simulação Interativa de um Braço Robótico Articulado (2 Segmentos) em 2D.

Este script implementa um manipulador planar de 2 elos em coordenadas homogêneas
no grupo euclidiano especial SE(2), reunindo os pilares de Álgebra Linear aplicada
à Robótica:

    1. Coordenadas homogêneas 2D: [x, y, 1]^T
    2. Matrizes elementares em SE(2): rotação R(theta) e translação T(tx, ty)
    3. Cinemática Direta (composição hierárquica pai -> filho):
           M_total = M_1 @ M_2 = (T(tx, ty) @ R(theta_1)) @ (T(L_1, 0) @ R(theta_2))
    4. Cinemática Inversa analítica via Lei dos Cossenos (eventos de clique)
    5. Espaço de Trabalho anular: alcance máximo (L_1 + L_2) e mínimo |L_1 - L_2|
    6. Matriz Inversa em SE(2) (M^-1): prova de reversibilidade levando o
       efetuador final global de volta à origem local [0, 0, 1]^T
    7. Interface interativa em tempo real com Matplotlib (Sliders + clique)
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TypedDict

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.axes import Axes
from matplotlib.backend_bases import MouseEvent
from matplotlib.figure import Figure
from matplotlib.patches import Arc, Circle, Wedge
from matplotlib.widgets import Slider


TOLERANCIA_SE2 = 1e-9
TOLERANCIA_ALCANCE_IK = 1e-9
TOLERANCIA_ANGULAR_LIMITE = 1e-9
TOLERANCIA_POSICAO_IK_RELATIVA = 1e-9
TOLERANCIA_RANK_RELATIVA_JACOBIANA = 1e-10
LIMIAR_PROXIMIDADE_SINGULARIDADE = 0.06


def _escalar_finito(valor: float, nome: str) -> float:
    """Converte uma entrada escalar real e finita para float."""
    try:
        bruto = np.asarray(valor)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"'{nome}' deve ser um escalar real finito.") from exc
    if bruto.shape != () or np.iscomplexobj(bruto) or not np.issubdtype(bruto.dtype, np.number):
        raise ValueError(f"'{nome}' deve ser um escalar real finito.")
    resultado = float(bruto)
    if not np.isfinite(resultado):
        raise ValueError(f"'{nome}' deve ser um escalar real finito.")
    return resultado


def _array_real_finita(valor, nome: str) -> np.ndarray:
    """Converte dados numéricos reais para float e rejeita valores não finitos."""
    try:
        bruto = np.asarray(valor)
        if np.iscomplexobj(bruto) or not np.issubdtype(bruto.dtype, np.number):
            raise ValueError
        resultado = np.asarray(bruto, dtype=float)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"'{nome}' deve conter valores numéricos reais.") from exc
    if not np.all(np.isfinite(resultado)):
        raise ValueError(f"'{nome}' deve conter apenas valores finitos.")
    return resultado


def _validar_resultado_finito(resultado: np.ndarray, nome: str) -> np.ndarray:
    if not np.all(np.isfinite(resultado)):
        raise ValueError(f"O resultado de '{nome}' não é representável como float finito.")
    return resultado


def criar_ponto_homogeneo(x: float, y: float) -> np.ndarray:
    """
    Cria um vetor coluna em coordenadas homogêneas para um ponto 2D (x, y).

    Matemática das Coordenadas Homogêneas:
    --------------------------------------
    No plano cartesiano R^2, uma translação f(x, y) = (x + tx, y + ty) não é uma
    transformação linear, pois não preserva a origem. Ao mergulhar R^2 no plano
    projetivo com terceira coordenada w = 1, representamos o ponto como vetor 3x1:

        p = | x |
            | y |
            | 1 |

    Com w = 1, rotações e translações tornam-se multiplicações por matrizes 3x3,
    permitindo compor cadeias articuladas por produto matricial.
    """
    x = _escalar_finito(x, "x")
    y = _escalar_finito(y, "y")
    return np.array([[x], [y], [1.0]], dtype=float)


def extrair_coordenadas_2d(ponto_homogeneo: np.ndarray) -> tuple[float, float]:
    """
    Converte um vetor coluna homogêneo [x_h, y_h, w]^T de volta para R^2.
    """
    vetor = _array_real_finita(ponto_homogeneo, "ponto homogêneo")
    if vetor.shape == (3,):
        vetor = vetor.reshape(3, 1)
    elif vetor.shape != (3, 1):
        raise ValueError(f"Esperado vetor de forma (3, 1) ou (3,), recebido {vetor.shape}.")

    w = float(vetor[2, 0])
    if w == 0.0:
        if vetor[0, 0] == 0.0 and vetor[1, 0] == 0.0:
            raise ValueError("O vetor homogêneo nulo não representa um ponto cartesiano.")
        raise ValueError("A coordenada homogênea w=0 representa direção, não um ponto.")
    with np.errstate(over="ignore", divide="ignore", invalid="ignore"):
        coordenadas = vetor[:2, 0] / w
    if not np.all(np.isfinite(coordenadas)):
        raise ValueError("A normalização homogênea não é representável como float finito.")
    return float(coordenadas[0]), float(coordenadas[1])


def criar_matriz_rotacao(angulo_graus: float) -> np.ndarray:
    """
    Constrói a matriz de rotação 3x3 em coordenadas homogêneas (anti-horário).

                   | cos(theta)  -sen(theta)   0 |
        R(theta) = | sen(theta)   cos(theta)   0 |
                   |     0            0        1 |
    """
    angulo_graus = _escalar_finito(angulo_graus, "ângulo em graus")
    theta = np.deg2rad(angulo_graus)
    c = float(np.cos(theta))
    s = float(np.sin(theta))
    return np.array([
        [c, -s, 0.0],
        [s,  c, 0.0],
        [0.0, 0.0, 1.0],
    ], dtype=float)


def criar_matriz_translacao(tx: float, ty: float) -> np.ndarray:
    """
    Constrói a matriz de translação 3x3 em coordenadas homogêneas por (tx, ty).

                    | 1   0   tx |
        T(tx, ty) = | 0   1   ty |
                    | 0   0    1 |
    """
    tx = _escalar_finito(tx, "tx")
    ty = _escalar_finito(ty, "ty")
    return np.array([
        [1.0, 0.0, tx],
        [0.0, 1.0, ty],
        [0.0, 0.0, 1.0],
    ], dtype=float)


def criar_matriz_transformacao(
    angulo_graus: float,
    tx: float,
    ty: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Compõe rotação e translação em uma matriz rígida M = T(tx, ty) @ R(theta).

    A multiplicação ocorre da direita para a esquerda sobre vetores coluna:
    primeiro gira o elo em torno da origem local e depois translada para (tx, ty).
    """
    matriz_rotacao = criar_matriz_rotacao(angulo_graus)
    matriz_translacao = criar_matriz_translacao(tx, ty)
    matriz_composta = matriz_translacao @ matriz_rotacao
    return matriz_composta, matriz_rotacao, matriz_translacao


def criar_matriz_inversa_se2(matriz: np.ndarray) -> np.ndarray:
    """
    Calcula analiticamente a matriz inversa M^-1 de uma transformação rígida em SE(2).

    Matemática da Inversa em SE(2):
    -------------------------------
    Toda matriz de transformação rígida 2D tem a forma em blocos:

            | R   t |        onde R é 2x2 ortogonal (R^-1 = R^T)
        M = | 0   1 |        e t = [tx, ty]^T é o vetor de translação.

    A inversa exata NÃO precisa de inversão numérica genérica: como a parte linear
    é uma rotação ortogonal, desfazemos primeiro a translação e a rotação via:

               | R^T   -R^T @ t |
        M^-1 = |  0        1    |

    Verificação algébrica:
        M^-1 @ M = | R^T @ R   R^T @ t - R^T @ t | = | I_2   0 | = I_3
                   |    0              1         |   |  0    1 |

    Em cadeias compostas M_total = M_1 @ M_2, vale a regra da ordem reversa:
        (M_1 @ M_2)^-1 = M_2^-1 @ M_1^-1
    """
    m = _array_real_finita(matriz, "matriz em SE(2)")
    if m.shape != (3, 3):
        raise ValueError(f"Esperada matriz 3x3 em SE(2); recebido {m.shape}.")
    # Entradas são convertidas para float64; 1e-9 tolera apenas o erro acumulado
    # esperado nas composições trigonométricas deste modelo.
    tolerancia = TOLERANCIA_SE2
    if not np.allclose(m[2, :], [0.0, 0.0, 1.0], atol=tolerancia, rtol=0.0):
        raise ValueError("A última linha de uma matriz em SE(2) deve ser [0, 0, 1].")

    rot_2x2 = m[:2, :2]
    if not np.allclose(rot_2x2.T @ rot_2x2, np.eye(2), atol=tolerancia, rtol=0.0):
        raise ValueError("O bloco linear 2x2 não é ortogonal; matriz fora de SE(2).")
    if not np.isclose(np.linalg.det(rot_2x2), 1.0, atol=tolerancia, rtol=0.0):
        raise ValueError("O determinante do bloco de rotação em SE(2) deve ser +1.")

    rot_transposta = rot_2x2.T
    translacao = m[:2, 2:3]
    translacao_inversa = -(rot_transposta @ translacao)

    inversa = np.eye(3, dtype=float)
    inversa[:2, :2] = rot_transposta
    inversa[:2, 2:3] = translacao_inversa
    return inversa


def aplicar_transformacao(matriz: np.ndarray, pontos_homogeneos: np.ndarray) -> np.ndarray:
    """Aplica uma matriz 3x3 a um vetor (3x1) ou matriz de pontos (3xN)."""
    matriz = _array_real_finita(matriz, "matriz de transformação")
    pontos = _array_real_finita(pontos_homogeneos, "pontos homogêneos")
    if matriz.shape != (3, 3):
        raise ValueError(f"Esperada matriz de transformação 3x3; recebido {matriz.shape}.")
    if pontos.shape == (3,):
        pontos = pontos.reshape(3, 1)
    if pontos.ndim != 2 or pontos.shape[0] != 3 or pontos.shape[1] == 0:
        raise ValueError("Os pontos homogêneos devem ter forma (3,), (3, 1) ou (3, N), com N ≥ 1.")
    with np.errstate(over="ignore", invalid="ignore"):
        resultado = matriz @ pontos
    return _validar_resultado_finito(resultado, "aplicação da transformação")


def calcular_comprimento_segmento(base: np.ndarray, ponta: np.ndarray) -> float:
    """Calcula a norma euclidiana ||ponta - base||_2 no plano 2D."""
    bx, by = extrair_coordenadas_2d(base)
    px, py = extrair_coordenadas_2d(ponta)
    return float(np.hypot(px - bx, py - by))


@dataclass(frozen=True)
class SegmentoBraco:
    """Define os parâmetros geométricos e articulares de um segmento do braço."""

    comprimento: float
    angulo_graus: float
    nome: str


@dataclass(frozen=True)
class EstadoSegmento:
    """Armazena matrizes e posições locais/globais de um segmento após Cinemática Direta."""

    segmento: SegmentoBraco
    offset_local: tuple[float, float]
    matriz_rotacao: np.ndarray
    matriz_translacao: np.ndarray
    matriz_local: np.ndarray
    matriz_acumulada: np.ndarray
    base_local: np.ndarray
    ponta_local: np.ndarray
    base_global: np.ndarray
    ponta_global: np.ndarray


@dataclass(frozen=True)
class ResultadoCinematicaInversa:
    """Resultado do cálculo analítico da Cinemática Inversa pela Lei dos Cossenos."""

    angulo_1_graus: float
    angulo_2_graus: float
    alvo_original: tuple[float, float]
    alvo_alcancavel: tuple[float, float]
    dentro_alcance: bool
    distancia_base: float
    distancia_projecao: float
    erro_posicao: float
    tolerancia_posicao: float
    solucao_valida: bool
    alvo_alcancado: bool


class _ResultadoResiduoIK(TypedDict):
    distancia_projecao: float
    erro_posicao: float
    tolerancia_posicao: float
    solucao_valida: bool
    alvo_alcancado: bool


def calcular_cinematica_direta(
    segmentos: list[SegmentoBraco],
    tx_base: float = 0.0,
    ty_base: float = 0.0,
) -> list[EstadoSegmento]:
    """
    Calcula a Cinemática Direta de uma cadeia articulada multiplicando matrizes em SE(2).

    Hierarquia das Multiplicações de Matrizes:
    ------------------------------------------
        M_1 = T(tx, ty) @ R(theta_1)     (Referencial {1} no Referencial Global {0})
        M_2 = T(L_1, 0) @ R(theta_2)     (Referencial {2} no Referencial Local {1})
        M_total = M_1 @ M_2 = (T(tx, ty) @ R(theta_1)) @ (T(L_1, 0) @ R(theta_2))

    - Da DIREITA para a ESQUERDA sobre p_{2} = [L_2, 0, 1]^T:
      1) R(theta_2) gira o 2º segmento em torno da própria junta local (0, 0)_{2}.
      2) T(L_1, 0) acopla sua base na extremidade (L_1, 0) do 1º segmento em {1}.
      3) R(theta_1) gira o conjunto acoplado (elos 1 + 2) por theta_1.
      4) T(tx, ty) posiciona a base do manipulador no referencial global {0}.

    - Da ESQUERDA para a DIREITA (hierarquia Pai -> Filho):
      `M_acumulada = M_acumulada @ M_local` propaga o referencial do elo pai
      para o elo filho. Como o produto matricial não é comutativo (M_1 @ M_2 != M_2 @ M_1),
      a ordem mantém a Junta 2 acoplada exatamente na ponta do 1º segmento.
    """
    if not isinstance(segmentos, (list, tuple)) or not segmentos:
        raise ValueError("A cadeia cinemática deve possuir ao menos um segmento.")
    tx_base = _escalar_finito(tx_base, "tx_base")
    ty_base = _escalar_finito(ty_base, "ty_base")

    estados: list[EstadoSegmento] = []
    matriz_acumulada = np.eye(3, dtype=float)
    offset_x, offset_y = tx_base, ty_base

    for seg in segmentos:
        if not isinstance(seg, SegmentoBraco):
            raise ValueError("Cada elemento da cadeia deve ser um SegmentoBraco.")
        comprimento = _escalar_finito(seg.comprimento, f"comprimento de '{seg.nome}'")
        angulo_graus = _escalar_finito(seg.angulo_graus, f"ângulo de '{seg.nome}'")
        if comprimento <= 0.0:
            raise ValueError(
                f"O comprimento de '{seg.nome}' deve ser positivo; recebido {comprimento}."
            )

        matriz_local, matriz_r, matriz_t = criar_matriz_transformacao(
            angulo_graus=angulo_graus,
            tx=offset_x,
            ty=offset_y,
        )
        # Multiplicação sequencial à direita: encadeia {0} <- {1} <- {2}.
        with np.errstate(over="ignore", invalid="ignore"):
            matriz_acumulada = matriz_acumulada @ matriz_local
        _validar_resultado_finito(matriz_acumulada, "cinemática direta")

        base_local = criar_ponto_homogeneo(0.0, 0.0)
        ponta_local = criar_ponto_homogeneo(comprimento, 0.0)
        pontos_locais = np.hstack([base_local, ponta_local])

        pontos_globais = aplicar_transformacao(matriz_acumulada, pontos_locais)
        estados.append(
            EstadoSegmento(
                segmento=seg,
                offset_local=(offset_x, offset_y),
                matriz_rotacao=matriz_r,
                matriz_translacao=matriz_t,
                matriz_local=matriz_local,
                matriz_acumulada=matriz_acumulada.copy(),
                base_local=base_local,
                ponta_local=ponta_local,
                base_global=pontos_globais[:, 0:1],
                ponta_global=pontos_globais[:, 1:2],
            )
        )

        # Próximo segmento nasce acoplado na extremidade (L_i, 0) do segmento atual.
        offset_x, offset_y = comprimento, 0.0

    return estados


def _normalizar_angulo_graus(angulo: float) -> float:
    """Normaliza um ângulo em graus para o intervalo [-180, 180]."""
    normalizado = ((angulo + 180.0) % 360.0) - 180.0
    if abs(normalizado + 180.0) < TOLERANCIA_ANGULAR_LIMITE and angulo > 0.0:
        return 180.0
    return float(np.clip(normalizado, -180.0, 180.0))


def _distancia_angular(a: float, b: float) -> float:
    """Menor distância angular em graus entre dois ângulos no círculo."""
    return abs(_normalizar_angulo_graus(a - b))


def calcular_jacobiana(
    theta1_graus: float,
    theta2_graus: float,
    comprimento_1: float,
    comprimento_2: float,
) -> np.ndarray:
    """Calcula a Jacobiana 2×2 da posição do efetuador planar.

    Para q=(θ1, θ2), a cinemática direta é
    x=tx+L1 cos(θ1)+L2 cos(θ1+θ2) e
    y=ty+L1 sen(θ1)+L2 sen(θ1+θ2). Derivando x e y em relação a cada
    ângulo obtêm-se as quatro entradas devolvidas abaixo. Os ângulos são
    recebidos em graus para manter a convenção da API, convertidos internamente
    para radianos. Assim, J relaciona velocidades articulares em rad/s à
    velocidade cartesiana do efetuador em unidades/s.

    O determinante analítico é L1·L2·sen(θ2), com θ2 em radianos. A função
    devolve a matriz; a verificação numérica do determinante e do posto é feita
    pela análise apresentada no terminal.
    """
    theta1_graus = _escalar_finito(theta1_graus, "theta1_graus")
    theta2_graus = _escalar_finito(theta2_graus, "theta2_graus")
    comprimento_1 = _escalar_finito(comprimento_1, "comprimento_1")
    comprimento_2 = _escalar_finito(comprimento_2, "comprimento_2")
    if comprimento_1 <= 0.0 or comprimento_2 <= 0.0:
        raise ValueError("Os comprimentos dos segmentos devem ser positivos.")

    theta1, theta2 = np.deg2rad([theta1_graus, theta2_graus])
    theta12 = theta1 + theta2
    seno1, cosseno1 = np.sin(theta1), np.cos(theta1)
    seno12, cosseno12 = np.sin(theta12), np.cos(theta12)
    jacobiana = np.array([
        [-comprimento_1 * seno1 - comprimento_2 * seno12, -comprimento_2 * seno12],
        [comprimento_1 * cosseno1 + comprimento_2 * cosseno12, comprimento_2 * cosseno12],
    ], dtype=float)
    return _validar_resultado_finito(jacobiana, "cálculo da Jacobiana")


def _medir_residuo_ik(
    theta1_graus: float,
    theta2_graus: float,
    comprimento_1: float,
    comprimento_2: float,
    tx_base: float,
    ty_base: float,
    alvo_alcancavel: tuple[float, float],
    alvo_original: tuple[float, float],
    dentro_alcance: bool,
) -> _ResultadoResiduoIK:
    """Confere a IK por cinemática direta e separa resíduo de projeção."""
    estados = calcular_cinematica_direta(
        [
            SegmentoBraco(comprimento_1, theta1_graus, "Segmento 1"),
            SegmentoBraco(comprimento_2, theta2_graus, "Segmento 2"),
        ],
        tx_base,
        ty_base,
    )
    posicao_calculada = np.asarray(extrair_coordenadas_2d(estados[-1].ponta_global))
    posicao_esperada = np.asarray(alvo_alcancavel)
    erro_posicao = float(np.linalg.norm(posicao_calculada - posicao_esperada, ord=2))
    distancia_projecao = float(
        np.linalg.norm(np.asarray(alvo_original) - posicao_esperada, ord=2)
    )
    escala = max(
        1.0,
        comprimento_1 + comprimento_2,
        *(abs(valor) for valor in (*alvo_original, *alvo_alcancavel, tx_base, ty_base)),
    )
    tolerancia_posicao = TOLERANCIA_POSICAO_IK_RELATIVA * escala
    solucao_valida = erro_posicao <= tolerancia_posicao
    return {
        "distancia_projecao": distancia_projecao,
        "erro_posicao": erro_posicao,
        "tolerancia_posicao": tolerancia_posicao,
        "solucao_valida": solucao_valida,
        "alvo_alcancado": bool(
            dentro_alcance
            and solucao_valida
            and distancia_projecao <= tolerancia_posicao
        ),
    }


def calcular_cinematica_inversa(
    alvo_x: float,
    alvo_y: float,
    comprimento_1: float,
    comprimento_2: float,
    tx_base: float = 0.0,
    ty_base: float = 0.0,
    angulo_1_atual_graus: float | None = None,
    angulo_2_atual_graus: float | None = None,
) -> ResultadoCinematicaInversa:
    """
    Calcula (theta_1, theta_2) por Cinemática Inversa usando a Lei dos Cossenos.

    Matemática da Lei dos Cossenos no Triângulo (Base, Junta 2, Alvo):
    ------------------------------------------------------------------
    Seja (dx, dy) = (alvo_x - tx_base, alvo_y - ty_base) e d = sqrt(dx^2 + dy^2).
    O espaço de trabalho alcançável do braço é o anel:
        R_min = |L_1 - L_2| <= d <= L_1 + L_2 = R_max

    Se d estiver fora de [R_min, R_max], projetamos o alvo no ponto alcançável
    mais próximo na fronteira do anel ao longo da mesma direção phi = atan2(dy, dx).

    1) Ângulo relativo do cotovelo (theta_2):
       Pela Lei dos Cossenos no triângulo de lados L_1, L_2 e d (ângulo interno pi - |theta_2|):
           d^2 = L_1^2 + L_2^2 + 2 * L_1 * L_2 * cos(theta_2)
           cos(theta_2) = (d^2 - L_1^2 - L_2^2) / (2 * L_1 * L_2)
       Existem duas soluções simétricas: +theta_2_abs e -theta_2_abs.

    2) Ângulo da base (theta_1):
       O ângulo de desvio entre o vetor-alvo e o primeiro elo é obtido de forma
       estável por atan2(L_2 sen(theta_2), L_1 + L_2 cos(theta_2)). Então
       theta_1 = phi - desvio, com phi = atan2(dy, dx). Para o ramo de cotovelo
       acima, theta_2 é negativo e a mesma expressão produz o desvio assinado.

    Entre os dois ramos válidos, escolhe-se o mais próximo da configuração articular
    atual para evitar inversões bruscas de cotovelo durante cliques contínuos.
    """
    alvo_x = _escalar_finito(alvo_x, "alvo_x")
    alvo_y = _escalar_finito(alvo_y, "alvo_y")
    comprimento_1 = _escalar_finito(comprimento_1, "comprimento_1")
    comprimento_2 = _escalar_finito(comprimento_2, "comprimento_2")
    tx_base = _escalar_finito(tx_base, "tx_base")
    ty_base = _escalar_finito(ty_base, "ty_base")
    if comprimento_1 <= 0.0 or comprimento_2 <= 0.0:
        raise ValueError("Os comprimentos dos segmentos devem ser positivos.")
    if angulo_1_atual_graus is not None:
        angulo_1_atual_graus = _escalar_finito(angulo_1_atual_graus, "angulo_1_atual_graus")
    if angulo_2_atual_graus is not None:
        angulo_2_atual_graus = _escalar_finito(angulo_2_atual_graus, "angulo_2_atual_graus")

    dx = alvo_x - tx_base
    dy = alvo_y - ty_base
    distancia_original = float(np.hypot(dx, dy))

    alcance_max = comprimento_1 + comprimento_2
    alcance_min = abs(comprimento_1 - comprimento_2)
    dentro_alcance = (
        alcance_min - TOLERANCIA_ALCANCE_IK
        <= distancia_original
        <= alcance_max + TOLERANCIA_ALCANCE_IK
    )

    if distancia_original == 0.0:
        phi = np.deg2rad(angulo_1_atual_graus if angulo_1_atual_graus is not None else 0.0)
    else:
        phi = float(np.arctan2(dy, dx))

    d = float(np.clip(distancia_original, alcance_min, alcance_max))
    alvo_alcancavel = (
        tx_base + d * float(np.cos(phi)),
        ty_base + d * float(np.sin(phi)),
    )
    if not np.all(np.isfinite(alvo_alcancavel)):
        raise ValueError("A projeção do alvo não é representável como float finito.")

    # Caso degenerado: L_1 == L_2 e alvo exatamente sobre a base (d == 0).
    if d == 0.0:
        theta1_deg = _normalizar_angulo_graus(float(np.rad2deg(phi)))
        validacao = _medir_residuo_ik(
            theta1_deg, 180.0, comprimento_1, comprimento_2, tx_base, ty_base,
            alvo_alcancavel, (alvo_x, alvo_y), dentro_alcance,
        )
        return ResultadoCinematicaInversa(
            angulo_1_graus=theta1_deg,
            angulo_2_graus=180.0,
            alvo_original=(alvo_x, alvo_y),
            alvo_alcancavel=alvo_alcancavel,
            dentro_alcance=dentro_alcance,
            distancia_base=distancia_original,
            **validacao,
        )

    cos_theta2 = np.clip(
        (d**2 - comprimento_1**2 - comprimento_2**2) / (2.0 * comprimento_1 * comprimento_2),
        -1.0,
        1.0,
    )
    # atan2 do seno obtido pela fórmula de Heron evita o cancelamento de
    # arccos próximo das configurações totalmente estendida ou dobrada.
    seno_theta2_abs = np.sqrt(
        max(0.0, (alcance_max**2 - d**2) * (d**2 - alcance_min**2))
    ) / (2.0 * comprimento_1 * comprimento_2)
    theta2_abs = float(np.arctan2(seno_theta2_abs, cos_theta2))

    denominador_theta1 = comprimento_1 + comprimento_2 * cos_theta2
    seno_theta2 = seno_theta2_abs
    delta_theta1_baixo = float(
        np.arctan2(comprimento_2 * seno_theta2, denominador_theta1)
    )
    delta_theta1_cima = float(
        np.arctan2(-comprimento_2 * seno_theta2, denominador_theta1)
    )
    solucoes = [
        (
            _normalizar_angulo_graus(float(np.rad2deg(phi - delta_theta1_baixo))),
            _normalizar_angulo_graus(float(np.rad2deg(theta2_abs))),
        ),
        (
            _normalizar_angulo_graus(float(np.rad2deg(phi - delta_theta1_cima))),
            _normalizar_angulo_graus(float(np.rad2deg(-theta2_abs))),
        ),
    ]

    if angulo_1_atual_graus is not None and angulo_2_atual_graus is not None:
        theta1_escolhido, theta2_escolhido = min(
            solucoes,
            key=lambda par: (
                _distancia_angular(par[0], angulo_1_atual_graus)
                + _distancia_angular(par[1], angulo_2_atual_graus)
            ),
        )
    else:
        theta1_escolhido, theta2_escolhido = solucoes[0]

    validacao = _medir_residuo_ik(
        theta1_escolhido, theta2_escolhido,
        comprimento_1, comprimento_2, tx_base, ty_base,
        alvo_alcancavel, (alvo_x, alvo_y), dentro_alcance,
    )

    return ResultadoCinematicaInversa(
        angulo_1_graus=theta1_escolhido,
        angulo_2_graus=theta2_escolhido,
        alvo_original=(alvo_x, alvo_y),
        alvo_alcancavel=alvo_alcancavel,
        dentro_alcance=dentro_alcance,
        distancia_base=distancia_original,
        **validacao,
    )


def verificar_rigidez(
    estados: list[EstadoSegmento],
) -> tuple[float, float, float, bool]:
    """
    Verifica a rigidez (isometria em SE(2)) de cada segmento após Cinemática Direta.

    Checa para cada elo det(M)=1, preservação de comprimento com norma euclidiana
    ||ponta-base||_2, ortogonalidade com norma de Frobenius
    ||Q^T Q-I||_F e resíduo da inversa ||M M^-1-I||_F. As tolerâncias são
    absolutas de 1e-9 para determinante, ortogonalidade e inversa. Para
    comprimentos, usa-se 1e-9·max(1, |L_i|), com a mesma escala numérica.

    Retorna (erro_max_det, erro_max_comp, erro_max_ort, tudo_ok).
    """
    if not isinstance(estados, (list, tuple)) or not estados:
        raise ValueError("A verificação de rigidez exige ao menos um estado de segmento.")

    identidade_2 = np.eye(2, dtype=float)
    identidade_3 = np.eye(3, dtype=float)
    erro_max_det = 0.0
    erro_max_comp = 0.0
    erro_max_ort = 0.0
    tudo_ok = True

    print("\n7) Verificação de rigidez (transformação isométrica em SE(2)):")
    for estado in estados:
        matriz = _array_real_finita(estado.matriz_acumulada, "matriz acumulada")
        if matriz.shape != (3, 3):
            raise ValueError("Cada matriz acumulada deve ter dimensão 3x3.")
        det_m = float(np.linalg.det(matriz))
        comp_medido = calcular_comprimento_segmento(estado.base_global, estado.ponta_global)
        comp_esperado = float(estado.segmento.comprimento)
        bloco_q = matriz[:2, :2]
        erro_ort = float(np.linalg.norm(bloco_q.T @ bloco_q - identidade_2, ord="fro"))
        inversa = criar_matriz_inversa_se2(matriz)
        erro_inv = float(np.linalg.norm(matriz @ inversa - identidade_3, ord="fro"))
        tolerancia_comp = TOLERANCIA_SE2 * max(1.0, abs(comp_esperado))

        det_ok = abs(det_m - 1.0) <= TOLERANCIA_SE2
        comp_ok = abs(comp_medido - comp_esperado) <= tolerancia_comp
        ort_ok = erro_ort <= TOLERANCIA_SE2
        inv_ok = erro_inv <= TOLERANCIA_SE2
        seg_ok = det_ok and comp_ok and ort_ok and inv_ok
        status_seg = "OK" if seg_ok else "FALHOU"

        erro_max_det = max(erro_max_det, abs(det_m - 1.0))
        erro_max_comp = max(erro_max_comp, abs(comp_medido - comp_esperado))
        erro_max_ort = max(erro_max_ort, erro_ort)
        tudo_ok = tudo_ok and seg_ok

        print(
            f"   - {estado.segmento.nome}: det(M_acum) = {det_m:.4f} (esperado 1.0000) | "
            f"||Δp||₂ = {comp_medido:.4f} (esperado {comp_esperado:.4f}) | "
            f"||Q^T Q-I||_F = {erro_ort:.2e} | "
            f"||M M^-1-I||_F = {erro_inv:.2e} -> {status_seg}"
        )

    return erro_max_det, erro_max_comp, erro_max_ort, tudo_ok


def exibir_analise_jacobiana(theta1_graus: float, theta2_graus: float, l1: float, l2: float) -> None:
    """Exibe determinante, posto e classificação diferencial da configuração atual."""
    jacobiana = calcular_jacobiana(theta1_graus, theta2_graus, l1, l2)
    det_numerico = float(np.linalg.det(jacobiana))
    theta2_rad = float(np.deg2rad(theta2_graus))
    det_analitico = float(l1 * l2 * np.sin(theta2_rad))
    residuo_det = abs(det_numerico - det_analitico)
    tolerancia_posto = TOLERANCIA_RANK_RELATIVA_JACOBIANA * max(l1, l2)
    posto = int(np.linalg.matrix_rank(jacobiana, tol=tolerancia_posto))
    razao_singularidade = abs(float(np.sin(theta2_rad)))

    if posto == 1:
        classificacao = "Singular (posto 1)"
    elif posto == 2 and razao_singularidade < LIMIAR_PROXIMIDADE_SINGULARIDADE:
        classificacao = "Próxima de singularidade (alerta heurístico)"
    else:
        classificacao = "Regular (posto 2)"

    print("\n8) Análise diferencial — Matriz Jacobiana:")
    print("   J = ∂(x,y)/∂(θ1,θ2), com ângulos articulares em radianos:")
    print(jacobiana)
    print(f"   det(J) numérico = {det_numerico:.12g}")
    print(f"   det(J) analítico = L1·L2·sen(θ2) = {det_analitico:.12g}")
    print(f"   |det numérico - det analítico| = {residuo_det:.3e}")
    print(f"   |det(J)| = {abs(det_numerico):.12g} (módulo do determinante com sinal acima)")
    print(
        f"   posto numérico = {posto} (tol absoluta={tolerancia_posto:.3e}; "
        f"limiar relativo={TOLERANCIA_RANK_RELATIVA_JACOBIANA:.1e})"
    )
    print(f"   classificação = {classificacao}")


def exibir_demonstracao_matriz_inversa(
    estados: list[EstadoSegmento],
    tx_base: float,
    ty_base: float,
    origem_evento: str,
) -> None:
    """
    Imprime no console a Cinemática Direta e a prova de reversibilidade com M^-1.

    Demonstra duas verificações complementares de reversibilidade:
        1) M_total^-1 @ p_efetuador_global = [L_2, 0, 1]^T
           (retorna o efetuador à sua coordenada local no referencial {2} do 2º elo)
        2) M_efetuador^-1 @ p_efetuador_global = [0, 0, 1]^T,
           onde M_efetuador = M_1 @ M_2 @ T(L_2, 0) e M_efetuador^-1 = T(-L_2, 0) @ M_2^-1 @ M_1^-1
           (retorna o efetuador exatamente à origem local [0, 0, 1]^T do referencial {E}).
    """
    np.set_printoptions(precision=4, suppress=True)
    seg1, seg2 = estados[0], estados[1]
    l2 = seg2.segmento.comprimento

    m1 = seg1.matriz_local
    m2 = seg2.matriz_local
    m_total = seg2.matriz_acumulada

    # Inversa de M_total pela fórmula analítica em SE(2) e pela ordem reversa M_2^-1 @ M_1^-1
    m1_inv = criar_matriz_inversa_se2(m1)
    m2_inv = criar_matriz_inversa_se2(m2)
    m_total_inv = criar_matriz_inversa_se2(m_total)
    m_total_inv_ordem_reversa = m2_inv @ m1_inv

    # Transformação completa até a origem do efetuador {E}: M_efet = M_1 @ M_2 @ T(L_2, 0)
    t_efetuador = criar_matriz_translacao(l2, 0.0)
    m_efetuador = m_total @ t_efetuador
    m_efetuador_inv = criar_matriz_inversa_se2(m_efetuador)

    p_efetuador_global = seg2.ponta_global
    p_no_referencial_2 = aplicar_transformacao(m_total_inv, p_efetuador_global)
    p_na_origem_local_e = aplicar_transformacao(m_efetuador_inv, p_efetuador_global)

    erro_identidade = float(np.linalg.norm(m_efetuador @ m_efetuador_inv - np.eye(3)))
    erro_ordem_reversa = float(np.linalg.norm(m_total_inv - m_total_inv_ordem_reversa))
    erro_origem_local = float(
        np.linalg.norm(p_na_origem_local_e - criar_ponto_homogeneo(0.0, 0.0))
    )

    ex, ey = extrair_coordenadas_2d(p_efetuador_global)
    print("\n" + "=" * 74)
    print(f"ATUALIZAÇÃO [{origem_evento}]")
    print(
        f"Base = ({tx_base:.2f}, {ty_base:.2f}) | "
        f"θ1 = {seg1.segmento.angulo_graus:.2f}° | "
        f"θ2 = {seg2.segmento.angulo_graus:.2f}° | "
        f"Efetuador = ({ex:.4f}, {ey:.4f})"
    )
    print("-" * 74)
    print("1) Matriz direta acumulada M_total = M_1 @ M_2:")
    print(m_total)
    print("\n2) Matriz inversa M_total^-1 = M_2^-1 @ M_1^-1:")
    print(m_total_inv)
    print("\n3) Posição final global do efetuador (p_global = M_total @ [L2, 0, 1]^T):")
    print(p_efetuador_global)
    print("\n4) Retorno ao referencial local {2} (M_total^-1 @ p_global -> [L2, 0, 1]^T):")
    print(p_no_referencial_2)
    print("\n5) Matriz do efetuador M_efet = M_1 @ M_2 @ T(L2, 0) e sua inversa M_efet^-1:")
    print("M_efet^-1 = T(-L2, 0) @ M_2^-1 @ M_1^-1:\n", m_efetuador_inv)
    print("\n6) Prova de reversibilidade (M_efet^-1 @ p_global -> origem local [0, 0, 1]^T):")
    print(p_na_origem_local_e)
    erro_max_det, erro_max_comp, erro_max_ort, rigidez_ok = verificar_rigidez(estados)
    status_rigidez = "OK" if rigidez_ok else "FALHOU"
    print(
        f"\nVerificações: ||M_efet @ M_efet^-1 - I|| = {erro_identidade:.2e} | "
        f"||M_total^-1 - M2^-1@M1^-1|| = {erro_ordem_reversa:.2e} | "
        f"||retorno à origem [0,0,1]^T|| = {erro_origem_local:.2e} | "
        f"|det-1|_max = {erro_max_det:.2e} | "
        f"|ΔL|_max = {erro_max_comp:.2e} | "
        f"||Q^T Q - I||_max = {erro_max_ort:.2e} | "
        f"Rigidez = {status_rigidez}"
    )
    exibir_analise_jacobiana(
        seg1.segmento.angulo_graus,
        seg2.segmento.angulo_graus,
        seg1.segmento.comprimento,
        seg2.segmento.comprimento,
    )
    print("=" * 74)


def _calcular_offset_direcional(
    dx: float,
    dy: float,
    distancia_pt: float = 18.0,
) -> tuple[tuple[float, float], str, str]:
    """Converte um vetor de direção 2D em deslocamento (pt) e alinhamentos de texto."""
    norma = float(np.hypot(dx, dy))
    if np.isclose(norma, 0.0):
        return (0.0, distancia_pt), "center", "bottom"

    ux, uy = dx / norma, dy / norma
    ox, oy = ux * distancia_pt, uy * distancia_pt
    ha = "left" if ux > 0.25 else ("right" if ux < -0.25 else "center")
    va = "bottom" if uy > 0.25 else ("top" if uy < -0.25 else "center")
    return (ox, oy), ha, va


def _intervalo_arco(angulo_ref_graus: float, delta_graus: float) -> tuple[float, float]:
    """Retorna (theta1, theta2) ordenados no sentido anti-horário para Arc."""
    if delta_graus >= 0.0:
        return angulo_ref_graus, angulo_ref_graus + delta_graus
    return angulo_ref_graus + delta_graus, angulo_ref_graus


class SimuladorBraco2D:
    """Controlador interativo com Sliders, Cinemática Inversa por clique e Espaço de Trabalho."""

    def __init__(
        self,
        comprimento_1: float = 3.0,
        comprimento_2: float = 2.0,
        angulo_1_inicial: float = 45.0,
        angulo_2_inicial: float = 30.0,
        tx_base: float = 2.0,
        ty_base: float = 1.0,
    ) -> None:
        self.comprimento_1 = comprimento_1
        self.comprimento_2 = comprimento_2
        self.tx_base = tx_base
        self.ty_base = ty_base
        self.alcance_max = comprimento_1 + comprimento_2
        self.alcance_min = abs(comprimento_1 - comprimento_2)

        self._atualizando_sliders = False
        self._mensagem_status = "Clique dentro do gráfico para Cinemática Inversa (Lei dos Cossenos)"
        self._cor_status = "#2c3e50"

        self.fig: Figure
        self.ax: Axes
        self.fig, self.ax = plt.subplots(figsize=(10.5, 10.6))
        self.fig.subplots_adjust(left=0.11, right=0.96, top=0.79, bottom=0.21)

        self._configurar_espaco_de_trabalho()
        self._inicializar_artistas_dinamicos()
        self._configurar_controles(angulo_1_inicial, angulo_2_inicial)

        self.atualizar_cinematica(origem="Inicialização")

    def _configurar_espaco_de_trabalho(self) -> None:
        """Desenha os eixos, o anel do espaço de trabalho e a translação da base."""
        self.ax.set_axisbelow(True)
        self.ax.axhline(0.0, color="black", linewidth=0.8, alpha=0.35, zorder=0)
        self.ax.axvline(0.0, color="black", linewidth=0.8, alpha=0.35, zorder=0)
        self.ax.grid(True, linestyle="--", linewidth=0.6, alpha=0.45, zorder=0)

        # Área anular entre R_min = |L1 - L2| e R_max = L1 + L2 centrada na base do robô
        largura_anel = self.alcance_max - self.alcance_min
        anel_trabalho = Wedge(
            center=(self.tx_base, self.ty_base),
            r=self.alcance_max,
            theta1=0.0,
            theta2=360.0,
            width=largura_anel,
            facecolor="#4c72b0",
            edgecolor="none",
            alpha=0.10,
            label=f"Espaço de Trabalho ({self.alcance_min:.1f} ≤ d ≤ {self.alcance_max:.1f})",
            zorder=1,
        )
        self.ax.add_patch(anel_trabalho)

        circulo_max = Circle(
            (self.tx_base, self.ty_base),
            radius=self.alcance_max,
            fill=False,
            linestyle="--",
            linewidth=1.3,
            edgecolor="#2b5c8f",
            alpha=0.75,
            label=f"Alcance Máximo (L1+L2 = {self.alcance_max:.1f})",
            zorder=2,
        )
        self.ax.add_patch(circulo_max)

        if self.alcance_min > 0.0:
            circulo_min = Circle(
                (self.tx_base, self.ty_base),
                radius=self.alcance_min,
                fill=False,
                linestyle=":",
                linewidth=1.4,
                edgecolor="#8c2d04",
                alpha=0.75,
                label=f"Alcance Mínimo (|L1-L2| = {self.alcance_min:.1f})",
                zorder=2,
            )
            self.ax.add_patch(circulo_min)

        if not (np.isclose(self.tx_base, 0.0) and np.isclose(self.ty_base, 0.0)):
            self.ax.annotate(
                "",
                xy=(self.tx_base, self.ty_base),
                xytext=(0.0, 0.0),
                arrowprops=dict(
                    arrowstyle="->",
                    color="dimgray",
                    linestyle=":",
                    linewidth=1.5,
                ),
                zorder=2,
            )

        margem = self.alcance_max * 1.26
        xmin = min(self.tx_base - margem, -0.8)
        xmax = max(self.tx_base + margem, 0.8)
        ymin = min(self.ty_base - margem, -0.8)
        ymax = max(self.ty_base + margem, 0.8)
        self.ax.set_xlim(xmin, xmax)
        self.ax.set_ylim(ymin, ymax)
        self.ax.set_aspect("equal", adjustable="box")
        self.ax.set_xlabel("Eixo X (unidades)", fontsize=15.0)
        self.ax.set_ylabel("Eixo Y (unidades)", fontsize=15.0)
        self.ax.tick_params(axis="both", labelsize=14.0)

    def _inicializar_artistas_dinamicos(self) -> None:
        """Cria uma única vez os artistas atualizados em tempo real."""
        (self.linha_seg1,) = self.ax.plot(
            [], [], color="#d62728", linewidth=3.8,
            label=f"Segmento 1 (L1={self.comprimento_1:.1f})", zorder=5,
        )
        (self.linha_seg2,) = self.ax.plot(
            [], [], color="#9467bd", linewidth=3.8,
            label=f"Segmento 2 (L2={self.comprimento_2:.1f})", zorder=5,
        )

        (self.ponto_base,) = self.ax.plot(
            [], [], marker="s", markersize=8.5, color="#d62728", linestyle="None", zorder=7
        )
        (self.ponto_junta2,) = self.ax.plot(
            [], [], marker="o", markersize=8.5, markerfacecolor="white",
            markeredgecolor="#d62728", markeredgewidth=2.0, linestyle="None", zorder=7,
        )
        (self.ponto_efetuador,) = self.ax.plot(
            [], [], marker="D", markersize=8.5, color="#9467bd", linestyle="None", zorder=7
        )

        # Marcadores do alvo clicado (Cinemática Inversa) — iniciam com dados vazios
        # para permanecerem ocultos no gráfico mantendo o ícone visível na legenda.
        (self.marcador_alvo_clique,) = self.ax.plot(
            [], [], marker="x", markersize=10.5, markeredgewidth=2.4,
            color="#2ca02c", linestyle="None",
            label="Alvo Clicado (IK)", zorder=10,
        )
        (self.marcador_alvo_projetado,) = self.ax.plot(
            [], [], marker="+", markersize=11.0, markeredgewidth=2.4,
            color="#e6550d", linestyle="None", zorder=10,
        )
        (self.linha_projecao_alvo,) = self.ax.plot(
            [], [], color="#e6550d", linestyle=":", linewidth=1.6, zorder=6
        )

        # Raios e arcos dos ângulos theta_1 e theta_2
        self.raio_arco = 0.40 * min(self.comprimento_1, self.comprimento_2, 2.2)
        (self.raio_ref1,) = self.ax.plot(
            [], [], color="#d62728", linestyle=":", linewidth=1.2, alpha=0.85, zorder=3
        )
        (self.raio_ref2,) = self.ax.plot(
            [], [], color="#9467bd", linestyle=":", linewidth=1.2, alpha=0.85, zorder=3
        )
        self.arco_theta1 = Arc(
            (self.tx_base, self.ty_base),
            width=2.0 * self.raio_arco,
            height=2.0 * self.raio_arco,
            angle=0.0,
            theta1=0.0,
            theta2=0.0,
            color="#d62728",
            linewidth=1.4,
            alpha=0.85,
            zorder=4,
        )
        self.arco_theta2 = Arc(
            (self.tx_base, self.ty_base),
            width=2.0 * self.raio_arco,
            height=2.0 * self.raio_arco,
            angle=0.0,
            theta1=0.0,
            theta2=0.0,
            color="#9467bd",
            linewidth=1.4,
            alpha=0.85,
            zorder=4,
        )
        self.ax.add_patch(self.arco_theta1)
        self.ax.add_patch(self.arco_theta2)

        bbox_rotulo = dict(boxstyle="round,pad=0.16", facecolor="white", edgecolor="none", alpha=0.84)
        self.texto_theta1 = self.ax.text(
            0.0, 0.0, "", color="#d62728", fontsize=12.5,
            ha="center", va="center", bbox=bbox_rotulo, zorder=8,
        )
        self.texto_theta2 = self.ax.text(
            0.0, 0.0, "", color="#9467bd", fontsize=12.5,
            ha="center", va="center", bbox=bbox_rotulo, zorder=8,
        )

        self.annot_base = self.ax.annotate(
            "", xy=(0.0, 0.0), xytext=(0.0, 0.0), textcoords="offset points",
            fontsize=12.5, color="#d62728", bbox=bbox_rotulo, zorder=8,
        )
        self.annot_junta2 = self.ax.annotate(
            "", xy=(0.0, 0.0), xytext=(0.0, 0.0), textcoords="offset points",
            fontsize=12.5, color="#d62728", bbox=bbox_rotulo, zorder=8,
        )
        self.annot_efetuador = self.ax.annotate(
            "", xy=(0.0, 0.0), xytext=(0.0, 0.0), textcoords="offset points",
            fontsize=12.5, color="#9467bd", bbox=bbox_rotulo, zorder=8,
        )

        self.ax.legend(
            loc="lower center",
            bbox_to_anchor=(0.5, 1.015),
            ncol=2,
            frameon=True,
            fontsize=12.0,
            framealpha=0.95,
        )
        self.texto_status = self.fig.text(
            0.5, 0.118, "", ha="center", va="center", fontsize=13.5, color=self._cor_status
        )

    def _configurar_controles(
        self,
        angulo_1_inicial: float,
        angulo_2_inicial: float,
    ) -> None:
        """Instancia os Sliders de theta_1 e theta_2 e conecta o clique de IK."""
        ax_slider1 = self.fig.add_axes((0.21, 0.068, 0.63, 0.028))
        ax_slider2 = self.fig.add_axes((0.21, 0.026, 0.63, 0.028))

        self.slider_theta1 = Slider(
            ax=ax_slider1,
            label="Ângulo θ1 (°)",
            valmin=-180.0,
            valmax=180.0,
            valinit=angulo_1_inicial,
            valfmt="%.1f°",
            color="#d62728",
        )
        self.slider_theta2 = Slider(
            ax=ax_slider2,
            label="Ângulo θ2 (°)",
            valmin=-180.0,
            valmax=180.0,
            valinit=angulo_2_inicial,
            valfmt="%.1f°",
            color="#9467bd",
        )
        for slider in (self.slider_theta1, self.slider_theta2):
            slider.label.set_fontsize(14.0)
            slider.valtext.set_fontsize(14.0)

        self.slider_theta1.on_changed(self._ao_alterar_slider)
        self.slider_theta2.on_changed(self._ao_alterar_slider)
        self._cid_click = self.fig.canvas.mpl_connect("button_press_event", self._ao_clicar)

    def _ocultar_marcadores_alvo(self) -> None:
        self.marcador_alvo_clique.set_data([], [])
        self.marcador_alvo_projetado.set_data([], [])
        self.linha_projecao_alvo.set_data([], [])

    def _atualizar_anotacao_no(
        self,
        annot,
        xy: tuple[float, float],
        rotulo: str,
        dx: float,
        dy: float,
        distancia_pt: float,
    ) -> None:
        offset_pt, ha, va = _calcular_offset_direcional(dx, dy, distancia_pt=distancia_pt)
        annot.xy = xy
        annot.set_position(offset_pt)
        annot.set_ha(ha)
        annot.set_va(va)
        annot.set_text(f"{rotulo}\n({xy[0]:.2f}, {xy[1]:.2f})")

    def _atualizar_arco(
        self,
        raio_linha,
        arco: Arc,
        texto_arco,
        origem_xy: tuple[float, float],
        angulo_ref_graus: float,
        delta_graus: float,
        nome_angulo: str,
    ) -> None:
        ox, oy = origem_xy
        rad_ref = np.deg2rad(angulo_ref_graus)
        comp_ref = self.raio_arco * 1.4
        raio_linha.set_data(
            [ox, ox + comp_ref * np.cos(rad_ref)],
            [oy, oy + comp_ref * np.sin(rad_ref)],
        )

        if np.isclose(delta_graus, 0.0):
            arco.set_visible(False)
            texto_arco.set_visible(False)
            return

        t1, t2 = _intervalo_arco(angulo_ref_graus, delta_graus)
        arco.center = origem_xy
        arco.theta1 = t1
        arco.theta2 = t2
        arco.set_visible(True)

        ang_segmento = angulo_ref_graus + delta_graus
        ang_meio = angulo_ref_graus + 0.5 * delta_graus
        sep_minima_graus = 26.0
        if abs(ang_meio - ang_segmento) < sep_minima_graus:
            sinal = 1.0 if delta_graus >= 0.0 else -1.0
            ang_rotulo = ang_segmento - sinal * sep_minima_graus
        else:
            ang_rotulo = ang_meio

        rad_rotulo = np.deg2rad(ang_rotulo)
        ux, uy = float(np.cos(rad_rotulo)), float(np.sin(rad_rotulo))
        fator_radial = 1.58
        texto_arco.set_position((
            ox + self.raio_arco * fator_radial * ux,
            oy + self.raio_arco * fator_radial * uy,
        ))
        # Alinha o texto radialmente para fora para não invadir o arco nem o segmento.
        _, ha, va = _calcular_offset_direcional(ux, uy)
        texto_arco.set_ha(ha)
        texto_arco.set_va(va)
        texto_arco.set_text(f"{nome_angulo}={delta_graus:.0f}°")
        texto_arco.set_visible(True)

    def _ao_alterar_slider(self, _valor: float) -> None:
        if self._atualizando_sliders:
            return
        self._ocultar_marcadores_alvo()
        self._mensagem_status = (
            "Controle manual via Sliders | Clique no gráfico para Cinemática Inversa"
        )
        self._cor_status = "#2c3e50"
        self.atualizar_cinematica(
            origem="Sliders — Cinemática Direta",
            imprimir_terminal=False,
        )

    def _ao_clicar(self, event: MouseEvent) -> None:
        # Ignora cliques fora do eixo principal, com botão diferente do esquerdo ou com zoom/pan ativo.
        if event.inaxes is not self.ax or event.button != 1:
            return
        if event.xdata is None or event.ydata is None:
            return
        toolbar = self.fig.canvas.toolbar
        if toolbar is not None and getattr(toolbar, "mode", "") != "":
            return

        resultado_ik = calcular_cinematica_inversa(
            alvo_x=float(event.xdata),
            alvo_y=float(event.ydata),
            comprimento_1=self.comprimento_1,
            comprimento_2=self.comprimento_2,
            tx_base=self.tx_base,
            ty_base=self.ty_base,
            angulo_1_atual_graus=float(self.slider_theta1.val),
            angulo_2_atual_graus=float(self.slider_theta2.val),
        )

        ax_orig, ay_orig = resultado_ik.alvo_original
        ax_alc, ay_alc = resultado_ik.alvo_alcancavel
        self.marcador_alvo_clique.set_data([ax_orig], [ay_orig])

        if resultado_ik.alvo_alcancado:
            self.marcador_alvo_projetado.set_data([], [])
            self.linha_projecao_alvo.set_data([], [])
            self._mensagem_status = (
                f"IK (Lei dos Cossenos): Alvo ({ax_orig:.2f}, {ay_orig:.2f}) alcançado "
                f"com θ1={resultado_ik.angulo_1_graus:.1f}°, θ2={resultado_ik.angulo_2_graus:.1f}°"
            )
            self._cor_status = "#1b7837"
        elif not resultado_ik.dentro_alcance:
            self.marcador_alvo_projetado.set_data([ax_alc], [ay_alc])
            self.linha_projecao_alvo.set_data([ax_orig, ax_alc], [ay_orig, ay_alc])
            self._mensagem_status = (
                f"Alvo ({ax_orig:.2f}, {ay_orig:.2f}) fora do anel "
                f"[{self.alcance_min:.1f}, {self.alcance_max:.1f}] "
                f"(d={resultado_ik.distancia_base:.2f}) -> projetado em ({ax_alc:.2f}, {ay_alc:.2f}); "
                f"resíduo FK={resultado_ik.erro_posicao:.2e}"
            )
            self._cor_status = "#b35806"
        else:
            self.marcador_alvo_projetado.set_data([], [])
            self.linha_projecao_alvo.set_data([], [])
            self._mensagem_status = (
                f"Alvo dentro do alcance, mas a verificação por cinemática direta falhou: "
                f"erro={resultado_ik.erro_posicao:.2e} > tolerância="
                f"{resultado_ik.tolerancia_posicao:.2e}"
            )
            self._cor_status = "#b35806"

        # Atualiza ambos os sliders sincronizados sem disparar dois redesenhos intermediários.
        self._atualizando_sliders = True
        try:
            self.slider_theta1.set_val(resultado_ik.angulo_1_graus)
            self.slider_theta2.set_val(resultado_ik.angulo_2_graus)
        finally:
            self._atualizando_sliders = False

        self.atualizar_cinematica(
            origem="Clique — Cinemática Inversa (Lei dos Cossenos)",
            imprimir_terminal=True,
        )

    def atualizar_cinematica(
        self,
        origem: str = "Atualização",
        imprimir_terminal: bool = True,
    ) -> list[EstadoSegmento]:
        """Recalcula a Cinemática Direta, atualiza o gráfico e imprime a prova de M^-1."""
        theta1_deg = float(self.slider_theta1.val)
        theta2_deg = float(self.slider_theta2.val)

        segmentos = [
            SegmentoBraco(self.comprimento_1, theta1_deg, "Segmento 1"),
            SegmentoBraco(self.comprimento_2, theta2_deg, "Segmento 2"),
        ]
        estados = calcular_cinematica_direta(
            segmentos=segmentos,
            tx_base=self.tx_base,
            ty_base=self.ty_base,
        )
        seg1, seg2 = estados[0], estados[1]

        base_xy = extrair_coordenadas_2d(seg1.base_global)
        junta2_xy = extrair_coordenadas_2d(seg1.ponta_global)
        efetuador_xy = extrair_coordenadas_2d(seg2.ponta_global)

        self.linha_seg1.set_data([base_xy[0], junta2_xy[0]], [base_xy[1], junta2_xy[1]])
        self.linha_seg2.set_data([junta2_xy[0], efetuador_xy[0]], [junta2_xy[1], efetuador_xy[1]])
        self.ponto_base.set_data([base_xy[0]], [base_xy[1]])
        self.ponto_junta2.set_data([junta2_xy[0]], [junta2_xy[1]])
        self.ponto_efetuador.set_data([efetuador_xy[0]], [efetuador_xy[1]])

        t1_rad = np.deg2rad(theta1_deg)
        t12_rad = np.deg2rad(theta1_deg + theta2_deg)
        u1x, u1y = float(np.cos(t1_rad)), float(np.sin(t1_rad))
        u2x, u2y = float(np.cos(t12_rad)), float(np.sin(t12_rad))
        bx_cot, by_cot = u1x - u2x, u1y - u2y
        if np.isclose(np.hypot(bx_cot, by_cot), 0.0):
            bx_cot, by_cot = -u1y, u1x

        # Mantém o rótulo da Base longe do Segmento 1 e da seta vinda da origem (0, 0).
        norm_base = float(np.hypot(self.tx_base, self.ty_base))
        if np.isclose(norm_base, 0.0):
            dir_base_x, dir_base_y = -u1x, -u1y
        else:
            utx, uty = -self.tx_base / norm_base, -self.ty_base / norm_base
            candidatos_base = [(-u1y, u1x), (u1y, -u1x), (-u1x, -u1y)]
            dir_base_x, dir_base_y = min(
                candidatos_base,
                key=lambda d: max(d[0] * u1x + d[1] * u1y, d[0] * utx + d[1] * uty),
            )

        self._atualizar_anotacao_no(
            self.annot_base, base_xy, "Base", dir_base_x, dir_base_y, distancia_pt=22.0
        )
        self._atualizar_anotacao_no(
            self.annot_junta2, junta2_xy, "Junta 2", bx_cot, by_cot, distancia_pt=22.0
        )
        self._atualizar_anotacao_no(
            self.annot_efetuador, efetuador_xy, "Efetuador", u2x, u2y, distancia_pt=20.0
        )

        self._atualizar_arco(
            self.raio_ref1, self.arco_theta1, self.texto_theta1,
            base_xy, 0.0, theta1_deg, "θ1",
        )
        self._atualizar_arco(
            self.raio_ref2, self.arco_theta2, self.texto_theta2,
            junta2_xy, theta1_deg, theta2_deg, "θ2",
        )

        self.fig.suptitle(
            "Simulação Interativa 2D — Cinemática Direta, Inversa e Espaço de Trabalho\n"
            f"Efetuador = ({efetuador_xy[0]:.2f}, {efetuador_xy[1]:.2f}) | "
            f"θ1 = {theta1_deg:.1f}° | θ2 = {theta2_deg:.1f}°",
            fontsize=15.5,
            y=0.965,
        )
        self.texto_status.set_text(self._mensagem_status)
        self.texto_status.set_color(self._cor_status)

        if imprimir_terminal:
            exibir_demonstracao_matriz_inversa(
                estados=estados,
                tx_base=self.tx_base,
                ty_base=self.ty_base,
                origem_evento=origem,
            )
        self.fig.canvas.draw_idle()
        return estados

    def executar(self) -> None:
        """Exibe a janela interativa do Matplotlib."""
        plt.show()


def main() -> None:
    """Inicializa a simulação interativa do braço robótico 2D de dois segmentos."""
    simulador = SimuladorBraco2D(
        comprimento_1=3.0,
        comprimento_2=2.0,
        angulo_1_inicial=45.0,
        angulo_2_inicial=30.0,
        tx_base=2.0,
        ty_base=1.0,
    )
    simulador.executar()


if __name__ == "__main__":
    main()
