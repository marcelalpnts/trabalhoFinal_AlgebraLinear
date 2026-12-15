"""Gera os resultados numéricos determinísticos da cinemática planar em CSV."""
import csv
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from braco_robotico_2d import (
    SegmentoBraco,
    calcular_cinematica_direta,
    calcular_cinematica_inversa,
    calcular_jacobiana,
    criar_matriz_inversa_se2,
)

L1, L2, BASE = 3.0, 2.0, (2.0, 1.0)
CENARIOS = [
    ("alvo_duas_solucoes", 5.2357, 0.8977),
    ("fronteira_externa", 7.0, 1.0),
    ("fronteira_interna", 3.0, 1.0),
    ("fora_externo_projetado", 8.0, 1.0),
    ("fora_interno_projetado", 2.5, 1.0),
    ("centro_anel_interno", 2.0, 1.0),
]

def main():
    rows = []
    max_ortho = max_inv = max_det = max_length = 0.0
    for label, x, y in CENARIOS:
        result = calcular_cinematica_inversa(x, y, L1, L2, *BASE)
        states = calcular_cinematica_direta([
            SegmentoBraco(L1, result.angulo_1_graus, "elo 1"),
            SegmentoBraco(L2, result.angulo_2_graus, "elo 2"),
        ], *BASE)
        endpoint = states[-1].ponta_global[:2, 0]
        target = np.array(result.alvo_alcancavel)
        fk_error = float(np.linalg.norm(endpoint-target, ord=2))
        distance_outside = float(np.linalg.norm(np.array([x,y])-target, ord=2))
        theta2 = np.deg2rad(result.angulo_2_graus)
        det_j = float(L1*L2*np.sin(theta2))
        jacobiana = calcular_jacobiana(result.angulo_1_graus, result.angulo_2_graus, L1, L2)
        det_j_numerico = float(np.linalg.det(jacobiana))
        residuo_det_j = abs(det_j_numerico - det_j)
        exact_singular = abs(det_j) <= 1e-9
        for st in states:
            R=st.matriz_acumulada[:2,:2]
            max_ortho=max(max_ortho,float(np.linalg.norm(R.T@R-np.eye(2),ord='fro')))
            max_det=max(max_det,abs(float(np.linalg.det(st.matriz_acumulada))-1))
            measured=float(np.linalg.norm(st.ponta_global[:2,0]-st.base_global[:2,0],ord=2))
            max_length=max(max_length,abs(measured-st.segmento.comprimento))
        matrix=states[-1].matriz_acumulada
        inverse=criar_matriz_inversa_se2(matrix)
        max_inv=max(max_inv,float(np.linalg.norm(matrix@inverse-np.eye(3),ord='fro')))
        rows.append({
            "cenario":label,"alvo_original_x":x,"alvo_original_y":y,
            "alvo_alcancavel_x":target[0],"alvo_alcancavel_y":target[1],
            "theta1_graus":result.angulo_1_graus,"theta2_graus":result.angulo_2_graus,
            "ramo":"cotovelo_para_cima" if result.angulo_2_graus < 0 else "cotovelo_para_baixo",
            "posicao_efetuador_x":endpoint[0],"posicao_efetuador_y":endpoint[1],
            "erro_ik_projetado_norma2":fk_error,"distancia_alvo_original_projecao":distance_outside,
            "erro_posicao_ik":result.erro_posicao,
            "distancia_projecao_ik":result.distancia_projecao,
            "tolerancia_posicao_ik":result.tolerancia_posicao,
            "solucao_ik_valida":result.solucao_valida,
            "det_jacobiana_analitico":det_j,"det_jacobiana_numerico":det_j_numerico,
            "residuo_determinante_jacobiana":residuo_det_j,
            "singular_exata":exact_singular,
            "resultado":"APROVADO" if result.solucao_valida and residuo_det_j <= 1e-12 else "REPROVADO",
        })
    with open("docs/validacao_experimental.csv", "w", newline="", encoding="utf-8") as f:
        writer=csv.DictWriter(f,fieldnames=rows[0].keys(),lineterminator="\n"); writer.writeheader(); writer.writerows(rows)
    print(f"cenarios={len(rows)} aprovados={sum(r['resultado']=='APROVADO' for r in rows)}")
    print(f"max ||R^T R-I||_F={max_ortho:.3e}; max ||MM^-1-I||_F={max_inv:.3e}; max |det(M)-1|={max_det:.3e}; max |delta L|={max_length:.3e}")
    print(f"max residuo det(J) numérico-analítico={max(float(row['residuo_determinante_jacobiana']) for row in rows):.3e}; maior erro IK={max(float(row['erro_posicao_ik']) for row in rows):.3e}")
    print("CSV: docs/validacao_experimental.csv")

if __name__ == "__main__": main()
