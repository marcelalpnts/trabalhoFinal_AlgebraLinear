import os
os.environ.setdefault("MPLBACKEND", "Agg")

import unittest
import numpy as np

from braco_robotico_2d import (
    SegmentoBraco,
    _normalizar_angulo_graus,
    aplicar_transformacao,
    calcular_cinematica_direta,
    calcular_cinematica_inversa,
    criar_matriz_inversa_se2,
    criar_matriz_rotacao,
    criar_matriz_translacao,
    criar_ponto_homogeneo,
    extrair_coordenadas_2d,
)


class TesteTransformacoes(unittest.TestCase):
    def test_rotacao_ortogonal_determinante_e_preservacao_de_norma(self):
        R = criar_matriz_rotacao(37.0)[:2, :2]
        v = np.array([2.3, -4.1])
        np.testing.assert_allclose(R.T @ R, np.eye(2), atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(R), 1.0, places=12)
        self.assertAlmostEqual(np.linalg.norm(R @ v), np.linalg.norm(v), places=12)

    def test_translacao_afeta_pontos_e_nao_direcoes(self):
        T = criar_matriz_translacao(2.0, -3.0)
        p = aplicar_transformacao(T, criar_ponto_homogeneo(1.0, 4.0))
        v = T @ np.array([[1.0], [4.0], [0.0]])
        np.testing.assert_allclose(p[:, 0], [3.0, 1.0, 1.0])
        np.testing.assert_allclose(v[:, 0], [1.0, 4.0, 0.0])

    def test_inversa_analitica_e_regra_da_ordem_reversa(self):
        M1 = criar_matriz_translacao(2, 1) @ criar_matriz_rotacao(45)
        M2 = criar_matriz_translacao(3, 0) @ criar_matriz_rotacao(30)
        inv = criar_matriz_inversa_se2(M1 @ M2)
        np.testing.assert_allclose(inv, np.linalg.inv(M1 @ M2), atol=1e-12)
        np.testing.assert_allclose((M1 @ M2) @ inv, np.eye(3), atol=1e-12)
        np.testing.assert_allclose(inv, criar_matriz_inversa_se2(M2) @ criar_matriz_inversa_se2(M1), atol=1e-12)

    def test_rejeita_reflexao_e_matrizes_invalidas(self):
        reflexao = np.diag([-1.0, 1.0, 1.0])
        with self.assertRaisesRegex(ValueError, "determinante"):
            criar_matriz_inversa_se2(reflexao)
        for matriz in (np.eye(2), np.full((3, 3), np.nan), np.array([[1,0,0],[0,1,0],[0,1,1]])):
            with self.subTest(matriz=matriz):
                with self.assertRaises(ValueError):
                    criar_matriz_inversa_se2(matriz)


class TesteCinematica(unittest.TestCase):
    def setUp(self):
        self.l1, self.l2 = 3.0, 2.0
        self.base = (2.0, 1.0)

    def test_cinematica_direta_confere_com_equacoes_cartesianas(self):
        t1, t2 = np.deg2rad([45.0, 30.0])
        estados = calcular_cinematica_direta(
            [SegmentoBraco(3, 45, "elo 1"), SegmentoBraco(2, 30, "elo 2")], 2, 1
        )
        esperado = [2 + 3*np.cos(t1) + 2*np.cos(t1+t2), 1 + 3*np.sin(t1) + 2*np.sin(t1+t2)]
        np.testing.assert_allclose(extrair_coordenadas_2d(estados[-1].ponta_global), esperado, atol=1e-12)
        self.assertAlmostEqual(np.linalg.norm(estados[0].ponta_global[:2,0]-estados[0].base_global[:2,0]), 3)
        self.assertAlmostEqual(np.linalg.norm(estados[1].ponta_global[:2,0]-estados[1].base_global[:2,0]), 2)
        np.testing.assert_allclose(estados[1].base_global, estados[0].ponta_global, atol=1e-12)

    def ik(self, alvo, **kw):
        return calcular_cinematica_inversa(*alvo, self.l1, self.l2, *self.base, **kw)

    def test_alvo_tem_dois_ramos_e_ida_e_volta(self):
        r = self.ik((5.2357, 0.8977))
        self.assertTrue(r.dentro_alcance)
        self.assertNotAlmostEqual(r.angulo_2_graus, 0)
        estados = calcular_cinematica_direta([
            SegmentoBraco(3, r.angulo_1_graus, "elo 1"),
            SegmentoBraco(2, r.angulo_2_graus, "elo 2"),
        ], *self.base)
        np.testing.assert_allclose(extrair_coordenadas_2d(estados[-1].ponta_global), r.alvo_alcancavel, atol=1e-9)

    def test_singularidades_nas_fronteiras(self):
        for alvo, esperado in [((7,1), 0), ((3,1), 180)]:
            r = self.ik(alvo)
            self.assertTrue(r.dentro_alcance)
            self.assertAlmostEqual(abs(r.angulo_2_graus), esperado, places=6)

    def test_projecao_minima_fora_do_anel(self):
        for alvo in ((8,1), (2.5,1)):
            r = self.ik(alvo)
            self.assertFalse(r.dentro_alcance)
            self.assertAlmostEqual(np.hypot(r.alvo_alcancavel[0]-2, r.alvo_alcancavel[1]-1), 5 if alvo[0] > 7 else 1)
            states = calcular_cinematica_direta([
                SegmentoBraco(3,r.angulo_1_graus,"elo 1"), SegmentoBraco(2,r.angulo_2_graus,"elo 2")
            ], *self.base)
            np.testing.assert_allclose(extrair_coordenadas_2d(states[-1].ponta_global), r.alvo_alcancavel, atol=1e-9)

    def test_centro_de_anel_interno_usa_direcao_positiva_x(self):
        r = self.ik((2,1))
        self.assertFalse(r.dentro_alcance)
        self.assertAlmostEqual(r.alvo_alcancavel[0], 3)
        self.assertAlmostEqual(r.alvo_alcancavel[1], 1)

    def test_elos_iguais_e_alvo_na_base_sao_deterministicos(self):
        r = calcular_cinematica_inversa(4, -2, 2, 2, 4, -2)
        self.assertEqual((r.angulo_1_graus, r.angulo_2_graus), (0.0, 180.0))
        self.assertTrue(np.all(np.isfinite([r.angulo_1_graus, r.angulo_2_graus])))

    def test_validacao_de_comprimentos_e_valores_nao_finitos(self):
        for args in ((0,1,0,2,0,0), (0,1,3,-1,0,0), (np.nan,1,3,2,0,0), (0,1,np.inf,2,0,0)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                calcular_cinematica_inversa(*args)

    def test_normalizacao_nao_colapsa_valores_proximos_a_180_graus(self):
        self.assertEqual(_normalizar_angulo_graus(180.0), 180.0)
        self.assertEqual(_normalizar_angulo_graus(-180.0), -180.0)
        self.assertAlmostEqual(_normalizar_angulo_graus(180.00001), -179.99999)
        self.assertAlmostEqual(_normalizar_angulo_graus(-180.00001), 179.99999)

    def test_projecao_preserva_direcao_de_alvo_nao_nulo_muito_perto_da_base(self):
        resultado = calcular_cinematica_inversa(2.0, 1.0 - 5e-10, 3.0, 2.0, 2.0, 1.0)
        self.assertFalse(resultado.dentro_alcance)
        self.assertAlmostEqual(resultado.alvo_alcancavel[0], 2.0, places=8)
        self.assertAlmostEqual(resultado.alvo_alcancavel[1], 0.0, places=8)

    def test_elos_iguais_preservam_direcao_proxima_da_base(self):
        resultado = calcular_cinematica_inversa(2.0 - 5e-10, 1.0, 2.0, 2.0, 2.0, 1.0)
        self.assertGreater(abs(resultado.angulo_1_graus), 80.0)
        self.assertLess(abs(resultado.angulo_2_graus - 180.0), 1e-6)
        self.assertTrue(np.all(np.isfinite([resultado.angulo_1_graus, resultado.angulo_2_graus])))

    def test_normalizacao_em_limites_angulares(self):
        r = calcular_cinematica_inversa(7, 1, 3, 2, 2, 1, angulo_1_atual_graus=180, angulo_2_atual_graus=0)
        self.assertLessEqual(abs(r.angulo_1_graus), 180)
        self.assertLessEqual(abs(r.angulo_2_graus), 180)


if __name__ == "__main__":
    unittest.main()
