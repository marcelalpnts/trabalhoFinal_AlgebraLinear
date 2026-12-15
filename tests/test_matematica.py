import os
os.environ.setdefault("MPLBACKEND", "Agg")

import unittest
import numpy as np

from braco_robotico_2d import (
    SegmentoBraco,
    _normalizar_angulo_graus,
    aplicar_transformacao,
    calcular_jacobiana,
    calcular_cinematica_direta,
    calcular_cinematica_inversa,
    criar_matriz_inversa_se2,
    criar_matriz_rotacao,
    criar_matriz_transformacao,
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

    def test_coordenadas_homogeneas_proporcionais_e_casos_de_w(self):
        self.assertEqual(extrair_coordenadas_2d(np.array([2e-10, 3e-10, 1e-10])), (2.0, 3.0))
        self.assertEqual(extrair_coordenadas_2d(np.array([-4.0, 6.0, -2.0])), (2.0, -3.0))
        for vetor in ([1, 2, 0], [0, 0, 0], [1, np.nan, 1], [1, 2, np.inf]):
            with self.subTest(vetor=vetor), self.assertRaises(ValueError):
                extrair_coordenadas_2d(vetor)
        with self.assertRaisesRegex(ValueError, "representável"):
            extrair_coordenadas_2d([1.0, 1.0, 1e-320])

    def test_funcoes_homogeneas_rejeitam_formas_e_escalas_invalidas(self):
        for chamada in (
            lambda: criar_ponto_homogeneo(np.nan, 0),
            lambda: criar_ponto_homogeneo([1.0], 0),
            lambda: criar_matriz_rotacao(np.inf),
            lambda: criar_matriz_translacao(0, np.nan),
            lambda: criar_matriz_transformacao(0, 0, np.inf),
            lambda: aplicar_transformacao(np.eye(2), np.ones((3, 1))),
            lambda: aplicar_transformacao(np.eye(3), np.ones((2, 1))),
            lambda: aplicar_transformacao(np.eye(3), np.full((3, 1), np.inf)),
        ):
            with self.subTest(chamada=chamada), self.assertRaises(ValueError):
                chamada()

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

    def test_jacobiana_matriz_e_determinante_analitico(self):
        theta1 = 45.0
        for theta2, esperado in ((0, 0), (30, 3), (90, 6), (-90, -6), (180, 0)):
            with self.subTest(theta2=theta2):
                J = calcular_jacobiana(theta1, theta2, 3.0, 2.0)
                det_numerico = float(np.linalg.det(J))
                det_analitico = 3.0 * 2.0 * np.sin(np.deg2rad(theta2))
                self.assertAlmostEqual(det_analitico, esperado, places=12)
                self.assertAlmostEqual(det_numerico, det_analitico, places=12)

    def test_jacobiana_confere_com_diferencas_finitas(self):
        theta1, theta2 = 45.0, 30.0
        h = 1e-6  # radianos

        def posicao(t1_rad, t2_rad):
            estados = calcular_cinematica_direta(
                [
                    SegmentoBraco(3.0, np.rad2deg(t1_rad), "elo 1"),
                    SegmentoBraco(2.0, np.rad2deg(t2_rad), "elo 2"),
                ],
                2.0,
                1.0,
            )
            return extrair_coordenadas_2d(estados[-1].ponta_global)

        t1, t2 = np.deg2rad([theta1, theta2])
        dp_dtheta1 = (np.array(posicao(t1 + h, t2)) - np.array(posicao(t1 - h, t2))) / (2 * h)
        dp_dtheta2 = (np.array(posicao(t1, t2 + h)) - np.array(posicao(t1, t2 - h))) / (2 * h)
        derivada_numerica = np.column_stack([dp_dtheta1, dp_dtheta2])
        np.testing.assert_allclose(calcular_jacobiana(theta1, theta2, 3, 2), derivada_numerica, atol=1e-9)

    def test_jacobiana_classifica_singularidades_proximas_e_entradas(self):
        for theta2 in (0.0, 180.0):
            J = calcular_jacobiana(45, theta2, 3, 2)
            self.assertEqual(np.linalg.matrix_rank(J, tol=3e-10), 1)
        for theta2 in (90.0, -90.0):
            J = calcular_jacobiana(45, theta2, 3, 2)
            self.assertEqual(np.linalg.matrix_rank(J, tol=3e-10), 2)
        for theta2 in (1e-8, 180.0 - 1e-8):
            self.assertTrue(np.all(np.isfinite(calcular_jacobiana(45, theta2, 3, 2))))
        for args in ((np.nan, 0, 3, 2), (0, np.inf, 3, 2), (0, 0, 0, 2), (0, 0, 3, -1)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                calcular_jacobiana(*args)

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
        self.assertTrue(r.solucao_valida)
        self.assertTrue(r.alvo_alcancado)
        self.assertLessEqual(r.erro_posicao, r.tolerancia_posicao)
        self.assertEqual(r.distancia_projecao, 0.0)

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
            self.assertTrue(r.solucao_valida)
            self.assertFalse(r.alvo_alcancado)
            self.assertGreater(r.distancia_projecao, 0.0)

    def test_ik_residuo_em_dois_ramos_e_proximo_das_fronteiras(self):
        alvos = ((6.9999999999, 1.0), (3.0000000001, 1.0), (5.2357, 0.8977))
        for alvo in alvos:
            for angulo_atual in (None, 0.0):
                resultado = self.ik(
                    alvo,
                    angulo_1_atual_graus=angulo_atual,
                    angulo_2_atual_graus=None if angulo_atual is None else 35.0,
                )
                self.assertTrue(resultado.solucao_valida)
                self.assertLessEqual(resultado.erro_posicao, resultado.tolerancia_posicao)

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

    def test_cinematica_direta_rejeita_segmentos_e_bases_invalidos(self):
        for segmentos, tx, ty in (
            ([], 0.0, 0.0),
            ([SegmentoBraco(1.0, np.nan, "elo")], 0.0, 0.0),
            ([SegmentoBraco(1.0, 0.0, "elo")], np.inf, 0.0),
            ([object()], 0.0, 0.0),
        ):
            with self.subTest(segmentos=segmentos), self.assertRaises(ValueError):
                calcular_cinematica_direta(segmentos, tx, ty)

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
