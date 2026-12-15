# Validação experimental reproduzível

## Método

Os seis casos determinísticos usam `L1=3`, `L2=2` e base `(2,1)`. Para cada alvo, a IK seleciona os ângulos, a cinemática direta reconstitui o efetuador e mede-se `e_2 = ||p_calculado - p_alvo_alcançável||₂`. A distância do alvo original à projeção é registrada separadamente. A Jacobiana é construída por diferenciação da posição final, seu determinante numérico é comparado com a expressão analítica `L1·L2·sen(θ2)`, com ângulo convertido para radianos. A solução IK é considerada numericamente válida somente quando o resíduo fica dentro da tolerância relativa registrada no resultado.

A classificação `singular_exata` usa `|det(J)| ≤ 10⁻⁹` apenas para classificar resultados em aritmética de ponto flutuante. O indicador web `|sen(θ2)| < 0,06` é um alerta heurístico de proximidade. Os resíduos matriciais usam norma de Frobenius (`||·||_F`); o erro de posição usa norma Euclidiana (`||·||₂`).

## Reproduzir

```sh
python scripts/gerar_validacao.py
python -m unittest discover -s tests -v
```

O CSV `validacao_experimental.csv` é gerado pelo script a partir das funções reais do projeto. Ele registra os resíduos IK e do determinante da Jacobiana, além da distância de projeção e da tolerância de posição. Não representa medição de robô físico nem prova geral das identidades algébricas. Os testes com diferenças finitas validam numericamente as derivadas em configurações amostradas, sem substituir a derivação analítica. O ambiente desta intervenção: Python 3.14.8, NumPy 2.5.5 e Matplotlib 3.11.2. A suíte usa `unittest` e não abre interface gráfica.

## Resultados

Nesta execução, os seis cenários foram aprovados. Os resíduos máximos foram `||RᵀR-I||_F=2,241e-16`, `||MM⁻¹-I||_F=1,207e-15`, `|det(M)-1|=0`, `|L_medido-L_esperado|=4,441e-16`, diferença do determinante da Jacobiana `1,578e-30` e erro de posição IK `8,951e-16`. O script reporta esses máximos e a aprovação individual. Alvo fora do anel: `erro_ik_projetado_norma2` mede erro numérico contra o ponto projetado, enquanto `distancia_alvo_original_projecao` mede a distância do alvo original ao ponto alcançável. Essas grandezas têm significados diferentes.

## Limitações

A validação cobre o modelo planar e os parâmetros registrados; não cobre tolerâncias de fabricação, atuadores ou controle físico. Nesta consolidação, o Chrome headless executou 12 grupos de testes matemáticos JavaScript e 9 grupos de integração da apresentação. Também foram renderizadas capturas headless dos slides de ortogonalidade, cinemática direta e cinemática inversa. A interação orbital manual não foi automatizada nesta estação; a composição em duas passagens foi inspecionada no código e as cenas foram exercitadas pela suíte da apresentação.
