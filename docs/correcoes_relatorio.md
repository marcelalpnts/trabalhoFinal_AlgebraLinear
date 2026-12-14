# Revisão proposta do relatório acadêmico

O documento do grupo disponível no repositório é somente PDF (`Relatório_Álgebra_Linear_Robótica.docx - Google Docs.pdf`, 14 páginas). Ele foi preservado. As propostas abaixo indicam a página física do PDF (incluindo capa e folhas em branco), título de seção e formulação a revisar.

| Página / seção | Trecho ou problema identificado | Proposta de correção |
|---|---|---|
| 6, seção 2.1 | A formulação diz que o ponto de `R²` é estendido a “três dimensões em `R³`”, sem explicar que `w=1` é coordenada homogênea e que `w=0` representa direção. | Dizer que se usa uma representação homogênea em `R³`: ponto `[x,y,1]ᵀ`; direção `[u,v,0]ᵀ`. A translação não nula é afim em `R²`, embora a representação homogênea atue linearmente em `R³`. |
| 6, seção 2.2 | “Deslocamento linear” pode confundir translação com transformação linear. | Nomear como translação/transformação afim e registrar que, se `t≠0`, não fixa a origem, portanto não é linear em `R²`. |
| 9, seção 3.3 | Escreve `M₁M₂ ≠ M₂M₁` como se todo par não comutasse; explica a ordem de aplicação de modo impreciso. | Indicar que a multiplicação matricial não é comutativa em geral. Para vetor coluna, `M₁M₂p` aplica primeiro `M₂`, depois `M₁`; essa cadeia específica codifica os referenciais pai/filho. |
| 10, seção 3.4 | Inversa homogênea correta, mas não diferencia fatores escritos de ordem de aplicação à coluna. Exemplo IK informa ângulos aproximados sem identificar explicitamente erro e arredondamento do alvo. | Explicitar `(M₁M₂)⁻¹=M₂⁻¹M₁⁻¹`; aplicada à coluna, desfaz primeiro `M₁`, depois `M₂`. Informar que os ângulos/resultados do exemplo são arredondados e oriundos do alvo indicado. |
| 10–11, seção 3.4 / resultados | Não apresenta derivação nem interpretação da Jacobiana; singularidade é mencionada apenas indiretamente na apresentação. | Se o relatório for atualizado, acrescentar `p(q)` e `J=∂p/∂q` para ângulos em radianos, derivar `det J=L₁L₂ sen θ₂` e explicar posto, perda de direção instantânea e diferença em relação à invertibilidade das matrizes SE(2). O determinante caracteriza singularidade aqui porque `J` é quadrada `2×2`. |
| 11, seção 4.2 | A preservação de comprimentos é atribuída corretamente à ortogonalidade; convém separar dela a preservação de orientação. | Manter que `RᵀR=I` preserva normas/ângulos e reservar `det R=+1` para orientar a rotação e excluir reflexão. |
| 14, seção 7 | Declaração de IA registra Gemini Hydrogen xHigh, Gemini 3.1 e Claude. | Acrescentar, após confirmação dos autores, que Codex apoiou nesta revisão a refatoração localizada, revisão matemática e validação computacional. A declaração atualizada no slide descreve apenas esta intervenção e não atribui atividades novas aos integrantes. |

O relatório não contém uma seção de autovalores ou afirmação explícita sobre pontos fixos. A correção conceitual correspondente foi aplicada somente aos slides: `λ=1` isoladamente não garante ponto fixo cartesiano; o autovetor homogêneo precisa ter `w≠0`. Uma translação pura não nula é contraexemplo.

## Observação bibliográfica

O PDF lista Boldrini e o material do Tema 14 na seção de referências. Os slides citam também Costa, Artoni et al., Sampaio e Leitzke & Pergher. Confirmar com os autores se todas essas obras foram efetivamente consultadas e completar a lista do relatório antes da entrega; não alterei autoria, dados institucionais nem referências do PDF.
