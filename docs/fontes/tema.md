| Álgebra | Linear |     |     |     |     | Ciência da | Computação |
| ------- | ------ | --- | --- | --- | --- | ---------- | ---------- |
Entrega sugerida: Programa que resolva sistemas lineares e apresente a interpretação dos resultados
| no problema | escolhido. |     |     |     |     |     |     |
| ----------- | ---------- | --- | --- | --- | --- | --- | --- |
Diferencial:
Comparar a implementação própria com uma biblioteca numérica e investigar os efeitos
| de erros | de arredondamento. |     |     |     |     |     |     |
| -------- | ------------------ | --- | --- | --- | --- | --- | --- |
1.12 Tema 12 — Álgebra Linear na simulação de circuitos elétricos
Problema proposto: Como sistemas lineares podem auxiliar na análise de circuitos utilizados em
| computadores | e dispositivos | eletrônicos? |          |                    |                  |            |           |
| ------------ | -------------- | ------------ | -------- | ------------------ | ---------------- | ---------- | --------- |
| Conceitos    | de Álgebra     | Linear:      |          |                    |                  |            |           |
|              |                |              | Sistemas | lineares; matrizes | de coeficientes; | eliminação | de Gauss; |
| posto de     | matrizes.      |              |          |                    |                  |            |           |
Aplicação prática: Modelar um circuito resistivo simples por meio das leis de Kirchhoff. As equações
| das correntes | e tensões | podem ser | organizadas | em  |     |     |     |
| ------------- | --------- | --------- | ----------- | --- | --- | --- | --- |
Ax = b,
| e resolvidas | para determinar | correntes | ou tensões | desconhecidas. |     |     |     |
| ------------ | --------------- | --------- | ---------- | -------------- | --- | --- | --- |
Entrega sugerida: Programa que receba parâmetros de um circuito resistivo, construa o sistema de
| equações | e calcule as | incógnitas. |     |     |     |     |     |
| -------- | ------------ | ----------- | --- | --- | --- | --- | --- |
Diferencial:
Compararasoluçãomatemáticacomasimulaçãoemumsoftwaredecircuitoseinvestigar
| como alterações | nos | resistores afetam | os resultados. |     |     |     |     |
| --------------- | --- | ----------------- | -------------- | --- | --- | --- | --- |
Observação: O tema aproxima a Ciência da Computação de sistemas embarcados, arquitetura de
| computadores | e simulação | numérica. |     |     |     |     |     |
| ------------ | ----------- | --------- | --- | --- | --- | --- | --- |
1.13 Tema 13 — Detecção de anomalias em dados de sistemas computacionais
| Problema | proposto: |     |     |     |     |     |     |
| -------- | --------- | --- | --- | --- | --- | --- | --- |
Como identificar comportamentos incomuns em servidores, aplicações ou redes
| usando | dados numéricos? |     |     |     |     |     |     |
| ------ | ---------------- | --- | --- | --- | --- | --- | --- |
Conceitos de Álgebra Linear: Vetores de características; normas; produto interno; distâncias;
| matrizes  | de dados; PCA | como extensão. |     |     |     |     |     |
| --------- | ------------- | -------------- | --- | --- | --- | --- | --- |
| Aplicação | prática:      |                |     |     |     |     |     |
Utilizar dados fictícios ou públicos com atributos como uso de CPU, consumo de
memória, quantidade de requisições, tempo de resposta e tráfego de rede. Cada observação pode ser
| representada | por um | vetor, por | exemplo |     |     |     |     |
| ------------ | ------ | ---------- | ------- | --- | --- | --- | --- |
|              |        |            |        |    |     |     |     |
CPU
|     |     |     |      | Memória      |     |     |     |
| --- | --- | --- | ----- | ------------- | --- | --- | --- |
|     |     |     |      |              |     |     |     |
|     |     |     | x =  | .            |     |     |     |
|     |     |     |      | Requisições  |     |     |     |
|     |     |     |      |              |     |     |     |
|     |     |     | Tempo | de resposta   |     |     |     |
Calcular distâncias entre observações e identificar registros distantes de um padrão de referência.
| Padronizar | os atributos | quando | suas escalas | forem muito diferentes. |     |     |     |
| ---------- | ------------ | ------ | ------------ | ----------------------- | --- | --- | --- |
Entrega sugerida: Programa que analise registros, sinalize possíveis anomalias e apresente gráficos
dos resultados.
Diferencial: Comparar detecção por distância euclidiana com detecção após redução de dimensionali-
| dade por | PCA. |     |     |     |     |     |     |
| -------- | ---- | --- | --- | --- | --- | --- | --- |
1.14 Tema 14 — Álgebra Linear em robótica e sistemas de navegação
Problema proposto: Como robôs representam posições, orientações e movimentos no espaço?
6

| Álgebra | Linear |     |     |     |     |     |     |     |     | Ciência | da Computação |
| ------- | ------ | --- | --- | --- | --- | --- | --- | --- | --- | ------- | ------------- |
ConceitosdeÁlgebraLinear: Vetoresemduasetrêsdimensões;matrizesderotação;transformações;
| composição; |     | matrizes | inversas; | coordenadas |     | homogêneas. |     |     |     |     |     |
| ----------- | --- | -------- | --------- | ----------- | --- | ----------- | --- | --- | --- | --- | --- |
Aplicaçãoprática:
Simularumrobôquesemovimentaemumplanoouumbraçorobóticosimplificado.
Uma posição pode ser representada em coordenadas homogêneas por
 
x
|     |     |     |     |     |     | p = |  y.  |     |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | -------- | --- | --- | --- | --- |
e
 
1
Uma matriz de transformação T reúne rotação e translação, permitindo escrever
|     |     |     |     |     |     | p′  | = Tp. |     |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | ----- | --- | --- | --- | --- |
|     |     |     |     |     |     | e   | e     |     |     |     |     |
Entrega sugerida: Simulação gráfica em que o robô se mova, altere sua orientação e alcance posições
| determinadas |     | pelo usuário. |     |     |     |     |     |     |     |     |     |
| ------------ | --- | ------------- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
Diferencial:
Criar um sistema com dois segmentos articulados e estudar como os ângulos determinam
| a posição | da  | extremidade | do  | braço. |     |     |     |     |     |     |     |
| --------- | --- | ----------- | --- | ------ | --- | --- | --- | --- | --- | --- | --- |
1.15 Tema 15 — Álgebra Linear aplicada à análise de código e similaridade entre
programas
Problema proposto: Comorepresentarprogramasporvetoreseidentificarcódigoscomcaracterísticas
semelhantes?
| Conceitos | de         | Álgebra | Linear: |          |     |           |         |          |         |              |             |
| --------- | ---------- | ------- | ------- | -------- | --- | --------- | ------- | -------- | ------- | ------------ | ----------- |
|           |            |         |         | Vetores; |     | matrizes; | produto | interno; | normas; | similaridade | do cosseno; |
| projeções | vetoriais. |         |         |          |     |           |         |          |         |              |             |
Aplicação prática: Representar cada arquivo de código por um vetor de características, como
frequências de laços, condicionais, chamadas de funções, operações aritméticas, estruturas de dados e
bibliotecas utilizadas. A similaridade entre dois vetores pode ser estimada por
x·y
|     |     |     |     |     | sim(x,y) |     | =   | .   |     |     |     |
| --- | --- | --- | --- | --- | -------- | --- | --- | --- | --- | --- | --- |
∥x∥∥y∥
| Entrega | sugerida: |     |     |     |     |     |     |     |     |     |     |
| ------- | --------- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
Aplicação que leia arquivos de código, extraia características, construa uma matriz
| de representação |     | e gere | um  | relatório | de similaridade. |     |     |     |     |     |     |
| ---------------- | --- | ------ | --- | --------- | ---------------- | --- | --- | --- | --- | --- | --- |
Diferencial: Comparar programas que resolvem o mesmo problema por estratégias diferentes e
| investigar | quais | características |     | influenciam |     | os resultados. |     |     |     |     |     |
| ---------- | ----- | --------------- | --- | ----------- | --- | -------------- | --- | --- | --- | --- | --- |
Observação:
Semelhança entre vetores de características não prova cópia ou plágio; trata-se de uma
| ferramenta | exploratória. |             |     |           |       |          |     |             |     |           |     |
| ---------- | ------------- | ----------- | --- | --------- | ----- | -------- | --- | ----------- | --- | --------- | --- |
| 2. Visão   |               | comparativa |     | dos       | temas |          |     |             |     |           |     |
| Nº         | Tema          |             |     | Conceitos |       | centrais |     | Dificuldade |     | Aplicação |     |
1 Transformações geométri- Matrizes, vetores e trans- Básica– Computação gráfica
|     | cas |     |     | formações |     |     |     | intermediária |     |     |     |
| --- | --- | --- | --- | --------- | --- | --- | --- | ------------- | --- | --- | --- |
2 Processamento de imagens Matrizes, escalares e nor- Básica– Visão computacio-
|     |     |     |     | mas |     |     |     | intermediária |     | nal |     |
| --- | --- | --- | --- | --- | --- | --- | --- | ------------- | --- | --- | --- |
3 Sistemas de recomendação Produto interno e similari- Intermediária Recomendação
dade
| 4   | PCA |     |     | Autovalores |     | e   | autovetores | Avançada |     | Ciência | de dados |
| --- | --- | --- | --- | ----------- | --- | --- | ----------- | -------- | --- | ------- | -------- |
7

| Álgebra Linear |               |     |           |            |        |                | Ciência da Computação |
| -------------- | ------------- | --- | --------- | ---------- | ------ | -------------- | --------------------- |
| Nº             | Tema          |     | Conceitos | centrais   |        | Dificuldade    | Aplicação             |
| 5              | Redes neurais |     | Produtos  | matriciais | e com- | Intermediária– | IA                    |
|                |               |     | binações  | lineares   |        | avançada       |                       |
6 Criptografia matricial Inversas e aritmética mo- Intermediária Segurança
dular
7 Grafos e adjacência Potênciasdematrizeseau- Intermediária Redes e algoritmos
tovalores
8 PageRank Matrizes estocásticas e au- Intermediária– Busca na Web
|     |     |     | tovetores |     |     | avançada |     |
| --- | --- | --- | --------- | --- | --- | -------- | --- |
9 SVD para imagens Decomposição em valores Avançada Compressão
singulares
10 Reconhecimento de faces PCA, vetores e distâncias Avançada Visão computacio-
nal
| 11  | Sistemas | lineares | Gauss | e posto |     | Básica– | Modelagem |
| --- | -------- | -------- | ----- | ------- | --- | ------- | --------- |
intermediária
12 Circuitos elétricos Sistemas lineares e matri- Intermediária Simulação
zes
13 Detecção de anomalias Normas, distâncias e PCA Intermediária Monitoramento
| 14  | Robótica |     | Rotações   | e coordenadas |     | Intermediária– | Robótica |
| --- | -------- | --- | ---------- | ------------- | --- | -------------- | -------- |
|     |          |     | homogêneas |               |     | avançada       |          |
A classificação de dificuldade é relativa e depende dos conteúdos já trabalhados, da familiaridade dos
estudantes com programação e da profundidade matemática exigida.
| 3. Como          | transformar |            | os temas | em  | trabalhos | acadêmicos |     |
| ---------------- | ----------- | ---------- | -------- | --- | --------- | ---------- | --- |
| A. Fundamentação |             | matemática |          |     |           |            |     |
O grupo deve explicar os conceitos de Álgebra Linear utilizados. Por exemplo, em sistemas de
recomendação, não basta dizer que foi calculada a similaridade: é necessário apresentar como os
usuários foram representados por vetores, como foi calculado o produto interno e como as normas
foram utilizadas.
| B. Modelagem |     | do problema |     |     |     |     |     |
| ------------ | --- | ----------- | --- | --- | --- | --- | --- |
Osalunosdevemmostrarcomoumproblemacomputacionalfoitransformadoemummodelomatemático.
A etapa deve responder: o que os vetores representam? O que as matrizes representam? Qual resultado
| matemático       | permite | resolver      | ou investigar | o problema? |     |     |     |
| ---------------- | ------- | ------------- | ------------- | ----------- | --- | --- | --- |
| C. Implementação |         | computacional |               |             |     |     |     |
Sugere-se Python, com bibliotecas como NumPy e Matplotlib para operações numéricas e visualizações.
Entretanto, os cálculos centrais de Álgebra Linear devem ser explicitados pelos alunos em uma parte
significativa do projeto. Quando uma biblioteca for utilizada para uma operação avançada, como SVD,
| os alunos       | devem explicar |           | matematicamente | o que | ela calcula. |     |     |
| --------------- | -------------- | --------- | --------------- | ----- | ------------ | --- | --- |
| D. Experimentos |                | e análise | dos resultados  |       |              |     |     |
Ogrupodeverealizarexperimentosquedemonstremocomportamentodomodelo. Exemplos: comparar
transformações; variar o número de componentes em PCA; modificar os valores singulares usados na
8

Álgebra Linear Ciência da Computação
compressão; comparar métricas de similaridade; aumentar o tamanho de um sistema linear; ou alterar
a estrutura de um grafo.
9