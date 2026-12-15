# Álgebra Linear aplicada à Robótica

Trabalho final da disciplina de Álgebra Linear do Bacharelado em Ciência da Computação, IFCE — Campus Maracanaú, Tema 14. Autoria do relatório: Ana Marcela Lucena Pontes e Artur Bezerra de Oliveira. Professor: Diego Ponciano.

O projeto estuda como vetores homogêneos e matrizes de transformação representam a cinemática de um braço planar de dois elos. A simulação calcula a posição das juntas por cinemática direta e resolve alvos 2D pela lei dos cossenos, incluindo projeção para a fronteira alcançável.

## Modelo e escopo

Os comprimentos são `L1=3` e `L2=2`; a base está em `(2, 1)`. Os ângulos articulares são apresentados em graus nas interfaces e convertidos para radianos nas equações trigonométricas. Para vetores coluna, `M_total = M1 @ M2` aplica primeiro `M2` e depois `M1`. A inversa de uma transformação de `SE(2)` é calculada analiticamente como `[Rᵀ, -Rᵀt; 0, 1]`.

A Jacobiana da posição é quadrada `2×2`, implementada em Python e JavaScript, e tem determinante assinado `L1 L2 sen(θ2)` (ângulos em radianos). Em `θ2=0` ou `π`, seu posto cai para 1. A análise terminal compara o determinante numérico e o analítico e relata o posto com tolerância explícita. Essa singularidade cinemática não torna singulares as matrizes homogêneas rígidas. A extensão visual 3D da apresentação não implementa um solucionador geral de cinemática espacial.

O modelo é cinemático e idealizado; não simula forças, torques, gravidade, atrito, deformação nem precisão mecânica. Quando o alvo está fora do espaço de trabalho, a IK o projeta para o ponto mais próximo no anel. No centro do anel interno, onde há múltiplas projeções igualmente próximas, escolhe o eixo `+x` como convenção determinística. Para elos iguais e alvo na base há infinitas soluções; a implementação escolhe `(θ1,θ2)=(0°,180°)` quando não há pose anterior.

## Estrutura

- `braco_robotico_2d.py`: funções matemáticas e interface interativa Matplotlib.
- `apresentacao_web/`: slides Reveal.js, visualização Three.js e KaTeX locais.
- `tests/test_matematica.py` e `tests/test_sumario.py`: testes sem abrir janela gráfica, incluindo a existência dos seis destinos do sumário.
- `scripts/gerar_validacao.py`: reproduz cenários e CSV experimental.
- `docs/validacao_experimental.md` e `.csv`: metodologia e resultados gerados.
- `docs/correcoes_relatorio.md`: revisão proposta para o relatório PDF existente.

## Requisitos e instalação

Python 3.14 (versão usada nesta revisão), NumPy e Matplotlib. As dependências de execução estão fixadas em `requirements.txt` conforme as versões efetivamente verificadas no ambiente.

Linux/macOS:

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

Windows PowerShell:

```powershell
py -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

## Executar a simulação Python

```sh
python braco_robotico_2d.py
```

## Executar a apresentação

A partir da raiz, Linux/macOS:

```sh
bash apresentacao_web/iniciar.sh
```

Ou, em qualquer sistema com Python:

```sh
cd apresentacao_web
python -m http.server 8080
```

Acesse `http://localhost:8080`. As dependências web, fontes e imagens usadas estão no repositório; a página não referencia CDN. Reveal.js e Three.js trazem avisos MIT nas distribuições; a licença MIT de KaTeX está indicada no README local da biblioteca, e as fontes do Reveal.js mantêm seus arquivos `LICENSE` (OFL). Preserve os avisos e licenças ao redistribuir. Use `http://localhost:8080/?print-pdf` para abrir o modo de impressão Reveal.js e então o comando de impressão do navegador. A exportação depende de um navegador com suporte a impressão; não há PDF de slides pré-gerado. Antes da defesa, confira também em uma janela de navegador: tecla `F` (tela cheia), tecla `S` (notas do apresentador), renderização visual em projetor e exportação PDF.

## Comandos Make

GNU Make oferece os atalhos abaixo. O padrão é `make`/`make help`; `PYTHON`, `PORT` e `BROWSER` podem ser sobrescritos, por exemplo `make slides PORT=8090` ou `make test PYTHON=python3`.

```sh
make setup      # cria venv/ somente se estiver ausente
make install    # instala as dependências fixadas
make run        # simulação Python
make slides     # apresentação em http://localhost:8080
make test       # testes Python e JavaScript (Chrome/Chromium, se disponível)
make validate   # atualiza os resultados experimentais
make check      # testes, validação e git diff --check
make clean      # remove somente caches conhecidos
```

No Windows com GNU Make e Python Launcher, `make setup` usa `py -3`; o caminho do ambiente é `venv/Scripts/python.exe`. A porta do servidor é configurável com `PORT`. As instruções manuais abaixo continuam disponíveis sem Make.

## Testes e experimentos

```sh
python -m unittest discover -s tests -v
python scripts/gerar_validacao.py
```

Os testes cobrem matrizes, determinantes, preservação de norma, transformações de pontos/direções, inversa analítica, composição, reflexão, cinemática direta, Jacobiana e diferenças finitas, casos e projeções de IK, resíduo da solução, singularidades, valores perto de ±180° e alvos não nulos próximos da base. Com Chrome/Chromium instalado, `make test` também verifica o motor JavaScript e abre a apresentação em um iframe 16:9 para conferir Reveal, KaTeX, IDs, sumário, progresso, visão geral, um canvas WebGL compartilhado, sliders, resets, telemetria, não comutatividade e controles de IK. O script experimental grava os valores efetivamente calculados em `docs/validacao_experimental.csv`.

## Referências

- IFCE Campus Maracanaú. *Material descritivo do Tema 14 — Álgebra Linear em robótica e sistemas de navegação* (2026), cópia em `docs/fontes/TrabalhoAL_Tema14.pdf`.
- Costa, A. L. S. *Álgebra Linear aplicada ao controlo de um braço robótico*. Universidade de Lisboa, 2020/2021.
- Artoni, G. M.; Tangerino, G. T.; Marchi, R. A. *Conceitos e Aplicação de Álgebra Linear na Robótica*. 15º CONICT, 2024.
- Sampaio, H. L. O. *A Álgebra Linear das Matrizes no Estudo da Dinâmica de um Braço Robótico Articulado*. UFS/PROFMAT.
- Leitzke, B. S.; Pergher, R. *Modelagem Matemática de Robôs através de Transformações Lineares*. XI ENEM, 2013.
- Boldrini, J. L. et al. *Álgebra Linear*. 3ª ed. Harbra, 1986.

## Declaração de uso de IA

O relatório existente declara uso de Gemini Hydrogen xHigh para apoio na construção do código-fonte e de Gemini 3.1 e Claude para revisão textual, estrutura e dúvidas teóricas. Nesta revisão, Codex auxiliou na revisão matemática e do código, em refatorações localizadas, na criação de testes e na validação computacional. Cabe aos autores conferir os resultados e decidir sobre a incorporação das correções propostas ao relatório acadêmico.
