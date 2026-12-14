# DexEngine → Anvil: Plano C (Escada)

Fase 3 · Academia AI · Datamentors · 9 dez. 2026

## Objetivo e âmbito

Validar o DexEngine (v0.5.5) e adaptá-lo ao **Anvil**, com braços **OpenArm** e mão **Inspire F1** (RH56F1; a RH56E2 fica para depois), em simulação fiel ao robô real, mudando uma variável de cada vez.

A referência é a própria v0.5.5, a versão atual do repo, e não os números do paper, porque o repo mudou entre versões. Sucesso é saber, para cada camada, se o pipeline funciona e, quando não funciona, qual é a variável que o parte.

## Porquê a Escada

C é o único caminho que mostra onde o pipeline quebra: cada camada muda uma variável e compara-se com a anterior.

- **A · Replicar e validar:** gasta o orçamento a reproduzir números do paper numa versão do repo que já mudou (desde a v0.4, e também na v0.5.5, o treino liga por defeito plantas realistas do braço e dos dedos) e pouco nos aproxima do Anvil.
- **B · Assumir os dados do paper e saltar:** muda braço, mão e planta de uma vez. Se falhar, não sabemos qual das três falhou.

## A escada, camada a camada

São quatro camadas. Cada uma só começa quando a anterior passa o seu critério; abaixo do limiar paramos e reportamos ao Pedro Roios.

| Camada | O que muda | Passos | Critério de sucesso | Depende de |
| --- | --- | --- | --- | --- |
| **0 · Controlo** | Nada: RB-Y1 com uma das 4 mãos suportadas (candidata: XHand, a mais próxima da Inspire) | Smoke test da plataforma; `vendor fetch --only` e `vendor build`; `build_robot_usd.py`; regenerar 64 clips do TACO (proposta) pelas fases 1 a 3 com os valores por defeito da v0.5.5 | Pipeline sem erros nos 64 clips. Baseline registada: clips que sobrevivem ao screening, taxa de sucesso do RL e GPU-min por clip | Acesso à máquina |
| **1 · Mão** | RB-Y1 com a **Inspire F1** | `configs/robots/hands/<hand>.yaml` (HandSpec e `rl_recipe`); mount `rby1+<hand>`; URDF da F1; hand_rig, merge e `build_robot_usd.py`; reach map; fases 1 a 3 nos mesmos 64 clips | Clips sobreviventes e taxa de sucesso do RL acima de X % da baseline da Camada 0 (X a fixar por nós) | URDF da F1 |
| **2 · Braço** | **OpenArm** com a **Inspire F1** | `configs/robots/arms/<arm>.yaml`; mount; reach map; `configs/rl/arm_plant_<arm>.yaml` com parâmetros identificados no robô real; câmara da cabeça do Anvil | OpenArm com a Inspire montado no simulador e os mesmos 64 clips gravados (fases 1 a 4); clips sobreviventes face à Camada 1 | Versão e URDF do OpenArm; ensaio no braço real |
| **3 · Política** | Treino com dados do **Anvil** | Treinar GR00T com dados da Camada 2 e com um controlo cinemático (replay sem física) à mesma escala | Sucesso em simulação dos dados com física acima do controlo cinemático | Camada 2 e workstation |

O que muda em concreto do RB-Y1 para o Anvil e das mãos do paper para a RH56E2 está em [duvidas-adaptacao-anvil-inspire-e2.md](duvidas-adaptacao-anvil-inspire-e2.md). Para a F1, o efeito das juntas acopladas no código está em [plans/inspire-f1-dof.md](plans/inspire-f1-dof.md).

## O que precisamos do Pedro Roios

A Camada 0 só precisa de máquina; a Camada 1 precisa do URDF da Inspire e a Camada 2 do OpenArm.

| Pedido | Bloqueia | Estado |
| --- | --- | --- |
| Acesso à workstation (GPU e VRAM) e à Spark | Camada 0 | Spark: já temos acesso. Workstation: a pedir |
| URDF e malhas da Inspire F1 | Camada 1 | O Pedro Roios ficou de tratar das mãos |
| Versão do OpenArm (01 ou 2.0) e o URDF | Camada 2 | O Pedro Roios ficou de ver |
| Acesso ao OpenArm real para identificar motores e atraso de comando | Camada 2 | Já temos acesso aos Anvil |
| Câmara do Anvil: modelo, altura, inclinação e campo de visão | Camada 2 | A confirmar |

## Máquinas

A Camada 0 corre na Spark, a que já temos acesso, e começa por um smoke test de três passos com prazo fixo. Se o smoke test não passar, a Camada 0 passa para a workstation.

O [installation.md](https://github.com/wongyun-yu/DexEngine/blob/v0.5.5/docs/installation.md) descreve Linux x86_64, com Isaac Sim 5.1.0 instalado por pip, Isaac Lab no commit `88d94ea82b` e PyTorch 2.7.0 com CUDA 12.8 (linhas 23–31 e 53–55). Diz que esses passos não foram repetidos para esta versão e não indica GPU nem VRAM. Já o [acceleration.md](https://github.com/wongyun-yu/DexEngine/blob/v0.5.5/docs/acceleration.md) indica um mínimo de 24 GiB de VRAM e, para o modo mais rápido com um bundle, 32 GiB de VRAM e pelo menos 64 GiB de RAM por GPU. Na Spark, CPU e GPU partilham a mesma memória unificada, por isso estes dois números somam-se.

A Spark é aarch64: o Isaac Sim 5.1 tem suporte oficial lá, mas as [limitações](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/requirements.html) incluem não importar ficheiros OBJ, o que afeta o importador de URDF. Nenhum dos docs da v0.5.5 que lemos (README, installation, hands, sysid, acceleration) menciona aarch64 ou a Spark: a instalação em ARM não está documentada, e o smoke test serve para a confirmar.

Smoke test da Spark, por esta ordem:

1. O Isaac Sim 5.1 abre e corre um exemplo.
2. O Isaac Lab no commit `88d94ea82b` instala e corre uma tarefa de exemplo.
3. `vendor fetch`, `vendor build` e `build_robot_usd.py` geram o USD do RB-Y1.

Se os três passarem dentro do prazo, a Spark fica para a Camada 0; se não, a Camada 0 passa para a workstation e o problema fica atribuído à plataforma, não ao método. **Treino da Camada 3: workstation.**

## Validação e caminho até ao real

O objetivo final é pôr uma política no Anvil treinada só com dados de simulação, como o paper fez com o RB-Y1. Cada passo abaixo prova uma coisa antes de se gastar no seguinte.

### Validar o pipeline com 64 clips

64 clips validam que o pipeline reproduz o dos autores; não validam os resultados de políticas do paper (Tab. 4 e 5). A comparação é clip a clip:

1. Escolher 64 clips do TACO que estejam no release do Hugging Face (`catalog/episodes.parquet` diz de que dataset e clip veio cada episódio).
2. Regenerar esses 64 com a v0.5.5, no RB-Y1 com a mesma mão do release (XHand).
3. Comparar com os episódios publicados dos mesmos clips. O changelog diz que o release já reflete os ganhos da v0.4 em diante; confirmar a revisão do dataset antes de começar.

| O que comparar | Passa se… |
| --- | --- |
| Clips que sobrevivem ao screening e são aceites | Quase os mesmos clips |
| Taxa de sucesso do RL | Dentro do ruído |
| Seguimento do objeto (ADD-AUC) | Distribuição parecida, não números iguais |
| GPU-min por clip | Não é critério: é o custo para escalar |
| Inspeção visual de alguns episódios | Sem objetos a atravessar a mão; tremor como o descrito |

O RL é estocástico: correr 2 ou 3 seeds. Com 64 clips, uma taxa à volta de 50 % tem ±12 pontos de incerteza; isto deteta falhas grosseiras, não diferenças finas. Depois, as Camadas 1 e 2 comparam-se com esta baseline nos mesmos 64 clips e com as mesmas métricas.

### A cadeia até ao robô real

| Passo | O que prova |
| --- | --- |
| 64 clips reproduzidos (Camada 0) | O pipeline corre como o dos autores |
| Escada até Anvil + F1 (Camadas 1 e 2) | Os dados saem com física para o nosso robô |
| Mid-training com dados com física e controlo de replay cinemático à mesma escala | Os dados com física dão melhores políticas (a tese da Tab. 4) |
| Fine-tuning numa tarefa, avaliado em sim em L0 (vista) e L1 (generalização) | A política faz a tarefa em simulação |
| Replay em open loop no Anvil real: tocar as trajetórias gravadas, sem política | A planta do sim bate com o robô; é a ponte sem dados reais |
| Ensaios reais, com o número de tentativas fixado antes | Sim-to-real. Referência do paper: 73 % em L0 e 27 % em L1 com mid-training |

### Demonstrações da tarefa de fine-tuning

O DexEngine precisa de demonstrações humanas da tarefa com pose MANO, malhas e poses dos objetos. Há dois caminhos; a escolha é do Pedro Roios.

| Caminho | A favor | Contra |
| --- | --- | --- |
| **Tarefa que já existe num dataset** (TACO ou OakInk2, licenças comerciais) | Dados prontos, já lidos pelo DexEngine; comparável com o paper | A tarefa é a que o dataset tem, não a que a empresa escolheria; os objetos têm de existir fisicamente para os ensaios reais |
| **Capturar as nossas demonstrações** | Tarefa e objetos à nossa medida | Precisa de seguimento das mãos e dos objetos (luvas sozinhas não chegam), malhas dos objetos e um leitor novo no DexEngine |

### Exclusão no mid-training

As sequências humanas de onde vem a tarefa de teste ficam fora do mid-training, como no paper. Sem isto, a avaliação em L0 e L1 está contaminada: a política já viu a tarefa.

### Escalar por fases

Gerar os ~325 mil episódios para a F1 é correr o pipeline sobre ~20,8 mil clips: pelo número do paper (~5 GPU-min por clip numa L40S), cerca de 1 700 GPU-horas, e mais na Spark. Por isso, em degraus, cada um só depois de o anterior mostrar ganho:

1. 64 clips (Camadas 0 a 2).
2. Só os datasets com licença comercial (TACO e OakInk2) para um primeiro mid-training; ver se a curva sobe.
3. Os restantes datasets publicados, se o ganho justificar e as licenças o permitirem.
4. GRAB, ARCTIC e H2O só regenerando a partir das fontes, descarregadas à parte.

## Riscos

O maior risco é a Inspire ter poucos graus de liberdade atuados para o retargeting; os seguintes são a planta do OpenArm, a identificação da Inspire, a Spark e o tremor dos dedos nos dados.

| Mão | DoF atuados | Nota |
| --- | --- | --- |
| [Sharpa Wave](https://www.roboticscenter.ai/rankings/dexterous-hands) | 22 | Suportada pelo DexEngine |
| [Wuji 2](https://humanoid.guide/product/wuji-hand/) | 20 | Suportada; 4 por dedo |
| [Tesollo DG-5F-S](https://www.knoxlabs.com/products/dg-5f-s-robotic-hand) | 20 | Suportada; 4 por dedo |
| [XHand Pro](https://www.roboticscenter.ai/rankings/dexterous-hands) | 21 | Suportada; 21 juntas, todas atuadas (`configs/robots/hands/xhand_pro.yaml`) |
| [Inspire F1 (RH56F1)](https://www.knoxlabs.com/products/inspire-robots-rh56f1-dexterous-hand) | 6 (12 juntas) | A nossa; dedos 2 a 5 com 1 motor cada, polegar com 2; 620 g; EtherCAT |

Fonte: fichas de distribuidores, consultadas a 9 dez. 2026 (F1 a 11 dez.); XHand Pro pelo ficheiro da mão no repo. Confirmar nas datasheets.

1. **Inspire com juntas acopladas.** 6 DoF atuados e 12 juntas, contra uma mão humana com muito mais graus de liberdade. O erro de retargeting pode ser grande e a taxa de sucesso do RL pode cair. Resposta: a Camada 1 vem antes do braço, com limiar e paragem.
2. **Planta do OpenArm.** O [sysid.md](https://github.com/wongyun-yu/DexEngine/blob/v0.5.5/docs/sysid.md) descreve o controlador do RB-Y1 (impedância, comando a 30 Hz) e manda substituir `arm_plant_<arm>.yaml` por valores identificados no robô físico. Quase tudo é parametrizável no YAML, mas o amortecimento do RB-Y1 é uma matriz que depende da postura, D(q), e o modo MIT dos motores Damiao usa um kd fixo por junta. Resposta: pequena alteração ao `arm_plant.py` e um ensaio de identificação no Anvil.
3. **Identificação da Inspire.** Foi relatado sobreimpulso de força a alta velocidade e sinais de força sem unidades na RH56DFX, que é outro modelo. A confirmar na F1.
4. **Spark.** Em ARM64 o Isaac Sim compila-se a partir do código-fonte e o repo não menciona aarch64. Resposta: o smoke test da secção Máquinas.
5. **Tremor dos dedos nos dados.** O [README da v0.5.5](https://github.com/wongyun-yu/DexEngine/blob/v0.5.5/README.md) diz que os ganhos mais rígidos introduzidos na v0.4 aproximam a simulação do real, mas dão mais tremor de alta frequência nos dedos enquanto o objeto está agarrado; a correção está prevista para a v0.6. Afeta a qualidade dos dados para a Camada 3. Resposta: ver o tremor nos episódios da Camada 0 antes de treinar políticas.

## Fora de âmbito

Este plano replica o pipeline no nosso hardware; gravar dados nossos com luvas para fine-tuning é uma extensão, sem baseline no paper.

- **Tab. 5 do paper (robô real):** sem mãos montadas, não há o que testar.
- **Tab. 4 à escala completa:** treinar políticas em centenas de milhares de episódios custa mais do que o resto do projeto. A Camada 3 faz uma versão pequena.
- **Fine-tuning real:** os próprios autores treinaram só com dados de simulação, por isso não há resultado a replicar. Do lado do hardware, na tabela de end effectors da empresa o adaptador da RH56E2 está em revisão; o da F1 está por confirmar.

## Perguntas em aberto

- [ ] Que prazo damos ao smoke test na Spark (1 a 2 dias?) e que GPU e VRAM tem a workstation, para o caso de falhar?
- [ ] Que mão suportada usamos no controlo da Camada 0 (XHand é a candidata)?
- [ ] Quantos clips (64 é proposta) e que limiar X na Camada 1?
- [ ] OpenArm 01 ou 2.0, e a cinemática mudou entre os dois?
- [ ] Quem faz o ensaio de identificação dos motores do OpenArm, e quando?
- [ ] Camada 1 com a F1 montada no RB-Y1 ou como mão flutuante (`DEXENGINE_ARM=floating`, novo na v0.5.5)?
- [ ] Tarefa de fine-tuning: uma que já exista no TACO ou no OakInk2, ou capturada por nós? (decisão do Pedro Roios)
- [ ] Até que degrau escalamos o mid-training, e com que critério de ganho para passar ao seguinte?
- [ ] Estimativa de tempo por camada, depois de ler o código.

## O melhor argumento contra C

São quatro camadas antes de um resultado no Anvil. Se o Pedro Roios precisar de uma resposta rápida, B dá-a mais cedo, ao custo de não sabermos porque falha. A nossa resposta: B só poupa tempo se não falhar, e a Camada 0 é o seguro barato contra isso.

## Fontes

Consultadas a 9 dez. 2026.

- [README (v0.5.5)](https://github.com/wongyun-yu/DexEngine/blob/v0.5.5/README.md)
- [hands.md (v0.5.5)](https://github.com/wongyun-yu/DexEngine/blob/v0.5.5/docs/hands.md)
- [installation.md (v0.5.5)](https://github.com/wongyun-yu/DexEngine/blob/v0.5.5/docs/installation.md)
- [sysid.md (v0.5.5)](https://github.com/wongyun-yu/DexEngine/blob/v0.5.5/docs/sysid.md)
- [acceleration.md (v0.5.5)](https://github.com/wongyun-yu/DexEngine/blob/v0.5.5/docs/acceleration.md)
- [Isaac Sim 5.1: requisitos e limitações na DGX Spark](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/requirements.html)
- [Página do projeto DexEngine](https://wongyun-yu.github.io/dexengine/)
