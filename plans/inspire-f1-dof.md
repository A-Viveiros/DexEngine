# Inspire F1: como os DoF atravessam o pipeline

Estado a 21 dez. 2026 · Camada 1 do [PLAN.md](../PLAN.md) · branch `f1-coupled-hand` (a partir de `v0.6-anvil`) · ordem de implementação revista a 14 dez. 2026 e, para os passos 3 a 9, a 21 dez. 2026 (secção "Ordem de implementação")

A F1 tem **6 motores e 12 juntas**: 4 dedos com 1 motor e 2 juntas cada, e o polegar com 2 motores e 4 juntas. As 4 mãos suportadas têm 20 a 22 juntas, todas atuadas (Sharpa Wave 22, XHand Pro 21, Wuji 2 20, DG-5F-S 20, pelos ficheiros em `configs/robots/hands/`). Não há uma "conversão" de DoF a escrever. O retargeting segue as **pontas dos dedos**, não ângulos de junta, e o código já tem uma representação para mãos acopladas. Faltam ligar 5 sítios que hoje recusam uma mão acoplada, e confirmar 1 que pode falhar em silêncio.

## Os três números da F1

| Número | Valor na F1 | Onde o código o usa | Campo do HandSpec |
| --- | --- | --- | --- |
| Motores (DoF atuados) | 6 | Ação da política, observação dos dedos, ganhos e limites de esforço | `finger_joint_names_right` (`n_fingers`) |
| Juntas | 12 | Rig de retargeting, qpos do NPZ (`hand_qpos_dim` = 6 + 12 = 18), articulação no Isaac, gravação | `finger_joint_order_right` (criado no passo 1): as 12 juntas por ordem do URDF |
| Pontas de dedo | 5 | Alvos do retargeting e recompensas de contacto | `tip_body_names_right` |

Nas mãos atuais, motores = juntas, por isso o código assume em vários sítios que `hand_qpos_dim = 6 + n_fingers`. Na F1 dá 18 ≠ 12, e é aí que as coisas partem.

## As juntas da F1: quais têm motor e quais são acopladas

Valores da RH56F1 antiga que ficaram no código ([arm_ik_term.py:207-251](../dexengine/rl/tasks/mdp/actions/arm_ik_term.py#L207-L251), [clock.py:56](../dexengine/rl/tasks/mdp/trajectory/clock.py#L56)). **Confirmados a 14 dez. 2026 no URDF interno** (secção "URDF da F1"): mesmas razões, offset 0, nomes com prefixo `right_`/`left_` (sem `hand_`).

| Coluna do qpos | Junta | Tipo | Regra |
| --- | --- | --- | --- |
| 6 | `thumb_1` | motor 1 | rotação do polegar em direção à palma |
| 7 | `thumb_2` | motor 2 | flexão do polegar |
| 8 | `thumb_3` | acoplada | 1,2953 × `thumb_2` |
| 9 | `thumb_4` | acoplada | 0,8962 × `thumb_3` = 1,1608 × `thumb_2` |
| 10 | `index_1` | motor 3 | flexão da base do indicador |
| 11 | `index_2` | acoplada | 1,1545 × `index_1` |
| 12 / 13 | `middle_1` / `middle_2` | motor 4 / acoplada | `middle_2` = 1,1545 × `middle_1` |
| 14 / 15 | `ring_1` / `ring_2` | motor 5 / acoplada | `ring_2` = 1,1545 × `ring_1` |
| 16 / 17 | `little_1` / `little_2` | motor 6 / acoplada | `little_2` = 1,1545 × `little_1` |

As colunas 0 a 5 são o pulso virtual. Os dedos não abrem para os lados: a única abdução da mão é a rotação do polegar.

`<mimic>` é a etiqueta do URDF que declara esta regra: `<mimic joint="index_1" multiplier="1.1545"/>` dentro da junta `index_2` quer dizer `index_2 = 1,1545 × index_1`. O equivalente no MuJoCo é `<equality><joint joint1="index_2" joint2="index_1" polycoef="0 1.1545 0 0 0"/>`.

## Porque não há uma conversão humano → robô a escrever

O retargeting (Eq. S1 do paper, `dexengine/retarget/ik/`) não copia ângulos da mão MANO. Prende a palma ao pulso humano e as 5 pontas de dedo às pontas humanas. Depois deixa o solver do MuJoCo encontrar os ângulos do robô que mais se aproximam. Com o acoplamento, o solver tem 6 variáveis livres em vez de 20 a 22.

A consequência não é um erro: é **mais erro nas pontas**. Isso aparece no filtro do 1.5 (pontas a >20 mm das humanas) e na taxa de sucesso do RL. É o risco 1 do PLAN.md, e mede-se nos 64 clips contra a baseline da Camada 0.

## O que já existe para mãos acopladas

Não começamos do zero. A primeira versão do código foi escrita para a própria RH56F1, e a v0.4 generalizou-a para HandSpec.

- **HandSpec** ([spec.py:82-102](../dexengine/core/hands/spec.py#L82-L102)): `coupled_joint_names_right`, `coupling_ratios` (razões encadeadas já multiplicadas) e `coupling_source_idx` (índice em `finger_joint_names_right` da junta que move cada dependente). O docstring de `hand_qpos_dim` dá a RH56F1 como exemplo: 18.
- **Ação da fase 3** ([arm_ik_term.py:207-251](../dexengine/rl/tasks/mdp/actions/arm_ik_term.py#L207-L251), [arm_ik_kinematics.py:222](../dexengine/rl/tasks/mdp/actions/arm_ik_kinematics.py#L222)): a política comanda 6 juntas, e os alvos das dependentes = junta que as move × razão.
- **Trajectory manager** ([manager.py:96-120](../dexengine/rl/tasks/mdp/trajectory/manager.py#L96-L120), [clock.py:49-56](../dexengine/rl/tasks/mdp/trajectory/clock.py#L49-L56)): aceita `dataset_finger_joint_names` (as 12) e `dataset_coupled_finger_names` (as 6 dependentes) e tira as independentes sozinho.
- **Observação e política** ([observations/hand.py:218](../dexengine/rl/tasks/mdp/observations/hand.py#L218), [obs_layout.py:30-45](../dexengine/rl/agents/obs_layout.py#L30-L45)): o bloco da mão tem largura 39 + 2F + 9T, com F = juntas independentes. Os tokens do transformer são por grupo, não por junta: a rede não muda.
- **Layout do qpos** ([qpos_layout.py](../dexengine/core/qpos_layout.py)): lê a largura `H` da árvore; não assume 27 nem 18.
- **Reparação f0** ([gpu_eval.py:156](../dexengine/retarget/f0/gpu_eval.py#L156)): já tem um caminho para mãos acopladas.

## O que bloqueia hoje

Ordenado pelo pipeline. Os 5 primeiros recusam com erro, de propósito, porque a ordem mista das 12 juntas não está declarada em lado nenhum. O 6.º pode falhar em silêncio. A coluna "Onde no pipeline" usa os nomes do código (`docs/pipeline.md`; a cadeia completa está em "A fase 2 com a F1", abaixo). Revista a 21 dez. 2026: a numeração antiga desta coluna (2.1, 2.4–2.6, 3.3–3.7) não correspondia ao pipeline.

| # | Onde no pipeline | Onde no código | O que acontece com a F1 | Correção |
| --- | --- | --- | --- | --- |
| 1 | Fase 1 · rig de retargeting (**feito**, passo 2) | [hand_rig.py:276-282](../dexengine/robots/hand_rig.py#L276-L282) | Exige juntas do MJCF = `finger_joint_names_right`: 12 ≠ 6 → `ValueError` | Comparar com a lista das 12; atuadores só nas 6; restrições `<equality><joint>` nas 6 dependentes |
| 2 | Camada base · passo 7, *initial-pose repair* (no código *f0 shadow*) | [repair_cfg.py:24](../dexengine/retarget/f0/repair_cfg.py#L24), [:127](../dexengine/retarget/f0/repair_cfg.py#L127) | `QPOS_LAYOUT` vazio → `SystemExit` | Derivar o layout do HandSpec (ou uma linha no dicionário) |
| 3 | Fase 2 · *adjustments after the arm IK* (*hand separation*; no código `cross_repair`) e `gate` | [hand_layout.py:50-56](../dexengine/placement/collision/hand_layout.py#L50-L56) | Exige `H − n_fingers = 6`: 18 − 6 = 12 → `ValueError` | Usar a lista das 12; abrir um dedo acoplado move as duas juntas |
| 4 | Camada base · passo 2e (*hand tilt near the table*) e fase 2 · verificação de colisão com o tronco (`torso_guard`) no *screening*, *arm IK*, *retiming* e `gate` | [hand_surface.py:110-129](../dexengine/placement/collision/hand_surface.py#L110-L129), [:184](../dexengine/placement/collision/hand_surface.py#L184) | Morre numa junta `mimic` do URDF e exige `H − n = 6` | Usar a lista das 12 e aceitar `mimic` que esteja nela |
| 5 | Fase 3 · trajectory manager | [arm_ik.py:293](../dexengine/rl/tasks/cfg/arm_ik.py#L293) | `NotImplementedError` | Passar `dataset_finger_joint_names` e `dataset_coupled_finger_names` a partir do HandSpec |
| 6 | Fase 3 · USD e juntas dependentes no Isaac | [constants.py:29-32](../dexengine/rl/tasks/cfg/constants.py#L29-L32), [urdf_converter.yaml](../configs/robots/urdf_converter.yaml) | O atuador das dependentes tem Kp = Kd = 0: o acoplamento depende da `PhysxMimicJointAPI` que o importador do Isaac cria. Se não a criar, as falanges ficam soltas, sem erro | Verificar no USD gerado; se faltar, repor o passo de `mimic.py` |

Mais um ponto que segue o mesmo padrão: `finger_velocity_vector` ([helpers.py:61-64](../dexengine/core/hands/helpers.py#L61-L64)) dá uma velocidade por junta independente (6), mas o *retiming* e a verificação de colisão com o tronco (`torso_guard`) aplicam-na às colunas de dedos do qpos (12). Tem de passar a dar as 12; a velocidade de uma dependente é razão × a velocidade da que a move.

**Confiança.** Alta para os 6 pontos (li as linhas). Média de que sejam os únicos: encontrei-os por pesquisa de `hand_qpos_dim`, `n_fingers` e `WRIST_DIM`. Os dry-runs de cada fase com a F1 registada vão mostrar o que faltar.

### Verificado à parte: o MuJoCo ignora `<mimic>`

Com o MuJoCo 3.4.0 (a versão fixada no `pyproject.toml`), um URDF com uma junta `mimic` compila com as duas juntas livres e **0 restrições de igualdade**. Teste: um dedo de 2 juntas com `<mimic multiplier="1.1545">` → `njnt 2, neq 0`. Sem a correção 1, o retargeting resolveria as 12 juntas livremente e o NPZ teria posturas que a mão real não consegue fazer.

O IK aceita restrições que o rig traga: [model.py:139-176](../dexengine/retarget/ik/model.py#L139-L176) acrescenta as suas e não apaga as existentes. Mas o `project()` final ([model.py:267-272](../dexengine/retarget/ik/model.py#L267-L272)) corta cada junta pelos seus limites, uma a uma, e pode quebrar o acoplamento perto dos limites. Convém reimpor `dependente = razão × fonte` depois do corte.

## Abordagem decidida: opção A

Decidida a 11 dez. 2026: altera-se o código. **Um campo novo no HandSpec com as 12 juntas por ordem do URDF**, lido pelos 6 sítios acima. Isto é o que o próprio erro de [arm_ik.py:293](../dexengine/rl/tasks/cfg/arm_ik.py#L293) pede, e o `QPOS_LAYOUT` de [repair_cfg.py](../dexengine/retarget/f0/repair_cfg.py) passa a ser derivado dele em vez de ser uma segunda fonte da mesma verdade.

| Opção | A favor | Contra |
| --- | --- | --- |
| **A. 12 juntas, 6 atuadas, acoplamento declarado** (recomendada) | Fiel à mão real; usa o que já existe na fase 3; o NPZ fica igual ao formato antigo da RH56F1 (18 colunas) | ~6 edições pequenas em código do upstream, a refazer em cada merge |
| B. URDF reduzido a 6 juntas (dependentes fixas) | Zero código: a F1 passa a ser uma mão de 6 juntas "totalmente atuada" | Os dedos não fletem as falanges distais: pontas e contactos errados. Dados sem valor para o Anvil |
| C. 12 juntas tratadas como independentes | Zero código | A política e os dados usam posturas que a mão real não faz. Só serve como diagnóstico |

A opção C tem uso como **passo de diagnóstico** antes de A. Regista a F1 sem acoplamento e corre mount, merge, USD, reach map e render sem tocar em código. Separa os problemas de geometria e assets dos problemas de acoplamento. Os dados que produz não servem para treino.

**Custo de manutenção (decidido a 14 dez. 2026).** O campo novo, `finger_joint_order_right`, entra nos 4 YAML existentes como `[]` (= igual a `finger_joint_names_right`), porque o loader recusa uma chave em falta ([typed_spec.py:135-137](../dexengine/core/typed_spec.py#L135-L137)). O loader não muda. Uma função precisa em 2 ou mais sítios vai para [helpers.py](../dexengine/core/hands/helpers.py), onde o upstream já põe as derivadas do HandSpec; não se cria um módulo novo à partida.

## Restos da F1 antiga: referência e risco

O código ainda tem valores da RH56F1 original:

- nomes `right_hand_thumb_1_joint` … `right_hand_little_2_joint`;
- razões thumb_3 = 1,2953 × thumb_2, thumb_4 = 0,8962 × thumb_3, `{index,middle,ring,little}_2` = 1,1545 × `_1` ([arm_ik_term.py:240-250](../dexengine/rl/tasks/mdp/actions/arm_ik_term.py#L240-L250));
- offset link7 → pulso de 0,0555 m ([residual_ik.py:84-87](../dexengine/rl/tasks/mdp/actions/residual_ik.py#L84-L87));
- índices `[6, 7, 10, 12, 14, 16]` das independentes ([clock.py:56](../dexengine/rl/tasks/mdp/trajectory/clock.py#L56)).

**Referência:** quando chegar o URDF, comparar os `<mimic multiplier>` com estas razões. Se baterem, é a mesma cinemática.

**Risco:** estes valores entram sempre que um campo chega `None`. Com a F1, um campo por ligar não dá erro, corre com os números antigos e parece certo. Precisa de um teste rápido (sem GPU) que confirme que, para a F1, nenhum destes defaults é usado.

## URDF da F1: `ardia-robotics` (verificado a 14 dez. 2026)

**Onde está.** Repositório da empresa `datamentors/ardia-robotics`, branch `dev`: `packages/description/inspire_rh56f1_{right,left}_description/urdf/RH56F1_{R,L}.urdf`. Entrou a 10 nov. 2026 com o PR #163 (adaptador de controlo da Inspire, Toni Fernandes). Exportado do SolidWorks. Meshes em STL, fora do git, no bucket S3 público da empresa (`scripts/fetch_assets.sh`). `package.xml`: MIT; as meshes vêm do CAD da Inspire, por isso não entram no nosso git. Manual da mão no mesmo repo: `docs/inspire-rh56f1/rh56f1-user-manual-{en,zh}.pdf` (a versão inglesa tem tabelas de registos mal traduzidas).

**Decisão (14 dez. 2026).** Não temos a mão física. A cinemática deste URDF (topologia, razões, geometria) é a referência, por ser o modelo que o adaptador da empresa usa com a mão real. Não vale para os valores de enchimento abaixo.

| Verificação | Resultado |
| --- | --- |
| Juntas | 12 revolute, 14 fixas; 6 com motor, 6 `<mimic>`. Bate com o manual ("Total number of joints 12, DOF 6"). O "18 juntas" de um retalhista está errado |
| `<mimic>` | `thumb_3` = 1,2953 × `thumb_2`; `thumb_4` = 1,1608479 × `thumb_2` (direto à `thumb_2`, já multiplicado); `{index,middle,ring,little}_2` = 1,1545 × `_1`. **Offset 0 em todas**: a F1 não precisa de `coupling_offsets` (só o URDF da RH56DFX tinha) |
| Esquerda vs direita | Espelho: dedos iguais ao 0,1 mm; ponta do polegar aberto difere ~4 mm |
| Carregamento no MuJoCo 3.4.0 | Compila: 12 juntas, 27 meshes, 0,708 kg, **0 restrições** (ignora `<mimic>`, como já se sabia) |
| Acoplamento imposto no MuJoCo | Com 6 `<equality><joint>` o MuJoCo segue as razões ao 0,001°. Com a rigidez por defeito (`solref` 0,02) a dependente fica até 6° fora da razão; o rig precisa de restrições rígidas |
| Colisões | Palma e bases dos dedos sobrepõem-se já com a mão aberta (excluir esses pares no rig). Os 4 dedos não se tocam entre si. Com todos os motores fechados ao mesmo tempo, o polegar entra até 16 mm no indicador e no médio: postura inválida, não erro do URDF |
| Zero e sentido | O adaptador faz ângulo = (`max_finger_angles` − registo) × 0,1°: 0 = mão aberta, cresce a fechar. Igual ao URDF |
| Massa | 0,708 kg (estimativa do CAD); o manual não a dá; as fichas dizem 620 g |

**Limites dos motores: ficam os do URDF.**

| Motor | Gama real (registos do adaptador = manual, Tab. 35) | URDF | Diferença |
| --- | --- | --- | --- |
| Dedos (`*_1`) | 1740 − 900 → 84,0° | 87,6° | +3,6° |
| Flexão do polegar (`thumb_2`) | 1350 − 1100 → 25,0° | 27,2° | +2,2° |
| Rotação do polegar (`thumb_1`) | 1800 − 600 → 120,0° | 120,0° | 0 |

O DexEngine tira os limites das juntas do URDF do fabricante tal como está; o HandSpec não tem um campo para os apertar, e o `vendor fetch` não edita ficheiros. A diferença não é só ~4 %: no `thumb_2` são 2,2/25 = 8,8 % da gama, e a IK corta pelos limites do URDF ([model.py:267-272](../dexengine/retarget/ik/model.py#L267-L272)), por isso a referência pode pedir ângulos acima da gama dos registos. A 15 dez. 2026 decidiu-se uma cópia corrigida para 84°/25°; **a 16 dez. 2026, por recomendação da equipa de robótica da empresa, voltou-se aos limites do URDF** (a gama dos registos está em unidades do atuador; o URDF vem da geometria do CAD). Com a mão fechada, a diferença mexe as pontas 2,1 mm (dedos) e 3,6 mm (polegar). Os limites entram no hash do rig: mudá-los depois obriga a regenerar tudo o que já tiver sido gerado com a F1.

**Polegar esquerdo: fica como desenhado (16 dez. 2026).** O URDF esquerdo é o espelho do direito na palma e nos 4 dedos (< 0,4 mm), mas não no polegar: a peça `thumb_2` está rodada 7,42° à volta do eixo da junta, e o `thumb_3`/`thumb_4` ficam 6,1 mm ao lado (a origem da junta `thumb_3` no referencial do `thumb_2` está rodada 7,42°). Por recomendação da equipa de robótica, fica como desenhado. Não mexe no mount nem no `palm_site_offset: [0,0,0]` (assentam na base). Se o `palm_site_offset` medido depois do passo 3 for ≠ 0, o teste de espelho do rig (1 mm) falha na mão esquerda por 4,85 mm e a mão esquerda precisa de um valor próprio.

**Valores de enchimento.** Esforço 1 e velocidade 2 em todas as juntas, e 0 a 3,14 rad nas dependentes. O adaptador não os lê (a mão real controla força e velocidade no seu firmware), por isso nunca precisaram de estar certos. No DexEngine o simulador usa-os: declarar `vendor_urdf_limit_placeholder: {finger_effort: 1, finger_velocity: 2}` no YAML da mão (como a DG-5F-S e a Wuji 2) e pôr em `finger_effort` e `finger_velocity` valores do manual (força de agarrar >10 N nos dedos e >15 N no polegar), com a fonte ao lado.

**Razões provisórias (decidido a 14 dez. 2026).** As razões dos `<mimic>` são uma aproximação linear de um mecanismo de barras e não foram medidas na mão real. Usam-se como estão, marcadas como provisórias no YAML da F1 e nos testes (os testes verificam que o código aplica a razão declarada, não que ela é a da mão). Um erro aqui não aparece no erro de retargeting (o IK ajusta-se ao modelo, certo ou errado); aparece só na passagem para o robô real. Sensibilidade: falange distal do indicador com 40 mm; um erro de 0,05 na razão desloca a ponta ~3 mm com o dedo fechado (84°).

A medição faz-a o Gonçalo quando estiver com a mão: comandar o indicador e o polegar em 5 posições (registos 1740…900 e 1350…1100), ler `ANGLE_ACT`, fotografar de lado e medir o ângulo da distal em relação à proximal (a mão não tem sensor nas juntas acopladas). Aceita-se a razão a ±0,05. **Prazo: antes de escalar para lá dos 64 clips** e antes do replay em open loop no Anvil, porque mudar a razão obriga a regenerar os dados da F1.

**Busca do URDF.** O `vendor fetch` trabalha com repositórios públicos (`kind: github` em `configs/robots/vendor/sources.yaml`); o `ardia-robotics` é privado. As meshes vêm do bucket público. Resolvido a 15 dez. 2026 sem mexer no `vendor`: [`scripts/anvil/stage_inspire_f1.sh`](../scripts/anvil/stage_inspire_f1.sh) copia de um clone local para `data/_stage/inspire_f1/` (fora do git), muda o nome dos URDF e verifica o sha256 (o conteúdo não é alterado). Instruções em [`scripts/anvil/README.md`](../scripts/anvil/README.md).

## Achados da revisão (14 dez. 2026)

**Os 6 bloqueios acima estão certos** (linhas confirmadas na `v0.6-anvil`), mais [helpers.py:61-64](../dexengine/core/hands/helpers.py#L61-L64) (`finger_velocity_vector`). Faltam estes:

| # | Onde | Problema | Silencioso? |
| --- | --- | --- | --- |
| N1 | [repair_cfg.py:187-199](../dexengine/retarget/f0/repair_cfg.py#L187-L199) (`HandCfg.expand`) | `NotImplementedError` para qualquer mão acoplada. O bloqueio 2 tem duas partes | Não |
| N2 | [self_pen.py:185,190-193](../dexengine/placement/collision/self_pen.py#L185-L193), [f0_pen.py:219](../dexengine/placement/gate/f0_pen.py#L219), [wrist_shift.py:377](../dexengine/placement/repair/wrist_shift.py#L377), por arrasto [cross_sets.py:156](../dexengine/placement/collision/cross_sets.py#L156) | As réguas de colisão só preenchem as 6 juntas; as dependentes ficam no neutro (falange esticada). `body_joints` trata-as como juntas do corpo | **Sim** |
| N3 | [arm_ik_term.py:229](../dexengine/rl/tasks/mdp/actions/arm_ik_term.py#L229) (`except Exception`), [arm_ik_kinematics.py:222](../dexengine/rl/tasks/mdp/actions/arm_ik_kinematics.py#L222) | Se os nomes acoplados não baterem com o USD, corre sem acoplamento. Os alvos das dependentes não têm efeito (Kp = Kd = 0). O comentário de `arm_ik_term.py:209` está errado | **Sim** |
| N4 | [robot.py:392](../dexengine/rl/tasks/scene/robot.py#L392) (grupo `*_mimic`) | Sem limites próprios: as dependentes herdam do URDF velocidade 2 rad/s e esforço 1. A dependente anda a 1,2953 × a fonte | Talvez (depende do PhysX) |
| N5 | [sites.py:67,96](../dexengine/robots/rig/sites.py#L67) | Teste de espelho com tolerância de 1 mm. Medido: origem do `thumb_4` a 4,85 mm, ponta do polegar a 4,12 mm. Um `palm_site_offset` ≠ 0 faz falhar o rig esquerdo. **21 dez. 2026 (Gonçalo):** o polegar diferente não muda o referencial da mão. O offset é dado no referencial da base (`palm_fk_body`), e a base, a palma e os 4 dedos são espelho a < 0,4 mm; os dedos partem desse referencial. Por isso um só valor, espelhado em Y, serve os dois lados (é o que o upstream faz). O que tem de mudar é o teste de espelho, que hoje inclui a ponta do polegar, e não o HandSpec. Atenção: na F1 o `palm_fk_body` é a raiz (`right_base_link`), por isso testar só esse corpo não prova nada (dá 0 por construção). O teste útil olha para o que está preso ao referencial (origens das juntas ligadas à base). Decidir na P.2 (`prompt-palm-site-offset.md`) | Não |
| N6 | `core/layout/registry.py` (`RETARGET_HAND_ASSETS`), `core/hand_looks.py`, `record/text/order.py:22`, `configs/rl/arm_plant_rby1.yaml:12`, `core/floating.py:40` | Tabelas por mão a editar, haja ou não acoplamento | — |
| N7 | [input_fp.py:32](../dexengine/retarget/input_fp.py#L32) (`SOLVE_VERSION`) | A alteração à IK tem de ser um no-op para as mãos sem acoplamento e não pode mexer no `SOLVE_VERSION`. As `<equality>` vão para os 3 ficheiros do rig (`right`, `left`, `bimanual`), porque a cena é `MjSpec.from_file(rig_file)` ([compose.py:153](../dexengine/retarget/scene/compose.py#L153)) | — |
| N8 | [torso_split.py:52](../dexengine/placement/collision/torso_split.py#L52) (`ARM_REACH`), [sim_collider.py:412](../dexengine/placement/collision/sim_collider.py#L412) (`digest`) | Um só alcance e uma só impressão digital do colisor por braço, para todas as mãos registadas. A F1 chega a 0,9355 m (XHand 0,9155): a verificação do alcance falha e a fase 2 desta branch para, para qualquer mão. Declarar 0,9355 m muda o tronco recortado de todas as mãos nesta branch (a XHand da fase 2 deixa de ser igual à da Camada 0). Decidir no passo 6. **20 dez. 2026:** o alcance é lido logo ao construir o contexto do braço ([core.py:123](../dexengine/placement/collision/core.py#L123) → `torso_split.build_torso`), por isso trava já o ***reachability map*** (passo 8 da camada base), não só a fase 2. A F1 entra na verificação porque não tem fonte `vendor` por definir ([sim_collider.py:391-409](../dexengine/placement/collision/sim_collider.py#L391-L409)): no nosso clone da Spark, com o URDF combinado da F1 construído, o *reachability map* da XHand também para | Não (falha com erro) |
| N9 | [tracking_base.py:134-142](../dexengine/rl/tasks/mdp/rewards/tracking_base.py#L134-L142), usado por `RewardFingerPose` e `RewardJointsVel` ([tracking_motion.py:40-102](../dexengine/rl/tasks/mdp/rewards/tracking_motion.py#L40-L102)) | No robô completo (`_fingers_only`) as colunas da referência são `arange(len(perm))`, ou seja, todas as juntas de `dataset_finger_joint_names` pela posição, e as atuais são só as independentes; o `min()` corta ao tamanho menor. Com as 12 juntas da F1 na referência, as 6 primeiras colunas (motores e dependentes misturados, ordem do PhysX) seriam comparadas com os 6 motores: dedos trocados, erro de dezenas de graus. Emparelhar pelo nome, como faz o resíduo ([residual_ik_process.py:131-146](../dexengine/rl/tasks/mdp/actions/residual_ik_process.py#L131-L146)). Visto no código a 17 dez. 2026, não corrido. Resolver no passo 7 | **Sim** |
| N10 | [outputs.py:14](../dexengine/retarget/ik/outputs.py#L14) (`PALM_VALID_M` = 5 cm) | Na fase 1 verdadeira com uma mão humana sintética do tamanho normal (17 dez. 2026), a palma da F1 fica a 50–59 mm do alvo em média (até 77 mm no punho e a pegar) e só 42–68 % dos frames ficam válidos; a XHand fica a 26–32 mm, com 100 %. Com a mão ×1,15 a F1 desce para 35 mm e 74 %. Não é acoplamento (código antigo e novo iguais). **Causa medida: as proporções, não o tamanho.** No rig, a F1 tem a palma comprida (sítio da palma → nó do médio 136 mm; mão sintética 93, XHand 114) e dedos curtos de 2 falanges (75 mm; humano 97). Com os motores no máximo as pontas ficam a 94–102 mm da palma (punho humano ~58 mm), e o polegar não se recolhe (148 mm). Com a palma presa ao alvo, o melhor ajuste das pontas fica a 50 mm no punho (polegar 79) e 34 mm a pegar (polegar 92); a XHand fica a 1,4 e 5 mm. A IK resolve isto mexendo a palma, porque as pontas puxam com mais força do que a palma ([model.py:27-30](../dexengine/retarget/ik/model.py#L27-L30)). O `palm_site_offset` só pode corrigir a parte constante, não a que muda com a pose. Por esclarecer: o rig mede 211,8 mm do fundo à ponta do médio e o manual 183,3 mm (medir a mão real). Fotos da mão real ao lado de uma caixa (21 dez. 2026, escala pelo Ø50 mm da flange; registo visual `logs-visuais/passo3-ik/palm-site/` da pasta da Academy): total ~196–208 mm, flange ~34 mm até ao parafuso onde a mão roda (rig 30,5), flange → base do dedo médio ~127–132 mm (rig 136). Batem com o rig dentro de ~5 % e favorecem-no sobre o manual (confiança média-baixa; a régua confirma). **Confirmado com dados reais (3.4, 17 dez., HOT3D P0001, 20 clips, na Spark):** a palma da F1 fica a 47/45 mm (média por clip, direita/esquerda; XHand 8/11 mm) e só **53 % dos frames de agarrar** ficam válidos (0–100 % por clip; XHand 100 %). Com mãos reais o erro é **quase constante** (patamar de 40–60 mm em todo o clip, com e sem contacto; fechar a mão acrescenta só 5–15 mm, não os ~35 mm da mão sintética) e a distribuição está centrada nos 50 mm do limite (mediana 49 mm), por isso poucos milímetros decidem a validade. A XHand tem o `palm_site_offset` calibrado; a F1 tem-no a 0. Inferência (média): a maior parte é o `palm_site_offset` por medir — confirmar com a direção do vetor do erro no referencial da palma antes de o fixar | Não (frames marcados inválidos) |
| N11 | [registry.py:225](../dexengine/core/layout/registry.py#L225) (`RETARGET_HAND_ASSETS`) | O rig construído no aarch64 (DGX Spark) tem outro hash: F1 `fd1b95…` (x86 `2587202f…`), XHand `c33ece…` (x86 `b85025…`). Verificado na F1: só o `right.xml` muda, em 2 linhas — o x86 escreve `quat="1 0 0 0"` (a identidade, o valor por omissão) nas duas peças `right_plam_1` e o aarch64 omite-o; mesma geometria. O hash da Spark só está registado na branch de corrida `f1-spark-run` (como o Afonso fez para a XHand na `spark_run`); a `f1-coupled-hand` fica com o do x86. Na `f1-spark-run`, no x86, os testes de hash da F1 e da XHand falham, e na Spark passam | Não (falha com erro) |
| N12 | branch `spark_run` do Afonso (`cc42194`, `31303a2`, `74e24af`) | Alterações para correr na Spark, revistas para a fase 1: tirar `capture_raw` (`profiles.py`, `plane.py`) e declarar o `pycollada` (`pyproject.toml`) — certas; `segment/build.py` (ficheiros de contacto só resolvidos quando se movem) — parece certa; `DEXENGINE_BLAS_PIN_SKIP=1` (`blas_pin.py`) — aceitável, mas os resultados da Spark deixam de ser iguais byte a byte aos do x86; hash da XHand (N11) — explicado; `scene_blocks` da XHand regravados a partir de uma corrida dele (deslizes `limited="false"` ±10, sem `quat="1 0 0 0"`) — **por verificar antes da fase 2**, porque são lidos na colocação. As do RL e do `cluster/` não foram revistas | Talvez (scene_blocks) |
| N13 | [wrist_shift.py:366-384](../dexengine/placement/repair/wrist_shift.py#L366-L384) (`scene_finger_ranges`), [wrist_desk_model.py:286-288](../dexengine/placement/repair/wrist_desk_model.py#L286-L288), [wrist_desk_kin.py:179-181](../dexengine/placement/repair/wrist_desk_kin.py#L179-L181) | Visto a 20 dez. 2026 no código, não corrido. **O passo 2e da camada base** (*hand tilt near the table*, paper B.1: inclinar a mão quando a base dela entra na mesa) parte com a F1, antes da f0. `scene_finger_ranges` devolve os limites só dos 6 motores, mas `wrist_desk_model.Hand` pede o limite de cada uma das 12 colunas de dedos → `KeyError` na primeira acoplada. O mesmo passo constrói os cascos da mão com `hand_surface.hand_tree` (bloqueio 4). Aplica-se a todas as cenas de mesa; o HOT3D é de mesa (omissão de [frames.py:99-118](../dexengine/placement/coords/frames.py#L99-L118)) | Não (falha com erro) |
| N14 | [gate/core.py:154](../dexengine/placement/gate/core.py#L154) (`finger_range_reason`) | A verificação de gama dos dedos do `gate` (só no código; o paper não a nomeia) lê a mesma `scene_finger_ranges`, por isso só verifica os 6 motores. Inofensivo enquanto a acoplada = razão × motor e a gama dela for larga (enchimento 0–3,14 rad); se `scene_finger_ranges` passar a dar as 12 (N13), o `gate` passa a vê-las sem mais nada | Sim (inofensivo) |

Mais factos que contam:

- **Dependência invertida na ordem antiga:** a reparação f0 morre sem URDF combinado ([repair_cfg.py:171](../dexengine/retarget/f0/repair_cfg.py#L171)), e a colocação também o lê. O `merge.py rby1+inspire_f1` vem logo a seguir ao rig e à IK, não no fim.
- **Não há suite de testes do upstream** (apagada na v0.4, `038fbb9`). O teste de regressão das mãos atuais é refazer os 4 rigs e comparar com `RETARGET_HAND_ASSETS` (precisa do `vendor fetch`, não de GPU). `arm_ik.py` e `arm_ik_term.py` importam o `isaaclab` no topo, por isso só se testam no ambiente Isaac.
- **A IK corre com contactos desligados** ([model.py:174](../dexengine/retarget/ik/model.py#L174)). Excluir os pares palma/base dos dedos serve para a reparação f0 e para os testes de penetração. **Não** excluir os pares polegar–dedos.
- **O `mimic.py` já não cria a `PhysxMimicJointAPI`** ([mimic.py:1-5](../dexengine/robots/usd/mimic.py#L1-L5)): o acoplamento no Isaac depende só do importador. O `merge.py` copia as juntas inteiras, por isso os `<mimic>` chegam ao URDF combinado.
- **As plantas ligam-se sozinhas** quando existem os ficheiros ([sysid_default.py:36-42](../dexengine/rl/launch/sysid_default.py#L36-L42)). A F1 treina com as suas: `configs/rl/finger_plant_inspire_f1.yaml` pela mesma regra da XHand e `inspire_f1` em `identified_with_hand` de `arm_plant_rby1.yaml`.
- **`ARM_REACH`** ([torso_split.py:52](../dexengine/placement/collision/torso_split.py#L52)) é o maior alcance entre as mãos registadas. Confirmar que a F1 não o ultrapassa, senão muda a Camada 0.

## A fase 2 com a F1, passo a passo (estudo 5.0, 20 dez. 2026)

Visto no código, sem correr nada. Substitui a ideia antiga de que a F1 só precisava de mexer no *initial-pose repair* e no *scene placement*: ela parte já num passo da camada base (N13), e o *initial-pose repair* precisa de GPU. Fontes: o paper (Sec. 3.3 e apêndice B), [`docs/pipeline.md`](../docs/pipeline.md) ("Per-hand base-layer steps" e "Stage 2") e a tabela dos passos [`dexengine/data/stage1/table.py`](../dexengine/data/stage1/table.py).

**Nomes.** Usam-se os do paper. Onde o código usa outro nome, fica entre parênteses, para se encontrarem os ficheiros. Onde o paper não dá nome, usa-se o do código.

**O que a fase 2 faz** (paper Sec. 3.3, *Kinematic reference generation*; no código, *stage 2: IK grounding*). A fase 1 (*hand retargeting*) dá uma mão flutuante que segue a mão humana. A fase 2 transforma-a na *kinematic reference* do robô inteiro, braços incluídos:

1. ***Scene placement*** (B.2): a colocação ξ = (x, y, z, ψ) das mãos e objetos da demonstração em relação à base do robô. Cada ponto de uma grelha de ξ é um candidato do clip.
2. ***Screening*** (B.3): uma leitura rápida do ***reachability map*** (no código, *reach map* ou *IK pool*), feito uma vez por mão e braço. Um frame está coberto se o mapa tiver uma solução de IK guardada perto do alvo do pulso, com o braço e a mão acima da mesa. Um candidato sobrevive se ≥ 80 % dos frames estiverem cobertos para cada braço ativo. ***Candidate order*** (B.4): a ordem em que os sobreviventes são testados.
3. ***Coarse path*** (B.5): programação dinâmica sobre as soluções guardadas em frames esparsos, para escolher um ramo da IK sem saltos, interpolado para todos os frames.
4. ***Arm IK*** (B.6): IK frame a frame a partir do *coarse path* e de 31 arranques aleatórios. Um *run* passa se ficar a < 3 cm dos alvos do pulso em 99 % dos frames, sem saltos nem penetração. O primeiro sobrevivente que passa é a ***adopted placement***. (No código, os passos 1–4 são o *placement judge*, `dexengine/placement/judge/`.)
5. ***Adjustments after the arm IK*** (B.7): ***arm refinement*** e ***hand separation***. A *hand separation* trata penetrações > 2 mm entre as duas mãos, entre uma mão e o objeto da outra, e entre uma mão e o tronco: os dedos abrem até 12° e o pulso desloca-se até 30 mm. (No código estão no *bake*, `dexengine/placement/bake/`; a *hand separation* é a *cross repair*, `placement/repair/cross_repair.py`.)
6. ***Retiming*** (B.8): estica cada intervalo entre frames até a junta mais rápida (braços e dedos) ficar abaixo do seu limite de velocidade, com margem 1,15. O clip reajustado no tempo é a *kinematic reference*.
7. Só no código, sem nome no paper: o `gate` (`dexengine/placement/gate/`), que volta a medir a trajetória final (velocidade das juntas face ao limite, erro do pulso nos frames de agarrar, gama dos dedos); e o `status ledger`, que dá a cada clip um estado final. Só os `ADOPTED` seguem para a fase 3 (*physics correction with residual RL*, Sec. 3.4).

Dois passos que o paper põe em *hand retargeting and initial pose* (B.1) correm no código na camada base, antes da fase 2: ***hand tilt near the table*** (passo 2e, `wrist_desk_stage.py`, regra `WRIST_SLACK`) e o ***initial-pose repair*** (passo 7, no código *f0 shadow*, `dexengine/retarget/f0/`).

O `retarget_prior.yaml` da F1 (prior desligado) é da fase 1 e está feito desde o passo 1.5.

**A cadeia para a F1 no HOT3D, por ordem:**

| # | Passo | Comando | Corre em | Com a F1 hoje |
| --- | --- | --- | --- | --- |
| a | Admitir a fase 1 | `python -m dexengine.retarget.admit hot3d --hand inspire_f1` | CPU | A saída da 3.4 está em `_stage` na Spark, ainda não admitida |
| b | Camada base 2, 2d, 3, 4, 4b, 5, 2f, 5b, 6 (*alignment*, *clip division*, *clip filtering* da Sec. 3.2 e caches) | `DEXENGINE_HAND=inspire_f1 python dexengine/data/stages.py --status --datasets hot3d` (+ `--emit-run`) | CPU (ambiente de retargeting) | Leem a largura da mão na árvore (18 colunas); devem passar. O passo 4 precisa dos USD dos objetos (feitos pelo Isaac); se o Afonso os fez em `hot3d/assets`, servem |
| c | Camada base **2e**, *hand tilt near the table* (B.1) | idem | CPU | **Parte** (N13 + bloqueio 4) |
| d | *Clip division* dos clips longos (Sec. 3.2; no código *split*) | `python -m dexengine.data.stage1.split_apply inspire_f1` | CPU | Precisa do registo `data/hot3d/INTAKE/units/*.json` da mão de referência; a nossa raiz da Spark não o tem. Decidido a 20 dez.: copiar o do Afonso (mesmos cortes que a XHand) |
| e | Camada base **7**, *initial-pose repair* (B.1; no código *f0 shadow*) | idem (`--emit-run 7`) | **GPU** (`warp`; [prejudge.py:40](../dexengine/retarget/f0/prejudge.py#L40): não há motor de CPU) | **Parte** (bloqueio 2, N1) |
| f | **8** *reachability map* (B.3) | `bash scripts/build_reach_map.sh rby1 inspire_f1 <GPU>` | GPU + Isaac | **Para** no N8 |
| g | 8b modelos de uma mão (`uni_layout`) | `python dexengine/placement/uni_layout.py --extract-for inspire_f1` | — | Só para clips `right`/`left`; os do HOT3D que usamos são bimanuais |
| h | Lista de candidatos (*clip filtering*, Sec. 3.2) | `DEXENGINE_HAND=inspire_f1 python dexengine/data/candidates.py --dataset hot3d --emb bimanual --out <lista>` | CPU | Lê a marca de candidato do passo 4b |
| i | **9** fase 2: *scene placement*, *screening*, *coarse path*, *arm IK*, *adjustments after the arm IK*, *retiming*, `gate` | `bash scripts/stage2_ground.sh --arm rby1 --hand inspire_f1 --dataset hot3d --emb bimanual --clips <lista> --gpu <n> --tag G1a_hot3d_01` | GPU + Isaac | **Parte**: bloqueio 3 (*hand separation*), bloqueio 4 (verificação de colisão com o tronco, `torso_guard`, usada no *screening*, *arm IK*, *retiming* e `gate`), N2, `finger_velocity_vector` (12 valores, lido no *retiming*), N8; N12 (`scene_blocks` da XHand) por verificar |

**O que a nossa raiz da Spark ainda não tem** (`~/phase3_groupA/f1-root`): a saída da fase 1 admitida; o registo da *clip division*; possivelmente os USD dos objetos; e um contentor com GPU (o `f1-dexengine` não tem). A GPU é precisa a partir do passo 7 e está muitas vezes com o RL do Afonso: combinar antes.

**Critério para dar a fase 2 por validada** (antes de qualquer RL): critério 2 (réguas de colisão com as 12 juntas); as 4 mãos do upstream iguais (hashes dos rigs e o que der byte a byte); a fase 2 da F1 corre em alguns clips na Spark e dá árvores `ADOPTED`; a XHand corre também nesta branch (por causa do N8) para a comparação; registo visual com o RB-Y1 inteiro a mexer.

## Critérios da Camada 1

A Camada 0 é o upstream tal como veio (v0.6); a Camada 1 é esta branch. As nossas alterações têm de ser um no-op para as 4 mãos do upstream.

**Correção (todos têm de passar):**

1. NPZ da stage 1: |dependente − razão × fonte| < 0,5° em todos os frames das 12 juntas acopladas (6 por lado).
2. Réguas de colisão da colocação (`self_pen`, `f0_pen`, `cross_sets`) usam as 12 juntas, não as 6.
3. USD: `PhysxMimicJointAPI` nas 12 dependentes. No Isaac, ao comandar a fonte, a dependente segue a razão a < 1° e não bate no limite de velocidade.
4. Para a F1, nenhum valor por defeito da RH56F1 antiga é usado ([arm_ik_term.py:207-251](../dexengine/rl/tasks/mdp/actions/arm_ik_term.py#L207-L251), [clock.py:56](../dexengine/rl/tasks/mdp/trajectory/clock.py#L56)).
5. XHand na nossa branch = XHand na Camada 0: hashes dos rigs das 4 mãos iguais a `RETARGET_HAND_ASSETS` e uma amostra da stage 1 da XHand igual byte a byte.

**Rendimento e custo** (os mesmos 64 clips, ≥2 seeds, contra a XHand da Camada 0):

| Medida | Passa | Passa com investigação | Para e reporta |
| --- | --- | --- | --- |
| Clips aceites no fim (fim a fim), F1 / XHand | ≥ 0,5 | 0,3 a 0,5 | < 0,3 |
| GPU-min por clip aceite, F1 / XHand | ≤ 2 | 2 a 3 | > 3 |

Os rácios por etapa só servem de diagnóstico. Na zona "investigação", a comparação 2×2 — (RB-Y1, flutuante) × (XHand, F1), cada mão com as suas plantas — diz se a perda vem da mão ou do braço. O limiar é generoso de propósito: no paper (Tab. S4, v0.1) as 4 mãos de 20 a 22 juntas acabam a menos de ~6 % umas das outras, e a F1 tem 3,5× menos DoF. Com 64 clips (~26 aceites para a XHand) o rácio tem incerteza de ±0,2: só se detetam falhas grosseiras. Juízo de valor, confiança baixa-média, ancorado em números da v0.1.

## Ordem de implementação (revista a 14 dez. 2026; passos 3 a 9 revistos a 21 dez. 2026)

Substitui a ordem de 14 dez. 2026 desta secção (que punha o URDF combinado no passo 7, depois da reparação f0 que precisa dele). A 21 dez. 2026 os passos 5 e 6 foram reorganizados pelo estudo da cadeia (secção "A fase 2 com a F1"): o passo 2e da camada base parte antes da f0 (N13), por isso o bloqueio 4 sobe para o passo 5. Ordem decidida pelo Gonçalo: fechar o passo 3 (`palm_site`), depois a fase 2 inteira validada, e só depois o RL. Branch `f1-coupled-hand`, a partir de `v0.6-anvil`. Um passo de cada vez; cada um fecha com as suas verificações antes do seguinte, e cada passo é um commit. Como correr cada passo: [`scripts/anvil/README.md`](../scripts/anvil/README.md).

| # | Passo | Ficheiros principais | Feito quando | Estado |
| --- | --- | --- | --- | --- |
| 0 | Ambiente de retargeting (`.venv`, `pip install -e ".[retarget]"` + `pytest ruff`, chumpy primeiro). `vendor fetch` das 4 mãos. Teste de regressão: refazer os 4 rigs e comparar hashes | — | Os 4 hashes batem | Feito |
| 1 | **Trazer a F1 para o repo:** URDF e meshes copiados para `data/_stage/inspire_f1/` tal como a empresa os exporta. Campo `finger_joint_order_right` no HandSpec e validação, `[]` nos 4 YAML. `inspire_f1.yaml`, mount `rby1+inspire_f1.yaml` (`provisional`), `retarget_prior.yaml` | `scripts/anvil/`, `core/hands/spec.py`, `configs/robots/hands/*.yaml`, `configs/robots/mounts/` | O loader carrega 5 mãos; `paths --what combo-ids` mostra `rby1_inspire_f1`; `hand_rig.py inspire_f1 --dry-run` para no bloqueio 1 | Feito (16 dez.) |
| 2 | Rig (bloqueio 1): atuadores nas 6 juntas, `<equality>` rígidas nas 6 dependentes (em `right.xml` e `left.xml`; o `bimanual.xml` inclui-os), `palm_site_offset` 0 até medir depois do passo 3. Registar o hash. (As exclusões palma/base passaram para os passos 5–6: o rig não tem contactos.) | `robots/hand_rig.py`, `core/layout/registry.py`, `tests/robots/` | `hand_rig.py` passa; os 4 hashes antigos não mudam; teste: dependente = razão × fonte | Feito (17 dez.) |
| 3 | (depois do 4) IK: repor a razão depois do `project()`, no-op para as outras mãos e sem mexer no `SOLVE_VERSION` (N7). Stage 1 em poucos clips (CPU) | `retarget/ik/model.py` | Critério de correção 1 nesses clips; stage 1 da XHand igual | Feito (17 dez.): 3.1–3.3 (correção, testes, fase 1 com mão sintética: critério 1 0,0001°, XHand igual byte a byte) e 3.4 na Spark com o HOT3D (20 clips, critério 1 0,000°). **Em curso (21 dez.): o `palm_site_offset` (N10)**, método e resultados em [`palm-site-offset.md`](palm-site-offset.md); etapas P.1–P.5 de `prompt-palm-site-offset.md` (pasta da Academy): P.1 medir com `scripts/anvil/measure_palm_site.py` (validar o método na XHand); P.2 teste de espelho do rig só no referencial da mão (N5: um valor espelhado serve os dois lados); P.3 aplicar, novos hashes do rig (x86 aqui, aarch64 na `f1-spark-run`); P.4 refazer a 3.4 na Spark e comparar os frames válidos (53 % antes); P.5 registo visual e docs |
| 4 | (antes do 3: não precisa de dados) URDF combinado `merge.py rby1+inspire_f1` e inspeção no MuJoCo, lado a lado com RB-Y1 + XHand; confirmar o mount e o `ARM_REACH` | (nenhum código) | Imagens guardadas; `<mimic>` presentes | Feito (17 dez.): mesma orientação da XHand · 12 `<mimic>` · alcance 0,9355 m > 0,9155 m (N8) |
| 5 | Camada base com a F1. 5.0 estudo da cadeia (feito a 20 dez., sem código). 5.1 limites e cascos dos dedos com as 12 juntas: `scene_finger_ranges` (N13, também resolve o N14) e `hand_tree` a aceitar as acopladas (bloqueio 4). 5.2 *initial-pose repair* (f0): `QPOS_LAYOUT` derivado do campo novo e `HandCfg.expand` (bloqueio 2, N1). Testes rápidos sem dados em cada etapa | `placement/repair/wrist_shift.py`, `placement/collision/hand_surface.py`, `retarget/f0/repair_cfg.py` | Passos 2–7 da camada base correm com a F1 nos clips de teste (o 7 precisa de GPU); as 4 mãos iguais | 5.0 feito |
| 6 | Fase 2 (*scene placement*, *screening*, *coarse path*, *arm IK*, *adjustments after the arm IK*, *retiming*, `gate`). 6.0 documentação da fase 2 atualizada (esta revisão). 6.1 `finger_velocity_vector` com 12 valores (velocidade da acoplada = razão × a do motor). 6.2 `hand_layout` (bloqueio 3). 6.3 réguas de colisão com as 12 juntas (N2: `self_pen`, `f0_pen`, `wrist_shift`, `cross_sets`). 6.4 `ARM_REACH` (N8; recomendado 0,9355 m). 6.5 verificar os `scene_blocks` da XHand do Afonso (N12). 6.y na Spark: registo da *clip division* (copiado do Afonso), admitir a F1, camada base, *reachability map*, fase 2 em poucos clips, XHand também nesta branch | `core/hands/helpers.py`, `placement/collision/*`, `placement/gate/f0_pen.py`, `placement/repair/wrist_shift.py`, `placement/collision/torso_split.py` | Critério de correção 2; árvores `ADOPTED` da F1 na Spark; registo visual com o RB-Y1 inteiro | 6.0 feito |
| 7 | RL, configuração (só depois da fase 2 validada). 7.0 estudo da cadeia da fase 3 como o 5.0 (o que lê, onde a F1 falha, onde corre). Depois: bloqueio 5, caminho silencioso N3, colunas da recompensa N9, `finger_plant_inspire_f1.yaml`, `identified_with_hand`, `rl_recipe` | `rl/tasks/cfg/arm_ik.py`, `rl/tasks/mdp/actions/arm_ik_term.py`, `configs/rl/*` | Critério de correção 4 (no ambiente Isaac; precisa do USD do passo 8) | |
| 8 | USD e acoplamento no Isaac (bloqueio 6, N4). Onde corre (Spark ou workstation) a decidir no 7.0 | `scripts/build_robot_usd.py` | Critério de correção 3 | |
| 9 | 64 clips, Camada 0 contra Camada 1, critérios acima; depois a F1 flutuante (`core/floating.py:40`, bake do USD flutuante) | — | Tabela de resultados | |

Fica para a Camada 2 / stage 4: `HandLook` (`core/hand_looks.py`), `SOURCE_HANDS` (`record/text/order.py:22`).

Ferramentas de visualização e as verificações deste estudo: `~/Work/Datamentors/f1-mujoco/` (fora do git).

## URDF candidato visto a 11 dez. 2026: `rh56dfx_description`

[ookkshirsagar/rh56dfx_description](https://github.com/ookkshirsagar/rh56dfx_description) (1 commit, não oficial) descreve a **RH56DFX**, não a F1. A topologia é a mesma: 6 motores, 12 juntas de dedos, 6 `<mimic>`. Os números são outros:

| Junta acoplada | Restos da RH56F1 no código | Este URDF |
| --- | --- | --- |
| `thumb_3` | 1,2953 × `thumb_2` | 1,1425 × `thumb_2` |
| `thumb_4` | 0,8962 × `thumb_3` | 0,7508 × `thumb_3` |
| `{index,middle,ring,little}_2` | 1,1545 × `_1` | 1,1169 × `_1` **− 0,15 rad** |

- **Offset ≠ 0.** O HandSpec só tem razões (`coupling_ratios`), sem offset. Com este URDF, a opção A precisa também de `coupling_offsets`, ou de aceitar o erro.
- Tem 2 juntas de pulso a mais (`wrist_yaw_joint`, `hand_base_joint`), que têm de ser fixadas no rig.
- Esforço 10 e velocidade 2 iguais em todas as juntas (valores de preenchimento). Massa total 0,349 kg.
- Meshes em STL (servem na Spark). O código é MIT, mas o README diz que as meshes derivam do CAD da Inspire e "remain subject to Inspire Robotics' terms of use": não as pôr no git; buscá-las pelo mecanismo `vendor`.

Já não é preciso para a F1 (o URDF interno chegou); pode servir para testar `coupling_offsets` se um dia houver uma mão com offset. Não serve como modelo da F1.

## Documentação desatualizada encontrada

- [docs/hands.md](../docs/hands.md) diz que registar uma mão não exige código. Isso vale para mãos totalmente atuadas.
- O passo 7 de `hands.md` e a nota 2.1 do quadro mandam correr `tests/core/test_registries.py`. O ficheiro foi apagado na v0.4 (`038fbb9`).