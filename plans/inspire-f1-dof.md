# Inspire F1: como os DoF atravessam o pipeline

Estado a 11 dez. 2026 · Camada 1 do [PLAN.md](../PLAN.md) · branch `v0.6-anvil`

A F1 tem **6 motores e 12 juntas**: 4 dedos com 1 motor e 2 juntas cada, e o polegar com 2 motores e 4 juntas. As 4 mãos suportadas têm 20 a 22 juntas, todas atuadas (Sharpa Wave 22, XHand Pro 21, Wuji 2 20, DG-5F-S 20, pelos ficheiros em `configs/robots/hands/`). Não há uma "conversão" de DoF a escrever. O retargeting segue as **pontas dos dedos**, não ângulos de junta, e o código já tem uma representação para mãos acopladas. Faltam ligar 5 sítios que hoje recusam uma mão acoplada, e confirmar 1 que pode falhar em silêncio.

## Os três números da F1

| Número | Valor na F1 | Onde o código o usa | Campo do HandSpec |
| --- | --- | --- | --- |
| Motores (DoF atuados) | 6 | Ação da política, observação dos dedos, ganhos e limites de esforço | `finger_joint_names_right` (`n_fingers`) |
| Juntas | 12 | Rig de retargeting, qpos do NPZ (`hand_qpos_dim` = 6 + 12 = 18), articulação no Isaac, gravação | Por criar: lista das 12 juntas por ordem do URDF |
| Pontas de dedo | 5 | Alvos do retargeting e recompensas de contacto | `tip_body_names_right` |

Nas mãos atuais, motores = juntas, por isso o código assume em vários sítios que `hand_qpos_dim = 6 + n_fingers`. Na F1 dá 18 ≠ 12, e é aí que as coisas partem.

## As juntas da F1: quais têm motor e quais são acopladas

Valores da RH56F1 antiga que ficaram no código ([arm_ik_term.py:207-251](../dexengine/rl/tasks/mdp/actions/arm_ik_term.py#L207-L251), [clock.py:56](../dexengine/rl/tasks/mdp/trajectory/clock.py#L56)). Confirmar no URDF novo.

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

Ordenado pelo pipeline. Os 5 primeiros recusam com erro, de propósito, porque a ordem mista das 12 juntas não está declarada em lado nenhum. O 6.º pode falhar em silêncio.

| # | Fase · etapa | Onde | O que acontece com a F1 | Correção |
| --- | --- | --- | --- | --- |
| 1 | 2.1 rig de retargeting | [hand_rig.py:276-282](../dexengine/robots/hand_rig.py#L276-L282) | Exige juntas do MJCF = `finger_joint_names_right`: 12 ≠ 6 → `ValueError` | Comparar com a lista das 12; atuadores só nas 6; restrições `<equality><joint>` nas 6 dependentes |
| 2 | 2.1 reparação f0 | [repair_cfg.py:24](../dexengine/retarget/f0/repair_cfg.py#L24), [:127](../dexengine/retarget/f0/repair_cfg.py#L127) | `QPOS_LAYOUT` vazio → `SystemExit` | Derivar o layout do HandSpec (ou uma linha no dicionário) |
| 3 | 2.5 ajustes depois da IK | [hand_layout.py:50-56](../dexengine/placement/collision/hand_layout.py#L50-L56) | Exige `H − n_fingers = 6`: 18 − 6 = 12 → `ValueError` | Usar a lista das 12; abrir um dedo acoplado move as duas juntas |
| 4 | 2.4 e 2.6 guarda do torso | [hand_surface.py:110-129](../dexengine/placement/collision/hand_surface.py#L110-L129), [:184](../dexengine/placement/collision/hand_surface.py#L184) | Morre numa junta `mimic` do URDF e exige `H − n = 6` | Usar a lista das 12 e aceitar `mimic` que esteja nela |
| 5 | 3.3 e 3.4 trajectory manager | [arm_ik.py:293](../dexengine/rl/tasks/cfg/arm_ik.py#L293) | `NotImplementedError` | Passar `dataset_finger_joint_names` e `dataset_coupled_finger_names` a partir do HandSpec |
| 6 | 3.6 e 3.7 juntas dependentes no Isaac | [constants.py:29-32](../dexengine/rl/tasks/cfg/constants.py#L29-L32), [urdf_converter.yaml](../configs/robots/urdf_converter.yaml) | O atuador das dependentes tem Kp = Kd = 0: o acoplamento depende da `PhysxMimicJointAPI` que o importador do Isaac cria. Se não a criar, as falanges ficam soltas, sem erro | Verificar no USD gerado; se faltar, repor o passo de `mimic.py` |

Mais um ponto que segue o mesmo padrão: `finger_velocity_vector` ([helpers.py:61-64](../dexengine/core/hands/helpers.py#L61-L64)) dá uma velocidade por junta independente (6), mas o retiming e o guarda do torso aplicam-na às colunas de dedos do qpos (12). Tem de passar a dar as 12; a velocidade de uma dependente é razão × a velocidade da que a move.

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

**Custo de manutenção.** O campo novo obriga a declará-lo nos 4 YAML existentes, porque o loader recusa uma chave em falta. A alternativa é um default (vazio = igual a `finger_joint_names_right`), que toca no loader. Qualquer das duas é uma edição pequena e localizada.

## Restos da F1 antiga: referência e risco

O código ainda tem valores da RH56F1 original:

- nomes `right_hand_thumb_1_joint` … `right_hand_little_2_joint`;
- razões thumb_3 = 1,2953 × thumb_2, thumb_4 = 0,8962 × thumb_3, `{index,middle,ring,little}_2` = 1,1545 × `_1` ([arm_ik_term.py:240-250](../dexengine/rl/tasks/mdp/actions/arm_ik_term.py#L240-L250));
- offset link7 → pulso de 0,0555 m ([residual_ik.py:84-87](../dexengine/rl/tasks/mdp/actions/residual_ik.py#L84-L87));
- índices `[6, 7, 10, 12, 14, 16]` das independentes ([clock.py:56](../dexengine/rl/tasks/mdp/trajectory/clock.py#L56)).

**Referência:** quando chegar o URDF, comparar os `<mimic multiplier>` com estas razões. Se baterem, é a mesma cinemática.

**Risco:** estes valores entram sempre que um campo chega `None`. Com a F1, um campo por ligar não dá erro, corre com os números antigos e parece certo. Precisa de um teste rápido (sem GPU) que confirme que, para a F1, nenhum destes defaults é usado.

## Quando chegar o URDF e as meshes

1. Contar as juntas e ler cada `<mimic>`: junta dependente, junta que a move, `multiplier`, `offset`. Comparar com as razões antigas.
2. Ver os nomes das juntas e dos links: têm prefixo `right_`/`left_`? Há URDF esquerdo?
3. Formato das meshes: na Spark o Isaac Sim 5.1 não importa OBJ (PLAN.md, secção Máquinas).
4. Escrever `configs/robots/hands/inspire_f1.yaml` e o mount `rby1+inspire_f1.yaml` (`provisional: true`).
5. `stages.py --register --dry-run` e `hand_rig.py --dry-run`: devem parar no bloqueio 1, o que confirma o diagnóstico.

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

Serve para desenvolver e testar a opção A enquanto não há URDF da F1. Não serve como modelo da F1.

## Documentação desatualizada encontrada

- [docs/hands.md](../docs/hands.md) diz que registar uma mão não exige código. Isso vale para mãos totalmente atuadas.
- O passo 7 de `hands.md` e a nota 2.1 do quadro mandam correr `tests/core/test_registries.py`. O ficheiro foi apagado na v0.4 (`038fbb9`).
- O [PLAN.md](../PLAN.md) dá 12 DoF à XHand ("valor da XHand-1"). A XHand Pro do repo tem 21 juntas, todas atuadas (`configs/robots/hands/xhand_pro.yaml`).
