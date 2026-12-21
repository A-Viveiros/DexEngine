# Correr o pipeline com a Inspire F1

Guia para pôr o DexEngine a correr com a mão **Inspire RH56F1 (F1)** montada no RB-Y1, desde uma máquina limpa.
Vai sendo atualizado a cada etapa da integração (branch `f1-coupled-hand`, a partir de `v0.6-anvil`).
O plano completo está em [`plans/inspire-f1-dof.md`](../../plans/inspire-f1-dof.md).

## Estado

| Passo | O quê | Estado |
| --- | --- | --- |
| 0 | Ambiente de retargeting e verificação das 4 mãos do upstream | Feito |
| 1.1 | Ficheiros da F1 em `data/_stage/inspire_f1/`, tal como a empresa os exporta | Feito |
| 1.2 | Campo `finger_joint_order_right` na ficha das mãos (`HandSpec`), com testes | Feito |
| 1.3–1.5 | A F1 registada no DexEngine (ficha da mão, mount, prior) | Feito |
| 2 | Rig da F1: atuadores só nos 6 motores, as 6 acopladas presas ao motor, testes, hash registado | Feito |
| 4 | RB-Y1 + F1 inteiro, lado a lado com RB-Y1 + XHand (feito antes do 3: não precisa de dados) | Feito |
| 3 | IK: a razão das acopladas reposta depois do corte pelos limites; fase 1 em clips | Fase 1 validada nos 20 clips HOT3D com o ponto novo. P.5.1–P.5.3 feitas, falta o registo no ClickUp |
| 5 | Camada base com a F1 (5.0 estudo feito; 5.1 limites e cascos dos dedos, N13; 5.2 *initial-pose repair*, f0) | 5.0 feito |
| 6 | Fase 2: *scene placement*, *screening*, *coarse path*, *arm IK*, *adjustments after the arm IK*, *retiming*, `gate`; corrida na Spark | 6.0 (documentação) feito |
| 7–9 | RL, USD, comparação com a XHand (só depois da fase 2 validada) | Por fazer |

O DexEngine já constrói o rig da F1 e o URDF combinado RB-Y1 + F1, e a fase 1 (IK) já corre com a F1 sem quebrar o
acoplamento, também em clips verdadeiros do HOT3D (3.4, na DGX Spark). O próximo passo técnico é o *hand tilt near the table*
(5.1), antes do *initial-pose repair* (5.2).

## A F1 em resumo

A F1 tem **12 articulações e 6 motores**. Cada dedo tem um motor na base (`*_1`) e uma articulação acoplada (`*_2`)
que roda 1,1545 vezes o motor. O polegar tem dois motores (`thumb_1` roda, `thumb_2` dobra) e duas acopladas
(`thumb_3` = 1,2953 × `thumb_2`, `thumb_4` = 1,1608 × `thumb_2`). As 4 mãos do upstream não têm acopladas, por isso o
código precisa de alterações para a aceitar.

## Pré-requisitos

- Linux, Python 3.12, git.
- Acesso ao repositório privado da empresa `datamentors/ardia-robotics` (branch `dev`). É de lá que vêm o URDF e as
  formas 3D da F1. **Nada disso entra neste repositório**: o fork é público e as formas 3D vêm do CAD da Inspire.

## Passo 0: ambiente e ficheiros das mãos do upstream

No checkout do DexEngine. Se o shell tiver o ROS carregado, o `PYTHONPATH` dele contamina a venv: corre tudo com o
`PYTHONPATH` vazio.

```bash
unset PYTHONPATH
python3 -m venv .venv
.venv/bin/pip install setuptools
.venv/bin/pip install --no-build-isolation "chumpy @ git+https://github.com/mattloper/chumpy.git@580566eafc9ac68b2614b64d6f7aaa84eebb70da"
.venv/bin/pip install -e ".[retarget]"
.venv/bin/pip install pytest ruff    # o pyproject não tem extra de testes (o upstream apagou-os na v0.4)

# robô e mãos do upstream (descarregados dos repositórios públicos dos fabricantes, com sha256)
.venv/bin/python -m dexengine.robots.vendor fetch --data-root "$PWD" --only rby1,sharpa_wave,dg5f_s,wuji2,wuji2_body,xhand_pro,zed_mini
.venv/bin/python -m dexengine.robots.vendor check --data-root "$PWD"    # tem de dar problems=0
# rigs + URDF combinados (CPU) das 4 mãos do upstream. Aqui nomeiam-se as 4 porque os ficheiros da F1 só existem depois
# do passo 1.1; a partir daí o build completo (sem --hands) faz também a F1 (passo 2).
.venv/bin/python -m dexengine.robots.vendor build --data-root "$PWD" --hands dg5f_s,sharpa_wave,wuji2,xhand_pro
```

Porque é que o chumpy é instalado à parte: o `setup.py` dele precisa do `distutils` (que o Python 3.12 já não traz;
o `setuptools` repõe-no) e do `pip`, e nenhum dos dois existe no ambiente isolado que o pip cria para construir
pacotes.

**Verificação:** os rigs refeitos têm de ter a mesma impressão digital (hash) que o upstream registou em
`dexengine/core/layout/registry.py` (`RETARGET_HAND_ASSETS`). Se baterem, estamos a construir exatamente o mesmo
que os autores. Repete-se depois de cada alteração nossa, para provar que as 4 mãos não mudaram.

```bash
.venv/bin/python - <<'EOF'
from dexengine.core import paths as P
from dexengine.core.layout import registry as R
for n, a in R.RETARGET_HAND_ASSETS.items():
    h = P.data_layout.asset_hash(str(P.hand_rig_dir(n)))
    print(n, "OK" if h == a.sha256_xml3 else "DIFERENTE")
EOF
```

## Passo 1.1: ficheiros da F1

```bash
# 1. clone do repositório da empresa e formas 3D (vêm de um bucket S3 público da empresa)
git clone -b dev https://github.com/datamentors/ardia-robotics.git ~/ardia-robotics
cd ~/ardia-robotics && bash scripts/fetch_assets.sh inspire_rh56f1_right_description inspire_rh56f1_left_description

# 2. cópia para o DexEngine (só muda o nome dos URDF)
cd <checkout do DexEngine>
scripts/anvil/stage_inspire_f1.sh ~/ardia-robotics
```

O script [`stage_inspire_f1.sh`](stage_inspire_f1.sh):

1. confirma que o URDF e as formas 3D da empresa são os que verificámos (sha256). Se a empresa tiver mudado algum
   ficheiro, para sem escrever nada;
2. copia os pacotes direito e esquerdo para `data/_stage/inspire_f1/` (pasta ignorada pelo git), com o URDF de cada
   lado renomeado para `RH56F1_right.urdf` / `RH56F1_left.urdf` (a ficha da mão nomeia os dois lados com um só
   molde `{side}`);
3. confirma que a cópia é igual byte a byte ao original (sha256). **O conteúdo dos URDF não é alterado.**

| Ficheiro | sha256 (ardia-robotics `e08ecce4`), igual na nossa cópia |
| --- | --- |
| `RH56F1_R.urdf` → `RH56F1_right.urdf` | `ac4faf5d…` |
| `RH56F1_L.urdf` → `RH56F1_left.urdf` | `4abbba57…` |

### Limites dos motores e polegar esquerdo: ficam como a empresa os exporta

Duas diferenças entre o URDF e o que esperávamos foram estudadas e **ficam como estão**, por recomendação da equipa de
robótica da empresa (16 dez. 2026). Uma versão anterior do script corrigia as duas (commits `46ddeb8` e `06106b3`).

**Limites dos motores.**

| Motor | URDF da empresa (usado) | Gama dos registos do adaptador |
| --- | --- | --- |
| Base dos 4 dedos (`index/middle/ring/little_1`) | 87,6° | 84° |
| Flexão do polegar (`thumb_2`) | 27,2° | 25° |
| Rotação do polegar (`thumb_1`) | 120° | 120° |

A gama dos registos (adaptador de controlo, manual Tab. 35) está em unidades do atuador; o URDF vem da geometria do
CAD. Na mão fechada, a diferença entre os dois conjuntos de limites mexe as pontas 2,1 mm (dedos) e 3,6 mm (polegar).
As velocidades dos motores na ficha da mão usam a gama do URDF.

**Polegar esquerdo.** O URDF esquerdo é o espelho do direito na palma e nos 4 dedos (diferença < 0,4 mm), mas não no
polegar: a peça `thumb_2` está rodada 7,42° à volta do eixo da junta, e o `thumb_3` e o `thumb_4` ficam deslocados
6,1 mm (a origem da junta `thumb_3`, no referencial do `thumb_2`, tem o mesmo comprimento dos dois lados, 48,4 mm, mas
está rodada 7,42°). Fica como desenhado.

**Consequências para o rig**

- O mount mantém-se. O [teste de espelho](../../dexengine/robots/rig/sites.py#L70) compara a palma e as origens das
  primeiras juntas móveis dos dedos. A F1 passa com 0,36 mm de desvio máximo (tolerância de 1 mm).
  Usamos o mesmo `palm_site_offset` dos dois lados, com Y espelhado na esquerda.
- Os limites e a geometria entram na impressão digital do rig: mudá-los depois obriga a refazer tudo o que já tiver
  sido gerado com a F1.

## Passo 1.2: a ordem das 12 juntas na ficha da mão

A ficha de cada mão (`configs/robots/hands/<mão>.yaml`, lida para `HandSpec` em `dexengine/core/hands/spec.py`)
já tinha a lista dos motores (`finger_joint_names_right`) e a das acopladas (`coupled_joint_names_right`). Faltava
a **ordem** de todas as juntas, que é a ordem das colunas do qpos. Na F1 a coluna 11 é o `index_2`, uma acoplada entre
o `index_1` e o `middle_1`, e nenhuma das duas listas o dizia.

O campo novo `finger_joint_order_right` tem todas as juntas dos dedos pela ordem do URDF. As 4 mãos do upstream
declaram `[]` (= igual à lista dos motores, porque não têm acopladas). Ao ler a ficha, o código verifica que a ordem
bate certo com as outras listas e com `hand_qpos_dim`. A regra mais importante: os motores aparecem pela mesma ordem
nas duas listas, senão a stage 3 mandava os comandos de um dedo para outro sem dar erro.

```bash
.venv/bin/python -m pytest tests -q     # inclui tests/core/test_hand_finger_joint_order.py (rápido, sem dados)
```

## Passo 1.3–1.5: a F1 registada no DexEngine

Três ficheiros no git, um commit:

| Ficheiro | O que diz |
| --- | --- |
| [`configs/robots/hands/inspire_f1.yaml`](../../configs/robots/hands/inspire_f1.yaml) | A ficha da F1: motores, acopladas e razões, ordem das 12 juntas, pontas dos dedos, palma, ficheiros, esforço e velocidade dos motores |
| [`configs/robots/mounts/rby1+inspire_f1.yaml`](../../configs/robots/mounts/rby1+inspire_f1.yaml) | Como a F1 aparafusa ao RB-Y1 (provisório: o mesmo adaptador de 7,5 mm e a mesma rotação da XHand, para a comparação só mudar a mão) |
| [`assets/robots/hands/inspire_f1/mjcf/retarget_prior.yaml`](../../assets/robots/hands/inspire_f1/mjcf/retarget_prior.yaml) | Prior desligado: as juntas da F1 vão de 0 (aberta) ao máximo, não há hiperextensão a cortar |

Valores da ficha que não vêm diretamente do URDF:

- **Pontas dos dedos:** a origem de cada junta fixa `*_tip_joint` no último link do dedo. A mão esquerda tem
  chaves próprias, porque não é um espelho exato da direita. Medidas na forma 3D: 1,5–2,0 mm até ao fim do dedo,
  desvio lateral até 2,3 mm, tolerância declarada 3,5 mm.
- **Esforço dos motores** (N·m) = força de agarrar do manual (dedos > 10 N, polegar > 15 N) × quanto a ponta anda por
  radiano do motor, com as acopladas a rodar (do URDF, mão aberta). Indicador: 10 N × 119 mm/rad = 1,19 N·m.
- **Velocidade dos motores** (rad/s) = gama do motor / 1 s, o único ponto que o manual dá (registo 2000 → curso
  completo em 1000 ms), com a gama do URDF. Base dos dedos 1,53 rad/s.
- Os valores do URDF (esforço 1, velocidade 2 em todas as juntas) são enchimento, declarados em
  `vendor_urdf_limit_placeholder`. Esforço, velocidade e razões das acopladas são **provisórios** até se medirem na
  mão real.

Verificação:

```bash
.venv/bin/python -m dexengine.core.paths --what combo-ids        # inclui rby1_inspire_f1
.venv/bin/python dexengine/robots/hand_rig.py inspire_f1 --dry-run
# esperado: as pontas passam; joints 12, actuators 12, couplings 6 por lado (desde o passo 2)
```

## Passo 2: o rig da F1

O rig é o modelo MuJoCo da mão que a IK (fase 1) usa. O construtor `dexengine/robots/hand_rig.py` exigia um motor por
junta; agora (alterações marcadas com "Anvil:"):

| Etapa | O quê |
| --- | --- |
| 2.1 + 2.2 | Compara as juntas do modelo com `finger_joint_order_right` (as 12) e põe motores só nas 6 com motor |
| 2.3 | Prende cada acoplada ao motor com uma regra rígida `<equality><joint>` (acoplada = razão × motor), em `right.xml` e `left.xml`; o `bimanual.xml` herda-as |
| 2.4 | Testes em `tests/robots/test_hand_rig_coupled.py` |
| 2.5 | Rig na pasta oficial e hash registado em `RETARGET_HAND_ASSETS` (`dexengine/core/layout/registry.py`) |

A regra é quase rígida (`solimp 0.999 0.9999`): medido com a IK a puxar as pontas para posturas impossíveis, a
acoplada fica a ≤ 0,16° da razão; com a rigidez por defeito do MuJoCo chegava a 30°. As mãos sem acopladas não ganham
nenhuma regra, por isso os 4 rigs do upstream ficam iguais byte a byte (o teste confirma os hashes).

```bash
.venv/bin/python -m dexengine.robots.vendor build --data-root "$PWD"   # 5 rigs (todos com o hash registado) + URDF combinados
.venv/bin/python -m pytest tests -q                                    # inclui os testes do rig (precisam de data/, sem GPU)
```

O ponto da palma passou da origem da base para `[-0.0049, 0.0103, 0.0430]` m (direita).
Ver [medição e resultados](../../plans/palm-site-offset.md). Os hashes da F1 após a alteração são
`4905f524…` no PC e `5b061b3d…` na Spark (`f1-spark-run`, commit `13cab95`).

## Passo 4: RB-Y1 + F1 inteiro

Sem código novo: o `vendor build` já gera o URDF combinado `assets/robots/full_robot_gen/rby1_inspire_f1/` (fora do
git). Verificado a 17 dez. 2026:

| Verificação | Resultado |
| --- | --- |
| Mount (lado a lado com RB-Y1 + XHand, mesmas câmaras) | A F1 fica com a mesma orientação da XHand nos dois lados: palma para trás, polegar para o tronco, dedos para baixo; a base da mão no mesmo ponto. Continua provisório: nenhuma das duas tem o mount do robô real medido |
| `<mimic>` no URDF combinado | 12 (6 por mão), com as razões da ficha — é daqui que o Isaac tira o acoplamento (passo 8) |
| `ARM_REACH` (alcance a partir do ombro, `placement/collision/torso_split.py`) | **A F1 chega mais longe**: 0,9355 m contra 0,9155 m da XHand (o valor declarado) |

**Consequência do `ARM_REACH` (decidir no passo 6).** O upstream usa um só alcance por braço (o maior entre as mãos
registadas) para recortar o tronco na colocação, e a impressão digital do colisor do braço inclui todas as mãos. Com
a F1 construída, a verificação do alcance falha e a fase 2 desta branch para, para qualquer mão. Não afeta a Camada 0
(`v0.6-anvil`). Recomendado: declarar 0,9355 m (F1), como o desenho do upstream prevê; custo: a fase 2 da XHand nesta
branch deixa de ser igual à da Camada 0, por isso corre-se a XHand também nesta branch para a comparação.

**Ver as imagens:** as peças do RB-Y1 estão em `.dae` (COLLADA), que o MuJoCo não lê; para as imagens converteram-se
para `.obj` com `trimesh` + `pycollada`, numa pasta à parte. O medidor de alcance do DexEngine também lê os `.dae` e
precisa do `pycollada`, que o ambiente de retargeting não tem nem o `pyproject.toml` declara (confirmar no passo 6 se o
ambiente Isaac o traz).

## Passo 3: a IK (fase 1)

**Problema.** Em cada frame, a IK deixa o solver puxar as pontas para os alvos humanos e depois corta cada junta pelos
seus limites, uma a uma (`LimitSets.project`). Quando um motor passa do limite, é cortado e a acoplada não: o par sai
da razão. A suavização (`post.smooth`) corta outra vez. Medido na fase 1 verdadeira com a mão sintética: até 1,404°
(`thumb_3`) e, nesta montagem, 0,4–0,5° já com a mão aberta (o `thumb_2` fica encostado ao limite de 27,2°).

| Etapa | O quê |
| --- | --- |
| 3.1 | `dexengine/retarget/ik/model.py`: o `LimitSets` lê as regras de acoplamento do rig **pelo tipo** (`mjEQ_JOINT`) e, depois de cada corte, põe acoplada = razão × motor (método `couple`). `dexengine/retarget/ik/post.py`: a mesma reposição depois do corte da suavização. O `SOLVE_VERSION` fica igual |
| 3.2 | Testes rápidos em `tests/retarget/test_ik_coupling.py` (dedos de brincar + rigs verdadeiros) |
| 3.3 | Fase 1 pelos comandos verdadeiros (`python -m dexengine.retarget.scene` + `… .ik`), bimanual, com uma mão humana sintética; verificador do critério 1 em `scripts/anvil/check_coupling.py` (+ `tests/retarget/test_check_coupling.py`) |
| 3.4 | *Hand retargeting* nos 20 clips HOT3D da Spark. P.1–P.4 mediram, aplicaram e validaram o ponto da palma |

Decisões: a correção recusa com erro o que não consegue repor exatamente (razão não linear, cadeias, juntas que dão
a volta, uma gama do motor que levaria a acoplada para fora da sua) em vez de apertar limites às escondidas. As mãos
sem acopladas não têm regras, por isso a alteração não faz nada para elas.

**Verificar o critério 1** (|acoplada − razão × motor| < 0,5° em todas as linhas do NPZ da fase 1), em qualquer
máquina com o ambiente de retargeting:

```bash
.venv/bin/python scripts/anvil/check_coupling.py --hand inspire_f1 \
    <data root>/processed/<dataset>/inspire_f1/*/*/*/trajectory_kinematic.npz
```

O verificador lê as razões da ficha da mão e as colunas da `scene.xml` do clip. A `scene.xml` guarda as razões com 6
algarismos significativos (1,16085 em vez de 1,1608479), por isso uma saída limpa ainda mostra cerca de 0,0001°.

**Resultados da 3.3** (17 dez. 2026; clips sintéticos base, punho 30 mm além do limite e pegar numa garrafa;
registo visual em `~/Work/Datamentors/Academy/dexengine-camada1/logs-visuais/passo3-ik/fase1/`):

| Verificação | Resultado |
| --- | --- |
| Critério 1, F1 | Código antigo: 0,521° / 1,404° / 0,397° (falha em 2 de 3 clips). Código novo: 0,0001° nos 3 |
| XHand, código antigo contra novo | Os 3 `.npz` e o `retarget_diagnostics.json` iguais byte a byte nos 3 clips |
| Efeito no resto, F1 | Frames válidos iguais; erro médio das pontas muda ≤ 0,04 mm |

**Diagnóstico com o ponto antigo (N10 no plano).** Com uma mão humana do tamanho normal, a palma da F1 fica a 50–59 mm do alvo em
média (até 77 mm a pegar) e 42–68 % dos frames ficam válidos; a XHand fica a 26–32 mm, com 100 %. Com a mão sintética
×1,15 a F1 desce para 35 mm (74 %). Não é acoplamento (antigo e novo iguais). A causa medida são as proporções
da F1, não o tamanho: palma comprida (136 mm até ao nó do médio, contra 93 na mão sintética) e dedos curtos de 2
falanges (75 mm contra 97) que, no máximo, fecham em gancho com as pontas a ~95 mm da palma; o polegar não se recolhe.
A IK compensa mexendo a palma. Detalhe no N10 e em `proporcoes_maos.png` (pasta da Academy).

**Resultados da 3.4 e da P.4** (HOT3D, sequência `P0001_10a27bf7`, 20 clips, DGX Spark, 21 dez. 2026).
As médias dão o mesmo peso a cada frame. Os quatro clips da calibração fazem parte dos 20.

| Verificação | F1 ponto antigo | F1 ponto novo | XHand Pro |
| --- | ---: | ---: | ---: |
| Erro médio da palma direita / esquerda (mm) | 47,070 / 45,862 | 12,555 / 12,033 | 9,455 / 14,106 |
| Erro médio das pontas (mm) | 9,33 | 8,35 | 4,87 |
| Frames válidos (ambas as palmas ≤ 50 mm) | 54,3 % | 100 % | 100 % |
| Frames válidos entre os que têm contacto humano | 52,6 % | 100 % | 100 % |

A F1 passou o critério 1 nos 20 clips (pior erro de acoplamento de 0,000057°). Mantemos o ponto novo e voltamos
a medir o resíduo de 6,16 mm nos 64 clips do passo 9. Gráficos, vídeos e Rerun em
`logs-visuais/passo3-ik/palm-site/` da Academy.

## Correr na DGX Spark (a partir de 17 dez. 2026)

A Spark (`academy@spark-7112`, aarch64 + GB10) é partilhada. Usamos o nosso clone, a nossa raiz de dados e o
contentor `f1-dexengine`. A cópia, os dados e o contentor `dexengine-dev` do Afonso ficam intactos.
Os comandos abaixo correm na Spark. A fase 1 usa apenas CPU.

| O quê | Onde (na Spark) |
| --- | --- |
| Clone nosso do DexEngine, branch `f1-spark-run` (= `f1-coupled-hand` + `v0.6-anvil` + `spark_run` do Afonso + o hash aarch64 da F1, N11) | `~/phase3_groupA/f1-DexEngine` |
| Ficheiros da F1 (copiados do PC por `scp`, sha256 iguais) | `~/phase3_groupA/f1-DexEngine/data/_stage/inspire_f1/` |
| Dados próprios, incluindo o raw do HOT3D e os dois modelos MANO | `/home/academy/phase3_groupA/f1-root` (montado em `/data`) |
| Contentor nosso, da imagem `dexengine:dev` do Afonso, sem GPU, 8 CPUs | `f1-dexengine` |

```bash
# Criação inicial. Saltar se já existir o contentor f1-dexengine.
docker run -d --name f1-dexengine --cpus 8 --shm-size 8g \
  -e DEXENGINE_MAIN_ROOT=/data -e RETARGET_PY=/opt/venvs/retarget/bin/python -e ISAACLAB_DIR=/opt/IsaacLab \
  -e DEXENGINE_BLAS_PIN_SKIP=1 -e DEXENGINE_ARM=rby1 -e DEXENGINE_HAND=inspire_f1 \
  -v /home/academy/phase3_groupA/f1-DexEngine:/workspace/DexEngine \
  -v /home/academy/phase3_groupA/f1-root:/data \
  -w /workspace/DexEngine dexengine:dev sleep infinity
# rigs (fetch das fontes públicas; a F1 já está em data/_stage)
docker exec f1-dexengine bash -lc 'python -m dexengine.robots.vendor fetch --data-root /workspace/DexEngine --only rby1,xhand_pro,zed_mini &&
  python -m dexengine.robots.vendor build --data-root /workspace/DexEngine --hands inspire_f1,xhand_pro'
```

### Preparação inicial do HOT3D e *hand retargeting* da XHand

Executar uma vez numa raiz sem clips MANO admitidos. **Já feito em `f1-root`.** O leitor procura as gravações
em `/data/data/hot3d/raw/dataset/` (aqui apenas `P0001_10a27bf7`), os objetos em `dataset/assets/` e os modelos
`MANO_LEFT.pkl` e `MANO_RIGHT.pkl` em `/data/data/body_models/mano/`. Os dados e os modelos ficam fora do Git.

`read` prepara os clips em `/data/data/_stage/reread_hot3d/processed/hot3d/mano/bimanual/` e escreve os objetos
em `/data/data/hot3d/assets/objects/`. O `intake` executa a IK da XHand e integra as duas camadas em
`/data/data/hot3d/mano/` e `/data/data/hot3d/retarget/xhand_pro/`, com o registo em `/data/data/hot3d/INTAKE/`.

```bash
docker exec -w /workspace/DexEngine -e DEXENGINE_HAND=xhand_pro f1-dexengine bash -lc '
  set -e
  PY=/opt/venvs/retarget/bin/python
  "$PY" -m dexengine.data.read_raw hot3d read --dry
  "$PY" -m dexengine.data.read_raw hot3d read
  "$PY" -m dexengine.data.read_raw hot3d intake xhand_pro --dry
  "$PY" -m dexengine.data.read_raw hot3d intake xhand_pro'
```

Nesta sequência, esperar `read DONE recordings 1/1`, `stage clips 20`, `pending 0` e depois
`intake DONE hand xhand_pro`, `canonical mano 20`, `derivations 3`. Se parar, consultar os ficheiros em
`/data/data/_stage/reread_hot3d/_logs/` antes de repetir. O leitor mantém o P maiúsculo da gravação.
Para comparar nomes com os clips admitidos, usar `dexengine.core.paths.canonical_clip(nome, "hot3d")`.

### *Hand retargeting* da F1 com a camada MANO já admitida

A F1 usa os mesmos pontos-chave da XHand. O comando usa seis processos e pode reutilizar resultados com a mesma
impressão digital das entradas. Preservar as pastas `reretarget_inspire_f1_offset0` e `reretarget_inspire_f1_p4`
das corridas anteriores.

```bash
docker exec -w /workspace/DexEngine -e DEXENGINE_HAND=inspire_f1 f1-dexengine bash -lc '
  set -e
  PY=/opt/venvs/retarget/bin/python
  F1=/data/data/_stage/reretarget_inspire_f1/processed/hot3d/inspire_f1/bimanual
  "$PY" -m dexengine.retarget.reretarget hot3d 6 --hand inspire_f1
  "$PY" scripts/anvil/check_coupling.py --hand inspire_f1 "$F1"/*/0/trajectory_kinematic.npz'
```

Esperar `20/20 files within 0.5°`. Esta verificação mede o acoplamento. Para medir a palma, seguir o
[guia de medição](../../plans/palm-site-offset.md#onde-está-e-como-se-corre). A F1 continua em `_stage` até à
[admissão para a camada base](../../plans/inspire-f1-dof.md).

## Onde fica cada coisa

| O quê | Onde | No git? |
| --- | --- | --- |
| venv de retargeting | `.venv/` | Não |
| Ficheiros dos fabricantes das 4 mãos | `data/_stage/<mão>/` e `assets/robots/` | Não (receita: `configs/robots/vendor/`) |
| Ficheiros da F1 | `data/_stage/inspire_f1/inspire_rh56f1_{right,left}_description/` | Não (receita: este script) |
| Rigs gerados | `assets/robots/hands/<mão>/mjcf/{right,left,bimanual}.xml` | Não (só o `retarget_prior.yaml`) |
| Dados sintéticos da 3.3 (entradas, saídas da fase 1, cópia do código antigo) | `data/_synthetic_f1/` | Não (receita: scripts da pasta da Academy, `logs-visuais/passo3-ik/fase1/scripts/`) |
