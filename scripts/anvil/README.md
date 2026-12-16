# Correr o pipeline com a Inspire F1

Guia para pôr o DexEngine a correr com a mão **Inspire RH56F1 (F1)** montada no RB-Y1, desde uma máquina limpa.
Vai sendo atualizado a cada etapa da integração (branch `f1-coupled-hand`, a partir de `v0.6-anvil`).
O plano completo está em [`plans/inspire-f1-dof.md`](../../plans/inspire-f1-dof.md).

## Estado

| Passo | O quê | Estado |
| --- | --- | --- |
| 0 | Ambiente de retargeting e verificação das 4 mãos do upstream | Feito |
| 1.1 | Ficheiros da F1 em `data/_stage/inspire_f1/`, com os limites dos motores da mão real | Feito |
| 1.2 | Campo `finger_joint_order_right` na ficha das mãos (`HandSpec`), com testes | Feito |
| 1.3–1.5 | A F1 registada no DexEngine (ficha da mão, mount, prior) | Feito |
| 2–9 | Rig, IK, URDF combinado, reparação f0, colocação, RL, USD, comparação com a XHand | Por fazer |

O DexEngine já reconhece a F1 (`rby1_inspire_f1`), mas ainda não a consegue processar: o rig recusa as 12 juntas
(passo 2).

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
# rigs + URDF combinados (CPU). Até ao passo 2, nomeia as 4 mãos: sem --hands o build tenta também o rig da F1,
# que ainda recusa as 12 juntas, e para antes das mãos que vêm depois dela.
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

# 2. cópia para o DexEngine, com os limites corrigidos
cd <checkout do DexEngine>
scripts/anvil/stage_inspire_f1.sh ~/ardia-robotics
```

O script [`stage_inspire_f1.sh`](stage_inspire_f1.sh):

1. confirma que o URDF e as formas 3D da empresa são os que verificámos (sha256). Se a empresa tiver mudado algum
   ficheiro, para sem escrever nada;
2. copia os pacotes direito e esquerdo para `data/_stage/inspire_f1/` (pasta ignorada pelo git), com o URDF de cada
   lado renomeado para `RH56F1_right.urdf` / `RH56F1_left.urdf` (a ficha da mão nomeia os dois lados com um só
   molde `{side}`);
3. corrige os limites dos motores (tabela abaixo) e o polegar esquerdo (secção a seguir);
4. confirma que a cópia corrigida é igual byte a byte à de referência (sha256).

### Porque corrigimos os limites

O URDF da empresa deixa os motores ir mais longe do que a mão real:

| Motor | URDF da empresa | Mão real | Na nossa cópia |
| --- | --- | --- | --- |
| Base dos 4 dedos (`index/middle/ring/little_1`) | 87,6° | 84° | 84° |
| Flexão do polegar (`thumb_2`) | 27,2° | 25° | 25° |
| Rotação do polegar (`thumb_1`) | 120° | 120° | 120° (sem mudança) |

Os valores da mão real vêm da gama de registos do adaptador de controlo da empresa, que bate com o manual da RH56F1
(Tab. 35). O retargeting corta os ângulos pelos limites do URDF, e o simulador do RL também os usa. Com os limites
do URDF, a referência podia pedir posturas que a mão real não faz, sobretudo com a mão bem fechada. Os limites das
articulações acopladas não mudam (vão de 0 a 3,14 rad e nunca são os que travam).

Decidido a 15 dez. 2026. Os limites entram na impressão digital do rig: mudá-los depois obriga a refazer tudo o que
já tiver sido gerado com a F1.

| Ficheiro | sha256 do original (ardia-robotics `e08ecce4`) | sha256 da nossa cópia |
| --- | --- | --- |
| `RH56F1_R.urdf` → `RH56F1_right.urdf` | `ac4faf5d…` | `dc2ed745…` |
| `RH56F1_L.urdf` → `RH56F1_left.urdf` | `4abbba57…` | `33aee01d…` |

### Porque corrigimos o polegar esquerdo

O URDF esquerdo da empresa é o espelho do direito na palma e nos 4 dedos (diferença < 0,4 mm), mas não no polegar: com
os motores a 0, a ponta do polegar esquerdo fica ~6 mm ao lado de onde o espelho a põe. Encaixando cada peça 3D do
polegar esquerdo (espelhada) na direita:

| Peça | Para coincidir com a direita |
| --- | --- |
| `thumb_1` | já coincide |
| `thumb_2` | rodar 7,42° à volta do eixo da junta `thumb_2` |
| `thumb_3`, `thumb_4` | só deslocar 6,1 mm (sem rodar) |

A causa está no URDF: a origem da junta `thumb_3`, no referencial do `thumb_2`, tem o mesmo comprimento dos dois lados
(48,4 mm) mas está rodada 7,42°. Como a gama do `thumb_2` é só 25°, são ~30 % da gama.

Não sabemos qual dos lados bate com a mão real. **Decidido a 16 dez. 2026: a direita é a referência.** A nossa cópia
roda o referencial da junta `thumb_2` esquerda +7,42° à volta do próprio eixo (o `thumb_2` e tudo o que vem a seguir
rodam juntos) e o da `thumb_3` −7,42° (para o `thumb_3` e o `thumb_4` não ficarem tortos). Rodar só o `thumb_2` deixava
o polegar pior (7,3 mm). Com as duas, a esquerda fica espelho da direita a ≤ 0,8 mm em toda a gama dos dois motores do
polegar, e o teste de espelho do rig passa (0,36 mm ≤ 1 mm). Eixos, limites e peças 3D não mudam: são 2 linhas do URDF
(`rpy` das juntas `left_thumb_2_joint` e `left_thumb_3_joint`).

**Por confirmar na mão real:** pôr as duas F1 com os motores do polegar a 0 e fotografar de frente. Se a esquerda real
for a do URDF da empresa (e não o espelho da direita), esta correção sai e os dados da mão esquerda refazem-se.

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
  completo em 1000 ms). Base dos dedos 1,47 rad/s.
- Os valores do URDF (esforço 1, velocidade 2 em todas as juntas) são enchimento, declarados em
  `vendor_urdf_limit_placeholder`. Esforço, velocidade e razões das acopladas são **provisórios** até se medirem na
  mão real.

Verificação:

```bash
.venv/bin/python -m dexengine.core.paths --what combo-ids        # inclui rby1_inspire_f1
.venv/bin/python dexengine/robots/hand_rig.py inspire_f1 --dry-run
# esperado (até ao passo 2): as pontas passam, depois ValueError "… (length 6 vs 12)" em _add_actuators
```

## Onde fica cada coisa

| O quê | Onde | No git? |
| --- | --- | --- |
| venv de retargeting | `.venv/` | Não |
| Ficheiros dos fabricantes das 4 mãos | `data/_stage/<mão>/` e `assets/robots/` | Não (receita: `configs/robots/vendor/`) |
| Ficheiros da F1 | `data/_stage/inspire_f1/inspire_rh56f1_{right,left}_description/` | Não (receita: este script) |
| Rigs gerados | `assets/robots/hands/<mão>/mjcf/{right,left,bimanual}.xml` | Não (só o `retarget_prior.yaml`) |
