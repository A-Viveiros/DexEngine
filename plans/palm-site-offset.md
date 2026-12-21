# Inspire F1: como se mede o `palm_site_offset`

Estado a 21 dez. 2026 · passo 3, etapa P.1 do plano [`inspire-f1-dof.md`](inspire-f1-dof.md) (achado N10) · script
[`scripts/anvil/measure_palm_site.py`](../scripts/anvil/measure_palm_site.py)

## Resumo

O ponto da F1 que a IK da fase 1 cola ao pulso humano deve passar do fundo da flange para
`palm_site_offset: [-0.0049, 0.0103, 0.0430]` (m). No referencial da base da F1, isto é 43 mm para os dedos, 10 mm
para o lado do polegar e 5 mm para as costas da mão.

- Medido em 4 clips do HOT3D, no PC, com 2070 linhas por mão.
- A mão direita e a esquerda (espelhada) concordam a 1,5 mm, por isso um só valor serve as duas.
- Frames válidos (palma a menos de 5 cm): 54,7 % hoje, 100 % previstos. A previsão supõe que a IK mantém as poses; a
  prova é voltar a correr a fase 1 na DGX Spark (P.4).
- Falta: a mesma medição nos 20 clips da Spark; o teste de espelho do rig (P.2); pôr o valor e registar o hash novo
  do rig (P.3); voltar a correr a fase 1 (P.4).

## O problema: a palma da F1 fica a ~45 mm do pulso humano

Na fase 1 (*hand retargeting*, paper B.1), a IK usa 6 pontos do esqueleto MANO por mão e por frame: o pulso
(articulação 0) e as 5 pontas dos dedos. Mexe a mão do robô (pose e motores) para que:

- as 5 pontas da F1 fiquem sobre as 5 pontas humanas, com peso forte (restrições *connect*);
- o ponto `{side}_palm` da F1 fique sobre o pulso humano, com peso fraco (restrição *weld*,
  [`retarget/ik/model.py`](../dexengine/retarget/ik/model.py)).

As pontas puxam mais, por isso a F1 fica onde as pontas dela batem nas humanas, e o ponto da palma fica onde calhar.
Na F1 esse ponto está na origem do `right_base_link`, ou seja, no fundo da flange de montagem
(`palm_site_offset: [0, 0, 0]` em [`configs/robots/hands/inspire_f1.yaml`](../configs/robots/hands/inspire_f1.yaml)).
A palma só começa 30,5 mm acima (junta fixa `right_plam_1_joint` do URDF).

Na etapa 3.4 (20 clips HOT3D, DGX Spark), a palma da F1 ficou a 47/45 mm do pulso humano (direita/esquerda), e só 53 %
dos frames de agarrar ficaram válidos. A XHand, com o ponto calibrado pelo upstream, ficou a 8/11 mm e com 100 %. O erro
da F1 é quase constante (40–60 mm em todo o clip), o que aponta para um ponto mal colocado e não para a pose da mão.

O upstream define o ponto assim (`HandSpec.palm_site_offset`,
[`core/hands/spec.py`](../dexengine/core/hands/spec.py)): pertence ao sítio da mão do robô que faz o papel da
articulação 0 da MANO; não é a flange de montagem nem a origem da raiz. Um ponto mal colocado aparece como a parte
sistemática do erro da palma.

## O método: onde cai o pulso humano, visto da F1

O ponto novo sai do resultado da IK da fase 1, não de comparar ossos ou proporções. Para cada linha j do
`trajectory_kinematic.npz` de um clip, e para cada mão:

1. Põe a cena do clip (`scene.xml`, o modelo que a IK usou) na pose dessa linha (`qpos`) e lê:
   - a pose (p, R) da base da F1, o `palm_fk_body` (`right_base_link`);
   - a posição atual do ponto `{side}_palm`.
2. Lê o pulso humano w do frame que o pipeline emparelha com essa linha: o frame min(j + 2, T − 1), com os pontos-chave
   lidos pelo `load_keypoints` do upstream. É o mesmo emparelhamento de `post_filter_errors`
   ([`retarget/ik/post.py`](../dexengine/retarget/ik/post.py)), a função que mede o erro da palma no pipeline.
3. Calcula a seta do ponto atual até ao pulso humano, no referencial da base da F1:
   v = Rᵀ (w − ponto atual).

Como o ponto atual está em (0, 0, 0), a ponta da seta é o sítio da F1 onde o pulso humano cai nesse frame.

O referencial da mão é o que torna a medição possível. No referencial do mundo, a mesma seta roda com a mão e não
parece constante. No referencial da mão, um ponto mal colocado dá sempre a mesma seta.

As setas de todos os frames formam uma nuvem. A correção é a mediana dessa nuvem, e o offset novo é o ponto atual mais
essa mediana:

```latex
s^{*} = s_{\text{atual}} + \operatorname{mediana}_j \, R_j^{\top} \big( w_j - \text{ponto}_j \big)
```

É a fórmula da ferramenta que o upstream descreve no HandSpec (s* = −média Rᵀ(ponto − alvo)), mas não publica. Aqui usa-se
a mediana, para aguentar frames estranhos; a média também é reportada.

**Analogia.** Uma luva robótica é alinhada pelas pontas dos dedos sobre a mão de uma pessoa. Em cada fotografia,
marca-se na luva o sítio do osso do pulso. Ao fim de 2070 fotografias, as marcas juntam-se num sítio: é aí que se cose
o sensor.

**Dispersão.** A distância de cada seta à mediana é o erro da palma que sobraria com o ponto novo, se a IK mantivesse
as poses.

- Uma nuvem apertada quer dizer um ponto mal colocado, que um offset corrige.
- Uma nuvem larga quer dizer um erro que muda com a pose (as proporções da mão, N10), que nenhum offset corrige.

**Mão esquerda.** As setas da esquerda são lidas com o Y espelhado, que é o mesmo espelho que o construtor do rig
aplica ([`robots/rig/sites.py`](../dexengine/robots/rig/sites.py)). O polegar esquerdo da F1 não é o espelho do direito,
mas isso não muda o referencial da mão: a base, a palma e os 4 dedos são espelho a menos de 0,4 mm. Por isso, se as
duas nuvens coincidirem, um só valor serve os dois lados.

## Garantias do script

- **Mesmo emparelhamento que o pipeline.** Em cada linha, o comprimento da seta tem de ser igual ao erro da palma de
  `post_filter_errors` (a 1e-9 m). Se não for, o script para com erro.
- **Referencial certo.** O ponto `{side}_palm` tem de estar no `palm_fk_body` declarado na ficha da mão, porque é nesse
  referencial que o offset é dado. Se estiver noutro corpo, o script para.
- **O mesmo rig em todos os clips.** A posição atual do ponto tem de ser igual em todos os clips medidos.
- **Clips copiados de outra máquina.** `--meshdir` substitui o `meshdir` da cena quando os caminhos relativos das
  malhas não existem. A cinemática não depende das malhas, mas o MuJoCo compila-as.
- **Testes rápidos** ([`tests/retarget/test_measure_palm_site.py`](../tests/retarget/test_measure_palm_site.py), sem
  GPU nem dados):
  - uma mão de brincar com um offset conhecido, que o script tem de devolver;
  - no referencial do mundo a seta varia, no da mão é constante;
  - um ponto noutro corpo é recusado;
  - o espelho da esquerda.
- **Verificação de mutação.** Sem a rotação Rᵀ, dois testes falham.

## Validação na XHand

O ponto da XHand já foi calibrado pelo upstream (`palm_site_offset: [0.0088, 0.0085, 0.0086]`). Se o método estiver
certo, a nuvem dela tem de ficar centrada perto de 0.

| XHand, 4 clips HOT3D | Valor |
| --- | --- |
| Resíduo (mediana das duas mãos) | (3,8; −0,7; 2,2) mm |
| Erro típico da palma | 9,5 mm |
| Variação entre clips (mediana por clip) | até ~16 mm num eixo, no clip do teclado |

O resíduo de ~4 mm está dentro da resolução do método com 4 clips (cerca de ±5 mm). O método está validado.

## Resultados da F1 (4 clips HOT3D, PC)

| | Para os dedos (z) | Para o polegar (y) | Para a palma (x) | Dispersão (mediana / p90) |
| --- | --- | --- | --- | --- |
| Direita | 43,7 mm | 10,0 mm | −5,5 mm | 10,3 / 16,3 mm |
| Esquerda (espelhada) | 42,8 mm | 10,3 mm | −4,0 mm | 8,1 / 16,5 mm |
| As duas | 43,0 mm | 10,3 mm | −4,9 mm | 9,6 / 16,8 mm |

- As duas mãos concordam a 1,5 mm.
- A dispersão (9,6 mm) é parecida com a da XHand (8,7 mm). É um ponto mal colocado, não as proporções.
- Eixos da base da F1, confirmados no URDF: +z para os dedos; +y para o lado do indicador e do polegar (`index_1` em
  y = +34 mm, `little_1` em −21 mm); +x para o lado da palma (o sensor da palma e a base do polegar ficam em
  x ≈ +16 a +18 mm).
- O ponto novo fica 12 mm acima do fim da flange (30,5 mm), já dentro da caixa da palma. Bate com a verificação em 3D de
  18 dez. (41 mm) e com as fotos da mão real.

**Como ler o histograma "agora vs previsto"** (`nuvem_palm_site_p1.png`). Cada barra conta linhas, e o eixo horizontal
é o pior erro da palma das duas mãos nessa linha, porque uma linha só é válida se as duas palmas estiverem a menos de
5 cm. As duas cores são os mesmos frames, com o robô na mesma pose:

- **Agora:** a distância do ponto atual (0, 0, 0) ao pulso humano. É o erro da 3.4: 54,7 % de linhas válidas (52,8 % nos
  frames de agarrar).
- **Previsto:** a distância do ponto novo ao pulso humano. Dá 100 % de linhas válidas, também nos frames de agarrar.

Exemplo, no clip do teclado (`s02218_e02391`), linha 100, mão direita: a seta é (1,6; 17,7; 35,6) mm. O erro passa de
39,8 mm (agora) para 12,3 mm (previsto). O verde não chega a 0 porque cada frame cai à volta do centro da nuvem, e essa
sobra (em geral 10–20 mm) é a parte que muda com a pose.

As duas "montanhas" do vermelho são clips diferentes: dois andam pelos 54–59 mm, e os outros dois pelos 42–47 mm.

## Limites e próximos passos

- **A previsão é otimista.** As setas vêm da IK antiga, que puxava (fracamente) o ponto errado. Com o ponto novo, a IK
  passa a puxar a mão cerca de 4 cm, e os dedos reajustam-se. O resultado real pode ser um pouco pior que o previsto.
  Se depois da P.4 sobrar uma parte fixa, faz-se uma segunda volta da medição.
- **4 clips de uma só sequência** (`P0001_10a27bf7`). A medição nos 20 clips da Spark dá o valor a usar.
- **P.2:** o teste de espelho do rig ([`sites.py:70-106`](../dexengine/robots/rig/sites.py#L70-L106)) compara a palma e
  as 5 pontas, e a ponta do polegar faz falhar a F1 (N5). Tem de passar a comparar o que está preso ao referencial da
  mão. Na F1, o `palm_fk_body` é a raiz do URDF, por isso testar só esse corpo não prova nada.
- **P.3:** o valor em `inspire_f1.yaml`; o hash novo do rig em
  [`core/layout/registry.py`](../dexengine/core/layout/registry.py) (x86 aqui, aarch64 na `f1-spark-run`).
- **P.4:** voltar a correr a fase 1 nos 20 clips e comparar o erro da palma, os frames válidos e as pontas.
- **P.5:** registo visual e documentação.

## Onde está e como se corre

| O quê | Onde |
| --- | --- |
| Script | [`scripts/anvil/measure_palm_site.py`](../scripts/anvil/measure_palm_site.py) |
| Testes | [`tests/retarget/test_measure_palm_site.py`](../tests/retarget/test_measure_palm_site.py) |
| Resultados do PC (JSON, setas por linha) e imagem | pasta da Academy, `dexengine-camada1/logs-visuais/passo3-ik/palm-site/` (`medicao_pc/`, `nuvem_palm_site_p1.png`), fora do git |

No PC, com os clips copiados da Spark para `data/_spark34/` (ambiente de retargeting, a partir da raiz do repositório):

```bash
S=data/_spark34
.venv/bin/python scripts/anvil/measure_palm_site.py --hand inspire_f1 \
    --keypoints-root $S/academy-ai/phases/phase-3/data/hot3d/mano/bimanual --meshdir $S/render_assets \
    --json data/_palm_site/inspire_f1.json --rows-dir data/_palm_site/linhas_inspire_f1 \
    $S/f1-root/data/_stage/reretarget_inspire_f1/processed/hot3d/inspire_f1/bimanual/*
```

Na Spark, dentro do contentor `f1-dexengine` (montagem em [`scripts/anvil/README.md`](../scripts/anvil/README.md),
"Correr na DGX Spark"), o mesmo comando corre sem `--meshdir`, porque as cenas estão no sítio onde foram geradas:

```bash
python scripts/anvil/measure_palm_site.py --hand inspire_f1 --keypoints-root /data/data/hot3d/mano/bimanual \
    --json /data/palm_site/inspire_f1.json --rows-dir /data/palm_site/linhas_inspire_f1 \
    /data/data/_stage/reretarget_inspire_f1/processed/hot3d/inspire_f1/bimanual/*
```
