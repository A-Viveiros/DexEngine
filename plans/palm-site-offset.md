# Inspire F1: como se mede o `palm_site_offset`

Estado a 21 dez. 2026 · passo 3, etapas P.1–P.5.3 do plano [`inspire-f1-dof.md`](inspire-f1-dof.md) (achado N10) · script
[`scripts/anvil/measure_palm_site.py`](../scripts/anvil/measure_palm_site.py)

## Resumo

Mantemos `palm_site_offset: [-0.0049, 0.0103, 0.0430]` m na [ficha da F1](../configs/robots/hands/inspire_f1.yaml).
O ponto que a IK associa ao pulso humano fica 43 mm para os dedos, 10,3 mm para o polegar e 4,9 mm para as costas
da mão, a partir da base direita. O rig espelha Y na esquerda. A flange e o mount mantêm-se.

Na P.1 estimámos o ponto em quatro clips. Na P.4 repetimos o *hand retargeting* nos 20 clips da mesma gravação.
Os 5 955 frames passaram no critério da palma, incluindo os 5 418 com contacto humano. A [comparação](#p4-comparação-nos-20-clips)
mede o resultado da IK depois da alteração.

## Antes da correção, a palma da F1 ficava a ~45 mm do pulso humano

Na fase 1 (*hand retargeting*, paper B.1), a IK usa 6 pontos do esqueleto MANO por mão e por frame: o pulso
(articulação 0) e as 5 pontas dos dedos. Mexe a mão do robô (pose e motores) para que:

- as 5 pontas da F1 fiquem sobre as 5 pontas humanas, com peso forte (restrições *connect*);
- o ponto `{side}_palm` da F1 fique sobre o pulso humano, com peso fraco (restrição *weld*,
  [`retarget/ik/model.py`](../dexengine/retarget/ik/model.py)).

As pontas puxam mais, por isso a F1 fica onde as pontas dela batem nas humanas, e a palma pode afastar-se do alvo.
No rig antigo esse ponto estava na origem do `right_base_link`, ou seja, no fundo da flange de montagem
(`palm_site_offset: [0, 0, 0]`).
A palma só começa 30,5 mm acima (junta fixa `right_plam_1_joint` do URDF).

Na etapa 3.4, o erro da palma da F1 oscilava frequentemente entre 40 e 60 mm, perto do limite de 50 mm.
A persistência do erro mesmo sem contacto levou-nos a medir a posição do ponto no referencial da mão.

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

Na P.1, com o ponto em (0, 0, 0), a ponta da seta é o sítio da F1 onde o pulso humano cai nesse frame.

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

## P.1 — Estimativa em quatro clips HOT3D no PC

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

- **Agora:** a distância do ponto antigo (0, 0, 0) ao pulso humano. É o erro da 3.4: 54,7 % de linhas válidas (52,8 % nos
  frames de agarrar).
- **Previsto:** a distância do ponto novo ao pulso humano. Dá 100 % de linhas válidas, também nos frames de agarrar.

Exemplo, no clip do teclado (`s02218_e02391`), linha 100, mão direita: a seta é (1,6; 17,7; 35,6) mm. O erro passa de
39,8 mm (agora) para 12,3 mm (previsto). O verde não chega a 0 porque cada frame cai à volta do centro da nuvem, e essa
sobra (em geral 10–20 mm) é a parte que muda com a pose.

As duas "montanhas" do vermelho são clips diferentes: dois andam pelos 54–59 mm, e os outros dois pelos 42–47 mm.

## P.2 e P.3 — Espelho e rig

O [teste de espelho](../dexengine/robots/rig/sites.py#L70) verifica a palma e os pontos de ligação dos dedos.
O desvio máximo de 0,36 mm fica dentro da tolerância de 1 mm. Assim, a diferença de 4,12 mm na ponta do polegar
esquerdo não impede o uso de um valor comum. Com o ponto novo, o hash do rig passou a `4905f524…` no PC
e `5b061b3d…` na Spark (N11).

## P.4 Comparação nos 20 clips

Nos quatro clips usados para estimar o ponto, a nova corrida confirmou a previsão de 54,7 % para 100 % de frames
válidos (com contacto, de 52,8 % para 100 %). O quadro abaixo inclui esses quatro e os outros 16 da sequência
`P0001_10a27bf7`. Cada frame tem o mesmo peso.

| Medida | F1 antes | F1 depois | XHand Pro |
| --- | ---: | ---: | ---: |
| Frames válidos em 5 955 | 3 234 (54,3 %) | 5 955 (100 %) | 5 955 (100 %) |
| Válidos com contacto em 5 418 | 2 852 (52,6 %) | 5 418 (100 %) | 5 418 (100 %) |
| Erro médio da palma direita (mm) | 47,070 | 12,555 | 9,455 |
| Erro médio da palma esquerda (mm) | 45,862 | 12,033 | 14,106 |
| Erro máximo da palma (mm) | 66,920 | 49,298 | 47,703 |
| Erro médio das dez pontas (mm) | 9,328 | 8,350 | 4,869 |

Um frame passa se nenhuma palma ultrapassar 50 mm. Contacto significa que pelo menos uma ponta humana toca num
objeto no frame de referência. Os cortes, o indicador de contacto por frame e os erros das palmas e pontas da
XHand coincidem entre a corrida original e a nossa regeneração do HOT3D. A F1 melhorou o erro médio das pontas
em todos os clips. O maior desvio do acoplamento foi de 0,000057° (critério 1 abaixo de 0,5°).

### Decisão sobre o resíduo

Com o rig antigo, a medição nos 20 clips propunha `[-0.0047, 0.0082, 0.0440]` m. Depois de voltar a resolver
a IK, a mediana das 11 910 setas foi de (−3,04, −1,88, 5,02) mm. A norma deste vetor é **6,16 mm**.
A distância à mediana foi de 9,86 mm no percentil 50 e 18,71 mm no percentil 90.

Uma segunda correção daria `[-0.0079, 0.0084, 0.0480]` m. Mantendo as poses, a validade prevista continuaria
nos 100 %. Mantemos o valor da P.3 para evitar ajustar mais o rig a uma única gravação. O pior frame ficou
apenas 0,702 mm abaixo do limite. Voltamos a medir nos 64 clips do passo 9. A validade aqui mede a posição
da palma durante o *hand retargeting*. A execução física da manipulação continua por validar.

## Onde está e como se corre

| O quê | Onde |
| --- | --- |
| Script | [`scripts/anvil/measure_palm_site.py`](../scripts/anvil/measure_palm_site.py) |
| Testes | [`tests/retarget/test_measure_palm_site.py`](../tests/retarget/test_measure_palm_site.py) |
| Resultados do PC (JSON, setas por linha) e imagem | pasta da Academy, `dexengine-camada1/logs-visuais/passo3-ik/palm-site/` (`medicao_pc/`, `nuvem_palm_site_p1.png`), fora do git |

Na P.5, os gráficos dos 20 clips e as quatro comparações em vídeo e Rerun ficaram em
`logs-visuais/passo3-ik/palm-site/` e `p52/` dentro dessa pasta, no arquivo da Academy.

No PC, para reproduzir a P.1 com os clips copiados da Spark para `data/_spark34/` (ambiente de retargeting, a partir da raiz do repositório):

```bash
cd /home/asus/Work/DexEngine
unset PYTHONPATH
S=data/_spark34
.venv/bin/python scripts/anvil/measure_palm_site.py --hand inspire_f1 \
    --keypoints-root $S/academy-ai/phases/phase-3/data/hot3d/mano/bimanual --meshdir $S/render_assets \
    --json data/_palm_site/inspire_f1.json --rows-dir data/_palm_site/linhas_inspire_f1 \
    $S/f1-root/data/_stage/reretarget_inspire_f1/processed/hot3d/inspire_f1/bimanual/*
```

Na Spark, dentro do contentor `f1-dexengine` (montagem em [`scripts/anvil/README.md`](../scripts/anvil/README.md),
"Correr na DGX Spark"), o mesmo comando corre sem `--meshdir`, porque as cenas estão no sítio onde foram geradas:

```bash
cd /workspace/DexEngine
/opt/venvs/retarget/bin/python scripts/anvil/measure_palm_site.py --hand inspire_f1 --keypoints-root /data/data/hot3d/mano/bimanual \
    --json /data/palm_site/depois_inspire_f1_proprios.json --rows-dir /data/palm_site/depois_linhas_inspire_f1_proprios \
    /data/data/_stage/reretarget_inspire_f1/processed/hot3d/inspire_f1/bimanual/*
```

Na corrida da P.4, o relatório da Spark indica 20 clips, 5 955 linhas por lado e 100 % de frames válidos.
