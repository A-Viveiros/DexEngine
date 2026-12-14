# Fase 4 · Train-ready data generation (Sec. 3.5, supl. D)

Estado a 11 dez. 2026 · ver [README](README.md) e [inspire-f1-dof.md](inspire-f1-dof.md)

A gravação parece genérica: guarda as juntas que a articulação tiver. Não estudei esta fase a fundo; o que segue são os pontos a confirmar.

## 4.1 Data recording

- **DoF, a confirmar:** o estado gravado (`joint_target/<entity>`, [channels.py:161-165](../dexengine/record/rollout/channels.py#L161-L165)) deve ter as 12 juntas. A ação gravada deve ter as dimensões da política (6 + 6). Confirmar no dataset LeRobot de um bundle.
- **TODO:** decidir o que o GR00T recebe na Camada 3: as 12 juntas (as dependentes são redundantes) ou só as 6 que a mão real comanda.

## 4.2 Pose augmentation

Nada de DoF: corre a mesma política noutros placements.

## 4.3 Visual augmentation

- **TODO (obrigatório):** uma entrada `HandLook` da F1 em [hand_looks.py](../dexengine/core/hand_looks.py). Uma mesh da mão sem regra faz o render falhar, mesmo que a ideia seja manter as cores originais.

## 4.4 Language

- **TODO (obrigatório):** acrescentar `inspire_f1` a `SOURCE_HANDS` ([text/order.py:22](../dexengine/record/text/order.py#L22)). Sem isto, o texto morre com `not in the text source hand order`.
