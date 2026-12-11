# Planos por fase

Estado a 11 dez. 2026 · plano geral: [PLAN.md](../PLAN.md) · quadro: [DexEngine — fio condutor](https://claude.ai/artifact/MQ9KLRXYNmprskQSyniRYv)

Há um plano por fase do pipeline, com as etapas do quadro (numeração do paper, Sec. 3.2–3.5). O foco atual é a **Inspire F1 na Camada 1** (RB-Y1 + F1), e dentro dela a contagem de DoF: 6 motores e 12 juntas, contra as 20 a 22 juntas atuadas das mãos suportadas. O estudo está em [inspire-f1-dof.md](inspire-f1-dof.md). Tudo o resto que depende da mão fica como TODO em cada fase.

| Fase | Plano | Trabalho de DoF para a F1 |
| --- | --- | --- |
| 1 · Data preparation | [fase-1-data-preparation.md](fase-1-data-preparation.md) | Nenhum: só lê a mão humana (MANO) |
| 2 · Kinematic reference generation | [fase-2-kinematic-reference.md](fase-2-kinematic-reference.md) | Rig, reparação f0, ajustes depois da IK, guarda do torso, velocidades dos dedos |
| 3 · Physics correction with residual RL | [fase-3-residual-rl.md](fase-3-residual-rl.md) | Ligar o trajectory manager; confirmar o acoplamento no Isaac |
| 4 · Train-ready data generation | [fase-4-data-generation.md](fase-4-data-generation.md) | Confirmar o que se grava (12 juntas ou 6) |

**Fases do paper e stages do código.** A numeração do paper não coincide com a do código. O retargeting é a etapa 2.1 no paper, mas corre na stage 1 do código (`dexengine.retarget`). Cada etapa indica onde corre no código.

**Convenção.** Em cada etapa: **DoF** é o trabalho de DoF da F1, já estudado. **TODO** é o que ainda falta estudar para a mão. "Nada" quer dizer que a etapa não depende da mão.
