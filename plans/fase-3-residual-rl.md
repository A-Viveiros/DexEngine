# Fase 3 · Physics correction with residual RL (Sec. 3.4, supl. C)

Estado a 11 dez. 2026 · ver [README](README.md) e [inspire-f1-dof.md](inspire-f1-dof.md)

A fase 3 é a que mais suporta mãos acopladas: a ação, a observação e a política já trabalham com 6 juntas independentes. O trabalho de DoF é ligar o trajectory manager (bloqueio 5) e confirmar que o Isaac aplica o acoplamento (ponto 6).

## 3.1 Preparar o treino

- **DoF, ponto 6:** depois de `build_robot_usd.py`, confirmar no USD que as 6 juntas dependentes têm `PhysxMimicJointAPI`. O atuador delas tem Kp = Kd = 0 ([constants.py:29-32](../dexengine/rl/tasks/cfg/constants.py#L29-L32)), por isso, sem essa API, as falanges ficam soltas e nada dá erro. O `urdf_converter.yaml` tem `convert_mimic_joints_to_normal_joints: false` e veio de um asset do Isaac Lab com a RH56F1, o que indica que o importador cria a API (confiança média). Se não criar, repor o passo que [mimic.py](../dexengine/robots/usd/mimic.py) fazia.
- **TODO:** acrescentar `inspire_f1` a `identified_with_hand` em [arm_plant_rby1.yaml:12](../configs/rl/arm_plant_rby1.yaml#L12).
- **TODO:** `rl_recipe` da F1 no YAML da mão.

## 3.2 Início do episódio

Nada de DoF: repõe a mão na referência (as 12 juntas do NPZ).

## 3.3 Observa

- **DoF (bloqueio 5):** [arm_ik.py:293](../dexengine/rl/tasks/cfg/arm_ik.py#L293) lança `NotImplementedError`. Substituir por passar ao trajectory manager `dataset_finger_joint_names` (as 12) e `dataset_coupled_finger_names` (as 6 dependentes). O lado que as recebe já existe: [manager.py:96-120](../dexengine/rl/tasks/mdp/trajectory/manager.py#L96-L120) e [clock.py:49-56](../dexengine/rl/tasks/mdp/trajectory/clock.py#L49-L56).
- **Já suportado:** a observação dos dedos usa as juntas independentes ([observations/hand.py:218](../dexengine/rl/tasks/mdp/observations/hand.py#L218)). Na política, F = 6: o bloco da mão passa de 39 + 2·21 + 45 = 126 (XHand Pro) para 39 + 2·6 + 45 = 96. A rede não muda ([obs_layout.py:30-45](../dexengine/rl/agents/obs_layout.py#L30-L45)).

## 3.4 Decide: ação residual

- **Já suportado:** ação = 6 (pulso) + 6 (dedos). Os alvos das dependentes = fonte × razão ([arm_ik_kinematics.py:222](../dexengine/rl/tasks/mdp/actions/arm_ik_kinematics.py#L222)).
- **DoF, risco:** se um dos campos de acoplamento chegar `None`, entram as razões e os nomes da RH56F1 antiga ([arm_ik_term.py:207-251](../dexengine/rl/tasks/mdp/actions/arm_ik_term.py#L207-L251)) sem erro. Teste rápido: para a F1, nenhum default antigo é usado.
- **TODO:** o fator 1,5 da correção dos dedos (supl. C.2) foi pensado para 20 a 22 juntas; ver se faz sentido com 6.

## 3.5 Caminho de comando

- **TODO:** braço igual à Camada 0. O atraso real da F1 (EtherCAT) fica de fora do sim por agora.

## 3.6 Controlador

- **TODO:** ganhos dos dedos da F1 (`finger_kp`, `finger_kd`) pela regra Kp ≈ limite / 0,2 rad, Kd ≈ Kp/4, como nas outras mãos, até haver identificação.

## 3.7 Motor, junta e contacto

- **TODO:** limites de esforço e força na ponta da F1 (`finger_effort`, `vendor_fingertip_force_n`). Datasheet por confirmar.

## 3.8 Recompensa e terminação

- **DoF:** `finger_joint_group_idx` = `[0, 0, 1, 2, 3, 4]` alimenta as recompensas por dedo.
- **TODO:** os pesos do anti-tremor da v0.6 (`FCARW` 0,35, `FCAAW` 0,50) foram afinados em mãos de 20 a 22 juntas; não testados com 6.

## 3.9 Atualiza a política (PPO)

Nada.

## 3.10 Clip acceptance

Nada de DoF.
