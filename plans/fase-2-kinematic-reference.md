# Fase 2 · Kinematic reference generation (Sec. 3.3, supl. B)

Estado a 11 dez. 2026 · ver [README](README.md) e [inspire-f1-dof.md](inspire-f1-dof.md)

É a fase com mais trabalho de DoF: os bloqueios 1 a 4 do estudo estão aqui. A correção comum (opção A, decidida a 11 dez. 2026) é um campo novo no HandSpec com as 12 juntas da F1 por ordem do URDF, lido em vez de `finger_joint_names_right` onde o código precisa das colunas de dedos do qpos.

## 2.1 Hand retargeting + initial pose

Corre na stage 1 do código: `dexengine/robots/hand_rig.py` (rig), `dexengine/retarget/ik/` (IK), `dexengine/retarget/f0/` (reparação do 1.º frame).

- **DoF, rig (bloqueio 1):** [hand_rig.py:276-282](../dexengine/robots/hand_rig.py#L276-L282) exige juntas do MJCF = `finger_joint_names_right`. Para a F1:
    - comparar com a lista das 12;
    - pôr atuadores só nas 6 independentes;
    - acrescentar uma restrição `<equality><joint joint1="<dependente>" joint2="<fonte>" polycoef="0 <razão> 0 0 0"/>` por dependente, a partir de `coupled_joint_names_right`, `coupling_source_idx` e `coupling_ratios`.

  Sem isto, o retargeting resolve as 12 juntas livremente: o MuJoCo 3.4.0 ignora `<mimic>` (verificado).
- **DoF, IK:** o IK mantém as restrições do rig ([model.py:139-176](../dexengine/retarget/ik/model.py#L139-L176)). Depois do `project()` ([model.py:267-272](../dexengine/retarget/ik/model.py#L267-L272)), reimpor `dependente = razão × fonte`, porque o corte por limites é feito junta a junta.
- **DoF, reparação f0 (bloqueio 2):** [repair_cfg.py:24](../dexengine/retarget/f0/repair_cfg.py#L24) precisa do layout (12 juntas, 6 independentes). Derivá-lo do campo novo em vez de manter `QPOS_LAYOUT` como segunda fonte.
- **DoF, HandSpec:** `finger_joint_group_idx` = `[0, 0, 1, 2, 3, 4]` (2 motores do polegar, depois indicador, médio, anelar, mínimo), pela ordem das 6 independentes. `hand_qpos_dim` = 18.
- **TODO:** `retarget_prior.yaml` da F1 (postura e hiperextensão).
- **TODO:** registar o hash do rig em `RETARGET_HAND_ASSETS` ([registry.py:172](../dexengine/core/layout/registry.py#L172)).
- **TODO:** `palm_site_offset` e `fingertip_site_offsets` medidos no URDF da F1.
- **TODO:** a inclinação da mão (hand tilt, ≤20°) e a reparação da pose inicial com menos juntas: ver se a reparação consegue tirar a penetração.

## 2.2 Scene placement

- **TODO:** nada de DoF. Depende do mount `rby1+inspire_f1.yaml` (marcar `provisional` até ser medido).

## 2.3 Screening

- **TODO:** reach map RB-Y1 + F1 (`bash scripts/build_reach_map.sh rby1 inspire_f1 0`) e templates de uma mão (`uni_layout.py --extract-for inspire_f1`).

## 2.4 Arm IK

- **DoF (bloqueio 4, parte 1):** o guarda do torso ([hand_surface.py:110-129](../dexengine/placement/collision/hand_surface.py#L110-L129)) morre ao ver uma junta `mimic` no URDF fundido. Aceitar as `mimic` que estejam na lista das 12 e posicioná-las pelo valor da árvore.
- **TODO:** confirmar o `ARM_REACH` ([torso_split.py:52](../dexengine/placement/collision/torso_split.py#L52)) com a F1 (`[TORSO_REACH]`).

## 2.5 Ajustes depois da IK

- **DoF (bloqueio 3):** [hand_layout.py:50-56](../dexengine/placement/collision/hand_layout.py#L50-L56) exige `H − n_fingers = 6`. Usar a lista das 12. Quando a separação de mãos abre um dedo (≤12°), tem de mover a junta que o move e as dependentes, com as razões.

## 2.6 Retiming

- **DoF (bloqueio 4, parte 2):** [hand_surface.py:184](../dexengine/placement/collision/hand_surface.py#L184) volta a exigir `H − n = 6`.
- **DoF:** `finger_velocity_vector` ([helpers.py:61-64](../dexengine/core/hands/helpers.py#L61-L64)) dá 6 velocidades, mas o retiming aplica-as às 12 colunas de dedos. Passar a 12, com velocidade da dependente = razão × velocidade da fonte.
- **TODO:** velocidades reais dos motores da F1 (`finger_velocity`, `finger_velocity_peak_scale`).
