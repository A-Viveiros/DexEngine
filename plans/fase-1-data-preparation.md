# Fase 1 · Data preparation (Sec. 3.2, supl. A)

Estado a 11 dez. 2026 · ver [README](README.md)

Esta fase só trabalha com a mão humana (MANO) e os objetos. Não há trabalho de DoF da F1 aqui, exceto o critério 5 do filtro, que é aplicado depois do retargeting.

## 1.1 Alignment

Nada. Alinha a cena (z para cima, plano da mesa).

## 1.2 Hand–object assignment

Nada. Usa as pontas dos dedos MANO.

## 1.3 Clip division

Nada.

## 1.4 Reparação da MANO (v0.4)

Nada. Repara saltos da MANO, não do robô.

## 1.5 Clip filtering

O critério 5 (pontas do robô a >20 mm das humanas) corre depois do retargeting (etapa 2.1) e depende da mão.

- **DoF:** com 6 variáveis livres em vez de 20 a 22, o erro nas pontas sobe e mais clips saem aqui. É o efeito esperado, não um erro ([inspire-f1-dof.md](inspire-f1-dof.md), "Porque não há uma conversão").
- **TODO:** medir quantos dos 64 clips saem no critério 5 com a F1, contra a XHand Pro na Camada 0.
- **TODO:** decidir se os 20 mm se mantêm para a F1 ou se é um limiar por mão (ver `stages.py --status`: a base layer lista os limiares que dependem da geometria da mão).
