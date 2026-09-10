# Diagramas

Diagramas em Mermaid dos nodes e do fluxo entre eles. O GitHub e a maior parte
dos editores de Markdown desenham estes blocos diretamente.

| Ficheiro | O que mostra |
| --- | --- |
| `flux_geral.md` | Vista de conjunto das duas cadeias |
| `diagrama_sequen.md` | Sequencia de mensagens, do arranque ate a paragem |
| `driver.md` | Interior do `mag658_driver`: threads, fila e enquadramento |
| `analysis.md` | Como o `mag_analysis` calcula fundo, residual e score |
| `localization.md` | Como o `mag_localization` estima presenca e direcao |
| `navigation.md` | Lei de controlo do `mag_navigation` |
| `view.md` | O que a consola mostra e que servicos chama |

A pasta `mag_analysis_plots/` tem graficos dos diagnosticos de comunicacao
gravados na campanha de 25/05/2026.

Estes diagramas descrevem a arquitetura tal como ficou. Uma versao anterior
tinha um node `mag_decision` a publicar `DecisionData`; esse node passou a
chamar-se `mag_localization` e a mensagem passou a `TargetData`.
