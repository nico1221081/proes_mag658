# MAG Analysis

Este pacote analisa os dados publicados pelo MAG658.

## Ficheiros

- `mag_analysis_py/mag_analysis.py`: analise principal; publica `AnalyzedData`.
- `mag_analysis_py/mag_analysis2.py`: variante que acompanha o estado de cada evento magnetico.
- `mag_analysis_py/mag_analysis3.py`: variante experimental que analisa `mx`, `my`, `mz` separadamente.
- `mag_analysis_py/mag_live_plot.py`: visualização em tempo real (não publica nada).

So o `mag_analysis.py` faz parte da cadeia. As outras duas foram escritas
durante os ensaios para perceber melhor o sinal e ficam como ferramentas de
estudo: a variante 2 resume cada evento no log, a variante 3 mostra o que se
passa em cada eixo separadamente. O `mag_live_plot` é só para ver — três
gráficos ao vivo (módulo com a banda de deteção, os três eixos, e o módulo
da aceleração), útil para demonstrações e depuração.

Nodes instalados:

```bash
ros2 run mag_analysis_py mag_analysis_node    # o da cadeia
ros2 run mag_analysis_py mag_analysis_node2   # resumo de eventos
ros2 run mag_analysis_py mag_analysis_node3   # por eixo
ros2 run mag_analysis_py mag_live_plot        # 3 gráficos ao vivo
```

O `mag_live_plot` precisa do driver e do `mag_analysis_node` já a correr
(subscreve `/mag658/data` e `/mag658/analysis`). Como o threshold não é
publicado em `AnalyzedData` — é um parâmetro interno do `mag_analysis` — o
`mag_live_plot` declara o seu próprio, com a mesma omissão (5.0). Se o
`mag_analysis` estiver a correr com outro valor, arranca-se o `mag_live_plot`
com o mesmo, para a banda desenhada corresponder à deteção real:

```bash
ros2 run mag_analysis_py mag_live_plot --ros-args -p threshold:=8.0
```

## Entrada E Saida

Subscreve:

- `/mag658/data`: `mag658_msgs/msg/MagData`

Publica:

- `/mag658/analysis`: `mag658_msgs/msg/AnalyzedData`

## Ideia Do Algoritmo

O node calcula o modulo do campo magnetico:

```text
|B| = sqrt(mx^2 + my^2 + mz^2)
```

Depois guarda as ultimas amostras num buffer. A mediana desse buffer e usada
como campo de fundo.

```text
residual = valor_atual - fundo
```

O ruido e estimado com MAD:

```text
MAD = mediana(|x - mediana(x)|)
sigma = 1.4826 * MAD
```

Finalmente calcula:

```text
score = |residual| / sigma
```

Se `score` for maior que `threshold`, o node marca `detected=True`.

## Porque Usar Mediana

A mediana e mais robusta que a media. Uma leitura estranha ou um pico curto nao
estraga tanto a estimativa do fundo.

## Parametros

Todos ajustaveis em tempo de arranque, sem recompilar:

| Parametro | Omissao | Para que serve |
| --- | --- | --- |
| `max_samples` | 500 | Janela usada para o fundo e para o MAD |
| `min_samples` | 50 | Amostras necessarias antes do primeiro resultado |
| `short_window` | 5 | Amostras usadas no valor corrente |
| `threshold` | 5.0 | Limiar do score para declarar anomalia |

```bash
ros2 run mag_analysis_py mag_analysis_node --ros-args -p threshold:=8.0
```

## Limitacoes Conhecidas

Duas, e ambas se notam nos dados:

- o fundo e calculado com a mesma janela que contem a amostra a avaliar, por
  isso uma anomalia longa acaba por ser absorvida pelo proprio fundo;
- a decisao e tomada amostra a amostra, sem histerese nem duracao minima, o
  que faz disparar em ambientes muito silenciosos, onde o sigma desce para
  poucas dezenas de nT.

O `mag_localization_py` existe em parte para corrigir o segundo ponto, com
histerese e um residual minimo em valor absoluto.

Os testes automaticos do pacote so verificam estilo e docstrings; nao ha
testes que exercitem o calculo da mediana, do MAD ou as transicoes de
detecao sobre entradas conhecidas.
