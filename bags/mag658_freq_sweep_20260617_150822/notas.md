# Notas da campanha de 17/06/2026

Campanha para descobrir ate onde o sensor acompanha a taxa de aquisicao que
lhe pedimos. Os numeros estao no `summary.csv`; estas notas sao para nao
perder o raciocinio.

Configuracao igual em todos os pontos: `mag658_coms_analysis` a 115200 baud,
`scan_data_type=3` (magnetometro e acelerometro), `scan_average_count=1` e
`scan_start_delay=100 ms`. Um ponto reprova se aparecer qualquer erro de
comunicacao, se o maior intervalo passar de tres vezes o pedido, ou se a
frequencia media ficar abaixo de 80% da esperada.

| Ensaio | Delay | Pedida | Obtida | Perdidos | Checksum | Enquadramento | Gap max | Resultado |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| T01 | 1000 ms | 1,000 Hz | 0,982 Hz | 0 | 0 | 0 | 1024,3 ms | passa |
| T02 | 500 ms | 2,000 Hz | 1,923 Hz | 0 | 0 | 0 | 528,4 ms | passa |
| T03 | 200 ms | 5,000 Hz | 4,568 Hz | 0 | 0 | 0 | 224,9 ms | passa |
| T04 | 100 ms | 10,000 Hz | 8,359 Hz | 0 | 0 | 0 | 129,4 ms | passa |
| T05 | 50 ms | 20,000 Hz | 14,299 Hz | 0 | 0 | 0 | 81,0 ms | reprova |
| T05 repetido | 50 ms | 20,000 Hz | 14,298 Hz | 0 | 0 | 0 | 80,9 ms | reprova |
| Confirmacao estavel | 100 ms | 10,000 Hz | 8,359 Hz | 0 | 0 | 0 | 128,8 ms | passa |
| Confirmacao instavel | 50 ms | 20,000 Hz | 14,299 Hz | 0 | 0 | 0 | 81,1 ms | reprova |

## O que se aprendeu

A comunicacao nao tem uma unica falha em toda a campanha. Zero pacotes
perdidos, zero erros de checksum, zero erros de enquadramento, zero
duplicados, zero fora de ordem e zero descartes na fila interna. As colunas
estao la no `summary.csv` e sao todas a zero, por isso nem vale a pena
repeti-las na tabela acima.

O que falha e outra coisa: a partir dos 50 ms o sensor deixa de acompanhar.
Pede-se 20 Hz e saem 14,3 Hz, e a repeticao deu praticamente o mesmo valor,
14,298 contra 14,299. Nao e ruido nem azar, e um limite.

Olhando para os periodos em vez das frequencias percebe-se porque. Em todos
os pontos o periodo medido e o pedido mais cerca de 20 ms:

```text
1000 ms pedidos -> 1018 ms medidos
 500 ms          ->  520 ms
 200 ms          ->  219 ms
 100 ms          ->  120 ms
  50 ms          ->   70 ms
```

Faz sentido: o `scan_time_delay` e a pausa *entre* aquisicoes e nao o periodo
de amostragem, por isso a cada trama acresce o tempo que a propria medicao
demora. Com pausas grandes esses 20 ms nao se notam; com pausas pequenas sao
eles que mandam.

## Decisao

Fica-se nos 100 ms, ou seja 8,36 Hz efetivos. E o ponto mais rapido que passa
o criterio e aguenta os cinco minutos da confirmacao sem um unico erro.
Acima disso o valor configurado deixa de ter relacao com o comportamento
real, o que so complica a depuracao mais tarde.

Ficou por confirmar uma coisa: a folha de dados anuncia ate 25 amostras por
segundo com magnetometro e acelerometro, mas na sondagem a 10 ms mediram-se
33,6 Hz. Ou a especificacao e conservadora, ou refere-se a outras condicoes.
