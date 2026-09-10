# mag_analysis

Primeira etapa de processamento: transforma cada `MagData` em grandezas
derivadas e decide se ha anomalia.

Trabalha sobre o modulo do campo. O fundo e a mediana de uma janela deslizante
e a dispersao vem do desvio absoluto mediano, as duas escolhas robustas a
valores extremos: um pico curto quase nao mexe numa mediana, mas arrastava uma
media.

```mermaid
flowchart TB

    T1[/mag658_msgs/msg/MagData/]

    A[mag_analysis]
    A1[Modulo do campo: sqrt de mx2 + my2 + mz2]
    A2[Guardar na janela deslizante]
    A3[Fundo: mediana da janela]
    A4[Residual: valor corrente menos fundo]
    A5[Sigma: 1.4826 x MAD]
    A6[Score: residual sobre sigma]
    A7{Score acima do limiar?}
    A8[Publicar AnalyzedData com detected]

    T2[/mag658_msgs/msg/AnalyzedData/]

    T1 --> A
    A --> A1 --> A2 --> A3 --> A4 --> A5 --> A6 --> A7 --> A8
    A8 --> T2
```

Parametros: `max_samples` (500), `min_samples` (50), `short_window` (5) e
`threshold` (5.0).

Duas limitacoes que se notam nos dados: o fundo e calculado com a mesma janela
que contem a amostra a avaliar, por isso uma anomalia longa acaba absorvida
pelo proprio fundo; e a decisao e tomada amostra a amostra, sem histerese, o
que faz disparar em ambientes muito silenciosos.
