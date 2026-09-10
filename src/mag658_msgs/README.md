# MAG658 Msgs

Mensagens da cadeia magnetica. Este pacote so define interfaces: nao tem
codigo a correr.

Estao todas separadas dos pacotes que as usam para que um node possa ser
substituido sem obrigar a recompilar os outros.

## Mensagens

### `MagData`

O que o driver publica em `/mag658/data`, uma por trama recebida do sensor.
Ja vem convertida: campo em microtesla, aceleracao em g e temperatura em
graus Celsius.

Quando um bloco do sensor vem marcado como invalido, os campos respetivos
saem a `NaN` em vez de zero. Assim quem recebe consegue distinguir "nao
medido" de "medido como zero", sem a estrutura da mensagem mudar.

O campo `packet_number` merece cuidado: apesar do nome, nao e um contador
crescente de pacotes. E o numero de aquisicoes que ainda faltam no pedido de
scan automatico, por isso **desce** de um em um a cada trama. Serve na mesma
para verificar continuidade, mas ao contrario: qualquer diferenca entre
amostras seguidas que nao seja exatamente -1 indica pacote perdido,
duplicado ou fora de ordem.

### `AnalyzedData`

O resultado do `mag_analysis`, em `/mag658/analysis`. Leva o modulo do campo,
o fundo estimado, o residual, a dispersao, o score e a decisao.

O `header` e o `packet_number` sao copiados sem alteracao do `MagData` que
deu origem ao resultado, o que permite ligar cada analise a amostra original.
Note-se que isso significa que o carimbo temporal e o da rececao da amostra,
e nao o do instante em que a analise foi feita.

### `TargetData`

O que o `mag_localization` publica em `/mag658/target`: se ha alvo, o vetor
de anomalia por eixo, a direcao horizontal estimada e um resumo do evento em
curso (identificador, duracao, valores de pico).

A `bearing_rad` vale `NaN` quando nao ha alvo. E uma aproximacao grosseira:
o campo de um dipolo nao aponta para a fonte, excepto em posicoes
particulares.

### `CommDiagnostics`

Contadores de comunicacao, publicados so pelo executavel
`mag658_coms_analysis` em `/mag658/comm_diagnostics`. Servem para responder a
pergunta "os dados que chegam ao topico sao todos os que o sensor enviou?",
que o `MagData` sozinho nao consegue responder, porque so contem o que foi
descodificado com sucesso.

Estao agrupados por etapa do percurso de um byte:

| Grupo | Para que serve |
| --- | --- |
| Leitura serie | Bytes recebidos, timeouts e erros de leitura |
| Enquadramento | Tramas detetadas, longas demais, ou mal formadas |
| Fila entre threads | Ocupacao e pacotes descartados por fila cheia |
| Validacao | Checksum, pacotes curtos demais, comandos desconhecidos |
| Aquisicao | Perdidos, duplicados, fora de ordem, percentagem de perda |
| Validade do sensor | Blocos marcados como invalidos pelo proprio sensor |
| Tempos | Frequencia media, intervalo medio, jitter e maior intervalo |
