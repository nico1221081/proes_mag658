# Resultado da analise magnetica feita pelo pacote mag_analysis_py.

std_msgs/Header header

# Mesmo packet_number da mensagem MagData original.
uint32 packet_number

float32 temperature

# Modulos calculados.
float64 b_norm
float64 a_norm

# Comparacao entre leitura atual e fundo magnetico.
float64 current
float64 background
float64 residual

# Estimativa de ruido e score normalizado.
float64 sigma
float64 score

# True quando score passa o threshold da analise.
bool detected

# Tempo entre amostras e frequencia estimada.
float64 dt
float64 fs
