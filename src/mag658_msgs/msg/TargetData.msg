# Estimativa de presenca e direcao aproximada de um alvo magnetico,
# publicada pelo no mag_localization em /mag658/target.

std_msgs/Header header

# packet_number da amostra MagData que originou esta estimativa.
uint32 packet_number

# Estado do servico /mag658/set_detection.
bool detection_enabled

# True enquanto o evento magnetico esta ativo.
bool target_present

# Valores instantaneos vindos da analise.
float64 score
float64 residual

# Vetor de anomalia no referencial do sensor: B medido menos fundo por eixo.
float64 anomaly_x
float64 anomaly_y
float64 anomaly_z
float64 anomaly_norm

# Direcao horizontal estimada da anomalia, em radianos, no referencial do
# sensor. atan2(anomaly_y, anomaly_x). Vale NaN quando nao ha alvo.
float64 bearing_rad

# Indicador 0..1 derivado do score. Nao e uma probabilidade calibrada.
float64 confidence

# Resumo do evento em curso (ou do ultimo evento, quando ja terminou).
uint32 event_id
uint32 sample_count
float64 duration_s
float64 peak_score
float64 peak_residual
float64 peak_bearing_rad
