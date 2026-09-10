# Diagnosticos de comunicacao do driver MAG658.

std_msgs/Header header

# Leitura da porta serie.
uint64 serial_read_calls
uint64 serial_timeouts
uint64 serial_read_errors
uint64 bytes_received

# Enquadramento DLE/STX/ETX.
uint64 frames_detected
uint64 frames_too_long
uint64 framing_errors

# Fila entre a thread de leitura e a thread de processamento.
uint64 raw_packets_queued
uint64 dropped_raw_packets
uint64 max_queue_depth
uint64 current_queue_depth

# Validacao e despacho dos pacotes.
uint64 packets_processed
uint64 packets_too_short
uint64 checksum_errors
uint64 unknown_commands

# Dados auto-scan.
uint64 autoscan_packets
uint64 published_packets
uint64 lost_packets
float64 loss_percent
uint64 duplicate_packets
uint64 out_of_order_packets

# Bits de validade do sensor.
uint64 invalid_mag_packets
uint64 invalid_accel_packets
uint64 invalid_temp_packets

# Estatisticas temporais da aquisicao.
float64 duration_s
float64 mean_frequency_hz
float64 mean_dt_ms
float64 jitter_ms
float64 max_gap_ms
