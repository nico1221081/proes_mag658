#ifndef MOTOR_DRIVER_MOTOR_HW_H
#define MOTOR_DRIVER_MOTOR_HW_H

/*
 * Interface publica da camada de hardware dos motores.
 *
 * Este header e incluido tanto por C como por C++. O bloco extern "C" evita
 * que o compilador C++ mude os nomes das funcoes, permitindo que
 * motor_driver.cpp chame funcoes implementadas em motor_hw.c.
 */

/* Tipo usado para os contadores dos encoders. Sao escritos pela callback de
 * interrupcao do lgpio e lidos pelo ciclo de controlo. */
typedef long uagv_atomic_long;

#ifdef __cplusplus
extern "C" {
#endif

#define UAGV_GPIO_CHIP 0

/* Numeracao BCM dos pinos do Raspberry Pi, nao a numeracao fisica do
 * conector. IN1 e IN2 definem o sentido de rotacao e PWM a velocidade. */
#define UAGV_LEFT_IN1 21
#define UAGV_LEFT_IN2 20
#define UAGV_LEFT_PWM 26

#define UAGV_RIGHT_IN1 13
#define UAGV_RIGHT_IN2 6
#define UAGV_RIGHT_PWM 12

/* Encoders em quadratura: dois canais desfasados, o que permite saber o
 * sentido de rotacao alem do numero de impulsos. */
#define UAGV_LEFT_ENC_A 17
#define UAGV_LEFT_ENC_B 18

#define UAGV_RIGHT_ENC_A 23
#define UAGV_RIGHT_ENC_B 24

/* Medidas do robo. Os ticks por volta ja contam com a reducao da caixa e com
 * os quatro flancos por periodo do encoder. */
#define UAGV_WHEEL_RADIUS_M 0.065
#define UAGV_WHEEL_BASE_M 0.185
#define UAGV_TICKS_PER_REVOLUTION 4480

#define UAGV_CONTROL_HZ 50.0
#define UAGV_PWM_FREQ_HZ 1000.0

/* Valores por omissao do controlador. Sao so o ponto de partida: o que vale
 * em funcionamento e o que estiver no uagv.yaml.
 *
 * O termo integral esta a zero porque, nos ensaios, a baixa velocidade fazia
 * o robo oscilar. Os PWM minimos sao diferentes para cada motor porque abaixo
 * desses valores nao vencem o atrito, e os dois motores nao sao iguais. */
#define UAGV_DEFAULT_KP 8.0
#define UAGV_DEFAULT_KI 0.0
#define UAGV_DEFAULT_MAX_PWM 70.0
#define UAGV_DEFAULT_MIN_PWM_LEFT 33.0
#define UAGV_DEFAULT_MIN_PWM_RIGHT 31.0

typedef enum
{
    UAGV_WHEEL_LEFT = 0,
    UAGV_WHEEL_RIGHT = 1
} UagvWheel;

typedef struct
{
    int in1;
    int in2;
    int pwm;
    const char *name;
    double min_pwm;
} UagvMotor;

/* Estado de um encoder. Os niveis atuais e o estado anterior sao o que a
 * tabela de quadratura precisa para decidir o sentido de cada transicao. O
 * sign inverte a contagem quando o motor esta montado ao contrario. */
typedef struct
{
    int gpio_a;
    int gpio_b;
    int level_a;
    int level_b;
    int prev_state;
    int sign;
    const char *name;
    uagv_atomic_long ticks;
} UagvEncoder;

typedef struct
{
    int gpio_chip;
    int gpio_handle;
    double pwm_freq_hz;

    UagvMotor left_motor;
    UagvMotor right_motor;
    UagvEncoder left_encoder;
    UagvEncoder right_encoder;
} UagvHardware;

typedef struct
{
    double kp;
    double ki;
    double kd;
    double max_pwm;
    double min_pwm;
    double integral_limit;
    double target_deadband_rad_s;
} UagvPidConfig;

/* Memoria do controlador entre iteracoes: o integral acumulado e o valor
 * anterior usado no termo derivativo. Ha um destes por roda. */
typedef struct
{
    double integral;
    double derivative;
} UagvPidState;

double uagv_clamp(double value, double min_value, double max_value);

/* Ciclo de vida do hardware: preencher com os valores por omissao, abrir o
 * chip GPIO, reservar os pinos e, no fim, largar tudo. */
void uagv_hardware_init_defaults(UagvHardware *hw);
int uagv_hardware_open(UagvHardware *hw);
int uagv_hardware_claim_all(UagvHardware *hw);
void uagv_hardware_close(UagvHardware *hw);
void uagv_hardware_swap_motors(UagvHardware *hw);

void uagv_stop_motor(UagvHardware *hw, const UagvMotor *motor);
void uagv_stop_all_motors(UagvHardware *hw);
void uagv_set_motor_pwm(UagvHardware *hw, const UagvMotor *motor, double pwm_percent);

/* Leitura dos encoders. Os ticks sao acumulados desde o arranque; quem quer
 * velocidade tira a diferenca entre duas leituras. */
long uagv_encoder_ticks(const UagvEncoder *encoder);
void uagv_encoder_reset(UagvEncoder *encoder);
void uagv_encoder_set_sign(UagvEncoder *encoder, int sign);

/* Contas que nao tocam no hardware, e por isso podem ser testadas sozinhas:
 * converter ticks em velocidade angular, repartir o comando do robo pelas
 * duas rodas (cinematica diferencial) e dar um passo do controlador. */
double uagv_ticks_to_rad_s(long delta_ticks, double dt, long ticks_per_revolution);
double uagv_wheel_target_rad_s(
    double linear_m_s,
    double angular_rad_s,
    double wheel_base_m,
    double wheel_radius_m,
    UagvWheel wheel
);
double uagv_pid_step(
    const UagvPidConfig *config,
    UagvPidState *state,
    double target_rad_s,
    double measured_rad_s,
    double dt
);

#ifdef __cplusplus
}
#endif

#endif
