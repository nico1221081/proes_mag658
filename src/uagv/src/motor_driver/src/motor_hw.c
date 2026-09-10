/**
 * @file motor_hw.c
 * @brief Camada baixa de hardware para motores, PWM e encoders do UAGV.
 *
 * Este ficheiro fica em C porque trata diretamente da biblioteca lgpio e dos
 * pinos fisicos do Raspberry Pi. O node ROS em C++ chama estas funcoes atraves
 * do header motor_hw.h.
 *
 * Separacao de responsabilidades:
 *   - motor_hw.c: GPIO, PWM, leitura dos encoders e funcoes matematicas simples;
 *   - motor_driver.cpp: ROS, cmd_vel, odometria, telemetria e timer.
 *
 * Assim, se algum dia trocares a biblioteca de GPIO, a maior parte da mudanca
 * fica concentrada aqui.
 */

#include "motor_driver/motor_hw.h"

#include <lgpio.h>

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const int8_t QUAD_TABLE[16] = {
     0, -1, +1,  0,
    +1,  0,  0, -1,
    -1,  0,  0, +1,
     0, +1, -1,  0
};

// -------------------------------------------------------------------------
// Small math helper
// -------------------------------------------------------------------------
/**
 * @brief Limita um valor dentro de um intervalo.
 */
double uagv_clamp(double value, double min_value, double max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

// -------------------------------------------------------------------------
// Default hardware configuration
// -------------------------------------------------------------------------
/**
 * @brief Inicializa a estrutura UagvHardware com valores por defeito.
 *
 * Estes defaults podem ser substituidos depois pelo motor_driver.cpp, que le
 * parametros ROS vindos do YAML.
 */
void uagv_hardware_init_defaults(UagvHardware *hw)
{
    // Limpa a estrutura toda para evitar lixo de memoria em campos nao usados.
    memset(hw, 0, sizeof(*hw));

    hw->gpio_chip = UAGV_GPIO_CHIP;
    hw->gpio_handle = -1;
    hw->pwm_freq_hz = UAGV_PWM_FREQ_HZ;

    hw->left_motor.in1 = UAGV_LEFT_IN1;
    hw->left_motor.in2 = UAGV_LEFT_IN2;
    hw->left_motor.pwm = UAGV_LEFT_PWM;
    hw->left_motor.name = "left";
    hw->left_motor.min_pwm = UAGV_DEFAULT_MIN_PWM_LEFT;

    hw->right_motor.in1 = UAGV_RIGHT_IN1;
    hw->right_motor.in2 = UAGV_RIGHT_IN2;
    hw->right_motor.pwm = UAGV_RIGHT_PWM;
    hw->right_motor.name = "right";
    hw->right_motor.min_pwm = UAGV_DEFAULT_MIN_PWM_RIGHT;

    hw->left_encoder.gpio_a = UAGV_LEFT_ENC_A;
    hw->left_encoder.gpio_b = UAGV_LEFT_ENC_B;
    hw->left_encoder.sign = 1;
    hw->left_encoder.name = "left";
    __atomic_store_n(&hw->left_encoder.ticks, 0, __ATOMIC_SEQ_CST);

    hw->right_encoder.gpio_a = UAGV_RIGHT_ENC_A;
    hw->right_encoder.gpio_b = UAGV_RIGHT_ENC_B;
    hw->right_encoder.sign = 1;
    hw->right_encoder.name = "right";
    __atomic_store_n(&hw->right_encoder.ticks, 0, __ATOMIC_SEQ_CST);
}


// -------------------------------------------------------------------------
// GPIO claim helpers
// -------------------------------------------------------------------------
/**
 * @brief Reserva um GPIO como saida digital.
 */
static int claim_output(UagvHardware *hw, int gpio, int initial_level)
{
    // Reserva um GPIO como saida. Se falhar, o pin pode estar errado ou ocupado.
    int status = lgGpioClaimOutput(hw->gpio_handle, 0, gpio, initial_level);
    if (status < 0) {
        fprintf(stderr, "Error claiming motor GPIO %d: %s (%d)\n",
                gpio, lguErrorText(status), status);
        return -1;
    }
    return 0;
}

/**
 * @brief Reserva os dois pinos de direcao e o pino PWM de um motor.
 */
static int claim_motor_outputs(UagvHardware *hw, const UagvMotor *motor)
{
    // Cada motor usa dois pinos de direcao e um pino PWM.
    if (claim_output(hw, motor->in1, 0) < 0) return -1;
    if (claim_output(hw, motor->in2, 0) < 0) return -1;
    if (claim_output(hw, motor->pwm, 0) < 0) return -1;

    lgTxPwm(hw->gpio_handle, motor->pwm, hw->pwm_freq_hz, 0.0, 0, 0);
    return 0;
}

static int set_up_motor(UagvHardware *hw, const UagvMotor *motor)
{
    return claim_motor_outputs(hw, motor);
}

// -------------------------------------------------------------------------
// Encoder quadrature decoding
// -------------------------------------------------------------------------
/**
 * @brief Atualiza a contagem de ticks a partir de uma transicao A/B.
 *
 * Um encoder quadratura tem dois sinais, A e B. A sequencia desses dois sinais
 * indica se a roda andou para a frente ou para tras. QUAD_TABLE transforma a
 * transicao anterior->atual em:
 *   +1: tick num sentido;
 *   -1: tick no sentido contrario;
 *    0: transicao invalida ou sem movimento util.
 */
static void encoder_update(UagvEncoder *enc, int gpio, int level)
{
    // Esta funcao e chamada sempre que o canal A ou B do encoder muda.
    if (level != 0 && level != 1) return;

    if (gpio == enc->gpio_a)
    {
        enc->level_a = level;
    }
    else if (gpio == enc->gpio_b)
    {
        enc->level_b = level;
    }
    else
    {
        return;
    }

    int current_state = (enc->level_a << 1) | enc->level_b;
    int transition = (enc->prev_state << 2) | current_state;
    int delta = QUAD_TABLE[transition];

    if (delta != 0)
    {
        // Atomic porque a callback do encoder pode correr em contexto diferente
        // do loop ROS que esta a ler os ticks.
        __atomic_fetch_add(&enc->ticks, (long)(delta * enc->sign), __ATOMIC_SEQ_CST);
    }

    enc->prev_state = current_state;
}

/**
 * @brief Callback chamada pela lgpio quando ha eventos nos pinos do encoder.
 */
static void encoder_callback(int event_count, lgGpioAlert_p events, void *userdata)
{
    // lgpio pode entregar varios eventos de uma vez. Processamos todos.
    UagvEncoder *enc = (UagvEncoder *)userdata;

    for (int i = 0; i < event_count; i++)
    {
        encoder_update(enc, events[i].report.gpio, events[i].report.level);
    }
}

/**
 * @brief Reserva os pinos A/B do encoder e ativa alertas nas duas transicoes.
 */
static int set_up_encoder(UagvHardware *hw, UagvEncoder *enc)
{
    // Comeca a contagem em zero quando o hardware e inicializado.
    __atomic_store_n(&enc->ticks, 0, __ATOMIC_SEQ_CST);

    int status = lgGpioClaimInput(hw->gpio_handle, 0, enc->gpio_a);
    if (status < 0)
    {
        fprintf(stderr, "Error claiming encoder %s A GPIO %d: %s (%d)\n",
                enc->name, enc->gpio_a, lguErrorText(status), status);
        return -1;
    }

    status = lgGpioClaimInput(hw->gpio_handle, 0, enc->gpio_b);
    if (status < 0)
    {
        fprintf(stderr, "Error claiming encoder %s B GPIO %d: %s (%d)\n",
                enc->name, enc->gpio_b, lguErrorText(status), status);
        return -1;
    }

    enc->level_a = lgGpioRead(hw->gpio_handle, enc->gpio_a);
    enc->level_b = lgGpioRead(hw->gpio_handle, enc->gpio_b);
    enc->prev_state = (enc->level_a << 1) | enc->level_b;

    status = lgGpioSetAlertsFunc(hw->gpio_handle, enc->gpio_a, encoder_callback, enc);
    if (status < 0)
    {
        fprintf(stderr, "Error setting callback for GPIO %d: %s (%d)\n",
                enc->gpio_a, lguErrorText(status), status);
        return -1;
    }

    status = lgGpioSetAlertsFunc(hw->gpio_handle, enc->gpio_b, encoder_callback, enc);
    if (status < 0)
    {
        fprintf(stderr, "Error setting callback for GPIO %d: %s (%d)\n",
                enc->gpio_b, lguErrorText(status), status);
        return -1;
    }

    status = lgGpioClaimAlert(hw->gpio_handle, 0, LG_BOTH_EDGES, enc->gpio_a, -1);
    if (status < 0)
    {
        fprintf(stderr, "Error enabling alerts for GPIO %d: %s (%d)\n",
                enc->gpio_a, lguErrorText(status), status);
        return -1;
    }

    status = lgGpioClaimAlert(hw->gpio_handle, 0, LG_BOTH_EDGES, enc->gpio_b, -1);
    if (status < 0)
    {
        fprintf(stderr, "Error enabling alerts for GPIO %d: %s (%d)\n",
                enc->gpio_b, lguErrorText(status), status);
        return -1;
    }

    return 0;
}

// -------------------------------------------------------------------------
// Public hardware lifecycle
// -------------------------------------------------------------------------
/**
 * @brief Abre o gpiochip configurado.
 */
int uagv_hardware_open(UagvHardware *hw)
{
    // Abre o chip GPIO. No Raspberry Pi costuma ser gpiochip0.
    hw->gpio_handle = lgGpiochipOpen(hw->gpio_chip);
    if (hw->gpio_handle < 0)
    {
        fprintf(stderr, "Error opening gpiochip%d: %s (%d)\n",
                hw->gpio_chip, lguErrorText(hw->gpio_handle), hw->gpio_handle);
        return -1;
    }

    return 0;
}

/**
 * @brief Reserva todos os pinos de motores e encoders.
 */
int uagv_hardware_claim_all(UagvHardware *hw)
{
    // Reserva todos os pinos que o driver precisa.
    if (set_up_motor(hw, &hw->left_motor) < 0) return -1;
    if (set_up_motor(hw, &hw->right_motor) < 0) return -1;

    if (set_up_encoder(hw, &hw->left_encoder) < 0) return -1;
    if (set_up_encoder(hw, &hw->right_encoder) < 0) return -1;

    uagv_stop_all_motors(hw);
    return 0;
}

/**
 * @brief Para os motores e fecha o gpiochip.
 */
void uagv_hardware_close(UagvHardware *hw)
{
    // Antes de fechar o GPIO, garante PWM a zero.
    if (hw->gpio_handle >= 0)
    {
        uagv_stop_all_motors(hw);
        lgGpiochipClose(hw->gpio_handle);
        hw->gpio_handle = -1;
    }
}

/**
 * @brief Troca as estruturas dos motores esquerdo/direito.
 */
void uagv_hardware_swap_motors(UagvHardware *hw)
{
    // Util para corrigir cabos trocados sem mudar fisicamente a instalacao.
    UagvMotor tmp = hw->left_motor;
    hw->left_motor = hw->right_motor;
    hw->right_motor = tmp;
    hw->left_motor.name = "left";
    hw->right_motor.name = "right";
}


// -------------------------------------------------------------------------
// Motor output
// -------------------------------------------------------------------------
/**
 * @brief Para um motor especifico.
 */
void uagv_stop_motor(UagvHardware *hw, const UagvMotor *motor)
{
    // Direcao a zero e PWM a zero.
    if (hw->gpio_handle < 0) return;

    lgGpioWrite(hw->gpio_handle, motor->in1, 0);
    lgGpioWrite(hw->gpio_handle, motor->in2, 0);
    lgTxPwm(hw->gpio_handle, motor->pwm, hw->pwm_freq_hz, 0.0, 0, 0);
}

/**
 * @brief Para os dois motores.
 */
void uagv_stop_all_motors(UagvHardware *hw)
{
    uagv_stop_motor(hw, &hw->left_motor);
    uagv_stop_motor(hw, &hw->right_motor);
}

/**
 * @brief Aplica PWM assinado a um motor.
 *
 * pwm_percent > 0 usa uma direcao, pwm_percent < 0 usa a direcao inversa.
 * Valores muito pequenos sao tratados como zero para evitar ruido.
 */
void uagv_set_motor_pwm(UagvHardware *hw, const UagvMotor *motor, double pwm_percent)
{
    // pwm_percent positivo anda num sentido; negativo anda no outro.
    pwm_percent = uagv_clamp(pwm_percent, -100.0, 100.0);

    if (fabs(pwm_percent) < 0.1)
    {
        uagv_stop_motor(hw, motor);
        return;
    }

    if (pwm_percent > 0.0)
    {
        lgGpioWrite(hw->gpio_handle, motor->in1, 1);
        lgGpioWrite(hw->gpio_handle, motor->in2, 0);
    }
    else
    {
        lgGpioWrite(hw->gpio_handle, motor->in1, 0);
        lgGpioWrite(hw->gpio_handle, motor->in2, 1);
    }

    lgTxPwm(hw->gpio_handle, motor->pwm, hw->pwm_freq_hz, fabs(pwm_percent), 0, 0);
}

// -------------------------------------------------------------------------
// Encoder public helpers
// -------------------------------------------------------------------------
/**
 * @brief Le a contagem absoluta de ticks de forma atomica.
 */
long uagv_encoder_ticks(const UagvEncoder *encoder)
{
    // Leitura atomica para nao apanhar metade de uma atualizacao.
    return __atomic_load_n(&encoder->ticks, __ATOMIC_SEQ_CST);
}

/**
 * @brief Repõe a contagem do encoder para zero.
 */
void uagv_encoder_reset(UagvEncoder *encoder)
{
    __atomic_store_n(&encoder->ticks, 0, __ATOMIC_SEQ_CST);
}

/**
 * @brief Define o sinal do encoder: +1 normal, -1 invertido.
 */
void uagv_encoder_set_sign(UagvEncoder *encoder, int sign)
{
    // Permite inverter o sentido do encoder por parametro.
    encoder->sign = (sign < 0) ? -1 : 1;
}

// -------------------------------------------------------------------------
// Kinematics and PID helpers
// -------------------------------------------------------------------------
/**
 * @brief Converte delta de ticks em velocidade angular da roda.
 */
double uagv_ticks_to_rad_s(long delta_ticks, double dt, long ticks_per_revolution)
{
    // Converte ticks num intervalo de tempo para velocidade angular.
    if (dt <= 0.0 || ticks_per_revolution <= 0) return 0.0;

    double revolutions = (double)delta_ticks / (double)ticks_per_revolution;
    return revolutions * 2.0 * M_PI / dt;
}

/**
 * @brief Calcula a velocidade angular alvo de uma roda num robo diferencial.
 */
double uagv_wheel_target_rad_s(
    double linear_m_s,
    double angular_rad_s,
    double wheel_base_m,
    double wheel_radius_m,
    UagvWheel wheel
)
{
    // Cinematica diferencial:
    // esquerda = v - omega * base/2
    // direita  = v + omega * base/2
    double sign = (wheel == UAGV_WHEEL_LEFT) ? -1.0 : 1.0;
    double wheel_linear_m_s = linear_m_s + sign * angular_rad_s * wheel_base_m / 2.0;
    return wheel_linear_m_s / wheel_radius_m;
}

/**
 * @brief Um passo de controlo PID para uma roda.
 *
 * O resultado e o PWM assinado que deve ser aplicado ao motor. A funcao tambem
 * aplica:
 *   - deadband para target quase zero;
 *   - limite ao integral;
 *   - limite maximo de PWM;
 *   - PWM minimo para vencer atrito/paragem do motor.
 */
double uagv_pid_step(
    const UagvPidConfig *config,
    UagvPidState *state,
    double target_rad_s,
    double measured_rad_s,
    double dt
)
{
    // Se o target e praticamente zero, para e limpa o integral.
    if (fabs(target_rad_s) < config->target_deadband_rad_s)
    {
        state->integral = 0.0;
        return 0.0;
    }

    double error = target_rad_s - measured_rad_s;
    state->integral += error * dt;
    state->integral = uagv_clamp(state->integral, -config->integral_limit, config->integral_limit);
    state->derivative = (dt > 0.0) ? (error / dt) : 0.0;

    // PID basico: proporcional + integral + derivativo.
    double pwm = config->kp * error + config->ki * state->integral + config->kd * state->derivative;
    pwm = uagv_clamp(pwm, -config->max_pwm, config->max_pwm);

    if (target_rad_s > 0.0 && pwm < 0.0)
    {
        pwm = 0.0;
    }
    else if (target_rad_s < 0.0 && pwm > 0.0)
    {
        pwm = 0.0;
    }

    if (fabs(pwm) > 0.1 && fabs(pwm) < config->min_pwm)
    {
        // Motores DC muitas vezes nao mexem com PWM muito baixo.
        pwm = copysign(config->min_pwm, pwm);
    }

    return pwm;
}
