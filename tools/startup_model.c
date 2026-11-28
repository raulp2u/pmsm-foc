#include <math.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

/* Host shims for the hardware boundary. Use the CMSIS table spacing when
 * interpolating sine/cosine, matching the DSP implementation in the target. */
static struct { uint32_t CR1, BDTR, CCR1, CCR2, CCR3, CCR4; } timer;
static struct { uint32_t CYCCNT; } cycles;
#define TIM1 (&timer)
#define DWT (&cycles)
#define TIM_CR1_DIR 16u
#define TIM_BDTR_MOE 32768u
#define CLEAR_BIT(reg, mask) ((reg) &= ~(mask))
#define SET_BIT(reg, mask) ((reg) |= (mask))
#define ADC1 1
#define ADC2 2
typedef struct { int Instance; } ADC_HandleTypeDef;
#define DAC_CHANNEL_1 1
#define DAC_CHANNEL_2 2
#define DAC_ALIGN_12B_R 0
static int hdac1;
static void HAL_DAC_SetValue(int *dac, int channel, int alignment, uint32_t value)
{
    (void)dac;
    (void)channel;
    (void)alignment;
    (void)value;
}

#define TAU 6.28318530717958647692
static float sin_table[513];
static float arm_sin_f32(float radians)
{
    float turns = radians * 0.15915494309189535f;
    turns -= floorf(turns);
    const float phase = 512.0f * turns;
    const unsigned index = (unsigned)phase;
    if (index == 512u) return sin_table[0];
    return sin_table[index] + (phase - index) * (sin_table[index + 1u] - sin_table[index]);
}

static float arm_cos_f32(float radians)
{
    return arm_sin_f32(radians + 1.5707963267948966f);
}

static void arm_inv_park_f32(float d, float q, float *a, float *b, float sine, float cosine)
{
    *a = d * cosine - q * sine;
    *b = d * sine + q * cosine;
}

#include "drive_control.inc"

#define PAIRS 24.0
#define STATOR_R 0.162
#define LD 83.6528e-6
#define LQ 115.8827e-6
#define MAGNET_FLUX 0.0287
#define INERTIA 0.0472
#define FRICTION 0.0858
#define DC_BUS 50.0
#define ANALOG_OFFSET 1.65
#define RAD_TO_RPM (60.0 / TAU)
#define SIM_PWM_PERIOD (1.0 / PWM_HZ)
#define INTEGRATION_STEP 4.5e-6
#define SQRT3 1.7320508075688772

typedef struct { double id, iq, angle, speed; } Motor;
static uint32_t random_state;
static double load_torque, phase_peak, peak_before_foc;

static double uniform_noise(double amplitude)
{
    random_state ^= random_state << 13;
    random_state ^= random_state >> 17;
    random_state ^= random_state << 5;
    return amplitude * (2.0 * random_state / UINT32_MAX - 1.0);
}

static uint16_t adc_code(double value)
{
    return (uint16_t)round(fmin(fmax(value, 0.0), 3.3) * 4095.0 / 3.3);
}

static Motor derivative(Motor m, double alpha, double beta)
{
    const double c = cos(m.angle), s = sin(m.angle);
    const double we = PAIRS * m.speed;
    const double torque = 1.5 * PAIRS * m.iq * (MAGNET_FLUX + (LD - LQ) * m.id);
    const double load = drive_mode >= DRIVE_RAMP ? load_torque : 0.0;
    return (Motor){
        (alpha * c + beta * s - STATOR_R * m.id + we * LQ * m.iq) / LD,
        (beta * c - alpha * s - STATOR_R * m.iq - we * (LD * m.id + MAGNET_FLUX)) / LQ,
        we, (torque - FRICTION * m.speed - load) / INERTIA
    };
}

static void phase_currents(Motor m, double currents[3])
{
    const double alpha = m.id * cos(m.angle) - m.iq * sin(m.angle);
    const double beta = m.id * sin(m.angle) + m.iq * cos(m.angle);
    currents[0] = alpha;
    currents[1] = -0.5 * alpha + 0.5 * SQRT3 * beta;
    currents[2] = -0.5 * alpha - 0.5 * SQRT3 * beta;
}

static void integrate(Motor *m, double dt, double alpha, double beta)
{
    Motor k = derivative(*m, alpha, beta);
    const Motor midpoint = {
        m->id + 0.5 * dt * k.id, m->iq + 0.5 * dt * k.iq,
        m->angle + 0.5 * dt * k.angle, m->speed + 0.5 * dt * k.speed
    };
    k = derivative(midpoint, alpha, beta);
    *m = (Motor){m->id + dt * k.id, m->iq + dt * k.iq,
                 m->angle + dt * k.angle, m->speed + dt * k.speed};
    if (m->angle >= TAU) m->angle -= TAU;
    if (m->angle < 0.0) m->angle += TAU;

    double phase[3];
    phase_currents(*m, phase);
    const double peak = fmax(fabs(phase[0]), fmax(fabs(phase[1]), fabs(phase[2])));
    phase_peak = fmax(phase_peak, peak);
    if (drive_mode != DRIVE_FOC) peak_before_foc = fmax(peak_before_foc, peak);
}

int main(int argc, char **argv)
{
    if (argc != 6 && argc != 7) return EXIT_FAILURE;
    const double noise = atof(argv[1]), angle = atof(argv[3]);
    random_state = (uint32_t)strtoul(argv[2], NULL, 10);
    load_torque = atof(argv[4]);
    const uint32_t seconds = (uint32_t)strtoul(argv[5], NULL, 10);
    FILE *trace = argc == 7 ? fopen(argv[6], "w") : NULL;
    if (argc == 7 && !trace)
    {
        perror(argv[6]);
        return EXIT_FAILURE;
    }

    Motor motor = {0.0, 0.0, angle * TAU / 360.0, 0.0};
    ADC_HandleTypeDef a1 = {ADC1}, a2 = {ADC2};
    for (unsigned i = 0u; i <= 512u; ++i)
        sin_table[i] = (float)sin(i * TAU / 512.0);
    speed_filter_alpha = 1.0f - expf(-TWO_PI * SPEED_FILTER_HZ * CURRENT_PERIOD_S);
    TIM1->CR1 = TIM_CR1_DIR;
    const PwmPoint neutral = {PWM_ARR/2u, PWM_ARR/2u, PWM_ARR/2u, 0.0f};
    for (unsigned bank = 0u; bank < 2u; ++bank)
        for (unsigned i = 0u; i < PWM_POINTS; ++i)
            pwm_blocks[bank].point[i] = neutral;
    staged_point = neutral;
    TIM1->CCR1 = neutral.a;
    TIM1->CCR2 = neutral.b;
    TIM1->CCR3 = neutral.c;
    TIM1->CCR4 = PWM_ADC_CCR;

    double handoff = -1.0, handoff_rpm = 0.0, transition_min_rpm = 0.0;
    double speed_sum = 0.0, phase_error_squared = 0.0;
    uint32_t regime_count = 0u;
    if (trace)
        fputs("t,mode,rpm,ref_rpm,pll_rpm,angle_error_deg,id,iq,id_ref,iq_ref,bemf_v,peak_a\n", trace);

    for (uint32_t period = 0u; period < seconds * PWM_HZ; ++period)
    {
        const double t = period * SIM_PWM_PERIOD;
        const uint32_t due_a = TIM1->CCR1, due_b = TIM1->CCR2, due_c = TIM1->CCR3;
        const bool sample = TIM1->CCR4 != 0u;
        DWT->CYCCNT += CPU_HZ / PWM_HZ;
        Drive_TimerUpdate();
        if (drive_fault != FAULT_NONE || active_point.a != due_a ||
            active_point.b != due_b || active_point.c != due_c)
        {
            fprintf(stderr, "PWM/ADC pipeline fault %d at %.7f s\n", drive_fault, t);
            return EXIT_FAILURE;
        }

        const bool gate = (TIM1->BDTR & TIM_BDTR_MOE) != 0u;
        double sample_at = sample ? ADC_APERTURE_S : INFINITY;
        const double duty[] = {due_a/(double)PWM_ARR, due_b/(double)PWM_ARR, due_c/(double)PWM_ARR};
        double edge_on[3], edge_off[3];
        for (unsigned i = 0u; i < 3u; ++i)
        {
            edge_on[i] = 0.5 * (1.0 - duty[i]) * SIM_PWM_PERIOD;
            edge_off[i] = 0.5 * (1.0 + duty[i]) * SIM_PWM_PERIOD;
        }

        for (double now = 0.0; now < SIM_PWM_PERIOD - 1e-13;)
        {
            double next = fmin(sample_at, fmin(SIM_PWM_PERIOD, now + INTEGRATION_STEP));
            double alpha = 0.0, beta = 0.0;
            if (gate)
            {
                for (unsigned i = 0u; i < 3u; ++i)
                {
                    if (edge_on[i] > now + 1e-13) next = fmin(next, edge_on[i]);
                    if (edge_off[i] > now + 1e-13) next = fmin(next, edge_off[i]);
                }
                const double midpoint = 0.5 * (now + next);
                const int a = midpoint >= edge_on[0] && midpoint < edge_off[0];
                const int b = midpoint >= edge_on[1] && midpoint < edge_off[1];
                const int c = midpoint >= edge_on[2] && midpoint < edge_off[2];
                alpha = DC_BUS * (2*a - b - c) / 3.0;
                beta = DC_BUS * (b - c) / SQRT3;
            }
            integrate(&motor, next - now, alpha, beta);
            now = next;
            if (fabs(now - sample_at) >= 1e-13) continue;

            double phase[3];
            phase_currents(motor, phase);
            const double noise_v = uniform_noise(noise), noise_w = uniform_noise(noise);
            adc1_buffer[0] = adc_code(ANALOG_OFFSET - 0.02 * phase[2] + noise_w);
            adc2_buffer[0] = adc_code(ANALOG_OFFSET - 0.02 * phase[1] + noise_v);
            adc2_buffer[1] = adc_code(DC_BUS / 21.6);
            HAL_ADC_ConvCpltCallback(&a1);
            HAL_ADC_ConvCpltCallback(&a2);
            run_control();
            sample_at = INFINITY;
            if (drive_mode == DRIVE_FOC && handoff < 0.0)
            {
                handoff = t + now;
                handoff_rpm = transition_min_rpm = motor.speed * RAD_TO_RPM;
            }

            if (pwm_slot != CURRENT_SAMPLES - 1u || !pwm_started) continue;
            const double rpm = motor.speed * RAD_TO_RPM;
            const double phase_error = remainder(pll_theta - motor.angle, TAU) * 360.0 / TAU;
            if (handoff >= 0.0 && t + now <= handoff + 0.2)
                transition_min_rpm = fmin(transition_min_rpm, rpm);
            if (t + now >= seconds - 5.0)
            {
                speed_sum += rpm;
                phase_error_squared += phase_error * phase_error;
                ++regime_count;
            }

            if (trace && period % 100u == CURRENT_SAMPLES - 1u)
                fprintf(trace, "%.7f,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                        t + now, drive_mode, rpm, (drive_mode == DRIVE_FOC ? speed_cmd : open_omega) * RAD_TO_RPM / PAIRS,
                        speed_feedback * RAD_TO_RPM / PAIRS, phase_error, (double)id, (double)iq,
                        id_ref, iq_ref, bemf_magnitude, phase_peak);
        }
        if (!isfinite(motor.speed) || !isfinite(motor.iq)) return EXIT_FAILURE;
    }

    if (trace && fclose(trace) != 0) return EXIT_FAILURE;
    if (regime_count == 0u) return EXIT_FAILURE;
    printf("{\"noise_mv_peak\":%.0f,\"seed\":%u,\"initial_angle_deg\":%.0f,\"load_nm\":%.2f,"
           "\"handoff_s\":%.4f,\"handoff_rpm\":%.2f,\"transition_min_rpm\":%.2f,"
           "\"steady_rpm\":%.3f,\"steady_angle_rms_deg\":%.3f,\"phase_peak_before_foc_a\":%.3f,"
           "\"phase_peak_a\":%.3f}\n",
           noise*1000.0, (unsigned)strtoul(argv[2], NULL, 10), angle, load_torque, handoff,
           handoff_rpm, transition_min_rpm, speed_sum / regime_count,
           sqrt(phase_error_squared / regime_count), peak_before_foc, phase_peak);
    return EXIT_SUCCESS;
}
