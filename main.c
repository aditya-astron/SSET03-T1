/* =============================================================================
 *  SSET-03  VIBRO-ACOUSTIC LAUNCH SIMULATION SYSTEM
 *  STM32 Nucleo-H743ZI2  —  Main Firmware
 * =============================================================================
 *  Hardware:
 *    I2C1   PB8 (SCL) / PB9 (SDA)  → MCP4725 DAC ×2
 *    TIM1   PA8 (CH1) / PA9 (CH2)  → TLP281 → BTS7960 → ERM motor
 *    ADC1   PA0                     → BTS7960 IS current-sense pin
 *
 *  Flight States:
 *    STATE_IDLE        — system armed, all outputs zero
 *    STATE_IGNITION    — T-3s : turbo-pump spool-up
 *    STATE_LIFTOFF     — T+0s : full-blast liftoff
 *    STATE_MAXQ        — T+20s: max aerodynamic pressure
 *    STATE_SRB_BURN    — T+40s: solid booster sustained burn
 *    STATE_SEPARATION  — T+134s: pyrotechnic staging shock
 *    STATE_LIQUID_BURN — T+134s+: liquid core engine pogo
 *    STATE_MECO        — T+974s: main engine cut-off / zero-g
 * =============================================================================
 *  Build: STM32CubeIDE  |  HAL library  |  Optimisation: -O2
 * ============================================================================= */

#include "main.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* ─── Peripheral handles (declared extern from CubeIDE-generated main) ──── */
extern I2C_HandleTypeDef  hi2c1;
extern TIM_HandleTypeDef  htim1;
extern ADC_HandleTypeDef  hadc1;
extern UART_HandleTypeDef huart3;   /* ST-Link UART for debug */

/* ═══════════════════════════════════════════════════════════════════════════
 *  CONFIGURATION  —  tweak here, not in the state machine
 * ═══════════════════════════════════════════════════════════════════════════ */

/* I2C addresses */
#define DAC_SEAT_ADDR        0x62u   /* MCP4725 ADDR pin = GND */
#define DAC_HEAD_ADDR        0x63u   /* MCP4725 ADDR pin = VCC */

/* TIM1 auto-reload for PWM (480 MHz / prescaler 479 / ARR 999 = 1 kHz PWM) */
#define TIM_PRESCALER        479u
#define TIM_ARR              999u
#define PWM_CH_LUMBAR        TIM_CHANNEL_1   /* PA8 */
#define PWM_CH_EXTREMITY     TIM_CHANNEL_2   /* PA9 */

/* ADC safety — BTS7960 IS pin; stop if current > limit */
#define ADC_CURRENT_MAX_RAW  2048u   /* ≈ 15 A at IS ratio ~1:8500, 3.3V ref */

/* MCP4725 DAC full-scale */
#define DAC_FULL_SCALE       4095u

/* Update tick interval for real-time loop (ms) */
#define LOOP_PERIOD_MS       5u      /* 200 Hz update rate */

/* LCG seed for noise generation */
#define LCG_SEED             12345UL

/* ═══════════════════════════════════════════════════════════════════════════
 *  FLIGHT TIMELINE  (milliseconds from T=0 / liftoff)
 * ═══════════════════════════════════════════════════════════════════════════ */
#define T_IGNITION_START_MS     0u          /* T-3s  (relative; launch=3000) */
#define T_LIFTOFF_MS            3000u       /* T+0s  */
#define T_MAXQ_MS               (T_LIFTOFF_MS + 20000u)
#define T_MAXQ_END_MS           (T_LIFTOFF_MS + 40000u)
#define T_SEPARATION_MS         (T_LIFTOFF_MS + 134000u)
#define T_LIQUID_END_MS         (T_LIFTOFF_MS + 313000u)
#define T_MECO_MS               (T_LIFTOFF_MS + 974000u)

/* ═══════════════════════════════════════════════════════════════════════════
 *  TYPE DEFINITIONS
 * ═══════════════════════════════════════════════════════════════════════════ */

typedef enum {
    STATE_IDLE = 0,
    STATE_IGNITION,
    STATE_LIFTOFF,
    STATE_MAXQ,
    STATE_SRB_BURN,
    STATE_SEPARATION,
    STATE_LIQUID_BURN,
    STATE_MECO
} FlightState_t;

typedef struct {
    uint16_t seat_dac;      /* 0–4095 : Dayton BST-1 intensity  */
    uint16_t head_dac;      /* 0–4095 : AuraSound AST-2B-4 intensity */
    uint16_t erm_lumbar;    /* 0–999  : TIM1 CCR1 duty (spine ERM) */
    uint16_t erm_extremity; /* 0–999  : TIM1 CCR2 duty (leg ERM)  */
} ActuatorOutput_t;

/* ═══════════════════════════════════════════════════════════════════════════
 *  GLOBALS
 * ═══════════════════════════════════════════════════════════════════════════ */

static FlightState_t  g_state          = STATE_IDLE;
static uint32_t       g_launch_tick    = 0;   /* HAL_GetTick() at T=0 liftoff */
static uint32_t       g_last_loop_tick = 0;
static uint32_t       g_phase_tick     = 0;   /* tick at state entry */
static uint32_t       g_lcg_state      = LCG_SEED;

static volatile uint8_t  g_adc_fault   = 0;  /* set by ADC watchdog ISR */
static volatile uint16_t g_adc_raw     = 0;

/* ═══════════════════════════════════════════════════════════════════════════
 *  MATH / SIGNAL GENERATION UTILITIES
 * ═══════════════════════════════════════════════════════════════════════════ */

/* Fast integer sine approximation (0–4095) — Bhaskara I  */
/* Input: angle_deg 0..359 */
static uint16_t fast_sine_4095(uint16_t angle_deg)
{
    /* Normalise to 0-179 for Bhaskara */
    int32_t x = (int32_t)(angle_deg % 360u);
    int32_t sign = 1;
    if (x >= 180) { x -= 180; sign = -1; }
    /* Bhaskara I: sin(x°) ≈ 4x(180-x) / (40500 - x(180-x)) */
    int32_t num = 4 * x * (180 - x);
    int32_t den = 40500 - x * (180 - x);
    int32_t s   = (den != 0) ? (num * 2047 / den) : 0;   /* scale 0..2047 */
    int32_t result = 2048 + sign * s;                      /* bias to 0..4095 */
    if (result < 0)    result = 0;
    if (result > 4095) result = 4095;
    return (uint16_t)result;
}

/* Linear congruential generator — returns 0..4095 */
static uint16_t lcg_rand_4095(void)
{
    g_lcg_state = g_lcg_state * 1664525UL + 1013904223UL;
    return (uint16_t)((g_lcg_state >> 19) & 0x0FFFu);
}

/* Clamp utility */
static uint16_t clamp_u16(int32_t v, uint16_t lo, uint16_t hi)
{
    if (v < (int32_t)lo) return lo;
    if (v > (int32_t)hi) return hi;
    return (uint16_t)v;
}

/* Linear interpolation on uint16 */
static uint16_t lerp_u16(uint16_t a, uint16_t b, uint32_t t, uint32_t t_max)
{
    if (t >= t_max) return b;
    return (uint16_t)(a + (uint32_t)(b - a) * t / t_max);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  MCP4725 DAC DRIVER
 * ═══════════════════════════════════════════════════════════════════════════ */

/* Write 12-bit value to MCP4725 (Fast Mode Write) */
static HAL_StatusTypeDef DAC_Write(uint8_t addr, uint16_t value)
{
    uint8_t buf[2];
    value &= 0x0FFFu;
    buf[0] = (uint8_t)((value >> 8) & 0x0Fu);  /* upper 4 bits */
    buf[1] = (uint8_t)(value & 0xFFu);          /* lower 8 bits */
    return HAL_I2C_Master_Transmit(&hi2c1,
                                   (uint16_t)(addr << 1),
                                   buf, 2,
                                   2 /* timeout ms */);
}

/* Silence both DACs immediately */
static void DAC_AllOff(void)
{
    DAC_Write(DAC_SEAT_ADDR, 0);
    DAC_Write(DAC_HEAD_ADDR, 0);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  ERM MOTOR PWM DRIVER
 * ═══════════════════════════════════════════════════════════════════════════ */

/* Set PWM duty 0..999 on lumbar channel (TIM1 CH1) */
static void ERM_SetLumbar(uint16_t duty)
{
    duty = clamp_u16(duty, 0, TIM_ARR);
    __HAL_TIM_SET_COMPARE(&htim1, PWM_CH_LUMBAR, duty);
}

/* Set PWM duty 0..999 on extremity channel (TIM1 CH2) */
static void ERM_SetExtremity(uint16_t duty)
{
    duty = clamp_u16(duty, 0, TIM_ARR);
    __HAL_TIM_SET_COMPARE(&htim1, PWM_CH_EXTREMITY, duty);
}

/* Hard stop: drive both to 0, then apply dynamic brake 200 ms */
static void ERM_DynamicBrake(void)
{
    ERM_SetLumbar(0);
    ERM_SetExtremity(0);
    HAL_Delay(200);
    /* Outputs already at 0 — BTS7960 auto-brakes when both PWM = 0 */
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  OUTPUT APPLY
 * ═══════════════════════════════════════════════════════════════════════════ */

static void Apply(const ActuatorOutput_t *out)
{
    DAC_Write(DAC_SEAT_ADDR, out->seat_dac);
    DAC_Write(DAC_HEAD_ADDR, out->head_dac);
    ERM_SetLumbar(out->erm_lumbar);
    ERM_SetExtremity(out->erm_extremity);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  FLIGHT STATE HANDLERS
 *  Each returns a fully-populated ActuatorOutput_t for the current tick.
 *  dt_ms = milliseconds elapsed since state entry.
 * ═══════════════════════════════════════════════════════════════════════════ */

/* ── STATE 1: Engine Ignition  (T-3s → T+0s, 3000 ms) ─────────────────────
 *  Sine sweep 10 Hz → 60 Hz on DAC
 *  ERM ramps 0% → 35% duty
 * ──────────────────────────────────────────────────────────────────────── */
static ActuatorOutput_t State_Ignition(uint32_t dt_ms)
{
    ActuatorOutput_t out = {0};

    /* Frequency sweep 10 Hz → 60 Hz over 3000 ms */
    float progress  = (float)dt_ms / 3000.0f;
    if (progress > 1.0f) progress = 1.0f;
    float freq_hz   = 10.0f + progress * 50.0f;  /* 10→60 Hz */

    /* Phase accumulation: angle = integral of freq over time */
    float angle_f   = fmodf(freq_hz * (float)dt_ms / 1000.0f * 360.0f, 360.0f);
    uint16_t angle  = (uint16_t)(uint32_t)angle_f;

    uint16_t sine   = fast_sine_4095(angle);
    uint16_t amp    = lerp_u16(512, 2048, dt_ms, 3000); /* envelope up */
    uint16_t dac    = (uint16_t)((uint32_t)sine * amp / 4095u);

    out.seat_dac     = dac;
    out.head_dac     = dac / 2u;                       /* lighter on head */
    out.erm_lumbar   = lerp_u16(0, 350, dt_ms, 3000);  /* 0→35% of 999 */
    out.erm_extremity = 0;

    return out;
}

/* ── STATE 2: Booster Liftoff  (T+0s → T+10s, 10 000 ms) ─────────────────
 *  Shaped white noise 50–125 Hz  →  10–15 g RMS equivalent
 *  Both ERM at 100%
 * ──────────────────────────────────────────────────────────────────────── */
static ActuatorOutput_t State_Liftoff(uint32_t dt_ms)
{
    ActuatorOutput_t out = {0};
    (void)dt_ms;

    /* Band-pass shaped noise: add several harmonics of random noise */
    uint16_t n1 = lcg_rand_4095();
    uint16_t n2 = lcg_rand_4095();
    uint16_t n3 = lcg_rand_4095();
    /* Weight toward mid-range: average biased */
    uint16_t noise = (uint16_t)((2u*(uint32_t)n1 + 2u*(uint32_t)n2 +
                                 (uint32_t)n3) / 5u);

    out.seat_dac      = clamp_u16(noise + 1000, 0, 4095);
    out.head_dac      = clamp_u16(noise + 800,  0, 4095);
    out.erm_lumbar    = TIM_ARR;   /* 100% */
    out.erm_extremity = TIM_ARR;   /* 100% */

    return out;
}

/* ── STATE 3: Max-Q  (T+20s → T+40s, 20 000 ms) ──────────────────────────
 *  Sub-bass 20–40 Hz flat  →  15–20 g RMS
 *  ERM chaotic pulse: 60%–100%, toggles every 80–150 ms
 * ──────────────────────────────────────────────────────────────────────── */
static ActuatorOutput_t State_MaxQ(uint32_t dt_ms)
{
    ActuatorOutput_t out = {0};

    /* Sub-bass sine at 30 Hz with strong amplitude */
    uint16_t angle = (uint16_t)((dt_ms * 30u * 360u / 1000u) % 360u);
    uint16_t sine  = fast_sine_4095(angle);

    /* Add noise layer */
    uint16_t noise = lcg_rand_4095() / 4u;
    uint16_t dac   = clamp_u16((int32_t)sine + (int32_t)noise, 0, 4095);

    out.seat_dac = dac;
    out.head_dac = clamp_u16((int32_t)dac - 300, 0, 4095);

    /* Chaotic ERM: toggle between 600–999 every 80–150 ms */
    static uint32_t toggle_at = 0;
    static uint16_t erm_level = 999;
    if (dt_ms >= toggle_at) {
        /* period: 80 + (rand % 70) ms */
        uint32_t period = 80u + (uint32_t)(lcg_rand_4095() % 70u);
        toggle_at = dt_ms + period;
        erm_level = (uint16_t)(600u + (uint32_t)(lcg_rand_4095() % 400u));
    }
    out.erm_lumbar    = erm_level;
    out.erm_extremity = clamp_u16((int32_t)erm_level - 100, 500, 999);

    return out;
}

/* ── STATE 4: SRB Burnout  (T+40s → T+134s, 94 000 ms) ───────────────────
 *  Broadband 20–500 Hz  →  12–18 g RMS sustained
 *  ERM fixed 85%
 * ──────────────────────────────────────────────────────────────────────── */
static ActuatorOutput_t State_SRB_Burn(uint32_t dt_ms)
{
    ActuatorOutput_t out = {0};
    (void)dt_ms;

    /* Broadband: mix three noise samples at different weights */
    uint16_t n1 = lcg_rand_4095();
    uint16_t n2 = lcg_rand_4095();
    uint16_t n3 = lcg_rand_4095();
    uint16_t noise = (uint16_t)(((uint32_t)n1 + (uint32_t)n2 +
                                 (uint32_t)n3) / 3u);

    out.seat_dac      = clamp_u16((int32_t)noise + 500, 0, 4095);
    out.head_dac      = clamp_u16((int32_t)noise + 200, 0, 4095);
    out.erm_lumbar    = 850u;   /* 85% of 999 */
    out.erm_extremity = 850u;

    return out;
}

/* ── STATE 5: Pyrotechnic Separation  (T+134s, instantaneous 5 ms) ────────
 *  Single half-sine shock at max gain (tau = 5 ms)
 *  ERM cut to 0 instantly
 * ──────────────────────────────────────────────────────────────────────── */
static ActuatorOutput_t State_Separation(uint32_t dt_ms)
{
    ActuatorOutput_t out = {0};

    /* Half-sine shock: 0→max→0 over 5 ms */
    if (dt_ms < 5u) {
        uint16_t angle = (uint16_t)(dt_ms * 180u / 5u);  /* 0°→180° in 5 ms */
        uint16_t shock = fast_sine_4095(angle);           /* peak at 90° */
        out.seat_dac   = shock;
        out.head_dac   = shock;
    }
    /* ERM zero immediately */
    out.erm_lumbar    = 0;
    out.erm_extremity = 0;

    return out;
}

/* ── STATE 6: Liquid Core Burn  (T+134s → T+313s) ────────────────────────
 *  Background 8–12 g RMS + 12 Hz Pogo sine overlay
 *  ERM 25% pulsed (fuel slosh)
 * ──────────────────────────────────────────────────────────────────────── */
static ActuatorOutput_t State_LiquidBurn(uint32_t dt_ms)
{
    ActuatorOutput_t out = {0};

    /* Background noise, moderate amplitude */
    uint16_t noise = lcg_rand_4095() / 3u;   /* 0–1365 */

    /* 12 Hz Pogo overlay */
    uint16_t angle_pogo = (uint16_t)((dt_ms * 12u * 360u / 1000u) % 360u);
    uint16_t pogo       = fast_sine_4095(angle_pogo);
    uint16_t pogo_scaled = (uint16_t)((uint32_t)pogo * 1200u / 4095u);

    uint16_t dac = clamp_u16((int32_t)noise + (int32_t)pogo_scaled, 0, 4095);
    out.seat_dac = dac;
    out.head_dac = clamp_u16((int32_t)dac - 400, 0, 4095);

    /* ERM pulsed at 25% base + small noise modulation */
    uint16_t erm_mod = (uint16_t)(lcg_rand_4095() % 50u);
    out.erm_lumbar    = 250u + erm_mod;
    out.erm_extremity = 200u + erm_mod;

    return out;
}

/* ── STATE 7: MECO  (T+974s, instantaneous) ───────────────────────────────
 *  Complete signal cutoff — dynamic brake ERM 200 ms
 * ──────────────────────────────────────────────────────────────────────── */
static ActuatorOutput_t State_MECO(uint32_t dt_ms)
{
    ActuatorOutput_t out = {0};
    (void)dt_ms;

    /* All zeros — ERM brake handled separately in transition */
    out.seat_dac      = 0;
    out.head_dac      = 0;
    out.erm_lumbar    = 0;
    out.erm_extremity = 0;

    return out;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  STATE MACHINE TRANSITION
 * ═══════════════════════════════════════════════════════════════════════════ */

static void TransitionTo(FlightState_t next)
{
    /* Actions on leaving current state */
    if (next == STATE_MECO) {
        DAC_AllOff();
        ERM_DynamicBrake();   /* 200 ms hard stop */
    }
    if (next == STATE_SEPARATION) {
        ERM_DynamicBrake();   /* instant ERM cut at staging */
    }

    g_state      = next;
    g_phase_tick = HAL_GetTick();
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  ADC SAFETY CHECK  (call every loop)
 * ═══════════════════════════════════════════════════════════════════════════ */

static void ADC_SafetyCheck(void)
{
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 1) == HAL_OK) {
        g_adc_raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
        if (g_adc_raw > ADC_CURRENT_MAX_RAW) {
            /* Overcurrent — safe all outputs */
            DAC_AllOff();
            ERM_SetLumbar(0);
            ERM_SetExtremity(0);
            g_adc_fault = 1;
            TransitionTo(STATE_IDLE);
        }
    }
    HAL_ADC_Stop(&hadc1);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  DEBUG UART  (optional, remove for production)
 * ═══════════════════════════════════════════════════════════════════════════ */

static const char *StateNames[] = {
    "IDLE", "IGNITION", "LIFTOFF", "MAXQ",
    "SRB_BURN", "SEPARATION", "LIQUID_BURN", "MECO"
};

static void Debug_PrintState(FlightState_t s, uint32_t dt_ms,
                             const ActuatorOutput_t *out)
{
    char buf[96];
    int len = snprintf(buf, sizeof(buf),
        "[%s] dt=%05lu ms | seat=%04u head=%04u "
        "erm_L=%03u erm_E=%03u adc=%04u\r\n",
        StateNames[s], (unsigned long)dt_ms,
        out->seat_dac, out->head_dac,
        out->erm_lumbar, out->erm_extremity,
        (unsigned)g_adc_raw);
    HAL_UART_Transmit(&huart3, (uint8_t *)buf, (uint16_t)len, 5);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  INITIALISATION  —  call from CubeIDE-generated MX_Init code
 * ═══════════════════════════════════════════════════════════════════════════ */

void SSET03_Init(void)
{
    /* Start PWM channels */
    HAL_TIM_PWM_Start(&htim1, PWM_CH_LUMBAR);
    HAL_TIM_PWM_Start(&htim1, PWM_CH_EXTREMITY);

    /* Zero all outputs */
    DAC_AllOff();
    ERM_SetLumbar(0);
    ERM_SetExtremity(0);

    /* Seed noise */
    g_lcg_state = HAL_GetTick() ^ LCG_SEED;

    g_state          = STATE_IDLE;
    g_phase_tick     = 0;
    g_last_loop_tick = 0;
    g_adc_fault      = 0;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LAUNCH TRIGGER  —  call this to start the simulation sequence
 *  (wire to a button, UART command, or call directly for bench test)
 * ═══════════════════════════════════════════════════════════════════════════ */

void SSET03_StartLaunch(void)
{
    if (g_state != STATE_IDLE) return;
    g_launch_tick = HAL_GetTick();
    TransitionTo(STATE_IGNITION);
}

/* Call this to abort and safe all outputs */
void SSET03_Abort(void)
{
    DAC_AllOff();
    ERM_DynamicBrake();
    TransitionTo(STATE_IDLE);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  MAIN LOOP  —  call SSET03_Loop() from while(1) in main.c
 * ═══════════════════════════════════════════════════════════════════════════ */

void SSET03_Loop(void)
{
    uint32_t now = HAL_GetTick();

    /* Rate-limit to LOOP_PERIOD_MS */
    if ((now - g_last_loop_tick) < LOOP_PERIOD_MS) return;
    g_last_loop_tick = now;

    /* Abort if ADC fault latched */
    if (g_adc_fault) return;

    /* ADC current-sense safety check */
    ADC_SafetyCheck();
    if (g_adc_fault) return;

    /* Elapsed since launch (ms) */
    uint32_t elapsed_ms = (g_state != STATE_IDLE)
                          ? (now - g_launch_tick)
                          : 0u;

    /* Elapsed within current state */
    uint32_t dt_ms = now - g_phase_tick;

    /* ── State transitions ───────────────────────────────────────────── */
    switch (g_state) {
        case STATE_IDLE:
            /* Wait for SSET03_StartLaunch() */
            return;

        case STATE_IGNITION:
            if (elapsed_ms >= T_LIFTOFF_MS)
                TransitionTo(STATE_LIFTOFF);
            break;

        case STATE_LIFTOFF:
            if (elapsed_ms >= T_MAXQ_MS)
                TransitionTo(STATE_MAXQ);
            break;

        case STATE_MAXQ:
            if (elapsed_ms >= T_MAXQ_END_MS)
                TransitionTo(STATE_SRB_BURN);
            break;

        case STATE_SRB_BURN:
            if (elapsed_ms >= T_SEPARATION_MS)
                TransitionTo(STATE_SEPARATION);
            break;

        case STATE_SEPARATION:
            /* Separation shock lasts 5 ms then go to liquid burn */
            if (dt_ms >= 5u)
                TransitionTo(STATE_LIQUID_BURN);
            break;

        case STATE_LIQUID_BURN:
            if (elapsed_ms >= T_MECO_MS)
                TransitionTo(STATE_MECO);
            break;

        case STATE_MECO:
            /* Stay in MECO — system silenced */
            return;

        default:
            TransitionTo(STATE_IDLE);
            return;
    }

    /* Recalculate dt after possible transition */
    dt_ms = HAL_GetTick() - g_phase_tick;

    /* ── Compute actuator outputs for current state ───────────────────── */
    ActuatorOutput_t out = {0};

    switch (g_state) {
        case STATE_IGNITION:    out = State_Ignition(dt_ms);   break;
        case STATE_LIFTOFF:     out = State_Liftoff(dt_ms);    break;
        case STATE_MAXQ:        out = State_MaxQ(dt_ms);        break;
        case STATE_SRB_BURN:    out = State_SRB_Burn(dt_ms);   break;
        case STATE_SEPARATION:  out = State_Separation(dt_ms); break;
        case STATE_LIQUID_BURN: out = State_LiquidBurn(dt_ms); break;
        default:                                                break;
    }

    /* ── Apply to hardware ───────────────────────────────────────────── */
    Apply(&out);

    /* ── Optional debug print every 500 ms ──────────────────────────── */
#ifdef SSET03_DEBUG
    static uint32_t last_print = 0;
    if ((now - last_print) >= 500u) {
        last_print = now;
        Debug_PrintState(g_state, dt_ms, &out);
    }
#endif
}
