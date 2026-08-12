// #include "Dribbler.h"

// /*
//  * ============================================================================
//  *  DRIBBLER CASCADED SPEED CONTROL (outer RPM PI -> inner current PI -> duty)
//  * ============================================================================
//  *
//  * Commutation + sensing + INNER CURRENT LOOP: reproduced VERBATIM from
//  * lib/hallexti_iloop (40 kHz center-aligned PWM mode 2, EXTI hall six-step, ADC
//  * IN4/PA4 peak-sampled + median-5 + EMA(k=6), calibrated ~4.3 mA/count, current PI
//  * Kp=16/Ki=1 >>10 at 1 kHz with anti-windup + bumpless spin-up). The ONE change to
//  * the current loop: its target is now the LIVE s_cur_setpoint (mA) written by the
//  * outer speed loop, instead of a compile-time constant.
//  *
//  * ---- OUTER SPEED (RPM) LOOP -------------------------------------------------
//  * Feedback : RPM = cps * 10  (1 pole pair -> 6 commutations/rev -> rev/s = cps/6,
//  *            RPM = 60*rev/s = cps*10). cps measured from s_commutations over each
//  *            speed tick, EMA-smoothed (CPS_EMA_K) since a short window is jumpy.
//  * Setpoint : TARGET_RPM (compile-time, default 3500), reached via an ACCEL-LIMITED
//  *            RAMP (see STARTUP) -- the PI tracks a ramped internal setpoint, not the
//  *            raw target, so the error stays small and never winds up.
//  * Tick     : SPEED_TICK_MS = 10 ms (100 Hz) -- much slower than the 1 kHz current
//  *            loop; speed changes slowly so this is plenty.
//  * Law      : err   = RAMP_SETPOINT - RPM   (ramp -> TARGET_RPM)        [RPM]
//  *            integ += err                                              [RPM*ticks]
//  *            out   = (SPD_KP*err + SPD_KI*integ) >> SPD_SHIFT          [mA current setpoint]
//  * Fixed-pt : SPD_SHIFT = 8 (>>256).
//  *            SPD_KP = 16 -> 16/256 = 0.0625 mA/RPM.
//  *            SPD_KI = 1  -> 1/256  mA/(RPM*tick) = 0.39 mA/(RPM*s) at 100 Hz.
//  *            CONSERVATIVE STARTING GUESS -- the plant gain (RPM per mA) is unknown,
//  *            so these WILL need tuning; deliberately gentle to avoid oscillation.
//  * Clamp    : current setpoint clamped to [0, CUR_MAX], CUR_MAX = 2600 mA (near the
//  *            2.37 A rated, thermally safe). Anti-windup = CONDITIONAL INTEGRATION: undo
//  *            this tick's integration ONLY when the error pushes FURTHER into the saturated
//  *            rail (err>0 at the high rail, err<0 at the low rail); when the error points
//  *            OUT of saturation the integral is allowed to UNWIND. (The old symmetric
//  *            "always undo on saturation" froze the integral high -> setpoint stuck at
//  *            CUR_MAX even with RPM above target; this is the fix.)
//  * NOTE     : CUR_MAX caps the top reachable RPM. If TARGET_RPM needs more current
//  *            than CUR_MAX, the setpoint pins at CUR_MAX and RPM plateaus below target
//  *            -- that means 3500 is unreachable at 2600 mA and CUR_MAX must be raised.
//  *
//  * ---- STARTUP ----------------------------------------------------------------
//  * MINIMAL open-loop self-start: a small, brief kick (ISPINUP_DUTY for ISPINUP_MS) --
//  * only enough to break stiction and get the rotor commutating, so it hands off to
//  * closed loop at a LOW rpm well below target (NOT the old duty-150/750 ms kick, which
//  * overspun to ~5500 rpm before the loop engaged). At handoff, a one-time BUMPLESS
//  * cascade init: current setpoint = the current iFilt, inner integ preset so
//  * duty = ISPINUP_DUTY, outer integ preset so its output = the setpoint.
//  *
//  * ACCEL-LIMITED SETPOINT RAMP: instead of commanding the full TARGET_RPM instantly
//  * (which produced a large error -> integral windup -> ~6-7k RPM overshoot before the
//  * loop pulled back), the PI tracks an internal setpoint that is seeded ONCE from the
//  * first measured RPM and then advances toward TARGET_RPM at <= ACCEL_RPM_PER_S. The
//  * error therefore stays small throughout spin-up: no windup, no overshoot. The ramp
//  * is bidirectional, so a lower future target is approached at the same limited rate.
//  *
//  * ---- SAFETY -----------------------------------------------------------------
//  * Inner: DUTY_MAX=300 / DUTY_MIN=30. Outer: CUR_MAX=2600. 30 s auto-stop ->
//  * de-energise to standby. Bench 18 V, supply 3 A the outer backstop.
//  *
//  * Clock: SYSCLK = 48 MHz, TIM1 48 MHz, USART1 PCLK 48 MHz, ADC PCLK/4 = 12 MHz.
//  */

// /* ---- Speed loop (outer) tunables (compile-time; -D to override) ------------- */
// #ifndef TARGET_RPM
// #define TARGET_RPM 5000 /* commanded speed, RPM (= cps*10)             */
// #endif
// #ifndef SPD_KP
// #define SPD_KP 16 /* speed P gain (>> SPD_SHIFT); conservative    */
// #endif
// #ifndef SPD_KI
// #define SPD_KI 1 /* speed I gain (>> SPD_SHIFT, per speed tick)  */
// #endif
// #define SPD_SHIFT 8       /* fixed-point: cur_set = (SPD_KP*err + SPD_KI*integ) >> 8 */
// #define SPEED_TICK_MS 10U /* speed loop tick = 100 Hz                     */
// #define CUR_MAX 3000      /* current-setpoint clamp [0, CUR_MAX] mA        */
// #define CPS_EMA_K 4U      /* cps/RPM EMA: tau ~= 2^k * tick ~= 160 ms      */
// #ifndef ACCEL_RPM_PER_S
// #define ACCEL_RPM_PER_S 3500 /* setpoint ramp rate, RPM/s (~reach 3500 in ~1 s) */
// #endif
// /* per-tick ramp step (RPM); floored at 1 so a low ACCEL still advances */
// #define RAMP_STEP                                                     \
//   ((((int32_t)ACCEL_RPM_PER_S * (int32_t)SPEED_TICK_MS) / 1000) > 0   \
//        ? (((int32_t)ACCEL_RPM_PER_S * (int32_t)SPEED_TICK_MS) / 1000) \
//        : 1)

// /* ---- Current loop (inner) tunables -- UNCHANGED from lib/hallexti_iloop ------- */
// #ifndef ILOOP_KP
// #define ILOOP_KP 16
// #endif
// #ifndef ILOOP_KI
// #define ILOOP_KI 1
// #endif
// #define PI_SHIFT 10 /* fixed-point: duty = (KP*err + KI*integ) >> 10 */
// #define DUTY_MAX 300U
// #define DUTY_MIN 30U
// /* MINIMAL open-loop self-start kick: just enough to break stiction and get the rotor
//    commutating, then hand off to closed loop at a LOW rpm (well below target) so the
//    speed ramp climbs UP to target -- no open-loop overspin. Both -D-overridable; watch
//    the first rset in the dump (= handoff rpm): too high -> lower these; motor won't
//    start (rpm~0 / inv spikes) -> raise ISPINUP_DUTY. (Was 150U / 750U, which overspun
//    to ~5500 rpm before handoff.) */
// #ifndef ISPINUP_DUTY
// #define ISPINUP_DUTY 90U /* kick duty (of ARR=599, ~15%)                 */
// #endif
// #ifndef ISPINUP_MS
// #define ISPINUP_MS 200U /* kick duration: brief, hands off while still low */
// #endif
// #define CTRL_TICK_MS 1U /* current PI tick = 1 kHz                       */

// #ifndef SLOOP_RUN_MS
// #define SLOOP_RUN_MS 10000U /* run length (compile const / -DSLOOP_RUN_MS=; 30 s) */
// #endif

// /* ---- Stall / lockup protector (standalone safety layer) -------------------- *
//  * A STALL = commanded (rset > 0) but rpm < ST@ALL_RPM_MIN while the current setpoint
//  * is pinned near the cap (set >= CUR_MAX - STALL_CUR_MARGIN), held continuously for
//  * STALL_MS. Armed only STALL_GRACE_MS after the target became non-zero (run start),
//  * so a normal spin-up (rpm=0 while current ramps) can't trip it. All -D-overridable.
//  *
//  * NOTE: MotorDriver has no app_config.h -- MainBoard's app_config.h is a SEPARATE
//  * binary and cannot gate these thresholds, so the STALL_TEST profile + tunables live
//  * here with the other sloop config (this is the STSPIN binary's config). CMake
//  * forwards STALL_TEST and every threshold, so build with -DSTALL_TEST=1.
//  *
//  * STALL_TEST profile (loosens thresholds so a hand-load trips it fast on the bench):
//  *   STALL_TEST=1 : STALL_RPM_MIN=1500, STALL_MS=300  (test)
//  *   STALL_TEST=0 : STALL_RPM_MIN=300,  STALL_MS=500  (production, default)
//  * STALL_CUR_MARGIN=100 and STALL_GRACE_MS=1500 are the same in both. An explicit
//  * -DSTALL_RPM_MIN=/-DSTALL_MS= still overrides the profile.                          */
// #ifndef STALL_TEST
// #define STALL_TEST 0 /* 0 = production thresholds, 1 = loosened test    */
// #endif
// #if STALL_TEST
// #ifndef STALL_RPM_MIN
// #define STALL_RPM_MIN 1500 /* TEST: "not turning" if rpm < 1500               */
// #endif
// #ifndef STALL_MS
// #define STALL_MS 300U /* TEST: shorter continuous-hold requirement       */
// #endif
// #else
// #ifndef STALL_RPM_MIN
// #define STALL_RPM_MIN 300 /* PROD: below this rpm counts as "not turning"    */
// #endif
// #ifndef STALL_MS
// #define STALL_MS 500U /* PROD: condition must hold continuously this long */
// #endif
// #endif
// #ifndef STALL_CUR_MARGIN
// #define STALL_CUR_MARGIN 100 /* armed when set >= CUR_MAX - margin (>= 2500 mA)  */
// #endif
// #ifndef STALL_GRACE_MS
// #define STALL_GRACE_MS 1500U /* arm only this long after target became non-zero  */
// #endif
// #define STALL_TICKS ((uint32_t)(STALL_MS) / (uint32_t)(SPEED_TICK_MS)) /* dur in speed ticks */

// /* ---- Hall debounce (software glitch filter for the EXTI commutation) -------- *
//  * At high speed (~500 cps / 5000 rpm) an EXTI can fire mid-transition and hall_read()
//  * catches a momentary wrong or illegal code -> spurious/illegal commutation (inv spiked
//  * to 761 vs ~30 at 3500). Tigers-IC-filter style: before acting we re-read after a short
//  * fixed settle and commutate only if both reads agree; a disagreement is a filtered
//  * glitch (counted as filt) and the last valid step is kept. Commutation table + drive
//  * path are untouched. HALL_DEBOUNCE_SPINS = busy-wait NOP spins for the settle (volatile
//  * counter so it isn't collapsed); default ~a few us at 48 MHz -- bench-tune via
//  * -DHALL_DEBOUNCE_SPINS=. (MotorDriver has no app_config.h; MainBoard's is a separate
//  * binary, so this lives here with the sloop config -- see the STALL note above.) */
// #ifndef HALL_DEBOUNCE_SPINS
// #define HALL_DEBOUNCE_SPINS 40U /* ~4-6 us settle at 48 MHz (approx; tune on bench)  */
// #endif

// /* ---- Sensing tunables (UNCHANGED) ------------------------------------------ */
// #ifndef HALLEXTI_REVERSE
// #define HALLEXTI_REVERSE 1U
// #endif
// #define ISENSE_OFFSET_N 1024U
// #define ISENSE_MAX_SNAPS 24U
// #define ISENSE_SNAP_MS (SLOOP_RUN_MS / ISENSE_MAX_SNAPS) /* ~24 snaps span the run */
// #define ISENSE_CUR_MULT 140560L /* x0.80 field cal -> ~4.29 mA/count (REAL mA)   */
// #define ISENSE_MED_M 5U
// #define ISENSE_EMA_K 6U
// #define ISENSE_BLANK_CYCLES 4U
// #define ISENSE_RAIL 100U

// /* ---- PWM / timing constants (40 kHz, ARR=599) ------------------------------- */
// #define TIM1_ARR 599U
// #define DEADTIME_DTG 6U
// #define CCR4_ADC_TRIG (TIM1_ARR - 1U)

// /* ---- USART1 telemetry framing (8E1) ---------------------------------------- */
// #define USART1_FCK_HZ 48000000U
// #define USART1_BAUD 115200U
// #define USART1_BRR ((USART1_FCK_HZ + (USART1_BAUD / 2U)) / USART1_BAUD)

// /* ---- Per-phase OFF / PWM2 register macros -- VERBATIM from hallexti ------------ */
// #define CCMR1_PHASE1_OFF (TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_2)
// #define CCER_PHASE1_OFF (TIM_CCER_CC1E)
// #define CCMR1_PHASE1_PWM2 \
//   (TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_0 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1CE)
// #define CCER_PHASE1_PWM2 (TIM_CCER_CC1E | TIM_CCER_CC1NE)

// #define CCMR1_PHASE2_OFF (TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_2)
// #define CCER_PHASE2_OFF (TIM_CCER_CC2E)
// #define CCMR1_PHASE2_PWM2 \
//   (TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_0 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2CE)
// #define CCER_PHASE2_PWM2 (TIM_CCER_CC2E | TIM_CCER_CC2NE)

// #define CCMR2_PHASE3_OFF (TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_2)
// #define CCER_PHASE3_OFF (TIM_CCER_CC3E)
// #define CCMR2_PHASE3_PWM2 \
//   (TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_0 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3CE)
// #define CCER_PHASE3_PWM2 (TIM_CCER_CC3E | TIM_CCER_CC3NE)

// #define CCMR2_CH4_ADC (TIM_CCMR2_OC4M_0 | TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4M_2 | TIM_CCMR2_OC4PE)

// typedef enum { PH_FLOAT = 0, PH_PLUS, PH_MINUS } phase_role_t;

// static const phase_role_t s_states[6][3] = {
//     {PH_PLUS, PH_MINUS, PH_FLOAT}, {PH_PLUS, PH_FLOAT, PH_MINUS}, {PH_FLOAT, PH_PLUS, PH_MINUS},
//     {PH_MINUS, PH_PLUS, PH_FLOAT}, {PH_MINUS, PH_FLOAT, PH_PLUS}, {PH_FLOAT, PH_MINUS, PH_PLUS},
// };

// static const uint8_t HALL_TO_STEP[8] = {0, 4, 6, 5, 2, 3, 1, 0};

// /* ---- Commutation run state (VERBATIM) -------------------------------------- */
// static volatile uint8_t s_last_step = 0U;
// static volatile uint32_t s_commutations = 0U;
// static volatile uint32_t s_invalid = 0U;
// static volatile uint32_t s_filtered = 0U; /* edges rejected by hall debounce (reads disagreed)
// */ static volatile uint8_t s_started = 0U; static volatile uint32_t s_run_t0 = 0U; static
// volatile uint8_t s_com_blank = 0U; static volatile uint16_t s_duty = ISPINUP_DUTY;

// /* ---- ISENSE feedback state (UNCHANGED) ------------------------------------- */
// static uint16_t s_offset = 0U;
// static volatile int32_t s_ifilt_acc = 0;
// static volatile int32_t s_latest_ifilt = 0;
// static volatile uint8_t s_ifilt_init = 0U;
// static volatile uint8_t s_run_active = 0U;
// static volatile uint32_t s_railed = 0U;
// static volatile uint16_t s_ring[ISENSE_MED_M];
// static volatile uint32_t s_ring_idx = 0U;
// static volatile uint32_t s_ring_fill = 0U;

// /* ---- Cascade PI state ------------------------------------------------------ */
// static int32_t s_cur_setpoint = 0; /* speed-loop output = current-loop target (mA) */
// static int32_t s_integ = 0;        /* inner (current) integrator */
// static uint32_t s_pi_last = 0U;
// static int32_t s_spd_integ = 0;     /* outer (speed) integrator */
// static int32_t s_spd_err = 0;       /* last speed error (telemetry) */
// static int32_t s_ramp_setpoint = 0; /* accel-limited internal RPM setpoint fed to the PI */
// static uint8_t s_ramp_init = 0U;    /* seed s_ramp_setpoint from the first measured RPM */
// static uint32_t s_spd_last = 0U;
// static int32_t s_cps_acc = 0; /* cps EMA accumulator */
// static uint8_t s_cps_ema_init = 0U;
// static int32_t s_cps_filt = 0;
// static int32_t s_actualRPM = 0;
// static uint32_t s_cps_prev_spd = 0U;
// static uint8_t s_casc_init = 0U;

// /* ---- Telemetry state ------------------------------------------------------- */
// typedef struct {
//   int32_t rpm;
//   int32_t cps;
//   int32_t rset;
//   int32_t err;
//   int32_t integ;
//   int32_t setpoint;
//   int32_t ifilt;
//   uint16_t duty;
//   uint8_t stalled;
// } snap_t;
// static snap_t s_snaps[ISENSE_MAX_SNAPS];
// static uint32_t s_nsnaps = 0U;
// static uint32_t s_snap_last = 0U;

// static uint8_t s_stopped = 0U;
// static int32_t s_final_rpm = 0, s_final_cps = 0, s_final_set = 0, s_final_ifilt = 0;
// static uint16_t s_final_duty = 0U;

// /* ---- Stall protector state ------------------------------------------------- */
// static uint8_t s_stalled = 0U;      /* latched stall fault (bridge stays off)      */
// static uint8_t s_stall_trip = 0U;   /* detector -> task: trip requested this tick   */
// static uint32_t s_stall_ticks = 0U; /* consecutive speed ticks the stall cond held  */
// static uint32_t s_print_idx = 0U;
// static uint32_t s_print_last = 0U;
// static uint32_t s_led_last = 0U; /* LED-only toggle timestamp (100 ms) */

// /* ---- USART1 TX-only telemetry on PA14 (VERBATIM) --------------------------- */
// static void usart1_init(void) {
//   GPIO_InitTypeDef g = {0};
//   __HAL_RCC_GPIOA_CLK_ENABLE();
//   g.Pin = GPIO_PIN_14;
//   g.Mode = GPIO_MODE_AF_PP;
//   g.Pull = GPIO_NOPULL;
//   g.Speed = GPIO_SPEED_FREQ_HIGH;
//   g.Alternate = GPIO_AF1_USART1;
//   HAL_GPIO_Init(GPIOA, &g);

//   __HAL_RCC_USART1_CLK_ENABLE();
//   USART1->CR1 = 0U;
//   USART1->BRR = USART1_BRR;
//   USART1->CR2 = 0U;
//   USART1->CR3 = 0U;
//   USART1->CR1 = USART_CR1_M | USART_CR1_PCE | USART_CR1_TE; /* 8E1 */
//   USART1->CR1 |= USART_CR1_UE;
// }

// static void usart1_write(const char* buf, uint32_t len) {
//   for (uint32_t i = 0; i < len; i++) {
//     while (!(USART1->ISR & USART_ISR_TXE)) {
//     }
//     USART1->TDR = (uint8_t)buf[i];
//   }
// }

// static void usart1_puts(const char* s) {
//   uint32_t n = 0;
//   while (s[n] != '\0') {
//     n++;
//   }
//   usart1_write(s, n);
// }

// static void usart1_put_u32(uint32_t v) {
//   char tmp[10];
//   char out[10];
//   uint32_t i = 0;
//   if (v == 0U) {
//     usart1_write("0", 1);
//     return;
//   }
//   while (v > 0U && i < sizeof(tmp)) {
//     tmp[i++] = (char)('0' + (v % 10U));
//     v /= 10U;
//   }
//   uint32_t j = 0;
//   while (i > 0U) {
//     out[j++] = tmp[--i];
//   }
//   usart1_write(out, j);
// }

// static void usart1_put_i32(int32_t v) {
//   if (v < 0) {
//     usart1_write("-", 1);
//     usart1_put_u32((uint32_t)(-(int64_t)v));
//   } else {
//     usart1_put_u32((uint32_t)v);
//   }
// }

// static int32_t isense_to_mA(int32_t raw) {
//   int32_t d = raw - (int32_t)s_offset;
//   return (int32_t)(((int64_t)d * ISENSE_CUR_MULT) >> 15);
// }

// static uint16_t median5(void) {
//   uint16_t a[ISENSE_MED_M];
//   for (uint32_t i = 0; i < ISENSE_MED_M; i++) {
//     a[i] = s_ring[i];
//   }
//   for (uint32_t i = 1; i < ISENSE_MED_M; i++) {
//     uint16_t k = a[i];
//     int32_t j = (int32_t)i - 1;
//     while (j >= 0 && a[j] > k) {
//       a[j + 1] = a[j];
//       j--;
//     }
//     a[j + 1] = k;
//   }
//   return a[ISENSE_MED_M / 2U];
// }

// /* ---- Hall reader (VERBATIM) ------------------------------------------------ */
// static uint8_t hall_read(void) {
//   uint8_t h1 = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ? 1U : 0U;
//   uint8_t h2 = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_SET) ? 1U : 0U;
//   uint8_t h3 = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_SET) ? 1U : 0U;
//   return (uint8_t)((h3 << 2) | (h2 << 1) | h1);
// }

// /* ---- Bridge + gate-driver GPIO (VERBATIM) ---------------------------------- */
// static void bridge_gpio_init(void) {
//   GPIO_InitTypeDef g = {0};
//   __HAL_RCC_GPIOA_CLK_ENABLE();
//   __HAL_RCC_GPIOB_CLK_ENABLE();
//   __HAL_RCC_GPIOF_CLK_ENABLE();

//   g.Mode = GPIO_MODE_AF_PP;
//   g.Pull = GPIO_PULLDOWN;
//   g.Speed = GPIO_SPEED_FREQ_LOW;
//   g.Alternate = GPIO_AF2_TIM1;

//   g.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_12;
//   HAL_GPIO_Init(GPIOA, &g);
//   g.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
//   HAL_GPIO_Init(GPIOB, &g);

//   g.Mode = GPIO_MODE_OUTPUT_PP;
//   g.Pull = GPIO_NOPULL;
//   g.Alternate = 0;
//   g.Pin = GPIO_PIN_11;
//   HAL_GPIO_Init(GPIOA, &g);
//   HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);

//   g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
//   HAL_GPIO_Init(GPIOF, &g);
//   HAL_GPIO_WritePin(GPIOF, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
// }

// /* ---- TIM1 bring-up (VERBATIM + CH4/OC4REF peak ADC trigger) ----------------- */
// static void tim1_init(void) {
//   __HAL_RCC_TIM1_CLK_ENABLE();

//   TIM1->PSC = 0;
//   TIM1->ARR = TIM1_ARR;
//   TIM1->RCR = 0;

//   TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CMS_0 | TIM_CR1_CKD_0;
//   TIM1->CR2 = TIM_CR2_CCPC | TIM_CR2_MMS_0 | TIM_CR2_MMS_1 | TIM_CR2_MMS_2; /* TRGO=OC4REF */

//   TIM1->SMCR = TIM_SMCR_OCCS | TIM_SMCR_ETF | TIM_SMCR_TS;

//   TIM1->DIER = 0;
//   TIM1->SR = 0;

//   TIM1->CCMR1 = CCMR1_PHASE1_OFF | CCMR1_PHASE2_OFF;
//   TIM1->CCMR2 = CCMR2_PHASE3_OFF | CCMR2_CH4_ADC;
//   TIM1->CCER = CCER_PHASE1_OFF | CCER_PHASE2_OFF | CCER_PHASE3_OFF;
//   TIM1->CCR1 = TIM1_ARR;
//   TIM1->CCR2 = TIM1_ARR;
//   TIM1->CCR3 = TIM1_ARR;
//   TIM1->CCR4 = CCR4_ADC_TRIG;
//   TIM1->EGR = TIM_EGR_UG | TIM_EGR_COMG;

//   SYSCFG->CFGR2 |= SYSCFG_CFGR2_SRAM_PARITY_LOCK | SYSCFG_CFGR2_LOCKUP_LOCK;

//   TIM1->BDTR = TIM_BDTR_OSSR | TIM_BDTR_OSSI | (DEADTIME_DTG << TIM_BDTR_DTG_Pos) | TIM_BDTR_BKE
//   |
//                TIM_BDTR_BKP;

//   TIM1->BDTR |= TIM_BDTR_MOE;
//   TIM1->CR1 |= TIM_CR1_CEN;
//   TIM1->EGR = TIM_EGR_UG | TIM_EGR_COMG;
//   TIM1->SR = 0;
// }

// /* ---- Stage + latch a commutation vector (VERBATIM) ------------------------- */
// static void set_commutation_state(uint8_t state, uint16_t duty) {
//   if (state > 5U) {
//     return;
//   }
//   if (duty >= TIM1_ARR) {
//     duty = (uint16_t)(TIM1_ARR - 1U);
//   }

//   const phase_role_t* r = s_states[state];

//   const uint16_t ccr_plus = (uint16_t)(TIM1_ARR - duty);
//   const uint16_t ccr_minus = (uint16_t)TIM1_ARR;
//   const uint16_t ccr_off = (uint16_t)TIM1_ARR;

//   uint32_t ccmr1 = 0, ccmr2 = 0, ccer = 0;
//   uint32_t ccr[3];

//   if (r[0] == PH_FLOAT) {
//     ccmr1 |= CCMR1_PHASE1_OFF;
//     ccer |= CCER_PHASE1_OFF;
//     ccr[0] = ccr_off;
//   } else {
//     ccmr1 |= CCMR1_PHASE1_PWM2;
//     ccer |= CCER_PHASE1_PWM2;
//     ccr[0] = (r[0] == PH_PLUS) ? ccr_plus : ccr_minus;
//   }

//   if (r[1] == PH_FLOAT) {
//     ccmr1 |= CCMR1_PHASE2_OFF;
//     ccer |= CCER_PHASE2_OFF;
//     ccr[1] = ccr_off;
//   } else {
//     ccmr1 |= CCMR1_PHASE2_PWM2;
//     ccer |= CCER_PHASE2_PWM2;
//     ccr[1] = (r[1] == PH_PLUS) ? ccr_plus : ccr_minus;
//   }

//   if (r[2] == PH_FLOAT) {
//     ccmr2 |= CCMR2_PHASE3_OFF;
//     ccer |= CCER_PHASE3_OFF;
//     ccr[2] = ccr_off;
//   } else {
//     ccmr2 |= CCMR2_PHASE3_PWM2;
//     ccer |= CCER_PHASE3_PWM2;
//     ccr[2] = (r[2] == PH_PLUS) ? ccr_plus : ccr_minus;
//   }

//   TIM1->CCMR1 = ccmr1;
//   TIM1->CCMR2 = ccmr2 | CCMR2_CH4_ADC;
//   TIM1->CCER = ccer;
//   TIM1->CCR1 = ccr[0];
//   TIM1->CCR2 = ccr[1];
//   TIM1->CCR3 = ccr[2];

//   TIM1->EGR = TIM_EGR_COMG;
// }

// static void all_phases_off(void) {
//   TIM1->CCMR1 = CCMR1_PHASE1_OFF | CCMR1_PHASE2_OFF;
//   TIM1->CCMR2 = CCMR2_PHASE3_OFF | CCMR2_CH4_ADC;
//   TIM1->CCER = CCER_PHASE1_OFF | CCER_PHASE2_OFF | CCER_PHASE3_OFF;
//   TIM1->CCR1 = TIM1_ARR;
//   TIM1->CCR2 = TIM1_ARR;
//   TIM1->CCR3 = TIM1_ARR;
//   TIM1->EGR = TIM_EGR_COMG;
// }

// static void deenergise(void) {
//   all_phases_off();
//   TIM1->BDTR &= ~TIM_BDTR_MOE;
//   TIM1->CR1 &= ~TIM_CR1_CEN;
//   HAL_GPIO_WritePin(GPIOF, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_RESET);
// }

// /* ---- Commutate step (VERBATIM, applies LIVE s_duty) ------------------------ */
// static void hallexti_commutate(void) {
//   uint8_t code = (uint8_t)(hall_read() & 0x07U);

//   /* Confirmation re-read: let the halls settle a few us, then read again. If the two
//      reads disagree it's a mid-transition glitch -> reject (keep last valid step, don't
//      commutate). Only gates whether we act on this edge; table + drive path unchanged. */
//   for (volatile uint32_t s = 0U; s < HALL_DEBOUNCE_SPINS; ++s) {
//     __NOP();
//   }
//   if ((uint8_t)(hall_read() & 0x07U) != code) {
//     s_filtered++;
//     return;
//   }

//   uint8_t step = HALL_TO_STEP[code];

//   if (step == 0U) {
//     s_invalid++;
//     return;
//   }

//   if (HALLEXTI_REVERSE) {
//     step = (uint8_t)((((uint32_t)step - 1U + 3U) % 6U) + 1U);
//   }

//   if (step != s_last_step) {
//     s_last_step = step;
//     set_commutation_state((uint8_t)(step - 1U), s_duty);
//     s_commutations++;
//     s_com_blank = ISENSE_BLANK_CYCLES;
//     if (!s_started) {
//       s_started = 1U;
//       s_run_t0 = HAL_GetTick();
//     }
//   }
// }

// /* ---- Hall EXTI vectors (VERBATIM) ------------------------------------------ */
// extern "C" void EXTI0_1_IRQHandler(void) {
//   EXTI->PR = (EXTI_PR_PR0 | EXTI_PR_PR1);
//   hallexti_commutate();
// }

// extern "C" void EXTI2_3_IRQHandler(void) {
//   EXTI->PR = EXTI_PR_PR2;
//   hallexti_commutate();
// }

// static void hall_exti_init(void) {
//   GPIO_InitTypeDef g = {0};
//   __HAL_RCC_GPIOA_CLK_ENABLE();
//   __HAL_RCC_SYSCFG_CLK_ENABLE();

//   g.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
//   g.Mode = GPIO_MODE_IT_RISING_FALLING;
//   g.Pull = GPIO_PULLDOWN;
//   g.Speed = GPIO_SPEED_FREQ_LOW;
//   HAL_GPIO_Init(GPIOA, &g);

//   NVIC_SetPriority(EXTI0_1_IRQn, 0U);
//   NVIC_EnableIRQ(EXTI0_1_IRQn);
//   NVIC_SetPriority(EXTI2_3_IRQn, 0U);
//   NVIC_EnableIRQ(EXTI2_3_IRQn);
// }

// /* ---- ADC on IN4 (VERBATIM) ------------------------------------------------- */
// static void isense_adc_init(void) {
//   GPIO_InitTypeDef g = {0};
//   __HAL_RCC_GPIOA_CLK_ENABLE();
//   g.Pin = GPIO_PIN_4;
//   g.Mode = GPIO_MODE_ANALOG;
//   g.Pull = GPIO_NOPULL;
//   HAL_GPIO_Init(GPIOA, &g);

//   RCC->APB2ENR |= RCC_APB2ENR_ADCEN;
//   (void)RCC->APB2ENR;

//   ADC1->CFGR2 = ADC_CFGR2_CKMODE_1;

//   if (ADC1->CR & ADC_CR_ADEN) {
//     ADC1->CR |= ADC_CR_ADDIS;
//     while (ADC1->CR & ADC_CR_ADEN) {
//     }
//   }
//   ADC1->CFGR1 &= ~ADC_CFGR1_DMAEN;
//   ADC1->CR |= ADC_CR_ADCAL;
//   while (ADC1->CR & ADC_CR_ADCAL) {
//   }

//   ADC1->ISR = ADC_ISR_ADRDY;
//   ADC1->CR |= ADC_CR_ADEN;
//   while (!(ADC1->ISR & ADC_ISR_ADRDY)) {
//   }

//   ADC1->CHSELR = ADC_CHSELR_CHSEL4;
//   ADC1->SMPR = ADC_SMPR_SMP_0;
//   ADC1->CFGR1 = ADC_CFGR1_OVRMOD;
// }

// static uint16_t isense_adc_convert_sw(void) {
//   ADC1->CR |= ADC_CR_ADSTART;
//   while (!(ADC1->ISR & ADC_ISR_EOC)) {
//   }
//   return (uint16_t)(ADC1->DR & 0x0FFFU);
// }

// static uint16_t isense_capture_offset(uint32_t n) {
//   uint32_t sum = 0U;
//   for (uint32_t i = 0; i < n; i++) {
//     sum += isense_adc_convert_sw();
//   }
//   return (uint16_t)(sum / n);
// }

// static void isense_adc_start_triggered(void) {
//   if (ADC1->CR & ADC_CR_ADSTART) {
//     ADC1->CR |= ADC_CR_ADSTP;
//     while (ADC1->CR & ADC_CR_ADSTP) {
//     }
//   }

//   ADC1->CFGR1 = ADC_CFGR1_OVRMOD | ADC_CFGR1_EXTEN_0;
//   ADC1->ISR = ADC_ISR_EOC | ADC_ISR_OVR;
//   ADC1->IER |= ADC_IER_EOCIE;

//   NVIC_SetPriority(ADC1_IRQn, 2U);
//   NVIC_EnableIRQ(ADC1_IRQn);

//   ADC1->CR |= ADC_CR_ADSTART;
// }

// /* ---- EOC ISR: peak sample -> iFilt (VERBATIM) ------------------------------ */
// extern "C" void ADC1_IRQHandler(void) {
//   if (ADC1->ISR & ADC_ISR_OVR) {
//     ADC1->ISR = ADC_ISR_OVR;
//   }
//   if (!(ADC1->ISR & ADC_ISR_EOC)) {
//     return;
//   }

//   uint16_t raw = (uint16_t)(ADC1->DR & 0x0FFFU);
//   ADC1->CR |= ADC_CR_ADSTART;

//   if (raw < ISENSE_RAIL || raw > (4095U - ISENSE_RAIL)) {
//     s_railed++;
//   }

//   if (!s_run_active) {
//     return;
//   }
//   if (s_com_blank) {
//     s_com_blank--;
//     return;
//   }

//   s_ring[s_ring_idx] = raw;
//   s_ring_idx = (s_ring_idx + 1U) % ISENSE_MED_M;
//   if (s_ring_fill < ISENSE_MED_M) {
//     s_ring_fill++;
//     return;
//   }

//   uint16_t med = median5();
//   if (!s_ifilt_init) {
//     s_ifilt_acc = (int32_t)med << ISENSE_EMA_K;
//     s_ifilt_init = 1U;
//   } else {
//     s_ifilt_acc += (int32_t)med - (s_ifilt_acc >> ISENSE_EMA_K);
//   }
//   s_latest_ifilt = s_ifilt_acc >> ISENSE_EMA_K;
// }

// /* ---- INNER current PI (1 kHz) -- UNCHANGED law; target = s_cur_setpoint ----- */
// static void sloop_cur_update(uint32_t now) {
//   if ((uint32_t)(now - s_pi_last) < CTRL_TICK_MS) {
//     return;
//   }
//   s_pi_last = now;

//   int32_t ifilt = isense_to_mA(s_latest_ifilt);
//   int32_t err = s_cur_setpoint - ifilt;

//   s_integ += err;
//   int32_t out = ((int32_t)ILOOP_KP * err + (int32_t)ILOOP_KI * s_integ) >> PI_SHIFT;

//   if (out > (int32_t)DUTY_MAX) {
//     s_integ -= err;
//     out = (int32_t)DUTY_MAX;
//   } else if (out < (int32_t)DUTY_MIN) {
//     s_integ -= err;
//     out = (int32_t)DUTY_MIN;
//   }

//   s_duty = (uint16_t)out;
// }

// /* ---- OUTER speed PI (100 Hz) -> current setpoint --------------------------- */
// static void sloop_spd_update(uint32_t now) {
//   if ((uint32_t)(now - s_spd_last) < SPEED_TICK_MS) {
//     return;
//   }
//   s_spd_last = now;

//   /* RPM = cps*10; cps from commutations over this tick, EMA-smoothed. */
//   uint32_t n = s_commutations;
//   int32_t delta = (int32_t)(n - s_cps_prev_spd);
//   s_cps_prev_spd = n;
//   int32_t cps_inst = delta * (int32_t)(1000U / SPEED_TICK_MS); /* commutations/s */

//   if (!s_cps_ema_init) {
//     s_cps_acc = cps_inst << CPS_EMA_K;
//     s_cps_ema_init = 1U;
//   } else {
//     s_cps_acc += cps_inst - (s_cps_acc >> CPS_EMA_K);
//   }
//   s_cps_filt = s_cps_acc >> CPS_EMA_K;
//   s_actualRPM = s_cps_filt * 10;

//   /* Acceleration-limited setpoint: ramp an internal setpoint from the motor's
//      measured RPM toward TARGET_RPM at <= ACCEL_RPM_PER_S, so the speed error stays
//      small during spin-up (no windup, no overshoot) and future target steps are
//      rate-limited too. Seeded ONCE from the first measured RPM -> bumpless. */
//   if (!s_ramp_init) {
//     /* Seed from the measured handoff rpm, but never ABOVE target: with the minimal
//        kick this is a low rpm and the ramp climbs UP; if the kick ever overspun, the
//        seed is capped at TARGET so the ramp still only descends via the PI, never
//        starting above target. */
//     s_ramp_setpoint = (s_actualRPM > (int32_t)TARGET_RPM) ? (int32_t)TARGET_RPM : s_actualRPM;
//     s_ramp_init = 1U;
//   }
//   if (s_ramp_setpoint < (int32_t)TARGET_RPM) {
//     s_ramp_setpoint += RAMP_STEP;
//     if (s_ramp_setpoint > (int32_t)TARGET_RPM) {
//       s_ramp_setpoint = (int32_t)TARGET_RPM;
//     }
//   } else if (s_ramp_setpoint > (int32_t)TARGET_RPM) {
//     s_ramp_setpoint -= RAMP_STEP;
//     if (s_ramp_setpoint < (int32_t)TARGET_RPM) {
//       s_ramp_setpoint = (int32_t)TARGET_RPM;
//     }
//   }

//   int32_t err = s_ramp_setpoint - s_actualRPM; /* track the ramped setpoint */
//   s_spd_err = err;                             /* for telemetry (verify sign) */
//   s_spd_integ += err;
//   int32_t out = ((int32_t)SPD_KP * err + (int32_t)SPD_KI * s_spd_integ) >> SPD_SHIFT;

//   /* Conditional integration: clamp the output, but undo this tick's integration ONLY
//      if the error pushed FURTHER into the saturated rail. When err points OUT of the
//      rail the integral is left to UNWIND (so RPM > target can pull the setpoint down). */
//   if (out > (int32_t)CUR_MAX) {
//     out = (int32_t)CUR_MAX;
//     if (err > 0) {
//       s_spd_integ -= err;
//     }
//   } else if (out < 0) {
//     out = 0;
//     if (err < 0) {
//       s_spd_integ -= err;
//     }
//   }

//   s_cur_setpoint = out;

//   /* ---- Stall / lockup detection (once per speed tick; count ticks, no extra timer).
//      Armed only after STALL_GRACE_MS from run start (s_run_t0 = first commutation, i.e.
//      when the target became non-zero) so a normal spin-up can't trip it. Trip when the
//      motor is commanded but stuck: rpm below STALL_RPM_MIN while the setpoint is pinned
//      within STALL_CUR_MARGIN of the cap, held continuously for STALL_MS. */
//   if (!s_stalled) {
//     uint8_t armed = ((uint32_t)(now - s_run_t0) >= STALL_GRACE_MS);
//     uint8_t commanded = (s_ramp_setpoint > 0);
//     if (armed && commanded && (s_actualRPM < (int32_t)STALL_RPM_MIN) &&
//         (s_cur_setpoint >= ((int32_t)CUR_MAX - (int32_t)STALL_CUR_MARGIN))) {
//       if (++s_stall_ticks >= STALL_TICKS) {
//         s_stall_trip = 1U;
//       }
//     } else {
//       s_stall_ticks = 0U;
//     }
//   }
// }

// /* ---- Public: bring-up (offset FIRST, then spin-up) ------------------------- */
// void hallexti_sloop_init(void) {
//   usart1_init();
//   bridge_gpio_init();
//   isense_adc_init();

//   HAL_Delay(50);

//   s_offset = isense_capture_offset(ISENSE_OFFSET_N);

//   s_duty = ISPINUP_DUTY;
//   tim1_init();
//   isense_adc_start_triggered();

//   usart1_puts("SLOOP start\r\n");

//   hall_exti_init();

//   s_run_active = 1U;
//   hallexti_commutate(); /* SELF-START at ISPINUP_DUTY; sets run_t0 */
// }

// /* ---- Post-run slow dump: one line per ~1 s, repeating forever --------------- */
// static void sloop_print_step(void) {
//   uint32_t now = HAL_GetTick();

//   /* LED heartbeat: fast blink at 100 ms independent of the 1 s print cadence. */
//   if ((uint32_t)(now - s_led_last) >= 1000U) {
//     s_led_last = now;
//     HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_7);
//   }

//   if ((uint32_t)(now - s_print_last) < 1000U) {
//     return;
//   }
//   s_print_last = now;

//   uint32_t line = s_print_idx;

//   if (line == 0U) {
//     usart1_puts("=== SLOOP tgt");
//     usart1_put_u32((uint32_t)TARGET_RPM);
//     usart1_puts("rpm sKp");
//     usart1_put_u32((uint32_t)SPD_KP);
//     usart1_puts(" sKi");
//     usart1_put_u32((uint32_t)SPD_KI);
//     usart1_puts(" ===\r\n");
//   } else if (line == 1U) {
//     usart1_puts("off=");
//     usart1_put_u32((uint32_t)s_offset);
//     usart1_puts("\r\n");
//   } else if (line < 2U + s_nsnaps) {
//     uint32_t i = line - 2U;
//     usart1_puts("s");
//     usart1_put_u32(i);
//     usart1_puts(" rpm=");
//     usart1_put_i32(s_snaps[i].rpm);
//     usart1_puts(" cps=");
//     usart1_put_i32(s_snaps[i].cps);
//     usart1_puts(" rset=");
//     usart1_put_i32(s_snaps[i].rset);
//     usart1_puts(" err=");
//     usart1_put_i32(s_snaps[i].err);
//     usart1_puts(" integ=");
//     usart1_put_i32(s_snaps[i].integ);
//     usart1_puts(" set=");
//     usart1_put_i32(s_snaps[i].setpoint);
//     usart1_puts(" iF=");
//     usart1_put_i32(s_snaps[i].ifilt);
//     usart1_puts(" d=");
//     usart1_put_u32((uint32_t)s_snaps[i].duty);
//     usart1_puts(" stalled=");
//     usart1_put_u32((uint32_t)s_snaps[i].stalled); /* per-tick captured */
//     usart1_puts("\r\n");
//   } else if (line == 2U + s_nsnaps) {
//     usart1_puts("tgtRPM=");
//     usart1_put_u32((uint32_t)TARGET_RPM);
//     usart1_puts(" rpm=");
//     usart1_put_i32(s_final_rpm);
//     usart1_puts(" set=");
//     usart1_put_i32(s_final_set);
//     usart1_puts("mA iF=");
//     usart1_put_i32(s_final_ifilt);
//     usart1_puts(" d=");
//     usart1_put_u32((uint32_t)s_final_duty);
//     usart1_puts(" stalled=");
//     usart1_put_u32((uint32_t)s_stalled); /* final latched state */
//     usart1_puts("\r\n");
//   } else if (line == 3U + s_nsnaps) {
//     usart1_puts("cps=");
//     usart1_put_i32(s_final_cps);
//     usart1_puts(" inv=");
//     usart1_put_u32(s_invalid);
//     usart1_puts(" filt=");
//     usart1_put_u32(s_filtered);
//     usart1_puts(" railed=");
//     usart1_put_u32(s_railed);
//     usart1_puts(" stalled=");
//     usart1_put_u32((uint32_t)s_stalled);
//     usart1_puts("\r\n");
//   } else {
//     usart1_puts("\r\n");
//   }

//   s_print_idx++;
//   if (s_print_idx > 4U + s_nsnaps) {
//     s_print_idx = 0U;
//   }
// }

// /* ---- De-energize + latch stopped + capture finals (run timeout AND stall trip) --- */
// static void sloop_shutdown(uint32_t now) {
//   NVIC_DisableIRQ(EXTI0_1_IRQn);
//   NVIC_DisableIRQ(EXTI2_3_IRQn);
//   s_run_active = 0U;
//   deenergise();
//   NVIC_DisableIRQ(ADC1_IRQn);
//   ADC1->CR |= ADC_CR_ADSTP;

//   s_final_rpm = s_actualRPM;
//   s_final_cps = s_cps_filt;
//   s_final_set = s_cur_setpoint;
//   s_final_ifilt = isense_to_mA(s_latest_ifilt);
//   s_final_duty = s_duty;

//   s_stopped = 1U;
//   s_print_idx = 0U;
//   s_print_last = now - 1000U;
// }

// /* ---- Public: main-loop step ------------------------------------------------- */
// void hallexti_sloop_task(void) {
//   uint32_t now = HAL_GetTick();

//   /* Stall trip: fault de-energize via the SAME OFF path as the run timeout, then latch.
//      Bridge stays off; from here the task only prints (never re-energizes). The latch
//      clears only when the target returns to 0 -- TARGET_RPM is a compile constant here,
//      so in practice a reset clears it (a future runtime target would zero it). */
//   if (!s_stopped && s_started && s_stall_trip && !s_stalled) {
//     s_stalled = 1U;
//     usart1_puts("STALL rpm=");
//     usart1_put_i32(s_actualRPM);
//     usart1_puts(" set=");
//     usart1_put_i32(s_cur_setpoint);
//     usart1_puts(" iF=");
//     usart1_put_i32(isense_to_mA(s_latest_ifilt));
//     usart1_puts("\r\n");
//     sloop_shutdown(now);
//   }

//   if (!s_stopped && s_started && (uint32_t)(now - s_run_t0) >= SLOOP_RUN_MS) {
//     sloop_shutdown(now);
//   }

//   if (!s_stopped) {
//     if (s_started) {
//       uint32_t t = (uint32_t)(now - s_run_t0);
//       if (t < ISPINUP_MS) {
//         s_duty = ISPINUP_DUTY; /* fixed spin-up */
//       } else {
//         if (!s_casc_init) {
//           /* Bumpless cascade handoff. */
//           int32_t if0 = isense_to_mA(s_latest_ifilt);
//           s_cur_setpoint = if0;
//           s_integ =
//               ((int32_t)ISPINUP_DUTY << PI_SHIFT) / (int32_t)ILOOP_KI; /* duty=ISPINUP_DUTY */
//           s_spd_integ =
//               ((int32_t)s_cur_setpoint << SPD_SHIFT) / (int32_t)SPD_KI; /* out=setpoint */
//           s_pi_last = now;
//           s_spd_last = now;
//           s_cps_prev_spd = s_commutations;
//           s_casc_init = 1U;
//         }
//         sloop_spd_update(now); /* outer speed PI (100 Hz) -> s_cur_setpoint */
//         sloop_cur_update(now); /* inner current PI (1 kHz) -> s_duty        */
//       }

//       if ((uint32_t)(now - s_snap_last) >= ISENSE_SNAP_MS && s_nsnaps < ISENSE_MAX_SNAPS) {
//         s_snap_last = now;
//         s_snaps[s_nsnaps].rpm = s_actualRPM;
//         s_snaps[s_nsnaps].cps = s_cps_filt;
//         s_snaps[s_nsnaps].rset = s_ramp_setpoint;
//         s_snaps[s_nsnaps].err = s_spd_err;
//         s_snaps[s_nsnaps].integ = s_spd_integ;
//         s_snaps[s_nsnaps].setpoint = s_cur_setpoint;
//         s_snaps[s_nsnaps].ifilt = isense_to_mA(s_latest_ifilt);
//         s_snaps[s_nsnaps].duty = s_duty;
//         s_snaps[s_nsnaps].stalled = s_stalled; /* flag AS IT WAS this tick */
//         s_nsnaps++;
//       }
//     }
//   } else {
//     sloop_print_step();
//   }
// }

#include "Dribbler.h"

/*
 * ============================================================================
 *  DRIBBLER CASCADED SPEED CONTROL (outer RPM PI -> inner current PI -> duty)
 * ============================================================================
 *
 * Commutation + sensing + INNER CURRENT LOOP: reproduced VERBATIM from
 * lib/hallexti_iloop (40 kHz center-aligned PWM mode 2, EXTI hall six-step, ADC
 * IN4/PA4 peak-sampled + median-5 + EMA(k=6), calibrated ~4.3 mA/count, current PI
 * Kp=16/Ki=1 >>10 at 1 kHz with anti-windup + bumpless spin-up). The ONE change to
 * the current loop: its target is now the LIVE s_cur_setpoint (mA) written by the
 * outer speed loop, instead of a compile-time constant.
 *
 * ---- OUTER SPEED (RPM) LOOP -------------------------------------------------
 * Feedback : RPM = cps * 10  (1 pole pair -> 6 commutations/rev -> rev/s = cps/6,
 *            RPM = 60*rev/s = cps*10). cps measured from s_commutations over each
 *            speed tick, EMA-smoothed (CPS_EMA_K) since a short window is jumpy.
 * Setpoint : TARGET_RPM (compile-time, default 3500), reached via an ACCEL-LIMITED
 *            RAMP (see STARTUP) -- the PI tracks a ramped internal setpoint, not the
 *            raw target, so the error stays small and never winds up.
 * Tick     : SPEED_TICK_MS = 10 ms (100 Hz) -- much slower than the 1 kHz current
 *            loop; speed changes slowly so this is plenty.
 * Law      : err   = RAMP_SETPOINT - RPM   (ramp -> TARGET_RPM)        [RPM]
 *            integ += err                                              [RPM*ticks]
 *            out   = (SPD_KP*err + SPD_KI*integ) >> SPD_SHIFT          [mA current setpoint]
 * Fixed-pt : SPD_SHIFT = 8 (>>256).
 *            SPD_KP = 16 -> 16/256 = 0.0625 mA/RPM.
 *            SPD_KI = 1  -> 1/256  mA/(RPM*tick) = 0.39 mA/(RPM*s) at 100 Hz.
 *            CONSERVATIVE STARTING GUESS -- the plant gain (RPM per mA) is unknown,
 *            so these WILL need tuning; deliberately gentle to avoid oscillation.
 * Clamp    : current setpoint clamped to [0, CUR_MAX], CUR_MAX = 2600 mA (near the
 *            2.37 A rated, thermally safe). Anti-windup = CONDITIONAL INTEGRATION: undo
 *            this tick's integration ONLY when the error pushes FURTHER into the saturated
 *            rail (err>0 at the high rail, err<0 at the low rail); when the error points
 *            OUT of saturation the integral is allowed to UNWIND. (The old symmetric
 *            "always undo on saturation" froze the integral high -> setpoint stuck at
 *            CUR_MAX even with RPM above target; this is the fix.)
 * NOTE     : CUR_MAX caps the top reachable RPM. If TARGET_RPM needs more current
 *            than CUR_MAX, the setpoint pins at CUR_MAX and RPM plateaus below target
 *            -- that means 3500 is unreachable at 2600 mA and CUR_MAX must be raised.
 *
 * ---- STARTUP ----------------------------------------------------------------
 * MINIMAL open-loop self-start: a small, brief kick (ISPINUP_DUTY for ISPINUP_MS) --
 * only enough to break stiction and get the rotor commutating, so it hands off to
 * closed loop at a LOW rpm well below target (NOT the old duty-150/750 ms kick, which
 * overspun to ~5500 rpm before the loop engaged). At handoff, a one-time BUMPLESS
 * cascade init: current setpoint = the current iFilt, inner integ preset so
 * duty = ISPINUP_DUTY, outer integ preset so its output = the setpoint.
 *
 * ACCEL-LIMITED SETPOINT RAMP: instead of commanding the full TARGET_RPM instantly
 * (which produced a large error -> integral windup -> ~6-7k RPM overshoot before the
 * loop pulled back), the PI tracks an internal setpoint that is seeded ONCE from the
 * first measured RPM and then advances toward TARGET_RPM at <= ACCEL_RPM_PER_S. The
 * error therefore stays small throughout spin-up: no windup, no overshoot. The ramp
 * is bidirectional, so a lower future target is approached at the same limited rate.
 *
 * ---- SAFETY -----------------------------------------------------------------
 * Inner: DUTY_MAX=300 / DUTY_MIN=30. Outer: CUR_MAX=2600. 30 s auto-stop ->
 * de-energise to standby. Bench 18 V, supply 3 A the outer backstop.
 *
 * Clock: SYSCLK = 48 MHz, TIM1 48 MHz, USART1 PCLK 48 MHz, ADC PCLK/4 = 12 MHz.
 */

/* ---- Speed loop (outer) tunables (compile-time; -D to override) ------------- */
#ifndef TARGET_RPM
#define TARGET_RPM 3500 /* commanded speed, RPM (= cps*10)             */
#endif
#ifndef SPD_KP
#define SPD_KP 16 /* speed P gain (>> SPD_SHIFT); conservative    */
#endif
#ifndef SPD_KI
#define SPD_KI 1 /* speed I gain (>> SPD_SHIFT, per speed tick)  */
#endif
#define SPD_SHIFT 8       /* fixed-point: cur_set = (SPD_KP*err + SPD_KI*integ) >> 8 */
#define SPEED_TICK_MS 10U /* speed loop tick = 100 Hz                     */
#define CUR_MAX 2600      /* current-setpoint clamp [0, CUR_MAX] mA        */
#define CPS_EMA_K 4U      /* cps/RPM EMA: tau ~= 2^k * tick ~= 160 ms      */
#ifndef ACCEL_RPM_PER_S
#define ACCEL_RPM_PER_S 3500 /* setpoint ramp rate, RPM/s (~reach 3500 in ~1 s) */
#endif
/* per-tick ramp step (RPM); floored at 1 so a low ACCEL still advances */
#define RAMP_STEP                                                     \
  ((((int32_t)ACCEL_RPM_PER_S * (int32_t)SPEED_TICK_MS) / 1000) > 0   \
       ? (((int32_t)ACCEL_RPM_PER_S * (int32_t)SPEED_TICK_MS) / 1000) \
       : 1)

/* ---- Current loop (inner) tunables -- UNCHANGED from lib/hallexti_iloop ------- */
#ifndef ILOOP_KP
#define ILOOP_KP 16
#endif
#ifndef ILOOP_KI
#define ILOOP_KI 1
#endif
#define PI_SHIFT 10 /* fixed-point: duty = (KP*err + KI*integ) >> 10 */
#define DUTY_MAX 300U
#define DUTY_MIN 30U
/* MINIMAL open-loop self-start kick: just enough to break stiction and get the rotor
   commutating, then hand off to closed loop at a LOW rpm (well below target) so the
   speed ramp climbs UP to target -- no open-loop overspin. Both -D-overridable; watch
   the first rset in the dump (= handoff rpm): too high -> lower these; motor won't
   start (rpm~0 / inv spikes) -> raise ISPINUP_DUTY. (Was 150U / 750U, which overspun
   to ~5500 rpm before handoff.) */
#ifndef ISPINUP_DUTY
#define ISPINUP_DUTY 90U /* kick duty (of ARR=599, ~15%)                 */
#endif
#ifndef ISPINUP_MS
#define ISPINUP_MS 200U /* kick duration: brief, hands off while still low */
#endif
#define CTRL_TICK_MS 1U /* current PI tick = 1 kHz                       */

#ifndef SLOOP_RUN_MS
#define SLOOP_RUN_MS 50000U /* run length (compile const / -DSLOOP_RUN_MS=; 30 s) */
#endif

/* ---- Stall / lockup protector (standalone safety layer) -------------------- *
 * A STALL = commanded (rset > 0) but rpm < ST@ALL_RPM_MIN while the current setpoint
 * is pinned near the cap (set >= CUR_MAX - STALL_CUR_MARGIN), held continuously for
 * STALL_MS. Armed only STALL_GRACE_MS after the target became non-zero (run start),
 * so a normal spin-up (rpm=0 while current ramps) can't trip it. All -D-overridable.
 *
 * NOTE: MotorDriver has no app_config.h -- MainBoard's app_config.h is a SEPARATE
 * binary and cannot gate these thresholds, so the STALL_TEST profile + tunables live
 * here with the other sloop config (this is the STSPIN binary's config). CMake
 * forwards STALL_TEST and every threshold, so build with -DSTALL_TEST=1.
 *
 * STALL_TEST profile (loosens thresholds so a hand-load trips it fast on the bench):
 *   STALL_TEST=1 : STALL_RPM_MIN=1500, STALL_MS=300  (test)
 *   STALL_TEST=0 : STALL_RPM_MIN=300,  STALL_MS=500  (production, default)
 * STALL_CUR_MARGIN=100 and STALL_GRACE_MS=1500 are the same in both. An explicit
 * -DSTALL_RPM_MIN=/-DSTALL_MS= still overrides the profile.                          */
#ifndef STALL_TEST
#define STALL_TEST 0 /* 0 = production thresholds, 1 = loosened test    */
#endif
#if STALL_TEST
#ifndef STALL_RPM_MIN
#define STALL_RPM_MIN 1500 /* TEST: "not turning" if rpm < 1500               */
#endif
#ifndef STALL_MS
#define STALL_MS 300U /* TEST: shorter continuous-hold requirement       */
#endif
#else
#ifndef STALL_RPM_MIN
#define STALL_RPM_MIN 300 /* PROD: below this rpm counts as "not turning"    */
#endif
#ifndef STALL_MS
#define STALL_MS 500U /* PROD: condition must hold continuously this long */
#endif
#endif
#ifndef STALL_CUR_MARGIN
#define STALL_CUR_MARGIN 100 /* armed when set >= CUR_MAX - margin (>= 2500 mA)  */
#endif
#ifndef STALL_GRACE_MS
#define STALL_GRACE_MS 1500U /* arm only this long after target became non-zero  */
#endif
#define STALL_TICKS ((uint32_t)(STALL_MS) / (uint32_t)(SPEED_TICK_MS)) /* dur in speed ticks */

/* ---- Hall debounce (software glitch filter for the EXTI commutation) -------- *
 * At high speed (~500 cps / 5000 rpm) an EXTI can fire mid-transition and hall_read()
 * catches a momentary wrong or illegal code -> spurious/illegal commutation (inv spiked
 * to 761 vs ~30 at 3500). Tigers-IC-filter style: before acting we re-read after a short
 * fixed settle and commutate only if both reads agree; a disagreement is a filtered
 * glitch (counted as filt) and the last valid step is kept. Commutation table + drive
 * path are untouched. HALL_DEBOUNCE_SPINS = busy-wait NOP spins for the settle (volatile
 * counter so it isn't collapsed); default ~a few us at 48 MHz -- bench-tune via
 * -DHALL_DEBOUNCE_SPINS=. (MotorDriver has no app_config.h; MainBoard's is a separate
 * binary, so this lives here with the sloop config -- see the STALL note above.) */
#ifndef HALL_DEBOUNCE_SPINS
#define HALL_DEBOUNCE_SPINS 40U /* ~4-6 us settle at 48 MHz (approx; tune on bench)  */
#endif

/* ---- Sensing tunables (UNCHANGED) ------------------------------------------ */
#ifndef HALLEXTI_REVERSE
#define HALLEXTI_REVERSE 0U
#endif
#define ISENSE_OFFSET_N 1024U
#define ISENSE_MAX_SNAPS 24U
#define ISENSE_SNAP_MS (SLOOP_RUN_MS / ISENSE_MAX_SNAPS) /* ~24 snaps span the run */
#define ISENSE_CUR_MULT 140560L /* x0.80 field cal -> ~4.29 mA/count (REAL mA)   */
#define ISENSE_MED_M 5U
#define ISENSE_EMA_K 6U
#define ISENSE_BLANK_CYCLES 4U
#define ISENSE_RAIL 100U

/* ---- PWM / timing constants (40 kHz, ARR=599) ------------------------------- */
#define TIM1_ARR 599U
#define DEADTIME_DTG 6U
#define CCR4_ADC_TRIG (TIM1_ARR - 1U)

/* ---- USART1 telemetry framing (8E1) ---------------------------------------- */
#define USART1_FCK_HZ 48000000U
#define USART1_BAUD 115200U
#define USART1_BRR ((USART1_FCK_HZ + (USART1_BAUD / 2U)) / USART1_BAUD)

/* ---- Per-phase OFF / PWM2 register macros -- VERBATIM from hallexti ------------ */
#define CCMR1_PHASE1_OFF (TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_2)
#define CCER_PHASE1_OFF (TIM_CCER_CC1E)
#define CCMR1_PHASE1_PWM2 \
  (TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_0 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1CE)
#define CCER_PHASE1_PWM2 (TIM_CCER_CC1E | TIM_CCER_CC1NE)

#define CCMR1_PHASE2_OFF (TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_2)
#define CCER_PHASE2_OFF (TIM_CCER_CC2E)
#define CCMR1_PHASE2_PWM2 \
  (TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_0 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2CE)
#define CCER_PHASE2_PWM2 (TIM_CCER_CC2E | TIM_CCER_CC2NE)

#define CCMR2_PHASE3_OFF (TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_2)
#define CCER_PHASE3_OFF (TIM_CCER_CC3E)
#define CCMR2_PHASE3_PWM2 \
  (TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_0 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3CE)
#define CCER_PHASE3_PWM2 (TIM_CCER_CC3E | TIM_CCER_CC3NE)

#define CCMR2_CH4_ADC (TIM_CCMR2_OC4M_0 | TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4M_2 | TIM_CCMR2_OC4PE)

typedef enum { PH_FLOAT = 0, PH_PLUS, PH_MINUS } phase_role_t;

static const phase_role_t s_states[6][3] = {
    {PH_PLUS, PH_MINUS, PH_FLOAT}, {PH_PLUS, PH_FLOAT, PH_MINUS}, {PH_FLOAT, PH_PLUS, PH_MINUS},
    {PH_MINUS, PH_PLUS, PH_FLOAT}, {PH_MINUS, PH_FLOAT, PH_PLUS}, {PH_FLOAT, PH_MINUS, PH_PLUS},
};

static const uint8_t HALL_TO_STEP[8] = {0, 4, 6, 5, 2, 3, 1, 0};

/* ---- Commutation run state (VERBATIM) -------------------------------------- */
static volatile uint8_t s_last_step = 0U;
static volatile uint32_t s_commutations = 0U;
static volatile uint32_t s_invalid = 0U;
static volatile uint32_t s_filtered = 0U; /* edges rejected by hall debounce (reads disagreed) */
static volatile uint8_t s_started = 0U;
static volatile uint32_t s_run_t0 = 0U;
static volatile uint8_t s_com_blank = 0U;
static volatile uint16_t s_duty = ISPINUP_DUTY;

/* ---- ISENSE feedback state (UNCHANGED) ------------------------------------- */
static uint16_t s_offset = 0U;
static volatile int32_t s_ifilt_acc = 0;
static volatile int32_t s_latest_ifilt = 0;
static volatile uint8_t s_ifilt_init = 0U;
static volatile uint8_t s_run_active = 0U;
static volatile uint32_t s_railed = 0U;
static volatile uint16_t s_ring[ISENSE_MED_M];
static volatile uint32_t s_ring_idx = 0U;
static volatile uint32_t s_ring_fill = 0U;

/* ---- Cascade PI state ------------------------------------------------------ */
static int32_t s_cur_setpoint = 0; /* speed-loop output = current-loop target (mA) */
static int32_t s_integ = 0;        /* inner (current) integrator */
static uint32_t s_pi_last = 0U;
static int32_t s_spd_integ = 0;     /* outer (speed) integrator */
static int32_t s_spd_err = 0;       /* last speed error (telemetry) */
static int32_t s_ramp_setpoint = 0; /* accel-limited internal RPM setpoint fed to the PI */
static uint8_t s_ramp_init = 0U;    /* seed s_ramp_setpoint from the first measured RPM */
static uint32_t s_spd_last = 0U;
static int32_t s_cps_acc = 0; /* cps EMA accumulator */
static uint8_t s_cps_ema_init = 0U;
static int32_t s_cps_filt = 0;
static int32_t s_actualRPM = 0;
static uint32_t s_cps_prev_spd = 0U;
static uint8_t s_casc_init = 0U;

/* ---- Telemetry state ------------------------------------------------------- */
typedef struct {
  int32_t rpm;
  int32_t cps;
  int32_t rset;
  int32_t err;
  int32_t integ;
  int32_t setpoint;
  int32_t ifilt;
  uint16_t duty;
  uint8_t stalled;
} snap_t;
static snap_t s_snaps[ISENSE_MAX_SNAPS];
static uint32_t s_nsnaps = 0U;
static uint32_t s_snap_last = 0U;

static uint8_t s_stopped = 0U;
static int32_t s_final_rpm = 0, s_final_cps = 0, s_final_set = 0, s_final_ifilt = 0;
static uint16_t s_final_duty = 0U;

/* ---- Stall protector state ------------------------------------------------- */
static uint8_t s_stalled = 0U;      /* latched stall fault (bridge stays off)      */
static uint8_t s_stall_trip = 0U;   /* detector -> task: trip requested this tick   */
static uint32_t s_stall_ticks = 0U; /* consecutive speed ticks the stall cond held  */
static uint32_t s_print_idx = 0U;
static uint32_t s_print_last = 0U;
static uint32_t s_led_last = 0U; /* LED-only toggle timestamp (100 ms) */

static volatile uint8_t s_uart_rx_buf = 0xFF;

/* ---- USART1 TX-only telemetry on PA14 (VERBATIM) --------------------------- */
static void usart1_init(void) {
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  g.Pin = GPIO_PIN_14 | GPIO_PIN_15;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  g.Alternate = GPIO_AF1_USART1;
  HAL_GPIO_Init(GPIOA, &g);

  __HAL_RCC_DMA1_CLK_ENABLE();
  DMA1_Channel3->CCR = 0;
  DMA1_Channel3->CPAR = (uint32_t)&USART1->RDR;
  DMA1_Channel3->CMAR = (uint32_t)&s_uart_rx_buf;
  DMA1_Channel3->CNDTR = 1;
  DMA1_Channel3->CCR = DMA_CCR_CIRC | DMA_CCR_EN;

  __HAL_RCC_USART1_CLK_ENABLE();
  USART1->CR1 = 0U;
  USART1->BRR = USART1_BRR;
  USART1->CR2 = 0U;
  USART1->CR3 = USART_CR3_DMAR;
  USART1->CR1 = USART_CR1_M | USART_CR1_PCE | USART_CR1_TE | USART_CR1_RE; /* 8E1 */
  USART1->CR1 |= USART_CR1_UE;
}

static void usart1_write(const char* buf, uint32_t len) {
  for (uint32_t i = 0; i < len; i++) {
    while (!(USART1->ISR & USART_ISR_TXE)) {
    }
    USART1->TDR = (uint8_t)buf[i];
  }
}

static void usart1_puts(const char* s) {
  uint32_t n = 0;
  while (s[n] != '\0') {
    n++;
  }
  usart1_write(s, n);
}

static void usart1_put_u32(uint32_t v) {
  char tmp[10];
  char out[10];
  uint32_t i = 0;
  if (v == 0U) {
    usart1_write("0", 1);
    return;
  }
  while (v > 0U && i < sizeof(tmp)) {
    tmp[i++] = (char)('0' + (v % 10U));
    v /= 10U;
  }
  uint32_t j = 0;
  while (i > 0U) {
    out[j++] = tmp[--i];
  }
  usart1_write(out, j);
}

static void usart1_put_i32(int32_t v) {
  if (v < 0) {
    usart1_write("-", 1);
    usart1_put_u32((uint32_t)(-(int64_t)v));
  } else {
    usart1_put_u32((uint32_t)v);
  }
}

static int32_t isense_to_mA(int32_t raw) {
  int32_t d = raw - (int32_t)s_offset;
  return (int32_t)(((int64_t)d * ISENSE_CUR_MULT) >> 15);
}

static uint16_t median5(void) {
  uint16_t a[ISENSE_MED_M];
  for (uint32_t i = 0; i < ISENSE_MED_M; i++) {
    a[i] = s_ring[i];
  }
  for (uint32_t i = 1; i < ISENSE_MED_M; i++) {
    uint16_t k = a[i];
    int32_t j = (int32_t)i - 1;
    while (j >= 0 && a[j] > k) {
      a[j + 1] = a[j];
      j--;
    }
    a[j + 1] = k;
  }
  return a[ISENSE_MED_M / 2U];
}

/* ---- Hall reader (VERBATIM) ------------------------------------------------ */
static uint8_t hall_read(void) {
  uint8_t h1 = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ? 1U : 0U;
  uint8_t h2 = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_SET) ? 1U : 0U;
  uint8_t h3 = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_SET) ? 1U : 0U;
  return (uint8_t)((h3 << 2) | (h2 << 1) | h1);
}

/* ---- Bridge + gate-driver GPIO (VERBATIM) ---------------------------------- */
static void bridge_gpio_init(void) {
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();

  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_PULLDOWN;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Alternate = GPIO_AF2_TIM1;

  g.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_12;
  HAL_GPIO_Init(GPIOA, &g);
  g.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
  HAL_GPIO_Init(GPIOB, &g);

  g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Pull = GPIO_NOPULL;
  g.Alternate = 0;
  g.Pin = GPIO_PIN_11;
  HAL_GPIO_Init(GPIOA, &g);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);

  g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  HAL_GPIO_Init(GPIOF, &g);
  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
}

/* ---- TIM1 bring-up (VERBATIM + CH4/OC4REF peak ADC trigger) ----------------- */
static void tim1_init(void) {
  __HAL_RCC_TIM1_CLK_ENABLE();

  TIM1->PSC = 0;
  TIM1->ARR = TIM1_ARR;
  TIM1->RCR = 0;

  TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CMS_0 | TIM_CR1_CKD_0;
  TIM1->CR2 = TIM_CR2_CCPC | TIM_CR2_MMS_0 | TIM_CR2_MMS_1 | TIM_CR2_MMS_2; /* TRGO=OC4REF */

  TIM1->SMCR = TIM_SMCR_OCCS | TIM_SMCR_ETF | TIM_SMCR_TS;

  TIM1->DIER = 0;
  TIM1->SR = 0;

  TIM1->CCMR1 = CCMR1_PHASE1_OFF | CCMR1_PHASE2_OFF;
  TIM1->CCMR2 = CCMR2_PHASE3_OFF | CCMR2_CH4_ADC;
  TIM1->CCER = CCER_PHASE1_OFF | CCER_PHASE2_OFF | CCER_PHASE3_OFF;
  TIM1->CCR1 = TIM1_ARR;
  TIM1->CCR2 = TIM1_ARR;
  TIM1->CCR3 = TIM1_ARR;
  TIM1->CCR4 = CCR4_ADC_TRIG;
  TIM1->EGR = TIM_EGR_UG | TIM_EGR_COMG;

  SYSCFG->CFGR2 |= SYSCFG_CFGR2_SRAM_PARITY_LOCK | SYSCFG_CFGR2_LOCKUP_LOCK;

  TIM1->BDTR = TIM_BDTR_OSSR | TIM_BDTR_OSSI | (DEADTIME_DTG << TIM_BDTR_DTG_Pos) | TIM_BDTR_BKE |
               TIM_BDTR_BKP;

  TIM1->BDTR |= TIM_BDTR_MOE;
  TIM1->CR1 |= TIM_CR1_CEN;
  TIM1->EGR = TIM_EGR_UG | TIM_EGR_COMG;
  TIM1->SR = 0;
}

/* ---- Stage + latch a commutation vector (VERBATIM) ------------------------- */
static void set_commutation_state(uint8_t state, uint16_t duty) {
  if (state > 5U) {
    return;
  }
  if (duty >= TIM1_ARR) {
    duty = (uint16_t)(TIM1_ARR - 1U);
  }

  const phase_role_t* r = s_states[state];

  const uint16_t ccr_plus = (uint16_t)(TIM1_ARR - duty);
  const uint16_t ccr_minus = (uint16_t)TIM1_ARR;
  const uint16_t ccr_off = (uint16_t)TIM1_ARR;

  uint32_t ccmr1 = 0, ccmr2 = 0, ccer = 0;
  uint32_t ccr[3];

  if (r[0] == PH_FLOAT) {
    ccmr1 |= CCMR1_PHASE1_OFF;
    ccer |= CCER_PHASE1_OFF;
    ccr[0] = ccr_off;
  } else {
    ccmr1 |= CCMR1_PHASE1_PWM2;
    ccer |= CCER_PHASE1_PWM2;
    ccr[0] = (r[0] == PH_PLUS) ? ccr_plus : ccr_minus;
  }

  if (r[1] == PH_FLOAT) {
    ccmr1 |= CCMR1_PHASE2_OFF;
    ccer |= CCER_PHASE2_OFF;
    ccr[1] = ccr_off;
  } else {
    ccmr1 |= CCMR1_PHASE2_PWM2;
    ccer |= CCER_PHASE2_PWM2;
    ccr[1] = (r[1] == PH_PLUS) ? ccr_plus : ccr_minus;
  }

  if (r[2] == PH_FLOAT) {
    ccmr2 |= CCMR2_PHASE3_OFF;
    ccer |= CCER_PHASE3_OFF;
    ccr[2] = ccr_off;
  } else {
    ccmr2 |= CCMR2_PHASE3_PWM2;
    ccer |= CCER_PHASE3_PWM2;
    ccr[2] = (r[2] == PH_PLUS) ? ccr_plus : ccr_minus;
  }

  TIM1->CCMR1 = ccmr1;
  TIM1->CCMR2 = ccmr2 | CCMR2_CH4_ADC;
  TIM1->CCER = ccer;
  TIM1->CCR1 = ccr[0];
  TIM1->CCR2 = ccr[1];
  TIM1->CCR3 = ccr[2];

  TIM1->EGR = TIM_EGR_COMG;
}

static void all_phases_off(void) {
  TIM1->CCMR1 = CCMR1_PHASE1_OFF | CCMR1_PHASE2_OFF;
  TIM1->CCMR2 = CCMR2_PHASE3_OFF | CCMR2_CH4_ADC;
  TIM1->CCER = CCER_PHASE1_OFF | CCER_PHASE2_OFF | CCER_PHASE3_OFF;
  TIM1->CCR1 = TIM1_ARR;
  TIM1->CCR2 = TIM1_ARR;
  TIM1->CCR3 = TIM1_ARR;
  TIM1->EGR = TIM_EGR_COMG;
}

static void deenergise(void) {
  all_phases_off();
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  TIM1->CR1 &= ~TIM_CR1_CEN;
  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_RESET);
}

/* ---- Commutate step (VERBATIM, applies LIVE s_duty) ------------------------ */
static void hallexti_commutate(void) {
  uint8_t code = (uint8_t)(hall_read() & 0x07U);

  /* Confirmation re-read: let the halls settle a few us, then read again. If the two
     reads disagree it's a mid-transition glitch -> reject (keep last valid step, don't
     commutate). Only gates whether we act on this edge; table + drive path unchanged. */
  for (volatile uint32_t s = 0U; s < HALL_DEBOUNCE_SPINS; ++s) {
    __NOP();
  }
  if ((uint8_t)(hall_read() & 0x07U) != code) {
    s_filtered++;
    return;
  }

  uint8_t step = HALL_TO_STEP[code];

  if (step == 0U) {
    s_invalid++;
    return;
  }

  if (HALLEXTI_REVERSE) {
    step = (uint8_t)((((uint32_t)step - 1U + 3U) % 6U) + 1U);
  }

  if (step != s_last_step) {
    s_last_step = step;
    set_commutation_state((uint8_t)(step - 1U), s_duty);
    s_commutations++;
    s_com_blank = ISENSE_BLANK_CYCLES;
    if (!s_started) {
      s_started = 1U;
      s_run_t0 = HAL_GetTick();
    }
  }
}

/* ---- Hall EXTI vectors (VERBATIM) ------------------------------------------ */
void EXTI0_1_IRQHandler(void) {
  EXTI->PR = (EXTI_PR_PR0 | EXTI_PR_PR1);
  hallexti_commutate();
}

void EXTI2_3_IRQHandler(void) {
  EXTI->PR = EXTI_PR_PR2;
  hallexti_commutate();
}

static void hall_exti_init(void) {
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_SYSCFG_CLK_ENABLE();

  g.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
  g.Mode = GPIO_MODE_IT_RISING_FALLING;
  g.Pull = GPIO_PULLDOWN;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &g);

  NVIC_SetPriority(EXTI0_1_IRQn, 0U);
  NVIC_EnableIRQ(EXTI0_1_IRQn);
  NVIC_SetPriority(EXTI2_3_IRQn, 0U);
  NVIC_EnableIRQ(EXTI2_3_IRQn);
}

/* ---- ADC on IN4 (VERBATIM) ------------------------------------------------- */
static void isense_adc_init(void) {
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  g.Pin = GPIO_PIN_4;
  g.Mode = GPIO_MODE_ANALOG;
  g.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &g);

  RCC->APB2ENR |= RCC_APB2ENR_ADCEN;
  (void)RCC->APB2ENR;

  ADC1->CFGR2 = ADC_CFGR2_CKMODE_1;

  if (ADC1->CR & ADC_CR_ADEN) {
    ADC1->CR |= ADC_CR_ADDIS;
    while (ADC1->CR & ADC_CR_ADEN) {
    }
  }
  ADC1->CFGR1 &= ~ADC_CFGR1_DMAEN;
  ADC1->CR |= ADC_CR_ADCAL;
  while (ADC1->CR & ADC_CR_ADCAL) {
  }

  ADC1->ISR = ADC_ISR_ADRDY;
  ADC1->CR |= ADC_CR_ADEN;
  while (!(ADC1->ISR & ADC_ISR_ADRDY)) {
  }

  ADC1->CHSELR = ADC_CHSELR_CHSEL4;
  ADC1->SMPR = ADC_SMPR_SMP_0;
  ADC1->CFGR1 = ADC_CFGR1_OVRMOD;
}

static uint16_t isense_adc_convert_sw(void) {
  ADC1->CR |= ADC_CR_ADSTART;
  while (!(ADC1->ISR & ADC_ISR_EOC)) {
  }
  return (uint16_t)(ADC1->DR & 0x0FFFU);
}

static uint16_t isense_capture_offset(uint32_t n) {
  uint32_t sum = 0U;
  for (uint32_t i = 0; i < n; i++) {
    sum += isense_adc_convert_sw();
  }
  return (uint16_t)(sum / n);
}

static void isense_adc_start_triggered(void) {
  if (ADC1->CR & ADC_CR_ADSTART) {
    ADC1->CR |= ADC_CR_ADSTP;
    while (ADC1->CR & ADC_CR_ADSTP) {
    }
  }

  ADC1->CFGR1 = ADC_CFGR1_OVRMOD | ADC_CFGR1_EXTEN_0;
  ADC1->ISR = ADC_ISR_EOC | ADC_ISR_OVR;
  ADC1->IER |= ADC_IER_EOCIE;

  NVIC_SetPriority(ADC1_IRQn, 2U);
  NVIC_EnableIRQ(ADC1_IRQn);

  ADC1->CR |= ADC_CR_ADSTART;
}

/* ---- EOC ISR: peak sample -> iFilt (VERBATIM) ------------------------------ */
void ADC1_IRQHandler(void) {
  if (ADC1->ISR & ADC_ISR_OVR) {
    ADC1->ISR = ADC_ISR_OVR;
  }
  if (!(ADC1->ISR & ADC_ISR_EOC)) {
    return;
  }

  uint16_t raw = (uint16_t)(ADC1->DR & 0x0FFFU);
  ADC1->CR |= ADC_CR_ADSTART;

  if (raw < ISENSE_RAIL || raw > (4095U - ISENSE_RAIL)) {
    s_railed++;
  }

  if (!s_run_active) {
    return;
  }
  if (s_com_blank) {
    s_com_blank--;
    return;
  }

  s_ring[s_ring_idx] = raw;
  s_ring_idx = (s_ring_idx + 1U) % ISENSE_MED_M;
  if (s_ring_fill < ISENSE_MED_M) {
    s_ring_fill++;
    return;
  }

  uint16_t med = median5();
  if (!s_ifilt_init) {
    s_ifilt_acc = (int32_t)med << ISENSE_EMA_K;
    s_ifilt_init = 1U;
  } else {
    s_ifilt_acc += (int32_t)med - (s_ifilt_acc >> ISENSE_EMA_K);
  }
  s_latest_ifilt = s_ifilt_acc >> ISENSE_EMA_K;
}

/* ---- INNER current PI (1 kHz) -- UNCHANGED law; target = s_cur_setpoint ----- */
static void sloop_cur_update(uint32_t now) {
  if ((uint32_t)(now - s_pi_last) < CTRL_TICK_MS) {
    return;
  }
  s_pi_last = now;

  int32_t ifilt = isense_to_mA(s_latest_ifilt);
  int32_t err = s_cur_setpoint - ifilt;

  s_integ += err;
  int32_t out = ((int32_t)ILOOP_KP * err + (int32_t)ILOOP_KI * s_integ) >> PI_SHIFT;

  if (out > (int32_t)DUTY_MAX) {
    s_integ -= err;
    out = (int32_t)DUTY_MAX;
  } else if (out < (int32_t)DUTY_MIN) {
    s_integ -= err;
    out = (int32_t)DUTY_MIN;
  }

  s_duty = (uint16_t)out;
}

/* ---- OUTER speed PI (100 Hz) -> current setpoint --------------------------- */
static void sloop_spd_update(uint32_t now) {
  if ((uint32_t)(now - s_spd_last) < SPEED_TICK_MS) {
    return;
  }
  s_spd_last = now;

  /* RPM = cps*10; cps from commutations over this tick, EMA-smoothed. */
  uint32_t n = s_commutations;
  int32_t delta = (int32_t)(n - s_cps_prev_spd);
  s_cps_prev_spd = n;
  int32_t cps_inst = delta * (int32_t)(1000U / SPEED_TICK_MS); /* commutations/s */

  if (!s_cps_ema_init) {
    s_cps_acc = cps_inst << CPS_EMA_K;
    s_cps_ema_init = 1U;
  } else {
    s_cps_acc += cps_inst - (s_cps_acc >> CPS_EMA_K);
  }
  s_cps_filt = s_cps_acc >> CPS_EMA_K;
  s_actualRPM = s_cps_filt * 10;

  /* Acceleration-limited setpoint: ramp an internal setpoint from the motor's
     measured RPM toward TARGET_RPM at <= ACCEL_RPM_PER_S, so the speed error stays
     small during spin-up (no windup, no overshoot) and future target steps are
     rate-limited too. Seeded ONCE from the first measured RPM -> bumpless. */
  if (!s_ramp_init) {
    /* Seed from the measured handoff rpm, but never ABOVE target: with the minimal
       kick this is a low rpm and the ramp climbs UP; if the kick ever overspun, the
       seed is capped at TARGET so the ramp still only descends via the PI, never
       starting above target. */
    s_ramp_setpoint = (s_actualRPM > (int32_t)TARGET_RPM) ? (int32_t)TARGET_RPM : s_actualRPM;
    s_ramp_init = 1U;
  }
  if (s_ramp_setpoint < (int32_t)TARGET_RPM) {
    s_ramp_setpoint += RAMP_STEP;
    if (s_ramp_setpoint > (int32_t)TARGET_RPM) {
      s_ramp_setpoint = (int32_t)TARGET_RPM;
    }
  } else if (s_ramp_setpoint > (int32_t)TARGET_RPM) {
    s_ramp_setpoint -= RAMP_STEP;
    if (s_ramp_setpoint < (int32_t)TARGET_RPM) {
      s_ramp_setpoint = (int32_t)TARGET_RPM;
    }
  }

  int32_t err = s_ramp_setpoint - s_actualRPM; /* track the ramped setpoint */
  s_spd_err = err;                             /* for telemetry (verify sign) */
  s_spd_integ += err;
  int32_t out = ((int32_t)SPD_KP * err + (int32_t)SPD_KI * s_spd_integ) >> SPD_SHIFT;

  /* Conditional integration: clamp the output, but undo this tick's integration ONLY
     if the error pushed FURTHER into the saturated rail. When err points OUT of the
     rail the integral is left to UNWIND (so RPM > target can pull the setpoint down). */
  if (out > (int32_t)CUR_MAX) {
    out = (int32_t)CUR_MAX;
    if (err > 0) {
      s_spd_integ -= err;
    }
  } else if (out < 0) {
    out = 0;
    if (err < 0) {
      s_spd_integ -= err;
    }
  }

  s_cur_setpoint = out;

  /* ---- Stall / lockup detection (once per speed tick; count ticks, no extra timer).
     Armed only after STALL_GRACE_MS from run start (s_run_t0 = first commutation, i.e.
     when the target became non-zero) so a normal spin-up can't trip it. Trip when the
     motor is commanded but stuck: rpm below STALL_RPM_MIN while the setpoint is pinned
     within STALL_CUR_MARGIN of the cap, held continuously for STALL_MS. */
  if (!s_stalled) {
    uint8_t armed = ((uint32_t)(now - s_run_t0) >= STALL_GRACE_MS);
    uint8_t commanded = (s_ramp_setpoint > 0);
    if (armed && commanded && (s_actualRPM < (int32_t)STALL_RPM_MIN) &&
        (s_cur_setpoint >= ((int32_t)CUR_MAX - (int32_t)STALL_CUR_MARGIN))) {
      if (++s_stall_ticks >= STALL_TICKS) {
        s_stall_trip = 1U;
      }
    } else {
      s_stall_ticks = 0U;
    }
  }
}

/* ---- Public: bring-up (offset FIRST, then spin-up) ------------------------- */
static void sloop_start(uint32_t now) {
  s_duty = ISPINUP_DUTY;
  tim1_init();
  isense_adc_start_triggered();

  hall_exti_init();

  s_stopped = 0U;
  s_started = 0U;
  s_stalled = 0U;
  s_stall_trip = 0U;
  s_stall_ticks = 0U;
  s_commutations = 0U;
  s_invalid = 0U;
  s_filtered = 0U;
  s_railed = 0U;
  s_nsnaps = 0U;
  s_ramp_init = 0U;
  s_casc_init = 0U;
  s_cps_ema_init = 0U;
  s_ifilt_init = 0U;
  s_run_active = 1U;

  usart1_puts("SLOOP start\r\n");
  hallexti_commutate();
}

void hallexti_sloop_init(void) {
  usart1_init();
  bridge_gpio_init();
  isense_adc_init();

  HAL_Delay(50);

  s_offset = isense_capture_offset(ISENSE_OFFSET_N);

  s_stopped = 1U;
  s_run_active = 0U;
  usart1_puts("SLOOP ready, send 1 to start, 0 to stop\r\n");
}

/* ---- Post-run slow dump: one line per ~1 s, repeating forever --------------- */
static void sloop_print_step(void) {
  uint32_t now = HAL_GetTick();

  /* LED heartbeat: fast blink at 100 ms independent of the 1 s print cadence. */
  if ((uint32_t)(now - s_led_last) >= 1000U) {
    s_led_last = now;
    HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_7);
  }

  if ((uint32_t)(now - s_print_last) < 1000U) {
    return;
  }
  s_print_last = now;

  uint32_t line = s_print_idx;

  if (line == 0U) {
    usart1_puts("=== SLOOP tgt");
    usart1_put_u32((uint32_t)TARGET_RPM);
    usart1_puts("rpm sKp");
    usart1_put_u32((uint32_t)SPD_KP);
    usart1_puts(" sKi");
    usart1_put_u32((uint32_t)SPD_KI);
    usart1_puts(" ===\r\n");
  } else if (line == 1U) {
    usart1_puts("off=");
    usart1_put_u32((uint32_t)s_offset);
    usart1_puts("\r\n");
  } else if (line < 2U + s_nsnaps) {
    uint32_t i = line - 2U;
    usart1_puts("s");
    usart1_put_u32(i);
    usart1_puts(" rpm=");
    usart1_put_i32(s_snaps[i].rpm);
    usart1_puts(" cps=");
    usart1_put_i32(s_snaps[i].cps);
    usart1_puts(" rset=");
    usart1_put_i32(s_snaps[i].rset);
    usart1_puts(" err=");
    usart1_put_i32(s_snaps[i].err);
    usart1_puts(" integ=");
    usart1_put_i32(s_snaps[i].integ);
    usart1_puts(" set=");
    usart1_put_i32(s_snaps[i].setpoint);
    usart1_puts(" iF=");
    usart1_put_i32(s_snaps[i].ifilt);
    usart1_puts(" d=");
    usart1_put_u32((uint32_t)s_snaps[i].duty);
    usart1_puts(" stalled=");
    usart1_put_u32((uint32_t)s_snaps[i].stalled); /* per-tick captured */
    usart1_puts("\r\n");
  } else if (line == 2U + s_nsnaps) {
    usart1_puts("tgtRPM=");
    usart1_put_u32((uint32_t)TARGET_RPM);
    usart1_puts(" rpm=");
    usart1_put_i32(s_final_rpm);
    usart1_puts(" set=");
    usart1_put_i32(s_final_set);
    usart1_puts("mA iF=");
    usart1_put_i32(s_final_ifilt);
    usart1_puts(" d=");
    usart1_put_u32((uint32_t)s_final_duty);
    usart1_puts(" stalled=");
    usart1_put_u32((uint32_t)s_stalled); /* final latched state */
    usart1_puts("\r\n");
  } else if (line == 3U + s_nsnaps) {
    usart1_puts("cps=");
    usart1_put_i32(s_final_cps);
    usart1_puts(" inv=");
    usart1_put_u32(s_invalid);
    usart1_puts(" filt=");
    usart1_put_u32(s_filtered);
    usart1_puts(" railed=");
    usart1_put_u32(s_railed);
    usart1_puts(" stalled=");
    usart1_put_u32((uint32_t)s_stalled);
    usart1_puts("\r\n");
  } else {
    usart1_puts("\r\n");
  }

  s_print_idx++;
  if (s_print_idx > 4U + s_nsnaps) {
    s_print_idx = 0U;
  }
}

/* ---- De-energize + latch stopped + capture finals (run timeout AND stall trip) --- */
static void sloop_shutdown(uint32_t now) {
  NVIC_DisableIRQ(EXTI0_1_IRQn);
  NVIC_DisableIRQ(EXTI2_3_IRQn);
  s_run_active = 0U;
  deenergise();
  NVIC_DisableIRQ(ADC1_IRQn);
  ADC1->CR |= ADC_CR_ADSTP;

  s_final_rpm = s_actualRPM;
  s_final_cps = s_cps_filt;
  s_final_set = s_cur_setpoint;
  s_final_ifilt = isense_to_mA(s_latest_ifilt);
  s_final_duty = s_duty;

  s_stopped = 1U;
  s_print_idx = 0U;
  s_print_last = now - 1000U;
}

/* ---- Public: main-loop step ------------------------------------------------- */
void hallexti_sloop_task(void) {
  uint32_t now = HAL_GetTick();

  /* Stall trip: fault de-energize via the SAME OFF path as the run timeout, then latch.
     Bridge stays off; from here the task only prints (never re-energizes). The latch
     clears only when the target returns to 0 -- TARGET_RPM is a compile constant here,
     so in practice a reset clears it (a future runtime target would zero it). */
  if (!s_stopped && s_started && s_stall_trip && !s_stalled) {
    s_stalled = 1U;
    usart1_puts("STALL rpm=");
    usart1_put_i32(s_actualRPM);
    usart1_puts(" set=");
    usart1_put_i32(s_cur_setpoint);
    usart1_puts(" iF=");
    usart1_put_i32(isense_to_mA(s_latest_ifilt));
    usart1_puts("\r\n");
    sloop_shutdown(now);
  }

  uint8_t cmd = s_uart_rx_buf;
  if (cmd == '1' && s_stopped) {
    s_uart_rx_buf = 0xFF;
    sloop_start(now);
  } else if (cmd == '0' && !s_stopped) {
    s_uart_rx_buf = 0xFF;
    usart1_puts("STOP CMD\r\n");
    sloop_shutdown(now);
  } else if (cmd == '1' || cmd == '0') {
    s_uart_rx_buf = 0xFF;
  }

  if (!s_stopped) {
    if (s_started) {
      uint32_t t = (uint32_t)(now - s_run_t0);
      if (t < ISPINUP_MS) {
        s_duty = ISPINUP_DUTY; /* fixed spin-up */
      } else {
        if (!s_casc_init) {
          /* Bumpless cascade handoff. */
          int32_t if0 = isense_to_mA(s_latest_ifilt);
          s_cur_setpoint = if0;
          s_integ =
              ((int32_t)ISPINUP_DUTY << PI_SHIFT) / (int32_t)ILOOP_KI; /* duty=ISPINUP_DUTY */
          s_spd_integ =
              ((int32_t)s_cur_setpoint << SPD_SHIFT) / (int32_t)SPD_KI; /* out=setpoint */
          s_pi_last = now;
          s_spd_last = now;
          s_cps_prev_spd = s_commutations;
          s_casc_init = 1U;
        }
        sloop_spd_update(now); /* outer speed PI (100 Hz) -> s_cur_setpoint */
        sloop_cur_update(now); /* inner current PI (1 kHz) -> s_duty        */
      }

      if ((uint32_t)(now - s_snap_last) >= ISENSE_SNAP_MS && s_nsnaps < ISENSE_MAX_SNAPS) {
        s_snap_last = now;
        s_snaps[s_nsnaps].rpm = s_actualRPM;
        s_snaps[s_nsnaps].cps = s_cps_filt;
        s_snaps[s_nsnaps].rset = s_ramp_setpoint;
        s_snaps[s_nsnaps].err = s_spd_err;
        s_snaps[s_nsnaps].integ = s_spd_integ;
        s_snaps[s_nsnaps].setpoint = s_cur_setpoint;
        s_snaps[s_nsnaps].ifilt = isense_to_mA(s_latest_ifilt);
        s_snaps[s_nsnaps].duty = s_duty;
        s_snaps[s_nsnaps].stalled = s_stalled; /* flag AS IT WAS this tick */
        s_nsnaps++;
      }
    }
  } else {
    sloop_print_step();
  }
}