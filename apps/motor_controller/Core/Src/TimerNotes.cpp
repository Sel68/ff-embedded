/*
TIM1  = PWM
                  Advanced
  TIM2  = Hall
                  General purpose
                  32-bit
  TIM3  = Encoder
                  General purpose
                  16-bit
  TIM14 = Speed Loop
                  One-channel
  TIM16 = Free 1 MHz counter
                  One-channel with complementary output
  TIM17 = Nothing
                  One-channel with complementary output

                  ##########################################################
                  */
#include <cstdlib.h>
#include <stdint.h>

#include "tim.h"

typedef struct {
  TIM_TypeDef* Instance;           /* Pointer to timer descriptor */
  TIM_Base_InitTypeDef Init;       /* TIM Time Base required parameters */
  HAL_TIM_ActiveChannel Channel;   /* Active channel */
  DMA_HandleTypeDef* hdma[7];      /* DMA Handlers array */
  HAL_LockTypeDef Lock;            /* Locking object */
  __IO HAL_TIM_StateTypeDef State; /* TIM operation state */
} TIM_HandleTypeDef;

typedef struct {
  uint32_t Prescaler;   /* Specifies the prescaler value used to divide the TIM clock. */
  uint32_t CounterMode; /* Specifies the counter mode. */

  // PERIOD ====> ARR (Auto Reload Register)
  uint32_t Period;            /* Specifies the period value to be loaded into the active
             Auto-Reload Register at the next update event. */
  uint32_t ClockDivision;     /* Specifies the clock division. */
  uint32_t RepetitionCounter; /* Specifies the repetition counter value. */
} TIM_Base_InitTypeDef;

/*
  ADC = 

  EGR = Event Generation Register (hardware clears it after working on it)
    * Actual updates happen using this register. All the buffered stuff just HAPPENS
    * bit 0 = UG = Update Generation = Sets CNT to 0 and generates UE Update Event
    *         It uploads the data into ARR, PSC, and CCR1-4
    * bit 1 = CC1G = Writing 1 force copies CNT to CCR1 (i.e, CCR1 = CNT) if using INPUT
    *          in OUTPUT ==> it sets the CC1IF flag in SR
    * bit 2,3,4 = CC2G, CC3G, CC4G
    * bit 5 = COMG = Writing 1 generates a commutation event. if we had enabled the comm
    *           preload bit CCPC in the channel, then if will force the buffered CCMRx
    * bit 6 = TG
    *         simulates external trigger generation. sets TIF flag in SR
    * bit 7 = BG
    *         break generation. writing 1 simulates an emergency circuit trip. forces output
    *         pins to their safe idle states defines in CR2
    * 

  CCER = Capture Compare Enable Register
    * bit [3:0] = CH1 = Channel 1:
    *          bit 0 = CC1E = 
    *                 0 means OUTPUT. Output Enabled = So PWM waveform ejects from CH1 outpu
    *                 1 means INPUT. Capture is Enabled. Allows hall sensor edge to copy CNT value into CCR1
    *          bit 1 = CC1P = Output Polarity 
    *                 0 means ACTIVE HIGH (PWM 1 WILL TURN HIGH-SIDE MOSFET ON)
    *                 1 means ACTIVE LOW (PWM 1 WILL TURN HIGH-SIDE MOSFET OFF)
    *                       = INPUT Polarity IF INPUT MODE
    *                 0 means capture on rising edge
    *                 1 means capture on falling edge
    *          bit 2 = CC1NE
    *                 0 means that complementary output is not used. DISABLED
    *                 1 means complementary output is the inverted version of the pwm signal
    * 
    *          bit 3 = CC1PE
    * 
    * next 4 bits = CH2
    * next 4 bits = CH3
    * next 4 bits = CH4
    *  
    * 
    * 
    * 
    * 
    * 

  CCMR = Capture Compare Mode Register
    * CCMR1 = Handles Channel 1 and 2
    *   bit[7:0]  = Channel 1. if it is output, then CC1S = 0
    *       bit 0 = CC1S = Selection 0 is OUTPUT
    *       bit 1 = OC1FE = Fast Enable. Speed up output response to trigger event
    *       bit 2 = OC1PE = Preload Enable.
    *                    0 => Writing to TIMx_CCR1 changes PWM duty immediately
    *                    1 => Changes at next update event
    *       bit [7:3] = OC1M = Ouput Compare 1 Mode
    *                    0 => Frozen. Output doesn't change when match occurs
    *                    1 => Set. Output is high when compare occurs
    *                    2 => Unset. Output is low when compare occurs
    *                    3 => Output flips state whenever CNT == CCR1
    *                    4 => Forced Low. Immediately set output 0
    *                    5 => Forced High. Immediately set output 1
    *                    6 => PWM Mode 1 = Output is 1 when CNT < CCR1. Output 0 when CNT > CCR1
    *                    7 => Interved PWM Mode 1
    *   bit[15:8] = Channel 2. same
    *
    *   if configured as input, then
    *       bit 1,0 = CC1S != 00
    *       bit 3,2 = IC1PSC =
    *       bit 7:4 = IC1F =
    *
    * CCMR2 = Handles Channel 3 and 4. SAME SAME

  SR = STATUS REGISTER (WRITE 0 TO CLEAR IT)
    * bit 0 = UIF = Update Interrupt Flag
    * bit 1 = CC1IF = Capture Compare 1 Update Flag
    *           input = edge detected on channel pin and CNT is copied to TIMx_CCR1
    * bit 2,3,4 = channel 2, 3, 4
    * bit 5 = COMIF = Commutation Interrupt Flag
    * bit 6 = TIF = Trigger Interrupt Flag
    * bit 7 = BIF = Break Interrupt Flag = Break input signal was detected
    *
    * bit [12:9] = CC1OF...2,3,4 = Capture Compare 1 Overcapture Flag
    *       => A new edge occured on channel 1 and it set new value in TIMx_CCR1 but you didn't
  read the previous one
    *
    *

  DIER = DMA INTERRUPT ENABLE REGISTER
    * Bits [7:0] Handles CPU IRQs
    *        bit 0 = update interrupt enabled UIE...........
    *        bit 1 = CC2IE = capture compare 1 interrupt enabled
    *   bits 4,3,2 = CC2IE, CC3IE, CC4IE
    *        bit 5 = COMIE = Commutation Interrupt Enabled
    *        bit 6 = TIE = Trigger Input Enabled. Fires when external edge triggers the slave-mode
  controller (SMCR)
    * Bits [15:8] Handle DMA Request Generation
    *        bit 8 = UDE = Update DMA Request Enabled. Trigger a DMA channel to copy data every
  timer
    *                      the timer overflows
    *        bit 9 = CC1DE = Capture Compare 1 DMA Enabled
    *       bit 13 = COMDE = Commutation DMA request enabled
    *       bit 14 = TDE = Trigger DMA request enabled
    *       bit 12 =
    *

  CONTROL REGISTER 1 (CR1)
    * [bit15, bit14, bit13, ..., bit3, bit2, bit1, bit0]
    * Bit 0 = CEN. Counter Enable. Starts the timer
    * Bit 1 = UDIS. Update event disabled. 0 means we are not disabling the update event
    * Bit 2 = URS. Update request source
    * Bit 3 = OPM. One pulse mode. When 1, then CEN (bit0) is cleared at next update event
    * Bit 4 = DIR. 0 is up. 1 is down. READ-ONLY for center aligned mode
    * Bit [6:5] = CMS. Center Aligned Mode Selection. 00 is edge-aligned, 01 is center aligned 1,
    * Bit 7 = ARPE. Auto Reload Preload Enable. 0 means take effect instantly. 1 is buffering
    * Bit [9:8] = CKD. Clock Division for dead-time digital filter. how it ticks. 00 no div
    *                 01 means t_dead_time_filter = 2 * t_clk
    *                 10 means t_dead_time_filter = 4 * t_clk
    * Bit 10 = REMAP
    *
    *
    *
    *
    *
    *
    *

  CONTROL REGISTER 2 (CR2)
    * Bit 0 = CCPC = Capture Compare Preload Control
    *                 0 => TIMx_CCMR, take effect immediately. 1 ==> buffered until next COM event
    * Bit 1 = Reserved 0
    * Bit 2 = CCUS = Capture Compare Control Update Status
    *                 0 => Capture Compare bits are only updated when COMG bit is set in TIMx_EGR
    *                 1 => ..... by both COMG and a rising edge on TRGI trigger input
    * Bit 3 = CCDS = Capture Compare DMA Selection
    *                 0 => DMA request is sent when CCx event occurs
    *                 1 => DMA request is sent when Update Event (UEV) occurs
    * Bit [6,5,4] = MMS = Master Mode Selection = What signal is output on Trigger Output (TRGO)
    *                 000 Reset = UG bit from TIMx_EGR is used as TRGO
    *                 001 Enable = CEN signal is used as TRGO (to start multiple timers together)
    *           010 Update = Update Event is used as TRGO. Can trigger ADC sampling. [[IMPORTANT]]
    *                 ...
    * Bit 7 = Timer Input 1 Selection = TI1S
    *                 0 => TIMx_CH1 input is connected to Timer Input 1 (TI1)
    *                 1 => TIMx_CH1, CH2, CH3 pins are XORed and connected to Timer Input 1 (TI1)
    * Bit 8 = Output Idle State 1 = OC1
    *                 0 => OC1 output is low when main output is enabled (MOE = 0)
    *                 1 => OC1 output is high when main output is enabled (MOE = 0)
    *
    *

  SLAVE MODE CONTORL REGISTER (SMCR):
    * Bit [2,1,0] = How timer reacts to selected trigger input (TS)
    *                         0 => slave mode disabled (run on the internal clock)
    * [WHAT???] 1 => encoder mode 1, means count up/down on TI1FP1 edges depending upon TI2FP2
  level
    *           2 => encoder mode 2. count up/down on TI2FP2 edges depending upon TI1FP1 level
    *           4 => reset mode = a rising edge on the trigger input RESETs the CNT and generates
  UEV
    *           5 => trigger mode = starts counting on rising edge of trigger input. DOESn't STOP
    * Bit [6:4] = Trigger Source
    *     => 111 => Filtered External Trigger (ETRF). Timer will watch this pin's rising edge to
  start
    * Bit []    = Input Filtering
    *            => We use maximum trigger filtering 111
    * Bit...    = Output Compare Clear
    *      => Enabled means "High level on trigger input (ETRF) will force the output OCxREF low"
    *



  HALL SENSOR MODE
    * Three input pins (CC1, CC2, CC3) are connected through XOR to TI1 Input Channel


  SKETCHY NOTES. REGISTERS USED IN MOTORS
    * CC1 = Timer Capture Compare on Channel 1

  STARTING A TIMER:
    * POLLING MODE: HAL_TIM_Base_Start()
    * INTERRUPT MODE: HAL_TIM_Base_Start_IT()
    * DMA MODE: HAL_TIM_Base_Start_DMA()

  HAL_TIM_IRQHandler:
    * Has some overhead
    * Checks upto 9 interrupt status flags

  OVERFLOW AND UNDERFLOW EVENT:
    * Sets the UPDATE EVENT FLAG (UEV) (clears on next clock edge)
    * No interrupt until manually set up (Update Interrupt Flag = UIF)

    * Update Event (full counting of timer) = Clock / ((Prescalar + 1) * (Period + 1))

    * Example: Done

    * FINAL EQUATION, Update Event = Clock / ((Presc+1)(Period+1)(Repetition+1))
    * After every repitition, the event slows down! So leave repetition to 0!!!!

  COUNTER_MODE_UP:
    * Counts UP till PERIOD
    * Then generates an OVERFLOW EVENT

  COUNTER_MODE_CENTER_ALIGNED1:
  COUNTER_MODE_CENTER_ALIGNED2:
  COUNTER_MODE_CENTER_ALIGNED3:
    * Counts 0 to PERIOD-1
    * Generates overflow event
    * Counts from PERIOD to 0
    * Generates underflow event

    * Differences. OUTPUT COMPARE INTERRUPT of the channels configured on output mode is SET when
    * 1 ====> It starts counting down
    * 2 ====> It starts counting up
    * 3 ====> It starts counting up and down


  ClockDivision:
    * Division ratio of internal timer clock freq VS sample clock by digital filters on ETRx and
    * TIx pins
    * TODO: Digital Filters on the Input pins of a timer

    * Not related to the frequency of clock feeding the timer

    * VALUES
    * DIV1 = Compute 1 sample of input signal on ETRx and TIx pins
    * DIV2 = Compute 2 sample ...
    * DIV4 = Compute 3 sample ...

  RepetitionCounter:
    * NO IDEA





    */