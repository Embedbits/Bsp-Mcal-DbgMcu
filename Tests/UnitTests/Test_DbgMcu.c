/**
 * \author Mr.Nobody
 * \file Test_DbgMcu.c
 * \ingroup DbgMcu
 * \brief Unit tests of Microcontroller Debug Unit (DBGMCU) module (STM32H7, STM32H7R / STM32H7S).
 *
 * DbgMcu.c and DbgMcu_Reg.c are compiled unchanged, DBGMCU registers (base address
 * 0x5C001000, inside of the peripheral region of RegMem) are emulated by RegMem. The module
 * uses no other module (no clock enable, no interrupt), no mock is needed.
 *
 * The tests of the freeze bits compare the module with an independent table of the tests
 * (utDbgMcu_ExpectedLut: peripheral, register, bit of the CMSIS device header), the table is
 * guarded by the same freeze bit macros as the list of the peripherals, the size of the list
 * is checked against the known number of freezable peripherals of every device line. The
 * unit tests are built for the Cortex-M7 (the *FZ1 registers of the dual-core lines).
 *
 * \note Limitations of the register emulation (RegMem registers are plain memory):
 *       - DBGMCU_IDCODE, DBGMCU_SR and DBGMCU_DBG_AUTH_ACK are read only on HW, the tests preset
 *         them by plain writes.
 *       - Ignored writes of HW (debug closed) are created by the HW model of RegMem
 *         (UtDbgMcu_HwModel_xxx), which runs after every store.
 *       - Every test case is executed in its own process (CTest), the runtime data of the module
 *         start from the reset state (not initialized) in every test.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "RegMem.h"                         /* Register memory emulation      */
#include "DbgMcu_Port.h"                    /* Module under test              */
#include "DbgMcu_Reg.h"                     /* Register access of the module  */
#include "Stm32.h"                          /* DBGMCU registers definition    */
/* ============================= TYPEDEFS =================================== */

/** \brief Expected freeze bit of a peripheral (independent of the table of the module) */
typedef struct
{
    dbgMcu_Periph_t     Periph; /**< Peripheral (position in the table)  */
    volatile uint32_t * Reg;    /**< Freeze register of the peripheral   */
    uint32_t            Mask;   /**< Freeze bit of the peripheral        */
}   utDbgMcu_FreezeItem_t;


/** \brief Expected bits of DBGMCU_CR of a trace mode */
typedef struct
{
    dbgMcu_TraceMode_t  Mode; /**< Trace mode                                    */
    uint32_t            Bits; /**< Expected trace bits of DBGMCU_CR              */
}   utDbgMcu_TraceItem_t;

/* ======================= FORWARD DECLARATIONS ============================= */

static void             UtDbgMcu_Init_Default      ( void );
static void             UtDbgMcu_Init_AllFrozen    ( void );
static uint32_t         UtDbgMcu_Get_FreezeMask    ( volatile uint32_t * reg );
static uint32_t         UtDbgMcu_Get_ListMask      ( volatile uint32_t * reg,
                                                     const dbgMcu_Periph_t * const list,
                                                     uint32_t listCnt );
static void             UtDbgMcu_Preset_Noise      ( void );
static void             UtDbgMcu_Check_Noise       ( void );
static void             UtDbgMcu_Check_FreezeRegsZero( void );

static void             UtDbgMcu_HwModel_StopNotKept       ( void );
static void             UtDbgMcu_HwModel_WwdgNotKept       ( void );
static void             UtDbgMcu_HwModel_IwdgSticky        ( void );
static void             UtDbgMcu_HwModel_TraceNotKept      ( void );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Number of the freeze registers of the family */
#define UT_DBGMCU_FREEZE_REG_CNT            ( 5u )

#if defined(STM32H7RS)
/** Bit of DBGMCU_CR of the debug in Sleep mode */
#define UT_DBGMCU_CR_LP_SLEEP               ( DBGMCU_CR_DBG_SLEEP )

/** Bit of DBGMCU_CR of the debug in Stop mode (the bit the HW model of the ignored write clears) */
#define UT_DBGMCU_CR_LP_STOP_CORE           ( DBGMCU_CR_DBG_STOP )

/** Bits of DBGMCU_CR of the debug in Stop mode */
#define UT_DBGMCU_CR_LP_STOP                ( DBGMCU_CR_DBG_STOP )

/** Bits of DBGMCU_CR of the debug in Standby mode */
#define UT_DBGMCU_CR_LP_STANDBY             ( DBGMCU_CR_DBG_STANDBY )

/** Bits of DBGMCU_CR of the asynchronous trace (RM0477: trace clock, debug clock) */
#define UT_DBGMCU_CR_TRACE_ASYNC            ( DBGMCU_CR_TRACECLKEN | DBGMCU_CR_DBGCKEN )

/** Trace clock enable bit of DBGMCU_CR */
#define UT_DBGMCU_CR_TRACE_CLOCK            ( DBGMCU_CR_TRACECLKEN )

/** Bit of DBGMCU_CR not owned by the module (trigger output enable) */
#define UT_DBGMCU_CR_OTHER                  ( DBGMCU_CR_TRGOEN )

/** Freeze register and bit of the WWDG */
#define UT_DBGMCU_WWDG_REG                  ( DBGMCU->APB1FZR )
#define UT_DBGMCU_WWDG_MASK                 ( DBGMCU_APB1FZR_WWDG )

/** Freeze register and bit of the IWDG */
#define UT_DBGMCU_IWDG_REG                  ( DBGMCU->APB4FZR )
#define UT_DBGMCU_IWDG_MASK                 ( DBGMCU_APB4FZR_IWDG )

/** Freeze register and bits of TIM2 and TIM3 */
#define UT_DBGMCU_TIM_REG                   ( DBGMCU->APB1FZR )
#define UT_DBGMCU_TIM2_MASK                 ( DBGMCU_APB1FZR_TIM2 )
#define UT_DBGMCU_TIM3_MASK                 ( DBGMCU_APB1FZR_TIM3 )

/** Register of the tests of the register protocol and its register ID */
#define UT_DBGMCU_TEST_REG                  ( DBGMCU->APB2FZR )
#define UT_DBGMCU_TEST_REG_ID               ( DBGMCU_REG_APB2FZR )

/** Value of DBGMCU_IDCODE: revision B (0x2000), device STM32H7Rx / H7Sx (0x485) */
#define UT_DBGMCU_IDCODE_LINE               ( 0x20000485u )

/** Value of DBGMCU_IDCODE: revision Y (0x1003), device STM32H7Rx / H7Sx (0x485) */
#define UT_DBGMCU_IDCODE_OTHER              ( 0x10030485u )

/** Device identifier of UT_DBGMCU_IDCODE_LINE */
#define UT_DBGMCU_DEVICE_ID_LINE            ( DBGMCU_DEVICE_ID_STM32H7RX_H7SX )

/** Revisions of UT_DBGMCU_IDCODE_LINE and UT_DBGMCU_IDCODE_OTHER */
#define UT_DBGMCU_REVISION_ID_LINE          ( DBGMCU_REVISION_ID_B )
#define UT_DBGMCU_REVISION_ID_OTHER         ( DBGMCU_REVISION_ID_Y )

/** STM32H7R / STM32H7S: IWDG, WWDG, TIM1 - TIM7, TIM9, TIM12 - TIM17, LPTIM1 - LPTIM5, RTC, I2C1 - I2C3,
 *  GPDMA1 channels 0 - 15, HPDMA1 channels 0 - 15 (RM0477) */
#define UT_DBGMCU_PERIPH_CNT                ( 57u )
#else
/** Bit of DBGMCU_CR of the debug in Sleep mode (D1 domain, the Cortex-M7) */
#define UT_DBGMCU_CR_LP_SLEEP               ( DBGMCU_CR_DBG_SLEEPD1 )

/** Bit of DBGMCU_CR of the debug in Stop mode of the D1 domain (the bit the HW model of the ignored write clears) */
#define UT_DBGMCU_CR_LP_STOP_CORE           ( DBGMCU_CR_DBG_STOPD1 )

#if defined(DBGMCU_CR_DBG_STOPD3)
/** Bits of DBGMCU_CR of the debug in Stop mode (D1 and D3 domain) */
#define UT_DBGMCU_CR_LP_STOP                ( DBGMCU_CR_DBG_STOPD1 | DBGMCU_CR_DBG_STOPD3 )

/** Bits of DBGMCU_CR of the debug in Standby mode (D1 and D3 domain) */
#define UT_DBGMCU_CR_LP_STANDBY             ( DBGMCU_CR_DBG_STANDBYD1 | DBGMCU_CR_DBG_STANDBYD3 )
#else
/** Bit of DBGMCU_CR of the debug in Stop mode (D1 domain, the line has no D3 bit) */
#define UT_DBGMCU_CR_LP_STOP                ( DBGMCU_CR_DBG_STOPD1 )

/** Bit of DBGMCU_CR of the debug in Standby mode (D1 domain, the line has no D3 bit) */
#define UT_DBGMCU_CR_LP_STANDBY             ( DBGMCU_CR_DBG_STANDBYD1 )
#endif /* DBGMCU_CR_DBG_STOPD3 */

/** Bits of DBGMCU_CR of the asynchronous trace (trace clock, debug clocks of the D1 and the D3 domain) */
#define UT_DBGMCU_CR_TRACE_ASYNC            ( DBGMCU_CR_DBG_TRACECKEN | DBGMCU_CR_DBG_CKD1EN | DBGMCU_CR_DBG_CKD3EN )

/** Trace clock enable bit of DBGMCU_CR */
#define UT_DBGMCU_CR_TRACE_CLOCK            ( DBGMCU_CR_DBG_TRACECKEN )

/** Bit of DBGMCU_CR not owned by the module (trigger output enable) */
#define UT_DBGMCU_CR_OTHER                  ( DBGMCU_CR_DBG_TRGOEN )

/** Freeze register and bit of the WWDG (WWDG1) */
#define UT_DBGMCU_WWDG_REG                  ( DBGMCU->APB3FZ1 )
#define UT_DBGMCU_WWDG_MASK                 ( DBGMCU_APB3FZ1_DBG_WWDG1 )

/** Freeze register and bit of the IWDG (IWDG1) */
#define UT_DBGMCU_IWDG_REG                  ( DBGMCU->APB4FZ1 )
#define UT_DBGMCU_IWDG_MASK                 ( DBGMCU_APB4FZ1_DBG_IWDG1 )

/** Freeze register and bits of TIM2 and TIM3 */
#define UT_DBGMCU_TIM_REG                   ( DBGMCU->APB1LFZ1 )
#define UT_DBGMCU_TIM2_MASK                 ( DBGMCU_APB1LFZ1_DBG_TIM2 )
#define UT_DBGMCU_TIM3_MASK                 ( DBGMCU_APB1LFZ1_DBG_TIM3 )

/** Register of the tests of the register protocol and its register ID */
#define UT_DBGMCU_TEST_REG                  ( DBGMCU->APB2FZ1 )
#define UT_DBGMCU_TEST_REG_ID               ( DBGMCU_REG_APB2FZ )

#if defined(STM32H742xx) || \
    defined(STM32H743xx) || \
    defined(STM32H750xx) || \
    defined(STM32H753xx)
/** Value of DBGMCU_IDC: revision V (0x2003), device 0x450 */
#define UT_DBGMCU_IDCODE_LINE               ( 0x20030450u )
/** Value of DBGMCU_IDC: revision X (0x2001), device 0x450 */
#define UT_DBGMCU_IDCODE_OTHER              ( 0x20010450u )
#define UT_DBGMCU_DEVICE_ID_LINE            ( DBGMCU_DEVICE_ID_STM32H742_H743_H750_H753 )
#define UT_DBGMCU_REVISION_ID_LINE          ( DBGMCU_REVISION_ID_V )
#define UT_DBGMCU_REVISION_ID_OTHER         ( DBGMCU_REVISION_ID_X_STM32H74X_H75X )
/** IWDG, WWDG, TIM1 - TIM8, TIM12 - TIM17, HRTIM, LPTIM1 - LPTIM5, RTC, I2C1 - I2C4, FDCAN (RM0433) */
#define UT_DBGMCU_PERIPH_CNT                ( 28u )
#elif defined(STM32H745xG) || \
      defined(STM32H745xx) || \
      defined(STM32H747xG) || \
      defined(STM32H747xx) || \
      defined(STM32H755xx) || \
      defined(STM32H757xx)
/** Value of DBGMCU_IDC: revision V (0x2003), device 0x450 */
#define UT_DBGMCU_IDCODE_LINE               ( 0x20030450u )
/** Value of DBGMCU_IDC: revision Y (0x1003), device 0x450 */
#define UT_DBGMCU_IDCODE_OTHER              ( 0x10030450u )
#define UT_DBGMCU_DEVICE_ID_LINE            ( DBGMCU_DEVICE_ID_STM32H745_H747_H755_H757 )
#define UT_DBGMCU_REVISION_ID_LINE          ( DBGMCU_REVISION_ID_V )
#define UT_DBGMCU_REVISION_ID_OTHER         ( DBGMCU_REVISION_ID_Y )
/** The items of STM32H743 and IWDG2, WWDG2 (RM0399) */
#define UT_DBGMCU_PERIPH_CNT                ( 30u )
#elif defined(STM32H7A3xx)  || \
      defined(STM32H7A3xxQ) || \
      defined(STM32H7B0xx)  || \
      defined(STM32H7B0xxQ) || \
      defined(STM32H7B3xx)  || \
      defined(STM32H7B3xxQ)
/** Value of DBGMCU_IDC: revision X (0x1007), device 0x480 */
#define UT_DBGMCU_IDCODE_LINE               ( 0x10070480u )
/** Value of DBGMCU_IDC: revision Z (0x1001), device 0x480 */
#define UT_DBGMCU_IDCODE_OTHER              ( 0x10010480u )
#define UT_DBGMCU_DEVICE_ID_LINE            ( DBGMCU_DEVICE_ID_STM32H7A3_H7B0_H7B3 )
#define UT_DBGMCU_REVISION_ID_LINE          ( DBGMCU_REVISION_ID_X_STM32H7A3_H7B )
#define UT_DBGMCU_REVISION_ID_OTHER         ( DBGMCU_REVISION_ID_Z )
/** IWDG, WWDG, TIM1 - TIM8, TIM12 - TIM17, LPTIM1 - LPTIM3, RTC, I2C1 - I2C4 (RM0455) */
#define UT_DBGMCU_PERIPH_CNT                ( 24u )
#else
/** Value of DBGMCU_IDC: revision Z (0x1001), device 0x483 */
#define UT_DBGMCU_IDCODE_LINE               ( 0x10010483u )
/** Value of DBGMCU_IDC: revision A (0x1000), device 0x483 */
#define UT_DBGMCU_IDCODE_OTHER              ( 0x10000483u )
#define UT_DBGMCU_DEVICE_ID_LINE            ( DBGMCU_DEVICE_ID_STM32H72X_H73X )
#define UT_DBGMCU_REVISION_ID_LINE          ( DBGMCU_REVISION_ID_Z )
#define UT_DBGMCU_REVISION_ID_OTHER         ( DBGMCU_REVISION_ID_A )
/** IWDG, WWDG, TIM1 - TIM8, TIM12 - TIM17, TIM23, TIM24, LPTIM1 - LPTIM5, RTC, I2C1 - I2C5 (RM0468) */
#define UT_DBGMCU_PERIPH_CNT                ( 29u )
#endif
#endif /* STM32H7RS */

/** Bits of DBGMCU_CR owned by the module (low-power debug and trace) */
#define UT_DBGMCU_CR_MODULE_MASK            ( UT_DBGMCU_CR_LP_SLEEP   | \
                                              UT_DBGMCU_CR_LP_STOP    | \
                                              UT_DBGMCU_CR_LP_STANDBY | \
                                              UT_DBGMCU_CR_TRACE_ASYNC  )

/** Value outside of the enumeration of the function state */
#define UT_DBGMCU_INVALID_STATE             ( 7u )

/** Register value or mask with every bit set (preset of a register, mask of the whole register) */
#define UT_DBGMCU_ALL_BITS                  ( 0xFFFFFFFFu )

/** Value of the field DBGMCU_IDCODE.DEV_ID with every bit set (12 bits of the field) */
#define UT_DBGMCU_DEVICE_ID_ALL_BITS        ( 0x0FFFu )

/** Value of the field DBGMCU_IDCODE.REV_ID with every bit set (16 bits of the field) */
#define UT_DBGMCU_REVISION_ID_ALL_BITS      ( 0xFFFFu )

/** Trace bits of DBGMCU_CR with the trace disabled */
#define UT_DBGMCU_TRACE_BITS_NONE           ( 0x00000000u )

/** Offset of a peripheral value far behind the end of the list of the peripherals */
#define UT_DBGMCU_PERIPH_BEYOND_OFFSET      ( 5u )

/** Lowest bit of a register (mask and value of the test writes) */
#define UT_DBGMCU_BIT0                      ( 0x1u )

/** Mask of the two lowest bits of a register */
#define UT_DBGMCU_BITS_0_1_MASK             ( 0x3u )

/** Value of a test write with a bit (bit 2) outside of UT_DBGMCU_BITS_0_1_MASK */
#define UT_DBGMCU_VALUE_OUTSIDE_MASK        ( 0x6u )

/** Value of a test write inside of UT_DBGMCU_BITS_0_1_MASK */
#define UT_DBGMCU_VALUE_INSIDE_MASK         ( 0x2u )

/** Value preset in the test register of the verified write: bits 31:28, bit 2 and bit 0 */
#define UT_DBGMCU_TEST_REG_PRESET           ( 0xF0000005u )

/** Value of the test register after the masked write of UT_DBGMCU_VALUE_INSIDE_MASK to the preset value */
#define UT_DBGMCU_TEST_REG_MASKED_WRITE     ( 0xF0000006u )

/** Value preset in the test register of the test of the bit state: bit 2 only */
#define UT_DBGMCU_TEST_REG_BIT2             ( 0x00000004u )

/** Value of the test register of the test of the bit state with the bit 0 set additionally */
#define UT_DBGMCU_TEST_REG_BIT2_BIT0        ( 0x00000005u )

#if defined(STM32H7RS)
/** Debug authentication mailbox acknowledge: both messages pending */
#define UT_DBGMCU_AUTH_ACK_BOTH             ( DBGMCU_DBG_AUTH_ACK_HOST_ACK | DBGMCU_DBG_AUTH_ACK_DEV_ACK )

/** Value preset in DBGMCU_SR of the read only test: AP_ENABLED and AP_PRESENT set */
#define UT_DBGMCU_SR_PRESET                 ( DBGMCU_SR_AP_ENABLED | DBGMCU_SR_AP_PRESENT )

/** Value of the field DBGMCU_SR.AP_ENABLED with one access port enabled (bit 0 of the field) */
#define UT_DBGMCU_SR_AP_ENABLED_FIRST       ( 0x0001u )
#endif /* STM32H7RS */

/* ========================== LOCAL VARIABLES =============================== */

/** \brief Freeze registers of the family (the order of the register IDs of the module) */
static volatile uint32_t * const utDbgMcu_FreezeReg[ UT_DBGMCU_FREEZE_REG_CNT ] =
{
#if defined(STM32H7RS)
    &DBGMCU->AHB5FZR,
    &DBGMCU->AHB1FZR,
    &DBGMCU->APB1FZR,
    &DBGMCU->APB2FZR,
    &DBGMCU->APB4FZR,
#else
    &DBGMCU->APB3FZ1,
    &DBGMCU->APB1LFZ1,
    &DBGMCU->APB1HFZ1,
    &DBGMCU->APB2FZ1,
    &DBGMCU->APB4FZ1,
#endif /* STM32H7RS */
};


/** \brief Expected mapping of the peripherals to the freeze bits (CMSIS device header), in the order of the list */
static const utDbgMcu_FreezeItem_t utDbgMcu_ExpectedLut[] =
{
#if defined(STM32H7RS)
    { DBGMCU_PERIPH_IWDG,         &DBGMCU->APB4FZR,  DBGMCU_APB4FZR_IWDG     },
    { DBGMCU_PERIPH_WWDG,         &DBGMCU->APB1FZR,  DBGMCU_APB1FZR_WWDG     },
    { DBGMCU_PERIPH_TIM1,         &DBGMCU->APB2FZR,  DBGMCU_APB2FZR_TIM1     },
    { DBGMCU_PERIPH_TIM2,         &DBGMCU->APB1FZR,  DBGMCU_APB1FZR_TIM2     },
    { DBGMCU_PERIPH_TIM3,         &DBGMCU->APB1FZR,  DBGMCU_APB1FZR_TIM3     },
    { DBGMCU_PERIPH_TIM4,         &DBGMCU->APB1FZR,  DBGMCU_APB1FZR_TIM4     },
    { DBGMCU_PERIPH_TIM5,         &DBGMCU->APB1FZR,  DBGMCU_APB1FZR_TIM5     },
    { DBGMCU_PERIPH_TIM6,         &DBGMCU->APB1FZR,  DBGMCU_APB1FZR_TIM6     },
    { DBGMCU_PERIPH_TIM7,         &DBGMCU->APB1FZR,  DBGMCU_APB1FZR_TIM7     },
    { DBGMCU_PERIPH_TIM9,         &DBGMCU->APB2FZR,  DBGMCU_APB2FZR_TIM9     },
    { DBGMCU_PERIPH_TIM12,        &DBGMCU->APB1FZR,  DBGMCU_APB1FZR_TIM12    },
    { DBGMCU_PERIPH_TIM13,        &DBGMCU->APB1FZR,  DBGMCU_APB1FZR_TIM13    },
    { DBGMCU_PERIPH_TIM14,        &DBGMCU->APB1FZR,  DBGMCU_APB1FZR_TIM14    },
    { DBGMCU_PERIPH_TIM15,        &DBGMCU->APB2FZR,  DBGMCU_APB2FZR_TIM15    },
    { DBGMCU_PERIPH_TIM16,        &DBGMCU->APB2FZR,  DBGMCU_APB2FZR_TIM16    },
    { DBGMCU_PERIPH_TIM17,        &DBGMCU->APB2FZR,  DBGMCU_APB2FZR_TIM17    },
    { DBGMCU_PERIPH_LPTIM1,       &DBGMCU->APB1FZR,  DBGMCU_APB1FZR_LPTIM1   },
    { DBGMCU_PERIPH_LPTIM2,       &DBGMCU->APB4FZR,  DBGMCU_APB4FZR_LPTIM2   },
    { DBGMCU_PERIPH_LPTIM3,       &DBGMCU->APB4FZR,  DBGMCU_APB4FZR_LPTIM3   },
    { DBGMCU_PERIPH_LPTIM4,       &DBGMCU->APB4FZR,  DBGMCU_APB4FZR_LPTIM4   },
    { DBGMCU_PERIPH_LPTIM5,       &DBGMCU->APB4FZR,  DBGMCU_APB4FZR_LPTIM5   },
    { DBGMCU_PERIPH_RTC,          &DBGMCU->APB4FZR,  DBGMCU_APB4FZR_RTC      },
    { DBGMCU_PERIPH_I2C1_TIMEOUT, &DBGMCU->APB1FZR,  DBGMCU_APB1FZR_I2C1     },
    { DBGMCU_PERIPH_I2C2_TIMEOUT, &DBGMCU->APB1FZR,  DBGMCU_APB1FZR_I2C2     },
    { DBGMCU_PERIPH_I2C3_TIMEOUT, &DBGMCU->APB1FZR,  DBGMCU_APB1FZR_I2C3     },
    { DBGMCU_PERIPH_GPDMA1_CH0,   &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_0  },
    { DBGMCU_PERIPH_GPDMA1_CH1,   &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_1  },
    { DBGMCU_PERIPH_GPDMA1_CH2,   &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_2  },
    { DBGMCU_PERIPH_GPDMA1_CH3,   &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_3  },
    { DBGMCU_PERIPH_GPDMA1_CH4,   &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_4  },
    { DBGMCU_PERIPH_GPDMA1_CH5,   &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_5  },
    { DBGMCU_PERIPH_GPDMA1_CH6,   &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_6  },
    { DBGMCU_PERIPH_GPDMA1_CH7,   &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_7  },
    { DBGMCU_PERIPH_GPDMA1_CH8,   &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_8  },
    { DBGMCU_PERIPH_GPDMA1_CH9,   &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_9  },
    { DBGMCU_PERIPH_GPDMA1_CH10,  &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_10 },
    { DBGMCU_PERIPH_GPDMA1_CH11,  &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_11 },
    { DBGMCU_PERIPH_GPDMA1_CH12,  &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_12 },
    { DBGMCU_PERIPH_GPDMA1_CH13,  &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_13 },
    { DBGMCU_PERIPH_GPDMA1_CH14,  &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_14 },
    { DBGMCU_PERIPH_GPDMA1_CH15,  &DBGMCU->AHB1FZR,  DBGMCU_AHB1FZR_GPDMA_15 },
    { DBGMCU_PERIPH_HPDMA1_CH0,   &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_0  },
    { DBGMCU_PERIPH_HPDMA1_CH1,   &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_1  },
    { DBGMCU_PERIPH_HPDMA1_CH2,   &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_2  },
    { DBGMCU_PERIPH_HPDMA1_CH3,   &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_3  },
    { DBGMCU_PERIPH_HPDMA1_CH4,   &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_4  },
    { DBGMCU_PERIPH_HPDMA1_CH5,   &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_5  },
    { DBGMCU_PERIPH_HPDMA1_CH6,   &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_6  },
    { DBGMCU_PERIPH_HPDMA1_CH7,   &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_7  },
    { DBGMCU_PERIPH_HPDMA1_CH8,   &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_8  },
    { DBGMCU_PERIPH_HPDMA1_CH9,   &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_9  },
    { DBGMCU_PERIPH_HPDMA1_CH10,  &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_10 },
    { DBGMCU_PERIPH_HPDMA1_CH11,  &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_11 },
    { DBGMCU_PERIPH_HPDMA1_CH12,  &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_12 },
    { DBGMCU_PERIPH_HPDMA1_CH13,  &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_13 },
    { DBGMCU_PERIPH_HPDMA1_CH14,  &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_14 },
    { DBGMCU_PERIPH_HPDMA1_CH15,  &DBGMCU->AHB5FZR,  DBGMCU_AHB5FZR_HPDMA_15 },
#else
    { DBGMCU_PERIPH_IWDG,         &DBGMCU->APB4FZ1,  DBGMCU_APB4FZ1_DBG_IWDG1  },
#if defined(DBGMCU_APB4FZ1_DBG_IWDG2)
    { DBGMCU_PERIPH_IWDG2,        &DBGMCU->APB4FZ1,  DBGMCU_APB4FZ1_DBG_IWDG2  },
#endif
    { DBGMCU_PERIPH_WWDG,         &DBGMCU->APB3FZ1,  DBGMCU_APB3FZ1_DBG_WWDG1  },
#if defined(DBGMCU_APB1LFZ1_DBG_WWDG2)
    { DBGMCU_PERIPH_WWDG2,        &DBGMCU->APB1LFZ1, DBGMCU_APB1LFZ1_DBG_WWDG2 },
#endif
    { DBGMCU_PERIPH_TIM1,         &DBGMCU->APB2FZ1,  DBGMCU_APB2FZ1_DBG_TIM1   },
    { DBGMCU_PERIPH_TIM2,         &DBGMCU->APB1LFZ1, DBGMCU_APB1LFZ1_DBG_TIM2  },
    { DBGMCU_PERIPH_TIM3,         &DBGMCU->APB1LFZ1, DBGMCU_APB1LFZ1_DBG_TIM3  },
    { DBGMCU_PERIPH_TIM4,         &DBGMCU->APB1LFZ1, DBGMCU_APB1LFZ1_DBG_TIM4  },
    { DBGMCU_PERIPH_TIM5,         &DBGMCU->APB1LFZ1, DBGMCU_APB1LFZ1_DBG_TIM5  },
    { DBGMCU_PERIPH_TIM6,         &DBGMCU->APB1LFZ1, DBGMCU_APB1LFZ1_DBG_TIM6  },
    { DBGMCU_PERIPH_TIM7,         &DBGMCU->APB1LFZ1, DBGMCU_APB1LFZ1_DBG_TIM7  },
    { DBGMCU_PERIPH_TIM8,         &DBGMCU->APB2FZ1,  DBGMCU_APB2FZ1_DBG_TIM8   },
    { DBGMCU_PERIPH_TIM12,        &DBGMCU->APB1LFZ1, DBGMCU_APB1LFZ1_DBG_TIM12 },
    { DBGMCU_PERIPH_TIM13,        &DBGMCU->APB1LFZ1, DBGMCU_APB1LFZ1_DBG_TIM13 },
    { DBGMCU_PERIPH_TIM14,        &DBGMCU->APB1LFZ1, DBGMCU_APB1LFZ1_DBG_TIM14 },
    { DBGMCU_PERIPH_TIM15,        &DBGMCU->APB2FZ1,  DBGMCU_APB2FZ1_DBG_TIM15  },
    { DBGMCU_PERIPH_TIM16,        &DBGMCU->APB2FZ1,  DBGMCU_APB2FZ1_DBG_TIM16  },
    { DBGMCU_PERIPH_TIM17,        &DBGMCU->APB2FZ1,  DBGMCU_APB2FZ1_DBG_TIM17  },
#if defined(DBGMCU_APB1HFZ1_DBG_TIM23)
    { DBGMCU_PERIPH_TIM23,        &DBGMCU->APB1HFZ1, DBGMCU_APB1HFZ1_DBG_TIM23 },
#endif
#if defined(DBGMCU_APB1HFZ1_DBG_TIM24)
    { DBGMCU_PERIPH_TIM24,        &DBGMCU->APB1HFZ1, DBGMCU_APB1HFZ1_DBG_TIM24 },
#endif
#if defined(DBGMCU_APB2FZ1_DBG_HRTIM)
    { DBGMCU_PERIPH_HRTIM,        &DBGMCU->APB2FZ1,  DBGMCU_APB2FZ1_DBG_HRTIM  },
#endif
    { DBGMCU_PERIPH_LPTIM1,       &DBGMCU->APB1LFZ1, DBGMCU_APB1LFZ1_DBG_LPTIM1 },
    { DBGMCU_PERIPH_LPTIM2,       &DBGMCU->APB4FZ1,  DBGMCU_APB4FZ1_DBG_LPTIM2  },
    { DBGMCU_PERIPH_LPTIM3,       &DBGMCU->APB4FZ1,  DBGMCU_APB4FZ1_DBG_LPTIM3  },
#if defined(DBGMCU_APB4FZ1_DBG_LPTIM4)
    { DBGMCU_PERIPH_LPTIM4,       &DBGMCU->APB4FZ1,  DBGMCU_APB4FZ1_DBG_LPTIM4  },
#endif
#if defined(DBGMCU_APB4FZ1_DBG_LPTIM5)
    { DBGMCU_PERIPH_LPTIM5,       &DBGMCU->APB4FZ1,  DBGMCU_APB4FZ1_DBG_LPTIM5  },
#endif
    { DBGMCU_PERIPH_RTC,          &DBGMCU->APB4FZ1,  DBGMCU_APB4FZ1_DBG_RTC    },
    { DBGMCU_PERIPH_I2C1_TIMEOUT, &DBGMCU->APB1LFZ1, DBGMCU_APB1LFZ1_DBG_I2C1  },
    { DBGMCU_PERIPH_I2C2_TIMEOUT, &DBGMCU->APB1LFZ1, DBGMCU_APB1LFZ1_DBG_I2C2  },
    { DBGMCU_PERIPH_I2C3_TIMEOUT, &DBGMCU->APB1LFZ1, DBGMCU_APB1LFZ1_DBG_I2C3  },
    { DBGMCU_PERIPH_I2C4_TIMEOUT, &DBGMCU->APB4FZ1,  DBGMCU_APB4FZ1_DBG_I2C4   },
#if defined(DBGMCU_APB1LFZ1_DBG_I2C5)
    { DBGMCU_PERIPH_I2C5_TIMEOUT, &DBGMCU->APB1LFZ1, DBGMCU_APB1LFZ1_DBG_I2C5  },
#endif
#if defined(DBGMCU_APB1HFZ1_DBG_FDCAN)
    { DBGMCU_PERIPH_FDCAN,        &DBGMCU->APB1HFZ1, DBGMCU_APB1HFZ1_DBG_FDCAN },
#endif
#endif /* STM32H7RS */
};

#define UT_DBGMCU_EXPECTED_CNT              ( sizeof( utDbgMcu_ExpectedLut ) / sizeof( utDbgMcu_FreezeItem_t ) )


/** \brief Expected trace bits of DBGMCU_CR per trace mode the DBGMCU can serve */
static const utDbgMcu_TraceItem_t utDbgMcu_TraceLut[] =
{
    { DBGMCU_TRACE_DISABLED,  UT_DBGMCU_TRACE_BITS_NONE },
    { DBGMCU_TRACE_ASYNC,     UT_DBGMCU_CR_TRACE_ASYNC  },
};

#define UT_DBGMCU_TRACE_CNT                 ( sizeof( utDbgMcu_TraceLut ) / sizeof( utDbgMcu_TraceItem_t ) )


/** \brief Synchronous trace modes (the trace port width is a setting of the TPIU, refused by the module) */
static const dbgMcu_TraceMode_t utDbgMcu_TraceSyncLut[] =
{
    DBGMCU_TRACE_SYNC_1BIT,
    DBGMCU_TRACE_SYNC_2BIT,
    DBGMCU_TRACE_SYNC_4BIT,
};

#define UT_DBGMCU_TRACE_SYNC_CNT            ( sizeof( utDbgMcu_TraceSyncLut ) / sizeof( dbgMcu_TraceMode_t ) )


/** \brief Peripherals of every STM32H7 line frozen by the test of the freeze table */
static const dbgMcu_Periph_t utDbgMcu_FreezeRequestLut[] =
{
    DBGMCU_PERIPH_IWDG,
    DBGMCU_PERIPH_WWDG,
    DBGMCU_PERIPH_I2C1_TIMEOUT,
    DBGMCU_PERIPH_TIM1,
    DBGMCU_PERIPH_LPTIM1,
    DBGMCU_PERIPH_RTC,
};

#define UT_DBGMCU_FREEZE_REQUEST_CNT        ( sizeof( utDbgMcu_FreezeRequestLut ) / sizeof( dbgMcu_Periph_t ) )

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );
}


void tearDown( void )
{
    /* Nothing to verify, the module uses no mock */
}

/* ========================== MODULE VERSION ================================ */

/**
 * \brief   DbgMcu_Get_ModuleVersion() returns version of the module.
 *
 * \details Reads the module version structure.
 *
 * \par Expected results
 * - Version is 0.1.0 (Major 0, Minor 1, Patch 0).
 */
void Ut_DbgMcu_Get_ModuleVersion_ReturnsVersion( void )
{
    dbgMcu_ModuleVersion_t version = DbgMcu_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 0u, version.Major );
    TEST_ASSERT_EQUAL_UINT8( 1u, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Patch );
}

/* =========================== DEFAULT CONFIG =============================== */

/**
 * \brief   DbgMcu_Get_DefaultConfig() fills default configuration.
 *
 * \details Fills the structure with a pattern, reads the default configuration, then calls
 *          the function with DBGMCU_NULL_PTR.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK, no low-power debug, trace disabled, no peripheral frozen (every item).
 * - DBGMCU_NULL_PTR pointer: DBGMCU_REQUEST_ERROR.
 */
void Ut_DbgMcu_Get_DefaultConfig_ReturnsDefaults( void )
{
    dbgMcu_Config_t config;

    for( uint32_t periphIdx = 0u; DBGMCU_PERIPH_CNT > periphIdx; periphIdx++ )
    {
        config.Freeze[ periphIdx ] = DBGMCU_FUNCTION_ACTIVE;
    }

    config.LowPowerSleep   = DBGMCU_FUNCTION_ACTIVE;
    config.LowPowerStop    = DBGMCU_FUNCTION_ACTIVE;
    config.LowPowerStandby = DBGMCU_FUNCTION_ACTIVE;
    config.TraceMode       = DBGMCU_TRACE_SYNC_4BIT;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );

    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, config.LowPowerSleep );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, config.LowPowerStop );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, config.LowPowerStandby );
    TEST_ASSERT_EQUAL( DBGMCU_TRACE_DISABLED,    config.TraceMode );

    for( uint32_t periphIdx = 0u; DBGMCU_PERIPH_CNT > periphIdx; periphIdx++ )
    {
        TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, config.Freeze[ periphIdx ] );
    }

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_DefaultConfig( DBGMCU_NULL_PTR ) );
}

/* ============================ IDENTIFICATION ============================== */

/**
 * \brief   DbgMcu_Get_DeviceId() decodes the device identifier.
 *
 * \details Presets DBGMCU_IDCODE of the device line and reads the identifier without the initialization of
 *          the module.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK, the identifier of the line (12 bits).
 * - DBGMCU_NULL_PTR pointer: DBGMCU_REQUEST_ERROR.
 */
void Ut_DbgMcu_Get_DeviceId_BeforeInit_DecodesField( void )
{
    dbgMcu_DeviceId_t deviceId = 0u;

    DBGMCU->IDCODE = UT_DBGMCU_IDCODE_LINE;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DeviceId( &deviceId ) );
    TEST_ASSERT_EQUAL_HEX16( UT_DBGMCU_DEVICE_ID_LINE, deviceId );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_DeviceId( DBGMCU_NULL_PTR ) );
}


/**
 * \brief   DbgMcu_Get_DeviceId() decodes 12 bits only.
 *
 * \details Presets DBGMCU_IDCODE of another revision of the line, then a register with every bit set.
 *
 * \par Expected results
 * - The identifier of the line for the first value, 0xFFF (the 12 bits of the field only) for the second one.
 */
void Ut_DbgMcu_Get_DeviceId_OtherValues_DecodesTwelveBits( void )
{
    dbgMcu_DeviceId_t deviceId = 0u;

    DBGMCU->IDCODE = UT_DBGMCU_IDCODE_OTHER;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DeviceId( &deviceId ) );
    TEST_ASSERT_EQUAL_HEX16( UT_DBGMCU_DEVICE_ID_LINE, deviceId );

    DBGMCU->IDCODE = UT_DBGMCU_ALL_BITS;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DeviceId( &deviceId ) );
    TEST_ASSERT_EQUAL_HEX16( UT_DBGMCU_DEVICE_ID_ALL_BITS, deviceId );
}


/**
 * \brief   DbgMcu_Get_RevisionId() decodes the silicon revision.
 *
 * \details Presets DBGMCU_IDCODE with two revisions of the line and with every bit set and reads the revision
 *          without the initialization of the module.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK, the two revisions of the line and 0xFFFF (the 16 bits of the field).
 * - DBGMCU_NULL_PTR pointer: DBGMCU_REQUEST_ERROR.
 */
void Ut_DbgMcu_Get_RevisionId_BeforeInit_DecodesField( void )
{
    dbgMcu_RevisionId_t revisionId = 0u;

    DBGMCU->IDCODE = UT_DBGMCU_IDCODE_LINE;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_RevisionId( &revisionId ) );
    TEST_ASSERT_EQUAL_HEX16( UT_DBGMCU_REVISION_ID_LINE, revisionId );

    DBGMCU->IDCODE = UT_DBGMCU_IDCODE_OTHER;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_RevisionId( &revisionId ) );
    TEST_ASSERT_EQUAL_HEX16( UT_DBGMCU_REVISION_ID_OTHER, revisionId );

    DBGMCU->IDCODE = UT_DBGMCU_ALL_BITS;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_RevisionId( &revisionId ) );
    TEST_ASSERT_EQUAL_HEX16( UT_DBGMCU_REVISION_ID_ALL_BITS, revisionId );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_RevisionId( DBGMCU_NULL_PTR ) );
}

/* ============================ INITIALIZATION ============================== */

/**
 * \brief   DbgMcu_Init() with a DBGMCU_NULL_PTR configuration is refused.
 *
 * \details Presets noise to the registers, calls the function with DBGMCU_NULL_PTR, then tries a function
 *          which needs the initialization.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, no register is written, the module is not initialized.
 */
void Ut_DbgMcu_Init_NullConfig_ReturnsErrorNothingWritten( void )
{
    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Init( DBGMCU_NULL_PTR ) );

    UtDbgMcu_Check_Noise();
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_WWDG, DBGMCU_FUNCTION_ACTIVE ) );
    UtDbgMcu_Check_Noise();
}


/**
 * \brief   DbgMcu_Init() with the default configuration clears the bits owned by the module.
 *
 * \details Presets every bit of DBGMCU_CR and of the freeze registers, initializes the module
 *          with the default configuration.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK.
 * - DBGMCU_CR: low-power debug and trace bits cleared, the other bits kept.
 * - Freeze registers: the freeze bits of the device line cleared, the other (reserved) bits kept.
 */
void Ut_DbgMcu_Init_DefaultConfig_ClearsOnlyBitsOfModule( void )
{
    dbgMcu_Config_t config;

    DBGMCU->CR = UT_DBGMCU_ALL_BITS;

    for( uint32_t regIdx = 0u; UT_DBGMCU_FREEZE_REG_CNT > regIdx; regIdx++ )
    {
        *utDbgMcu_FreezeReg[ regIdx ] = UT_DBGMCU_ALL_BITS;
    }

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( ~UT_DBGMCU_CR_MODULE_MASK, DBGMCU->CR );

    for( uint32_t regIdx = 0u; UT_DBGMCU_FREEZE_REG_CNT > regIdx; regIdx++ )
    {
        TEST_ASSERT_EQUAL_HEX32( ~UtDbgMcu_Get_FreezeMask( utDbgMcu_FreezeReg[ regIdx ] ),
                                 *utDbgMcu_FreezeReg[ regIdx ] );
    }
}


/**
 * \brief   DbgMcu_Init() freezes the requested peripherals.
 *
 * \details Requests the freeze of IWDG, WWDG, I2C1 timeout, TIM1, LPTIM1 and RTC (peripherals of every line).
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK, every freeze register holds exactly the bits of the requested peripherals of the
 *   register (table of the tests), DBGMCU_CR: 0.
 */
void Ut_DbgMcu_Init_FreezeTable_SetsRequestedBits( void )
{
    dbgMcu_Config_t config;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );

    for( uint32_t reqIdx = 0u; UT_DBGMCU_FREEZE_REQUEST_CNT > reqIdx; reqIdx++ )
    {
        config.Freeze[ utDbgMcu_FreezeRequestLut[ reqIdx ] ] = DBGMCU_FUNCTION_ACTIVE;
    }

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, DBGMCU->CR );

    for( uint32_t regIdx = 0u; UT_DBGMCU_FREEZE_REG_CNT > regIdx; regIdx++ )
    {
        TEST_ASSERT_EQUAL_HEX32( UtDbgMcu_Get_ListMask( utDbgMcu_FreezeReg[ regIdx ],
                                                        utDbgMcu_FreezeRequestLut,
                                                        UT_DBGMCU_FREEZE_REQUEST_CNT ),
                                 *utDbgMcu_FreezeReg[ regIdx ] );
    }

    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_WWDG_MASK, ( UT_DBGMCU_WWDG_REG & UT_DBGMCU_WWDG_MASK ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_IWDG_MASK, ( UT_DBGMCU_IWDG_REG & UT_DBGMCU_IWDG_MASK ) );
}


/**
 * \brief   DbgMcu_Init() freezes every peripheral of the device line.
 *
 * \details Requests the freeze of all items of the list.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK.
 * - Every freeze register holds exactly the bits of the peripherals of the line (taken from
 *   the table of the tests), DBGMCU_CR: 0.
 */
void Ut_DbgMcu_Init_AllPeripheralsFrozen_SetsEveryBitOfTheLine( void )
{
    UtDbgMcu_Init_AllFrozen();

    TEST_ASSERT_EQUAL_HEX32( 0u, DBGMCU->CR );

    for( uint32_t regIdx = 0u; UT_DBGMCU_FREEZE_REG_CNT > regIdx; regIdx++ )
    {
        TEST_ASSERT_EQUAL_HEX32( UtDbgMcu_Get_FreezeMask( utDbgMcu_FreezeReg[ regIdx ] ),
                                 *utDbgMcu_FreezeReg[ regIdx ] );
    }
}


/**
 * \brief   DbgMcu_Init() enables the debug in the Sleep, the Stop and the Standby mode.
 *
 * \details Initializes the module four times (the module can be initialized again): Sleep only, Stop only,
 *          Standby only, all three modes.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK, DBGMCU_CR holds the bits of the mode (on STM32H7 the D1 bit and the D3 bit where the
 *   line has one), the freeze registers are 0.
 */
void Ut_DbgMcu_Init_LowPowerDebug_SetsBitsOfTheModes( void )
{
    dbgMcu_Config_t config;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );

    config.LowPowerSleep = DBGMCU_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_CR_LP_SLEEP, DBGMCU->CR );

    config.LowPowerSleep = DBGMCU_FUNCTION_INACTIVE;
    config.LowPowerStop  = DBGMCU_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_CR_LP_STOP, DBGMCU->CR );

    config.LowPowerStop    = DBGMCU_FUNCTION_INACTIVE;
    config.LowPowerStandby = DBGMCU_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_CR_LP_STANDBY, DBGMCU->CR );

    config.LowPowerSleep = DBGMCU_FUNCTION_ACTIVE;
    config.LowPowerStop  = DBGMCU_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_CR_LP_SLEEP | UT_DBGMCU_CR_LP_STOP | UT_DBGMCU_CR_LP_STANDBY, DBGMCU->CR );

    UtDbgMcu_Check_FreezeRegsZero();
}


/**
 * \brief   DbgMcu_Init() enables the trace clock.
 *
 * \details Initializes the module with the trace modes the DBGMCU can serve (the module can be initialized
 *          again).
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK, DBGMCU_CR holds the trace bits of the mode: disabled 0, asynchronous the trace clock and
 *   the debug clocks.
 */
void Ut_DbgMcu_Init_TraceModes_WritesTraceBits( void )
{
    dbgMcu_Config_t config;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );

    for( uint32_t modeIdx = 0u; UT_DBGMCU_TRACE_CNT > modeIdx; modeIdx++ )
    {
        config.TraceMode = utDbgMcu_TraceLut[ modeIdx ].Mode;

        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );
        TEST_ASSERT_EQUAL_HEX32( utDbgMcu_TraceLut[ modeIdx ].Bits, DBGMCU->CR );
    }
}


/**
 * \brief   DbgMcu_Init() refuses the synchronous trace modes.
 *
 * \details The trace port width is a setting of the TPIU, not of the DBGMCU. Presets noise to the registers and
 *          requests every synchronous mode together with a freeze and the Stop mode.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR for every mode, no register is written (the valid items of the configuration too),
 *   the module is not initialized.
 */
void Ut_DbgMcu_Init_TraceSyncMode_ReturnsErrorNothingWritten( void )
{
    dbgMcu_Config_t config;

    UtDbgMcu_Preset_Noise();

    for( uint32_t modeIdx = 0u; UT_DBGMCU_TRACE_SYNC_CNT > modeIdx; modeIdx++ )
    {
        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );

        config.TraceMode                    = utDbgMcu_TraceSyncLut[ modeIdx ];
        config.LowPowerStop                 = DBGMCU_FUNCTION_ACTIVE;
        config.Freeze[ DBGMCU_PERIPH_IWDG ] = DBGMCU_FUNCTION_ACTIVE;

        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Init( &config ) );
        UtDbgMcu_Check_Noise();
    }

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_WWDG, DBGMCU_FUNCTION_ACTIVE ) );
}


/**
 * \brief   DbgMcu_Init() refuses a freeze state outside of the enumeration.
 *
 * \details Requests a valid freeze together with an invalid state of the last item of the table.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, no register is written, the module is not initialized.
 */
void Ut_DbgMcu_Init_InvalidFreezeState_ReturnsErrorNothingWritten( void )
{
    dbgMcu_Config_t config;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );

    config.Freeze[ DBGMCU_PERIPH_IWDG ]            = DBGMCU_FUNCTION_ACTIVE;
    config.Freeze[ DBGMCU_PERIPH_CNT - 1u ]        = (dbgMcu_FunctionState_t)UT_DBGMCU_INVALID_STATE;

    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Init( &config ) );

    UtDbgMcu_Check_Noise();
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_WWDG, DBGMCU_FUNCTION_ACTIVE ) );
}


/**
 * \brief   DbgMcu_Init() refuses a low-power state or a trace mode outside of the enumeration.
 *
 * \details Requests the Sleep state 7, the Stop state 7, the Standby state 7 and the trace mode
 *          DBGMCU_TRACE_CNT in turn.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR for each of them, no register is written, the module is not initialized.
 */
void Ut_DbgMcu_Init_InvalidLowPowerOrTrace_ReturnsErrorNothingWritten( void )
{
    dbgMcu_Config_t config;

    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );
    config.LowPowerSleep = (dbgMcu_FunctionState_t)UT_DBGMCU_INVALID_STATE;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Init( &config ) );
    UtDbgMcu_Check_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );
    config.LowPowerStop = (dbgMcu_FunctionState_t)UT_DBGMCU_INVALID_STATE;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Init( &config ) );
    UtDbgMcu_Check_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );
    config.LowPowerStandby = (dbgMcu_FunctionState_t)UT_DBGMCU_INVALID_STATE;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Init( &config ) );
    UtDbgMcu_Check_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );
    config.TraceMode = DBGMCU_TRACE_CNT;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Init( &config ) );
    UtDbgMcu_Check_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_WWDG, DBGMCU_FUNCTION_ACTIVE ) );
}


/**
 * \brief   DbgMcu_Init() with an invalid configuration keeps an initialized module as it is.
 *
 * \details Initializes the module, then requests an invalid configuration.
 *
 * \par Expected results
 * - The second DbgMcu_Init() returns DBGMCU_REQUEST_ERROR and writes no register.
 * - The module stays initialized (DbgMcu_Set_PeriphFreeze() returns DBGMCU_REQUEST_OK).
 */
void Ut_DbgMcu_Init_InvalidConfigAfterInit_ModuleStaysInitialized( void )
{
    dbgMcu_Config_t config;

    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );
    config.TraceMode = DBGMCU_TRACE_CNT;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, DBGMCU->CR );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_WWDG, DBGMCU_FUNCTION_ACTIVE ) );
}


/**
 * \brief   DbgMcu_Init() verifies DBGMCU_CR by read-back.
 *
 * \details The HW model clears the Stop bit of the core after every store (the write is ignored, debug closed).
 *          Requests the debug in the Stop mode together with the freeze of all peripherals.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, the module is deinitialized (not initialized afterwards).
 * - The freeze registers are not written (they are 0), DBGMCU_CR holds no module bit.
 */
void Ut_DbgMcu_Init_CrReadBackMismatch_ReturnsErrorDeinitialized( void )
{
    dbgMcu_Config_t config;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );

    config.LowPowerStop = DBGMCU_FUNCTION_ACTIVE;

    for( uint32_t periphIdx = 0u; DBGMCU_PERIPH_CNT > periphIdx; periphIdx++ )
    {
        config.Freeze[ periphIdx ] = DBGMCU_FUNCTION_ACTIVE;
    }

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtDbgMcu_HwModel_StopNotKept ) );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, DBGMCU->CR & UT_DBGMCU_CR_MODULE_MASK );
    UtDbgMcu_Check_FreezeRegsZero();
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_TIM2, DBGMCU_FUNCTION_INACTIVE ) );
}


/**
 * \brief   DbgMcu_Init() verifies the freeze registers by read-back.
 *
 * \details The HW model clears the WWDG freeze bit after every store. Requests the freeze of all peripherals.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, the module is deinitialized: the bits written before the mismatch
 *   are cleared again (every freeze register is 0), the module is not initialized afterwards.
 */
void Ut_DbgMcu_Init_FreezeReadBackMismatch_ReturnsErrorBitsCleared( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtDbgMcu_HwModel_WwdgNotKept ) );

    {
        dbgMcu_Config_t config;

        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );

        for( uint32_t periphIdx = 0u; DBGMCU_PERIPH_CNT > periphIdx; periphIdx++ )
        {
            config.Freeze[ periphIdx ] = DBGMCU_FUNCTION_ACTIVE;
        }

        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Init( &config ) );
    }

    UtDbgMcu_Check_FreezeRegsZero();
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_TIM2, DBGMCU_FUNCTION_ACTIVE ) );
}


/**
 * \brief   DbgMcu_Init() called again applies the new configuration.
 *
 * \details Initializes the module with every peripheral frozen, then with the default
 *          configuration.
 *
 * \par Expected results
 * - Both calls return DBGMCU_REQUEST_OK, the freeze registers are cleared by the second one,
 *   the module stays initialized.
 */
void Ut_DbgMcu_Init_Repeated_AppliesNewConfiguration( void )
{
    UtDbgMcu_Init_AllFrozen();
    TEST_ASSERT_NOT_EQUAL( 0u, UT_DBGMCU_TIM_REG );

    UtDbgMcu_Init_Default();

    UtDbgMcu_Check_FreezeRegsZero();
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_WWDG, DBGMCU_FUNCTION_ACTIVE ) );
}

/* ============================ DEINITIALIZATION ============================ */

/**
 * \brief   DbgMcu_Deinit() clears the bits of the module and deinitializes it.
 *
 * \details Presets noise (the bits outside of the module), initializes the module with the Sleep, Stop
 *          and Standby debug, the asynchronous trace and every peripheral frozen, then deinitializes it.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK, every bit owned by the module is cleared, the other bits keep the preset
 *   noise.
 * - The module is not initialized (DbgMcu_Set_PeriphFreeze() returns DBGMCU_REQUEST_ERROR).
 */
void Ut_DbgMcu_Deinit_AfterInit_ClearsModuleBitsKeepsOthers( void )
{
    dbgMcu_Config_t config;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );

    config.LowPowerSleep   = DBGMCU_FUNCTION_ACTIVE;
    config.LowPowerStop    = DBGMCU_FUNCTION_ACTIVE;
    config.LowPowerStandby = DBGMCU_FUNCTION_ACTIVE;
    config.TraceMode       = DBGMCU_TRACE_ASYNC;

    for( uint32_t periphIdx = 0u; DBGMCU_PERIPH_CNT > periphIdx; periphIdx++ )
    {
        config.Freeze[ periphIdx ] = DBGMCU_FUNCTION_ACTIVE;
    }

    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Deinit() );

    UtDbgMcu_Check_Noise();
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_WWDG, DBGMCU_FUNCTION_ACTIVE ) );
}


/**
 * \brief   DbgMcu_Deinit() works without the initialization.
 *
 * \details Sets bits owned by the module (for example by a debugger), calls the function
 *          without DbgMcu_Init().
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK, the bits owned by the module are cleared.
 */
void Ut_DbgMcu_Deinit_WithoutInit_ClearsModuleBits( void )
{
    DBGMCU->CR         = UT_DBGMCU_CR_LP_STOP | UT_DBGMCU_CR_TRACE_CLOCK;
    UT_DBGMCU_IWDG_REG = UT_DBGMCU_IWDG_MASK;
    UT_DBGMCU_TIM_REG  = UT_DBGMCU_TIM2_MASK;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Deinit() );

    TEST_ASSERT_EQUAL_HEX32( 0u, DBGMCU->CR );
    UtDbgMcu_Check_FreezeRegsZero();
}


/**
 * \brief   DbgMcu_Deinit() verifies the registers by read-back.
 *
 * \details The HW model sets the IWDG freeze bit after every store (the bit can not be cleared).
 *          Initializes the module with the default configuration (the model is activated after it),
 *          then deinitializes it.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, the module is deinitialized anyway (DbgMcu_Set_PeriphFreeze()
 *   returns DBGMCU_REQUEST_ERROR).
 */
void Ut_DbgMcu_Deinit_ReadBackMismatch_ReturnsErrorModuleDeinitialized( void )
{
    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtDbgMcu_HwModel_IwdgSticky ) );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Deinit() );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_WWDG, DBGMCU_FUNCTION_ACTIVE ) );
}

/* ============================ LOW-POWER DEBUG ============================= */

/**
 * \brief   DbgMcu_Set_LowPowerDebug() sets and clears the bits of the Stop and the Standby mode.
 *
 * \details Presets a bit not owned by the module (the trigger output), enables Stop, then Standby, then
 *          disables Stop.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK each time, DBGMCU_CR: Stop, then Stop + Standby, then Standby bits, always with the other
 *   bit kept, the freeze registers are not touched.
 */
void Ut_DbgMcu_Set_LowPowerDebug_StopAndStandby_SetsAndClearsBits( void )
{
    DBGMCU->CR = UT_DBGMCU_CR_OTHER;

    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STOP, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_CR_OTHER | UT_DBGMCU_CR_LP_STOP, DBGMCU->CR );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STANDBY, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_CR_OTHER | UT_DBGMCU_CR_LP_STOP | UT_DBGMCU_CR_LP_STANDBY, DBGMCU->CR );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STOP, DBGMCU_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_CR_OTHER | UT_DBGMCU_CR_LP_STANDBY, DBGMCU->CR );

    UtDbgMcu_Check_FreezeRegsZero();
}


/**
 * \brief   DbgMcu_Set_LowPowerDebug() sets and clears the bit of the Sleep mode.
 *
 * \details STM32H7 has a Sleep bit per domain (the D1 bit for the Cortex-M7, DBG_SLEEP on STM32H7R / STM32H7S).
 *          Enables and disables the Sleep mode after the initialization.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK each time, DBGMCU_CR holds the Sleep bit, then 0.
 */
void Ut_DbgMcu_Set_LowPowerDebug_Sleep_SetsAndClearsBit( void )
{
    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_SLEEP, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_CR_LP_SLEEP, DBGMCU->CR );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_SLEEP, DBGMCU_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, DBGMCU->CR );
}


/**
 * \brief   DbgMcu_Set_LowPowerDebug() checks the parameters before it writes a register.
 *
 * \details Requests a mode outside of the list, then a state outside of the enumeration (after
 *          the initialization, noise preset in the registers).
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR for both, no register is written.
 */
void Ut_DbgMcu_Set_LowPowerDebug_InvalidParameter_ReturnsErrorNothingWritten( void )
{
    UtDbgMcu_Init_Default();
    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_CNT, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR,
                       DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STOP, (dbgMcu_FunctionState_t)UT_DBGMCU_INVALID_STATE ) );

    UtDbgMcu_Check_Noise();
}


/**
 * \brief   DbgMcu_Set_LowPowerDebug() needs the initialization.
 *
 * \details Calls the function without DbgMcu_Init() (noise preset in the registers).
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, no register is written.
 */
void Ut_DbgMcu_Set_LowPowerDebug_NotInitialized_ReturnsErrorNothingWritten( void )
{
    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STOP, DBGMCU_FUNCTION_ACTIVE ) );

    UtDbgMcu_Check_Noise();
}


/**
 * \brief   DbgMcu_Set_LowPowerDebug() verifies the write by read-back.
 *
 * \details The HW model clears the Stop bit of the core after every store (the write is ignored).
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR for the Stop mode.
 * - DBGMCU_REQUEST_OK for the Standby mode (its bits stay as written).
 */
void Ut_DbgMcu_Set_LowPowerDebug_WriteNotKept_ReturnsError( void )
{
    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtDbgMcu_HwModel_StopNotKept ) );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STOP, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK,    DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STANDBY, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_CR_LP_STANDBY, ( DBGMCU->CR & UT_DBGMCU_CR_LP_STANDBY ) );
}


/**
 * \brief   DbgMcu_Get_LowPowerDebug() reads the bits of the Sleep, the Stop and the Standby mode.
 *
 * \details Initializes the module, sets the bits of one mode after the other directly in the register.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK, the state follows the bits of the mode (the other modes do not matter).
 */
void Ut_DbgMcu_Get_LowPowerDebug_EveryMode_ReadsBits( void )
{
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_INACTIVE;

    UtDbgMcu_Init_Default();

    DBGMCU->CR = UT_DBGMCU_CR_LP_STOP;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STOP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STANDBY, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_SLEEP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );

    DBGMCU->CR = UT_DBGMCU_CR_LP_STANDBY | UT_DBGMCU_CR_LP_SLEEP;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STOP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STANDBY, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_SLEEP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );
}


/**
 * \brief   DbgMcu_Get_LowPowerDebug() reports a mode active only when all its bits are set.
 *
 * \details On the lines with a D3 bit of the Stop mode (STM32H7A3 / H7B, STM32H72x / H73x) only the D1 bit is set.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK and DBGMCU_FUNCTION_INACTIVE (the D3 bit is missing).
 * - On the other lines the mode has one bit and the test has nothing to check.
 */
void Ut_DbgMcu_Get_LowPowerDebug_PartialBits_ReportsInactive( void )
{
#if !defined(STM32H7RS) && \
    defined(DBGMCU_CR_DBG_STOPD3)
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_ACTIVE;

    UtDbgMcu_Init_Default();

    DBGMCU->CR = DBGMCU_CR_DBG_STOPD1;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STOP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );
#else
    TEST_PASS_MESSAGE( "The Stop mode has one bit on this line." );
#endif
}


/**
 * \brief   DbgMcu_Get_LowPowerDebug() refuses invalid parameters.
 *
 * \details Reads a mode outside of the list and with a DBGMCU_NULL_PTR pointer after the initialization.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR for each of them, the output is not written.
 */
void Ut_DbgMcu_Get_LowPowerDebug_Invalid_ReturnsErrorOutputKept( void )
{
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_ACTIVE;

    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_CNT, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STOP, DBGMCU_NULL_PTR ) );
}


/**
 * \brief   DbgMcu_Get_LowPowerDebug() needs the initialization.
 *
 * \details Calls the function without DbgMcu_Init() while the Stop bits are set.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, the output is not written.
 */
void Ut_DbgMcu_Get_LowPowerDebug_NotInitialized_ReturnsError( void )
{
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_INACTIVE;

    DBGMCU->CR = UT_DBGMCU_CR_LP_STOP;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STOP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );
}

/* ============================ PERIPHERAL FREEZE =========================== */

/**
 * \brief   The list of the peripherals has the expected size and order on the device line.
 *
 * \details Compares the number of the items with the known number of the freezable peripherals
 *          of the device line (RM0433, RM0399, RM0455, RM0468, RM0477) and with the table of the tests,
 *          checks the order of the table of the tests.
 *
 * \par Expected results
 * - DBGMCU_PERIPH_CNT equals the expected count of the line and the size of the table of the tests.
 * - Every item of the table of the tests is at the position of its peripheral.
 */
void Ut_DbgMcu_PeriphList_DeviceLine_HasExpectedItems( void )
{
    TEST_ASSERT_EQUAL_UINT32( UT_DBGMCU_PERIPH_CNT, (uint32_t)DBGMCU_PERIPH_CNT );
    TEST_ASSERT_EQUAL_UINT32( UT_DBGMCU_PERIPH_CNT, (uint32_t)UT_DBGMCU_EXPECTED_CNT );

    for( uint32_t periphIdx = 0u; UT_DBGMCU_EXPECTED_CNT > periphIdx; periphIdx++ )
    {
        TEST_ASSERT_EQUAL_UINT32( periphIdx, (uint32_t)utDbgMcu_ExpectedLut[ periphIdx ].Periph );
        TEST_ASSERT_NOT_EQUAL( 0u, utDbgMcu_ExpectedLut[ periphIdx ].Mask );
    }
}


/**
 * \brief   DbgMcu_Set_PeriphFreeze() writes the freeze bit of every peripheral of the device line.
 *
 * \details For every item of the list: sets the freeze, reads the registers, reads the state
 *          back through DbgMcu_Get_PeriphFreeze(), clears the freeze. Noise is preset in the
 *          registers (the bits outside of the freeze bits).
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK.
 * - After the set exactly the bit of the peripheral is set in its register, Get returns DBGMCU_FUNCTION_ACTIVE.
 * - After the clear the registers equal the preset noise again, Get returns DBGMCU_FUNCTION_INACTIVE.
 */
void Ut_DbgMcu_Set_PeriphFreeze_EveryPeripheral_SetsAndClearsOnlyItsBit( void )
{
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_INACTIVE;

    UtDbgMcu_Init_Default();
    UtDbgMcu_Preset_Noise();

    for( uint32_t periphIdx = 0u; UT_DBGMCU_EXPECTED_CNT > periphIdx; periphIdx++ )
    {
        const utDbgMcu_FreezeItem_t * const item = &utDbgMcu_ExpectedLut[ periphIdx ];
        const uint32_t                      regOld = *item->Reg;

        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreeze( item->Periph, DBGMCU_FUNCTION_ACTIVE ) );
        TEST_ASSERT_EQUAL_HEX32( regOld | item->Mask, *item->Reg );
        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( item->Periph, &state ) );
        TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );

        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreeze( item->Periph, DBGMCU_FUNCTION_INACTIVE ) );
        TEST_ASSERT_EQUAL_HEX32( regOld & ~item->Mask, *item->Reg );
        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( item->Periph, &state ) );
        TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );

        /* Restore the preset noise for the next item */
        *item->Reg = regOld;
    }

    UtDbgMcu_Check_Noise();
}


/**
 * \brief   DbgMcu_Set_PeriphFreeze() changes only the bit of the requested peripheral.
 *
 * \details Freezes TIM2, then TIM3, then releases TIM2 (both in the same register on every line).
 *
 * \par Expected results
 * - The register holds TIM2, then TIM2 + TIM3, then TIM3 bits only.
 */
void Ut_DbgMcu_Set_PeriphFreeze_TwoPeripherals_BitsAreIndependent( void )
{
    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_TIM2, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_TIM2_MASK, UT_DBGMCU_TIM_REG );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_TIM3, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_TIM2_MASK | UT_DBGMCU_TIM3_MASK, UT_DBGMCU_TIM_REG );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_TIM2, DBGMCU_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_TIM3_MASK, UT_DBGMCU_TIM_REG );
}


/**
 * \brief   DbgMcu_Set_PeriphFreeze() checks the parameters before it writes a register.
 *
 * \details Requests a peripheral outside of the list (DBGMCU_PERIPH_CNT and a larger value), then a state
 *          outside of the enumeration, after the initialization, with noise preset in the registers.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR for each of them, no register is written.
 */
void Ut_DbgMcu_Set_PeriphFreeze_InvalidParameter_ReturnsErrorNothingWritten( void )
{
    UtDbgMcu_Init_Default();
    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_CNT, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR,
                       DbgMcu_Set_PeriphFreeze( (dbgMcu_Periph_t)( DBGMCU_PERIPH_CNT + UT_DBGMCU_PERIPH_BEYOND_OFFSET ),
                                                DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR,
                       DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_IWDG, (dbgMcu_FunctionState_t)UT_DBGMCU_INVALID_STATE ) );

    UtDbgMcu_Check_Noise();
}


/**
 * \brief   DbgMcu_Set_PeriphFreeze() needs the initialization.
 *
 * \details Calls the function without DbgMcu_Init() (noise preset in the registers).
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, no register is written.
 */
void Ut_DbgMcu_Set_PeriphFreeze_NotInitialized_ReturnsErrorNothingWritten( void )
{
    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_IWDG, DBGMCU_FUNCTION_ACTIVE ) );

    UtDbgMcu_Check_Noise();
}


/**
 * \brief   DbgMcu_Set_PeriphFreeze() verifies the write by read-back.
 *
 * \details The HW model clears the WWDG freeze bit after every store.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR for WWDG.
 * - DBGMCU_REQUEST_OK for IWDG (the freeze bit of another peripheral is kept).
 */
void Ut_DbgMcu_Set_PeriphFreeze_WriteNotKept_ReturnsError( void )
{
    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtDbgMcu_HwModel_WwdgNotKept ) );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_WWDG, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK,    DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_IWDG, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_IWDG_MASK, UT_DBGMCU_IWDG_REG );
}


/**
 * \brief   DbgMcu_Get_PeriphFreeze() reads the freeze bit of every peripheral of the device line.
 *
 * \details Initializes the module, sets every freeze bit directly in the registers, then clears them one by one.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK, DBGMCU_FUNCTION_ACTIVE while the bit is set, DBGMCU_FUNCTION_INACTIVE after it was cleared
 *   (the other peripherals stay active).
 */
void Ut_DbgMcu_Get_PeriphFreeze_EveryPeripheral_ReadsItsBit( void )
{
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_INACTIVE;

    UtDbgMcu_Init_Default();

    for( uint32_t periphIdx = 0u; UT_DBGMCU_EXPECTED_CNT > periphIdx; periphIdx++ )
    {
        *utDbgMcu_ExpectedLut[ periphIdx ].Reg |= utDbgMcu_ExpectedLut[ periphIdx ].Mask;
    }

    for( uint32_t periphIdx = 0u; UT_DBGMCU_EXPECTED_CNT > periphIdx; periphIdx++ )
    {
        const utDbgMcu_FreezeItem_t * const item = &utDbgMcu_ExpectedLut[ periphIdx ];

        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( item->Periph, &state ) );
        TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );

        *item->Reg &= ~item->Mask;

        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( item->Periph, &state ) );
        TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );
    }
}


/**
 * \brief   DbgMcu_Get_PeriphFreeze() refuses invalid parameters.
 *
 * \details Reads a peripheral outside of the list and with a DBGMCU_NULL_PTR pointer after the initialization.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR for both, the output is not written.
 */
void Ut_DbgMcu_Get_PeriphFreeze_InvalidParameter_ReturnsErrorOutputKept( void )
{
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_ACTIVE;

    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_PeriphFreeze( DBGMCU_PERIPH_CNT, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_PeriphFreeze( DBGMCU_PERIPH_IWDG, DBGMCU_NULL_PTR ) );
}


/**
 * \brief   DbgMcu_Get_PeriphFreeze() needs the initialization.
 *
 * \details Calls the function without DbgMcu_Init() while the IWDG freeze bit is set.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, the output is not written.
 */
void Ut_DbgMcu_Get_PeriphFreeze_NotInitialized_ReturnsError( void )
{
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_INACTIVE;

    UT_DBGMCU_IWDG_REG = UT_DBGMCU_IWDG_MASK;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_PeriphFreeze( DBGMCU_PERIPH_IWDG, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );
}


/**
 * \brief   DbgMcu_Set_PeriphFreezeAll() freezes and releases all peripherals of the device line.
 *
 * \details Presets noise (the bits outside of the freeze bits) and initializes the module with the
 *          default configuration, freezes all peripherals, then releases all of them.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK each time.
 * - After the freeze every freeze register holds all the freeze bits of the line plus the noise,
 *   DBGMCU_CR is not touched.
 * - After the release the registers equal the preset noise again.
 */
void Ut_DbgMcu_Set_PeriphFreezeAll_ActiveAndInactive_SetsAndClearsAllBits( void )
{
    UtDbgMcu_Preset_Noise();
    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreezeAll( DBGMCU_FUNCTION_ACTIVE ) );

    for( uint32_t regIdx = 0u; UT_DBGMCU_FREEZE_REG_CNT > regIdx; regIdx++ )
    {
        TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_ALL_BITS, *utDbgMcu_FreezeReg[ regIdx ] );
    }
    TEST_ASSERT_EQUAL_HEX32( ~UT_DBGMCU_CR_MODULE_MASK, DBGMCU->CR );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreezeAll( DBGMCU_FUNCTION_INACTIVE ) );

    UtDbgMcu_Check_Noise();
}


/**
 * \brief   DbgMcu_Set_PeriphFreezeAll() checks the state before it writes a register.
 *
 * \details Requests an invalid state after the initialization (noise preset in the registers).
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, no register is written.
 */
void Ut_DbgMcu_Set_PeriphFreezeAll_InvalidState_ReturnsErrorNothingWritten( void )
{
    UtDbgMcu_Init_Default();
    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR,
                       DbgMcu_Set_PeriphFreezeAll( (dbgMcu_FunctionState_t)UT_DBGMCU_INVALID_STATE ) );

    UtDbgMcu_Check_Noise();
}


/**
 * \brief   DbgMcu_Set_PeriphFreezeAll() needs the initialization.
 *
 * \details Calls the function without DbgMcu_Init() (noise preset in the registers).
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, no register is written.
 */
void Ut_DbgMcu_Set_PeriphFreezeAll_NotInitialized_ReturnsErrorNothingWritten( void )
{
    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreezeAll( DBGMCU_FUNCTION_ACTIVE ) );

    UtDbgMcu_Check_Noise();
}


/**
 * \brief   DbgMcu_Set_PeriphFreezeAll() verifies the registers by read-back.
 *
 * \details The HW model clears the WWDG freeze bit after every store.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR.
 */
void Ut_DbgMcu_Set_PeriphFreezeAll_WriteNotKept_ReturnsError( void )
{
    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtDbgMcu_HwModel_WwdgNotKept ) );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreezeAll( DBGMCU_FUNCTION_ACTIVE ) );
}

/* ================================== TRACE ================================= */

/**
 * \brief   DbgMcu_Set_TraceEnable() writes the trace bits and keeps the other bits.
 *
 * \details Initializes the module with the Stop mode debug, presets the bit not owned by the module, then sets
 *          the trace modes the DBGMCU can serve and back to disabled.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK, the trace bits of DBGMCU_CR equal the bits of the mode, the Stop bits and the other bit
 *   are kept, the freeze registers are not touched.
 */
void Ut_DbgMcu_Set_TraceEnable_EveryMode_WritesTraceBitsOnly( void )
{
    dbgMcu_Config_t config;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );
    config.LowPowerStop = DBGMCU_FUNCTION_ACTIVE;

    DBGMCU->CR = UT_DBGMCU_CR_OTHER;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );

    for( uint32_t modeIdx = 0u; UT_DBGMCU_TRACE_CNT > modeIdx; modeIdx++ )
    {
        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_TraceEnable( utDbgMcu_TraceLut[ modeIdx ].Mode ) );
        TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_CR_OTHER | UT_DBGMCU_CR_LP_STOP | utDbgMcu_TraceLut[ modeIdx ].Bits,
                                 DBGMCU->CR );
    }

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_TraceEnable( DBGMCU_TRACE_DISABLED ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_CR_OTHER | UT_DBGMCU_CR_LP_STOP, DBGMCU->CR );

    UtDbgMcu_Check_FreezeRegsZero();
}


/**
 * \brief   DbgMcu_Set_TraceEnable() refuses the synchronous modes and a mode outside of the list.
 *
 * \details Requests every synchronous mode and DBGMCU_TRACE_CNT after the initialization (noise preset in the
 *          registers).
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR for each of them, no register is written.
 */
void Ut_DbgMcu_Set_TraceEnable_SyncOrInvalidMode_ReturnsErrorNothingWritten( void )
{
    UtDbgMcu_Init_Default();
    UtDbgMcu_Preset_Noise();

    for( uint32_t modeIdx = 0u; UT_DBGMCU_TRACE_SYNC_CNT > modeIdx; modeIdx++ )
    {
        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_TraceEnable( utDbgMcu_TraceSyncLut[ modeIdx ] ) );
    }

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_TraceEnable( DBGMCU_TRACE_CNT ) );

    UtDbgMcu_Check_Noise();
}


/**
 * \brief   DbgMcu_Set_TraceEnable() needs the initialization.
 *
 * \details Calls the function without DbgMcu_Init() (noise preset in the registers).
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, no register is written.
 */
void Ut_DbgMcu_Set_TraceEnable_NotInitialized_ReturnsErrorNothingWritten( void )
{
    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_TraceEnable( DBGMCU_TRACE_ASYNC ) );

    UtDbgMcu_Check_Noise();
}


/**
 * \brief   DbgMcu_Set_TraceEnable() verifies the write by read-back.
 *
 * \details The HW model clears the trace clock enable bit after every store.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR for the asynchronous mode.
 * - DBGMCU_REQUEST_OK for the disabled trace (all trace bits are 0).
 */
void Ut_DbgMcu_Set_TraceEnable_WriteNotKept_ReturnsError( void )
{
    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtDbgMcu_HwModel_TraceNotKept ) );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_TraceEnable( DBGMCU_TRACE_ASYNC ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK,    DbgMcu_Set_TraceEnable( DBGMCU_TRACE_DISABLED ) );
}

/* ================================ DEBUG STATE ============================= */

/**
 * \brief   DbgMcu_Get_DebugState() decodes the status registers (STM32H7R / STM32H7S).
 *
 * \details Initializes the module, presets DBGMCU_SR (access port enable field) and DBGMCU_DBG_AUTH_ACK
 *          (mailbox acknowledge bits) with the combinations: nothing, the presence field alone, an enabled
 *          port, the host message, the device message, both messages.
 *
 * \par Expected results
 * - STM32H7R / STM32H7S: DBGMCU_REQUEST_OK each time; the state none, none, access enabled, host message,
 *   device message, both messages.
 * - The other STM32H7 lines (no status register): DBGMCU_REQUEST_ERROR, the output is not written.
 */
void Ut_DbgMcu_Get_DebugState_StatusRegisters_DecodesState( void )
{
    dbgMcu_DebugState_t state = DBGMCU_DEBUG_STATE_ACCESS_ENABLED;

    UtDbgMcu_Init_Default();

#if defined(STM32H7RS)
    DBGMCU->SR = 0u;
    DBGMCU->DBG_AUTH_ACK = 0u;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DebugState( &state ) );
    TEST_ASSERT_EQUAL_HEX32( DBGMCU_DEBUG_STATE_NONE, state );

    DBGMCU->SR = DBGMCU_SR_AP_PRESENT;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DebugState( &state ) );
    TEST_ASSERT_EQUAL_HEX32( DBGMCU_DEBUG_STATE_NONE, state );

    DBGMCU->SR = ( UT_DBGMCU_SR_AP_ENABLED_FIRST << DBGMCU_SR_AP_ENABLED_Pos ) | DBGMCU_SR_AP_PRESENT;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DebugState( &state ) );
    TEST_ASSERT_EQUAL_HEX32( DBGMCU_DEBUG_STATE_ACCESS_ENABLED, state );

    DBGMCU->SR = DBGMCU_SR_AP_ENABLED;
    DBGMCU->DBG_AUTH_ACK = DBGMCU_DBG_AUTH_ACK_HOST_ACK;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DebugState( &state ) );
    TEST_ASSERT_EQUAL_HEX32( DBGMCU_DEBUG_STATE_ACCESS_ENABLED | DBGMCU_DEBUG_STATE_AUTH_HOST_MSG, state );

    DBGMCU->SR = 0u;
    DBGMCU->DBG_AUTH_ACK = DBGMCU_DBG_AUTH_ACK_DEV_ACK;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DebugState( &state ) );
    TEST_ASSERT_EQUAL_HEX32( DBGMCU_DEBUG_STATE_AUTH_DEVICE_MSG, state );

    DBGMCU->DBG_AUTH_ACK = UT_DBGMCU_AUTH_ACK_BOTH;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DebugState( &state ) );
    TEST_ASSERT_EQUAL_HEX32( DBGMCU_DEBUG_STATE_AUTH_HOST_MSG | DBGMCU_DEBUG_STATE_AUTH_DEVICE_MSG, state );
#else
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_DebugState( &state ) );
    TEST_ASSERT_EQUAL_HEX32( DBGMCU_DEBUG_STATE_ACCESS_ENABLED, state );
#endif /* STM32H7RS */
}


/**
 * \brief   DbgMcu_Get_DebugState() refuses a DBGMCU_NULL_PTR pointer.
 *
 * \details Calls the function with DBGMCU_NULL_PTR after the initialization.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR.
 */
void Ut_DbgMcu_Get_DebugState_NullPointer_ReturnsError( void )
{
    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_DebugState( DBGMCU_NULL_PTR ) );
}


/**
 * \brief   DbgMcu_Get_DebugState() needs the initialization.
 *
 * \details Calls the function without DbgMcu_Init().
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, the output is not written.
 */
void Ut_DbgMcu_Get_DebugState_NotInitialized_ReturnsError( void )
{
    dbgMcu_DebugState_t state = DBGMCU_DEBUG_STATE_NONE;

#if defined(STM32H7RS)
    DBGMCU->SR = DBGMCU_SR_AP_ENABLED;
#endif /* STM32H7RS */

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_DebugState( &state ) );
    TEST_ASSERT_EQUAL_HEX32( DBGMCU_DEBUG_STATE_NONE, state );
}

/* ================================== TASK ================================== */

/**
 * \brief   DbgMcu_Task() has nothing to process.
 *
 * \details Calls the task before and after the initialization (noise preset in the registers).
 *
 * \par Expected results
 * - No register is written.
 */
void Ut_DbgMcu_Task_Called_NoRegisterWritten( void )
{
    UtDbgMcu_Preset_Noise();

    DbgMcu_Task();
    UtDbgMcu_Check_Noise();

    UtDbgMcu_Init_Default();
    UtDbgMcu_Preset_Noise();

    DbgMcu_Task();
    UtDbgMcu_Check_Noise();
}

/* ============================ REGISTER ACCESS ============================= */

/**
 * \brief   The register accessors refuse an invalid register identifier.
 *
 * \details Calls every accessor and protocol function with DBGMCU_REG_CNT (noise preset in the registers).
 *
 * \par Expected results
 * - Get functions return 0, the protocol functions DBGMCU_REQUEST_ERROR, no register is written.
 */
void Ut_DbgMcu_Reg_InvalidRegId_NoAccess( void )
{
    UtDbgMcu_Preset_Noise();

    DbgMcu_Set_RegBit( DBGMCU_REG_CNT, UT_DBGMCU_ALL_BITS );
    DbgMcu_Reset_RegBit( DBGMCU_REG_CNT, UT_DBGMCU_ALL_BITS );
    DbgMcu_Set_RegVal( DBGMCU_REG_CNT, UT_DBGMCU_ALL_BITS, UT_DBGMCU_ALL_BITS );

    TEST_ASSERT_EQUAL_HEX32( 0u, DbgMcu_Get_RegBit( DBGMCU_REG_CNT, UT_DBGMCU_ALL_BITS ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, DbgMcu_Get_RegVal( DBGMCU_REG_CNT, UT_DBGMCU_ALL_BITS ) );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR,
                       DbgMcu_Reg_Set_Verified( DBGMCU_REG_CNT, UT_DBGMCU_BIT0, UT_DBGMCU_BIT0 ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR,
                       DbgMcu_Reg_Set_BitState( DBGMCU_REG_CNT, UT_DBGMCU_BIT0, DBGMCU_FUNCTION_ACTIVE ) );

    UtDbgMcu_Check_Noise();
}


/**
 * \brief   The register accessors refuse writes to the read only registers.
 *
 * \details Presets IDCODE (and SR, DBG_AUTH_ACK on STM32H7R / STM32H7S), writes them through every write
 *          accessor and protocol function.
 *
 * \par Expected results
 * - The registers keep the preset value, the protocol functions return DBGMCU_REQUEST_ERROR,
 *   the Get functions read the registers.
 */
void Ut_DbgMcu_Reg_ReadOnlyRegisters_WriteRefused( void )
{
#if defined(STM32H7RS)
    const dbgMcu_RegId_t readOnlyLut[] = { DBGMCU_REG_IDCODE, DBGMCU_REG_SR, DBGMCU_REG_DBG_AUTH_ACK };

    DBGMCU->SR           = UT_DBGMCU_SR_PRESET;
    DBGMCU->DBG_AUTH_ACK = DBGMCU_DBG_AUTH_ACK_HOST_ACK;
#else
    const dbgMcu_RegId_t readOnlyLut[] = { DBGMCU_REG_IDCODE };
#endif /* STM32H7RS */

    DBGMCU->IDCODE = UT_DBGMCU_IDCODE_LINE;

    for( uint32_t regIdx = 0u; ( sizeof( readOnlyLut ) / sizeof( dbgMcu_RegId_t ) ) > regIdx; regIdx++ )
    {
        const dbgMcu_RegId_t regId = readOnlyLut[ regIdx ];

        DbgMcu_Set_RegBit( regId, UT_DBGMCU_ALL_BITS );
        DbgMcu_Reset_RegBit( regId, UT_DBGMCU_ALL_BITS );
        DbgMcu_Set_RegVal( regId, UT_DBGMCU_ALL_BITS, 0u );

        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR,
                           DbgMcu_Reg_Set_Verified( regId, UT_DBGMCU_BIT0, UT_DBGMCU_BIT0 ) );
        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR,
                           DbgMcu_Reg_Set_BitState( regId, UT_DBGMCU_BIT0, DBGMCU_FUNCTION_INACTIVE ) );
    }

    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_IDCODE_LINE,
                             DbgMcu_Get_RegVal( DBGMCU_REG_IDCODE, UT_DBGMCU_ALL_BITS ) );
#if defined(STM32H7RS)
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_SR_PRESET,
                             DbgMcu_Get_RegVal( DBGMCU_REG_SR, UT_DBGMCU_ALL_BITS ) );
    TEST_ASSERT_EQUAL_HEX32( DBGMCU_DBG_AUTH_ACK_HOST_ACK,
                             DbgMcu_Get_RegBit( DBGMCU_REG_DBG_AUTH_ACK, UT_DBGMCU_ALL_BITS ) );
#endif /* STM32H7RS */
}


/**
 * \brief   DbgMcu_Reg_Set_Verified() refuses a value outside of the mask.
 *
 * \details Writes the value 0x6 with the mask 0x3 (bit 2 is outside), then the value 0x2 with the mask 0x3.
 *
 * \par Expected results
 * - The first call returns DBGMCU_REQUEST_ERROR and writes nothing.
 * - The second call returns DBGMCU_REQUEST_OK, only the bits of the mask are changed.
 */
void Ut_DbgMcu_Reg_Set_Verified_ValueOutsideMask_ReturnsErrorNothingWritten( void )
{
    UT_DBGMCU_TEST_REG = UT_DBGMCU_TEST_REG_PRESET;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR,
                       DbgMcu_Reg_Set_Verified( UT_DBGMCU_TEST_REG_ID,
                                                UT_DBGMCU_BITS_0_1_MASK,
                                                UT_DBGMCU_VALUE_OUTSIDE_MASK ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_TEST_REG_PRESET, UT_DBGMCU_TEST_REG );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK,
                       DbgMcu_Reg_Set_Verified( UT_DBGMCU_TEST_REG_ID,
                                                UT_DBGMCU_BITS_0_1_MASK,
                                                UT_DBGMCU_VALUE_INSIDE_MASK ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_TEST_REG_MASKED_WRITE, UT_DBGMCU_TEST_REG );
}


/**
 * \brief   DbgMcu_Reg_Set_BitState() refuses a state outside of the enumeration.
 *
 * \details Requests the state 7 for a bit of the test register, then sets and clears the bit.
 *
 * \par Expected results
 * - The first call returns DBGMCU_REQUEST_ERROR and writes nothing.
 * - Set and clear return DBGMCU_REQUEST_OK and change only the bit.
 */
void Ut_DbgMcu_Reg_Set_BitState_InvalidState_ReturnsErrorNothingWritten( void )
{
    UT_DBGMCU_TEST_REG = UT_DBGMCU_TEST_REG_BIT2;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR,
                       DbgMcu_Reg_Set_BitState( UT_DBGMCU_TEST_REG_ID,
                                                UT_DBGMCU_BIT0,
                                                (dbgMcu_FunctionState_t)UT_DBGMCU_INVALID_STATE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_TEST_REG_BIT2, UT_DBGMCU_TEST_REG );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK,
                       DbgMcu_Reg_Set_BitState( UT_DBGMCU_TEST_REG_ID, UT_DBGMCU_BIT0, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_TEST_REG_BIT2_BIT0, UT_DBGMCU_TEST_REG );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK,
                       DbgMcu_Reg_Set_BitState( UT_DBGMCU_TEST_REG_ID, UT_DBGMCU_BIT0, DBGMCU_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_TEST_REG_BIT2, UT_DBGMCU_TEST_REG );
}

/* ========================== LOCAL FUNCTIONS =============================== */

/** Initializes the module with the default configuration and checks the result */
static void UtDbgMcu_Init_Default( void )
{
    dbgMcu_Config_t config;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );
}


/** Initializes the module with every peripheral of the line frozen and checks the result */
static void UtDbgMcu_Init_AllFrozen( void )
{
    dbgMcu_Config_t config;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );

    for( uint32_t periphIdx = 0u; DBGMCU_PERIPH_CNT > periphIdx; periphIdx++ )
    {
        config.Freeze[ periphIdx ] = DBGMCU_FUNCTION_ACTIVE;
    }

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );
}


/** Returns all the freeze bits of the line in the register (sum of the table of the tests) */
static uint32_t UtDbgMcu_Get_FreezeMask( volatile uint32_t * reg )
{
    uint32_t mask = 0u;

    for( uint32_t periphIdx = 0u; UT_DBGMCU_EXPECTED_CNT > periphIdx; periphIdx++ )
    {
        if( reg == utDbgMcu_ExpectedLut[ periphIdx ].Reg )
        {
            mask |= utDbgMcu_ExpectedLut[ periphIdx ].Mask;
        }
        else
        {
            /* Freeze bit of another register */
        }
    }

    return ( mask );
}


/** Returns the freeze bits of the listed peripherals in the register (table of the tests) */
static uint32_t UtDbgMcu_Get_ListMask( volatile uint32_t * reg,
                                       const dbgMcu_Periph_t * const list,
                                       uint32_t listCnt )
{
    uint32_t mask = 0u;

    for( uint32_t listIdx = 0u; listCnt > listIdx; listIdx++ )
    {
        const utDbgMcu_FreezeItem_t * const item = &utDbgMcu_ExpectedLut[ list[ listIdx ] ];

        if( reg == item->Reg )
        {
            mask |= item->Mask;
        }
        else
        {
            /* Freeze bit of another register */
        }
    }

    return ( mask );
}


/** Presets the bits outside of the bits owned by the module (the noise), the bits owned by the module are cleared */
static void UtDbgMcu_Preset_Noise( void )
{
    DBGMCU->CR = ~UT_DBGMCU_CR_MODULE_MASK;

    for( uint32_t regIdx = 0u; UT_DBGMCU_FREEZE_REG_CNT > regIdx; regIdx++ )
    {
        *utDbgMcu_FreezeReg[ regIdx ] = ~UtDbgMcu_Get_FreezeMask( utDbgMcu_FreezeReg[ regIdx ] );
    }
}


/** Checks that the registers equal the noise of UtDbgMcu_Preset_Noise (nothing was written) */
static void UtDbgMcu_Check_Noise( void )
{
    TEST_ASSERT_EQUAL_HEX32( ~UT_DBGMCU_CR_MODULE_MASK, DBGMCU->CR );

    for( uint32_t regIdx = 0u; UT_DBGMCU_FREEZE_REG_CNT > regIdx; regIdx++ )
    {
        TEST_ASSERT_EQUAL_HEX32( ~UtDbgMcu_Get_FreezeMask( utDbgMcu_FreezeReg[ regIdx ] ),
                                 *utDbgMcu_FreezeReg[ regIdx ] );
    }
}


/** Checks the freeze registers (no noise): every freeze register is 0 */
static void UtDbgMcu_Check_FreezeRegsZero( void )
{
    for( uint32_t regIdx = 0u; UT_DBGMCU_FREEZE_REG_CNT > regIdx; regIdx++ )
    {
        TEST_ASSERT_EQUAL_HEX32( 0u, *utDbgMcu_FreezeReg[ regIdx ] );
    }
}

/* ============================== HW MODELS ================================= */

/** HW model: the Stop bit of the core stays cleared (the write of DBGMCU_CR is ignored) */
static void UtDbgMcu_HwModel_StopNotKept( void )
{
    (void)__atomic_and_fetch( &DBGMCU->CR, (uint32_t)~UT_DBGMCU_CR_LP_STOP_CORE, __ATOMIC_SEQ_CST );
}


/** HW model: the freeze bit of the WWDG stays cleared (the write is ignored) */
static void UtDbgMcu_HwModel_WwdgNotKept( void )
{
    (void)__atomic_and_fetch( &UT_DBGMCU_WWDG_REG, (uint32_t)~UT_DBGMCU_WWDG_MASK, __ATOMIC_SEQ_CST );
}


/** HW model: the freeze bit of the IWDG stays set (the clear is ignored) */
static void UtDbgMcu_HwModel_IwdgSticky( void )
{
    (void)__atomic_or_fetch( &UT_DBGMCU_IWDG_REG, (uint32_t)UT_DBGMCU_IWDG_MASK, __ATOMIC_SEQ_CST );
}


/** HW model: the trace clock enable stays cleared (the write is ignored) */
static void UtDbgMcu_HwModel_TraceNotKept( void )
{
    (void)__atomic_and_fetch( &DBGMCU->CR, (uint32_t)~UT_DBGMCU_CR_TRACE_CLOCK, __ATOMIC_SEQ_CST );
}
