/**
 * \author Mr.Nobody
 * \file ItTest_DbgMcu.c
 * \ingroup DbgMcu
 * \brief Integration tests of Microcontroller Debug Unit (DBGMCU) module on target.
 *
 * DbgMcu module runs on the MCU with the real DBGMCU. Tests verify behavior which cannot be
 * verified by unit tests (emulated registers): the identification of the device line, the
 * freeze bits and the low-power debug bits which stay as written (the write is accepted by the
 * debug state of the device), the debug state reported by the hardware and the registers which are
 * reset only by a power-on reset.
 *
 * Used resources:
 * - DBGMCU (identification, DBGMCU_CR, freeze registers, DBGMCU_SR), no clock, no interrupt
 * - no external wiring
 *
 * \note The DBGMCU registers are reset only by a power-on reset, a system reset between the
 *       test cases does not clear them. Every test case ends with DbgMcu_Deinit() which clears
 *       the bits owned by the module.
 * \note The behavior while the core is halted by the debugger (the frozen timer and watchdog do not
 *       count, the debug connection survives the Stop mode) needs a debugger which halts the core
 *       and is therefore not part of the automatic test cases (the target can not halt itself).
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "DbgMcu_Port.h"                    /* Module under test              */
#include "Nvic_Port.h"                      /* System reset                   */
#include "Stm32.h"                          /* DBGMCU registers (reset test)  */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

static void             ItDbgMcu_Init_Default      ( void );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Device identifier of the device line the firmware is built for (RM0433, RM0399, RM0455, RM0468, RM0477) */
#if defined(STM32H7RS)
#define IT_DBGMCU_DEVICE_ID                 ( DBGMCU_DEVICE_ID_STM32H7RX_H7SX )
#elif defined(STM32H742xx) || \
      defined(STM32H743xx) || \
      defined(STM32H750xx) || \
      defined(STM32H753xx)
#define IT_DBGMCU_DEVICE_ID                 ( DBGMCU_DEVICE_ID_STM32H742_H743_H750_H753 )
#elif defined(STM32H745xG) || \
      defined(STM32H745xx) || \
      defined(STM32H747xG) || \
      defined(STM32H747xx) || \
      defined(STM32H755xx) || \
      defined(STM32H757xx)
#define IT_DBGMCU_DEVICE_ID                 ( DBGMCU_DEVICE_ID_STM32H745_H747_H755_H757 )
#elif defined(STM32H7A3xx)  || \
      defined(STM32H7A3xxQ) || \
      defined(STM32H7B0xx)  || \
      defined(STM32H7B0xxQ) || \
      defined(STM32H7B3xx)  || \
      defined(STM32H7B3xxQ)
#define IT_DBGMCU_DEVICE_ID                 ( DBGMCU_DEVICE_ID_STM32H7A3_H7B0_H7B3 )
#else
#define IT_DBGMCU_DEVICE_ID                 ( DBGMCU_DEVICE_ID_STM32H72X_H73X )
#endif

/** Lowest documented silicon revision (all revisions of the reference manuals are in the range 0x1000 - 0x2FFF) */
#define IT_DBGMCU_REVISION_MIN              ( DBGMCU_REVISION_ID_A )

/** Highest value of the documented revision range (V 0x2003 of STM32H74x / H75x) */
#define IT_DBGMCU_REVISION_MAX              ( 0x2FFFu )

#if defined(STM32H7RS)
/** Freeze register and bit of the IWDG */
#define IT_DBGMCU_IWDG_REG                  ( DBGMCU->APB4FZR )
#define IT_DBGMCU_IWDG_MASK                 ( DBGMCU_APB4FZR_IWDG )

/** Bit of DBGMCU_CR of the debug in Stop mode */
#define IT_DBGMCU_CR_STOP                   ( DBGMCU_CR_DBG_STOP )
#elif defined(CORE_CM4)
/** Freeze register and bit of the IWDG (IWDG1, register of the Cortex-M4) */
#define IT_DBGMCU_IWDG_REG                  ( DBGMCU->APB4FZ2 )
#define IT_DBGMCU_IWDG_MASK                 ( DBGMCU_APB4FZ2_DBG_IWDG1 )

/** Bit of DBGMCU_CR of the debug in Stop mode of the D2 domain */
#define IT_DBGMCU_CR_STOP                   ( DBGMCU_CR_DBG_STOPD2 )
#else
/** Freeze register and bit of the IWDG (IWDG1, register of the Cortex-M7) */
#define IT_DBGMCU_IWDG_REG                  ( DBGMCU->APB4FZ1 )
#define IT_DBGMCU_IWDG_MASK                 ( DBGMCU_APB4FZ1_DBG_IWDG1 )

/** Bit of DBGMCU_CR of the debug in Stop mode of the D1 domain */
#define IT_DBGMCU_CR_STOP                   ( DBGMCU_CR_DBG_STOPD1 )
#endif /* STM32H7RS */

/** Number of the stage in which the registers are set before the system reset (stage 1 follows it) */
#define IT_DBGMCU_STAGE_SET_REGISTERS       ( 0u )

/* ========================== LOCAL VARIABLES =============================== */

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    /* DBGMCU registers are not reset by the system reset between the test cases,
       the tests start with DbgMcu_Init() which writes the whole state of the module */
}


void tearDown( void )
{
    /* Bits owned by the module are cleared (they would survive the system reset) */
    (void)DbgMcu_Deinit();
}

/* =============================== TESTS ==================================== */

/*------------------------------ Identification ------------------------------*/

/**
 * \brief   The device identifier read on the target matches the device line of the firmware.
 *
 * \details Reads the identifier without the initialization of the module.
 *
 * \par Expected results
 * - DbgMcu_Get_DeviceId() returns DBGMCU_REQUEST_OK and the identifier of the device line
 *   (H742/H743/H750/H753 and H745/H747/H755/H757 0x450, H7A3/H7B0/H7B3 0x480, H72x/H73x 0x483, H7Rx/H7Sx 0x485).
 */
void It_DbgMcu_Get_DeviceId_OnTarget_MatchesDeviceLine( void )
{
    dbgMcu_DeviceId_t deviceId = 0u;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DeviceId( &deviceId ) );
    TEST_ASSERT_EQUAL_HEX16( IT_DBGMCU_DEVICE_ID, deviceId );
}


/**
 * \brief   The silicon revision read on the target is in the range of the documented revisions.
 *
 * \details Reads the revision without the initialization of the module.
 *
 * \par Expected results
 * - DbgMcu_Get_RevisionId() returns DBGMCU_REQUEST_OK and a revision in the range 0x1000 - 0x2FFF
 *   (A 0x1000, Z 0x1001, Y 0x1003, X 0x1007 / 0x2001, V 0x2003, B 0x2000).
 */
void It_DbgMcu_Get_RevisionId_OnTarget_InDocumentedRange( void )
{
    dbgMcu_RevisionId_t revisionId = 0u;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_RevisionId( &revisionId ) );
    TEST_ASSERT_GREATER_OR_EQUAL_UINT16( IT_DBGMCU_REVISION_MIN, revisionId );
    TEST_ASSERT_LESS_OR_EQUAL_UINT16( IT_DBGMCU_REVISION_MAX, revisionId );
}

/*--------------------------- Initialization and freeze ----------------------*/

/**
 * \brief   DbgMcu_Init() with the default configuration freezes nothing.
 *
 * \details Initializes the module with the default configuration (the state of the registers
 *          written by an earlier test case or by the debugger is overwritten), reads the freeze of
 *          every peripheral and the low-power debug.
 *
 * \par Expected results
 * - DbgMcu_Init() returns DBGMCU_REQUEST_OK, every peripheral reads DBGMCU_FUNCTION_INACTIVE,
 *   the debug in the Stop and Standby mode reads DBGMCU_FUNCTION_INACTIVE.
 */
void It_DbgMcu_Init_DefaultConfig_NothingFrozen( void )
{
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_ACTIVE;

    ItDbgMcu_Init_Default();

    for( uint32_t periphIdx = 0u; DBGMCU_PERIPH_CNT > periphIdx; periphIdx++ )
    {
        state = DBGMCU_FUNCTION_ACTIVE;

        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( (dbgMcu_Periph_t)periphIdx, &state ) );
        TEST_ASSERT_EQUAL_MESSAGE( DBGMCU_FUNCTION_INACTIVE,
                                   state,
                                   "peripheral frozen after the default configuration" );
    }

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STOP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STANDBY, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );
}


/**
 * \brief   DbgMcu_Init() freezes the requested peripherals on the hardware.
 *
 * \details Requests the freeze of IWDG, WWDG, TIM2 and RTC together with the debug in the Stop mode.
 *
 * \par Expected results
 * - DbgMcu_Init() returns DBGMCU_REQUEST_OK (every written register reads back as written).
 * - The requested peripherals and the Stop mode read DBGMCU_FUNCTION_ACTIVE, TIM3 and the Standby
 *   mode read DBGMCU_FUNCTION_INACTIVE.
 */
void It_DbgMcu_Init_FreezeTable_ReadsBackRequestedPeripherals( void )
{
    dbgMcu_Config_t        config;
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_INACTIVE;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );

    config.LowPowerStop                 = DBGMCU_FUNCTION_ACTIVE;
    config.Freeze[ DBGMCU_PERIPH_IWDG ] = DBGMCU_FUNCTION_ACTIVE;
    config.Freeze[ DBGMCU_PERIPH_WWDG ] = DBGMCU_FUNCTION_ACTIVE;
    config.Freeze[ DBGMCU_PERIPH_TIM2 ] = DBGMCU_FUNCTION_ACTIVE;
    config.Freeze[ DBGMCU_PERIPH_RTC  ] = DBGMCU_FUNCTION_ACTIVE;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( DBGMCU_PERIPH_IWDG, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( DBGMCU_PERIPH_WWDG, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( DBGMCU_PERIPH_TIM2, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( DBGMCU_PERIPH_RTC, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( DBGMCU_PERIPH_TIM3, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STOP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STANDBY, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );
}


/**
 * \brief   The freeze bit of every peripheral of the device line can be set and cleared on the hardware.
 *
 * \details For every item of the list: freezes the peripheral, reads the state, releases it and reads the
 *          state. The module verifies every write by a read-back, a freeze bit which the device does not
 *          accept (for example secure peripheral with the secure invasive debug disabled) fails the test.
 *
 * \par Expected results
 * - DbgMcu_Set_PeriphFreeze() returns DBGMCU_REQUEST_OK for both states of every peripheral,
 *   DbgMcu_Get_PeriphFreeze() returns the state which was set.
 */
void It_DbgMcu_Set_PeriphFreeze_EveryPeripheral_ReadsBackOnHardware( void )
{
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_INACTIVE;

    ItDbgMcu_Init_Default();

    for( uint32_t periphIdx = 0u; DBGMCU_PERIPH_CNT > periphIdx; periphIdx++ )
    {
        const dbgMcu_Periph_t periph = (dbgMcu_Periph_t)periphIdx;

        TEST_ASSERT_EQUAL_MESSAGE( DBGMCU_REQUEST_OK,
                                   DbgMcu_Set_PeriphFreeze( periph, DBGMCU_FUNCTION_ACTIVE ),
                                   "freeze of a peripheral not accepted" );
        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( periph, &state ) );
        TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );

        TEST_ASSERT_EQUAL_MESSAGE( DBGMCU_REQUEST_OK,
                                   DbgMcu_Set_PeriphFreeze( periph, DBGMCU_FUNCTION_INACTIVE ),
                                   "release of a peripheral not accepted" );
        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( periph, &state ) );
        TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );
    }
}


/**
 * \brief   DbgMcu_Set_PeriphFreezeAll() freezes and releases all peripherals on the hardware.
 *
 * \details Freezes all peripherals and reads the state of every one, releases all of them and reads again.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK for both calls, every peripheral reads DBGMCU_FUNCTION_ACTIVE after the freeze and
 *   DBGMCU_FUNCTION_INACTIVE after the release.
 */
void It_DbgMcu_Set_PeriphFreezeAll_ActiveAndInactive_ReadsBackEveryPeripheral( void )
{
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_INACTIVE;

    ItDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreezeAll( DBGMCU_FUNCTION_ACTIVE ) );

    for( uint32_t periphIdx = 0u; DBGMCU_PERIPH_CNT > periphIdx; periphIdx++ )
    {
        state = DBGMCU_FUNCTION_INACTIVE;

        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( (dbgMcu_Periph_t)periphIdx, &state ) );
        TEST_ASSERT_EQUAL_MESSAGE( DBGMCU_FUNCTION_ACTIVE, state, "peripheral not frozen by the freeze of all" );
    }

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreezeAll( DBGMCU_FUNCTION_INACTIVE ) );

    for( uint32_t periphIdx = 0u; DBGMCU_PERIPH_CNT > periphIdx; periphIdx++ )
    {
        state = DBGMCU_FUNCTION_ACTIVE;

        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( (dbgMcu_Periph_t)periphIdx, &state ) );
        TEST_ASSERT_EQUAL_MESSAGE( DBGMCU_FUNCTION_INACTIVE, state, "peripheral not released by the release of all" );
    }
}

/*------------------------------ Low-power debug -----------------------------*/

/**
 * \brief   The debug in the Sleep, the Stop and the Standby mode can be set and cleared on the hardware.
 *
 * \details Enables and disables the debug in the Stop mode and in the Standby mode, then in the Sleep mode
 *          (STM32H7 has a Sleep bit per domain). The core does not enter the low-power modes.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK for every mode (the write reads back, the D3 bits included), the state follows the request.
 */
void It_DbgMcu_Set_LowPowerDebug_StopAndStandby_ReadsBackOnHardware( void )
{
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_INACTIVE;

    ItDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STOP, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STOP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STANDBY, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STANDBY, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STOP, DBGMCU_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STOP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STANDBY, DBGMCU_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STANDBY, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_SLEEP, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_SLEEP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_SLEEP, DBGMCU_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_SLEEP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );
}

/*-------------------------------- Trace and state ---------------------------*/

/**
 * \brief   The trace and debug clocks of the asynchronous trace are accepted by the hardware.
 *
 * \details Enables the clocks of the asynchronous trace (TRACESWO) and disables the trace again.
 *          The sources of the trace (Core module) are not configured, only the debugger side is set.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK for both requests (DBGMCU_CR reads back as written).
 */
void It_DbgMcu_Set_TraceEnable_Async_AcceptedByHardware( void )
{
    ItDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_TraceEnable( DBGMCU_TRACE_ASYNC ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_TraceEnable( DBGMCU_TRACE_DISABLED ) );
}


/**
 * \brief   The debug state reports the open debug access of the board (STM32H7R / STM32H7S).
 *
 * \details Reads the debug state of the device which is programmed and debugged by the test host (open
 *          device, the system access port is enabled after the reset).
 *
 * \par Expected results
 * - STM32H7R / STM32H7S: DbgMcu_Get_DebugState() returns DBGMCU_REQUEST_OK, the state has the bit
 *   DBGMCU_DEBUG_STATE_ACCESS_ENABLED.
 * - The other STM32H7 lines (no status register): DBGMCU_REQUEST_ERROR.
 */
void It_DbgMcu_Get_DebugState_OnTarget_AccessEnabled( void )
{
    dbgMcu_DebugState_t state = DBGMCU_DEBUG_STATE_NONE;

    ItDbgMcu_Init_Default();

#if defined(STM32H7RS)
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DebugState( &state ) );
    TEST_ASSERT_BITS_HIGH( DBGMCU_DEBUG_STATE_ACCESS_ENABLED, state );
#else
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_DebugState( &state ) );
#endif /* STM32H7RS */
}

/*-------------------------------- Deinitialization --------------------------*/

/**
 * \brief   DbgMcu_Deinit() clears the bits of the module on the hardware.
 *
 * \details Freezes IWDG and enables the debug in the Stop mode, deinitializes the module and reads the
 *          registers directly (the getters of the module need the initialization).
 *
 * \par Expected results
 * - DbgMcu_Deinit() returns DBGMCU_REQUEST_OK, the IWDG freeze bit and the Stop bit of the core read 0.
 */
void It_DbgMcu_Deinit_AfterFreeze_ClearsBitsOfModule( void )
{
    ItDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_IWDG, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STOP, DBGMCU_FUNCTION_ACTIVE ) );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Deinit() );

    TEST_ASSERT_BITS_LOW( IT_DBGMCU_IWDG_MASK, IT_DBGMCU_IWDG_REG );
    TEST_ASSERT_BITS_LOW( IT_DBGMCU_CR_STOP, DBGMCU->CR );
}

/*------------------------------- System reset -------------------------------*/

/**
 * \brief   The freeze bits and the low-power debug bits survive a system reset.
 *
 * \details
 * 1. Stage 0: expects reset, enables the debug in the Stop mode and freezes IWDG, requests system reset.
 * 2. Stage 1 (after reset): reads the registers directly (the module is not initialized after the reset).
 *
 * \par Expected results
 * 1. MCU is reset, code after the request is not executed.
 * 2. The IWDG freeze bit and the Stop bit of the core are still set (the DBGMCU registers are reset only by a
 *    power-on reset).
 */
void It_DbgMcu_Registers_SystemReset_KeepFreezeAndLowPowerBits( void )
{
    const integrationTesting_Stage_t stage = IntegrationTesting_Get_Stage();

    if( IT_DBGMCU_STAGE_SET_REGISTERS == stage )
    {
        ItDbgMcu_Init_Default();

        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_IWDG, DBGMCU_FUNCTION_ACTIVE ) );
        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STOP, DBGMCU_FUNCTION_ACTIVE ) );

        IntegrationTesting_Set_ResetExpected();

        Nvic_Set_SystemReset();

        TEST_FAIL_MESSAGE( "System reset did not occur" );
    }
    else
    {
        TEST_ASSERT_BITS_HIGH( IT_DBGMCU_IWDG_MASK, IT_DBGMCU_IWDG_REG );
        TEST_ASSERT_BITS_HIGH( IT_DBGMCU_CR_STOP, DBGMCU->CR );
    }
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief Initializes the module with the default configuration and checks the result.
 */
static void ItDbgMcu_Init_Default( void )
{
    dbgMcu_Config_t config;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );
}
