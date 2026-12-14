/**
 * \author Mr.Nobody
 * \file ItTest_DbgMcu.c
 * \ingroup DbgMcu
 * \brief Integration tests of MCU debug component (DBG) module on target.
 *
 * DbgMcu module runs on the MCU with the real DBG and Rcc. Tests verify behavior which cannot be
 * verified by unit tests (emulated registers): the identification of the device line, the
 * freeze bits and the low-power debug bits which stay as written (the debug support clock is
 * enabled by the module), the functions without meaning on STM32C0 and the registers which are
 * reset only by a power-on reset.
 *
 * Used resources:
 * - DBG (DBG_IDCODE, DBG_CR, freeze registers), debug support clock (RCC DBGEN), no interrupt
 * - no external wiring
 *
 * \note The DBG registers are reset only by a power-on reset, a system reset between the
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
#include "Rcc_Port.h"                       /* DBG clock (reset test)         */
#include "Stm32.h"                          /* DBG registers (reset test)     */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

static void             ItDbgMcu_Init_Default      ( void );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Device identifier of the device line the firmware is built for (RM0490 Table 178) */
#if defined(STM32C011xx)
#define IT_DBGMCU_DEVICE_ID                 ( DBGMCU_DEVICE_ID_STM32C011 )
#elif defined(STM32C031xx)
#define IT_DBGMCU_DEVICE_ID                 ( DBGMCU_DEVICE_ID_STM32C031 )
#elif defined(STM32C051xx)
#define IT_DBGMCU_DEVICE_ID                 ( DBGMCU_DEVICE_ID_STM32C051 )
#elif defined(STM32C071xx)
#define IT_DBGMCU_DEVICE_ID                 ( DBGMCU_DEVICE_ID_STM32C071 )
#elif defined(STM32C091xx) || \
      defined(STM32C092xx)
#define IT_DBGMCU_DEVICE_ID                 ( DBGMCU_DEVICE_ID_STM32C091_C092 )
#else
#error "DbgMcu integration tests: unknown STM32C0 device line"
#endif

/** Revision field of a device without a revision (the field is never 0 on a real device) */
#define IT_DBGMCU_REVISION_NONE             ( 0u )

/** Value of the debug state preset before the calls which must not write it */
#define IT_DBGMCU_DEBUG_STATE_PRESET        ( 0xA5A5A5A5u )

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
 *   (STM32C011 0x443, C031 0x453, C051 0x44C, C071 0x493, C091/C092 0x44D).
 */
void It_DbgMcu_Get_DeviceId_OnTarget_MatchesDeviceLine( void )
{
    dbgMcu_DeviceId_t deviceId = 0u;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DeviceId( &deviceId ) );
    TEST_ASSERT_EQUAL_HEX16( IT_DBGMCU_DEVICE_ID, deviceId );
}


/**
 * \brief   The silicon revision is read on the target.
 *
 * \details Reads the revision without the initialization of the module. The revision values of
 *          STM32C0 are documented in the errata sheets of the lines only, the test checks that the
 *          field is read (not 0) and stable.
 *
 * \par Expected results
 * - DbgMcu_Get_RevisionId() returns DBGMCU_REQUEST_OK and a revision which is not 0.
 * - A second read returns the same revision.
 */
void It_DbgMcu_Get_RevisionId_OnTarget_ReadsStableRevision( void )
{
    dbgMcu_RevisionId_t revisionId     = 0u;
    dbgMcu_RevisionId_t revisionSecond = 0u;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_RevisionId( &revisionId ) );
    TEST_ASSERT_NOT_EQUAL( IT_DBGMCU_REVISION_NONE, revisionId );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_RevisionId( &revisionSecond ) );
    TEST_ASSERT_EQUAL_HEX16( revisionId, revisionSecond );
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
 * \details Requests the freeze of IWDG, WWDG, TIM14 and RTC together with the debug in the Stop mode.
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
    config.Freeze[ DBGMCU_PERIPH_TIM14 ] = DBGMCU_FUNCTION_ACTIVE;
    config.Freeze[ DBGMCU_PERIPH_RTC   ] = DBGMCU_FUNCTION_ACTIVE;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( DBGMCU_PERIPH_IWDG, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( DBGMCU_PERIPH_WWDG, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_PeriphFreeze( DBGMCU_PERIPH_TIM14, &state ) );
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
 *          accept fails the test.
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
 * \brief   The debug in the Stop and the Standby mode can be set and cleared on the hardware.
 *
 * \details Enables and disables the debug in the Stop mode and in the Standby mode, then requests the Sleep mode
 *          (STM32C0 has no setting for it). The core does not enter the low-power modes.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK for the Stop and Standby mode (the write reads back), the state follows the request.
 * - DBGMCU_REQUEST_ERROR for the Sleep mode (no setting).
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

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_SLEEP, DBGMCU_FUNCTION_ACTIVE ) );
}

/*-------------------------------- Trace and state ---------------------------*/

/**
 * \brief   The trace has no function on STM32C0 (no trace port of the Cortex-M0+).
 *
 * \details Requests the disabled trace after the initialization and reads DBG_CR.
 *
 * \par Expected results
 * - DbgMcu_Set_TraceEnable() returns DBGMCU_REQUEST_ERROR, DBG_CR keeps the low-power debug bits of
 *   the module (none after the default configuration).
 */
void It_DbgMcu_Set_TraceEnable_OnTarget_ReturnsError( void )
{
    ItDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_TraceEnable( DBGMCU_TRACE_DISABLED ) );
    TEST_ASSERT_BITS_LOW( DBG_CR_DBG_STOP | DBG_CR_DBG_STANDBY, DBG->CR );
}


/**
 * \brief   The debug state has no function on STM32C0 (no debug status register).
 *
 * \details Reads the debug state after the initialization with a preset output.
 *
 * \par Expected results
 * - DbgMcu_Get_DebugState() returns DBGMCU_REQUEST_ERROR, the output is not written.
 */
void It_DbgMcu_Get_DebugState_OnTarget_ReturnsError( void )
{
    dbgMcu_DebugState_t state = IT_DBGMCU_DEBUG_STATE_PRESET;

    ItDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_DebugState( &state ) );
    TEST_ASSERT_EQUAL_HEX32( IT_DBGMCU_DEBUG_STATE_PRESET, state );
}

/*-------------------------------- Deinitialization --------------------------*/

/**
 * \brief   DbgMcu_Deinit() clears the bits of the module on the hardware.
 *
 * \details Freezes IWDG and enables the debug in the Stop mode, deinitializes the module and reads the
 *          registers directly (the getters of the module need the initialization).
 *
 * \par Expected results
 * - DbgMcu_Deinit() returns DBGMCU_REQUEST_OK, the IWDG freeze bit and DBG_STOP read 0.
 */
void It_DbgMcu_Deinit_AfterFreeze_ClearsBitsOfModule( void )
{
    ItDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_IWDG, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STOP, DBGMCU_FUNCTION_ACTIVE ) );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Deinit() );

    TEST_ASSERT_BITS_LOW( DBG_APB_FZ1_DBG_IWDG_STOP, DBG->APBFZ1 );
    TEST_ASSERT_BITS_LOW( DBG_CR_DBG_STOP, DBG->CR );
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
 * 2. The IWDG freeze bit and DBG_STOP are still set (the DBG registers are reset only by a power-on reset,
 *    RM0490). The debug support clock enabled in stage 0 is reset by the system reset, it is enabled again
 *    before the direct read.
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
        TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_PeriphActive( RCC_PERIPH_DBGMCU ) );

        TEST_ASSERT_BITS_HIGH( DBG_APB_FZ1_DBG_IWDG_STOP, DBG->APBFZ1 );
        TEST_ASSERT_BITS_HIGH( DBG_CR_DBG_STOP, DBG->CR );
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
