/**
 * \author Mr.Nobody
 * \file Test_DbgMcu.c
 * \ingroup DbgMcu
 * \brief Unit tests of MCU debug component (DBG) module.
 *
 * DbgMcu.c and DbgMcu_Reg.c are compiled unchanged, DBG registers (base address
 * 0x40015800, inside of the peripheral region of RegMem) are emulated by RegMem. The debug
 * support clock is enabled through the Rcc module (mocked): setUp() ignores the clock enable
 * (returns RCC_REQUEST_OK), the tests of the clock enable stop the ignore and expect the call.
 *
 * The tests of the freeze bits compare the module with an independent table of the tests
 * (utDbgMcu_ExpectedLut: peripheral, register, bit of the CMSIS device header), the table is
 * guarded by the same freeze bit macros as the list of the peripherals, the size of the list
 * is checked against the known number of freezable peripherals of every device line.
 *
 * \note Limitations of the register emulation (RegMem registers are plain memory):
 *       - DBG_IDCODE is read only on HW, the tests preset it by plain writes.
 *       - Ignored writes of HW (for example with the debug support clock disabled) are created by
 *         the HW model of RegMem (UtDbgMcu_HwModel_xxx), which runs after every store.
 *       - Every test case is executed in its own process (CTest), the runtime data of the module
 *         start from the reset state (not initialized) in every test.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "RegMem.h"                         /* Register memory emulation      */
#include "DbgMcu_Port.h"                    /* Module under test              */
#include "DbgMcu_Reg.h"                     /* Register access of the module  */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "Stm32.h"                          /* DBG registers definition       */
/* ============================= TYPEDEFS =================================== */

/** \brief Expected freeze bit of a peripheral (independent of the table of the module) */
typedef struct
{
    dbgMcu_Periph_t     Periph; /**< Peripheral (position in the table)  */
    volatile uint32_t * Reg;    /**< Freeze register of the peripheral   */
    uint32_t            Mask;   /**< Freeze bit of the peripheral        */
}   utDbgMcu_FreezeItem_t;

/* ======================= FORWARD DECLARATIONS ============================= */

static void             UtDbgMcu_Init_Default      ( void );
static void             UtDbgMcu_Init_AllFrozen    ( void );
static uint32_t         UtDbgMcu_Get_FreezeMask    ( volatile uint32_t * reg );
static void             UtDbgMcu_Preset_Noise      ( void );
static void             UtDbgMcu_Check_Noise       ( void );
static void             UtDbgMcu_Check_FreezeRegs  ( uint32_t apbFz1,
                                                     uint32_t apbFz2 );

static void             UtDbgMcu_HwModel_StopNotKept       ( void );
static void             UtDbgMcu_HwModel_WwdgNotKept       ( void );
static void             UtDbgMcu_HwModel_IwdgSticky        ( void );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Bits of DBG_CR owned by the module (low-power debug) */
#define UT_DBGMCU_CR_MODULE_MASK            ( DBG_CR_DBG_STOP | DBG_CR_DBG_STANDBY )

/** Value outside of the enumeration of the function state */
#define UT_DBGMCU_INVALID_STATE             ( 7u )

/** Value of DBG_IDCODE: revision field 0x1001, device STM32C071 (0x493), reserved bits 15:12 = 6 */
#define UT_DBGMCU_IDCODE_C071               ( 0x10016493u )

/** Value of DBG_IDCODE: revision field 0x2000, device STM32C011 (0x443), reserved bits 15:12 = 6 */
#define UT_DBGMCU_IDCODE_C011               ( 0x20006443u )

/** Revision field of UT_DBGMCU_IDCODE_C071 */
#define UT_DBGMCU_REVISION_C071             ( 0x1001u )

/** Revision field of UT_DBGMCU_IDCODE_C011 */
#define UT_DBGMCU_REVISION_C011             ( 0x2000u )

/** Register value or mask with every bit set (preset of a register, mask of the whole register) */
#define UT_DBGMCU_ALL_BITS                  ( 0xFFFFFFFFu )

/** Value of the field DBG_IDCODE.DEV_ID with every bit set (12 bits of the field) */
#define UT_DBGMCU_DEVICE_ID_ALL_BITS        ( 0x0FFFu )

/** Value of the field DBG_IDCODE.REV_ID with every bit set (16 bits of the field) */
#define UT_DBGMCU_REVISION_ID_ALL_BITS      ( 0xFFFFu )

/** Offset of a peripheral value far behind the end of the list of the peripherals */
#define UT_DBGMCU_PERIPH_BEYOND_OFFSET      ( 5u )

/** Value of the debug state preset before the calls which must not write it */
#define UT_DBGMCU_DEBUG_STATE_PRESET        ( 0xA5A5A5A5u )

/** Lowest bit of a register (mask and value of the test writes) */
#define UT_DBGMCU_BIT0                      ( 0x1u )

/** Mask of the two lowest bits of a register */
#define UT_DBGMCU_BITS_0_1_MASK             ( 0x3u )

/** Value of a test write with a bit (bit 2) outside of UT_DBGMCU_BITS_0_1_MASK */
#define UT_DBGMCU_VALUE_OUTSIDE_MASK        ( 0x6u )

/** Value of a test write inside of UT_DBGMCU_BITS_0_1_MASK */
#define UT_DBGMCU_VALUE_INSIDE_MASK         ( 0x2u )

/** Value preset in DBG_APB_FZ1 of the test of the verified write: bits 31:28, bit 2 and bit 0 */
#define UT_DBGMCU_REG_PRESET                ( 0xF0000005u )

/** Value of DBG_APB_FZ1 after the masked write of UT_DBGMCU_VALUE_INSIDE_MASK to the preset value */
#define UT_DBGMCU_REG_MASKED_WRITE          ( 0xF0000006u )

/** Value preset in DBG_APB_FZ1 of the test of the bit state: bit 2 only */
#define UT_DBGMCU_REG_BIT2                  ( 0x00000004u )

/** Value of DBG_APB_FZ1 of the test of the bit state with the bit 0 set additionally */
#define UT_DBGMCU_REG_BIT2_BIT0             ( 0x00000005u )

/* Expected count of the freezable peripherals of the device line (RM0490, CMSIS device headers):
 * common items 9 (IWDG, WWDG, TIM1, TIM3, TIM14, TIM16, TIM17, RTC, I2C1). */
#if defined(STM32C011xx) || \
    defined(STM32C031xx)
/** STM32C011, C031: common items */
#define UT_DBGMCU_PERIPH_CNT                ( 9u )
#elif defined(STM32C051xx) || \
      defined(STM32C071xx)
/** STM32C051, C071: common items and TIM2 */
#define UT_DBGMCU_PERIPH_CNT                ( 10u )
#elif defined(STM32C091xx) || \
      defined(STM32C092xx)
/** STM32C091, C092: common items, TIM2 and TIM15 */
#define UT_DBGMCU_PERIPH_CNT                ( 11u )
#else
#error "DbgMcu unit tests: unknown STM32C0 device line"
#endif

/* ========================== LOCAL VARIABLES =============================== */

/** \brief Expected mapping of the peripherals to the freeze bits (CMSIS device header), in the order of the list */
static const utDbgMcu_FreezeItem_t utDbgMcu_ExpectedLut[] =
{
    { DBGMCU_PERIPH_IWDG,         &DBG->APBFZ1, DBG_APB_FZ1_DBG_IWDG_STOP                },
    { DBGMCU_PERIPH_WWDG,         &DBG->APBFZ1, DBG_APB_FZ1_DBG_WWDG_STOP                },
    { DBGMCU_PERIPH_TIM1,         &DBG->APBFZ2, DBG_APB_FZ2_DBG_TIM1_STOP                },
#if defined(DBG_APB_FZ1_DBG_TIM2_STOP)
    { DBGMCU_PERIPH_TIM2,         &DBG->APBFZ1, DBG_APB_FZ1_DBG_TIM2_STOP                },
#endif
    { DBGMCU_PERIPH_TIM3,         &DBG->APBFZ1, DBG_APB_FZ1_DBG_TIM3_STOP                },
    { DBGMCU_PERIPH_TIM14,        &DBG->APBFZ2, DBG_APB_FZ2_DBG_TIM14_STOP               },
#if defined(DBG_APB_FZ2_DBG_TIM15_STOP)
    { DBGMCU_PERIPH_TIM15,        &DBG->APBFZ2, DBG_APB_FZ2_DBG_TIM15_STOP               },
#endif
    { DBGMCU_PERIPH_TIM16,        &DBG->APBFZ2, DBG_APB_FZ2_DBG_TIM16_STOP               },
    { DBGMCU_PERIPH_TIM17,        &DBG->APBFZ2, DBG_APB_FZ2_DBG_TIM17_STOP               },
    { DBGMCU_PERIPH_RTC,          &DBG->APBFZ1, DBG_APB_FZ1_DBG_RTC_STOP                 },
    { DBGMCU_PERIPH_I2C1_TIMEOUT, &DBG->APBFZ1, DBG_APB_FZ1_DBG_I2C1_SMBUS_TIMEOUT_STOP  },
};

#define UT_DBGMCU_EXPECTED_CNT              ( sizeof( utDbgMcu_ExpectedLut ) / sizeof( utDbgMcu_FreezeItem_t ) )

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

    /* Debug support clock enable succeeds, tests of the clock stop the ignore */
    Rcc_Set_PeriphActive_IgnoreAndReturn( RCC_REQUEST_OK );
}


void tearDown( void )
{
    /* Mocks are verified by generated runner */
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
    config.TraceMode       = DBGMCU_TRACE_CNT;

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
 * \details Presets DBG_IDCODE of STM32C071 (0x10016493) and reads the identifier without the
 *          initialization of the module (the debug support clock is not enabled by the getter).
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK, identifier 0x493 (12 bits, the reserved bits 15:12 are not part of it).
 * - No clock enable request (Rcc_Set_PeriphActive is not called).
 * - DBGMCU_NULL_PTR pointer: DBGMCU_REQUEST_ERROR.
 */
void Ut_DbgMcu_Get_DeviceId_BeforeInit_DecodesField( void )
{
    dbgMcu_DeviceId_t deviceId = 0u;

    Rcc_Set_PeriphActive_StopIgnore();

    DBG->IDCODE = UT_DBGMCU_IDCODE_C071;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DeviceId( &deviceId ) );
    TEST_ASSERT_EQUAL_HEX16( DBGMCU_DEVICE_ID_STM32C071, deviceId );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_DeviceId( DBGMCU_NULL_PTR ) );
}


/**
 * \brief   DbgMcu_Get_DeviceId() decodes the identifier of other devices.
 *
 * \details Presets DBG_IDCODE of STM32C011 (0x20006443), then of a register with every bit set.
 *
 * \par Expected results
 * - Identifier 0x443 for the first value, 0xFFF (the 12 bits of the field only) for the second one.
 */
void Ut_DbgMcu_Get_DeviceId_OtherValues_DecodesTwelveBits( void )
{
    dbgMcu_DeviceId_t deviceId = 0u;

    DBG->IDCODE = UT_DBGMCU_IDCODE_C011;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DeviceId( &deviceId ) );
    TEST_ASSERT_EQUAL_HEX16( DBGMCU_DEVICE_ID_STM32C011, deviceId );

    DBG->IDCODE = UT_DBGMCU_ALL_BITS;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DeviceId( &deviceId ) );
    TEST_ASSERT_EQUAL_HEX16( UT_DBGMCU_DEVICE_ID_ALL_BITS, deviceId );
}


/**
 * \brief   DbgMcu_Get_RevisionId() decodes the silicon revision.
 *
 * \details Presets DBG_IDCODE of STM32C071 (revision field 0x1001) and reads the revision without
 *          the initialization of the module, then the value of STM32C011 (revision field 0x2000) and
 *          the value with every bit set.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK, revision 0x1001, 0x2000 and 0xFFFF (the 16 bits of the field).
 * - DBGMCU_NULL_PTR pointer: DBGMCU_REQUEST_ERROR.
 */
void Ut_DbgMcu_Get_RevisionId_BeforeInit_DecodesField( void )
{
    dbgMcu_RevisionId_t revisionId = 0u;

    DBG->IDCODE = UT_DBGMCU_IDCODE_C071;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_RevisionId( &revisionId ) );
    TEST_ASSERT_EQUAL_HEX16( UT_DBGMCU_REVISION_C071, revisionId );

    DBG->IDCODE = UT_DBGMCU_IDCODE_C011;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_RevisionId( &revisionId ) );
    TEST_ASSERT_EQUAL_HEX16( UT_DBGMCU_REVISION_C011, revisionId );

    DBG->IDCODE = UT_DBGMCU_ALL_BITS;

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
 * \brief   DbgMcu_Init() enables the debug support clock before the first register write.
 *
 * \details Stops the ignore of the clock enable, expects one request of RCC_PERIPH_DBGMCU and
 *          initializes the module with the debug in the Stop mode.
 *
 * \par Expected results
 * - Rcc_Set_PeriphActive( RCC_PERIPH_DBGMCU ) called once, no clock disable.
 * - DBGMCU_REQUEST_OK, DBG_CR holds DBG_STOP.
 */
void Ut_DbgMcu_Init_ValidConfig_EnablesDebugClock( void )
{
    dbgMcu_Config_t config;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );
    config.LowPowerStop = DBGMCU_FUNCTION_ACTIVE;

    Rcc_Set_PeriphActive_StopIgnore();
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_DBGMCU, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( DBG_CR_DBG_STOP, DBG->CR );
}


/**
 * \brief   DbgMcu_Init() stops when the debug support clock can not be enabled.
 *
 * \details The clock enable returns RCC_REQUEST_ERROR for the first (Init) and the second
 *          (Deinit of the failed Init) request. Presets noise to the registers.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, no register is written, the module is not initialized.
 */
void Ut_DbgMcu_Init_ClockError_ReturnsErrorNothingWritten( void )
{
    dbgMcu_Config_t config;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );
    config.LowPowerStop = DBGMCU_FUNCTION_ACTIVE;

    UtDbgMcu_Preset_Noise();

    Rcc_Set_PeriphActive_StopIgnore();
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_DBGMCU, RCC_REQUEST_ERROR );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_DBGMCU, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Init( &config ) );

    UtDbgMcu_Check_Noise();
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_WWDG, DBGMCU_FUNCTION_ACTIVE ) );
}


/**
 * \brief   DbgMcu_Init() with the default configuration clears the bits owned by the module.
 *
 * \details Presets every bit of DBG_CR and of the freeze registers, initializes the module
 *          with the default configuration.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK.
 * - DBG_CR: low-power debug bits cleared, the other (reserved) bits kept.
 * - Freeze registers: the freeze bits of the device line cleared, the other (reserved) bits kept.
 */
void Ut_DbgMcu_Init_DefaultConfig_ClearsOnlyBitsOfModule( void )
{
    dbgMcu_Config_t config;

    DBG->CR     = UT_DBGMCU_ALL_BITS;
    DBG->APBFZ1 = UT_DBGMCU_ALL_BITS;
    DBG->APBFZ2 = UT_DBGMCU_ALL_BITS;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( ~UT_DBGMCU_CR_MODULE_MASK,                  DBG->CR );
    TEST_ASSERT_EQUAL_HEX32( ~UtDbgMcu_Get_FreezeMask( &DBG->APBFZ1 ),   DBG->APBFZ1 );
    TEST_ASSERT_EQUAL_HEX32( ~UtDbgMcu_Get_FreezeMask( &DBG->APBFZ2 ),   DBG->APBFZ2 );
}


/**
 * \brief   DbgMcu_Init() freezes the requested peripherals.
 *
 * \details Requests the freeze of IWDG, WWDG, I2C1 timeout (APB_FZ1), TIM1 and TIM16 (APB_FZ2).
 *          The bit positions are written here as the CMSIS masks of the reference manual registers.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK.
 * - APB_FZ1: IWDG, WWDG and I2C1 bits, APB_FZ2: TIM1 and TIM16 bits, DBG_CR: 0.
 */
void Ut_DbgMcu_Init_FreezeTable_SetsRequestedBits( void )
{
    dbgMcu_Config_t config;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );

    config.Freeze[ DBGMCU_PERIPH_IWDG ]         = DBGMCU_FUNCTION_ACTIVE;
    config.Freeze[ DBGMCU_PERIPH_WWDG ]         = DBGMCU_FUNCTION_ACTIVE;
    config.Freeze[ DBGMCU_PERIPH_I2C1_TIMEOUT ] = DBGMCU_FUNCTION_ACTIVE;
    config.Freeze[ DBGMCU_PERIPH_TIM1 ]         = DBGMCU_FUNCTION_ACTIVE;
    config.Freeze[ DBGMCU_PERIPH_TIM16 ]        = DBGMCU_FUNCTION_ACTIVE;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, DBG->CR );

    UtDbgMcu_Check_FreezeRegs( DBG_APB_FZ1_DBG_IWDG_STOP |
                               DBG_APB_FZ1_DBG_WWDG_STOP |
                               DBG_APB_FZ1_DBG_I2C1_SMBUS_TIMEOUT_STOP,
                               DBG_APB_FZ2_DBG_TIM1_STOP |
                               DBG_APB_FZ2_DBG_TIM16_STOP );
}


/**
 * \brief   DbgMcu_Init() freezes every peripheral of the device line.
 *
 * \details Requests the freeze of all items of the list.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK.
 * - Every freeze register holds exactly the bits of the peripherals of the line (taken from
 *   the table of the tests), DBG_CR: 0.
 */
void Ut_DbgMcu_Init_AllPeripheralsFrozen_SetsEveryBitOfTheLine( void )
{
    UtDbgMcu_Init_AllFrozen();

    TEST_ASSERT_EQUAL_HEX32( 0u, DBG->CR );

    UtDbgMcu_Check_FreezeRegs( UtDbgMcu_Get_FreezeMask( &DBG->APBFZ1 ),
                               UtDbgMcu_Get_FreezeMask( &DBG->APBFZ2 ) );
}


/**
 * \brief   DbgMcu_Init() enables the debug in the Stop and the Standby mode.
 *
 * \details Initializes the module three times (the module can be initialized again): Stop only,
 *          Standby only, both modes.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK, DBG_CR holds DBG_STOP, DBG_STANDBY and both bits respectively,
 *   the freeze registers are 0.
 */
void Ut_DbgMcu_Init_LowPowerDebug_SetsStopAndStandbyBits( void )
{
    dbgMcu_Config_t config;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );

    config.LowPowerStop = DBGMCU_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( DBG_CR_DBG_STOP, DBG->CR );

    config.LowPowerStop    = DBGMCU_FUNCTION_INACTIVE;
    config.LowPowerStandby = DBGMCU_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( DBG_CR_DBG_STANDBY, DBG->CR );

    config.LowPowerStop = DBGMCU_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( DBG_CR_DBG_STOP | DBG_CR_DBG_STANDBY, DBG->CR );

    UtDbgMcu_Check_FreezeRegs( 0u, 0u );
}


/**
 * \brief   DbgMcu_Init() refuses the debug in the Sleep mode.
 *
 * \details STM32C0 has no Sleep bit in DBG_CR (the debug connection is kept by the hardware).
 *          Presets noise to the registers and requests the debug in the Sleep mode together
 *          with a freeze and the Stop mode.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, no register is written (the valid items of the configuration too),
 *   the module is not initialized.
 */
void Ut_DbgMcu_Init_LowPowerSleepActive_ReturnsErrorNothingWritten( void )
{
    dbgMcu_Config_t config;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );

    config.LowPowerSleep                = DBGMCU_FUNCTION_ACTIVE;
    config.LowPowerStop                 = DBGMCU_FUNCTION_ACTIVE;
    config.Freeze[ DBGMCU_PERIPH_IWDG ] = DBGMCU_FUNCTION_ACTIVE;

    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Init( &config ) );

    UtDbgMcu_Check_Noise();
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

    config.Freeze[ DBGMCU_PERIPH_IWDG ]     = DBGMCU_FUNCTION_ACTIVE;
    config.Freeze[ DBGMCU_PERIPH_CNT - 1u ] = (dbgMcu_FunctionState_t)UT_DBGMCU_INVALID_STATE;

    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Init( &config ) );

    UtDbgMcu_Check_Noise();
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_WWDG, DBGMCU_FUNCTION_ACTIVE ) );
}


/**
 * \brief   DbgMcu_Init() refuses a low-power state or a trace mode outside of the enumeration.
 *
 * \details Requests the Stop state 7, the Standby state 7 and the trace mode DBGMCU_TRACE_CNT in turn
 *          (STM32C0: only DBGMCU_TRACE_DISABLED is in the list).
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR for each of them, no register is written, the module is not initialized.
 */
void Ut_DbgMcu_Init_InvalidLowPowerOrTrace_ReturnsErrorNothingWritten( void )
{
    dbgMcu_Config_t config;

    UtDbgMcu_Preset_Noise();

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
    TEST_ASSERT_EQUAL_HEX32( 0u, DBG->CR );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_WWDG, DBGMCU_FUNCTION_ACTIVE ) );
}


/**
 * \brief   DbgMcu_Init() verifies DBG_CR by read-back.
 *
 * \details The HW model clears DBG_STOP after every store (the write is ignored).
 *          Requests the debug in the Stop mode together with the freeze of all peripherals.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, the module is deinitialized (not initialized afterwards).
 * - The freeze registers are not written (they are 0), DBG_CR holds no module bit.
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

    TEST_ASSERT_EQUAL_HEX32( 0u, DBG->CR & UT_DBGMCU_CR_MODULE_MASK );
    UtDbgMcu_Check_FreezeRegs( 0u, 0u );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_TIM3, DBGMCU_FUNCTION_INACTIVE ) );
}


/**
 * \brief   DbgMcu_Init() verifies the freeze registers by read-back.
 *
 * \details The HW model clears the WWDG freeze bit after every store (the write is ignored).
 *          Requests the freeze of all peripherals.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, the module is deinitialized: the bits written before the mismatch
 *   are cleared again (every freeze register is 0), the module is not initialized afterwards.
 */
void Ut_DbgMcu_Init_FreezeReadBackMismatch_ReturnsErrorBitsCleared( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtDbgMcu_HwModel_WwdgNotKept ) );

    UtDbgMcu_Preset_Noise();
    DBG->APBFZ1 = 0u;
    DBG->APBFZ2 = 0u;

    {
        dbgMcu_Config_t config;

        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_DefaultConfig( &config ) );

        for( uint32_t periphIdx = 0u; DBGMCU_PERIPH_CNT > periphIdx; periphIdx++ )
        {
            config.Freeze[ periphIdx ] = DBGMCU_FUNCTION_ACTIVE;
        }

        TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Init( &config ) );
    }

    UtDbgMcu_Check_FreezeRegs( 0u, 0u );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_TIM3, DBGMCU_FUNCTION_ACTIVE ) );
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
    TEST_ASSERT_NOT_EQUAL( 0u, DBG->APBFZ2 );

    UtDbgMcu_Init_Default();

    UtDbgMcu_Check_FreezeRegs( 0u, 0u );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_WWDG, DBGMCU_FUNCTION_ACTIVE ) );
}

/* ============================ DEINITIALIZATION ============================ */

/**
 * \brief   DbgMcu_Deinit() clears the bits of the module and deinitializes it.
 *
 * \details Presets noise (the bits outside of the module), initializes the module with the Stop
 *          and Standby debug and every peripheral frozen, then deinitializes it.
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

    config.LowPowerStop    = DBGMCU_FUNCTION_ACTIVE;
    config.LowPowerStandby = DBGMCU_FUNCTION_ACTIVE;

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
 * \brief   DbgMcu_Deinit() keeps the debug support clock enabled.
 *
 * \details Stops the ignore of the clock enable, expects the clock enable of DbgMcu_Init() and of
 *          DbgMcu_Deinit(). The mock of Rcc_Set_PeriphInactive() has no expectation, a call of it
 *          fails the test.
 *
 * \par Expected results
 * - Rcc_Set_PeriphActive( RCC_PERIPH_DBGMCU ) called by both functions, the clock is never disabled.
 * - DBGMCU_REQUEST_OK for both.
 */
void Ut_DbgMcu_Deinit_AfterInit_KeepsDebugClockEnabled( void )
{
    Rcc_Set_PeriphActive_StopIgnore();
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_DBGMCU, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_DBGMCU, RCC_REQUEST_OK );

    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Deinit() );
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
    DBG->CR     = DBG_CR_DBG_STOP | DBG_CR_DBG_STANDBY;
    DBG->APBFZ1 = DBG_APB_FZ1_DBG_IWDG_STOP;
    DBG->APBFZ2 = DBG_APB_FZ2_DBG_TIM1_STOP;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Deinit() );

    TEST_ASSERT_EQUAL_HEX32( 0u, DBG->CR );
    UtDbgMcu_Check_FreezeRegs( 0u, 0u );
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
 * \details Presets the reserved bit 0 of DBG_CR (not owned by the module), enables Stop, then
 *          Standby, then disables Stop.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK each time, DBG_CR: DBG_STOP, then DBG_STOP + DBG_STANDBY, then DBG_STANDBY,
 *   always with the bit 0 kept, the freeze registers are not touched.
 */
void Ut_DbgMcu_Set_LowPowerDebug_StopAndStandby_SetsAndClearsBits( void )
{
    DBG->CR = UT_DBGMCU_BIT0;

    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STOP, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_BIT0 | DBG_CR_DBG_STOP, DBG->CR );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STANDBY, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_BIT0 | DBG_CR_DBG_STOP | DBG_CR_DBG_STANDBY, DBG->CR );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STOP, DBGMCU_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_BIT0 | DBG_CR_DBG_STANDBY, DBG->CR );

    UtDbgMcu_Check_FreezeRegs( 0u, 0u );
}


/**
 * \brief   DbgMcu_Set_LowPowerDebug() refuses the Sleep mode.
 *
 * \details STM32C0 has no Sleep bit in DBG_CR. Requests the Sleep mode (both states) after
 *          the initialization, with noise preset in the registers.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, no register is written.
 */
void Ut_DbgMcu_Set_LowPowerDebug_Sleep_ReturnsErrorNothingWritten( void )
{
    UtDbgMcu_Init_Default();
    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_SLEEP, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_SLEEP, DBGMCU_FUNCTION_INACTIVE ) );

    UtDbgMcu_Check_Noise();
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
 * \details The HW model clears DBG_STOP after every store (the write is ignored).
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR for the Stop mode.
 * - DBGMCU_REQUEST_OK for the Standby mode (its bit stays as written).
 */
void Ut_DbgMcu_Set_LowPowerDebug_WriteNotKept_ReturnsError( void )
{
    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtDbgMcu_HwModel_StopNotKept ) );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STOP, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK,    DbgMcu_Set_LowPowerDebug( DBGMCU_LP_STANDBY, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( DBG_CR_DBG_STANDBY, DBG->CR );
}


/**
 * \brief   DbgMcu_Get_LowPowerDebug() reads the bits of the Stop and the Standby mode.
 *
 * \details Initializes the module, sets and clears DBG_STOP and DBG_STANDBY directly in the register.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_OK, the state follows the bit of the mode (the other mode does not matter).
 */
void Ut_DbgMcu_Get_LowPowerDebug_StopAndStandby_ReadsBits( void )
{
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_INACTIVE;

    UtDbgMcu_Init_Default();

    DBG->CR = DBG_CR_DBG_STOP;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STOP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STANDBY, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );

    DBG->CR = DBG_CR_DBG_STANDBY;
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STOP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STANDBY, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );
}


/**
 * \brief   DbgMcu_Get_LowPowerDebug() refuses the Sleep mode and invalid parameters.
 *
 * \details Reads the Sleep mode, a mode outside of the list and with a DBGMCU_NULL_PTR pointer after the
 *          initialization.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR for each of them, the output is not written.
 */
void Ut_DbgMcu_Get_LowPowerDebug_SleepOrInvalid_ReturnsErrorOutputKept( void )
{
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_ACTIVE;

    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_SLEEP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_CNT, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_ACTIVE, state );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STOP, DBGMCU_NULL_PTR ) );
}


/**
 * \brief   DbgMcu_Get_LowPowerDebug() needs the initialization.
 *
 * \details Calls the function without DbgMcu_Init() while DBG_STOP is set.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR, the output is not written.
 */
void Ut_DbgMcu_Get_LowPowerDebug_NotInitialized_ReturnsError( void )
{
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_INACTIVE;

    DBG->CR = DBG_CR_DBG_STOP;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_LowPowerDebug( DBGMCU_LP_STOP, &state ) );
    TEST_ASSERT_EQUAL( DBGMCU_FUNCTION_INACTIVE, state );
}

/* ============================ PERIPHERAL FREEZE =========================== */

/**
 * \brief   The list of the peripherals has the expected size and order on the device line.
 *
 * \details Compares the number of the items with the known number of the freezable peripherals
 *          of the device line (RM0490, CMSIS device headers) and with the table of the tests, checks
 *          the order of the table of the tests.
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
 * - After the set exactly the bit of the peripheral is set in its register (and in no other
 *   register), Get returns DBGMCU_FUNCTION_ACTIVE.
 * - After the clear the registers equal the preset noise again, Get returns DBGMCU_FUNCTION_INACTIVE.
 */
void Ut_DbgMcu_Set_PeriphFreeze_EveryPeripheral_SetsAndClearsOnlyItsBit( void )
{
    dbgMcu_FunctionState_t state = DBGMCU_FUNCTION_INACTIVE;

    UtDbgMcu_Init_Default();
    UtDbgMcu_Preset_Noise();

    for( uint32_t periphIdx = 0u; UT_DBGMCU_EXPECTED_CNT > periphIdx; periphIdx++ )
    {
        const utDbgMcu_FreezeItem_t * const item   = &utDbgMcu_ExpectedLut[ periphIdx ];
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
 * \details Freezes TIM3, then WWDG, then releases TIM3.
 *
 * \par Expected results
 * - APB_FZ1 holds TIM3, then TIM3 + WWDG, then WWDG bits only.
 */
void Ut_DbgMcu_Set_PeriphFreeze_TwoPeripherals_BitsAreIndependent( void )
{
    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_TIM3, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( DBG_APB_FZ1_DBG_TIM3_STOP, DBG->APBFZ1 );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_WWDG, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( DBG_APB_FZ1_DBG_TIM3_STOP | DBG_APB_FZ1_DBG_WWDG_STOP, DBG->APBFZ1 );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreeze( DBGMCU_PERIPH_TIM3, DBGMCU_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( DBG_APB_FZ1_DBG_WWDG_STOP, DBG->APBFZ1 );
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
 * \details The HW model clears the WWDG freeze bit after every store (the write is ignored).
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
    TEST_ASSERT_EQUAL_HEX32( DBG_APB_FZ1_DBG_IWDG_STOP, DBG->APBFZ1 );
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

    DBG->APBFZ1 = DBG_APB_FZ1_DBG_IWDG_STOP;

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
 *   DBG_CR is not touched.
 * - After the release the registers equal the preset noise again.
 */
void Ut_DbgMcu_Set_PeriphFreezeAll_ActiveAndInactive_SetsAndClearsAllBits( void )
{
    UtDbgMcu_Preset_Noise();
    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK, DbgMcu_Set_PeriphFreezeAll( DBGMCU_FUNCTION_ACTIVE ) );

    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_ALL_BITS, DBG->APBFZ1 );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_ALL_BITS, DBG->APBFZ2 );
    TEST_ASSERT_EQUAL_HEX32( ~UT_DBGMCU_CR_MODULE_MASK, DBG->CR );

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
 * \brief   DbgMcu_Set_TraceEnable() has no function on STM32C0 (no trace port).
 *
 * \details Calls the function with the disabled trace and with a value outside of the list, before
 *          and after the initialization (noise preset in the registers).
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR each time, no register is written.
 */
void Ut_DbgMcu_Set_TraceEnable_AnyMode_ReturnsErrorNothingWritten( void )
{
    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_TraceEnable( DBGMCU_TRACE_DISABLED ) );
    UtDbgMcu_Check_Noise();

    UtDbgMcu_Init_Default();
    UtDbgMcu_Preset_Noise();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_TraceEnable( DBGMCU_TRACE_DISABLED ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Set_TraceEnable( DBGMCU_TRACE_CNT ) );
    UtDbgMcu_Check_Noise();
}

/* ================================ DEBUG STATE ============================= */

/**
 * \brief   DbgMcu_Get_DebugState() has no function on STM32C0 (no debug status register).
 *
 * \details Calls the function before and after the initialization with a preset output, then with DBGMCU_NULL_PTR.
 *
 * \par Expected results
 * - DBGMCU_REQUEST_ERROR each time, the output is not written.
 */
void Ut_DbgMcu_Get_DebugState_AnyState_ReturnsErrorOutputKept( void )
{
    dbgMcu_DebugState_t state = UT_DBGMCU_DEBUG_STATE_PRESET;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_DebugState( &state ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_DEBUG_STATE_PRESET, state );

    UtDbgMcu_Init_Default();

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_DebugState( &state ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_DEBUG_STATE_PRESET, state );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR, DbgMcu_Get_DebugState( DBGMCU_NULL_PTR ) );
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
 * \brief   The register accessors refuse writes to the read only register.
 *
 * \details Presets DBG_IDCODE, writes it through every write accessor and protocol function.
 *
 * \par Expected results
 * - The register keeps the preset value, the protocol functions return DBGMCU_REQUEST_ERROR,
 *   the Get functions read the register.
 */
void Ut_DbgMcu_Reg_ReadOnlyRegisters_WriteRefused( void )
{
    DBG->IDCODE = UT_DBGMCU_IDCODE_C071;

    DbgMcu_Set_RegBit( DBGMCU_REG_IDCODE, UT_DBGMCU_ALL_BITS );
    DbgMcu_Reset_RegBit( DBGMCU_REG_IDCODE, UT_DBGMCU_ALL_BITS );
    DbgMcu_Set_RegVal( DBGMCU_REG_IDCODE, UT_DBGMCU_ALL_BITS, 0u );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR,
                       DbgMcu_Reg_Set_Verified( DBGMCU_REG_IDCODE, UT_DBGMCU_BIT0, UT_DBGMCU_BIT0 ) );
    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR,
                       DbgMcu_Reg_Set_BitState( DBGMCU_REG_IDCODE, UT_DBGMCU_BIT0, DBGMCU_FUNCTION_INACTIVE ) );

    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_IDCODE_C071,
                             DbgMcu_Get_RegVal( DBGMCU_REG_IDCODE, UT_DBGMCU_ALL_BITS ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_IDCODE_C071,
                             DbgMcu_Get_RegBit( DBGMCU_REG_IDCODE, UT_DBGMCU_ALL_BITS ) );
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
    DBG->APBFZ1 = UT_DBGMCU_REG_PRESET;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR,
                       DbgMcu_Reg_Set_Verified( DBGMCU_REG_APBFZ1,
                                                UT_DBGMCU_BITS_0_1_MASK,
                                                UT_DBGMCU_VALUE_OUTSIDE_MASK ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_REG_PRESET, DBG->APBFZ1 );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK,
                       DbgMcu_Reg_Set_Verified( DBGMCU_REG_APBFZ1,
                                                UT_DBGMCU_BITS_0_1_MASK,
                                                UT_DBGMCU_VALUE_INSIDE_MASK ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_REG_MASKED_WRITE, DBG->APBFZ1 );
}


/**
 * \brief   DbgMcu_Reg_Set_BitState() refuses a state outside of the enumeration.
 *
 * \details Requests the state 7 for a bit of DBG_APB_FZ1, then sets and clears the bit.
 *
 * \par Expected results
 * - The first call returns DBGMCU_REQUEST_ERROR and writes nothing.
 * - Set and clear return DBGMCU_REQUEST_OK and change only the bit.
 */
void Ut_DbgMcu_Reg_Set_BitState_InvalidState_ReturnsErrorNothingWritten( void )
{
    DBG->APBFZ1 = UT_DBGMCU_REG_BIT2;

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_ERROR,
                       DbgMcu_Reg_Set_BitState( DBGMCU_REG_APBFZ1,
                                                UT_DBGMCU_BIT0,
                                                (dbgMcu_FunctionState_t)UT_DBGMCU_INVALID_STATE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_REG_BIT2, DBG->APBFZ1 );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK,
                       DbgMcu_Reg_Set_BitState( DBGMCU_REG_APBFZ1, UT_DBGMCU_BIT0, DBGMCU_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_REG_BIT2_BIT0, DBG->APBFZ1 );

    TEST_ASSERT_EQUAL( DBGMCU_REQUEST_OK,
                       DbgMcu_Reg_Set_BitState( DBGMCU_REG_APBFZ1, UT_DBGMCU_BIT0, DBGMCU_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_DBGMCU_REG_BIT2, DBG->APBFZ1 );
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


/** Presets the bits outside of the bits owned by the module (the noise), the bits owned by the module are cleared */
static void UtDbgMcu_Preset_Noise( void )
{
    DBG->CR     = ~UT_DBGMCU_CR_MODULE_MASK;
    DBG->APBFZ1 = ~UtDbgMcu_Get_FreezeMask( &DBG->APBFZ1 );
    DBG->APBFZ2 = ~UtDbgMcu_Get_FreezeMask( &DBG->APBFZ2 );
}


/** Checks that the registers equal the noise of UtDbgMcu_Preset_Noise (nothing was written) */
static void UtDbgMcu_Check_Noise( void )
{
    TEST_ASSERT_EQUAL_HEX32( ~UT_DBGMCU_CR_MODULE_MASK,                  DBG->CR );
    TEST_ASSERT_EQUAL_HEX32( ~UtDbgMcu_Get_FreezeMask( &DBG->APBFZ1 ),   DBG->APBFZ1 );
    TEST_ASSERT_EQUAL_HEX32( ~UtDbgMcu_Get_FreezeMask( &DBG->APBFZ2 ),   DBG->APBFZ2 );
}


/** Checks the freeze registers (no noise): the registers equal the expected freeze bits */
static void UtDbgMcu_Check_FreezeRegs( uint32_t apbFz1,
                                       uint32_t apbFz2 )
{
    TEST_ASSERT_EQUAL_HEX32( apbFz1, DBG->APBFZ1 );
    TEST_ASSERT_EQUAL_HEX32( apbFz2, DBG->APBFZ2 );
}

/* ============================== HW MODELS ================================= */

/** HW model: DBG_STOP stays cleared (the write of DBG_CR is ignored) */
static void UtDbgMcu_HwModel_StopNotKept( void )
{
    (void)__atomic_and_fetch( &DBG->CR, (uint32_t)~DBG_CR_DBG_STOP, __ATOMIC_SEQ_CST );
}


/** HW model: the freeze bit of the WWDG stays cleared (the write is ignored) */
static void UtDbgMcu_HwModel_WwdgNotKept( void )
{
    (void)__atomic_and_fetch( &DBG->APBFZ1, (uint32_t)~DBG_APB_FZ1_DBG_WWDG_STOP, __ATOMIC_SEQ_CST );
}


/** HW model: the freeze bit of the IWDG stays set (the clear is ignored) */
static void UtDbgMcu_HwModel_IwdgSticky( void )
{
    (void)__atomic_or_fetch( &DBG->APBFZ1, (uint32_t)DBG_APB_FZ1_DBG_IWDG_STOP, __ATOMIC_SEQ_CST );
}
