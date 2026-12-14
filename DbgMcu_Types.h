/**
 * \author Mr.Nobody
 * \file DbgMcu_Types.h
 * \ingroup DbgMcu
 * \brief DbgMcu module global types definition
 *
 * This file contains the types definitions used across the module and are
 * available for other modules through Port file.
 *
 * The lists of the freezable peripherals (\ref dbgMcu_Periph_t) contain exactly
 * the items of the device line: an item exists only if the freeze bit of the
 * peripheral exists in the DBG registers of the line (CMSIS device header).
 *
 */

/**
 * \defgroup DbgMcu DbgMcu
 * \brief DbgMcu module
 */

#ifndef DBGMCU_DBGMCU_TYPES_H
#define DBGMCU_DBGMCU_TYPES_H
/* ============================== INCLUDES ================================== */
#include "stdint.h"                         /* Module types definition        */
#include "Stm32.h"                          /* MCU device header (freeze bits) */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Null pointer definition */
#define DBGMCU_NULL_PTR                      ( ( void* ) 0u )

/** Device identifier of STM32C011 (DBG_IDCODE.DEV_ID, RM0490 Table 178) */
#define DBGMCU_DEVICE_ID_STM32C011           ( 0x443u )

/** Device identifier of STM32C031 (DBG_IDCODE.DEV_ID, RM0490 Table 178) */
#define DBGMCU_DEVICE_ID_STM32C031           ( 0x453u )

/** Device identifier of STM32C051 (DBG_IDCODE.DEV_ID, RM0490 Table 178) */
#define DBGMCU_DEVICE_ID_STM32C051           ( 0x44Cu )

/** Device identifier of STM32C071 (DBG_IDCODE.DEV_ID, RM0490 Table 178) */
#define DBGMCU_DEVICE_ID_STM32C071           ( 0x493u )

/** Device identifier of STM32C091 and STM32C092 (DBG_IDCODE.DEV_ID, RM0490 Table 178) */
#define DBGMCU_DEVICE_ID_STM32C091_C092      ( 0x44Du )

/** Debug state: nothing reported by the hardware (STM32C0 has no debug status register) */
#define DBGMCU_DEBUG_STATE_NONE              ( 0x00000000u )

/* ========================== EXPORTED MACROS =============================== */

/* ============================== TYPEDEFS ================================== */

/** \brief Type signaling major version of SW module */
typedef uint8_t dbgMcu_MajorVersion_t;


/** \brief Type signaling minor version of SW module */
typedef uint8_t dbgMcu_MinorVersion_t;


/** \brief Type signaling patch version of SW module */
typedef uint8_t dbgMcu_PatchVersion_t;


/** \brief Type signaling actual version of SW module */
typedef struct
{
    dbgMcu_MajorVersion_t Major; /**< Major version */
    dbgMcu_MinorVersion_t Minor; /**< Minor version */
    dbgMcu_PatchVersion_t Patch; /**< Patch version */
}   dbgMcu_ModuleVersion_t;


/** Function status enumeration */
typedef enum
{
    DBGMCU_FUNCTION_INACTIVE = 0u, /**< Function status is inactive */
    DBGMCU_FUNCTION_ACTIVE         /**< Function status is active   */
}   dbgMcu_FunctionState_t;


/** Enumeration used to signal request processing state */
typedef enum
{
    DBGMCU_REQUEST_ERROR = 0u, /**< Processing request failed  */
    DBGMCU_REQUEST_OK          /**< Processing request succeed */
}   dbgMcu_RequestState_t;


/** Flag states enumeration */
typedef enum
{
    DBGMCU_FLAG_INACTIVE = 0u, /**< Inactive flag state */
    DBGMCU_FLAG_ACTIVE         /**< Active flag state   */
}   dbgMcu_FlagState_t;


/** \brief Type used to store the device identifier (12 bits, see DBGMCU_DEVICE_ID_xxx) */
typedef uint16_t dbgMcu_DeviceId_t;


/** \brief Type used to store the silicon revision (16 bits, values in the errata sheet of the device line) */
typedef uint16_t dbgMcu_RevisionId_t;


/** \brief Type used to store the debug state (STM32C0: always \ref DBGMCU_DEBUG_STATE_NONE, not reported) */
typedef uint32_t dbgMcu_DebugState_t;


/** \brief Low-power modes in which the debug connection can be kept.
 *
 * \note STM32C0 has no setting for the Sleep mode (the DBG_CR register has the bits DBG_STOP and
 *       DBG_STANDBY only, the core is clocked in the Sleep mode, the debug connection is kept by the
 *       hardware). \ref DBGMCU_LP_SLEEP stays in the list for the common interface, the requests of the
 *       Sleep mode are refused.
 */
typedef enum
{
    DBGMCU_LP_SLEEP = 0u, /**< Sleep mode (no setting on STM32C0, refused)    */
    DBGMCU_LP_STOP,       /**< Stop mode (DBG_CR.DBG_STOP)                    */
    DBGMCU_LP_STANDBY,    /**< Standby and Shutdown mode (DBG_CR.DBG_STANDBY) */
    DBGMCU_LP_CNT         /**< Count of low-power modes                       */
}   dbgMcu_LowPower_t;


/** \brief Assignment of the trace pins and the trace clock (debugger side of the trace).
 *
 * \note The Cortex-M0+ of STM32C0 has no trace port (no TPIU, no SWO), only the disabled trace exists.
 */
typedef enum
{
    DBGMCU_TRACE_DISABLED = 0u, /**< Trace not available (no trace port) */
    DBGMCU_TRACE_CNT            /**< Count of trace modes                */
}   dbgMcu_TraceMode_t;


/** \brief Peripherals with a freeze bit, which stops them while the core is halted by the debugger.
 *
 * The list contains only the items of the device line, every item is available if the DBG of the line has the
 * freeze bit of the peripheral (the bit of an absent peripheral is reserved).
 */
typedef enum
{
    DBGMCU_PERIPH_IWDG = 0u,                  /**< Independent watchdog                     */
    DBGMCU_PERIPH_WWDG,                       /**< Window watchdog                          */

    DBGMCU_PERIPH_TIM1,                       /**< Advanced control timer 1                 */
#if defined(DBG_APB_FZ1_DBG_TIM2_STOP)
    DBGMCU_PERIPH_TIM2,                       /**< General purpose timer 2                  */
#endif
    DBGMCU_PERIPH_TIM3,                       /**< General purpose timer 3                  */
    DBGMCU_PERIPH_TIM14,                      /**< General purpose timer 14                 */
#if defined(DBG_APB_FZ2_DBG_TIM15_STOP)
    DBGMCU_PERIPH_TIM15,                      /**< General purpose timer 15                 */
#endif
    DBGMCU_PERIPH_TIM16,                      /**< General purpose timer 16                 */
    DBGMCU_PERIPH_TIM17,                      /**< General purpose timer 17                 */

    DBGMCU_PERIPH_RTC,                        /**< Real time clock                          */

    DBGMCU_PERIPH_I2C1_TIMEOUT,               /**< I2C1 SMBUS timeout                       */
    DBGMCU_PERIPH_CNT                         /**< Count of the freezable peripherals of the device line */
}   dbgMcu_Periph_t;


/** \brief Type used to store DBGMCU configuration */
typedef struct
{
    /** Debug in Sleep mode. STM32C0 has no setting for it, \ref DBGMCU_FUNCTION_ACTIVE is refused. */
    dbgMcu_FunctionState_t LowPowerSleep;

    /** Debug in Stop mode (FCLK and HCLK keep running from the internal RC oscillator, higher consumption) */
    dbgMcu_FunctionState_t LowPowerStop;

    /** Debug in Standby and Shutdown mode (digital part powered, FCLK and HCLK running, system reset on exit,
     *  higher consumption) */
    dbgMcu_FunctionState_t LowPowerStandby;

    /** Trace pins and trace clock, STM32C0: only \ref DBGMCU_TRACE_DISABLED (no trace port) */
    dbgMcu_TraceMode_t     TraceMode;

    /** Freeze of the peripherals while the core is halted by the debugger, indexed by
     *  \ref dbgMcu_Periph_t. \ref DBGMCU_FUNCTION_ACTIVE stops the peripheral, \ref DBGMCU_FUNCTION_INACTIVE
     *  lets it run (the freeze bit is cleared). */
    dbgMcu_FunctionState_t Freeze[ DBGMCU_PERIPH_CNT ];
}   dbgMcu_Config_t;

/* ========================== EXPORTED VARIABLES ============================ */

/* ========================= EXPORTED FUNCTIONS ============================= */


#endif /* DBGMCU_DBGMCU_TYPES_H */
