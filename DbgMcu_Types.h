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
 * peripheral exists in the DBGMCU registers of the line (CMSIS device header).
 * STM32H7R / STM32H7S (STM32H7RS) and the other STM32H7 lines have their own list.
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

/** Device identifier of STM32H742, STM32H743, STM32H750 and STM32H753 (DBGMCU_IDC.DEV_ID, RM0433) */
#define DBGMCU_DEVICE_ID_STM32H742_H743_H750_H753 ( 0x450u )

/** Device identifier of STM32H745, STM32H747, STM32H755 and STM32H757 (DBGMCU_IDC.DEV_ID, RM0399) */
#define DBGMCU_DEVICE_ID_STM32H745_H747_H755_H757 ( 0x450u )

/** Device identifier of STM32H7A3, STM32H7B0 and STM32H7B3 (DBGMCU_IDC.DEV_ID, RM0455) */
#define DBGMCU_DEVICE_ID_STM32H7A3_H7B0_H7B3      ( 0x480u )

/** Device identifier of STM32H72x and STM32H73x (DBGMCU_IDC.DEV_ID, RM0468) */
#define DBGMCU_DEVICE_ID_STM32H72X_H73X           ( 0x483u )

/** Device identifier of STM32H7Rx and STM32H7Sx (DBGMCU_IDCODE.DEV_ID, RM0477) */
#define DBGMCU_DEVICE_ID_STM32H7RX_H7SX           ( 0x485u )

/** Silicon revision A (DBGMCU_IDC.REV_ID: STM32H7A3 / H7B0 / H7B3, STM32H72x / H73x) */
#define DBGMCU_REVISION_ID_A                 ( 0x1000u )

/** Silicon revision Z (DBGMCU_IDC.REV_ID: STM32H742 / H743 / H750 / H753, STM32H7A3 / H7B0 / H7B3, STM32H72x / H73x) */
#define DBGMCU_REVISION_ID_Z                 ( 0x1001u )

/** Silicon revision Y (DBGMCU_IDC.REV_ID: STM32H742 / H743 / H750 / H753, STM32H7Rx / H7Sx) */
#define DBGMCU_REVISION_ID_Y                 ( 0x1003u )

/** Silicon revision X of STM32H7A3 / H7B0 / H7B3 (DBGMCU_IDC.REV_ID, RM0455) */
#define DBGMCU_REVISION_ID_X_STM32H7A3_H7B   ( 0x1007u )

/** Silicon revision X of STM32H742 / H743 / H750 / H753 (DBGMCU_IDC.REV_ID, RM0433) */
#define DBGMCU_REVISION_ID_X_STM32H74X_H75X  ( 0x2001u )

/** Silicon revision V (DBGMCU_IDC.REV_ID: STM32H742 / H743 / H750 / H753, STM32H745 / H747 / H755 / H757) */
#define DBGMCU_REVISION_ID_V                 ( 0x2003u )

/** Silicon revision B (DBGMCU_IDCODE.REV_ID: STM32H7Rx / H7Sx, RM0477) */
#define DBGMCU_REVISION_ID_B                 ( 0x2000u )

/** Debug state: nothing reported by the hardware (access ports locked, no authentication message) */
#define DBGMCU_DEBUG_STATE_NONE              ( 0x00000000u )

/** Debug state: at least one debug access port is enabled (the debug access is open, the device is open or the
 *  debug authentication succeeded). The DBGMCU does not report whether a debugger is connected. */
#define DBGMCU_DEBUG_STATE_ACCESS_ENABLED    ( 0x00000001u )

/** Debug state: the host to device mailbox of the debug authentication holds an unread message
 *  (DBG_AUTH_ACK.HOST_ACK) */
#define DBGMCU_DEBUG_STATE_AUTH_HOST_MSG     ( 0x00000002u )

/** Debug state: the device to host mailbox of the debug authentication holds an unread message
 *  (DBG_AUTH_ACK.DEV_ACK) */
#define DBGMCU_DEBUG_STATE_AUTH_DEVICE_MSG   ( 0x00000004u )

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


/** \brief Type used to store the silicon revision (16 bits, see DBGMCU_REVISION_ID_xxx) */
typedef uint16_t dbgMcu_RevisionId_t;


/** \brief Type used to store the debug state, bit mask of DBGMCU_DEBUG_STATE_xxx */
typedef uint32_t dbgMcu_DebugState_t;


/** \brief Low-power modes in which the debug connection can be kept.
 *
 * \note On STM32H7 the bits of the domain of the core the code runs on are used (D1 for the Cortex-M7, D2 for
 *       the Cortex-M4 of the dual-core lines) together with the bit of the D3 domain where the line has one
 *       (the debug connection over the D3 domain). STM32H7R / STM32H7S have one bit per mode (DBG_SLEEP,
 *       DBG_STOP, DBG_STANDBY).
 */
typedef enum
{
    DBGMCU_LP_SLEEP = 0u, /**< Sleep mode   (DBG_SLEEPD1 / DBG_SLEEPD2, DBG_SLEEP)                */
    DBGMCU_LP_STOP,       /**< Stop mode    (DBG_STOPD1 / DBG_STOPD2 and DBG_STOPD3, DBG_STOP)    */
    DBGMCU_LP_STANDBY,    /**< Standby mode (DBG_STANDBYD1 / D2 and DBG_STANDBYD3, DBG_STANDBY)   */
    DBGMCU_LP_CNT         /**< Count of low-power modes                                           */
}   dbgMcu_LowPower_t;


/** \brief Assignment of the trace pins and the trace clock (debugger side of the trace)
 *
 * \note The DBGMCU of STM32H7 has the trace clock and the debug clock enable bits only: the trace port width of
 *       the synchronous modes is a setting of the TPIU and the pins are alternate functions of the Gpio module,
 *       the synchronous modes are refused (\ref DBGMCU_REQUEST_ERROR).
 */
typedef enum
{
    DBGMCU_TRACE_DISABLED = 0u, /**< Trace clock disabled                                                 */
    DBGMCU_TRACE_ASYNC,         /**< Trace and debug clocks enabled (asynchronous trace, TRACESWO)        */
    DBGMCU_TRACE_SYNC_1BIT,     /**< Synchronous mode, port width 1 (refused on STM32H7)                  */
    DBGMCU_TRACE_SYNC_2BIT,     /**< Synchronous mode, port width 2 (refused on STM32H7)                  */
    DBGMCU_TRACE_SYNC_4BIT,     /**< Synchronous mode, port width 4 (refused on STM32H7)                  */
    DBGMCU_TRACE_CNT            /**< Count of trace modes                                                 */
}   dbgMcu_TraceMode_t;


/** \brief Peripherals (and DMA channels) with a freeze bit, which stops them while the core is halted by the debugger.
 *
 * The list contains only the items of the device line, every item is available if the DBGMCU of the line has the
 * freeze bit of the peripheral (the bit of an absent peripheral is reserved). On the dual-core lines the freeze
 * registers of the core the code runs on are used (the *FZ1 registers for the Cortex-M7, the *FZ2 registers for
 * the Cortex-M4, the same bits).
 */
typedef enum
{
#if defined(STM32H7RS)
    DBGMCU_PERIPH_IWDG = 0u,                  /**< Independent watchdog                     */
    DBGMCU_PERIPH_WWDG,                       /**< Window watchdog                          */

    DBGMCU_PERIPH_TIM1,                       /**< Advanced control timer 1                 */
    DBGMCU_PERIPH_TIM2,                       /**< General purpose timer 2                  */
    DBGMCU_PERIPH_TIM3,                       /**< General purpose timer 3                  */
    DBGMCU_PERIPH_TIM4,                       /**< General purpose timer 4                  */
    DBGMCU_PERIPH_TIM5,                       /**< General purpose timer 5                  */
    DBGMCU_PERIPH_TIM6,                       /**< Basic timer 6                            */
    DBGMCU_PERIPH_TIM7,                       /**< Basic timer 7                            */
    DBGMCU_PERIPH_TIM9,                       /**< General purpose timer 9                  */
    DBGMCU_PERIPH_TIM12,                      /**< General purpose timer 12                 */
    DBGMCU_PERIPH_TIM13,                      /**< General purpose timer 13                 */
    DBGMCU_PERIPH_TIM14,                      /**< General purpose timer 14                 */
    DBGMCU_PERIPH_TIM15,                      /**< General purpose timer 15                 */
    DBGMCU_PERIPH_TIM16,                      /**< General purpose timer 16                 */
    DBGMCU_PERIPH_TIM17,                      /**< General purpose timer 17                 */

    DBGMCU_PERIPH_LPTIM1,                     /**< Low power timer 1                        */
    DBGMCU_PERIPH_LPTIM2,                     /**< Low power timer 2                        */
    DBGMCU_PERIPH_LPTIM3,                     /**< Low power timer 3                        */
    DBGMCU_PERIPH_LPTIM4,                     /**< Low power timer 4                        */
    DBGMCU_PERIPH_LPTIM5,                     /**< Low power timer 5                        */

    DBGMCU_PERIPH_RTC,                        /**< Real time clock                          */

    DBGMCU_PERIPH_I2C1_TIMEOUT,               /**< I2C1 SMBUS timeout                       */
    DBGMCU_PERIPH_I2C2_TIMEOUT,               /**< I2C2 SMBUS timeout                       */
    DBGMCU_PERIPH_I2C3_TIMEOUT,               /**< I2C3 SMBUS timeout                       */

    DBGMCU_PERIPH_GPDMA1_CH0,                 /**< General purpose DMA1 channel 0           */
    DBGMCU_PERIPH_GPDMA1_CH1,                 /**< General purpose DMA1 channel 1           */
    DBGMCU_PERIPH_GPDMA1_CH2,                 /**< General purpose DMA1 channel 2           */
    DBGMCU_PERIPH_GPDMA1_CH3,                 /**< General purpose DMA1 channel 3           */
    DBGMCU_PERIPH_GPDMA1_CH4,                 /**< General purpose DMA1 channel 4           */
    DBGMCU_PERIPH_GPDMA1_CH5,                 /**< General purpose DMA1 channel 5           */
    DBGMCU_PERIPH_GPDMA1_CH6,                 /**< General purpose DMA1 channel 6           */
    DBGMCU_PERIPH_GPDMA1_CH7,                 /**< General purpose DMA1 channel 7           */
    DBGMCU_PERIPH_GPDMA1_CH8,                 /**< General purpose DMA1 channel 8           */
    DBGMCU_PERIPH_GPDMA1_CH9,                 /**< General purpose DMA1 channel 9           */
    DBGMCU_PERIPH_GPDMA1_CH10,                /**< General purpose DMA1 channel 10          */
    DBGMCU_PERIPH_GPDMA1_CH11,                /**< General purpose DMA1 channel 11          */
    DBGMCU_PERIPH_GPDMA1_CH12,                /**< General purpose DMA1 channel 12          */
    DBGMCU_PERIPH_GPDMA1_CH13,                /**< General purpose DMA1 channel 13          */
    DBGMCU_PERIPH_GPDMA1_CH14,                /**< General purpose DMA1 channel 14          */
    DBGMCU_PERIPH_GPDMA1_CH15,                /**< General purpose DMA1 channel 15          */

    DBGMCU_PERIPH_HPDMA1_CH0,                 /**< High performance DMA1 channel 0          */
    DBGMCU_PERIPH_HPDMA1_CH1,                 /**< High performance DMA1 channel 1          */
    DBGMCU_PERIPH_HPDMA1_CH2,                 /**< High performance DMA1 channel 2          */
    DBGMCU_PERIPH_HPDMA1_CH3,                 /**< High performance DMA1 channel 3          */
    DBGMCU_PERIPH_HPDMA1_CH4,                 /**< High performance DMA1 channel 4          */
    DBGMCU_PERIPH_HPDMA1_CH5,                 /**< High performance DMA1 channel 5          */
    DBGMCU_PERIPH_HPDMA1_CH6,                 /**< High performance DMA1 channel 6          */
    DBGMCU_PERIPH_HPDMA1_CH7,                 /**< High performance DMA1 channel 7          */
    DBGMCU_PERIPH_HPDMA1_CH8,                 /**< High performance DMA1 channel 8          */
    DBGMCU_PERIPH_HPDMA1_CH9,                 /**< High performance DMA1 channel 9          */
    DBGMCU_PERIPH_HPDMA1_CH10,                /**< High performance DMA1 channel 10         */
    DBGMCU_PERIPH_HPDMA1_CH11,                /**< High performance DMA1 channel 11         */
    DBGMCU_PERIPH_HPDMA1_CH12,                /**< High performance DMA1 channel 12         */
    DBGMCU_PERIPH_HPDMA1_CH13,                /**< High performance DMA1 channel 13         */
    DBGMCU_PERIPH_HPDMA1_CH14,                /**< High performance DMA1 channel 14         */
    DBGMCU_PERIPH_HPDMA1_CH15,                /**< High performance DMA1 channel 15         */
#else
    DBGMCU_PERIPH_IWDG = 0u,                  /**< Independent watchdog 1                   */
#if defined(DBGMCU_APB4FZ1_DBG_IWDG2)
    DBGMCU_PERIPH_IWDG2,                      /**< Independent watchdog 2 (dual-core lines) */
#endif
    DBGMCU_PERIPH_WWDG,                       /**< Window watchdog 1                        */
#if defined(DBGMCU_APB1LFZ1_DBG_WWDG2)
    DBGMCU_PERIPH_WWDG2,                      /**< Window watchdog 2 (dual-core lines)      */
#endif

    DBGMCU_PERIPH_TIM1,                       /**< Advanced control timer 1                 */
    DBGMCU_PERIPH_TIM2,                       /**< General purpose timer 2                  */
    DBGMCU_PERIPH_TIM3,                       /**< General purpose timer 3                  */
    DBGMCU_PERIPH_TIM4,                       /**< General purpose timer 4                  */
    DBGMCU_PERIPH_TIM5,                       /**< General purpose timer 5                  */
    DBGMCU_PERIPH_TIM6,                       /**< Basic timer 6                            */
    DBGMCU_PERIPH_TIM7,                       /**< Basic timer 7                            */
    DBGMCU_PERIPH_TIM8,                       /**< Advanced control timer 8                 */
    DBGMCU_PERIPH_TIM12,                      /**< General purpose timer 12                 */
    DBGMCU_PERIPH_TIM13,                      /**< General purpose timer 13                 */
    DBGMCU_PERIPH_TIM14,                      /**< General purpose timer 14                 */
    DBGMCU_PERIPH_TIM15,                      /**< General purpose timer 15                 */
    DBGMCU_PERIPH_TIM16,                      /**< General purpose timer 16                 */
    DBGMCU_PERIPH_TIM17,                      /**< General purpose timer 17                 */
#if defined(DBGMCU_APB1HFZ1_DBG_TIM23)
    DBGMCU_PERIPH_TIM23,                      /**< General purpose timer 23                 */
#endif
#if defined(DBGMCU_APB1HFZ1_DBG_TIM24)
    DBGMCU_PERIPH_TIM24,                      /**< General purpose timer 24                 */
#endif
#if defined(DBGMCU_APB2FZ1_DBG_HRTIM)
    DBGMCU_PERIPH_HRTIM,                      /**< High resolution timer                    */
#endif

    DBGMCU_PERIPH_LPTIM1,                     /**< Low power timer 1                        */
    DBGMCU_PERIPH_LPTIM2,                     /**< Low power timer 2                        */
    DBGMCU_PERIPH_LPTIM3,                     /**< Low power timer 3                        */
#if defined(DBGMCU_APB4FZ1_DBG_LPTIM4)
    DBGMCU_PERIPH_LPTIM4,                     /**< Low power timer 4                        */
#endif
#if defined(DBGMCU_APB4FZ1_DBG_LPTIM5)
    DBGMCU_PERIPH_LPTIM5,                     /**< Low power timer 5                        */
#endif

    DBGMCU_PERIPH_RTC,                        /**< Real time clock                          */

    DBGMCU_PERIPH_I2C1_TIMEOUT,               /**< I2C1 SMBUS timeout                       */
    DBGMCU_PERIPH_I2C2_TIMEOUT,               /**< I2C2 SMBUS timeout                       */
    DBGMCU_PERIPH_I2C3_TIMEOUT,               /**< I2C3 SMBUS timeout                       */
    DBGMCU_PERIPH_I2C4_TIMEOUT,               /**< I2C4 SMBUS timeout                       */
#if defined(DBGMCU_APB1LFZ1_DBG_I2C5)
    DBGMCU_PERIPH_I2C5_TIMEOUT,               /**< I2C5 SMBUS timeout                       */
#endif

#if defined(DBGMCU_APB1HFZ1_DBG_FDCAN)
    DBGMCU_PERIPH_FDCAN,                      /**< FDCAN (all instances, one freeze bit)    */
#endif
#endif /* STM32H7RS */
    DBGMCU_PERIPH_CNT                         /**< Count of the freezable peripherals of the device line */
}   dbgMcu_Periph_t;


/** \brief Type used to store DBGMCU configuration */
typedef struct
{
    /** Debug in Sleep mode (the clocks of the core keep running in Sleep mode) */
    dbgMcu_FunctionState_t LowPowerSleep;

    /** Debug in Stop mode (all clocks and oscillators keep running in Stop mode, higher consumption) */
    dbgMcu_FunctionState_t LowPowerStop;

    /** Debug in Standby mode (core supply and clocks are maintained, no IO state retention, system
     *  reset on exit from Standby mode, higher consumption) */
    dbgMcu_FunctionState_t LowPowerStandby;

    /** Trace clock (debugger side of the trace), \ref DBGMCU_TRACE_DISABLED or \ref DBGMCU_TRACE_ASYNC */
    dbgMcu_TraceMode_t     TraceMode;

    /** Freeze of the peripherals while the core is halted by the debugger, indexed by
     *  \ref dbgMcu_Periph_t. \ref DBGMCU_FUNCTION_ACTIVE stops the peripheral, \ref DBGMCU_FUNCTION_INACTIVE
     *  lets it run (the freeze bit is cleared). */
    dbgMcu_FunctionState_t Freeze[ DBGMCU_PERIPH_CNT ];
}   dbgMcu_Config_t;

/* ========================== EXPORTED VARIABLES ============================ */

/* ========================= EXPORTED FUNCTIONS ============================= */


#endif /* DBGMCU_DBGMCU_TYPES_H */
