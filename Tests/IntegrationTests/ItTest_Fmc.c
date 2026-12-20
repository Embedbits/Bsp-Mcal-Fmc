/**
 * \author Mr.Nobody
 * \file ItTest_Fmc.c
 * \ingroup Fmc
 * \brief Integration tests of the Fmc module on target.
 *
 * The Fmc module runs on the MCU together with the real FMC / GPIO / RCC / NVIC hardware. A bare board carries no
 * external memory, so the tests without a fixture prove what the controller does alone: the module initializes and
 * deinitializes, a NOR / PSRAM / SRAM bank and the NAND bank are configured, enabled and disabled without a fault
 * (no access to the window is made), the window base addresses are reported, the NAND ECC calculation is
 * started and read with an empty write FIFO, the kernel clock source is selected in the RCC and the errata
 * workarounds reach the registers (FMC_CLK period of a PSRAM with the continuous clock, MEMSET of the NAND).
 *
 * Tests that need an external part check a fixture feature: `#if defined(IT_FEATURE_<NAME>) || !defined(IT_FIXTURE)`
 * runs the test, otherwise the test is ignored with a message naming the missing fixture.
 * - IT_FEATURE_FMC_SRAM  : a 16-bit asynchronous SRAM (at least 128 bytes) on the bank 1 (NE1, NOE, NWE, NBL0, NBL1,
 *                          A0 .. A5, D0 .. D15). STM32H7: A0 = PF0 .. A5 = PF5, D0 .. D15 = PD14, PD15, PD0, PD1,
 *                          PE7 .. PE15, PD8 .. PD10, NE1 PD7, NOE PD4, NWE PD5, NBL0 PE0, NBL1 PE1. STM32H7R /
 *                          STM32H7S: A0 .. A3 = PC1 .. PC4, A4 PE7, A5 PC5, D0 .. D7 = PA12 .. PA8, PA2 .. PA0, D8 ..
 *                          D15 = PB13 .. PB10, PB5 .. PB3, PA15, NE1 PD12, NOE PA5, NWE PB2, NBL0 PD8, NBL1 PC0.
 * - IT_FEATURE_FMC_SDRAM : a 16-bit SDRAM (9 column bits, 13 row bits, 4 internal banks) on the SDRAM bank 1; the
 *                          SDRAM pins of the board are configured by the board startup.
 * - IT_FEATURE_FMC_NAND  : a NAND flash on the NAND bank with its ready / busy signal on the FMC_INT / NWAIT pin.
 *
 * Used resources:
 * - FMC (kernel clock HCLK, per_ck / hsi_ker_ck in the kernel clock test), RCC FMCSEL (read)
 * - GPIO of the SRAM fixture (fixture test only)
 *
 * \note Every STM32H7 and STM32H7R / STM32H7S line has the FMC with the SDRAM controller; the tests of a line
 *       without them are ignored (`TEST_IGNORE_MESSAGE`).
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Fmc_Port.h"                       /* Module under test              */
#include "Fmc_Pins.h"                       /* Pin items                      */
#include "Stm32.h"                          /* Device registers definition    */
#include "Rcc_Port.h"                       /* Kernel clock frequency         */
#include <string.h>                         /* memset                         */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

#if defined(FMC_Bank1_R)
static void ItFmc_Get_SramConfig( fmc_NorSramConfig_t * const config );
static void ItFmc_Get_NandConfig( fmc_NandConfig_t * const config );
#if defined(IT_FEATURE_FMC_SRAM) || \
    !defined(IT_FIXTURE)
static void ItFmc_Get_SramPins ( fmc_Config_t * const fmcConfig );
#endif /* IT_FEATURE_FMC_SRAM */
#endif /* FMC_Bank1_R */

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Message of a test on a line without the FMC */
#define IT_FMC_NO_FMC_MSG                     "No FMC on this line."

/** Message of a test on a line without the SDRAM controller */
#define IT_FMC_NO_SDRAM_MSG                   "No SDRAM controller on this line."

/** Message of a test that needs the SRAM fixture */
#define IT_FMC_NO_SRAM_MSG                    "Board without the fixture FMC_SRAM (16-bit SRAM on the bank 1)."

/** Message of a test that needs the SDRAM fixture */
#define IT_FMC_NO_SDRAM_FIXTURE_MSG           "Board without the fixture FMC_SDRAM (16-bit SDRAM on the SDRAM bank 1)."

/** Message of a test that needs the NAND fixture */
#define IT_FMC_NO_NAND_MSG                    "Board without the fixture FMC_NAND (NAND flash with its ready signal)."

/** Interrupt priority used by the tests */
#define IT_FMC_IRQ_PRIO                       ( 5u )

/** Address setup time of the SRAM (ns) */
#define IT_FMC_SRAM_ADDSET_NS                 ( 20u )

/** Data setup time of the SRAM (ns) */
#define IT_FMC_SRAM_DATAST_NS                 ( 40u )

/** Common space setup time of the NAND (ns) */
#define IT_FMC_NAND_SETUP_NS                  ( 20u )

/** Common space wait time of the NAND (ns) */
#define IT_FMC_NAND_WAIT_NS                   ( 50u )

/** Common space hold time of the NAND (ns) */
#define IT_FMC_NAND_HOLD_NS                   ( 20u )

/** Common space high-Z time of the NAND (ns) */
#define IT_FMC_NAND_HIZ_NS                    ( 20u )

/** Delay of ALE and CLE to the read strobe of the NAND (ns) */
#define IT_FMC_NAND_DELAY_NS                  ( 40u )

/** Number of the 16-bit words of the SRAM pattern test */
#define IT_FMC_SRAM_WORD_CNT                  ( 64u )

/** Start value of the SRAM pattern */
#define IT_FMC_SRAM_PATTERN_START             ( 0xA5A5u )

/** Step of the SRAM pattern */
#define IT_FMC_SRAM_PATTERN_STEP              ( 0x0101u )

/** Window address of the SRAM bank 1 (RM0468 24.6, the default map BMAP = 00) */
#define IT_FMC_SRAM_BANK1_ADDRESS             ( 0x60000000u )

/** Window address of the SDRAM bank 1 */
#define IT_FMC_SDRAM_BANK1_ADDRESS            ( 0xC0000000u )

/** Window address of the NAND bank */
#define IT_FMC_NAND_BANK_ADDRESS              ( 0x80000000u )

/** Bits of the ECC result above the 24 valid bits of 512 bytes pages */
#define IT_FMC_ECC_INVALID_MASK               ( 0xFF000000u )

/** Refresh period of the SDRAM (ms) */
#define IT_FMC_SDRAM_PERIOD_MS                ( 64u )

/** Rows refreshed in the refresh period */
#define IT_FMC_SDRAM_ROWS                     ( 8192u )

/** Time of the SDRAM timing parameters (ns) */
#define IT_FMC_SDRAM_TIME_NS                  ( 20u )

/** Time of the SDRAM row cycle (ns) */
#define IT_FMC_SDRAM_ROW_CYCLE_NS             ( 60u )

/** Time of the SDRAM self-refresh (ns) */
#define IT_FMC_SDRAM_SELF_REFRESH_NS          ( 42u )

/** Number of the address pins of the SRAM fixture */
#define IT_FMC_SRAM_ADDRESS_PIN_CNT           ( 6u )

/** Number of the data pins of the SRAM fixture */
#define IT_FMC_SRAM_DATA_PIN_CNT              ( 16u )

/** Number of the control pins of the SRAM fixture */
#define IT_FMC_SRAM_CONTROL_PIN_CNT           ( 5u )

/** Nanoseconds in one second */
#define IT_FMC_NS_PER_S                       ( 1000000000u )

/** FMC_CLK period of the PSRAM of the continuous clock test in kernel clock cycles */
#define IT_FMC_PSRAM_CLK_CYCLES               ( 3u )

/** Data latency of the PSRAM of the continuous clock test (FMC_CLK cycles) */
#define IT_FMC_PSRAM_DATLAT                   ( 2u )

/** CLKDIV field of an FMC_CLK period of 3 kernel clock cycles */
#define IT_FMC_CLKDIV_3_CYCLES_FIELD          ( 2u )

/** CLKDIV field of an FMC_CLK period of 4 kernel clock cycles */
#define IT_FMC_CLKDIV_4_CYCLES_FIELD          ( 3u )

/** Smallest MEMSET field of the busy NAND erratum workaround (2 cycles) */
#define IT_FMC_MEMSET_MIN_FIELD               ( 1u )

/** Bit 3 of FMC_PCR: reserved on STM32H7, its reset value 1 is kept */
#define IT_FMC_PCR_BIT3                       ( 0x8u )

/** FMCSEL value of the kernel clock rcc_hclk3 / hclk5 */
#define IT_FMC_FMCSEL_HCLK                    ( 0u )

/** FMCSEL value of the kernel clock per_ck (STM32H7) / hsi_ker_ck (STM32H7R / STM32H7S) */
#define IT_FMC_FMCSEL_SRC_3                   ( 3u )

#if defined(STM32H7RS)
/** Kernel clock source of the FMCSEL value 3 */
#define IT_FMC_CLK_SRC_3                      ( FMC_CLK_SRC_HSI )
#else
/** Kernel clock source of the FMCSEL value 3 */
#define IT_FMC_CLK_SRC_3                      ( FMC_CLK_SRC_PER )
#endif

#if defined(RCC_D1CCIPR_FMCSEL)
/** Kernel clock selection of the FMC in the RCC (STM32H72x / H73x / H74x / H75x) */
#define IT_FMC_FMCSEL                         ( ( RCC->D1CCIPR & RCC_D1CCIPR_FMCSEL_Msk ) >> RCC_D1CCIPR_FMCSEL_Pos )
#elif defined(RCC_CDCCIPR_FMCSEL)
/** Kernel clock selection of the FMC in the RCC (STM32H7A3 / H7B0 / H7B3) */
#define IT_FMC_FMCSEL                         ( ( RCC->CDCCIPR & RCC_CDCCIPR_FMCSEL_Msk ) >> RCC_CDCCIPR_FMCSEL_Pos )
#else
/** Kernel clock selection of the FMC in the RCC (STM32H7R / STM32H7S) */
#define IT_FMC_FMCSEL                         ( ( RCC->CCIPR1 & RCC_CCIPR1_FMCSEL_Msk ) >> RCC_CCIPR1_FMCSEL_Pos )
#endif

/* ========================== LOCAL VARIABLES =============================== */

#if defined(FMC_Bank1_R)
#if defined(IT_FEATURE_FMC_SRAM) || \
    !defined(IT_FIXTURE)

#if defined(STM32H7RS)

/** Address pins of the SRAM fixture (A0 .. A5) */
static const fmc_AddressPin_t itFmc_SramAddressPin[ IT_FMC_SRAM_ADDRESS_PIN_CNT ] =
{
    FMC_A0_PIN_PC1,
    FMC_A1_PIN_PC2,
    FMC_A2_PIN_PC3,
    FMC_A3_PIN_PC4,
    FMC_A4_PIN_PE7,
    FMC_A5_PIN_PC5,
};

/** Data pins of the SRAM fixture (D0 .. D15) */
static const fmc_DataPin_t itFmc_SramDataPin[ IT_FMC_SRAM_DATA_PIN_CNT ] =
{
    FMC_D0_PIN_PA12,
    FMC_D1_PIN_PA11,
    FMC_D2_PIN_PA10,
    FMC_D3_PIN_PA9,
    FMC_D4_PIN_PA8,
    FMC_D5_PIN_PA2,
    FMC_D6_PIN_PA1,
    FMC_D7_PIN_PA0,
    FMC_D8_PIN_PB13,
    FMC_D9_PIN_PB12,
    FMC_D10_PIN_PB11,
    FMC_D11_PIN_PB10,
    FMC_D12_PIN_PB5,
    FMC_D13_PIN_PB4,
    FMC_D14_PIN_PB3,
    FMC_D15_PIN_PA15,
};

/** Control pins of the SRAM fixture (NE1, NOE, NWE, NBL0, NBL1) */
static const fmc_ControlPin_t itFmc_SramControlPin[ IT_FMC_SRAM_CONTROL_PIN_CNT ] =
{
    FMC_NE1_PIN_PD12,
    FMC_NOE_PIN_PA5,
    FMC_NWE_PIN_PB2,
    FMC_NBL0_PIN_PD8,
    FMC_NBL1_PIN_PC0,
};

#else

/** Address pins of the SRAM fixture (A0 .. A5) */
static const fmc_AddressPin_t itFmc_SramAddressPin[ IT_FMC_SRAM_ADDRESS_PIN_CNT ] =
{
    FMC_A0_PIN_PF0,
    FMC_A1_PIN_PF1,
    FMC_A2_PIN_PF2,
    FMC_A3_PIN_PF3,
    FMC_A4_PIN_PF4,
    FMC_A5_PIN_PF5,
};

/** Data pins of the SRAM fixture (D0 .. D15) */
static const fmc_DataPin_t itFmc_SramDataPin[ IT_FMC_SRAM_DATA_PIN_CNT ] =
{
    FMC_D0_PIN_PD14,
    FMC_D1_PIN_PD15,
    FMC_D2_PIN_PD0,
    FMC_D3_PIN_PD1,
    FMC_D4_PIN_PE7,
    FMC_D5_PIN_PE8,
    FMC_D6_PIN_PE9,
    FMC_D7_PIN_PE10,
    FMC_D8_PIN_PE11,
    FMC_D9_PIN_PE12,
    FMC_D10_PIN_PE13,
    FMC_D11_PIN_PE14,
    FMC_D12_PIN_PE15,
    FMC_D13_PIN_PD8,
    FMC_D14_PIN_PD9,
    FMC_D15_PIN_PD10,
};

/** Control pins of the SRAM fixture (NE1, NOE, NWE, NBL0, NBL1) */
static const fmc_ControlPin_t itFmc_SramControlPin[ IT_FMC_SRAM_CONTROL_PIN_CNT ] =
{
    FMC_NE1_PIN_PD7,
    FMC_NOE_PIN_PD4,
    FMC_NWE_PIN_PD5,
    FMC_NBL0_PIN_PE0,
    FMC_NBL1_PIN_PE1,
};

#endif /* STM32H7RS */

#endif /* IT_FEATURE_FMC_SRAM */
#endif /* FMC_Bank1_R */

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    /* No per-test state */
}


void tearDown( void )
{
    /* Peripheral state is cleared by system reset after the test case */
}

/* ========================== LOCAL FUNCTIONS ================================ */

#if defined(FMC_Bank1_R)

/**
 * \brief Fills the configuration of a 16-bit asynchronous SRAM.
 *
 * \param config [out]: Pointer to the configuration filled in place.
 */
static void ItFmc_Get_SramConfig( fmc_NorSramConfig_t * const config )
{
    (void)memset( config, 0, sizeof( fmc_NorSramConfig_t ) );
    config->MemoryType      = FMC_MEMORY_SRAM;
    config->DataWidth       = FMC_DATA_WIDTH_16;
    config->AddressSetupNs  = IT_FMC_SRAM_ADDSET_NS;
    config->DataSetupNs     = IT_FMC_SRAM_DATAST_NS;
}


/**
 * \brief Fills the configuration of a 16-bit NAND with the ECC of 512 bytes pages.
 *
 * \param config [out]: Pointer to the configuration filled in place.
 */
static void ItFmc_Get_NandConfig( fmc_NandConfig_t * const config )
{
    (void)memset( config, 0, sizeof( fmc_NandConfig_t ) );
    config->DataWidth             = FMC_DATA_WIDTH_16;
    config->EccEnable             = FMC_FUNCTION_ACTIVE;
    config->EccPageSize           = FMC_ECC_PAGE_SIZE_512;
    config->CommonTiming.SetupNs  = IT_FMC_NAND_SETUP_NS;
    config->CommonTiming.WaitNs   = IT_FMC_NAND_WAIT_NS;
    config->CommonTiming.HoldNs   = IT_FMC_NAND_HOLD_NS;
    config->CommonTiming.HiZNs    = IT_FMC_NAND_HIZ_NS;
    config->AttributeTiming       = config->CommonTiming;
    config->AleToReDelayNs        = IT_FMC_NAND_DELAY_NS;
    config->CleToReDelayNs        = IT_FMC_NAND_DELAY_NS;
}


#if defined(IT_FEATURE_FMC_SRAM) || \
    !defined(IT_FIXTURE)
/**
 * \brief Sets the pins of the 16-bit SRAM fixture in the module configuration.
 *
 * \param fmcConfig [in,out]: Pointer to the module configuration (default configuration, pins unused).
 */
static void ItFmc_Get_SramPins( fmc_Config_t * const fmcConfig )
{
    for( uint32_t idx = 0u; ( IT_FMC_SRAM_ADDRESS_PIN_CNT > idx ); idx++ )
    {
        fmcConfig->AddressPin[idx] = itFmc_SramAddressPin[idx];
    }
    for( uint32_t idx = 0u; ( IT_FMC_SRAM_DATA_PIN_CNT > idx ); idx++ )
    {
        fmcConfig->DataPin[idx] = itFmc_SramDataPin[idx];
    }
    for( uint32_t idx = 0u; ( IT_FMC_SRAM_CONTROL_PIN_CNT > idx ); idx++ )
    {
        fmcConfig->ControlPin[idx] = itFmc_SramControlPin[idx];
    }
}
#endif /* IT_FEATURE_FMC_SRAM */

#endif /* FMC_Bank1_R */

/* =============================== TESTS ==================================== */

/**
 * \brief The module version is reported without a fault.
 * \par Expected results
 * \ref Fmc_Get_ModuleVersion returns major version 1.
 */
void It_Fmc_Get_ModuleVersion_ReturnsVersion( void )
{
    fmc_ModuleVersion_t version = Fmc_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 1u, version.Major );
}


/**
 * \brief The module initializes with the default configuration (no bank, no pin) and deinitializes.
 * \par Expected results
 * \ref Fmc_Init returns \ref FMC_REQUEST_OK, a second init returns \ref FMC_REQUEST_ERROR, \ref Fmc_Deinit returns
 * \ref FMC_REQUEST_OK, a second deinit returns \ref FMC_REQUEST_ERROR.
 */
void It_Fmc_Init_DefaultConfig_InitDeinitOk( void )
{
#if defined(FMC_Bank1_R)
    fmc_Config_t config;

    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_DefaultConfig( &config ) );
    config.IrqPriority = IT_FMC_IRQ_PRIO;
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Init( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_ERROR, Fmc_Init( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Deinit() );
    TEST_ASSERT_EQUAL( FMC_REQUEST_ERROR, Fmc_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_FMC_NO_FMC_MSG );
#endif /* FMC_Bank1_R */
}


/**
 * \brief A SRAM bank is configured, enabled and disabled and its window address is reported; the window is not
 *        accessed.
 * \par Expected results
 * Configuration, enable and disable return \ref FMC_REQUEST_OK, the base address of the bank 1 is 0x60000000, a
 * second configuration of the enabled bank returns \ref FMC_REQUEST_ERROR.
 */
void It_Fmc_Set_NorSramConfig_Sram_EnableDisableWithoutAccess( void )
{
#if defined(FMC_Bank1_R)
    fmc_Config_t        config;
    fmc_NorSramConfig_t sram;
    fmc_Address_t       address = 0u;

    ItFmc_Get_SramConfig( &sram );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Init( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_NorSramConfig( FMC_BANK_NOR_PSRAM_1, &sram ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_BankActive( FMC_BANK_NOR_PSRAM_1 ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_ERROR, Fmc_Set_NorSramConfig( FMC_BANK_NOR_PSRAM_1, &sram ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_BankBaseAddress( FMC_BANK_NOR_PSRAM_1, &address ) );
    TEST_ASSERT_EQUAL_HEX32( IT_FMC_SRAM_BANK1_ADDRESS, address );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_BankInactive( FMC_BANK_NOR_PSRAM_1 ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_FMC_NO_FMC_MSG );
#endif /* FMC_Bank1_R */
}


/**
 * \brief A time that the kernel clock can not meet is rejected by the configuration without a fault.
 * \par Expected results
 * \ref Fmc_Set_NorSramConfig returns \ref FMC_REQUEST_ERROR for a data setup time above the field.
 */
void It_Fmc_Set_NorSramConfig_TimeTooLong_ReturnsError( void )
{
#if defined(FMC_Bank1_R)
    fmc_Config_t        config;
    fmc_NorSramConfig_t sram;

    ItFmc_Get_SramConfig( &sram );
    sram.DataSetupNs  = UINT32_MAX;
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Init( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_ERROR, Fmc_Set_NorSramConfig( FMC_BANK_NOR_PSRAM_1, &sram ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_FMC_NO_FMC_MSG );
#endif /* FMC_Bank1_R */
}


/**
 * \brief The NAND bank is configured and enabled and the ECC calculation is started and read without a memory (the
 *        write FIFO is empty, no access to the window is made).
 * \par Expected results
 * Configuration, enable, ECC start, ECC read and disable return \ref FMC_REQUEST_OK, the ECC is within its 24 valid
 * bits, a second read without a new start returns \ref FMC_REQUEST_ERROR.
 */
void It_Fmc_Nand_EccStartRead_EmptyFifoWithoutMemory( void )
{
#if defined(FMC_Bank1_R)
    fmc_Config_t     config;
    fmc_NandConfig_t nand;
    fmc_Ecc_t        ecc = 0u;

    ItFmc_Get_NandConfig( &nand );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Init( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_NandConfig( &nand ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_BankActive( FMC_BANK_NAND ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_NandEccActive() );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_NandEcc( &ecc ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, ( ecc & IT_FMC_ECC_INVALID_MASK ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_ERROR, Fmc_Get_NandEcc( &ecc ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_BankInactive( FMC_BANK_NAND ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_FMC_NO_FMC_MSG );
#endif /* FMC_Bank1_R */
}


/**
 * \brief The kernel clock source of the configuration is selected in the RCC.
 * \par Expected results
 * The default configuration selects FMCSEL 0 (HCLK) and a bank is configured with its frequency; the source per_ck
 * (STM32H7) / hsi_ker_ck (STM32H7R / STM32H7S) selects FMCSEL 3. \ref Fmc_Init and \ref Fmc_Deinit return
 * \ref FMC_REQUEST_OK.
 */
void It_Fmc_Init_ClkSrc_SelectsKernelClockInRcc( void )
{
#if defined(FMC_Bank1_R)
    fmc_Config_t        config;
    fmc_NorSramConfig_t sram;

    ItFmc_Get_SramConfig( &sram );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Init( &config ) );
    TEST_ASSERT_EQUAL_UINT32( IT_FMC_FMCSEL_HCLK, IT_FMC_FMCSEL );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_NorSramConfig( FMC_BANK_NOR_PSRAM_1, &sram ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Deinit() );

    config.ClkSrc = IT_FMC_CLK_SRC_3;
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Init( &config ) );
    TEST_ASSERT_EQUAL_UINT32( IT_FMC_FMCSEL_SRC_3, IT_FMC_FMCSEL );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_FMC_NO_FMC_MSG );
#endif /* FMC_Bank1_R */
}


/**
 * \brief The workaround of the erratum "Duty cycle variation on memory clock while accessing PSRAM in continuous clock
 *        mode" reaches the timing register: a synchronous PSRAM with the continuous clock and an FMC_CLK period of 3
 *        kernel clock cycles gets 4 cycles on the affected lines (the bank is configured, not enabled).
 * \par Expected results
 * CLKDIV of FMC_BTR1 is 3 (4 cycles) on STM32H742 / H743 / H750 / H753, STM32H745 / H747 / H755 / H757 and STM32H7R /
 * STM32H7S, 2 (3 cycles) on the other lines.
 */
void It_Fmc_Set_NorSramConfig_PsramContinuousClock_ClockPeriodWorkaround( void )
{
#if defined(FMC_Bank1_R)
    fmc_Config_t        config;
    fmc_NorSramConfig_t psram;
    rcc_FreqHz_t        kernelClk = 0u;
    uint32_t            clkDiv    = 0u;

    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_DefaultConfig( &config ) );
    config.ContinuousClock = FMC_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Init( &config ) );
    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_PeriphClk( RCC_PERIPH_FMC_HCLK, &kernelClk ) );
    TEST_ASSERT_NOT_EQUAL( 0u, kernelClk );

    ItFmc_Get_SramConfig( &psram );
    psram.MemoryType     = FMC_MEMORY_PSRAM;
    psram.BurstAccess    = FMC_FUNCTION_ACTIVE;
    psram.ClockPeriodNs  = ( ( IT_FMC_PSRAM_CLK_CYCLES * IT_FMC_NS_PER_S ) / kernelClk );
    psram.DataLatency    = IT_FMC_PSRAM_DATLAT;
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_NorSramConfig( FMC_BANK_NOR_PSRAM_1, &psram ) );
    clkDiv = ( ( FMC_Bank1_R->BTCR[1] & FMC_BTRx_CLKDIV_Msk ) >> FMC_BTRx_CLKDIV_Pos );
#if defined(STM32H742xx) || \
    defined(STM32H743xx) || \
    defined(STM32H750xx) || \
    defined(STM32H753xx) || \
    defined(STM32H745xG) || \
    defined(STM32H745xx) || \
    defined(STM32H747xG) || \
    defined(STM32H747xx) || \
    defined(STM32H755xx) || \
    defined(STM32H757xx) || \
    defined(STM32H7RS)
    TEST_ASSERT_EQUAL_UINT32( IT_FMC_CLKDIV_4_CYCLES_FIELD, clkDiv );
#else
    TEST_ASSERT_EQUAL_UINT32( IT_FMC_CLKDIV_3_CYCLES_FIELD, clkDiv );
#endif
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_FMC_NO_FMC_MSG );
#endif /* FMC_Bank1_R */
}


/**
 * \brief The workaround of the erratum "Wrong data read from a busy NAND memory" reaches the register: a common space
 *        setup time of 0 ns gives MEMSET 1; bit 3 of FMC_PCR keeps its reset value.
 * \par Expected results
 * \ref Fmc_Set_NandConfig returns \ref FMC_REQUEST_OK, MEMSET of FMC_PMEM is 1 and bit 3 of FMC_PCR is set.
 */
void It_Fmc_Set_NandConfig_ZeroCommonSetup_MemsetAboveZero( void )
{
#if defined(FMC_Bank1_R)
    fmc_Config_t     config;
    fmc_NandConfig_t nand;

    ItFmc_Get_NandConfig( &nand );
    nand.CommonTiming.SetupNs  = 0u;
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Init( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_NandConfig( &nand ) );
    TEST_ASSERT_EQUAL_UINT32( IT_FMC_MEMSET_MIN_FIELD,
                              ( ( FMC_Bank3_R->PMEM & FMC_PMEM_MEMSET_Msk ) >> FMC_PMEM_MEMSET_Pos ) );
    TEST_ASSERT_EQUAL_HEX32( IT_FMC_PCR_BIT3, ( FMC_Bank3_R->PCR & IT_FMC_PCR_BIT3 ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_FMC_NO_FMC_MSG );
#endif /* FMC_Bank1_R */
}


/**
 * \brief A pattern is written to the SRAM and read back.
 * \par Expected results
 * Every word of the pattern of 64 half words reads back as written.
 */
void It_Fmc_Sram_PatternWriteRead_ReadsBack( void )
{
#if defined(FMC_Bank1_R)
#if defined(IT_FEATURE_FMC_SRAM) || \
    !defined(IT_FIXTURE)
    fmc_Config_t        config;
    fmc_NorSramConfig_t sram;
    fmc_Address_t       address = 0u;
    volatile uint16_t * window  = (volatile uint16_t *)IT_FMC_SRAM_BANK1_ADDRESS;

    ItFmc_Get_SramConfig( &sram );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_DefaultConfig( &config ) );
    ItFmc_Get_SramPins( &config );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Init( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_NorSramConfig( FMC_BANK_NOR_PSRAM_1, &sram ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_BankActive( FMC_BANK_NOR_PSRAM_1 ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_BankBaseAddress( FMC_BANK_NOR_PSRAM_1, &address ) );
    window = (volatile uint16_t *)address;

    for( uint32_t idx = 0u; ( IT_FMC_SRAM_WORD_CNT > idx ); idx++ )
    {
        window[idx] = (uint16_t)( IT_FMC_SRAM_PATTERN_START + ( idx * IT_FMC_SRAM_PATTERN_STEP ) );
    }
    for( uint32_t idx = 0u; ( IT_FMC_SRAM_WORD_CNT > idx ); idx++ )
    {
        const uint16_t expected = (uint16_t)( IT_FMC_SRAM_PATTERN_START + ( idx * IT_FMC_SRAM_PATTERN_STEP ) );
        TEST_ASSERT_EQUAL_HEX16( expected, window[idx] );
    }
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_FMC_NO_SRAM_MSG );
#endif /* IT_FEATURE_FMC_SRAM */
#else
    TEST_IGNORE_MESSAGE( IT_FMC_NO_FMC_MSG );
#endif /* FMC_Bank1_R */
}


/**
 * \brief The SDRAM bank is configured and initialized (clock, precharge, auto-refresh, mode register, refresh rate)
 *        and reports the normal state.
 * \par Expected results
 * Configuration and initialization return \ref FMC_REQUEST_OK, the state is \ref FMC_SDRAM_NORMAL and the base
 * address of the SDRAM bank 1 is 0xC0000000.
 */
void It_Fmc_Sdram_Init_ReportsNormalState( void )
{
#if defined(FMC_Bank5_6_R)
#if defined(IT_FEATURE_FMC_SDRAM) || \
    !defined(IT_FIXTURE)
    fmc_Config_t      config;
    fmc_SdramConfig_t sdram;
    fmc_SdramState_t  state   = FMC_SDRAM_STATE_CNT;
    fmc_Address_t     address = 0u;

    (void)memset( &sdram, 0, sizeof( sdram ) );
    sdram.ColumnBits              = FMC_SDRAM_COLUMN_BITS_9;
    sdram.RowBits                 = FMC_SDRAM_ROW_BITS_13;
    sdram.DataWidth               = FMC_DATA_WIDTH_16;
    sdram.InternalBanks           = FMC_SDRAM_INTERNAL_BANKS_4;
    sdram.CasLatency              = FMC_CAS_LATENCY_3;
    sdram.LoadToActiveDelayNs     = IT_FMC_SDRAM_TIME_NS;
    sdram.ExitSelfRefreshDelayNs  = IT_FMC_SDRAM_ROW_CYCLE_NS;
    sdram.SelfRefreshTimeNs       = IT_FMC_SDRAM_SELF_REFRESH_NS;
    sdram.RowCycleDelayNs         = IT_FMC_SDRAM_ROW_CYCLE_NS;
    sdram.WriteRecoveryTimeNs     = IT_FMC_SDRAM_TIME_NS;
    sdram.RpDelayNs               = IT_FMC_SDRAM_TIME_NS;
    sdram.RcdDelayNs              = IT_FMC_SDRAM_TIME_NS;
    sdram.RefreshPeriodMs         = IT_FMC_SDRAM_PERIOD_MS;
    sdram.RefreshRows             = IT_FMC_SDRAM_ROWS;
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Init( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_SdramConfig( FMC_BANK_SDRAM_1, &sdram ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_SdramInit( FMC_BANK_SDRAM_1 ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_SdramState( FMC_BANK_SDRAM_1, &state ) );
    TEST_ASSERT_EQUAL( FMC_SDRAM_NORMAL, state );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_BankBaseAddress( FMC_BANK_SDRAM_1, &address ) );
    TEST_ASSERT_EQUAL_HEX32( IT_FMC_SDRAM_BANK1_ADDRESS, address );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_FMC_NO_SDRAM_FIXTURE_MSG );
#endif /* IT_FEATURE_FMC_SDRAM */
#else
    TEST_IGNORE_MESSAGE( IT_FMC_NO_SDRAM_MSG );
#endif /* FMC_Bank5_6_R */
}


/**
 * \brief The ready / busy signal of the NAND flash is read.
 * \par Expected results
 * \ref Fmc_Get_NandReadyState returns \ref FMC_REQUEST_OK and an idle NAND flash reports \ref FMC_NAND_READY; the
 * base address of the NAND bank is 0x80000000.
 */
void It_Fmc_Nand_ReadyState_IdleFlashIsReady( void )
{
#if defined(FMC_Bank1_R)
#if defined(IT_FEATURE_FMC_NAND) || \
    !defined(IT_FIXTURE)
    fmc_Config_t         config;
    fmc_NandConfig_t     nand;
    fmc_NandReadyState_t readyState = FMC_NAND_STATE_CNT;
    fmc_Address_t        address    = 0u;

    ItFmc_Get_NandConfig( &nand );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Init( &config ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_NandConfig( &nand ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Set_BankActive( FMC_BANK_NAND ) );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_NandReadyState( &readyState ) );
    TEST_ASSERT_EQUAL( FMC_NAND_READY, readyState );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Get_BankBaseAddress( FMC_BANK_NAND, &address ) );
    TEST_ASSERT_EQUAL_HEX32( IT_FMC_NAND_BANK_ADDRESS, address );
    TEST_ASSERT_EQUAL( FMC_REQUEST_OK, Fmc_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_FMC_NO_NAND_MSG );
#endif /* IT_FEATURE_FMC_NAND */
#else
    TEST_IGNORE_MESSAGE( IT_FMC_NO_FMC_MSG );
#endif /* FMC_Bank1_R */
}
