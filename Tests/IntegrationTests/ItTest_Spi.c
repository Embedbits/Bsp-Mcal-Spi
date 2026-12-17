/**
 * \author Mr.Nobody
 * \file ItTest_Spi.c
 * \ingroup Spi
 * \brief Integration tests of Serial Peripheral Interface (SPI) module on target.
 *
 * Spi module runs on the MCU together with real RCC, NVIC, GPIO and GPDMA modules
 * and hardware. Tests verify behavior which cannot be verified by unit tests
 * (emulated registers): clock activation, real bus frequency, data transfers by
 * polling, interrupts and DMA, end of transfer detection, CRC calculation and
 * check, overrun and the stop of master half-duplex reception.
 *
 * SPI1 (master) and SPI2 (slave) of the board are wired together (SCK - SCK, MISO -
 * MISO, MOSI - MOSI, pins of the boards in the board blocks below; Nucleo-64:
 * SCK PA5 - PB13, MISO PA6 - PC2, MOSI PA7 - PC3). The slave uses software NSS.
 * Fixture of the board (EmBi_Platform IntegrationTesting, "Board fixtures"): the
 * wiring is feature SPI1_SPI2_LOOP - the master + slave tests are ignored on a board
 * with a fixture without it (a board without a fixture is expected to be wired).
 * The slave transfer is started before the master transfer. Master transfers
 * without gaps between frames (simplex / half-duplex) are received by the slave
 * by DMA - interrupts of both peripherals would share one CPU.
 *
 * Half-duplex: the bidirectional line of the master is MOSI, of the slave MISO -
 * master half-duplex transmission is received by slave
 * simplex reception, slave half-duplex transmission by master full-duplex
 * reception. Data of master half-duplex reception are not driven by anyone - the
 * slave counts the frames clocked by the master.
 *
 * \note The host halts the core for a few milliseconds on every mailbox access
 *       (probe-rs). Peripherals keep running - transfers of the master by DMA
 *       and the slave by interrupts / DMA are not affected, polled transfers are
 *       clocked by the master frame by frame.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Spi_Port.h"                       /* Module under test              */
#include "Rcc_Port.h"                       /* SPI clock state verification   */
#include "Stm32_gpio.h"                     /* NSS pin level                  */
/* ============================= TYPEDEFS =================================== */

/** \brief Counters of callbacks of one peripheral */
typedef struct
{
    volatile uint32_t          CompleteCnt; /**< Count of transfer complete callbacks */
    volatile uint32_t          ErrorCnt;    /**< Count of error callbacks             */
    volatile spi_XferErrorId_t LastError;   /**< Error of the last error callback     */
}   itSpi_Events_t;

/* ======================= FORWARD DECLARATIONS ============================= */

static spi_Config_t It_Spi_Get_Config       ( spi_PeriphId_t periphId );
static void         It_Spi_Init             ( spi_Config_t * const config, spi_XferMode_t xferMode );
static void         It_Spi_Start            ( spi_PeriphId_t periphId, const uint8_t * const txData, uint8_t * const rxData, uint16_t xferSize );
static void         It_Spi_Wait             ( spi_PeriphId_t periphId );
static void         It_Spi_ExpectComplete   ( spi_PeriphId_t periphId, uint32_t completeCnt );
static void         It_Spi_Delay            ( uint32_t loopCnt );
static void         It_Spi_RequireLoop      ( void );
static void         It_Spi_MasterComplete   ( void );
static void         It_Spi_MasterError      ( spi_XferErrorId_t errorId );
static void         It_Spi_SlaveComplete    ( void );
static void         It_Spi_SlaveError       ( spi_XferErrorId_t errorId );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/* Boards are named by their MCU (IT_BOARD_<MCU>, name of the board from the detection). Board names
 * of the project boards file used by the other STM32H5 test sets (IT_BOARD_NUCLEO_*) are accepted too. */
#if defined(IT_BOARD_STM32H503xB) || \
    defined(IT_BOARD_NUCLEO_H503RB)

    /* NUCLEO-H503RB: PA5 (D13, LED LD2) - PB13 (CN10), PA6 (D12) - PC2 (CN7), PA7 (D11) - PC3 (CN7).
     * PA4 is VCP TX (USART3) - hardware NSS of the master on PC8 (CN10) */

    /** SPI1 master (APB2): SCK PA5, MISO PA6, MOSI PA7, NSS PC8 */
    #define IT_SPI_MASTER                   ( SPI_PERIPH_1 )
    #define IT_SPI_MASTER_RCC               ( RCC_PERIPH_SPI1_PLL1Q )
    #define IT_SPI_MASTER_SCK               ( SPI_SCK_PIN_SPI1_PA5 )
    #define IT_SPI_MASTER_MISO              ( SPI_MISO_PIN_SPI1_PA6 )
    #define IT_SPI_MASTER_MOSI              ( SPI_MOSI_PIN_SPI1_PA7 )
    #define IT_SPI_MASTER_NSS               ( SPI_NSS_PIN_SPI1_PC8 )
    #define IT_SPI_MASTER_NSS_PORT          ( GPIOC )
    #define IT_SPI_MASTER_NSS_PIN           ( 8u )

    /** SPI1 GPDMA1 channels (request selection by the module) */
    #define IT_SPI_MASTER_DMA               ( SPI_DMA_PERIPH_1 )
    #define IT_SPI_MASTER_DMA_TX            ( SPI_DMA_CHANNEL_4 )
    #define IT_SPI_MASTER_DMA_RX            ( SPI_DMA_CHANNEL_5 )

    /** SPI2 slave (APB1): SCK PB13, MISO PC2, MOSI PC3 */
    #define IT_SPI_SLAVE                    ( SPI_PERIPH_2 )
    #define IT_SPI_SLAVE_SCK                ( SPI_SCK_PIN_SPI2_PB13 )
    #define IT_SPI_SLAVE_MISO               ( SPI_MISO_PIN_SPI2_PC2 )
    #define IT_SPI_SLAVE_MOSI               ( SPI_MOSI_PIN_SPI2_PC3 )

    /** SPI2 GPDMA1 channels (request selection by the module) */
    #define IT_SPI_SLAVE_DMA                ( SPI_DMA_PERIPH_1 )
    #define IT_SPI_SLAVE_DMA_TX             ( SPI_DMA_CHANNEL_6 )
    #define IT_SPI_SLAVE_DMA_RX             ( SPI_DMA_CHANNEL_7 )

#elif defined(IT_BOARD_STM32H523xE) || \
      defined(IT_BOARD_STM32H533xE) || \
      defined(IT_BOARD_NUCLEO_H533RE)

    /* NUCLEO-H533RE: PA5 (D13, LED LD2) - PB13 (CN10), PA6 (D12) - PC2 (CN7), PA7 (D11) - PC3 (CN7) */

    /** SPI1 master (APB2): SCK PA5, MISO PA6, MOSI PA7, NSS PA4 */
    #define IT_SPI_MASTER                   ( SPI_PERIPH_1 )
    #define IT_SPI_MASTER_RCC               ( RCC_PERIPH_SPI1_PLL1Q )
    #define IT_SPI_MASTER_SCK               ( SPI_SCK_PIN_SPI1_PA5 )
    #define IT_SPI_MASTER_MISO              ( SPI_MISO_PIN_SPI1_PA6 )
    #define IT_SPI_MASTER_MOSI              ( SPI_MOSI_PIN_SPI1_PA7 )
    #define IT_SPI_MASTER_NSS               ( SPI_NSS_PIN_SPI1_PA4 )
    #define IT_SPI_MASTER_NSS_PORT          ( GPIOA )
    #define IT_SPI_MASTER_NSS_PIN           ( 4u )

    /** SPI1 GPDMA1 channels (request selection by the module) */
    #define IT_SPI_MASTER_DMA               ( SPI_DMA_PERIPH_1 )
    #define IT_SPI_MASTER_DMA_TX            ( SPI_DMA_CHANNEL_4 )
    #define IT_SPI_MASTER_DMA_RX            ( SPI_DMA_CHANNEL_5 )

    /** SPI2 slave (APB1): SCK PB13, MISO PC2, MOSI PC3 */
    #define IT_SPI_SLAVE                    ( SPI_PERIPH_2 )
    #define IT_SPI_SLAVE_SCK                ( SPI_SCK_PIN_SPI2_PB13 )
    #define IT_SPI_SLAVE_MISO               ( SPI_MISO_PIN_SPI2_PC2 )
    #define IT_SPI_SLAVE_MOSI               ( SPI_MOSI_PIN_SPI2_PC3 )

    /** SPI2 GPDMA1 channels (request selection by the module) */
    #define IT_SPI_SLAVE_DMA                ( SPI_DMA_PERIPH_1 )
    #define IT_SPI_SLAVE_DMA_TX             ( SPI_DMA_CHANNEL_6 )
    #define IT_SPI_SLAVE_DMA_RX             ( SPI_DMA_CHANNEL_7 )

#elif defined(IT_BOARD_STM32H562xI) || \
      defined(IT_BOARD_STM32H563xI) || \
      defined(IT_BOARD_STM32H573xI) || \
      defined(IT_BOARD_NUCLEO_H563ZI)

    /* NUCLEO-H563ZI: PA5 (D13) - PB10, PA6 (D12) - PC2, PB5 (D11) - PC3.
     * PA7 is Ethernet RMII CRS_DV, PB13 UCPD CC1, PA4 VBUS sense - MOSI on PB5, slave SCK on PB10, NSS on PA15 */

    /** SPI1 master (APB2): SCK PA5, MISO PA6, MOSI PB5, NSS PA15 */
    #define IT_SPI_MASTER                   ( SPI_PERIPH_1 )
    #define IT_SPI_MASTER_RCC               ( RCC_PERIPH_SPI1_PLL1Q )
    #define IT_SPI_MASTER_SCK               ( SPI_SCK_PIN_SPI1_PA5 )
    #define IT_SPI_MASTER_MISO              ( SPI_MISO_PIN_SPI1_PA6 )
    #define IT_SPI_MASTER_MOSI              ( SPI_MOSI_PIN_SPI1_PB5 )
    #define IT_SPI_MASTER_NSS               ( SPI_NSS_PIN_SPI1_PA15 )
    #define IT_SPI_MASTER_NSS_PORT          ( GPIOA )
    #define IT_SPI_MASTER_NSS_PIN           ( 15u )

    /** SPI1 GPDMA1 channels (request selection by the module) */
    #define IT_SPI_MASTER_DMA               ( SPI_DMA_PERIPH_1 )
    #define IT_SPI_MASTER_DMA_TX            ( SPI_DMA_CHANNEL_4 )
    #define IT_SPI_MASTER_DMA_RX            ( SPI_DMA_CHANNEL_5 )

    /** SPI2 slave (APB1): SCK PB10, MISO PC2, MOSI PC3 */
    #define IT_SPI_SLAVE                    ( SPI_PERIPH_2 )
    #define IT_SPI_SLAVE_SCK                ( SPI_SCK_PIN_SPI2_PB10 )
    #define IT_SPI_SLAVE_MISO               ( SPI_MISO_PIN_SPI2_PC2 )
    #define IT_SPI_SLAVE_MOSI               ( SPI_MOSI_PIN_SPI2_PC3 )

    /** SPI2 GPDMA1 channels (request selection by the module) */
    #define IT_SPI_SLAVE_DMA                ( SPI_DMA_PERIPH_1 )
    #define IT_SPI_SLAVE_DMA_TX             ( SPI_DMA_CHANNEL_6 )
    #define IT_SPI_SLAVE_DMA_RX             ( SPI_DMA_CHANNEL_7 )

#elif defined(IT_BOARD_STM32H5E4xJ) || \
      defined(IT_BOARD_STM32H5E5xJ) || \
      defined(IT_BOARD_STM32H5F4xJ) || \
      defined(IT_BOARD_STM32H5F5xJ) || \
      defined(IT_BOARD_NUCLEO_H5E5ZJ)

    /* NUCLEO-H5E5ZJ: PG11 - PB10, PG9 - PC2, PB5 (D11) - PC3.
     * PA5 is Ethernet RMII TX_EN, PB13 UCPD CC1 - SPI1 on port G / PB5, slave SCK on PB10, NSS on PG10 */

    /** SPI1 master (APB2): SCK PG11, MISO PG9, MOSI PB5, NSS PG10 */
    #define IT_SPI_MASTER                   ( SPI_PERIPH_1 )
    #define IT_SPI_MASTER_RCC               ( RCC_PERIPH_SPI1_PLL1Q )
    #define IT_SPI_MASTER_SCK               ( SPI_SCK_PIN_SPI1_PG11 )
    #define IT_SPI_MASTER_MISO              ( SPI_MISO_PIN_SPI1_PG9 )
    #define IT_SPI_MASTER_MOSI              ( SPI_MOSI_PIN_SPI1_PB5 )
    #define IT_SPI_MASTER_NSS               ( SPI_NSS_PIN_SPI1_PG10 )
    #define IT_SPI_MASTER_NSS_PORT          ( GPIOG )
    #define IT_SPI_MASTER_NSS_PIN           ( 10u )

    /** SPI1 GPDMA1 channels (request selection by the module) */
    #define IT_SPI_MASTER_DMA               ( SPI_DMA_PERIPH_1 )
    #define IT_SPI_MASTER_DMA_TX            ( SPI_DMA_CHANNEL_4 )
    #define IT_SPI_MASTER_DMA_RX            ( SPI_DMA_CHANNEL_5 )

    /** SPI2 slave (APB1): SCK PB10, MISO PC2, MOSI PC3 */
    #define IT_SPI_SLAVE                    ( SPI_PERIPH_2 )
    #define IT_SPI_SLAVE_SCK                ( SPI_SCK_PIN_SPI2_PB10 )
    #define IT_SPI_SLAVE_MISO               ( SPI_MISO_PIN_SPI2_PC2 )
    #define IT_SPI_SLAVE_MOSI               ( SPI_MOSI_PIN_SPI2_PC3 )

    /** SPI2 GPDMA1 channels (request selection by the module) */
    #define IT_SPI_SLAVE_DMA                ( SPI_DMA_PERIPH_1 )
    #define IT_SPI_SLAVE_DMA_TX             ( SPI_DMA_CHANNEL_6 )
    #define IT_SPI_SLAVE_DMA_RX             ( SPI_DMA_CHANNEL_7 )

#else
    #error "Board of Spi integration tests is not defined (INTEGRATION_TEST_BOARD)."
#endif

/** Bus frequency of polled / interrupt transfers [Hz] */
#define IT_SPI_BUS_FREQ_HZ                  ( 1000000u )

/** Bus frequency of DMA transfers [Hz] */
#define IT_SPI_FAST_FREQ_HZ                 ( 6000000u )

/** Output speed of the SPI pins - the pins are connected by jumper wires: high / very high speed
 *  edges cause crosstalk / ringing, the slave sees an extra SCK edge with CPHA = 1 when both data
 *  lines switch (NUCLEO-H503RB, LED LD2 on PA5 = SCK). Medium speed is sufficient for 6 MHz. */
#define IT_SPI_PIN_SPEED                    ( SPI_PIN_SPEED_MEDIUM )

/** Bus frequency of polled master half-duplex reception [Hz] (frame longer than Spi_Task()) -
 *  slowest SCK of SPI1: PLL1Q 160 MHz (default clock configuration) / 256 = 625 kHz */
#define IT_SPI_SLOW_FREQ_HZ                 ( 625000u )

/** Kernel clock of the slow master - kernel clocks of SPI1 - SPI3 are PLL outputs (PLL1Q, PLL2P,
 *  PLL3P), the peripheral clock (per_ck) is not provided by the module */
#define IT_SPI_SLOW_CLK_SRC                 ( SPI_CLK_SRC_SPI1_PLL1Q )

/** Size of transfer buffers (bytes) */
#define IT_SPI_BUFFER_SIZE                  ( 32u )

/** Count of frames of half-duplex reception tests */
#define IT_SPI_HALF_RX_FRAMES               ( 3u )

/** CRC-8 polynomials x^8 + x^2 + x + 1 / x^8 + x^5 + x^4 + 1 */
#define IT_SPI_CRC8_POLY                    ( 0x07u )
#define IT_SPI_CRC8_POLY_OTHER              ( 0x31u )

/** Maximal count of polling loops until the event occurs (> 100 ms) */
#define IT_SPI_WAIT_LOOPS                   ( 2000000u )

/** Busy loops longer than the transfer of several frames */
#define IT_SPI_IDLE_LOOPS                   ( 50000u )

/** Interrupt priority of the tests */
#define IT_SPI_IRQ_PRIO                     ( 5u )

/* ============================== MACROS ==================================== */

/* ========================== LOCAL VARIABLES =============================== */

/** Data handling configurations of master and slave */
static spi_DataConfig_t     itSpi_MasterData;
static spi_DataConfig_t     itSpi_SlaveData;

/** Callback counters of master and slave */
static itSpi_Events_t       itSpi_Master;
static itSpi_Events_t       itSpi_Slave;

/** Buffers (aligned for 16-bit DMA frames) */
static uint8_t              itSpi_MasterTx[ IT_SPI_BUFFER_SIZE ] __attribute__(( aligned( 4 ) ));
static uint8_t              itSpi_MasterRx[ IT_SPI_BUFFER_SIZE ] __attribute__(( aligned( 4 ) ));
static uint8_t              itSpi_SlaveTx[ IT_SPI_BUFFER_SIZE ]  __attribute__(( aligned( 4 ) ));
static uint8_t              itSpi_SlaveRx[ IT_SPI_BUFFER_SIZE ]  __attribute__(( aligned( 4 ) ));

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    for( uint32_t idx = 0u; IT_SPI_BUFFER_SIZE > idx; idx++ )
    {
        itSpi_MasterTx[ idx ] = (uint8_t)( 0x5Au + ( idx * 7u ) );
        itSpi_SlaveTx[ idx ]  = (uint8_t)( 0xC3u - ( idx * 13u ) );
        itSpi_MasterRx[ idx ] = 0u;
        itSpi_SlaveRx[ idx ]  = 0u;
    }

    itSpi_Master = (itSpi_Events_t){ 0u, 0u, SPI_XFER_ERROR_NONE };
    itSpi_Slave  = (itSpi_Events_t){ 0u, 0u, SPI_XFER_ERROR_NONE };
}


void tearDown( void )
{
    (void)Spi_Deinit( IT_SPI_MASTER );
    (void)Spi_Deinit( IT_SPI_SLAVE );
}

/* =============================== TESTS ==================================== */

/*----------------------------- Initialization -------------------------------*/

/**
 * \brief   Spi_Init() activates clock and configures the bus frequency.
 *
 * \details SPI1 clock is inactive after reset. 1 MHz required.
 *
 * \par Expected results
 * - SPI_REQUEST_OK, clock active, peripheral disabled until a transfer starts.
 * - Bus frequency is the closest lower prescaler frequency (> 1/2 of the requirement).
 */
void It_Spi_Init_ClockActivatedAndBusFreqSet( void )
{
    spi_Config_t        config      = It_Spi_Get_Config( IT_SPI_MASTER );
    rcc_FunctionState_t clockState  = RCC_FUNCTION_ACTIVE;
    spi_FlagState_t     periphState = SPI_FLAG_ACTIVE;
    spi_FreqHz_t        busFreq     = 0u;

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_PeriphState( IT_SPI_MASTER_RCC, &clockState ) );
    TEST_ASSERT_EQUAL( RCC_FUNCTION_INACTIVE, clockState );

    It_Spi_Init( &config, SPI_XFER_MODE_POLL );

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_PeriphState( IT_SPI_MASTER_RCC, &clockState ) );
    TEST_ASSERT_EQUAL( RCC_FUNCTION_ACTIVE, clockState );
    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_PeriphState( IT_SPI_MASTER, &periphState ) );
    TEST_ASSERT_EQUAL( SPI_FLAG_INACTIVE, periphState );

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_BusFreq( IT_SPI_MASTER, &busFreq ) );
    TEST_ASSERT_LESS_OR_EQUAL_UINT32( IT_SPI_BUS_FREQ_HZ, busFreq );
    TEST_ASSERT_GREATER_THAN_UINT32( IT_SPI_BUS_FREQ_HZ / 2u, busFreq );
}


/**
 * \brief   Spi_Deinit() deactivates clock of the peripheral.
 *
 * \par Expected results
 * - SPI_REQUEST_OK, clock inactive.
 */
void It_Spi_Deinit_ClockDeactivated( void )
{
    spi_Config_t        config     = It_Spi_Get_Config( IT_SPI_MASTER );
    rcc_FunctionState_t clockState = RCC_FUNCTION_ACTIVE;

    It_Spi_Init( &config, SPI_XFER_MODE_POLL );

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Deinit( IT_SPI_MASTER ) );
    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_PeriphState( IT_SPI_MASTER_RCC, &clockState ) );
    TEST_ASSERT_EQUAL( RCC_FUNCTION_INACTIVE, clockState );
}

/*--------------------------------- Polling ----------------------------------*/

/**
 * \brief   Polled full-duplex transfer exchanges data between master and slave.
 *
 * \details Both transfers are moved by Spi_Task(), 16 frames, mode 0. The slave preloads
 *          its first frames by one Spi_Task() call before the master starts.
 *
 * \par Expected results
 * - Master received slave data and vice versa, both transfers complete without error.
 */
void It_Spi_Poll_FullDuplex_DataExchanged( void )
{
    spi_Config_t master = It_Spi_Get_Config( IT_SPI_MASTER );
    spi_Config_t slave  = It_Spi_Get_Config( IT_SPI_SLAVE );

    It_Spi_RequireLoop();

    It_Spi_Init( &master, SPI_XFER_MODE_POLL );
    It_Spi_Init( &slave, SPI_XFER_MODE_POLL );

    It_Spi_Start( IT_SPI_SLAVE, itSpi_SlaveTx, itSpi_SlaveRx, 16u );
    Spi_Task();
    It_Spi_Start( IT_SPI_MASTER, itSpi_MasterTx, itSpi_MasterRx, 16u );

    It_Spi_Wait( IT_SPI_MASTER );
    It_Spi_Wait( IT_SPI_SLAVE );

    It_Spi_ExpectComplete( IT_SPI_MASTER, 1u );
    It_Spi_ExpectComplete( IT_SPI_SLAVE, 1u );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itSpi_SlaveTx, itSpi_MasterRx, 16u );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itSpi_MasterTx, itSpi_SlaveRx, 16u );
}


/**
 * \brief   Slave which does not read received frames reports overrun.
 *
 * \details Master transfers 32 frames by interrupts (more than the 16 byte receive FIFO of
 *          SPI2), polled slave simplex reception (no transmitter - no underrun) is not
 *          serviced (Spi_Task() is not called) until the master finished.
 * \note    4 frames (F4 test set, SPI without FIFO) fit into the receive FIFO, a full-duplex
 *          slave would report underrun (its transmitter has no data).
 *
 * \par Expected results
 * - Master completes, slave reports SPI_XFER_ERROR_OVERRUN with the next Spi_Task() call.
 */
void It_Spi_Poll_SlaveNotServiced_OverrunReported( void )
{
    spi_Config_t        master    = It_Spi_Get_Config( IT_SPI_MASTER );
    spi_Config_t        slave     = It_Spi_Get_Config( IT_SPI_SLAVE );
    spi_FunctionState_t xferState = SPI_FUNCTION_ACTIVE;

    It_Spi_RequireLoop();

    slave.Direction = SPI_DIRECTION_SIMPLEX_RX;

    It_Spi_Init( &master, SPI_XFER_MODE_ISR );
    It_Spi_Init( &slave, SPI_XFER_MODE_POLL );

    It_Spi_Start( IT_SPI_SLAVE, SPI_NULL_PTR, itSpi_SlaveRx, IT_SPI_BUFFER_SIZE );
    It_Spi_Start( IT_SPI_MASTER, itSpi_MasterTx, SPI_NULL_PTR, IT_SPI_BUFFER_SIZE );

    for( uint32_t loopCnt = 0u;
         ( IT_SPI_WAIT_LOOPS > loopCnt ) &&
         ( SPI_FUNCTION_INACTIVE != xferState );
         loopCnt++ )
    {
        (void)Spi_Get_XferState( IT_SPI_MASTER, &xferState );
    }

    It_Spi_ExpectComplete( IT_SPI_MASTER, 1u );

    Spi_Task();

    TEST_ASSERT_EQUAL_UINT32( 1u, itSpi_Slave.ErrorCnt );
    TEST_ASSERT_EQUAL( SPI_XFER_ERROR_OVERRUN, itSpi_Slave.LastError );
}


/**
 * \brief   Polled master half-duplex reception clocks exactly the requested frames.
 *
 * \details Master half-duplex reception of 3 frames (slow clock, Spi_Task() loop), slave
 *          simplex reception counts the clocked frames: request of 3 frames completes, request
 *          of 4 frames stays running.
 *
 * \par Expected results
 * - Master completes both transfers without error, slave completes the 3 frame request and
 *   its 4 frame request is still running afterwards.
 */
void It_Spi_Poll_MasterHalfDuplexRx_ExactFrameCount( void )
{
    spi_Config_t        master    = It_Spi_Get_Config( IT_SPI_MASTER );
    spi_Config_t        slave     = It_Spi_Get_Config( IT_SPI_SLAVE );
    spi_FunctionState_t xferState = SPI_FUNCTION_INACTIVE;

    It_Spi_RequireLoop();

    master.Direction = SPI_DIRECTION_HALF_DUPLEX;
    master.ClkSrc    = IT_SPI_SLOW_CLK_SRC;
    master.BusFreq   = IT_SPI_SLOW_FREQ_HZ;
    slave.Direction  = SPI_DIRECTION_SIMPLEX_RX;

    It_Spi_Init( &master, SPI_XFER_MODE_POLL );
    It_Spi_Init( &slave, SPI_XFER_MODE_DMA );

    It_Spi_Start( IT_SPI_SLAVE, SPI_NULL_PTR, itSpi_SlaveRx, IT_SPI_HALF_RX_FRAMES );
    It_Spi_Start( IT_SPI_MASTER, SPI_NULL_PTR, itSpi_MasterRx, IT_SPI_HALF_RX_FRAMES );
    It_Spi_Wait( IT_SPI_MASTER );
    It_Spi_Wait( IT_SPI_SLAVE );

    It_Spi_ExpectComplete( IT_SPI_MASTER, 1u );
    It_Spi_ExpectComplete( IT_SPI_SLAVE, 1u );

    It_Spi_Start( IT_SPI_SLAVE, SPI_NULL_PTR, itSpi_SlaveRx, IT_SPI_HALF_RX_FRAMES + 1u );
    It_Spi_Start( IT_SPI_MASTER, SPI_NULL_PTR, itSpi_MasterRx, IT_SPI_HALF_RX_FRAMES );
    It_Spi_Wait( IT_SPI_MASTER );
    It_Spi_Delay( IT_SPI_IDLE_LOOPS );

    It_Spi_ExpectComplete( IT_SPI_MASTER, 2u );
    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_XferState( IT_SPI_SLAVE, &xferState ) );
    TEST_ASSERT_EQUAL_MESSAGE( SPI_FUNCTION_ACTIVE, xferState, "Master clocked more frames" );
    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Set_XferStop( IT_SPI_SLAVE ) );
}

/*-------------------------------- Interrupts --------------------------------*/

/**
 * \brief   Interrupt driven full-duplex transfer of 16-bit frames, LSB first, mode 1.
 *
 * \par Expected results
 * - 8 frames exchanged in both directions, both transfers complete without error.
 */
void It_Spi_Isr_FullDuplex16BitLsbFirst_DataExchanged( void )
{
    spi_Config_t master = It_Spi_Get_Config( IT_SPI_MASTER );
    spi_Config_t slave  = It_Spi_Get_Config( IT_SPI_SLAVE );

    It_Spi_RequireLoop();

    master.DataSize  = SPI_DATA_SIZE_16BIT;
    master.BitOrder  = SPI_BIT_ORDER_LSB_FIRST;
    master.ClockMode = SPI_CLOCK_MODE_1;
    slave.DataSize   = SPI_DATA_SIZE_16BIT;
    slave.BitOrder   = SPI_BIT_ORDER_LSB_FIRST;
    slave.ClockMode  = SPI_CLOCK_MODE_1;

    It_Spi_Init( &master, SPI_XFER_MODE_ISR );
    It_Spi_Init( &slave, SPI_XFER_MODE_ISR );

    It_Spi_Start( IT_SPI_SLAVE, itSpi_SlaveTx, itSpi_SlaveRx, 8u );
    It_Spi_Start( IT_SPI_MASTER, itSpi_MasterTx, itSpi_MasterRx, 8u );
    It_Spi_Wait( IT_SPI_MASTER );
    It_Spi_Wait( IT_SPI_SLAVE );

    It_Spi_ExpectComplete( IT_SPI_MASTER, 1u );
    It_Spi_ExpectComplete( IT_SPI_SLAVE, 1u );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itSpi_SlaveTx, itSpi_MasterRx, 16u );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itSpi_MasterTx, itSpi_SlaveRx, 16u );
}


/**
 * \brief   Master simplex transmission (bidirectional output) to slave simplex reception
 *          (receive only) and master simplex reception from slave simplex transmission.
 *
 * \par Expected results
 * - Slave received master data, master received slave data, all transfers complete.
 */
void It_Spi_Isr_Simplex_DataTransferred( void )
{
    spi_Config_t master = It_Spi_Get_Config( IT_SPI_MASTER );
    spi_Config_t slave  = It_Spi_Get_Config( IT_SPI_SLAVE );

    It_Spi_RequireLoop();

    master.Direction = SPI_DIRECTION_SIMPLEX_TX;
    slave.Direction  = SPI_DIRECTION_SIMPLEX_RX;

    It_Spi_Init( &master, SPI_XFER_MODE_ISR );
    It_Spi_Init( &slave, SPI_XFER_MODE_DMA );

    It_Spi_Start( IT_SPI_SLAVE, SPI_NULL_PTR, itSpi_SlaveRx, 12u );
    It_Spi_Start( IT_SPI_MASTER, itSpi_MasterTx, SPI_NULL_PTR, 12u );
    It_Spi_Wait( IT_SPI_MASTER );
    It_Spi_Wait( IT_SPI_SLAVE );

    TEST_ASSERT_EQUAL_HEX8_ARRAY( itSpi_MasterTx, itSpi_SlaveRx, 12u );

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Set_Direction( IT_SPI_MASTER, SPI_DIRECTION_SIMPLEX_RX ) );
    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Set_Direction( IT_SPI_SLAVE, SPI_DIRECTION_SIMPLEX_TX ) );

    It_Spi_Start( IT_SPI_SLAVE, itSpi_SlaveTx, SPI_NULL_PTR, 12u );
    It_Spi_Start( IT_SPI_MASTER, SPI_NULL_PTR, itSpi_MasterRx, 12u );
    It_Spi_Wait( IT_SPI_MASTER );
    It_Spi_Wait( IT_SPI_SLAVE );

    TEST_ASSERT_EQUAL_HEX8_ARRAY( itSpi_SlaveTx, itSpi_MasterRx, 12u );
    It_Spi_ExpectComplete( IT_SPI_MASTER, 2u );
    It_Spi_ExpectComplete( IT_SPI_SLAVE, 2u );
}


/**
 * \brief   Master half-duplex transmission is received by slave simplex reception.
 *
 * \par Expected results
 * - Slave received master data, both transfers complete.
 */
void It_Spi_Isr_MasterHalfDuplexTx_SlaveReceives( void )
{
    spi_Config_t master = It_Spi_Get_Config( IT_SPI_MASTER );
    spi_Config_t slave  = It_Spi_Get_Config( IT_SPI_SLAVE );

    It_Spi_RequireLoop();

    master.Direction = SPI_DIRECTION_HALF_DUPLEX;
    slave.Direction  = SPI_DIRECTION_SIMPLEX_RX;

    It_Spi_Init( &master, SPI_XFER_MODE_ISR );
    It_Spi_Init( &slave, SPI_XFER_MODE_DMA );

    It_Spi_Start( IT_SPI_SLAVE, SPI_NULL_PTR, itSpi_SlaveRx, 10u );
    It_Spi_Start( IT_SPI_MASTER, itSpi_MasterTx, SPI_NULL_PTR, 10u );
    It_Spi_Wait( IT_SPI_MASTER );
    It_Spi_Wait( IT_SPI_SLAVE );

    It_Spi_ExpectComplete( IT_SPI_MASTER, 1u );
    It_Spi_ExpectComplete( IT_SPI_SLAVE, 1u );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itSpi_MasterTx, itSpi_SlaveRx, 10u );
}


/**
 * \brief   Interrupt driven master half-duplex reception clocks exactly the requested frames.
 *
 * \details Master half-duplex reception of 1 and 3 frames, slave simplex reception counts the
 *          clocked frames (request one frame longer stays running).
 *
 * \par Expected results
 * - Master completes without error, slave requests of the same size complete, longer slave
 *   request is still running.
 */
void It_Spi_Isr_MasterHalfDuplexRx_ExactFrameCount( void )
{
    spi_Config_t        master    = It_Spi_Get_Config( IT_SPI_MASTER );
    spi_Config_t        slave     = It_Spi_Get_Config( IT_SPI_SLAVE );
    spi_FunctionState_t xferState = SPI_FUNCTION_INACTIVE;

    It_Spi_RequireLoop();

    master.Direction = SPI_DIRECTION_HALF_DUPLEX;
    slave.Direction  = SPI_DIRECTION_SIMPLEX_RX;

    It_Spi_Init( &master, SPI_XFER_MODE_ISR );
    It_Spi_Init( &slave, SPI_XFER_MODE_DMA );

    for( uint16_t frameCnt = 1u; IT_SPI_HALF_RX_FRAMES >= frameCnt; frameCnt += 2u )
    {
        It_Spi_Start( IT_SPI_SLAVE, SPI_NULL_PTR, itSpi_SlaveRx, frameCnt );
        It_Spi_Start( IT_SPI_MASTER, SPI_NULL_PTR, itSpi_MasterRx, frameCnt );
        It_Spi_Wait( IT_SPI_MASTER );
        It_Spi_Wait( IT_SPI_SLAVE );

        It_Spi_Start( IT_SPI_SLAVE, SPI_NULL_PTR, itSpi_SlaveRx, (uint16_t)( frameCnt + 1u ) );
        It_Spi_Start( IT_SPI_MASTER, SPI_NULL_PTR, itSpi_MasterRx, frameCnt );
        It_Spi_Wait( IT_SPI_MASTER );
        It_Spi_Delay( IT_SPI_IDLE_LOOPS );

        TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_XferState( IT_SPI_SLAVE, &xferState ) );
        TEST_ASSERT_EQUAL_MESSAGE( SPI_FUNCTION_ACTIVE, xferState, "Master clocked more frames" );
        TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Set_XferStop( IT_SPI_SLAVE ) );
    }

    It_Spi_ExpectComplete( IT_SPI_MASTER, 4u );
    It_Spi_ExpectComplete( IT_SPI_SLAVE, 2u );
}


/**
 * \brief   Slave transfer without master is aborted by Spi_Set_XferStop().
 *
 * \details Master is not initialized - no clock is received, the slave transfer keeps running.
 *
 * \par Expected results
 * - Transfer state stays active, Spi_Set_XferStop() ends it without callback and disables
 *   the peripheral.
 */
void It_Spi_Isr_SlaveWithoutMaster_StoppedByApplication( void )
{
    spi_Config_t        slave       = It_Spi_Get_Config( IT_SPI_SLAVE );
    spi_FunctionState_t xferState   = SPI_FUNCTION_INACTIVE;
    spi_FlagState_t     periphState = SPI_FLAG_ACTIVE;

    It_Spi_Init( &slave, SPI_XFER_MODE_ISR );

    It_Spi_Start( IT_SPI_SLAVE, itSpi_SlaveTx, itSpi_SlaveRx, 4u );
    It_Spi_Delay( IT_SPI_IDLE_LOOPS );

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_XferState( IT_SPI_SLAVE, &xferState ) );
    TEST_ASSERT_EQUAL( SPI_FUNCTION_ACTIVE, xferState );

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Set_XferStop( IT_SPI_SLAVE ) );

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_XferState( IT_SPI_SLAVE, &xferState ) );
    TEST_ASSERT_EQUAL( SPI_FUNCTION_INACTIVE, xferState );
    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_PeriphState( IT_SPI_SLAVE, &periphState ) );
    TEST_ASSERT_EQUAL( SPI_FLAG_INACTIVE, periphState );
    TEST_ASSERT_EQUAL_UINT32( 0u, itSpi_Slave.CompleteCnt + itSpi_Slave.ErrorCnt );
}

/*----------------------------------- DMA ------------------------------------*/

/**
 * \brief   DMA full-duplex transfer at higher bus frequency.
 *
 * \details 32 frames, both master and slave by DMA, twice (channels are re-armed).
 *
 * \par Expected results
 * - Data exchanged in both directions, all transfers complete without error.
 */
void It_Spi_Dma_FullDuplex_DataExchanged( void )
{
    spi_Config_t master = It_Spi_Get_Config( IT_SPI_MASTER );
    spi_Config_t slave  = It_Spi_Get_Config( IT_SPI_SLAVE );

    It_Spi_RequireLoop();

    master.BusFreq = IT_SPI_FAST_FREQ_HZ;

    It_Spi_Init( &master, SPI_XFER_MODE_DMA );
    It_Spi_Init( &slave, SPI_XFER_MODE_DMA );

    for( uint32_t xferIdx = 0u; 2u > xferIdx; xferIdx++ )
    {
        It_Spi_Start( IT_SPI_SLAVE, itSpi_SlaveTx, itSpi_SlaveRx, IT_SPI_BUFFER_SIZE );
        It_Spi_Start( IT_SPI_MASTER, itSpi_MasterTx, itSpi_MasterRx, IT_SPI_BUFFER_SIZE );
        It_Spi_Wait( IT_SPI_MASTER );
        It_Spi_Wait( IT_SPI_SLAVE );

        TEST_ASSERT_EQUAL_HEX8_ARRAY( itSpi_SlaveTx, itSpi_MasterRx, IT_SPI_BUFFER_SIZE );
        TEST_ASSERT_EQUAL_HEX8_ARRAY( itSpi_MasterTx, itSpi_SlaveRx, IT_SPI_BUFFER_SIZE );

        for( uint32_t idx = 0u; IT_SPI_BUFFER_SIZE > idx; idx++ )
        {
            itSpi_MasterTx[ idx ] = (uint8_t)~itSpi_MasterTx[ idx ];
            itSpi_SlaveTx[ idx ]  = (uint8_t)~itSpi_SlaveTx[ idx ];
            itSpi_MasterRx[ idx ] = 0u;
            itSpi_SlaveRx[ idx ]  = 0u;
        }
    }

    It_Spi_ExpectComplete( IT_SPI_MASTER, 2u );
    It_Spi_ExpectComplete( IT_SPI_SLAVE, 2u );
}


/**
 * \brief   Hardware CRC is transmitted after the data and checked by the receiver.
 *
 * \details CRC-8 on both sides, master and slave by DMA (CRC phase by hardware), 8 frames.
 *          Second exchange with different polynomial of the slave. CRC phase of polled /
 *          interrupt transfers is verified by unit tests - the CRC frame follows the last data
 *          frame without gap, end of transfer of one peripheral (CRC frame busy-wait) would
 *          block the other one on the same CPU.
 *
 * \par Expected results
 * - Same polynomial: both transfers complete, data exchanged, transmit CRC of each side equals
 *   receive CRC of the other side.
 * - Different polynomial: both sides report SPI_XFER_ERROR_CRC.
 */
void It_Spi_Dma_Crc_CheckedByReceiver( void )
{
    spi_Config_t    master    = It_Spi_Get_Config( IT_SPI_MASTER );
    spi_Config_t    slave     = It_Spi_Get_Config( IT_SPI_SLAVE );
    spi_CrcConfig_t crcConfig = { .State = SPI_FUNCTION_ACTIVE, .Size = SPI_DATA_SIZE_8BIT, .Polynomial = IT_SPI_CRC8_POLY, .InitValue = SPI_CRC_INIT_ALL_ZERO };
    spi_CrcValue_t  masterTx  = 0u;
    spi_CrcValue_t  masterRx  = 0u;
    spi_CrcValue_t  slaveTx   = 0u;
    spi_CrcValue_t  slaveRx   = 0u;

    It_Spi_RequireLoop();

    It_Spi_Init( &master, SPI_XFER_MODE_DMA );
    It_Spi_Init( &slave, SPI_XFER_MODE_DMA );
    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Set_CrcConfig( IT_SPI_MASTER, &crcConfig ) );
    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Set_CrcConfig( IT_SPI_SLAVE, &crcConfig ) );

    It_Spi_Start( IT_SPI_SLAVE, itSpi_SlaveTx, itSpi_SlaveRx, 8u );
    It_Spi_Start( IT_SPI_MASTER, itSpi_MasterTx, itSpi_MasterRx, 8u );
    It_Spi_Wait( IT_SPI_MASTER );
    It_Spi_Wait( IT_SPI_SLAVE );

    It_Spi_ExpectComplete( IT_SPI_MASTER, 1u );
    It_Spi_ExpectComplete( IT_SPI_SLAVE, 1u );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itSpi_SlaveTx, itSpi_MasterRx, 8u );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itSpi_MasterTx, itSpi_SlaveRx, 8u );

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_CrcValue( IT_SPI_MASTER, &masterTx, &masterRx ) );
    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_CrcValue( IT_SPI_SLAVE, &slaveTx, &slaveRx ) );
    TEST_ASSERT_EQUAL_HEX32( masterTx, slaveRx );
    TEST_ASSERT_EQUAL_HEX32( slaveTx, masterRx );

    crcConfig.Polynomial = IT_SPI_CRC8_POLY_OTHER;
    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Set_CrcConfig( IT_SPI_SLAVE, &crcConfig ) );

    It_Spi_Start( IT_SPI_SLAVE, itSpi_SlaveTx, itSpi_SlaveRx, 8u );
    It_Spi_Start( IT_SPI_MASTER, itSpi_MasterTx, itSpi_MasterRx, 8u );
    It_Spi_Wait( IT_SPI_MASTER );
    It_Spi_Wait( IT_SPI_SLAVE );

    TEST_ASSERT_EQUAL_UINT32( 1u, itSpi_Master.ErrorCnt );
    TEST_ASSERT_EQUAL( SPI_XFER_ERROR_CRC, itSpi_Master.LastError );
    TEST_ASSERT_EQUAL_UINT32( 1u, itSpi_Slave.ErrorCnt );
    TEST_ASSERT_EQUAL( SPI_XFER_ERROR_CRC, itSpi_Slave.LastError );
}


/**
 * \brief   Slave half-duplex transmission (DMA) is received by master full-duplex reception.
 *
 * \details Master transfers continuously by DMA (no gap between frames), slave 16-bit frames.
 *
 * \par Expected results
 * - Master received slave data, both transfers complete.
 */
void It_Spi_Dma_SlaveHalfDuplexTx16Bit_MasterReceives( void )
{
    spi_Config_t master = It_Spi_Get_Config( IT_SPI_MASTER );
    spi_Config_t slave  = It_Spi_Get_Config( IT_SPI_SLAVE );

    It_Spi_RequireLoop();

    master.DataSize = SPI_DATA_SIZE_16BIT;
    slave.DataSize  = SPI_DATA_SIZE_16BIT;
    slave.Direction = SPI_DIRECTION_HALF_DUPLEX;

    It_Spi_Init( &master, SPI_XFER_MODE_DMA );
    It_Spi_Init( &slave, SPI_XFER_MODE_DMA );

    It_Spi_Start( IT_SPI_SLAVE, itSpi_SlaveTx, SPI_NULL_PTR, 8u );
    It_Spi_Start( IT_SPI_MASTER, itSpi_MasterTx, itSpi_MasterRx, 8u );
    It_Spi_Wait( IT_SPI_MASTER );
    It_Spi_Wait( IT_SPI_SLAVE );

    It_Spi_ExpectComplete( IT_SPI_MASTER, 1u );
    It_Spi_ExpectComplete( IT_SPI_SLAVE, 1u );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itSpi_SlaveTx, itSpi_MasterRx, 16u );
}


/**
 * \brief   DMA master half-duplex reception clocks exactly the requested frames.
 *
 * \details 3 frames (DMA 2 frames + last frame by interrupt) and 1 frame (interrupt only),
 *          slave simplex reception by DMA counts the frames.
 *
 * \par Expected results
 * - Master completes without error, slave requests of the same size complete, longer slave
 *   request is still running.
 */
void It_Spi_Dma_MasterHalfDuplexRx_ExactFrameCount( void )
{
    spi_Config_t        master    = It_Spi_Get_Config( IT_SPI_MASTER );
    spi_Config_t        slave     = It_Spi_Get_Config( IT_SPI_SLAVE );
    spi_FunctionState_t xferState = SPI_FUNCTION_INACTIVE;

    It_Spi_RequireLoop();

    master.Direction = SPI_DIRECTION_HALF_DUPLEX;
    slave.Direction  = SPI_DIRECTION_SIMPLEX_RX;

    It_Spi_Init( &master, SPI_XFER_MODE_DMA );
    It_Spi_Init( &slave, SPI_XFER_MODE_DMA );

    for( uint16_t frameCnt = 1u; IT_SPI_HALF_RX_FRAMES >= frameCnt; frameCnt += 2u )
    {
        It_Spi_Start( IT_SPI_SLAVE, SPI_NULL_PTR, itSpi_SlaveRx, frameCnt );
        It_Spi_Start( IT_SPI_MASTER, SPI_NULL_PTR, itSpi_MasterRx, frameCnt );
        It_Spi_Wait( IT_SPI_MASTER );
        It_Spi_Wait( IT_SPI_SLAVE );

        It_Spi_Start( IT_SPI_SLAVE, SPI_NULL_PTR, itSpi_SlaveRx, (uint16_t)( frameCnt + 1u ) );
        It_Spi_Start( IT_SPI_MASTER, SPI_NULL_PTR, itSpi_MasterRx, frameCnt );
        It_Spi_Wait( IT_SPI_MASTER );
        It_Spi_Delay( IT_SPI_IDLE_LOOPS );

        TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_XferState( IT_SPI_SLAVE, &xferState ) );
        TEST_ASSERT_EQUAL_MESSAGE( SPI_FUNCTION_ACTIVE, xferState, "Master clocked more frames" );
        TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Set_XferStop( IT_SPI_SLAVE ) );
    }

    It_Spi_ExpectComplete( IT_SPI_MASTER, 4u );
    It_Spi_ExpectComplete( IT_SPI_SLAVE, 2u );
}


/**
 * \brief   Hardware NSS of the master is active (low) during the transfer only.
 *
 * \details Master with hardware NSS output (PA4, pull-up), 32 frames by DMA.
 *
 * \par Expected results
 * - NSS high before the transfer, low while the transfer is running, high afterwards.
 * - Data received by the slave.
 */
void It_Spi_Dma_HardNss_ActiveDuringTransfer( void )
{
    spi_Config_t        master    = It_Spi_Get_Config( IT_SPI_MASTER );
    spi_Config_t        slave     = It_Spi_Get_Config( IT_SPI_SLAVE );
    spi_FunctionState_t xferState = SPI_FUNCTION_ACTIVE;
    uint32_t            nssLow    = 0u;

    It_Spi_RequireLoop();

    master.NssConfig.Mode = SPI_NSS_MODE_HARD;
    master.NssPin         = IT_SPI_MASTER_NSS;

    It_Spi_Init( &master, SPI_XFER_MODE_DMA );
    It_Spi_Init( &slave, SPI_XFER_MODE_DMA );
    It_Spi_Delay( IT_SPI_IDLE_LOOPS );

    TEST_ASSERT_BIT_HIGH_MESSAGE( IT_SPI_MASTER_NSS_PIN, IT_SPI_MASTER_NSS_PORT->IDR, "NSS active before transfer" );

    It_Spi_Start( IT_SPI_SLAVE, SPI_NULL_PTR, itSpi_SlaveRx, IT_SPI_BUFFER_SIZE );
    It_Spi_Start( IT_SPI_MASTER, itSpi_MasterTx, SPI_NULL_PTR, IT_SPI_BUFFER_SIZE );

    for( uint32_t loopCnt = 0u;
         ( IT_SPI_WAIT_LOOPS > loopCnt ) &&
         ( SPI_FUNCTION_INACTIVE != xferState );
         loopCnt++ )
    {
        if( 0u == ( IT_SPI_MASTER_NSS_PORT->IDR & ( 1u << IT_SPI_MASTER_NSS_PIN ) ) )
        {
            nssLow++;
        }
        else
        {
            /* No action required */
        }

        (void)Spi_Get_XferState( IT_SPI_MASTER, &xferState );
    }

    It_Spi_Wait( IT_SPI_SLAVE );
    It_Spi_Delay( IT_SPI_IDLE_LOOPS );

    TEST_ASSERT_GREATER_THAN_UINT32_MESSAGE( 0u, nssLow, "NSS not active during transfer" );
    TEST_ASSERT_BIT_HIGH_MESSAGE( IT_SPI_MASTER_NSS_PIN, IT_SPI_MASTER_NSS_PORT->IDR, "NSS active after transfer" );
    It_Spi_ExpectComplete( IT_SPI_MASTER, 1u );
    It_Spi_ExpectComplete( IT_SPI_SLAVE, 1u );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itSpi_MasterTx, itSpi_SlaveRx, IT_SPI_BUFFER_SIZE );
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief Returns configuration of the master (SPI1) or the slave (SPI2) with pins of the board
 *        (default configuration: 1 MHz, mode 0, 8-bit, MSB first, full-duplex, software NSS,
 *        medium output speed of the pins).
 *
 * \param periphId [in]: IT_SPI_MASTER or IT_SPI_SLAVE
 * \return Peripheral configuration
 */
static spi_Config_t It_Spi_Get_Config( spi_PeriphId_t periphId )
{
    spi_Config_t config;

    (void)Spi_Get_DefaultConfig( &config );

    config.PeriphId = periphId;
    config.ClkSrc   = (spi_ClkSrc_t)SPI_CLK_SRC_ENCODE( periphId, SPI_CLK_SRC_ID_PLL1Q ); /* Kernel clock of the peripheral itself */
    config.BusFreq  = IT_SPI_BUS_FREQ_HZ;
    config.PinSpeed = IT_SPI_PIN_SPEED;

    if( IT_SPI_MASTER == periphId )
    {
        config.Mode    = SPI_MODE_MASTER;
        config.SckPin  = IT_SPI_MASTER_SCK;
        config.MisoPin = IT_SPI_MASTER_MISO;
        config.MosiPin = IT_SPI_MASTER_MOSI;
    }
    else
    {
        config.Mode    = SPI_MODE_SLAVE;
        config.SckPin  = IT_SPI_SLAVE_SCK;
        config.MisoPin = IT_SPI_SLAVE_MISO;
        config.MosiPin = IT_SPI_SLAVE_MOSI;
    }

    return ( config );
}


/**
 * \brief Initializes the peripheral of the configuration with data handling of the transfer
 *        mode (GPDMA channels of the board, callbacks of the master / slave).
 *
 * \param config   [in]: Configuration prepared by \ref It_Spi_Get_Config
 * \param xferMode [in]: Data transfer mode
 */
static void It_Spi_Init( spi_Config_t * const config, spi_XferMode_t xferMode )
{
    spi_DataConfig_t * dataConfig = &itSpi_SlaveData;

    if( IT_SPI_MASTER == config->PeriphId )
    {
        dataConfig = &itSpi_MasterData;
    }
    else
    {
        dataConfig = &itSpi_SlaveData;
    }

    dataConfig->XferMode      = xferMode;
    dataConfig->IrqPriority   = IT_SPI_IRQ_PRIO;
    dataConfig->TxDmaPriority = SPI_DMA_PRIORITY_MEDIUM;
    dataConfig->RxDmaPriority = SPI_DMA_PRIORITY_HIGH;

    if( IT_SPI_MASTER == config->PeriphId )
    {
        dataConfig->TxDmaPeriphId        = IT_SPI_MASTER_DMA;
        dataConfig->TxDmaChannelId       = IT_SPI_MASTER_DMA_TX;
        dataConfig->RxDmaPeriphId        = IT_SPI_MASTER_DMA;
        dataConfig->RxDmaChannelId       = IT_SPI_MASTER_DMA_RX;
        dataConfig->XferCompleteCallback = It_Spi_MasterComplete;
        dataConfig->ErrorCallback        = It_Spi_MasterError;
    }
    else
    {
        dataConfig->TxDmaPeriphId        = IT_SPI_SLAVE_DMA;
        dataConfig->TxDmaChannelId       = IT_SPI_SLAVE_DMA_TX;
        dataConfig->RxDmaPeriphId        = IT_SPI_SLAVE_DMA;
        dataConfig->RxDmaChannelId       = IT_SPI_SLAVE_DMA_RX;
        dataConfig->XferCompleteCallback = It_Spi_SlaveComplete;
        dataConfig->ErrorCallback        = It_Spi_SlaveError;
    }

    config->DataConfig = dataConfig;

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Init( config ) );
}


/**
 * \brief Starts transfer of the request.
 *
 * \param periphId [in]: Peripheral
 * \param txData   [in]: Transmitted data or SPI_NULL_PTR
 * \param rxData  [out]: Received data or SPI_NULL_PTR
 * \param xferSize [in]: Count of frames
 */
static void It_Spi_Start( spi_PeriphId_t periphId, const uint8_t * const txData, uint8_t * const rxData, uint16_t xferSize )
{
    const spi_XferRequest_t request = { .TxData = txData, .RxData = rxData, .XferSize = xferSize };

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Set_XferStart( periphId, &request ) );
}


/**
 * \brief Waits for the end of the running transfer of the peripheral (Spi_Task() moves polled
 *        transfers of both peripherals).
 *
 * \param periphId [in]: Peripheral
 */
static void It_Spi_Wait( spi_PeriphId_t periphId )
{
    spi_FunctionState_t xferState = SPI_FUNCTION_ACTIVE;

    for( uint32_t loopCnt = 0u;
         ( IT_SPI_WAIT_LOOPS > loopCnt ) &&
         ( SPI_FUNCTION_INACTIVE != xferState );
         loopCnt++ )
    {
        Spi_Task();

        (void)Spi_Get_XferState( periphId, &xferState );
    }

    const char * message = "Slave transfer not finished";

    if( IT_SPI_MASTER == periphId )
    {
        message = "Master transfer not finished";
    }
    else
    {
        message = "Slave transfer not finished";
    }

    UNITY_TEST_ASSERT_EQUAL_INT( SPI_FUNCTION_INACTIVE, xferState, __LINE__, message );
}


/**
 * \brief Checks that the transfers of the peripheral completed without error.
 *
 * \param periphId    [in]: Peripheral
 * \param completeCnt [in]: Expected count of complete callbacks
 */
static void It_Spi_ExpectComplete( spi_PeriphId_t periphId, uint32_t completeCnt )
{
    const itSpi_Events_t * events = &itSpi_Slave;
    const char *           name   = "Slave";

    if( IT_SPI_MASTER == periphId )
    {
        events = &itSpi_Master;
        name   = "Master";
    }
    else
    {
        events = &itSpi_Slave;
        name   = "Slave";
    }

    UNITY_TEST_ASSERT_EQUAL_INT( SPI_XFER_ERROR_NONE, events->LastError, __LINE__, name );
    UNITY_TEST_ASSERT_EQUAL_UINT32( 0u, events->ErrorCnt, __LINE__, name );
    UNITY_TEST_ASSERT_EQUAL_UINT32( completeCnt, events->CompleteCnt, __LINE__, name );
}


/**
 * \brief Busy-wait.
 *
 * \param loopCnt [in]: Count of loops
 */
static void It_Spi_Delay( uint32_t loopCnt )
{
    for( volatile uint32_t loopIdx = 0u; loopCnt > loopIdx; loopIdx++ )
    {
        /* Waiting */
    }
}


/**
 * \brief   Ignores the test on a board whose SPI1 is not wired to SPI2.
 *
 * \details Fixture of the board (EmBi_Platform, IntegrationTesting README "Board fixtures"):
 *          feature SPI1_SPI2_LOOP. A board without a fixture (IT_FIXTURE not defined) is
 *          expected to have the wiring.
 */
static void It_Spi_RequireLoop( void )
{
#if defined(IT_FEATURE_SPI1_SPI2_LOOP) || \
    !defined(IT_FIXTURE)
    /* SPI1 and SPI2 are wired together */
#else
    TEST_IGNORE_MESSAGE( "Board without the fixture SPI1_SPI2_LOOP (SPI1 wired to SPI2)" );
#endif
}


/** Master transfer complete callback */
static void It_Spi_MasterComplete( void )
{
    itSpi_Master.CompleteCnt++;
}


/** Master error callback */
static void It_Spi_MasterError( spi_XferErrorId_t errorId )
{
    itSpi_Master.ErrorCnt++;
    itSpi_Master.LastError = errorId;
}


/** Slave transfer complete callback */
static void It_Spi_SlaveComplete( void )
{
    itSpi_Slave.CompleteCnt++;
}


/** Slave error callback */
static void It_Spi_SlaveError( spi_XferErrorId_t errorId )
{
    itSpi_Slave.ErrorCnt++;
    itSpi_Slave.LastError = errorId;
}

