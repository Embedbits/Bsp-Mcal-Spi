/**
 * \author Mr.Nobody
 * \file ItTest_Spi.c
 * \ingroup Spi
 * \brief Integration tests of Serial Peripheral Interface (SPI) module on target.
 *
 * Spi module runs on the MCU together with real RCC, NVIC, GPIO and DMA modules
 * and hardware. Tests verify behavior which cannot be verified by unit tests
 * (emulated registers): clock activation, real SCK frequency, data transfers by
 * polling, interrupts and DMA (FIFO, DMAMUX), frames of 5 - 16 bits, end of
 * transfer detection, CRC calculation and check (8 / 16 bits), NSS output / pulse
 * and the stop of master half-duplex reception.
 *
 * No external wiring: the master receives the level of its data line, set by the
 * pull-up / pull-down of the GPIO (all ones / all zeros frames). The CRC check
 * passes with zero frames (CRC of zeros is zero) and fails with all ones frames
 * (CRC of the frames differs from the all ones CRC frame), the transmit CRC is
 * compared with a software CRC.
 *
 * Used resources (pins see the pin configuration below):
 * - SPI1 master: SCK PA5 (LED of the NUCLEO-C0 boards, it blinks with the clock),
 *   MISO PA6, MOSI PA7, NSS PA4 - present on every STM32C0 line
 * - SPI2 master: SCK PB13, MISO PB14, MOSI PB15 (STM32C051 / C071 / C091 / C092 only)
 * - DMA1 channels 1 / 2 (SPI1) and 3 / 4 (SPI2), requests routed by DMAMUX
 * - SysTick (1 ms interrupt of the RCC module, Cortex-M0+ has no DWT cycle counter) -
 *   reference time base of the SCK frequency check
 *
 * \note The tests are only compiled and linked for STM32C0 (no STM32C0 board in the
 *       inventory), they were never run on hardware.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Spi_Port.h"                       /* Module under test              */
#include "Rcc_Port.h"                       /* SPI clock state, SysTick       */
#include "Nvic_Port.h"                      /* SysTick handler                */
#include "Gpio_Port.h"                      /* Line pull, NSS pin level       */
/* ============================= TYPEDEFS =================================== */

/** \brief Counters of callbacks */
typedef struct
{
    volatile uint32_t          CompleteCnt; /**< Count of transfer complete callbacks */
    volatile uint32_t          ErrorCnt;    /**< Count of error callbacks             */
    volatile spi_XferErrorId_t LastError;   /**< Error of the last error callback     */
}   itSpi_Events_t;

/** \brief Reference time [ms] */
typedef uint32_t it_SpiTime_ms_t;

/* ======================= FORWARD DECLARATIONS ============================= */

static spi_Config_t     ItSpi_Get_Config        ( void );
static void             ItSpi_Init              ( spi_Config_t * const config, spi_XferMode_t xferMode );
static void             ItSpi_Start             ( spi_PeriphId_t periphId,
                                                  const spi_Data_t * const txData,
                                                  spi_Data_t * const rxData,
                                                  spi_DataCnt_t xferSize );
static void             ItSpi_Wait              ( spi_PeriphId_t periphId );
static void             ItSpi_ExpectComplete    ( uint32_t completeCnt );
static void             ItSpi_Check_Received    ( uint32_t frameCnt,
                                                  uint32_t frameBytes,
                                                  uint32_t frameMask,
                                                  uint32_t lineFrame );
static void             ItSpi_Set_LinePull      ( gpio_PortId_t portId,
                                                  gpio_PinId_t pinId,
                                                  gpio_PinPullCfg_t pullCfg );
static void             ItSpi_Check_Crc         ( const spi_CrcConfig_t * const crcConfig, uint32_t crcBits );
static spi_CrcValue_t   ItSpi_Get_SwCrc         ( const spi_Data_t * const data,
                                                  uint32_t byteCnt,
                                                  spi_CrcPoly_t polynomial,
                                                  uint32_t crcBits );
static void             ItSpi_Check_NssLevels   ( uint32_t * const lowCnt, uint32_t * const pulseCnt );
static void             ItSpi_Init_RefTime      ( void );
static void             ItSpi_SysTickHandler    ( void );
static void             ItSpi_Delay             ( uint32_t loopCnt );
static void             ItSpi_XferComplete      ( void );
static void             ItSpi_XferError         ( spi_XferErrorId_t errorId );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** SPI1 master: SCK PA5, MISO PA6, MOSI PA7, NSS PA4 (AF0, every STM32C0 line) */
#define IT_SPI_BUS                          ( SPI_PERIPH_1 )
#define IT_SPI_RCC                          ( RCC_PERIPH_SPI1 )
#define IT_SPI_SCK                          ( SPI_SCK_PIN_SPI1_PA5 )
#define IT_SPI_MISO                         ( SPI_MISO_PIN_SPI1_PA6 )
#define IT_SPI_MOSI                         ( SPI_MOSI_PIN_SPI1_PA7 )
#define IT_SPI_NSS                          ( SPI_NSS_PIN_SPI1_PA4 )
#define IT_SPI_PORT                         ( GPIO_PORT_A )
#define IT_SPI_MISO_PIN_ID                  ( GPIO_PIN_ID_6 )
#define IT_SPI_MOSI_PIN_ID                  ( GPIO_PIN_ID_7 )
#define IT_SPI_NSS_PIN_ID                   ( GPIO_PIN_ID_4 )

/** SPI1 DMA channels (DMA1 channel 1 / 2 - present on every line, requests routed by DMAMUX) */
#define IT_SPI_DMA_TX                       ( SPI_DMA_CHANNEL_1 )
#define IT_SPI_DMA_RX                       ( SPI_DMA_CHANNEL_2 )

#if defined(SPI2)
    /** SPI2 master: SCK PB13, MISO PB14, MOSI PB15 (AF0) */
    #define IT_SPI2_SCK                     ( SPI_SCK_PIN_SPI2_PB13 )
    #define IT_SPI2_MISO                    ( SPI_MISO_PIN_SPI2_PB14 )
    #define IT_SPI2_MOSI                    ( SPI_MOSI_PIN_SPI2_PB15 )
    #define IT_SPI2_PORT                    ( GPIO_PORT_B )
    #define IT_SPI2_MISO_PIN_ID             ( GPIO_PIN_ID_14 )

    /** SPI2 DMA channels (DMA1 channel 3 / 4) */
    #define IT_SPI2_DMA_TX                  ( SPI_DMA_CHANNEL_3 )
    #define IT_SPI2_DMA_RX                  ( SPI_DMA_CHANNEL_4 )
#endif /* SPI2 */

/** Bus frequency of the tests [Hz] (PCLK 48 MHz / 64 = 750 kHz) */
#define IT_SPI_BUS_FREQ_HZ                  ( 1000000u )

/** Lower bound of the read back bus frequency [Hz] - the next prescaler halves the frequency */
#define IT_SPI_BUS_FREQ_MIN_HZ              ( IT_SPI_BUS_FREQ_HZ / 2u )

/** Bus frequency of the slow tests [Hz] - the slowest SCK: PCLK 48 MHz / 256 = 187.5 kHz (frame
 *  longer than Spi_Task(), NSS level sampling) */
#define IT_SPI_SLOW_FREQ_HZ                 ( 200000u )

/** Size of transfer buffers (bytes) */
#define IT_SPI_BUFFER_SIZE                  ( 32u )

/** Alignment of transfer buffers (bytes) - 16-bit DMA frames */
#define IT_SPI_BUFFER_ALIGN                 ( 4u )

/** Count of frames of 8-bit transfers and of 9 - 16-bit transfers (2 bytes per frame) */
#define IT_SPI_FRAMES                       ( 16u )
#define IT_SPI_FRAMES_WIDE                  ( 8u )

/** Bytes of one 9 - 16-bit frame in the buffer */
#define IT_SPI_FRAME_WIDE_BYTES             ( 2u )

/** Count of data frames of CRC tests */
#define IT_SPI_CRC_FRAMES                   ( 8u )

/** Count of frames of half-duplex reception tests (DMA: 2 frames + the last one by interrupt) */
#define IT_SPI_HALF_RX_FRAMES               ( 3u )

/** Count of frames of the slave test */
#define IT_SPI_SLAVE_FRAMES                 ( 4u )

/** Count of frames of the SCK frequency check: 1024 frames of 8 bits at 187.5 kHz = 43.7 ms */
#define IT_SPI_TIMING_FRAMES                ( 1024u )

/** Count of transfers of the tests with both line levels */
#define IT_SPI_XFER_BOTH_LEVELS             ( 2u )

/** Bits of one byte */
#define IT_SPI_BYTE_BITS                    ( 8u )

/** Significant bits of 5-, 8-, 12- and 16-bit frames */
#define IT_SPI_MASK_5BIT                    ( 0x001Fu )
#define IT_SPI_MASK_8BIT                    ( 0x00FFu )
#define IT_SPI_MASK_12BIT                   ( 0x0FFFu )
#define IT_SPI_MASK_16BIT                   ( 0xFFFFu )

/** Frame received from the line pulled up (masked by the frame size) */
#define IT_SPI_LINE_HIGH_FRAME              ( 0xFFFFu )

/** Content of the receive buffer before the transfer - bytes after the last frame keep it */
#define IT_SPI_GUARD                        ( 0xA5u )

/** Transmitted pattern: byte n = base + n * step */
#define IT_SPI_PATTERN_BASE                 ( 0x5Au )
#define IT_SPI_PATTERN_STEP                 ( 7u )

/** CRC-8 polynomial x^8 + x^2 + x + 1 */
#define IT_SPI_CRC8_POLY                    ( 0x07u )
#define IT_SPI_CRC8_BITS                    ( 8u )

/** CRC-16 polynomial x^16 + x^15 + x^2 + 1 */
#define IT_SPI_CRC16_POLY                   ( 0x8005u )
#define IT_SPI_CRC16_BITS                   ( 16u )

/** Maximal count of polling loops until the event occurs (> 100 ms) */
#define IT_SPI_WAIT_LOOPS                   ( 2000000u )

/** Busy loops longer than the transfer of several frames */
#define IT_SPI_IDLE_LOOPS                   ( 50000u )

/** Busy loops of line settling after the pull change */
#define IT_SPI_SETTLE_LOOPS                 ( 1000u )

/** Interrupt priority of the tests (Cortex-M0+: 0 - 3) */
#define IT_SPI_IRQ_PRIO                     ( 2u )

/** SysTick interval of the reference time base [ms] */
#define IT_SPI_SYSTICK_INTERVAL_MS          ( 1u )

/** Bound of the busy wait of the reference time: SysTick 1 ms, one pass of the loop takes at least one
 *  core cycle */
#define IT_SPI_DELAY_LOOPS                  ( 0xFFFFFFFFu )

/** Count of milliseconds in one second */
#define IT_SPI_MS_IN_SECOND                 ( 1000u )

/** Divider of the tolerance of the transfer time (5 %) */
#define IT_SPI_TIME_TOLERANCE_DIV           ( 20u )

/* ============================== MACROS ==================================== */

/** Count of items of an array */
#define IT_SPI_ARRAY_CNT( ARRAY )           ( sizeof( ARRAY ) / sizeof( ( ARRAY )[ 0u ] ) )

/* ========================== LOCAL VARIABLES =============================== */

/** Data handling configuration (copied by the module) */
static spi_DataConfig_t     itSpi_DataConfig;

/** DMA channels of the data handling configuration */
static spi_DmaChannelId_t   itSpi_TxDmaChannel;
static spi_DmaChannelId_t   itSpi_RxDmaChannel;

/** Callback counters */
static itSpi_Events_t       itSpi_Events;

/** Buffers (aligned for 16-bit DMA frames) */
static spi_Data_t           itSpi_TxBuf[ IT_SPI_BUFFER_SIZE ] __attribute__(( aligned( IT_SPI_BUFFER_ALIGN ) ));
static spi_Data_t           itSpi_RxBuf[ IT_SPI_BUFFER_SIZE ] __attribute__(( aligned( IT_SPI_BUFFER_ALIGN ) ));

/** Reference time, counted by the SysTick interrupt [ms] */
static volatile it_SpiTime_ms_t itSpi_RefTime_ms;

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    for( uint32_t idx = 0u; IT_SPI_BUFFER_SIZE > idx; idx++ )
    {
        itSpi_TxBuf[ idx ] = (spi_Data_t)( IT_SPI_PATTERN_BASE + ( idx * IT_SPI_PATTERN_STEP ) );
        itSpi_RxBuf[ idx ] = IT_SPI_GUARD;
    }

    itSpi_Events       = (itSpi_Events_t){ 0u, 0u, SPI_XFER_ERROR_NONE };
    itSpi_TxDmaChannel = IT_SPI_DMA_TX;
    itSpi_RxDmaChannel = IT_SPI_DMA_RX;
}


void tearDown( void )
{
    /* Every test case runs after system reset */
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
    spi_Config_t        config      = ItSpi_Get_Config();
    rcc_FunctionState_t clockState  = RCC_FUNCTION_ACTIVE;
    spi_FlagState_t     periphState = SPI_FLAG_ACTIVE;
    spi_FreqHz_t        busFreq     = 0u;

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_PeriphState( IT_SPI_RCC, &clockState ) );
    TEST_ASSERT_EQUAL( RCC_FUNCTION_INACTIVE, clockState );

    ItSpi_Init( &config, SPI_XFER_MODE_POLL );

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_PeriphState( IT_SPI_RCC, &clockState ) );
    TEST_ASSERT_EQUAL( RCC_FUNCTION_ACTIVE, clockState );
    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_PeriphState( IT_SPI_BUS, &periphState ) );
    TEST_ASSERT_EQUAL( SPI_FLAG_INACTIVE, periphState );

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_BusFreq( IT_SPI_BUS, &busFreq ) );
    TEST_ASSERT_LESS_OR_EQUAL_UINT32( IT_SPI_BUS_FREQ_HZ, busFreq );
    TEST_ASSERT_GREATER_THAN_UINT32( IT_SPI_BUS_FREQ_MIN_HZ, busFreq );
}


/**
 * \brief   Spi_Deinit() deactivates clock of the peripheral.
 *
 * \par Expected results
 * - SPI_REQUEST_OK, clock inactive.
 */
void It_Spi_Deinit_ClockDeactivated( void )
{
    spi_Config_t        config     = ItSpi_Get_Config();
    rcc_FunctionState_t clockState = RCC_FUNCTION_ACTIVE;

    ItSpi_Init( &config, SPI_XFER_MODE_POLL );

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Deinit( IT_SPI_BUS ) );
    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_PeriphState( IT_SPI_RCC, &clockState ) );
    TEST_ASSERT_EQUAL( RCC_FUNCTION_INACTIVE, clockState );
}

/*--------------------------------- Polling ----------------------------------*/

/**
 * \brief   Polled full-duplex transfer receives the level of the MISO line.
 *
 * \details 16 frames moved by Spi_Task(), mode 0, MISO pulled up, then pulled down.
 *
 * \par Expected results
 * - All ones frames, then zero frames received, bytes after the last frame untouched, both
 *   transfers complete without error.
 */
void It_Spi_Poll_FullDuplex_LineLevelReceived( void )
{
    spi_Config_t config = ItSpi_Get_Config();

    ItSpi_Init( &config, SPI_XFER_MODE_POLL );

    ItSpi_Set_LinePull( IT_SPI_PORT, IT_SPI_MISO_PIN_ID, GPIO_PIN_PULL_UP );
    ItSpi_Start( IT_SPI_BUS, itSpi_TxBuf, itSpi_RxBuf, IT_SPI_FRAMES );
    ItSpi_Wait( IT_SPI_BUS );
    ItSpi_Check_Received( IT_SPI_FRAMES, 1u, IT_SPI_MASK_8BIT, IT_SPI_LINE_HIGH_FRAME );

    ItSpi_Set_LinePull( IT_SPI_PORT, IT_SPI_MISO_PIN_ID, GPIO_PIN_PULL_DOWN );
    ItSpi_Start( IT_SPI_BUS, itSpi_TxBuf, itSpi_RxBuf, IT_SPI_FRAMES );
    ItSpi_Wait( IT_SPI_BUS );
    ItSpi_Check_Received( IT_SPI_FRAMES, 1u, IT_SPI_MASK_8BIT, 0u );

    ItSpi_ExpectComplete( IT_SPI_XFER_BOTH_LEVELS );
}

/*-------------------------------- Interrupts --------------------------------*/

/**
 * \brief   Interrupt driven full-duplex transfer of 16-bit frames, LSB first, mode 1.
 *
 * \details 8 frames of 16 bits (2 bytes per frame), MISO pulled up.
 *
 * \par Expected results
 * - All ones frames received, bytes after the last frame untouched, transfer complete without
 *   error.
 */
void It_Spi_Isr_FullDuplex16BitLsbFirst_LineLevelReceived( void )
{
    spi_Config_t config = ItSpi_Get_Config();

    config.DataSize  = SPI_DATA_SIZE_16BIT;
    config.BitOrder  = SPI_BIT_ORDER_LSB_FIRST;
    config.ClockMode = SPI_CLOCK_MODE_1;

    ItSpi_Init( &config, SPI_XFER_MODE_ISR );

    ItSpi_Set_LinePull( IT_SPI_PORT, IT_SPI_MISO_PIN_ID, GPIO_PIN_PULL_UP );
    ItSpi_Start( IT_SPI_BUS, itSpi_TxBuf, itSpi_RxBuf, IT_SPI_FRAMES_WIDE );
    ItSpi_Wait( IT_SPI_BUS );

    ItSpi_ExpectComplete( 1u );
    ItSpi_Check_Received( IT_SPI_FRAMES_WIDE, IT_SPI_FRAME_WIDE_BYTES, IT_SPI_MASK_16BIT, IT_SPI_LINE_HIGH_FRAME );
}


/**
 * \brief   Interrupt driven full-duplex transfer of 5-bit frames (1 byte per frame).
 *
 * \details 16 frames, MISO pulled up, then pulled down.
 *
 * \par Expected results
 * - Lower 5 bits of the frames are ones, then zeros, both transfers complete without error.
 */
void It_Spi_Isr_FullDuplex5Bit_LineLevelReceived( void )
{
    spi_Config_t config = ItSpi_Get_Config();

    config.DataSize = SPI_DATA_SIZE_5BIT;

    ItSpi_Init( &config, SPI_XFER_MODE_ISR );

    ItSpi_Set_LinePull( IT_SPI_PORT, IT_SPI_MISO_PIN_ID, GPIO_PIN_PULL_UP );
    ItSpi_Start( IT_SPI_BUS, itSpi_TxBuf, itSpi_RxBuf, IT_SPI_FRAMES );
    ItSpi_Wait( IT_SPI_BUS );
    ItSpi_Check_Received( IT_SPI_FRAMES, 1u, IT_SPI_MASK_5BIT, IT_SPI_LINE_HIGH_FRAME );

    ItSpi_Set_LinePull( IT_SPI_PORT, IT_SPI_MISO_PIN_ID, GPIO_PIN_PULL_DOWN );
    ItSpi_Start( IT_SPI_BUS, itSpi_TxBuf, itSpi_RxBuf, IT_SPI_FRAMES );
    ItSpi_Wait( IT_SPI_BUS );
    ItSpi_Check_Received( IT_SPI_FRAMES, 1u, IT_SPI_MASK_5BIT, 0u );

    ItSpi_ExpectComplete( IT_SPI_XFER_BOTH_LEVELS );
}


/**
 * \brief   Slave transfer without master is aborted by Spi_Set_XferStop().
 *
 * \details SPI1 as slave with software NSS, no clock is received (SCK pulled to its idle level
 *          by the module), the slave transfer keeps running.
 *
 * \par Expected results
 * - Transfer state stays active, Spi_Set_XferStop() ends it without callback and disables
 *   the peripheral.
 */
void It_Spi_Isr_SlaveWithoutMaster_StoppedByApplication( void )
{
    spi_Config_t        config      = ItSpi_Get_Config();
    spi_FunctionState_t xferState   = SPI_FUNCTION_INACTIVE;
    spi_FlagState_t     periphState = SPI_FLAG_ACTIVE;

    config.Mode = SPI_MODE_SLAVE;

    ItSpi_Init( &config, SPI_XFER_MODE_ISR );

    ItSpi_Start( IT_SPI_BUS, itSpi_TxBuf, itSpi_RxBuf, IT_SPI_SLAVE_FRAMES );
    ItSpi_Delay( IT_SPI_IDLE_LOOPS );

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_XferState( IT_SPI_BUS, &xferState ) );
    TEST_ASSERT_EQUAL( SPI_FUNCTION_ACTIVE, xferState );

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Set_XferStop( IT_SPI_BUS ) );

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_XferState( IT_SPI_BUS, &xferState ) );
    TEST_ASSERT_EQUAL( SPI_FUNCTION_INACTIVE, xferState );
    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_PeriphState( IT_SPI_BUS, &periphState ) );
    TEST_ASSERT_EQUAL( SPI_FLAG_INACTIVE, periphState );
    TEST_ASSERT_EQUAL_UINT32( 0u, itSpi_Events.CompleteCnt + itSpi_Events.ErrorCnt );
}

/*----------------------------------- DMA ------------------------------------*/

/**
 * \brief   DMA full-duplex transfer of 12-bit frames (2 bytes per frame, 16-bit DMA accesses).
 *
 * \details 8 frames of 12 bits, MISO pulled up, then pulled down (channels are re-armed).
 *
 * \par Expected results
 * - Lower 12 bits of the frames are ones, then zeros, bytes after the last frame untouched,
 *   both transfers complete without error.
 */
void It_Spi_Dma_FullDuplex12Bit_LineLevelReceived( void )
{
    spi_Config_t config = ItSpi_Get_Config();

    config.DataSize = SPI_DATA_SIZE_12BIT;

    ItSpi_Init( &config, SPI_XFER_MODE_DMA );

    ItSpi_Set_LinePull( IT_SPI_PORT, IT_SPI_MISO_PIN_ID, GPIO_PIN_PULL_UP );
    ItSpi_Start( IT_SPI_BUS, itSpi_TxBuf, itSpi_RxBuf, IT_SPI_FRAMES_WIDE );
    ItSpi_Wait( IT_SPI_BUS );
    ItSpi_Check_Received( IT_SPI_FRAMES_WIDE, IT_SPI_FRAME_WIDE_BYTES, IT_SPI_MASK_12BIT, IT_SPI_LINE_HIGH_FRAME );

    ItSpi_Set_LinePull( IT_SPI_PORT, IT_SPI_MISO_PIN_ID, GPIO_PIN_PULL_DOWN );
    ItSpi_Start( IT_SPI_BUS, itSpi_TxBuf, itSpi_RxBuf, IT_SPI_FRAMES_WIDE );
    ItSpi_Wait( IT_SPI_BUS );
    ItSpi_Check_Received( IT_SPI_FRAMES_WIDE, IT_SPI_FRAME_WIDE_BYTES, IT_SPI_MASK_12BIT, 0u );

    ItSpi_ExpectComplete( IT_SPI_XFER_BOTH_LEVELS );
}


/**
 * \brief   Hardware CRC-8 is transmitted after the data and the received CRC is checked.
 *
 * \details CRC-8 (polynomial 0x07), 8 frames by DMA (CRC phase by hardware). MISO pulled down:
 *          zero frames and zero CRC frame. MISO pulled up: all ones frames, all ones CRC frame
 *          differs from the CRC of the frames (0xD7).
 *
 * \par Expected results
 * - Line low: transfer complete without error, transmit CRC equals the software CRC of the
 *   transmitted frames, receive CRC is zero, the CRC frame is not stored.
 * - Line high: SPI_XFER_ERROR_CRC reported.
 */
void It_Spi_Dma_Crc8_ReceivedCrcChecked( void )
{
    const spi_CrcConfig_t crcConfig = { .State      = SPI_FUNCTION_ACTIVE,
                                        .Size       = SPI_DATA_SIZE_8BIT,
                                        .Polynomial = IT_SPI_CRC8_POLY,
                                        .InitValue  = SPI_CRC_INIT_ALL_ZERO };

    ItSpi_Check_Crc( &crcConfig, IT_SPI_CRC8_BITS );
}


/**
 * \brief   16-bit hardware CRC of 8-bit frames is transferred as two frames and checked.
 *
 * \details CRC-16 (polynomial 0x8005), 8 frames by DMA. The received CRC occupies two 8-bit
 *          frames of the receive FIFO (read by the module). MISO pulled down, then pulled up
 *          (all ones CRC differs from the CRC of the frames, 0x8221).
 *
 * \par Expected results
 * - CRC configuration is read back with 16-bit length.
 * - Line low: transfer complete without error, transmit CRC equals the software CRC of the
 *   transmitted frames, receive CRC is zero, the CRC frames are not stored.
 * - Line high: SPI_XFER_ERROR_CRC reported.
 */
void It_Spi_Dma_Crc16EightBitFrames_ReceivedCrcChecked( void )
{
    const spi_CrcConfig_t crcConfig = { .State      = SPI_FUNCTION_ACTIVE,
                                        .Size       = SPI_DATA_SIZE_16BIT,
                                        .Polynomial = IT_SPI_CRC16_POLY,
                                        .InitValue  = SPI_CRC_INIT_ALL_ZERO };

    ItSpi_Check_Crc( &crcConfig, IT_SPI_CRC16_BITS );
}


/**
 * \brief   SCK frequency of the master matches the read back bus frequency.
 *
 * \details Master simplex transmission (bidirectional output) by DMA at the slowest SCK
 *          (187.5 kHz), 1024 frames of 8 bits back to back (transmitted data: the beginning of
 *          the flash memory), duration measured by the SysTick reference time (1 ms).
 *
 * \par Expected results
 * - Transfer complete without error.
 * - Duration equals 1024 * 8 bits / bus frequency (43 ms) +- 5 %.
 */
void It_Spi_Dma_SimplexTx_SckFrequencyTimed( void )
{
    spi_Config_t config  = ItSpi_Get_Config();
    spi_FreqHz_t busFreq = 0u;

    config.BusFreq   = IT_SPI_SLOW_FREQ_HZ;
    config.Direction = SPI_DIRECTION_SIMPLEX_TX;

    ItSpi_Init( &config, SPI_XFER_MODE_DMA );
    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_BusFreq( IT_SPI_BUS, &busFreq ) );

    /* Expected duration of the transfer [ms] */
    const it_SpiTime_ms_t expectedTime = ( IT_SPI_TIMING_FRAMES * IT_SPI_BYTE_BITS * IT_SPI_MS_IN_SECOND ) / busFreq;

    ItSpi_Init_RefTime();

    const it_SpiTime_ms_t startTime = itSpi_RefTime_ms;

    ItSpi_Start( IT_SPI_BUS, (const spi_Data_t *)FLASH_BASE, SPI_NULL_PTR, IT_SPI_TIMING_FRAMES );

    /* Wait for the transfer complete callback, at most twice the expected time */
    for( uint32_t loopIdx = 0u;
         ( IT_SPI_DELAY_LOOPS                >  loopIdx                         ) &&
         ( 0u                                == itSpi_Events.CompleteCnt        ) &&
         ( ( expectedTime + expectedTime )   >  ( itSpi_RefTime_ms - startTime ) );
         loopIdx++ )
    {
        /* Busy wait */
    }

    const it_SpiTime_ms_t endTime = itSpi_RefTime_ms;

    ItSpi_ExpectComplete( 1u );
    TEST_ASSERT_UINT32_WITHIN( expectedTime / IT_SPI_TIME_TOLERANCE_DIV, expectedTime, endTime - startTime );
}


/**
 * \brief   Master half-duplex reception stores exactly the requested frames in every mode.
 *
 * \details Bidirectional line (MOSI) pulled up, slowest SCK. Polling, interrupt and DMA mode
 *          (DMA: the last frame by interrupt), each with 1 and 3 frames. The peripheral is
 *          disabled during the last frame (device errata ES0568 / ES0569 / ES0618 / ES0624 /
 *          ES0625 2.10.1 - BSY is not awaited).
 *
 * \par Expected results
 * - Every transfer completes without error, all ones frames received, bytes after the last
 *   frame untouched, peripheral disabled after the transfer.
 */
void It_Spi_MasterHalfDuplexRx_RequestedFramesStored( void )
{
    const spi_XferMode_t xferModes[] = { SPI_XFER_MODE_POLL, SPI_XFER_MODE_ISR, SPI_XFER_MODE_DMA };
    const spi_DataCnt_t  frameCnts[] = { 1u, IT_SPI_HALF_RX_FRAMES };
    spi_Config_t         config      = ItSpi_Get_Config();
    spi_FlagState_t      periphState = SPI_FLAG_ACTIVE;
    uint32_t             completeCnt = 0u;

    config.BusFreq   = IT_SPI_SLOW_FREQ_HZ;
    config.Direction = SPI_DIRECTION_HALF_DUPLEX;

    ItSpi_Init( &config, SPI_XFER_MODE_POLL );
    ItSpi_Set_LinePull( IT_SPI_PORT, IT_SPI_MOSI_PIN_ID, GPIO_PIN_PULL_UP );

    for( uint32_t modeIdx = 0u; IT_SPI_ARRAY_CNT( xferModes ) > modeIdx; modeIdx++ )
    {
        itSpi_DataConfig.XferMode = xferModes[ modeIdx ];
        TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Set_DataConfig( IT_SPI_BUS, &itSpi_DataConfig ) );

        for( uint32_t cntIdx = 0u; IT_SPI_ARRAY_CNT( frameCnts ) > cntIdx; cntIdx++ )
        {
            ItSpi_Start( IT_SPI_BUS, SPI_NULL_PTR, itSpi_RxBuf, frameCnts[ cntIdx ] );
            ItSpi_Wait( IT_SPI_BUS );
            completeCnt++;

            ItSpi_ExpectComplete( completeCnt );
            ItSpi_Check_Received( frameCnts[ cntIdx ], 1u, IT_SPI_MASK_8BIT, IT_SPI_LINE_HIGH_FRAME );
            TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_PeriphState( IT_SPI_BUS, &periphState ) );
            TEST_ASSERT_EQUAL( SPI_FLAG_INACTIVE, periphState );
        }
    }
}


/**
 * \brief   Hardware NSS of the master is active (low) during the transfer only.
 *
 * \details Master with hardware NSS output (PA4, pull-up by the module), 32 frames by DMA at
 *          the slowest SCK, NSS level sampled while the transfer is running.
 *
 * \par Expected results
 * - NSS high before the transfer, low while the transfer is running, high afterwards.
 * - Transfer complete without error.
 */
void It_Spi_Dma_HardNss_ActiveDuringTransfer( void )
{
    spi_Config_t    config   = ItSpi_Get_Config();
    gpio_PinLevel_t nssLevel = GPIO_PIN_LEVEL_LOW;
    uint32_t        nssLow   = 0u;
    uint32_t        nssPulse = 0u;

    config.BusFreq        = IT_SPI_SLOW_FREQ_HZ;
    config.NssConfig.Mode = SPI_NSS_MODE_HARD;
    config.NssPin         = IT_SPI_NSS;

    ItSpi_Init( &config, SPI_XFER_MODE_DMA );
    ItSpi_Delay( IT_SPI_IDLE_LOOPS );

    TEST_ASSERT_EQUAL( GPIO_REQUEST_OK, Gpio_Get_PinLevel( IT_SPI_PORT, IT_SPI_NSS_PIN_ID, &nssLevel ) );
    TEST_ASSERT_EQUAL_MESSAGE( GPIO_PIN_LEVEL_HIGH, nssLevel, "NSS active before transfer" );

    ItSpi_Start( IT_SPI_BUS, itSpi_TxBuf, SPI_NULL_PTR, IT_SPI_BUFFER_SIZE );
    ItSpi_Check_NssLevels( &nssLow, &nssPulse );

    TEST_ASSERT_GREATER_THAN_UINT32_MESSAGE( 0u, nssLow, "NSS not active during transfer" );
    TEST_ASSERT_EQUAL_UINT32_MESSAGE( 0u, nssPulse, "NSS released during transfer" );
    ItSpi_ExpectComplete( 1u );
}


/**
 * \brief   NSS pulse of the master releases NSS between the frames.
 *
 * \details Master with hardware NSS output and NSS pulse (PA4, mode 0), 32 frames by DMA at the
 *          slowest SCK (back to back), NSS level sampled while the transfer is running.
 *
 * \par Expected results
 * - NSS sampled low (frames) and high (pulses between the frames) during the transfer, high
 *   after the transfer.
 * - Transfer complete without error.
 */
void It_Spi_Dma_HardNssPulse_ReleasedBetweenFrames( void )
{
    spi_Config_t config   = ItSpi_Get_Config();
    uint32_t     nssLow   = 0u;
    uint32_t     nssPulse = 0u;

    config.BusFreq         = IT_SPI_SLOW_FREQ_HZ;
    config.NssConfig.Mode  = SPI_NSS_MODE_HARD;
    config.NssConfig.Pulse = SPI_FUNCTION_ACTIVE;
    config.NssPin          = IT_SPI_NSS;

    ItSpi_Init( &config, SPI_XFER_MODE_DMA );
    ItSpi_Delay( IT_SPI_IDLE_LOOPS );

    ItSpi_Start( IT_SPI_BUS, itSpi_TxBuf, SPI_NULL_PTR, IT_SPI_BUFFER_SIZE );
    ItSpi_Check_NssLevels( &nssLow, &nssPulse );

    TEST_ASSERT_GREATER_THAN_UINT32_MESSAGE( 0u, nssLow, "NSS not active during transfer" );
    TEST_ASSERT_GREATER_THAN_UINT32_MESSAGE( 0u, nssPulse, "NSS not released between frames" );
    ItSpi_ExpectComplete( 1u );
}


/**
 * \brief   SPI2 transfers data by its own pins, clock, interrupt and DMA channels.
 *
 * \details SPI2 master (PB13 / PB14 / PB15), 16 frames by DMA (DMA1 channels 3 / 4), MISO pulled
 *          up, then pulled down.
 *
 * \par Expected results
 * - All ones frames, then zero frames received, both transfers complete without error.
 * - Other lines: test ignored (no SPI2).
 */
void It_Spi_Dma_Spi2_LineLevelReceived( void )
{
#if defined(SPI2)
    spi_Config_t config = ItSpi_Get_Config();

    config.PeriphId    = SPI_PERIPH_2;
    config.SckPin      = IT_SPI2_SCK;
    config.MisoPin     = IT_SPI2_MISO;
    config.MosiPin     = IT_SPI2_MOSI;
    itSpi_TxDmaChannel = IT_SPI2_DMA_TX;
    itSpi_RxDmaChannel = IT_SPI2_DMA_RX;

    ItSpi_Init( &config, SPI_XFER_MODE_DMA );

    ItSpi_Set_LinePull( IT_SPI2_PORT, IT_SPI2_MISO_PIN_ID, GPIO_PIN_PULL_UP );
    ItSpi_Start( SPI_PERIPH_2, itSpi_TxBuf, itSpi_RxBuf, IT_SPI_FRAMES );
    ItSpi_Wait( SPI_PERIPH_2 );
    ItSpi_Check_Received( IT_SPI_FRAMES, 1u, IT_SPI_MASK_8BIT, IT_SPI_LINE_HIGH_FRAME );

    ItSpi_Set_LinePull( IT_SPI2_PORT, IT_SPI2_MISO_PIN_ID, GPIO_PIN_PULL_DOWN );
    ItSpi_Start( SPI_PERIPH_2, itSpi_TxBuf, itSpi_RxBuf, IT_SPI_FRAMES );
    ItSpi_Wait( SPI_PERIPH_2 );
    ItSpi_Check_Received( IT_SPI_FRAMES, 1u, IT_SPI_MASK_8BIT, 0u );

    ItSpi_ExpectComplete( IT_SPI_XFER_BOTH_LEVELS );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C051 / C071 / C091 / C092 have SPI2" );
#endif /* SPI2 */
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief Returns configuration of the SPI1 master with the pins of the test (default
 *        configuration: 1 MHz, mode 0, 8-bit, MSB first, full-duplex, software NSS).
 *
 * \return Peripheral configuration
 */
static spi_Config_t ItSpi_Get_Config( void )
{
    spi_Config_t config;

    (void)Spi_Get_DefaultConfig( &config );

    config.PeriphId = IT_SPI_BUS;
    config.Mode     = SPI_MODE_MASTER;
    config.BusFreq  = IT_SPI_BUS_FREQ_HZ;
    config.SckPin   = IT_SPI_SCK;
    config.MisoPin  = IT_SPI_MISO;
    config.MosiPin  = IT_SPI_MOSI;

    return ( config );
}


/**
 * \brief Initializes the peripheral of the configuration with data handling of the transfer
 *        mode (DMA channels \ref itSpi_TxDmaChannel / \ref itSpi_RxDmaChannel of DMA1).
 *
 * \param config   [in]: Configuration prepared by \ref ItSpi_Get_Config
 * \param xferMode [in]: Data transfer mode
 */
static void ItSpi_Init( spi_Config_t * const config, spi_XferMode_t xferMode )
{
    itSpi_DataConfig.XferMode             = xferMode;
    itSpi_DataConfig.IrqPriority          = IT_SPI_IRQ_PRIO;
    itSpi_DataConfig.TxDmaPeriphId        = SPI_DMA_PERIPH_1;
    itSpi_DataConfig.TxDmaChannelId       = itSpi_TxDmaChannel;
    itSpi_DataConfig.TxDmaPriority        = SPI_DMA_PRIORITY_MEDIUM;
    itSpi_DataConfig.RxDmaPeriphId        = SPI_DMA_PERIPH_1;
    itSpi_DataConfig.RxDmaChannelId       = itSpi_RxDmaChannel;
    itSpi_DataConfig.RxDmaPriority        = SPI_DMA_PRIORITY_HIGH;
    itSpi_DataConfig.XferCompleteCallback = ItSpi_XferComplete;
    itSpi_DataConfig.ErrorCallback        = ItSpi_XferError;

    config->DataConfig = &itSpi_DataConfig;

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Init( config ) );
}


/**
 * \brief Fills the receive buffer with \ref IT_SPI_GUARD and starts transfer of the request.
 *
 * \param periphId [in]: Peripheral
 * \param txData   [in]: Transmitted data or SPI_NULL_PTR
 * \param rxData  [out]: Received data or SPI_NULL_PTR
 * \param xferSize [in]: Count of frames
 */
static void ItSpi_Start( spi_PeriphId_t periphId,
                         const spi_Data_t * const txData,
                         spi_Data_t * const rxData,
                         spi_DataCnt_t xferSize )
{
    const spi_XferRequest_t request = { .TxData = txData, .RxData = rxData, .XferSize = xferSize };

    for( uint32_t idx = 0u; IT_SPI_BUFFER_SIZE > idx; idx++ )
    {
        itSpi_RxBuf[ idx ] = IT_SPI_GUARD;
    }

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Set_XferStart( periphId, &request ) );
}


/**
 * \brief Waits for the end of the running transfer of the peripheral (Spi_Task() moves polled
 *        transfers).
 *
 * \param periphId [in]: Peripheral
 */
static void ItSpi_Wait( spi_PeriphId_t periphId )
{
    spi_FunctionState_t xferState = SPI_FUNCTION_ACTIVE;

    for( uint32_t loopCnt = 0u;
         ( IT_SPI_WAIT_LOOPS     >  loopCnt   ) &&
         ( SPI_FUNCTION_INACTIVE != xferState );
         loopCnt++ )
    {
        Spi_Task();

        (void)Spi_Get_XferState( periphId, &xferState );
    }

    TEST_ASSERT_EQUAL_MESSAGE( SPI_FUNCTION_INACTIVE, xferState, "Transfer not finished" );
}


/**
 * \brief Checks that the transfers completed without error.
 *
 * \param completeCnt [in]: Expected count of complete callbacks
 */
static void ItSpi_ExpectComplete( uint32_t completeCnt )
{
    TEST_ASSERT_EQUAL( SPI_XFER_ERROR_NONE, itSpi_Events.LastError );
    TEST_ASSERT_EQUAL_UINT32( 0u, itSpi_Events.ErrorCnt );
    TEST_ASSERT_EQUAL_UINT32( completeCnt, itSpi_Events.CompleteCnt );
}


/**
 * \brief Checks significant bits of the received frames (stored little endian, 1 or 2 bytes per
 *        frame) against the line level and the byte after the last frame (\ref IT_SPI_GUARD).
 *
 * \param frameCnt   [in]: Count of frames
 * \param frameBytes [in]: Bytes per frame (1 or 2)
 * \param frameMask  [in]: Significant bits of the frame
 * \param lineFrame  [in]: Frame of the line level (\ref IT_SPI_LINE_HIGH_FRAME or 0)
 */
static void ItSpi_Check_Received( uint32_t frameCnt,
                                  uint32_t frameBytes,
                                  uint32_t frameMask,
                                  uint32_t lineFrame )
{
    for( uint32_t frameIdx = 0u; frameCnt > frameIdx; frameIdx++ )
    {
        uint32_t rxFrame = itSpi_RxBuf[ frameIdx * frameBytes ];

        if( IT_SPI_FRAME_WIDE_BYTES == frameBytes )
        {
            rxFrame |= (uint32_t)itSpi_RxBuf[ ( frameIdx * frameBytes ) + 1u ] << IT_SPI_BYTE_BITS;
        }
        else
        {
            /* Frame occupies one byte */
        }

        TEST_ASSERT_EQUAL_HEX32_MESSAGE( lineFrame & frameMask, rxFrame & frameMask, "Received frame" );
    }

    TEST_ASSERT_EQUAL_HEX8_MESSAGE( IT_SPI_GUARD, itSpi_RxBuf[ frameCnt * frameBytes ], "Byte after the frames" );
}


/**
 * \brief Sets the pull of the data line and waits until the line settles.
 *
 * \param portId  [in]: GPIO port of the line
 * \param pinId   [in]: GPIO pin of the line
 * \param pullCfg [in]: Pull-up / pull-down
 */
static void ItSpi_Set_LinePull( gpio_PortId_t portId,
                                gpio_PinId_t pinId,
                                gpio_PinPullCfg_t pullCfg )
{
    TEST_ASSERT_EQUAL( GPIO_REQUEST_OK, Gpio_Set_PinPull( portId, pinId, pullCfg ) );

    ItSpi_Delay( IT_SPI_SETTLE_LOOPS );
}


/**
 * \brief Transfers \ref IT_SPI_CRC_FRAMES frames with the CRC configuration by DMA with MISO
 *        pulled down (received CRC matches) and pulled up (CRC error).
 *
 * \param crcConfig [in]: CRC configuration
 * \param crcBits   [in]: CRC length [bits]
 */
static void ItSpi_Check_Crc( const spi_CrcConfig_t * const crcConfig, uint32_t crcBits )
{
    spi_Config_t    config   = ItSpi_Get_Config();
    spi_CrcConfig_t readBack = { 0 };
    spi_CrcValue_t  txCrc    = 0u;
    spi_CrcValue_t  rxCrc    = 0u;

    ItSpi_Init( &config, SPI_XFER_MODE_DMA );
    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Set_CrcConfig( IT_SPI_BUS, crcConfig ) );
    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_CrcConfig( IT_SPI_BUS, &readBack ) );
    TEST_ASSERT_EQUAL( crcConfig->Size, readBack.Size );

    /* Line low: zero frames, CRC of zero frames is zero - received CRC frame(s) match */
    ItSpi_Set_LinePull( IT_SPI_PORT, IT_SPI_MISO_PIN_ID, GPIO_PIN_PULL_DOWN );
    ItSpi_Start( IT_SPI_BUS, itSpi_TxBuf, itSpi_RxBuf, IT_SPI_CRC_FRAMES );
    ItSpi_Wait( IT_SPI_BUS );

    ItSpi_ExpectComplete( 1u );
    ItSpi_Check_Received( IT_SPI_CRC_FRAMES, 1u, IT_SPI_MASK_8BIT, 0u );

    const spi_CrcValue_t swCrc = ItSpi_Get_SwCrc( itSpi_TxBuf, IT_SPI_CRC_FRAMES, crcConfig->Polynomial, crcBits );

    TEST_ASSERT_EQUAL( SPI_REQUEST_OK, Spi_Get_CrcValue( IT_SPI_BUS, &txCrc, &rxCrc ) );
    TEST_ASSERT_EQUAL_HEX32( swCrc, txCrc );
    TEST_ASSERT_EQUAL_HEX32( 0u, rxCrc );

    /* Line high: all ones frames, all ones CRC frame(s) differ from the CRC of the frames */
    ItSpi_Set_LinePull( IT_SPI_PORT, IT_SPI_MISO_PIN_ID, GPIO_PIN_PULL_UP );
    ItSpi_Start( IT_SPI_BUS, itSpi_TxBuf, itSpi_RxBuf, IT_SPI_CRC_FRAMES );
    ItSpi_Wait( IT_SPI_BUS );

    TEST_ASSERT_EQUAL_UINT32( 1u, itSpi_Events.ErrorCnt );
    TEST_ASSERT_EQUAL( SPI_XFER_ERROR_CRC, itSpi_Events.LastError );
}


/**
 * \brief Calculates CRC of bytes (MSB first, initial value zero) as the SPI peripheral does.
 *
 * \param data       [in]: Bytes
 * \param byteCnt    [in]: Count of bytes
 * \param polynomial [in]: CRC polynomial
 * \param crcBits    [in]: CRC length (8 or 16 bits)
 * \return CRC value
 */
static spi_CrcValue_t ItSpi_Get_SwCrc( const spi_Data_t * const data,
                                       uint32_t byteCnt,
                                       spi_CrcPoly_t polynomial,
                                       uint32_t crcBits )
{
    const uint32_t topBit  = 1u << ( crcBits - 1u );
    const uint32_t crcMask = ( topBit << 1u ) - 1u;
    spi_CrcValue_t crc     = 0u;

    for( uint32_t byteIdx = 0u; byteCnt > byteIdx; byteIdx++ )
    {
        crc ^= (spi_CrcValue_t)data[ byteIdx ] << ( crcBits - IT_SPI_BYTE_BITS );

        for( uint32_t bitIdx = 0u; IT_SPI_BYTE_BITS > bitIdx; bitIdx++ )
        {
            if( 0u != ( crc & topBit ) )
            {
                crc = ( ( crc << 1u ) ^ polynomial ) & crcMask;
            }
            else
            {
                crc = ( crc << 1u ) & crcMask;
            }
        }
    }

    return ( crc );
}


/**
 * \brief Samples the NSS level until the running transfer ends, then checks that NSS is high
 *        after the transfer.
 *
 * \param lowCnt   [out]: Count of low samples
 * \param pulseCnt [out]: Count of high samples after the first low sample
 */
static void ItSpi_Check_NssLevels( uint32_t * const lowCnt, uint32_t * const pulseCnt )
{
    spi_FunctionState_t xferState = SPI_FUNCTION_ACTIVE;
    gpio_PinLevel_t     nssLevel  = GPIO_PIN_LEVEL_HIGH;

    for( uint32_t loopCnt = 0u;
         ( IT_SPI_WAIT_LOOPS     >  loopCnt   ) &&
         ( SPI_FUNCTION_INACTIVE != xferState );
         loopCnt++ )
    {
        (void)Gpio_Get_PinLevel( IT_SPI_PORT, IT_SPI_NSS_PIN_ID, &nssLevel );

        if( GPIO_PIN_LEVEL_LOW == nssLevel )
        {
            ( *lowCnt )++;
        }
        else if( 0u != *lowCnt )
        {
            /* NSS released after the first frame */
            ( *pulseCnt )++;
        }
        else
        {
            /* First frame has not started */
        }

        (void)Spi_Get_XferState( IT_SPI_BUS, &xferState );
    }

    ItSpi_Delay( IT_SPI_IDLE_LOOPS );

    TEST_ASSERT_EQUAL( GPIO_REQUEST_OK, Gpio_Get_PinLevel( IT_SPI_PORT, IT_SPI_NSS_PIN_ID, &nssLevel ) );
    TEST_ASSERT_EQUAL_MESSAGE( GPIO_PIN_LEVEL_HIGH, nssLevel, "NSS active after transfer" );
}


/**
 * \brief Starts the reference time base: SysTick interrupt every 1 ms (RCC module), counted by
 *        \ref ItSpi_SysTickHandler.
 */
static void ItSpi_Init_RefTime( void )
{
    itSpi_RefTime_ms = 0u;

    TEST_ASSERT_EQUAL( NVIC_REQUEST_OK, Nvic_Set_CoreIrq_Handler( NVIC_CORE_IRQ_SYSTICK, ItSpi_SysTickHandler ) );
    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_SysTickInterval( IT_SPI_SYSTICK_INTERVAL_MS ) );
}


/** \brief SysTick interrupt - counts the reference time */
static void ItSpi_SysTickHandler( void )
{
    itSpi_RefTime_ms++;
}


/**
 * \brief Busy-wait.
 *
 * \param loopCnt [in]: Count of loops
 */
static void ItSpi_Delay( uint32_t loopCnt )
{
    for( volatile uint32_t loopIdx = 0u; loopCnt > loopIdx; loopIdx++ )
    {
        /* Waiting */
    }
}


/** Transfer complete callback */
static void ItSpi_XferComplete( void )
{
    itSpi_Events.CompleteCnt++;
}


/** Error callback */
static void ItSpi_XferError( spi_XferErrorId_t errorId )
{
    itSpi_Events.ErrorCnt++;
    itSpi_Events.LastError = errorId;
}
