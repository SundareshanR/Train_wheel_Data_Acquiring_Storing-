/*
- AD7616 all-channel acquisition (A0..A7 / B0..B7) with four shared-DDR
- buffers, RPMsg control, runtime reconfiguration, and dual-GPIO (P1/P2)
- trigger + pulse logging.
- Cortex-M33 / FRDM-i.MX93.
 *
- Based on main_ad7616_shared_ddr_all_channel_v6_runtime_cfg.c.
 *
- Shared-DDR v9 (Elapsed Timing Prints + Selectable Pairs + P1/P2 Trigger):
-   - Prints acquisition start/end elapsed times and start/last pulse elapsed
-     times in each session summary.
-   - Supports selecting any 1..8 unique channel pairs from 0..7 (A0/B0..A7/B7)
-     at runtime via CONFIG_SET (channel_map: 4 bits per sequencer slot).
-   - After Linux HELLO + optional CONFIG_SET + TIME_SYNC, M33 enters ARMED
-     state instead of auto-starting capture.
-   - Monitors two pull-up GPIO inputs (no debounce):
-       P1 = GPIO_IO21 (GPIO2_IO21)
-       P2 = GPIO_IO20 (GPIO2_IO20)
-   - First falling edge on EITHER P1 or P2 starts a new capture session:
-       * Immediately enables continuous AD7616 acquisition (27.4 kS/s at 8 pairs).
-       * Sends MSG_SESSION_START (type 12) with session_id and trigger DWT.
-       * Records falling->rising pulse timestamps (DWT cycles) for P1 & P2
-         and streams them to Linux via MSG_PULSE_DATA (type 14).
-   - Every subsequent falling edge on either P1 or P2 resets the inactivity
-     timer (default 5000 ms, configurable via CONFIG_SET).
-   - When inactivity_timeout_ms elapses with no falling edge on either pin
-     (regardless of whether pins are HIGH or LOW):
-       * Stops AD7616 capture, closes any in-progress P1/P2 pulse with the
-         timeout timestamp, seals the active DDR buffer, flushes all pulses.
-       * Once Linux releases all DDR buffers, sends MSG_SESSION_END (type 13),
-         prints session stats, resets buffers, and returns to ARMED for the
-         next falling-edge session.
-   - Typing 's' / Ctrl+C on Linux sends MSG_STOP, which cleanly drains any
-     active session and replies with MSG_STOP_ACK.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "board.h"
#include "app.h"
#include "fsl_common.h"
#include "fsl_clock.h"
#include "fsl_rgpio.h"
#include "fsl_iomuxc.h"
#include "fsl_lpspi.h"
#include "fsl_debug_console.h"
#include "pin_mux.h"
#include "clock_config.h"
#include "fsl_cache.h"
#include "PERI_DMA4.h"
#include "fsl_edma_soc.h"
#include "fsl_edma.h"
#include "rpmsg_lite.h"
#include "rpmsg_ns.h"

/*******************************************************************************
- Default Compile-Time Configuration (used when Linux sends no CONFIG_SET)
 ******************************************************************************/

#define LOGGER_ENABLE_DIAGNOSTIC_PRINTS       (1U)
#define LOGGER_DEFAULT_QUIET_DURING_CAPTURE   (1U)
#define LOGGER_DEFAULT_CAPTURE_MODE           (1U) /* 1 = eDMA2, 0 = CPU FIFO */

#if ((LOGGER_ENABLE_DIAGNOSTIC_PRINTS != 0U) && (LOGGER_ENABLE_DIAGNOSTIC_PRINTS != 1U))
#error "LOGGER_ENABLE_DIAGNOSTIC_PRINTS must be 0U or 1U"
#endif

#if LOGGER_ENABLE_DIAGNOSTIC_PRINTS
#define LOGGER_DIAG_PRINTF(...) PRINTF(__VA_ARGS__)
#define LOGGER_EVENT_PRINTF(...) \
    do { if ((g_adc_capture_enabled == 0U) || (g_quiet_during_capture == 0U)) { PRINTF(__VA_ARGS__); } } while (0)
#else
#define LOGGER_DIAG_PRINTF(...) ((void)0)
#define LOGGER_EVENT_PRINTF(...) ((void)0)
#endif
#define LOGGER_ERROR_PRINTF(...) PRINTF(__VA_ARGS__)

#define LOGGER_LOCAL_EPT_ADDR                 (30U)
#define LOGGER_MAGIC                          (0x474C4F47U)
#define LOGGER_MSG_HELLO                      (3U)
#define LOGGER_MSG_TIME_SYNC_REQ              (4U)
#define LOGGER_MSG_TIME_SYNC_RESP             (5U)
#define LOGGER_MSG_STOP                       (6U)
#define LOGGER_MSG_STOP_ACK                   (7U)
#define LOGGER_MSG_BUFFER_READY               (8U)
#define LOGGER_MSG_BUFFER_RELEASE             (9U)
#define LOGGER_MSG_CONFIG_SET                 (10U)
#define LOGGER_MSG_CONFIG_ACK                 (11U)
#define LOGGER_MSG_SESSION_START              (12U)
#define LOGGER_MSG_SESSION_END                (13U)
#define LOGGER_MSG_PULSE_DATA                 (14U)

#define LOGGER_CFG_VERSION                    (2U)
#define LOGGER_CFG_FLAG_QUIET_CAPTURE         (1U << 0U)
#define ADC_DEFAULT_CHANNEL_MAP               (0x76543210U) /* slots 0..7 -> pairs 0..7 */

#define LOGGER_CFG_STATUS_OK                  (0U)
#define LOGGER_CFG_STATUS_ERR_BUSY            (1U)
#define LOGGER_CFG_STATUS_ERR_VERSION         (2U)
#define LOGGER_CFG_STATUS_ERR_PAIRS           (3U)
#define LOGGER_CFG_STATUS_ERR_RANGE           (4U)
#define LOGGER_CFG_STATUS_ERR_OVERSAMPLING    (5U)
#define LOGGER_CFG_STATUS_ERR_SAMPLE_RATE     (6U)
#define LOGGER_CFG_STATUS_ERR_SPI_BAUD        (7U)
#define LOGGER_CFG_STATUS_ERR_CAPTURE_MODE    (8U)
#define LOGGER_CFG_STATUS_ERR_BUFFER_RECORDS  (9U)
#define LOGGER_CFG_STATUS_ERR_INACTIVITY_MS   (10U)
#define LOGGER_CFG_STATUS_ERR_HARDWARE        (11U)
#define LOGGER_CFG_STATUS_ERR_CHANNEL_MAP     (12U)

#define LOGGER_DEFAULT_INACTIVITY_TIMEOUT_MS  (5000U)
#define LOGGER_MIN_INACTIVITY_TIMEOUT_MS      (100U)
#define LOGGER_MAX_INACTIVITY_TIMEOUT_MS      (60000U)
#define LOGGER_CAPTURE_BUFFER_COUNT           (4U)
#define LOGGER_CAPTURE_BUFFER_RECORDS         (200000U)
#define LOGGER_CACHE_CLEAN_BATCH_RECORDS      (32U)
#define LOGGER_DDR_BUFFER_BASE_ADDR           (0xD0001000UL)
#define LOGGER_DDR_CONTROL_BYTES              (0x1000UL)
#define LOGGER_DDR_DESCRIPTOR_SIZE            (64U)
#define LOGGER_DDR_DATA_BASE_ADDR             (LOGGER_DDR_BUFFER_BASE_ADDR + LOGGER_DDR_CONTROL_BYTES)
#define LOGGER_DDR_TX_ZERO_OFFSET             (0x800UL)
#define LOGGER_DDR_TX_ZERO_ADDR               (LOGGER_DDR_BUFFER_BASE_ADDR + LOGGER_DDR_TX_ZERO_OFFSET)
#define LOGGER_DDR_RX_SCRATCH_OFFSET          (0x880UL)
#define LOGGER_DDR_RX_SCRATCH_ADDR            (LOGGER_DDR_BUFFER_BASE_ADDR + LOGGER_DDR_RX_SCRATCH_OFFSET)
#define LOGGER_SHARED_CONTROL_MAGIC           (0x53444452U) /* SDDR */
#define LOGGER_SHARED_CONTROL_VERSION         (1U)
#define LOGGER_SHARED_STATE_FREE              (0U)
#define LOGGER_SHARED_STATE_FILLING           (1U)
#define LOGGER_SHARED_STATE_READY             (2U)
#define LOGGER_SHARED_STATE_READING           (3U)
#define LOGGER_DDR_BUFFER_ALIGNMENT           (64U)
#define LOGGER_INVALID_BUFFER                 (0xFFFFFFFFU)
#define LOGGER_SYSTICK_HZ                     (1000U)

#define ADC_SPI                               LPSPI3
#define ADC_DEFAULT_SPI_BAUD_HZ               (12000000U)
#define ADC_MIN_SPI_BAUD_HZ                   (1000000U)
#define ADC_MAX_SPI_BAUD_HZ                   (12000000U)
#define ADC_SETUP_SPI_BAUD_HZ                 (1000000U)
#define ADC_SPI_FRAME_TIMEOUT_US              (500U)
#define ADC_DEFAULT_INPUT_RANGE_MV            (5000U)
#define ADC_DEFAULT_CHANNEL_PAIRS             (8U)
#define ADC_DEFAULT_OVERSAMPLING              (0U)
#define ADC_DEFAULT_SAMPLE_RATE_HZ            (0U)
#define ADC_MAX_SAMPLE_RATE_HZ                (100000U)
#define ADC_MAX_CHANNEL_PAIRS                 (8U)
#define ADC_BUSY_TIMEOUT_LOOPS                (2000000U)
#define ADC_BUSY_RISE_TIMEOUT_LOOPS           (15000U)
#define ADC_GPIO                              GPIO2
#define ADC_PIN_CONVST                        (13U) /* P11 pin 33: GPIO_IO13 -> GPIO2_IO13 (shares onboard Red LED) */
#define ADC_PIN_BUSY                          (6U)  /* P11 pin 31: GPIO_IO06 -> GPIO2_IO06 */
#define ADC_PIN_RESET                         (12U) /* P11 pin 32: GPIO_IO12 -> GPIO2_IO12 (shares onboard Blue LED) */

/* Dual trigger / pulse-capture GPIO inputs (pull-up, active falling edge). */
#define PULSE_GPIO                            GPIO2
#define PULSE_PIN_P1                          (21U) /* GPIO_IO21 -> GPIO2_IO21 */
#define PULSE_PIN_P2                          (20U) /* GPIO_IO20 -> GPIO2_IO20 (P11 pin 38) */
#define PULSE_ID_P1                           (1U)
#define PULSE_ID_P2                           (2U)
#define PULSE_RING_CAPACITY                   (512U) /* power of 2 */
#define PULSE_RING_MASK                       (PULSE_RING_CAPACITY - 1U)
#define PULSE_MAX_RECORDS_PER_PACKET          (16U)  /* 36 + 16 * 24 = 420 bytes < 496 */

/* AD7616 Input Range Register encodings */
#define ADC_RANGE_ALL_2P5V                    (0x55U)
#define ADC_RANGE_ALL_5V                      (0xAAU)
#define ADC_RANGE_ALL_10V                     (0xFFU)
#define ADC_CONFIG_BASE_VALUE                 (0x60U)
#define ADC_CMD_RANGE_A1                      (0x88U)
#define ADC_CMD_RANGE_A2                      (0x8AU)
#define ADC_CMD_RANGE_B1                      (0x8CU)
#define ADC_CMD_RANGE_B2                      (0x8EU)
#define ADC_CMD_CONFIG                        (0x84U)
#define ADC_CMD_SEQ_BASE                      (0xC0U)
#define ADC_SEQ_LAST_BIT                      (0x01U)

#define LOGGER_DMA_BASE                       DMA4
#define LOGGER_DDR_ALIAS_DELTA                (0x10000000UL)
#define ADC_SPI_DMA_RX_CHANNEL                (2U)
#define ADC_SPI_DMA_TX_CHANNEL                (3U)

/*******************************************************************************
- Data structures
 ******************************************************************************/

typedef enum
{
    LOGGER_STATE_WAIT_SYNC = 0U,
    LOGGER_STATE_ARMED,
    LOGGER_STATE_CAPTURING,
    LOGGER_STATE_DRAINING,
    LOGGER_STATE_STOPPED
} logger_state_t;

typedef struct
{
    uint64_t start_timestamp;
    uint64_t end_timestamp;
    int16_t  samples[2U * ADC_MAX_CHANNEL_PAIRS];
} adc_measurement_t;

#define ADC_RECORD_BYTES                      (48U)
typedef char adc_measurement_must_be_48_bytes[
    (sizeof(adc_measurement_t) == ADC_RECORD_BYTES) ? 1 : -1];
typedef char adc_samples_must_follow_timestamps[
    (offsetof(adc_measurement_t, samples) == 16U) ? 1 : -1];

typedef struct
{
    uint32_t pin_id;          /* 1 = P1 (GPIO_IO21), 2 = P2 (GPIO_IO20) */
    uint32_t reserved;        /* 0 */
    uint64_t start_timestamp; /* falling edge DWT cycles */
    uint64_t end_timestamp;   /* rising edge (or timeout) DWT cycles */
} pulse_record_t;

typedef char pulse_record_must_be_24_bytes[
    (sizeof(pulse_record_t) == 24U) ? 1 : -1];

typedef enum
{
    BUFFER_FREE = 0U,
    BUFFER_ACTIVE,
    BUFFER_READY
} buffer_state_t;

typedef struct
{
    adc_measurement_t *records;
    volatile uint32_t count;
    uint32_t cleaned_count;
    volatile uint32_t state;
    uint32_t batch_id;
    volatile uint32_t ready_notified;
    uint32_t crc_state;
} capture_buffer_t;

#define LOGGER_DDR_BUFFER_STRIDE_BYTES \
    (((LOGGER_CAPTURE_BUFFER_RECORDS * sizeof(adc_measurement_t)) + \
      (LOGGER_DDR_BUFFER_ALIGNMENT - 1U)) & \
     ~(LOGGER_DDR_BUFFER_ALIGNMENT - 1U))

typedef char logger_ddr_stride_alignment_check[
    ((LOGGER_DDR_BUFFER_STRIDE_BYTES % LOGGER_DDR_BUFFER_ALIGNMENT) == 0U) ? 1 : -1];
#define LOGGER_SHARED_DDR_REGION_BYTES \
    (LOGGER_DDR_CONTROL_BYTES + (LOGGER_CAPTURE_BUFFER_COUNT * LOGGER_DDR_BUFFER_STRIDE_BYTES))
typedef char logger_shared_ddr_region_fits_m33_carveout[
    (LOGGER_SHARED_DDR_REGION_BYTES <= 0x10000000UL) ? 1 : -1];

typedef struct
{
    uint32_t magic;
    uint32_t type;
    uint32_t batch_id;
    uint32_t chunk_index;
    uint32_t total_chunks;
    uint32_t record_count;
    uint32_t payload_length;
    uint32_t flags;
    uint32_t crc32;
} logger_header_t;

typedef char logger_header_must_be_36_bytes[
    (sizeof(logger_header_t) == 36U) ? 1 : -1];

typedef struct
{
    uint32_t version;
    uint32_t channel_pairs;
    uint32_t input_range_mv;
    uint32_t oversampling;
    uint32_t sample_rate_hz;
    uint32_t spi_baud_hz;
    uint32_t capture_mode;
    uint32_t records_per_buffer;
    uint32_t inactivity_timeout_ms;
    uint32_t flags;
    uint32_t channel_map; /* nibble i (bits 4*i+3 : 4*i) = unique AD7616 pair 0..7 for slot i */
} logger_runtime_config_t;

typedef char logger_runtime_config_must_be_44_bytes[
    (sizeof(logger_runtime_config_t) == 44U) ? 1 : -1];

typedef struct __attribute__((aligned(64)))
{
    volatile uint32_t magic;
    volatile uint32_t version;
    volatile uint32_t state;
    volatile uint32_t sequence;
    volatile uint32_t record_count;
    volatile uint32_t record_size;
    volatile uint32_t data_crc32;
    volatile uint32_t reserved;
    uint32_t padding[8];
} logger_shared_descriptor_t;

typedef char logger_shared_descriptor_must_be_64_bytes[
    (sizeof(logger_shared_descriptor_t) == LOGGER_DDR_DESCRIPTOR_SIZE) ? 1 : -1];

/*******************************************************************************
- Global state
 ******************************************************************************/

static volatile uint32_t g_time_sequence = 0U;
static volatile uint32_t g_milliseconds_low = 0U;
static volatile uint32_t g_milliseconds_high = 0U;
static uint32_t g_systick_reload = 0U;

static logger_runtime_config_t g_cfg = {
    .version               = LOGGER_CFG_VERSION,
    .channel_pairs         = ADC_DEFAULT_CHANNEL_PAIRS,
    .input_range_mv        = ADC_DEFAULT_INPUT_RANGE_MV,
    .oversampling          = ADC_DEFAULT_OVERSAMPLING,
    .sample_rate_hz        = ADC_DEFAULT_SAMPLE_RATE_HZ,
    .spi_baud_hz           = ADC_DEFAULT_SPI_BAUD_HZ,
    .capture_mode          = LOGGER_DEFAULT_CAPTURE_MODE,
    .records_per_buffer    = LOGGER_CAPTURE_BUFFER_RECORDS,
    .inactivity_timeout_ms = LOGGER_DEFAULT_INACTIVITY_TIMEOUT_MS,
    .flags                 = (LOGGER_DEFAULT_QUIET_DURING_CAPTURE != 0U) ?
                             LOGGER_CFG_FLAG_QUIET_CAPTURE : 0U,
    .channel_map           = ADC_DEFAULT_CHANNEL_MAP
};
static logger_runtime_config_t g_pending_cfg;
static volatile uint32_t g_config_req_pending = 0U;
static volatile uint32_t g_quiet_during_capture = LOGGER_DEFAULT_QUIET_DURING_CAPTURE;
static uint32_t g_dma_controller_initialized = 0U;

static volatile logger_state_t g_logger_state = LOGGER_STATE_WAIT_SYNC;
static uint32_t g_session_id = 0U;
static uint64_t g_session_start_cycles = 0ULL;
static uint64_t g_session_end_cycles = 0ULL;
static uint32_t g_session_start_notify_pending = 0U;
static uint64_t g_last_falling_edge_cycles = 0ULL;
static uint32_t g_start_pulse_pin_id = 0U;
static uint32_t g_last_falling_edge_pin_id = 0U;

/* Dual-GPIO pulse state & SRAM ring buffer. */
static uint32_t s_pulse_prev_p1 = 1U;
static uint32_t s_pulse_prev_p2 = 1U;
static uint32_t s_p1_active = 0U;
static uint32_t s_p2_active = 0U;
static uint64_t s_p1_start_cycles = 0ULL;
static uint64_t s_p2_start_cycles = 0ULL;
static pulse_record_t g_pulse_ring[PULSE_RING_CAPACITY];
static uint32_t g_pulse_head = 0U;
static uint32_t g_pulse_tail = 0U;
static uint32_t g_pulse_p1_count = 0U;
static uint32_t g_pulse_p2_count = 0U;
static uint32_t g_pulse_dropped = 0U;
static uint64_t g_pulse_last_flush_cycles = 0ULL;

static capture_buffer_t g_capture_buffers[LOGGER_CAPTURE_BUFFER_COUNT];
static volatile uint32_t g_active_buffer = LOGGER_INVALID_BUFFER;
static volatile uint32_t g_next_batch_id = 1U;
static volatile uint32_t g_adc_capture_enabled = 0U;
static volatile uint32_t g_adc_starvation_events = 0U;
static volatile uint32_t g_adc_acquisition_errors = 0U;
static volatile uint32_t g_adc_samples_captured = 0U;
static volatile uint32_t g_adc_queued_batches = 0U;
static volatile uint32_t g_adc_samples_dropped = 0U;
static volatile uint32_t g_adc_spi_recoveries = 0U;
static volatile uint32_t g_adc_busy_already_low = 0U;
static uint64_t g_period_first_start = 0ULL;
static uint64_t g_period_last_start = 0ULL;
static uint64_t g_period_min_cycles = 0xFFFFFFFFFFFFFFFFULL;
static uint64_t g_period_max_cycles = 0ULL;
static uint32_t g_period_samples = 0U;
static uint32_t g_seal_max_cycles = 0U;
static uint32_t g_seal_count = 0U;

static struct rpmsg_lite_instance g_rpmsg_context = {0};
static struct rpmsg_lite_instance *g_rpmsg = NULL;
static struct rpmsg_lite_ept_static_context g_endpoint_context = {0};
static struct rpmsg_lite_endpoint *g_endpoint = NULL;
static volatile uint32_t g_linux_ready = 0U;
static volatile uint32_t g_linux_address = 0U;
static volatile uint32_t g_time_sync_request_pending = 0U;
static volatile uint32_t g_time_sync_ready = 0U;
static volatile uint32_t g_stop_requested = 0U;
static uint32_t g_stop_finalized = 0U;
static volatile uint32_t g_stop_ack_sent = 0U;
static volatile uint32_t g_session_reset_pending = 0U;

static volatile uint32_t g_release_seen[LOGGER_CAPTURE_BUFFER_COUNT] = {0U};
static volatile uint32_t g_release_sequence[LOGGER_CAPTURE_BUFFER_COUNT] = {0U};
static volatile uint32_t g_scan_shared_descriptors = 0U;
static volatile logger_shared_descriptor_t *g_shared_descriptors =
    (volatile logger_shared_descriptor_t *)(uintptr_t)LOGGER_DDR_BUFFER_BASE_ADDR;

static edma_config_t g_dma_controller_config;
static volatile uint32_t g_adc_dma_mux_restores = 0U;
static volatile uint32_t g_adc_dma_errors = 0U;

/*******************************************************************************
- Forward declarations
 ******************************************************************************/
static uint64_t ADC_DWT_NowCycles(void);
static void Pulse_Poll(void);

/*******************************************************************************
- CRC32 (reflected IEEE 802.3, table driven)
 ******************************************************************************/

static uint32_t g_crc32_table[256];

static void Logger_Crc32Init(void)
{
    uint32_t i;
    uint32_t bit;
    for (i = 0U; i < 256U; i++)
    {
        uint32_t value = i;
        for (bit = 0U; bit < 8U; bit++)
        {
            value = ((value & 1U) != 0U) ?
                    ((value >> 1U) ^ 0xEDB88320U) : (value >> 1U);
        }
        g_crc32_table[i] = value;
    }
}

static uint32_t Logger_Crc32(const uint8_t *data, uint32_t length)
{
    uint32_t crc = 0xFFFFFFFFU;
    uint32_t i;
    for (i = 0U; i < length; i++)
    {
        crc = (crc >> 8U) ^ g_crc32_table[(crc ^ (uint32_t)data[i]) & 0xFFU];
    }
    return ~crc;
}

static uint32_t Logger_Crc32Update(uint32_t crc, const uint8_t *data, uint32_t length)
{
    uint32_t i;
    for (i = 0U; i < length; i++)
    {
        crc = (crc >> 8U) ^ g_crc32_table[(crc ^ (uint32_t)data[i]) & 0xFFU];
    }
    return crc;
}

/*******************************************************************************
- SysTick and monotonic microsecond clock
 ******************************************************************************/

void SysTick_Handler(void)
{
    g_time_sequence++;
    __DMB();
    g_milliseconds_low++;
    if (g_milliseconds_low == 0U)
    {
        g_milliseconds_high++;
    }
    __DMB();
    g_time_sequence++;
}

static uint64_t Timestamp_GetUs(void)
{
    uint32_t sequence_before;
    uint32_t sequence_after;
    uint32_t milliseconds_low;
    uint32_t milliseconds_high;
    uint32_t systick_value;
    uint32_t pending_before;
    uint32_t pending_after;
    uint32_t elapsed_cycles;
    uint64_t milliseconds;
    uint64_t sub_millisecond_us;

    for (;;)
    {
        sequence_before = g_time_sequence;
        if ((sequence_before & 1U) != 0U) { continue; }
        milliseconds_low = g_milliseconds_low;
        milliseconds_high = g_milliseconds_high;
        pending_before = SCB->ICSR & (1UL << 26U);
        systick_value = SysTick->VAL;
        pending_after = SCB->ICSR & (1UL << 26U);
        sequence_after = g_time_sequence;
        if ((sequence_before == sequence_after) &&
            ((sequence_after & 1U) == 0U) &&
            (pending_before == pending_after))
        {
            break;
        }
    }

    if (pending_before != 0U)
    {
        milliseconds_low++;
        if (milliseconds_low == 0U) { milliseconds_high++; }
    }
    milliseconds = (((uint64_t)milliseconds_high) << 32U) |
                   (uint64_t)milliseconds_low;
    elapsed_cycles = g_systick_reload - systick_value;
    sub_millisecond_us =
        ((uint64_t)elapsed_cycles * 1000000ULL) / (uint64_t)SystemCoreClock;
    return (milliseconds * 1000ULL) + sub_millisecond_us;
}

static void Timestamp_Init(void)
{
    uint32_t ticks_per_ms;

    if (SystemCoreClock < LOGGER_SYSTICK_HZ)
    {
        LOGGER_ERROR_PRINTF("ERROR: SystemCoreClock too low for SysTick\r\n");
        while (1) {}
    }
    ticks_per_ms = SystemCoreClock / LOGGER_SYSTICK_HZ;
    if ((ticks_per_ms == 0U) || (ticks_per_ms > 0x01000000U))
    {
        LOGGER_ERROR_PRINTF("ERROR: Invalid SysTick reload value\r\n");
        while (1) {}
    }
    g_time_sequence = 0U;
    g_milliseconds_low = 0U;
    g_milliseconds_high = 0U;
    g_systick_reload = ticks_per_ms - 1U;
    if (SysTick_Config(ticks_per_ms) != 0U)
    {
        LOGGER_ERROR_PRINTF("ERROR: SysTick initialization failed\r\n");
        while (1) {}
    }
    NVIC_SetPriority(SysTick_IRQn, 0U);
}

/*******************************************************************************
- DDR rotating-buffer helpers
 ******************************************************************************/

static uint32_t Capture_FindFreeBuffer(void)
{
    uint32_t i;
    for (i = 0U; i < LOGGER_CAPTURE_BUFFER_COUNT; i++)
    {
        if (g_capture_buffers[i].state == (uint32_t)BUFFER_FREE) { return i; }
    }
    return LOGGER_INVALID_BUFFER;
}

static volatile logger_shared_descriptor_t *Capture_GetDescriptor(uint32_t buffer_index)
{
    return &g_shared_descriptors[buffer_index];
}

static void Capture_CleanDescriptor(uint32_t buffer_index)
{
    uint32_t address = (uint32_t)(uintptr_t)Capture_GetDescriptor(buffer_index);
    XCACHE_CleanCacheByRange(address, LOGGER_DDR_DESCRIPTOR_SIZE);
    __DSB();
}

static void Capture_InvalidateDescriptor(uint32_t buffer_index)
{
    uint32_t address = (uint32_t)(uintptr_t)Capture_GetDescriptor(buffer_index);
    XCACHE_InvalidateCacheByRange(address, LOGGER_DDR_DESCRIPTOR_SIZE);
    __DSB();
}

static void Capture_CleanPayloadRange(uint32_t address, uint32_t length)
{
    uint32_t line_size = (uint32_t)XCACHE_LINESIZE_BYTE;
    uint32_t aligned_start;
    uint32_t aligned_end;
    if ((length == 0U) || (line_size == 0U) ||
        ((line_size & (line_size - 1U)) != 0U))
    {
        return;
    }
    aligned_start = address & ~(line_size - 1U);
    aligned_end = (address + length + line_size - 1U) & ~(line_size - 1U);
    XCACHE_CleanCacheByRange(aligned_start, aligned_end - aligned_start);
    __DSB();
}

static void Capture_ActivateBuffer(uint32_t buffer_index)
{
    volatile logger_shared_descriptor_t *descriptor = Capture_GetDescriptor(buffer_index);
    g_capture_buffers[buffer_index].count = 0U;
    g_capture_buffers[buffer_index].cleaned_count = 0U;
    g_capture_buffers[buffer_index].batch_id = 0U;
    g_capture_buffers[buffer_index].ready_notified = 0U;
    g_capture_buffers[buffer_index].crc_state = 0xFFFFFFFFU;
    descriptor->magic = LOGGER_SHARED_CONTROL_MAGIC;
    descriptor->version = LOGGER_SHARED_CONTROL_VERSION;
    descriptor->state = LOGGER_SHARED_STATE_FILLING;
    descriptor->sequence = 0U;
    descriptor->record_count = 0U;
    descriptor->record_size = (uint32_t)sizeof(adc_measurement_t);
    descriptor->data_crc32 = 0U;
    descriptor->reserved = 0U;
    __DMB();
    Capture_CleanDescriptor(buffer_index);
    g_capture_buffers[buffer_index].state = (uint32_t)BUFFER_ACTIVE;
    __DMB();
    g_active_buffer = buffer_index;
}

static void Capture_ResetSessionStats(void)
{
    g_adc_starvation_events = 0U;
    g_adc_acquisition_errors = 0U;
    g_adc_samples_captured = 0U;
    g_adc_queued_batches = 0U;
    g_adc_samples_dropped = 0U;
    g_adc_spi_recoveries = 0U;
    g_adc_busy_already_low = 0U;
    g_period_first_start = 0ULL;
    g_period_last_start = 0ULL;
    g_period_min_cycles = 0xFFFFFFFFFFFFFFFFULL;
    g_period_max_cycles = 0ULL;
    g_period_samples = 0U;
    g_seal_max_cycles = 0U;
    g_seal_count = 0U;
    g_adc_dma_mux_restores = 0U;
    g_adc_dma_errors = 0U;
    g_pulse_p1_count = 0U;
    g_pulse_p2_count = 0U;
    g_pulse_dropped = 0U;
    g_session_end_cycles = 0ULL;
    g_start_pulse_pin_id = 0U;
    g_last_falling_edge_pin_id = 0U;
}

static void Capture_InitBuffers(void)
{
    uint32_t i;
    uint32_t control_address = (uint32_t)LOGGER_DDR_BUFFER_BASE_ADDR;

    XCACHE_InvalidateCacheByRange(control_address, LOGGER_DDR_CONTROL_BYTES);
    __DSB();
    memset((void *)(uintptr_t)LOGGER_DDR_BUFFER_BASE_ADDR, 0,
           LOGGER_DDR_CONTROL_BYTES);

    for (i = 0U; i < LOGGER_CAPTURE_BUFFER_COUNT; i++)
    {
        uintptr_t address = (uintptr_t)LOGGER_DDR_DATA_BASE_ADDR +
                            ((uintptr_t)i * (uintptr_t)LOGGER_DDR_BUFFER_STRIDE_BYTES);
        volatile logger_shared_descriptor_t *descriptor = Capture_GetDescriptor(i);
        g_capture_buffers[i].records = (adc_measurement_t *)address;
        g_capture_buffers[i].count = 0U;
        g_capture_buffers[i].cleaned_count = 0U;
        g_capture_buffers[i].state = (uint32_t)BUFFER_FREE;
        g_capture_buffers[i].batch_id = 0U;
        g_capture_buffers[i].ready_notified = 0U;
        g_capture_buffers[i].crc_state = 0xFFFFFFFFU;
        descriptor->magic = LOGGER_SHARED_CONTROL_MAGIC;
        descriptor->version = LOGGER_SHARED_CONTROL_VERSION;
        descriptor->state = LOGGER_SHARED_STATE_FREE;
        descriptor->sequence = 0U;
        descriptor->record_count = 0U;
        descriptor->record_size = (uint32_t)sizeof(adc_measurement_t);
        descriptor->data_crc32 = 0U;
        descriptor->reserved = 0U;
    }
    __DMB();
    XCACHE_CleanCacheByRange(control_address, LOGGER_DDR_CONTROL_BYTES);
    __DSB();

    g_active_buffer = LOGGER_INVALID_BUFFER;
    g_next_batch_id = 1U;
    g_adc_capture_enabled = 0U;
    g_pulse_head = 0U;
    g_pulse_tail = 0U;
    Capture_ResetSessionStats();

    for (i = 0U; i < LOGGER_CAPTURE_BUFFER_COUNT; i++)
    {
        g_release_seen[i] = 0U;
        g_release_sequence[i] = 0U;
    }
    g_scan_shared_descriptors = 0U;
    Capture_ActivateBuffer(0U);
}

/*******************************************************************************
- AD7616 clocks, pins, SPI, GPIO pulse inputs, and timestamping
 ******************************************************************************/

static uint32_t s_adc_spi_src_hz;
static uint32_t s_dwt_last;
static uint64_t s_dwt_high;
static uint32_t s_dwt_clock_hz;
static uint32_t s_convst_high_min_cycles;
static uint32_t s_dwt_ready;
static uint32_t s_spi_fifo_depth = 4U;
static uint32_t s_spi_frame_timeout_cycles;
static uint64_t s_inactivity_timeout_cycles;
static uint64_t s_pulse_flush_interval_cycles;
static uint64_t s_target_period_cycles = 0ULL;
static uint32_t s_conv_pending = 0U;
static uint64_t s_conv_start_cycles = 0ULL;
static uint32_t s_paced_started = 0U;
static uint64_t s_last_paced_trigger_cycles = 0ULL;

static uint32_t s_prev_valid = 0U;
static uint64_t s_prev_start_cycles = 0ULL;
static uint64_t s_prev_end_cycles = 0ULL;
static uint32_t s_prev_words[ADC_MAX_CHANNEL_PAIRS];

#if defined(DCB)
#define ADC_TS_DEMCR             (DCB->DEMCR)
#define ADC_TS_DEMCR_TRCENA      DCB_DEMCR_TRCENA_Msk
#else
#define ADC_TS_DEMCR             (CoreDebug->DEMCR)
#define ADC_TS_DEMCR_TRCENA      CoreDebug_DEMCR_TRCENA_Msk
#endif

static uint8_t ADC_RangeMvToRegByte(uint32_t range_mv)
{
    if (range_mv == 2500U)  { return ADC_RANGE_ALL_2P5V; }
    if (range_mv == 10000U) { return ADC_RANGE_ALL_10V;  }
    return ADC_RANGE_ALL_5V;
}

static bool ADC_OversamplingToCode(uint32_t osr, uint8_t *code_out, uint32_t *canonical_out)
{
    switch (osr)
    {
        case 0U:
        case 1U:   *code_out = 0U; *canonical_out = 0U;   return true;
        case 2U:   *code_out = 1U; *canonical_out = 2U;   return true;
        case 4U:   *code_out = 2U; *canonical_out = 4U;   return true;
        case 8U:   *code_out = 3U; *canonical_out = 8U;   return true;
        case 16U:  *code_out = 4U; *canonical_out = 16U;  return true;
        case 32U:  *code_out = 5U; *canonical_out = 32U;  return true;
        case 64U:  *code_out = 6U; *canonical_out = 64U;  return true;
        case 128U: *code_out = 7U; *canonical_out = 128U; return true;
        default:   return false;
    }
}

static void ADC_HardwareClocksInit(void)
{
    const clock_root_config_t lpspi_root = {
        .clockOff = false,
        .mux = kCLOCK_LPSPI3_ClockRoot_MuxOsc24M,
        .div = 1U,
    };
    CLOCK_SetRootClock(kCLOCK_Root_Lpspi3, &lpspi_root);
    CLOCK_EnableClock(kCLOCK_Lpspi3);
    CLOCK_EnableClock(kCLOCK_Gpio2);
    s_adc_spi_src_hz = CLOCK_GetIpFreq(kCLOCK_Root_Lpspi3);
}

static void ADC_HardwarePinsInit(void)
{
    const uint32_t output_pad = IOMUXC_PAD_DSE(15U) | IOMUXC_PAD_FSEL1(2U);
    const uint32_t busy_pad = IOMUXC_PAD_PD_MASK;
    const uint32_t pullup_input_pad = IOMUXC_PAD_PU_MASK;

    /* LPSPI3 pins */
    IOMUXC_SetPinMux(IOMUXC_PAD_GPIO_IO08__LPSPI3_PCS0, 0U);
    IOMUXC_SetPinMux(IOMUXC_PAD_GPIO_IO09__LPSPI3_SIN, 0U);
    IOMUXC_SetPinMux(IOMUXC_PAD_GPIO_IO10__LPSPI3_SOUT, 0U);
    IOMUXC_SetPinMux(IOMUXC_PAD_GPIO_IO11__LPSPI3_SCK, 0U);
    IOMUXC_SetPinConfig(IOMUXC_PAD_GPIO_IO08__LPSPI3_PCS0, output_pad);
    IOMUXC_SetPinConfig(IOMUXC_PAD_GPIO_IO09__LPSPI3_SIN, pullup_input_pad);
    IOMUXC_SetPinConfig(IOMUXC_PAD_GPIO_IO10__LPSPI3_SOUT, output_pad);
    IOMUXC_SetPinConfig(IOMUXC_PAD_GPIO_IO11__LPSPI3_SCK, output_pad);

    /* AD7616 control pins */
    IOMUXC_SetPinMux(IOMUXC_PAD_GPIO_IO13__GPIO2_IO13, 0U);
    IOMUXC_SetPinMux(IOMUXC_PAD_GPIO_IO06__GPIO2_IO06, 0U);
    IOMUXC_SetPinMux(IOMUXC_PAD_GPIO_IO12__GPIO2_IO12, 0U);
    IOMUXC_SetPinConfig(IOMUXC_PAD_GPIO_IO13__GPIO2_IO13, output_pad);
    IOMUXC_SetPinConfig(IOMUXC_PAD_GPIO_IO06__GPIO2_IO06, busy_pad);
    IOMUXC_SetPinConfig(IOMUXC_PAD_GPIO_IO12__GPIO2_IO12, output_pad);

    /* P1 (GPIO_IO21) and P2 (GPIO_IO20) pull-up trigger / pulse inputs */
    IOMUXC_SetPinMux(IOMUXC_PAD_GPIO_IO21__GPIO2_IO21, 0U);
    IOMUXC_SetPinMux(IOMUXC_PAD_GPIO_IO20__GPIO2_IO20, 0U);
    IOMUXC_SetPinConfig(IOMUXC_PAD_GPIO_IO21__GPIO2_IO21, pullup_input_pad);
    IOMUXC_SetPinConfig(IOMUXC_PAD_GPIO_IO20__GPIO2_IO20, pullup_input_pad);
}

static void ADC_GPIO_Init(void)
{
    const rgpio_pin_config_t output_low = { kRGPIO_DigitalOutput, 0U };
    const rgpio_pin_config_t output_high = { kRGPIO_DigitalOutput, 1U };
    const rgpio_pin_config_t input = { kRGPIO_DigitalInput, 0U };

    ADC_GPIO->PCNS &= ~((1UL << ADC_PIN_CONVST) |
                        (1UL << ADC_PIN_BUSY) |
                        (1UL << ADC_PIN_RESET) |
                        (1UL << PULSE_PIN_P1) |
                        (1UL << PULSE_PIN_P2));
    RGPIO_PinInit(ADC_GPIO, ADC_PIN_CONVST, &output_low);
    RGPIO_PinInit(ADC_GPIO, ADC_PIN_RESET, &output_high);
    RGPIO_PinInit(ADC_GPIO, ADC_PIN_BUSY, &input);
    RGPIO_PinInit(PULSE_GPIO, PULSE_PIN_P1, &input);
    RGPIO_PinInit(PULSE_GPIO, PULSE_PIN_P2, &input);
}

static void ADC_SPI_Init(void)
{
    lpspi_master_config_t config;
    LPSPI_MasterGetDefaultConfig(&config);
    config.baudRate = ADC_SETUP_SPI_BAUD_HZ;
    config.bitsPerFrame = 8U;
    config.cpol = kLPSPI_ClockPolarityActiveHigh;
    config.cpha = kLPSPI_ClockPhaseSecondEdge;
    config.direction = kLPSPI_MsbFirst;
    config.whichPcs = kLPSPI_Pcs0;
    config.pcsActiveHighOrLow = kLPSPI_PcsActiveLow;
    config.pinCfg = kLPSPI_SdiInSdoOut;
    LPSPI_MasterInit(ADC_SPI, &config, s_adc_spi_src_hz);
}

static void ADC_SPI_InitForSampling(void)
{
    lpspi_master_config_t config;
    LPSPI_MasterGetDefaultConfig(&config);
    config.baudRate                      = g_cfg.spi_baud_hz;
    config.pcsToSckDelayInNanoSec        = 100U;
    config.lastSckToPcsDelayInNanoSec    = 100U;
    config.betweenTransferDelayInNanoSec = 100U;
    config.bitsPerFrame                  = 32U * g_cfg.channel_pairs;
    config.cpol                          = kLPSPI_ClockPolarityActiveHigh;
    config.cpha                          = kLPSPI_ClockPhaseSecondEdge;
    config.direction                     = kLPSPI_MsbFirst;
    config.whichPcs                      = kLPSPI_Pcs0;
    config.pcsActiveHighOrLow            = kLPSPI_PcsActiveLow;
    config.pinCfg                        = kLPSPI_SdiInSdoOut;
    LPSPI_MasterInit(ADC_SPI, &config, s_adc_spi_src_hz);
    LPSPI_FlushFifo(ADC_SPI, true, true);
    LPSPI_ClearStatusFlags(ADC_SPI, (uint32_t)kLPSPI_AllStatusFlag);
    s_spi_fifo_depth = (uint32_t)LPSPI_GetRxFifoSize(ADC_SPI);
    if (s_spi_fifo_depth == 0U) { s_spi_fifo_depth = 4U; }
}

static status_t ADC_SPI_Transfer(uint8_t *tx, uint8_t *rx, size_t length)
{
    lpspi_transfer_t transfer;
    memset(&transfer, 0, sizeof(transfer));
    transfer.txData = tx;
    transfer.rxData = rx;
    transfer.dataSize = length;
    transfer.configFlags = (uint32_t)(kLPSPI_MasterPcs0 | kLPSPI_MasterPcsContinuous);
    return LPSPI_MasterTransferBlocking(ADC_SPI, &transfer);
}

static bool ADC_WriteCommand(uint8_t command, uint8_t data)
{
    uint8_t tx[4] = { command, data, 0U, 0U };
    uint8_t rx[4];
    if (ADC_SPI_Transfer(tx, rx, sizeof(tx)) != kStatus_Success)
    {
        LOGGER_ERROR_PRINTF("ERROR: AD7616 SPI command failed (cmd=0x%02X)\r\n",
                            (unsigned int)command);
        return false;
    }
    return true;
}

static inline uint32_t ADC_BUSY_Level(void)
{
    return RGPIO_PinRead(ADC_GPIO, ADC_PIN_BUSY);
}

static uint64_t ADC_DWT_NowCycles(void)
{
    uint32_t now = DWT->CYCCNT;
    if (now < s_dwt_last) { s_dwt_high += (1ULL << 32); }
    s_dwt_last = now;
    return s_dwt_high | (uint64_t)now;
}

static bool ADC_DWT_Init(void)
{
    ADC_TS_DEMCR |= ADC_TS_DEMCR_TRCENA;
    if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) != 0U) { return false; }
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    s_dwt_last = 0U;
    s_dwt_high = 0ULL;
    s_dwt_clock_hz = SystemCoreClock;
    s_convst_high_min_cycles =
        (uint32_t)(((uint64_t)s_dwt_clock_hz * 100ULL + 999999999ULL) / 1000000000ULL);
    if (s_convst_high_min_cycles == 0U) { s_convst_high_min_cycles = 1U; }
    s_dwt_ready = ((s_dwt_clock_hz != 0U) &&
                   ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U)) ? 1U : 0U;
    return (s_dwt_ready != 0U);
}

static void ADC_UpdateTimingParameters(void)
{
    if (s_dwt_clock_hz == 0U) { return; }
    s_spi_frame_timeout_cycles = (s_dwt_clock_hz / 1000000U) * ADC_SPI_FRAME_TIMEOUT_US;
    s_pulse_flush_interval_cycles = ((uint64_t)s_dwt_clock_hz * 100ULL) / 1000ULL; /* 100 ms */
    if (g_cfg.inactivity_timeout_ms != 0U)
    {
        s_inactivity_timeout_cycles =
            ((uint64_t)s_dwt_clock_hz * (uint64_t)g_cfg.inactivity_timeout_ms) / 1000ULL;
    }
    else
    {
        s_inactivity_timeout_cycles = 0ULL;
    }
    if (g_cfg.sample_rate_hz != 0U)
    {
        s_target_period_cycles = (uint64_t)s_dwt_clock_hz / (uint64_t)g_cfg.sample_rate_hz;
    }
    else
    {
        s_target_period_cycles = 0ULL;
    }
    g_quiet_during_capture =
        ((g_cfg.flags & LOGGER_CFG_FLAG_QUIET_CAPTURE) != 0U) ? 1U : 0U;
}

static void ADC_DelayReset(void)
{
    RGPIO_PinWrite(ADC_GPIO, ADC_PIN_CONVST, 0U);
    RGPIO_PinWrite(ADC_GPIO, ADC_PIN_RESET, 0U);
    SDK_DelayAtLeastUs(15000U, SystemCoreClock);
    RGPIO_PinWrite(ADC_GPIO, ADC_PIN_RESET, 1U);
    SDK_DelayAtLeastUs(15000U, SystemCoreClock);
}

static bool ADC_Convert(uint64_t *start_cycles, uint64_t *end_cycles)
{
    uint32_t timeout;
    uint64_t convst_rise_full = 0ULL;
    uint32_t primask;
    for (timeout = 0U; (timeout < ADC_BUSY_TIMEOUT_LOOPS) &&
                       (ADC_BUSY_Level() != 0U); timeout++) {}
    if (timeout == ADC_BUSY_TIMEOUT_LOOPS)
    {
        LOGGER_ERROR_PRINTF("ERROR: AD7616 BUSY stuck HIGH before CONVST\r\n");
        return false;
    }
    primask = DisableGlobalIRQ();
    RGPIO_PinWrite(ADC_GPIO, ADC_PIN_CONVST, 1U);
    if (s_dwt_ready != 0U) { convst_rise_full = ADC_DWT_NowCycles(); }
    for (timeout = 0U; (timeout < ADC_BUSY_RISE_TIMEOUT_LOOPS) &&
                       (ADC_BUSY_Level() == 0U); timeout++) {}
    if (timeout == ADC_BUSY_RISE_TIMEOUT_LOOPS)
    {
        RGPIO_PinWrite(ADC_GPIO, ADC_PIN_CONVST, 0U);
        EnableGlobalIRQ(primask);
        LOGGER_ERROR_PRINTF("ERROR: AD7616 BUSY did not rise after CONVST\r\n");
        return false;
    }
    if (s_dwt_ready != 0U)
    {
        while ((uint32_t)(DWT->CYCCNT - (uint32_t)convst_rise_full) < s_convst_high_min_cycles)
        {
            __NOP();
        }
    }
    RGPIO_PinWrite(ADC_GPIO, ADC_PIN_CONVST, 0U);
    EnableGlobalIRQ(primask);
    for (timeout = 0U; (timeout < ADC_BUSY_TIMEOUT_LOOPS) &&
                       (ADC_BUSY_Level() != 0U); timeout++) {}
    if (timeout == ADC_BUSY_TIMEOUT_LOOPS)
    {
        LOGGER_ERROR_PRINTF("ERROR: AD7616 BUSY did not fall\r\n");
        return false;
    }
    if (start_cycles != NULL) { *start_cycles = convst_rise_full; }
    if (end_cycles != NULL) { *end_cycles = ADC_DWT_NowCycles(); }
    return true;
}

static void ADC_DiagnoseBusy(void)
{
    uint32_t i;
    uint32_t high_with_convst = 0U;
    uint32_t high_after_convst = 0U;
    uint32_t before;
    uint32_t primask;

    RGPIO_PinWrite(ADC_GPIO, ADC_PIN_CONVST, 0U);
    SDK_DelayAtLeastUs(1000U, SystemCoreClock);
    before = ADC_BUSY_Level();
    primask = DisableGlobalIRQ();
    RGPIO_PinWrite(ADC_GPIO, ADC_PIN_CONVST, 1U);
    for (i = 0U; i < 20000U; i++)
    {
        if (ADC_BUSY_Level() != 0U) { high_with_convst++; }
    }
    RGPIO_PinWrite(ADC_GPIO, ADC_PIN_CONVST, 0U);
    for (i = 0U; i < 20000U; i++)
    {
        if (ADC_BUSY_Level() != 0U) { high_after_convst++; }
    }
    EnableGlobalIRQ(primask);
    LOGGER_ERROR_PRINTF("DIAG: BUSY before CONVST=%u; BUSY-high polls: CONVST high=%u/20000, after CONVST low=%u/20000; RESET pin=%u\r\n",
                        (unsigned int)before,
                        (unsigned int)high_with_convst,
                        (unsigned int)high_after_convst,
                        (unsigned int)RGPIO_PinRead(ADC_GPIO, ADC_PIN_RESET));
}

static bool ADC_SetupStep(bool ok, const char *step, uint32_t index)
{
    if (!ok)
    {
        LOGGER_ERROR_PRINTF("ERROR: AD7616 setup failed at step '%s' (index %u)\r\n",
                            step, (unsigned int)index);
    }
    return ok;
}

static bool ADC_Setup(void)
{
    static const uint8_t range_commands[4] = {
        ADC_CMD_RANGE_A1, ADC_CMD_RANGE_A2, ADC_CMD_RANGE_B1, ADC_CMD_RANGE_B2
    };
    uint8_t range_byte = ADC_RangeMvToRegByte(g_cfg.input_range_mv);
    uint8_t os_code = 0U;
    uint32_t os_canonical = 0U;
    uint8_t config_byte;
    uint32_t index;

    (void)ADC_OversamplingToCode(g_cfg.oversampling, &os_code, &os_canonical);
    config_byte = (uint8_t)(ADC_CONFIG_BASE_VALUE | ((os_code & 0x07U) << 2U));

    ADC_DelayReset();
    if (!ADC_SetupStep(ADC_Convert(NULL, NULL), "first CONVST after reset", 0U)) { return false; }
    for (index = 0U; index < 4U; index++)
    {
        if (!ADC_SetupStep(ADC_WriteCommand(range_commands[index], range_byte),
                           "range write", index) ||
            !ADC_SetupStep(ADC_Convert(NULL, NULL), "CONVST after range write", index))
        {
            return false;
        }
    }
    for (index = 0U; index < g_cfg.channel_pairs; index++)
    {
        uint8_t pair_id = (uint8_t)((g_cfg.channel_map >> (4U * index)) & 0x0FU);
        uint8_t command = (uint8_t)(ADC_CMD_SEQ_BASE + (2U * index));
        if (index == (g_cfg.channel_pairs - 1U)) { command |= ADC_SEQ_LAST_BIT; }
        if (!ADC_SetupStep(ADC_WriteCommand(command, (uint8_t)(0x11U * pair_id)),
                           "sequencer write", index) ||
            !ADC_SetupStep(ADC_Convert(NULL, NULL), "CONVST after sequencer write", index))
        {
            return false;
        }
    }
    if (!ADC_SetupStep(ADC_Convert(NULL, NULL), "CONVST before config", 0U)) { return false; }
    if (!ADC_SetupStep(ADC_WriteCommand(ADC_CMD_CONFIG, config_byte), "config write", 0U)) { return false; }
    if (!ADC_SetupStep(ADC_Convert(NULL, NULL), "CONVST after config", 0U)) { return false; }
    return true;
}

/*******************************************************************************
- Dual-GPIO (P1 / P2) trigger and pulse edge recorder
 ******************************************************************************/

static inline uint32_t Pulse_RingCount(void)
{
    return (g_pulse_head - g_pulse_tail) & PULSE_RING_MASK;
}

static void Debug_CyclesToSecUs(uint64_t cycles, uint32_t *sec_out, uint32_t *us_out)
{
    if (s_dwt_clock_hz == 0U)
    {
        *sec_out = 0U;
        *us_out = 0U;
        return;
    }
    *sec_out = (uint32_t)(cycles / (uint64_t)s_dwt_clock_hz);
    *us_out = (uint32_t)(((cycles % (uint64_t)s_dwt_clock_hz) * 1000000ULL) /
                         (uint64_t)s_dwt_clock_hz);
}

static void Pulse_PushRecord(uint32_t pin_id, uint64_t start_cycles, uint64_t end_cycles)
{
    uint32_t next_head = (g_pulse_head + 1U) & PULSE_RING_MASK;
    if (next_head == g_pulse_tail)
    {
        g_pulse_dropped++;
        return;
    }
    if (end_cycles < start_cycles)
    {
        end_cycles = start_cycles;
    }
    g_pulse_ring[g_pulse_head].pin_id = pin_id;
    g_pulse_ring[g_pulse_head].reserved = 0U;
    g_pulse_ring[g_pulse_head].start_timestamp = start_cycles;
    g_pulse_ring[g_pulse_head].end_timestamp = end_cycles;
    g_pulse_head = next_head;
    if (pin_id == PULSE_ID_P1) { g_pulse_p1_count++; }
    else if (pin_id == PULSE_ID_P2) { g_pulse_p2_count++; }
}

static void Pulse_ArmReset(void)
{
    uint32_t pdir = PULSE_GPIO->PDIR;
    s_pulse_prev_p1 = (pdir >> PULSE_PIN_P1) & 1U;
    s_pulse_prev_p2 = (pdir >> PULSE_PIN_P2) & 1U;
    s_p1_active = 0U;
    s_p2_active = 0U;
    s_p1_start_cycles = 0ULL;
    s_p2_start_cycles = 0ULL;
}

static void Pulse_CloseOpenPulses(uint64_t close_cycles)
{
    if (s_p1_active != 0U)
    {
        Pulse_PushRecord(PULSE_ID_P1, s_p1_start_cycles, close_cycles);
        s_p1_active = 0U;
    }
    if (s_p2_active != 0U)
    {
        Pulse_PushRecord(PULSE_ID_P2, s_p2_start_cycles, close_cycles);
        s_p2_active = 0U;
    }
}

static void Logger_BeginTriggeredSession(uint64_t trigger_cycles, uint32_t trigger_pin_id)
{
    g_session_id++;
    g_session_start_cycles = trigger_cycles;
    g_last_falling_edge_cycles = trigger_cycles;
    g_pulse_last_flush_cycles = trigger_cycles;
    g_session_start_notify_pending = 1U;
    Capture_ResetSessionStats();
    g_start_pulse_pin_id = trigger_pin_id;
    g_last_falling_edge_pin_id = trigger_pin_id;

    if (g_active_buffer == LOGGER_INVALID_BUFFER)
    {
        uint32_t free_buf = Capture_FindFreeBuffer();
        if (free_buf != LOGGER_INVALID_BUFFER)
        {
            Capture_ActivateBuffer(free_buf);
        }
    }

    s_conv_pending = 0U;
    s_prev_valid = 0U;
    s_paced_started = 0U;
    g_logger_state = LOGGER_STATE_CAPTURING;
    g_adc_capture_enabled = 1U;
    __DMB();
    LOGGER_EVENT_PRINTF("M33: Session %u triggered by P%u falling edge (start=0.000000 s); AD7616 capture started\r\n",
                        (unsigned int)g_session_id,
                        (unsigned int)trigger_pin_id);
}

/*
- Fast non-blocking poll of P1 (GPIO_IO21) and P2 (GPIO_IO20).
- Called from main() and inside SPI/BUSY wait loops so edges are timestamped
- with sub-microsecond accuracy without IRQ conflicts with Linux.
 */
static void Pulse_Poll(void)
{
    uint32_t pdir;
    uint32_t p1;
    uint32_t p2;
    uint64_t now;

    if ((g_logger_state != LOGGER_STATE_ARMED) &&
        (g_logger_state != LOGGER_STATE_CAPTURING))
    {
        return;
    }

    pdir = PULSE_GPIO->PDIR;
    p1 = (pdir >> PULSE_PIN_P1) & 1U;
    p2 = (pdir >> PULSE_PIN_P2) & 1U;
    if ((p1 == s_pulse_prev_p1) && (p2 == s_pulse_prev_p2))
    {
        return;
    }

    now = ADC_DWT_NowCycles();

    /* P1 (GPIO_IO21) */
    if ((s_pulse_prev_p1 != 0U) && (p1 == 0U))
    {
        if (g_logger_state == LOGGER_STATE_ARMED)
        {
            Logger_BeginTriggeredSession(now, PULSE_ID_P1);
        }
        g_last_falling_edge_cycles = now;
        g_last_falling_edge_pin_id = PULSE_ID_P1;
        s_p1_start_cycles = now;
        s_p1_active = 1U;
    }
    else if ((s_pulse_prev_p1 == 0U) && (p1 != 0U))
    {
        if ((g_logger_state == LOGGER_STATE_CAPTURING) && (s_p1_active != 0U))
        {
            Pulse_PushRecord(PULSE_ID_P1, s_p1_start_cycles, now);
            s_p1_active = 0U;
        }
    }
    s_pulse_prev_p1 = p1;

    /* P2 (GPIO_IO20) */
    if ((s_pulse_prev_p2 != 0U) && (p2 == 0U))
    {
        if (g_logger_state == LOGGER_STATE_ARMED)
        {
            Logger_BeginTriggeredSession(now, PULSE_ID_P2);
        }
        g_last_falling_edge_cycles = now;
        g_last_falling_edge_pin_id = PULSE_ID_P2;
        s_p2_start_cycles = now;
        s_p2_active = 1U;
    }
    else if ((s_pulse_prev_p2 == 0U) && (p2 != 0U))
    {
        if ((g_logger_state == LOGGER_STATE_CAPTURING) && (s_p2_active != 0U))
        {
            Pulse_PushRecord(PULSE_ID_P2, s_p2_start_cycles, now);
            s_p2_active = 0U;
        }
    }
    s_pulse_prev_p2 = p2;
}

/*******************************************************************************
- Pipelined free-running / paced acquisition (both CPU FIFO and eDMA2 modes)
 ******************************************************************************/

static void ADC_SPI_DmaAttach(void);

static void ADC_SPI_Recover(void)
{
    ADC_SPI->CR = LPSPI_CR_RST_MASK;
    ADC_SPI->CR = 0U;
    ADC_SPI_InitForSampling();
    if (g_cfg.capture_mode == 1U)
    {
        ADC_SPI_DmaAttach();
    }
    g_adc_spi_recoveries++;
}

static bool ADC_TriggerConversion(void)
{
    uint32_t timeout;
    uint32_t primask;
    uint64_t rise;

    if ((s_target_period_cycles != 0ULL) && (s_paced_started != 0U))
    {
        while ((ADC_DWT_NowCycles() - s_last_paced_trigger_cycles) < s_target_period_cycles)
        {
            Pulse_Poll();
            if (g_stop_requested != 0U)
            {
                return true;
            }
            if ((s_inactivity_timeout_cycles != 0ULL) &&
                ((ADC_DWT_NowCycles() - g_last_falling_edge_cycles) >= s_inactivity_timeout_cycles))
            {
                return true;
            }
        }
    }

    for (timeout = 0U; (timeout < ADC_BUSY_TIMEOUT_LOOPS) &&
                       (ADC_BUSY_Level() != 0U); timeout++)
    {
        Pulse_Poll();
    }
    if (timeout == ADC_BUSY_TIMEOUT_LOOPS)
    {
        LOGGER_ERROR_PRINTF("ERROR: AD7616 BUSY stuck HIGH before CONVST\r\n");
        return false;
    }

    primask = DisableGlobalIRQ();
    RGPIO_PinWrite(ADC_GPIO, ADC_PIN_CONVST, 1U);
    rise = ADC_DWT_NowCycles();
    for (timeout = 0U; (timeout < ADC_BUSY_RISE_TIMEOUT_LOOPS) &&
                       (ADC_BUSY_Level() == 0U); timeout++) {}
    if (timeout == ADC_BUSY_RISE_TIMEOUT_LOOPS)
    {
        RGPIO_PinWrite(ADC_GPIO, ADC_PIN_CONVST, 0U);
        EnableGlobalIRQ(primask);
        LOGGER_ERROR_PRINTF("ERROR: AD7616 BUSY did not rise after CONVST\r\n");
        return false;
    }
    while ((uint32_t)(DWT->CYCCNT - (uint32_t)rise) < s_convst_high_min_cycles)
    {
        __NOP();
    }
    RGPIO_PinWrite(ADC_GPIO, ADC_PIN_CONVST, 0U);
    EnableGlobalIRQ(primask);

    s_conv_start_cycles = rise;
    s_last_paced_trigger_cycles = rise;
    s_paced_started = 1U;
    s_conv_pending = 1U;
    return true;
}

static bool ADC_WaitConversionDone(uint64_t *end_cycles)
{
    uint32_t timeout;
    for (timeout = 0U; (timeout < ADC_BUSY_TIMEOUT_LOOPS) &&
                       (ADC_BUSY_Level() != 0U); timeout++)
    {
        Pulse_Poll();
    }
    if (timeout == ADC_BUSY_TIMEOUT_LOOPS)
    {
        LOGGER_ERROR_PRINTF("ERROR: AD7616 BUSY did not fall\r\n");
        return false;
    }
    if (timeout == 0U) { g_adc_busy_already_low++; }
    *end_cycles = ADC_DWT_NowCycles();
    return true;
}

static bool ADC_SPI_ReadFrameWords(uint32_t *words)
{
    uint32_t pairs = g_cfg.channel_pairs;
    uint32_t tx_sent = 0U;
    uint32_t rx_got = 0U;
    uint32_t start = DWT->CYCCNT;

    if (LPSPI_GetRxFifoCount(ADC_SPI) != 0U)
    {
        ADC_SPI_Recover();
    }

    while (rx_got < pairs)
    {
        Pulse_Poll();
        if ((tx_sent < pairs) &&
            ((tx_sent - rx_got) < s_spi_fifo_depth) &&
            (LPSPI_GetTxFifoCount(ADC_SPI) < s_spi_fifo_depth))
        {
            LPSPI_WriteData(ADC_SPI, 0U);
            tx_sent++;
        }
        if (LPSPI_GetRxFifoCount(ADC_SPI) != 0U)
        {
            words[rx_got] = LPSPI_ReadData(ADC_SPI);
            rx_got++;
        }
        else if ((uint32_t)(DWT->CYCCNT - start) > s_spi_frame_timeout_cycles)
        {
            ADC_SPI_Recover();
            LOGGER_ERROR_PRINTF("ERROR: LPSPI3 burst read timeout (tx=%u rx=%u); LPSPI3 reset\r\n",
                                (unsigned int)tx_sent, (unsigned int)rx_got);
            return false;
        }
    }
    return true;
}

typedef struct
{
    volatile uint32_t CH_CSR;          /* 0x00 */
    volatile uint32_t CH_ES;           /* 0x04 */
    volatile uint32_t CH_INT;          /* 0x08 */
    volatile uint32_t CH_SBR;          /* 0x0C */
    volatile uint32_t CH_PRI;          /* 0x10 */
    volatile uint32_t CH_MUX;          /* 0x14 */
    volatile uint16_t CH_MATTR;        /* 0x18 */
    uint8_t           reserved0[6];
    volatile uint32_t SADDR;           /* 0x20 */
    volatile uint16_t SOFF;            /* 0x24 */
    volatile uint16_t ATTR;            /* 0x26 */
    volatile uint32_t NBYTES_MLOFFNO;  /* 0x28 */
    volatile uint32_t SLAST_SDA;       /* 0x2C */
    volatile uint32_t DADDR;           /* 0x30 */
    volatile uint16_t DOFF;            /* 0x34 */
    volatile uint16_t CITER_ELINKNO;   /* 0x36 */
    volatile uint32_t DLAST_SGA;       /* 0x38 */
    volatile uint16_t CSR;             /* 0x3C */
    volatile uint16_t BITER_ELINKNO;   /* 0x3E */
} adc_edma_channel_t;
typedef char adc_edma_channel_layout_check[
    ((offsetof(adc_edma_channel_t, SADDR) == 0x20U) &&
     (offsetof(adc_edma_channel_t, BITER_ELINKNO) == 0x3EU) &&
     (sizeof(adc_edma_channel_t) == 0x40U)) ? 1 : -1];
#define ADC_EDMA2_CH_OFFSET   (0x10000UL)
#define ADC_EDMA2_CH_STRIDE   (0x8000UL)
#define ADC_EDMA_CH(ch) \
    ((adc_edma_channel_t *)((uintptr_t)LOGGER_DMA_BASE + ADC_EDMA2_CH_OFFSET + \
                            ((uintptr_t)(ch) * ADC_EDMA2_CH_STRIDE)))

/*******************************************************************************
- eDMA2 (DMA4) single-trigger burst read (capture_mode == 1)
 ******************************************************************************/

static uint32_t ADC_SPI_StartDmaBurst(void);
static bool ADC_SPI_FinishDmaBurst(uint32_t start, uint32_t *words);

static void Logger_DMA_ControllerInit(void)
{
    if (g_dma_controller_initialized != 0U) { return; }
    LOGGER_DIAG_PRINTF("M33: [dma-init 1] EDMA_Init (eDMA2 controller)\r\n");
    EDMA_GetDefaultConfig(&g_dma_controller_config);
    g_dma_controller_config.enableHaltOnError = false;
    EDMA_Init(LOGGER_DMA_BASE, &g_dma_controller_config);
    g_dma_controller_initialized = 1U;
}

static uint32_t Logger_DdrCpuToDmaAddress(uintptr_t address)
{
    if ((address >= 0xD0000000UL) && (address < 0xE0000000UL))
    {
        return (uint32_t)(address - LOGGER_DDR_ALIAS_DELTA);
    }
    return (uint32_t)address;
}

static void ADC_SPI_DmaAttach(void)
{
    LPSPI_SetFifoWatermarks(ADC_SPI, 0U, g_cfg.channel_pairs - 1U);
    LPSPI_EnableDMA(ADC_SPI, (uint32_t)kLPSPI_TxDmaEnable | (uint32_t)kLPSPI_RxDmaEnable);
}

static void ADC_SPI_DmaDetach(void)
{
    ADC_EDMA_CH(ADC_SPI_DMA_RX_CHANNEL)->CH_CSR = 0U;
    ADC_EDMA_CH(ADC_SPI_DMA_TX_CHANNEL)->CH_CSR = 0U;
    LPSPI_DisableDMA(ADC_SPI, (uint32_t)kLPSPI_TxDmaEnable | (uint32_t)kLPSPI_RxDmaEnable);
}

static void ADC_SPI_DMA_ProgramChannel(uint32_t channel, int32_t request,
                                       uint32_t src, uint16_t soff, uint32_t slast,
                                       uint32_t dst, uint16_t doff, uint32_t dlast)
{
    uint32_t frame_bytes = 4U * g_cfg.channel_pairs;
    ADC_EDMA_CH(channel)->CH_CSR = DMA4_CH_CSR_DONE_MASK;
    ADC_EDMA_CH(channel)->CH_ES  = DMA4_CH_ES_ERR_MASK;
    ADC_EDMA_CH(channel)->CH_INT = DMA4_CH_INT_INT_MASK;
    ADC_EDMA_CH(channel)->CH_MUX = 0U;
    ADC_EDMA_CH(channel)->CH_MUX = DMA4_CH_MUX_SRC((uint32_t)request);
    ADC_EDMA_CH(channel)->SADDR = src;
    ADC_EDMA_CH(channel)->SOFF = soff;
    ADC_EDMA_CH(channel)->ATTR = (uint16_t)(DMA4_ATTR_SSIZE(2U) | DMA4_ATTR_DSIZE(2U));
    ADC_EDMA_CH(channel)->NBYTES_MLOFFNO = DMA4_NBYTES_MLOFFNO_NBYTES(frame_bytes);
    ADC_EDMA_CH(channel)->SLAST_SDA = slast;
    ADC_EDMA_CH(channel)->DADDR = dst;
    ADC_EDMA_CH(channel)->DOFF = doff;
    ADC_EDMA_CH(channel)->CITER_ELINKNO = DMA4_CITER_ELINKNO_CITER(1U);
    ADC_EDMA_CH(channel)->DLAST_SGA = dlast;
    ADC_EDMA_CH(channel)->BITER_ELINKNO = DMA4_BITER_ELINKNO_BITER(1U);
    ADC_EDMA_CH(channel)->CSR = DMA4_CSR_DREQ_MASK;
}

static void ADC_SPI_DMA_ProgramChannels(void)
{
    const uint32_t frame_bytes = 4U * g_cfg.channel_pairs;
    uint32_t rx_dst = Logger_DdrCpuToDmaAddress((uintptr_t)LOGGER_DDR_RX_SCRATCH_ADDR);
    uint32_t tx_src = Logger_DdrCpuToDmaAddress((uintptr_t)LOGGER_DDR_TX_ZERO_ADDR);

    ADC_SPI_DMA_ProgramChannel(ADC_SPI_DMA_RX_CHANNEL, (int32_t)kDma4RequestMuxLPSPI3Rx,
                               LPSPI_GetRxRegisterAddress(ADC_SPI), 0U, 0U,
                               rx_dst, 4U, (uint32_t)(-(int32_t)frame_bytes));
    ADC_SPI_DMA_ProgramChannel(ADC_SPI_DMA_TX_CHANNEL, (int32_t)kDma4RequestMuxLPSPI3Tx,
                               tx_src, 0U, 0U,
                               LPSPI_GetTxRegisterAddress(ADC_SPI), 0U, 0U);
}

static void ADC_SPI_DMA_Init(void)
{
    ADC_SPI_DMA_ProgramChannels();
    LPSPI_FlushFifo(ADC_SPI, true, true);
    LPSPI_ClearStatusFlags(ADC_SPI, (uint32_t)kLPSPI_AllStatusFlag);
    ADC_SPI_DmaAttach();

    /* Warm-up dummy burst to clear the first-transfer startup glitch before Row 1. */
    {
        uint32_t dummy_words[ADC_MAX_CHANNEL_PAIRS];
        uint32_t dummy_start;

        (void)ADC_Convert(NULL, NULL);
        dummy_start = ADC_SPI_StartDmaBurst();
        (void)ADC_SPI_FinishDmaBurst(dummy_start, dummy_words);
        SDK_DelayAtLeastUs(50U, SystemCoreClock);

        ADC_EDMA_CH(ADC_SPI_DMA_RX_CHANNEL)->CH_CSR = 0U;
        ADC_EDMA_CH(ADC_SPI_DMA_TX_CHANNEL)->CH_CSR = 0U;
        ADC_SPI->CR = LPSPI_CR_RST_MASK;
        ADC_SPI->CR = 0U;
        ADC_SPI_InitForSampling();
        ADC_SPI_DMA_ProgramChannels();
        ADC_SPI_DmaAttach();
    }

    LOGGER_DIAG_PRINTF("M33: eDMA2 RX ch %u / TX ch %u ready (%u-byte single-trigger burst, overlapped)\r\n",
                       (unsigned int)ADC_SPI_DMA_RX_CHANNEL,
                       (unsigned int)ADC_SPI_DMA_TX_CHANNEL,
                       (unsigned int)(4U * g_cfg.channel_pairs));
}

static void ADC_SPI_DMA_Abort(const char *reason)
{
    uint32_t rx_es = ADC_EDMA_CH(ADC_SPI_DMA_RX_CHANNEL)->CH_ES;
    uint32_t tx_es = ADC_EDMA_CH(ADC_SPI_DMA_TX_CHANNEL)->CH_ES;
    uint32_t rx_left = ADC_EDMA_CH(ADC_SPI_DMA_RX_CHANNEL)->CITER_ELINKNO;
    uint32_t tx_left = ADC_EDMA_CH(ADC_SPI_DMA_TX_CHANNEL)->CITER_ELINKNO;

    ADC_EDMA_CH(ADC_SPI_DMA_RX_CHANNEL)->CH_CSR = 0U;
    ADC_EDMA_CH(ADC_SPI_DMA_TX_CHANNEL)->CH_CSR = 0U;
    ADC_SPI_DMA_ProgramChannels();
    ADC_SPI_Recover();
    g_adc_dma_errors++;
    LOGGER_ERROR_PRINTF("ERROR: eDMA burst %s (RX ES=0x%08X left=%u, TX ES=0x%08X left=%u); channels reloaded\r\n",
                        reason, (unsigned int)rx_es, (unsigned int)rx_left,
                        (unsigned int)tx_es, (unsigned int)tx_left);
}

static uint32_t ADC_SPI_StartDmaBurst(void)
{
    if (((ADC_EDMA_CH(ADC_SPI_DMA_RX_CHANNEL)->CH_MUX & DMA4_CH_MUX_SRC_MASK) !=
         (uint32_t)kDma4RequestMuxLPSPI3Rx) ||
        ((ADC_EDMA_CH(ADC_SPI_DMA_TX_CHANNEL)->CH_MUX & DMA4_CH_MUX_SRC_MASK) !=
         (uint32_t)kDma4RequestMuxLPSPI3Tx))
    {
        ADC_SPI_DMA_ProgramChannels();
        g_adc_dma_mux_restores++;
    }
    if (LPSPI_GetRxFifoCount(ADC_SPI) != 0U)
    {
        ADC_EDMA_CH(ADC_SPI_DMA_RX_CHANNEL)->CH_CSR = 0U;
        ADC_EDMA_CH(ADC_SPI_DMA_TX_CHANNEL)->CH_CSR = 0U;
        ADC_SPI_DMA_ProgramChannels();
        ADC_SPI_Recover();
    }

    ADC_EDMA_CH(ADC_SPI_DMA_RX_CHANNEL)->CH_CSR = DMA4_CH_CSR_DONE_MASK;
    ADC_EDMA_CH(ADC_SPI_DMA_TX_CHANNEL)->CH_CSR = DMA4_CH_CSR_DONE_MASK;
    ADC_EDMA_CH(ADC_SPI_DMA_RX_CHANNEL)->CH_CSR = DMA4_CH_CSR_ERQ_MASK;
    ADC_EDMA_CH(ADC_SPI_DMA_TX_CHANNEL)->CH_CSR = DMA4_CH_CSR_ERQ_MASK;
    return DWT->CYCCNT;
}

static bool ADC_SPI_FinishDmaBurst(uint32_t start, uint32_t *words)
{
    uint32_t i;
    uint32_t pairs = g_cfg.channel_pairs;
    const volatile uint32_t *scratch =
        (const volatile uint32_t *)(uintptr_t)LOGGER_DDR_RX_SCRATCH_ADDR;

    while (((ADC_EDMA_CH(ADC_SPI_DMA_RX_CHANNEL)->CH_CSR & DMA4_CH_CSR_DONE_MASK) == 0U) ||
           ((ADC_EDMA_CH(ADC_SPI_DMA_TX_CHANNEL)->CH_CSR & DMA4_CH_CSR_DONE_MASK) == 0U))
    {
        Pulse_Poll();
        if (((ADC_EDMA_CH(ADC_SPI_DMA_RX_CHANNEL)->CH_ES |
              ADC_EDMA_CH(ADC_SPI_DMA_TX_CHANNEL)->CH_ES) & DMA4_CH_ES_ERR_MASK) != 0U)
        {
            ADC_SPI_DMA_Abort("error");
            return false;
        }
        if ((uint32_t)(DWT->CYCCNT - start) > s_spi_frame_timeout_cycles)
        {
            ADC_SPI_DMA_Abort("timeout");
            return false;
        }
    }

    XCACHE_InvalidateCacheByRange((uint32_t)LOGGER_DDR_RX_SCRATCH_ADDR, 64U);
    __DSB();
    for (i = 0U; i < pairs; i++)
    {
        words[i] = scratch[i];
    }
    return true;
}

/*******************************************************************************
- ADC capture and buffer sealing
 ******************************************************************************/

static void ADC_SealBuffer(uint32_t buffer_index)
{
    uint32_t free_buffer;
    uint32_t record_count;
    uint32_t cleaned_count;
    uint32_t crc;
    volatile logger_shared_descriptor_t *descriptor;

    uint32_t seal_start_cycles = DWT->CYCCNT;
    uint32_t seal_cycles;

    if (buffer_index >= LOGGER_CAPTURE_BUFFER_COUNT) { return; }
    record_count = g_capture_buffers[buffer_index].count;
    if (record_count == 0U) { return; }

    cleaned_count = g_capture_buffers[buffer_index].cleaned_count;
    if (record_count > cleaned_count)
    {
        uint32_t tail_records = record_count - cleaned_count;
        Capture_CleanPayloadRange(
            (uint32_t)(uintptr_t)&g_capture_buffers[buffer_index].records[cleaned_count],
            tail_records * (uint32_t)sizeof(adc_measurement_t));
        g_capture_buffers[buffer_index].cleaned_count = record_count;
    }
    __DSB();
    crc = ~g_capture_buffers[buffer_index].crc_state;

    g_capture_buffers[buffer_index].batch_id = g_next_batch_id++;
    g_capture_buffers[buffer_index].ready_notified = 0U;
    descriptor = Capture_GetDescriptor(buffer_index);
    descriptor->magic = LOGGER_SHARED_CONTROL_MAGIC;
    descriptor->version = LOGGER_SHARED_CONTROL_VERSION;
    descriptor->sequence = g_capture_buffers[buffer_index].batch_id;
    descriptor->record_count = record_count;
    descriptor->record_size = (uint32_t)sizeof(adc_measurement_t);
    descriptor->data_crc32 = crc;
    descriptor->reserved = 0U;
    __DMB();
    descriptor->state = LOGGER_SHARED_STATE_READY;
    __DSB();
    Capture_CleanDescriptor(buffer_index);

    g_capture_buffers[buffer_index].state = (uint32_t)BUFFER_READY;
    __DMB();
    g_active_buffer = LOGGER_INVALID_BUFFER;
    g_adc_queued_batches++;

    free_buffer = Capture_FindFreeBuffer();
    if (free_buffer != LOGGER_INVALID_BUFFER)
    {
        Capture_ActivateBuffer(free_buffer);
    }
    else
    {
        g_adc_starvation_events++;
    }

    seal_cycles = DWT->CYCCNT - seal_start_cycles;
    if (seal_cycles > g_seal_max_cycles) { g_seal_max_cycles = seal_cycles; }
    g_seal_count++;

    LOGGER_EVENT_PRINTF("M33: shared DDR READY seq=%u buf=%u records=%u crc=0x%08X\r\n",
                        (unsigned int)g_capture_buffers[buffer_index].batch_id,
                        (unsigned int)buffer_index,
                        (unsigned int)record_count,
                        (unsigned int)crc);
}

static void ADC_StoreSample(uint32_t active, const adc_measurement_t *sample)
{
    uint32_t count = g_capture_buffers[active].count;
    uint32_t new_count;
    uint32_t cleaned_count;
    adc_measurement_t *slot;
    uint64_t start = sample->start_timestamp;

    if (count >= g_cfg.records_per_buffer)
    {
        ADC_SealBuffer(active);
        g_adc_samples_dropped++;
        return;
    }

    g_capture_buffers[active].crc_state = Logger_Crc32Update(
        g_capture_buffers[active].crc_state,
        (const uint8_t *)(const void *)sample,
        (uint32_t)sizeof(adc_measurement_t));
    slot = &g_capture_buffers[active].records[count];
    *slot = *sample;

    new_count = count + 1U;
    cleaned_count = g_capture_buffers[active].cleaned_count;
    if ((new_count - cleaned_count) >= LOGGER_CACHE_CLEAN_BATCH_RECORDS)
    {
        Capture_CleanPayloadRange(
            (uint32_t)(uintptr_t)&g_capture_buffers[active].records[cleaned_count],
            (new_count - cleaned_count) * (uint32_t)sizeof(adc_measurement_t));
        g_capture_buffers[active].cleaned_count = new_count;
    }

    g_capture_buffers[active].count = new_count;
    g_adc_samples_captured++;

    if (g_period_samples != 0U)
    {
        uint64_t period = start - g_period_last_start;
        if (period < g_period_min_cycles) { g_period_min_cycles = period; }
        if (period > g_period_max_cycles) { g_period_max_cycles = period; }
    }
    else
    {
        g_period_first_start = start;
    }
    g_period_last_start = start;
    g_period_samples++;

    if (new_count >= g_cfg.records_per_buffer)
    {
        ADC_SealBuffer(active);
    }
}

static void ADC_FlushPrevSample(void)
{
    uint32_t active;
    uint32_t i;
    uint32_t pairs = g_cfg.channel_pairs;
    adc_measurement_t sample;

    if (s_prev_valid == 0U) { return; }
    s_prev_valid = 0U;

    active = g_active_buffer;
    if ((active >= LOGGER_CAPTURE_BUFFER_COUNT) ||
        (g_capture_buffers[active].state != (uint32_t)BUFFER_ACTIVE))
    {
        g_adc_samples_dropped++;
        return;
    }

    sample.start_timestamp = s_prev_start_cycles;
    sample.end_timestamp = s_prev_end_cycles;
    for (i = 0U; i < pairs; i++)
    {
        sample.samples[2U * i]        = (int16_t)(uint16_t)(s_prev_words[i] >> 16U);
        sample.samples[(2U * i) + 1U] = (int16_t)(uint16_t)(s_prev_words[i] & 0xFFFFU);
    }
    for (i = 2U * pairs; i < (2U * ADC_MAX_CHANNEL_PAIRS); i++)
    {
        sample.samples[i] = 0;
    }
    ADC_StoreSample(active, &sample);
}

static void ADC_CaptureOne_Dma(void)
{
    uint32_t active;
    uint32_t dma_start;
    uint64_t start_cycles;
    uint64_t end_cycles;

    active = g_active_buffer;
    if ((active >= LOGGER_CAPTURE_BUFFER_COUNT) ||
        (g_capture_buffers[active].state != (uint32_t)BUFFER_ACTIVE))
    {
        if (s_prev_valid != 0U)
        {
            s_prev_valid = 0U;
            g_adc_samples_dropped++;
        }
        if (s_conv_pending != 0U)
        {
            s_conv_pending = 0U;
            g_adc_samples_dropped++;
        }
        return;
    }

    if (s_conv_pending == 0U)
    {
        ADC_FlushPrevSample();
        if ((g_active_buffer < LOGGER_CAPTURE_BUFFER_COUNT) &&
            (g_capture_buffers[g_active_buffer].state == (uint32_t)BUFFER_ACTIVE))
        {
            if (!ADC_TriggerConversion()) { g_adc_acquisition_errors++; }
        }
        return;
    }

    if (!ADC_WaitConversionDone(&end_cycles))
    {
        s_conv_pending = 0U;
        g_adc_acquisition_errors++;
        return;
    }
    s_conv_pending = 0U;
    start_cycles = s_conv_start_cycles;

    dma_start = ADC_SPI_StartDmaBurst();
    ADC_FlushPrevSample();

    if (!ADC_SPI_FinishDmaBurst(dma_start, s_prev_words))
    {
        g_adc_acquisition_errors++;
        return;
    }

    s_prev_start_cycles = start_cycles;
    s_prev_end_cycles = end_cycles;
    s_prev_valid = 1U;

    if ((g_active_buffer < LOGGER_CAPTURE_BUFFER_COUNT) &&
        (g_capture_buffers[g_active_buffer].state == (uint32_t)BUFFER_ACTIVE))
    {
        if (!ADC_TriggerConversion()) { g_adc_acquisition_errors++; }
    }
}

static void ADC_CaptureOne_Cpu(void)
{
    uint32_t active;
    uint32_t i;
    uint32_t pairs = g_cfg.channel_pairs;
    uint64_t end_cycles;
    uint32_t words[ADC_MAX_CHANNEL_PAIRS];
    adc_measurement_t sample;

    active = g_active_buffer;
    if ((active >= LOGGER_CAPTURE_BUFFER_COUNT) ||
        (g_capture_buffers[active].state != (uint32_t)BUFFER_ACTIVE))
    {
        if (s_conv_pending != 0U)
        {
            s_conv_pending = 0U;
            g_adc_samples_dropped++;
        }
        return;
    }

    if (s_conv_pending == 0U)
    {
        if (!ADC_TriggerConversion()) { g_adc_acquisition_errors++; }
        return;
    }

    if (!ADC_WaitConversionDone(&end_cycles))
    {
        s_conv_pending = 0U;
        g_adc_acquisition_errors++;
        return;
    }
    s_conv_pending = 0U;
    sample.start_timestamp = s_conv_start_cycles;
    sample.end_timestamp = end_cycles;

    if (!ADC_SPI_ReadFrameWords(words))
    {
        g_adc_acquisition_errors++;
        return;
    }

    if (!ADC_TriggerConversion()) { g_adc_acquisition_errors++; }

    for (i = 0U; i < pairs; i++)
    {
        sample.samples[2U * i]        = (int16_t)(uint16_t)(words[i] >> 16U);
        sample.samples[(2U * i) + 1U] = (int16_t)(uint16_t)(words[i] & 0xFFFFU);
    }
    for (i = 2U * pairs; i < (2U * ADC_MAX_CHANNEL_PAIRS); i++)
    {
        sample.samples[i] = 0;
    }

    ADC_StoreSample(active, &sample);
}

static void ADC_CaptureOne(void)
{
    if (g_adc_capture_enabled == 0U) { return; }
    if (g_cfg.capture_mode == 1U)
    {
        ADC_CaptureOne_Dma();
    }
    else
    {
        ADC_CaptureOne_Cpu();
    }
}

static void ADC_AbortPending(void)
{
    s_conv_pending = 0U;
    s_paced_started = 0U;
    if (g_cfg.capture_mode == 1U)
    {
        ADC_FlushPrevSample();
    }
    else
    {
        s_prev_valid = 0U;
    }
}

/*******************************************************************************
- Runtime configuration validation, application, and CONFIG_ACK
 ******************************************************************************/

static uint32_t Logger_ValidateConfig(logger_runtime_config_t *cfg)
{
    uint8_t os_code = 0U;
    uint32_t os_canonical = 0U;

    if (cfg->version != LOGGER_CFG_VERSION)
    {
        return LOGGER_CFG_STATUS_ERR_VERSION;
    }
    if ((cfg->channel_pairs < 1U) || (cfg->channel_pairs > ADC_MAX_CHANNEL_PAIRS))
    {
        return LOGGER_CFG_STATUS_ERR_PAIRS;
    }
    if ((cfg->input_range_mv != 2500U) &&
        (cfg->input_range_mv != 5000U) &&
        (cfg->input_range_mv != 10000U))
    {
        return LOGGER_CFG_STATUS_ERR_RANGE;
    }
    if (!ADC_OversamplingToCode(cfg->oversampling, &os_code, &os_canonical))
    {
        return LOGGER_CFG_STATUS_ERR_OVERSAMPLING;
    }
    cfg->oversampling = os_canonical;
    if (cfg->sample_rate_hz > ADC_MAX_SAMPLE_RATE_HZ)
    {
        return LOGGER_CFG_STATUS_ERR_SAMPLE_RATE;
    }
    if ((cfg->spi_baud_hz < ADC_MIN_SPI_BAUD_HZ) ||
        (cfg->spi_baud_hz > ADC_MAX_SPI_BAUD_HZ))
    {
        return LOGGER_CFG_STATUS_ERR_SPI_BAUD;
    }
    if (cfg->capture_mode > 1U)
    {
        return LOGGER_CFG_STATUS_ERR_CAPTURE_MODE;
    }
    if ((cfg->records_per_buffer == 0U) ||
        (cfg->records_per_buffer > LOGGER_CAPTURE_BUFFER_RECORDS))
    {
        return LOGGER_CFG_STATUS_ERR_BUFFER_RECORDS;
    }
    if ((cfg->inactivity_timeout_ms != 0U) &&
        ((cfg->inactivity_timeout_ms < LOGGER_MIN_INACTIVITY_TIMEOUT_MS) ||
         (cfg->inactivity_timeout_ms > LOGGER_MAX_INACTIVITY_TIMEOUT_MS)))
    {
        return LOGGER_CFG_STATUS_ERR_INACTIVITY_MS;
    }
    {
        uint32_t i;
        uint32_t seen_mask = 0U;
        uint32_t canonical_map = 0U;
        for (i = 0U; i < cfg->channel_pairs; i++)
        {
            uint32_t pair_id = (cfg->channel_map >> (4U * i)) & 0x0FU;
            if (pair_id >= ADC_MAX_CHANNEL_PAIRS)
            {
                return LOGGER_CFG_STATUS_ERR_CHANNEL_MAP;
            }
            if ((seen_mask & (1U << pair_id)) != 0U)
            {
                return LOGGER_CFG_STATUS_ERR_CHANNEL_MAP;
            }
            seen_mask |= (1U << pair_id);
            canonical_map |= (pair_id << (4U * i));
        }
        for (i = cfg->channel_pairs; i < ADC_MAX_CHANNEL_PAIRS; i++)
        {
            if (((cfg->channel_map >> (4U * i)) & 0x0FU) != 0U)
            {
                return LOGGER_CFG_STATUS_ERR_CHANNEL_MAP;
            }
        }
        cfg->channel_map = canonical_map;
    }
    cfg->flags &= LOGGER_CFG_FLAG_QUIET_CAPTURE;
    return LOGGER_CFG_STATUS_OK;
}

static void Logger_PrintActiveConfig(const char *tag)
{
    uint32_t i;
    LOGGER_DIAG_PRINTF("M33: [%s] pairs=%u [", tag, (unsigned int)g_cfg.channel_pairs);
    for (i = 0U; i < g_cfg.channel_pairs; i++)
    {
        uint32_t pair_id = (g_cfg.channel_map >> (4U * i)) & 0x0FU;
        LOGGER_DIAG_PRINTF("%sA%u/B%u", (i != 0U) ? "," : "",
                           (unsigned int)pair_id, (unsigned int)pair_id);
    }
    LOGGER_DIAG_PRINTF("] range=+/-%u mV OSR=%u rate=%u Hz SPI=%u Hz mode=%s buf=%u inact=%u ms quiet=%u\r\n",
                       (unsigned int)g_cfg.input_range_mv,
                       (unsigned int)g_cfg.oversampling,
                       (unsigned int)g_cfg.sample_rate_hz,
                       (unsigned int)g_cfg.spi_baud_hz,
                       (g_cfg.capture_mode == 1U) ? "eDMA2" : "CPU-FIFO",
                       (unsigned int)g_cfg.records_per_buffer,
                       (unsigned int)g_cfg.inactivity_timeout_ms,
                       (unsigned int)g_quiet_during_capture);
}

static bool Logger_ApplyHardwareConfig(void)
{
    if (g_dma_controller_initialized != 0U)
    {
        ADC_SPI_DmaDetach();
    }
    ADC_SPI->CR = LPSPI_CR_RST_MASK;
    ADC_SPI->CR = 0U;
    ADC_SPI_Init();

    if (!ADC_Setup())
    {
        return false;
    }

    ADC_UpdateTimingParameters();
    ADC_SPI_InitForSampling();

    s_conv_pending = 0U;
    s_prev_valid = 0U;
    s_paced_started = 0U;

    if (g_cfg.capture_mode == 1U)
    {
        Logger_DMA_ControllerInit();
        ADC_SPI_DMA_Init();
    }
    return true;
}

static void RPMsg_SendConfigAck(uint32_t status_code)
{
    uint8_t packet[sizeof(logger_header_t) + sizeof(logger_runtime_config_t)] __attribute__((aligned(4)));
    logger_header_t header;

    if ((g_linux_ready == 0U) || (g_rpmsg == NULL) || (g_endpoint == NULL)) { return; }

    memset(&header, 0, sizeof(header));
    header.magic = LOGGER_MAGIC;
    header.type = LOGGER_MSG_CONFIG_ACK;
    header.payload_length = (uint32_t)sizeof(logger_runtime_config_t);
    header.flags = status_code;
    memcpy(packet, &header, sizeof(header));
    memcpy(packet + sizeof(header), &g_cfg, sizeof(g_cfg));
    header.crc32 = Logger_Crc32(packet, (uint32_t)sizeof(packet));
    memcpy(packet, &header, sizeof(header));

    (void)rpmsg_lite_send(g_rpmsg, g_endpoint, g_linux_address,
                          (char *)packet, (uint32_t)sizeof(packet), RL_BLOCK);
}

static void RPMsg_ProcessConfigRequest(void)
{
    logger_runtime_config_t req;
    logger_runtime_config_t saved_cfg;
    uint32_t status;

    if (g_config_req_pending == 0U) { return; }
    req = g_pending_cfg;
    g_config_req_pending = 0U;
    __DMB();

    if (g_adc_capture_enabled != 0U)
    {
        LOGGER_ERROR_PRINTF("M33: CONFIG_SET rejected (capture active)\r\n");
        RPMsg_SendConfigAck(LOGGER_CFG_STATUS_ERR_BUSY);
        return;
    }

    status = Logger_ValidateConfig(&req);
    if (status != LOGGER_CFG_STATUS_OK)
    {
        LOGGER_ERROR_PRINTF("M33: CONFIG_SET rejected (validation err=%u)\r\n",
                            (unsigned int)status);
        RPMsg_SendConfigAck(status);
        return;
    }

    saved_cfg = g_cfg;
    g_cfg = req;

    Capture_InitBuffers();

    if (!Logger_ApplyHardwareConfig())
    {
        LOGGER_ERROR_PRINTF("M33: CONFIG_SET hardware setup failed; restoring previous config\r\n");
        g_cfg = saved_cfg;
        (void)Logger_ApplyHardwareConfig();
        RPMsg_SendConfigAck(LOGGER_CFG_STATUS_ERR_HARDWARE);
        return;
    }

    Logger_PrintActiveConfig("CONFIG_SET applied");
    RPMsg_SendConfigAck(LOGGER_CFG_STATUS_OK);
}

#if LOGGER_ENABLE_DIAGNOSTIC_PRINTS
static void Debug_PrintSessionSummary(void)
{
    LOGGER_DIAG_PRINTF("[SESSION %u] Samples=%u | Buffers=%u (longest seal=%u us) | P1 pulses=%u | P2 pulses=%u | Pulse drops=%u\r\n",
                       (unsigned int)g_session_id,
                       (unsigned int)g_adc_samples_captured,
                       (unsigned int)g_seal_count,
                       (unsigned int)(g_seal_max_cycles / (SystemCoreClock / 1000000U)),
                       (unsigned int)g_pulse_p1_count,
                       (unsigned int)g_pulse_p2_count,
                       (unsigned int)g_pulse_dropped);
    if ((g_period_samples > 1U) && (s_dwt_clock_hz != 0U))
    {
        uint64_t span = g_period_last_start - g_period_first_start;
        uint32_t cycles_per_us = s_dwt_clock_hz / 1000000U;
        uint64_t rate_x100 = 0ULL;
        if (span != 0ULL)
        {
            rate_x100 = ((uint64_t)(g_period_samples - 1U) * (uint64_t)s_dwt_clock_hz * 100ULL) / span;
        }
        if (cycles_per_us == 0U) { cycles_per_us = 1U; }
        {
            uint64_t avg_x100 = (span * 100ULL) / ((uint64_t)(g_period_samples - 1U) * cycles_per_us);
            uint64_t min_x100 = (g_period_min_cycles * 100ULL) / cycles_per_us;
            uint64_t max_x100 = (g_period_max_cycles * 100ULL) / cycles_per_us;
            LOGGER_DIAG_PRINTF("[ADC] Effective rate: %u.%02u samples/s over %u samples\r\n",
                               (unsigned int)(rate_x100 / 100ULL), (unsigned int)(rate_x100 % 100ULL),
                               (unsigned int)g_period_samples);
            LOGGER_DIAG_PRINTF("[ADC] Sample period (start-to-start) min/avg/max: %u.%02u / %u.%02u / %u.%02u us\r\n",
                               (unsigned int)(min_x100 / 100ULL), (unsigned int)(min_x100 % 100ULL),
                               (unsigned int)(avg_x100 / 100ULL), (unsigned int)(avg_x100 % 100ULL),
                               (unsigned int)(max_x100 / 100ULL), (unsigned int)(max_x100 % 100ULL));
        }
    }
    if (s_dwt_clock_hz != 0U)
    {
        uint32_t acq_end_sec = 0U;
        uint32_t acq_end_us = 0U;
        uint32_t last_p_sec = 0U;
        uint32_t last_p_us = 0U;
        uint64_t acq_elapsed = (g_session_end_cycles >= g_session_start_cycles) ?
                               (g_session_end_cycles - g_session_start_cycles) : 0ULL;
        uint64_t last_p_elapsed = (g_last_falling_edge_cycles >= g_session_start_cycles) ?
                                  (g_last_falling_edge_cycles - g_session_start_cycles) : 0ULL;

        Debug_CyclesToSecUs(acq_elapsed, &acq_end_sec, &acq_end_us);
        Debug_CyclesToSecUs(last_p_elapsed, &last_p_sec, &last_p_us);

        LOGGER_DIAG_PRINTF("[TIMING] Acquisition : start=0.000000 s | end=%u.%06u s | elapsed=%u.%06u s\r\n",
                           (unsigned int)acq_end_sec, (unsigned int)acq_end_us,
                           (unsigned int)acq_end_sec, (unsigned int)acq_end_us);
        if (g_start_pulse_pin_id != 0U)
        {
            LOGGER_DIAG_PRINTF("[TIMING] Start pulse (P%u): start=0.000000 s\r\n",
                               (unsigned int)g_start_pulse_pin_id);
        }
        if (g_last_falling_edge_pin_id != 0U)
        {
            LOGGER_DIAG_PRINTF("[TIMING] Last pulse  (P%u): start=%u.%06u s\r\n",
                               (unsigned int)g_last_falling_edge_pin_id,
                               (unsigned int)last_p_sec, (unsigned int)last_p_us);
        }
    }
    LOGGER_DIAG_PRINTF("[ADC] Discarded: %u; Errors: %u; LPSPI3 recoveries: %u; BUSY already low: %u; DMA errs: %u\r\n",
                       (unsigned int)g_adc_samples_dropped,
                       (unsigned int)g_adc_acquisition_errors,
                       (unsigned int)g_adc_spi_recoveries,
                       (unsigned int)g_adc_busy_already_low,
                       (unsigned int)g_adc_dma_errors);
}
#endif

/*******************************************************************************
- RPMsg receive callback
 ******************************************************************************/

static int32_t Logger_MessageCallback(
    void *payload,
    uint32_t payload_len,
    uint32_t src,
    void *priv)
{
    logger_header_t header;
    (void)priv;

    if ((payload == NULL) || (payload_len < sizeof(logger_header_t)))
    {
        return RL_RELEASE;
    }
    memcpy(&header, payload, sizeof(header));
    if (header.magic != LOGGER_MAGIC)
    {
        return RL_RELEASE;
    }

    if ((header.type == LOGGER_MSG_CONFIG_SET) &&
        (g_linux_ready != 0U) && (src == g_linux_address) &&
        (header.payload_length == sizeof(logger_runtime_config_t)) &&
        (payload_len == (sizeof(logger_header_t) + sizeof(logger_runtime_config_t))))
    {
        uint8_t verify_buf[sizeof(logger_header_t) + sizeof(logger_runtime_config_t)];
        uint32_t received_crc = header.crc32;
        uint32_t computed_crc;
        logger_header_t zero_crc_hdr = header;
        zero_crc_hdr.crc32 = 0U;
        memcpy(verify_buf, &zero_crc_hdr, sizeof(zero_crc_hdr));
        memcpy(verify_buf + sizeof(zero_crc_hdr),
               (const uint8_t *)payload + sizeof(logger_header_t),
               sizeof(logger_runtime_config_t));
        computed_crc = Logger_Crc32(verify_buf, (uint32_t)sizeof(verify_buf));
        if (computed_crc == received_crc)
        {
            memcpy(&g_pending_cfg,
                   (const uint8_t *)payload + sizeof(logger_header_t),
                   sizeof(logger_runtime_config_t));
            __DMB();
            g_config_req_pending = 1U;
        }
        return RL_RELEASE;
    }

    if ((payload_len != sizeof(logger_header_t)) ||
        (header.payload_length != 0U) ||
        (header.flags != 0U) ||
        (header.crc32 != 0U))
    {
        return RL_RELEASE;
    }

    if (header.type == LOGGER_MSG_HELLO)
    {
        if ((header.batch_id == 0U) && (header.chunk_index == 0U) &&
            (header.total_chunks == 0U) && (header.record_count == 0U))
        {
            uint32_t i;
            g_linux_address = src;
            g_time_sync_request_pending = 0U;
            g_time_sync_ready = 0U;
            if ((g_stop_ack_sent != 0U) || (g_logger_state != LOGGER_STATE_WAIT_SYNC))
            {
                g_session_reset_pending = 1U;
            }
            for (i = 0U; i < LOGGER_CAPTURE_BUFFER_COUNT; i++)
            {
                g_release_seen[i] = 0U;
                if (g_capture_buffers[i].state == (uint32_t)BUFFER_READY)
                {
                    g_capture_buffers[i].ready_notified = 0U;
                }
            }
            __DMB();
            g_scan_shared_descriptors = 1U;
            g_linux_ready = 1U;
        }
    }
    else if ((header.type == LOGGER_MSG_TIME_SYNC_REQ) &&
             (g_linux_ready != 0U) && (src == g_linux_address) &&
             (header.batch_id == 0U) && (header.chunk_index == 0U) &&
             (header.total_chunks == 0U) && (header.record_count == 0U))
    {
        g_time_sync_request_pending = 1U;
        __DMB();
    }
    else if ((header.type == LOGGER_MSG_BUFFER_RELEASE) &&
             (g_linux_ready != 0U) && (src == g_linux_address) &&
             (header.batch_id != 0U) &&
             (header.chunk_index < LOGGER_CAPTURE_BUFFER_COUNT) &&
             (header.total_chunks == LOGGER_CAPTURE_BUFFER_COUNT) &&
             (header.record_count == 0U))
    {
        uint32_t buffer_id = header.chunk_index;
        g_release_sequence[buffer_id] = header.batch_id;
        __DMB();
        g_release_seen[buffer_id] = 1U;
    }
    else if ((header.type == LOGGER_MSG_STOP) &&
             (g_linux_ready != 0U) && (src == g_linux_address) &&
             (header.batch_id == 0U) && (header.chunk_index == 0U) &&
             (header.total_chunks == 0U) && (header.record_count == 0U))
    {
        g_stop_requested = 1U;
        g_stop_ack_sent = 0U;
        __DMB();
    }
    return RL_RELEASE;
}

/*******************************************************************************
- RPMsg initialization
 ******************************************************************************/

static void RPMsg_Init(void)
{
    int32_t status;
    RPMSG_InitResourceTable();
    LOGGER_DIAG_PRINTF("M33: Initializing RPMsg...\r\n");
    g_rpmsg = rpmsg_lite_remote_init((void *)RPMSG_LITE_SHMEM_BASE,
                                     RPMSG_LITE_LINK_ID,
                                     RL_NO_FLAGS,
                                     &g_rpmsg_context);
    if (g_rpmsg == NULL)
    {
        LOGGER_ERROR_PRINTF("ERROR: RPMsg remote initialization failed\r\n");
        while (1) {}
    }
    LOGGER_DIAG_PRINTF("M33: Waiting for Linux RPMsg link...\r\n");
    rpmsg_lite_wait_for_link_up(g_rpmsg, RL_BLOCK);
    LOGGER_DIAG_PRINTF("M33: RPMsg link established\r\n");
    g_endpoint = rpmsg_lite_create_ept(g_rpmsg,
                                       LOGGER_LOCAL_EPT_ADDR,
                                       Logger_MessageCallback,
                                       NULL,
                                       &g_endpoint_context);
    if (g_endpoint == NULL)
    {
        LOGGER_ERROR_PRINTF("ERROR: RPMsg endpoint creation failed\r\n");
        while (1) {}
    }
    status = rpmsg_ns_announce(g_rpmsg, g_endpoint,
                               RPMSG_LITE_NS_ANNOUNCE_STRING,
                               RL_NS_CREATE);
    if (status != RL_SUCCESS)
    {
        LOGGER_ERROR_PRINTF("ERROR: RPMsg nameservice announcement failed\r\n");
        while (1) {}
    }
    LOGGER_DIAG_PRINTF("M33: RPMsg service announced; waiting for Linux HELLO\r\n");
}

/*******************************************************************************
- Shared-DDR ownership and RPMsg notifications (Session, Pulse, DDR)
 ******************************************************************************/

static void RPMsg_ProcessBufferReleases(void)
{
    uint32_t i;
    uint32_t scan_all = g_scan_shared_descriptors;
    g_scan_shared_descriptors = 0U;
    __DMB();
    for (i = 0U; i < LOGGER_CAPTURE_BUFFER_COUNT; i++)
    {
        uint32_t sequence;
        volatile logger_shared_descriptor_t *descriptor;
        if (g_capture_buffers[i].state != (uint32_t)BUFFER_READY)
        {
            if (g_release_seen[i] != 0U)
            {
                g_release_seen[i] = 0U;
            }
            continue;
        }
        if ((g_release_seen[i] == 0U) && (scan_all == 0U)) { continue; }

        sequence = g_capture_buffers[i].batch_id;
        Capture_InvalidateDescriptor(i);
        descriptor = Capture_GetDescriptor(i);

        if ((descriptor->magic != LOGGER_SHARED_CONTROL_MAGIC) ||
            (descriptor->version != LOGGER_SHARED_CONTROL_VERSION) ||
            (descriptor->sequence != sequence))
        {
            LOGGER_ERROR_PRINTF("ERROR: shared descriptor identity mismatch seq=%u buf=%u\r\n",
                                (unsigned int)sequence, (unsigned int)i);
            continue;
        }

        if (descriptor->state == LOGGER_SHARED_STATE_FREE)
        {
            if ((g_release_seen[i] != 0U) &&
                (g_release_sequence[i] != sequence))
            {
                g_release_seen[i] = 0U;
                LOGGER_ERROR_PRINTF("ERROR: stale BUFFER_RELEASE seq=%u buf=%u\r\n",
                                    (unsigned int)g_release_sequence[i], (unsigned int)i);
                continue;
            }
            g_release_seen[i] = 0U;
            g_capture_buffers[i].count = 0U;
            g_capture_buffers[i].cleaned_count = 0U;
            g_capture_buffers[i].batch_id = 0U;
            g_capture_buffers[i].ready_notified = 0U;
            __DMB();
            g_capture_buffers[i].state = (uint32_t)BUFFER_FREE;
            LOGGER_EVENT_PRINTF("M33: BUFFER_RELEASE verified seq=%u buf=%u\r\n",
                                (unsigned int)sequence, (unsigned int)i);

            if ((g_active_buffer == LOGGER_INVALID_BUFFER) &&
                (g_stop_requested == 0U) &&
                (g_logger_state == LOGGER_STATE_CAPTURING) &&
                (g_adc_capture_enabled != 0U))
            {
                Capture_ActivateBuffer(i);
            }
            continue;
        }

        if ((g_release_seen[i] != 0U) &&
            (g_release_sequence[i] != sequence))
        {
            g_release_seen[i] = 0U;
            LOGGER_ERROR_PRINTF("ERROR: stale BUFFER_RELEASE seq=%u buf=%u\r\n",
                                (unsigned int)g_release_sequence[i], (unsigned int)i);
        }
    }
}

static void RPMsg_SendSessionStartIfPending(void)
{
    uint8_t packet[sizeof(logger_header_t) + sizeof(uint64_t)] __attribute__((aligned(4)));
    logger_header_t header;
    int32_t status;

    if ((g_session_start_notify_pending == 0U) || (g_linux_ready == 0U) ||
        (g_rpmsg == NULL) || (g_endpoint == NULL))
    {
        return;
    }

    memset(&header, 0, sizeof(header));
    header.magic = LOGGER_MAGIC;
    header.type = LOGGER_MSG_SESSION_START;
    header.batch_id = g_session_id;
    header.payload_length = (uint32_t)sizeof(uint64_t);
    memcpy(packet, &header, sizeof(header));
    memcpy(packet + sizeof(header), &g_session_start_cycles, sizeof(g_session_start_cycles));
    header.crc32 = Logger_Crc32(packet, (uint32_t)sizeof(packet));
    memcpy(packet, &header, sizeof(header));

    status = rpmsg_lite_send(g_rpmsg, g_endpoint, g_linux_address,
                             (char *)packet, (uint32_t)sizeof(packet), RL_DONT_BLOCK);
    if (status == RL_SUCCESS)
    {
        g_session_start_notify_pending = 0U;
    }
}

static void RPMsg_SendPulseDataPackets(bool force_flush)
{
    uint8_t packet[sizeof(logger_header_t) + (PULSE_MAX_RECORDS_PER_PACKET * sizeof(pulse_record_t))]
        __attribute__((aligned(4)));
    uint32_t avail;

    if ((g_session_start_notify_pending != 0U) || (g_linux_ready == 0U) ||
        (g_rpmsg == NULL) || (g_endpoint == NULL))
    {
        return;
    }

    avail = Pulse_RingCount();
    if (avail == 0U) { return; }

    if (!force_flush && (avail < PULSE_MAX_RECORDS_PER_PACKET))
    {
        uint64_t now = ADC_DWT_NowCycles();
        if ((now - g_pulse_last_flush_cycles) < s_pulse_flush_interval_cycles)
        {
            return;
        }
    }

    while (avail > 0U)
    {
        uint32_t batch = (avail > PULSE_MAX_RECORDS_PER_PACKET) ?
                         PULSE_MAX_RECORDS_PER_PACKET : avail;
        uint32_t payload_len = batch * (uint32_t)sizeof(pulse_record_t);
        uint32_t total_len = (uint32_t)sizeof(logger_header_t) + payload_len;
        logger_header_t header;
        uint32_t i;
        int32_t status;

        memset(&header, 0, sizeof(header));
        header.magic = LOGGER_MAGIC;
        header.type = LOGGER_MSG_PULSE_DATA;
        header.batch_id = g_session_id;
        header.record_count = batch;
        header.payload_length = payload_len;
        memcpy(packet, &header, sizeof(header));
        for (i = 0U; i < batch; i++)
        {
            uint32_t idx = (g_pulse_tail + i) & PULSE_RING_MASK;
            memcpy(packet + sizeof(header) + (i * sizeof(pulse_record_t)),
                   &g_pulse_ring[idx], sizeof(pulse_record_t));
        }
        header.crc32 = Logger_Crc32(packet, total_len);
        memcpy(packet, &header, sizeof(header));

        status = rpmsg_lite_send(g_rpmsg, g_endpoint, g_linux_address,
                                 (char *)packet, total_len, RL_DONT_BLOCK);
        if (status != RL_SUCCESS)
        {
            break;
        }
        g_pulse_tail = (g_pulse_tail + batch) & PULSE_RING_MASK;
        g_pulse_last_flush_cycles = ADC_DWT_NowCycles();
        avail -= batch;
        if (!force_flush) { break; }
    }
}

static bool RPMsg_SendSessionEnd(void)
{
    logger_header_t header;
    int32_t status;

    if ((g_linux_ready == 0U) || (g_rpmsg == NULL) || (g_endpoint == NULL))
    {
        return false;
    }
    memset(&header, 0, sizeof(header));
    header.magic = LOGGER_MAGIC;
    header.type = LOGGER_MSG_SESSION_END;
    header.batch_id = g_session_id;
    status = rpmsg_lite_send(g_rpmsg, g_endpoint, g_linux_address,
                             (char *)&header, sizeof(header), RL_DONT_BLOCK);
    return (status == RL_SUCCESS);
}

static void RPMsg_SendBufferReadyNotifications(void)
{
    uint32_t i;
    if ((g_session_start_notify_pending != 0U) || (g_linux_ready == 0U) ||
        (g_time_sync_ready == 0U) || (g_rpmsg == NULL) || (g_endpoint == NULL))
    {
        return;
    }

    for (i = 0U; i < LOGGER_CAPTURE_BUFFER_COUNT; i++)
    {
        logger_header_t header;
        int32_t status;
        if ((g_capture_buffers[i].state != (uint32_t)BUFFER_READY) ||
            (g_capture_buffers[i].ready_notified != 0U))
        {
            continue;
        }
        memset(&header, 0, sizeof(header));
        header.magic = LOGGER_MAGIC;
        header.type = LOGGER_MSG_BUFFER_READY;
        header.batch_id = g_capture_buffers[i].batch_id;
        header.chunk_index = i;
        header.total_chunks = LOGGER_CAPTURE_BUFFER_COUNT;
        header.record_count = g_capture_buffers[i].count;
        status = rpmsg_lite_send(g_rpmsg, g_endpoint, g_linux_address,
                                 (char *)&header, sizeof(header), RL_DONT_BLOCK);
        if (status == RL_SUCCESS)
        {
            g_capture_buffers[i].ready_notified = 1U;
            LOGGER_EVENT_PRINTF("M33: BUFFER_READY sent seq=%u buf=%u records=%u\r\n",
                                (unsigned int)header.batch_id,
                                (unsigned int)i,
                                (unsigned int)header.record_count);
        }
    }
}

/*******************************************************************************
- Linux clock-sync response
 ******************************************************************************/

static void RPMsg_SendTimeSyncResponse(void)
{
    uint8_t packet[sizeof(logger_header_t) + 20U] __attribute__((aligned(4)));
    logger_header_t header;
    uint64_t m33_timestamp_us;
    uint64_t dwt_timestamp_cycles;
    uint32_t dwt_clock_hz;
    int32_t status;

    if ((g_time_sync_request_pending == 0U) || (g_linux_ready == 0U) ||
        (g_rpmsg == NULL) || (g_endpoint == NULL)) { return; }
    m33_timestamp_us = Timestamp_GetUs();
    dwt_timestamp_cycles = ADC_DWT_NowCycles();
    dwt_clock_hz = s_dwt_clock_hz;
    memset(&header, 0, sizeof(header));
    header.magic = LOGGER_MAGIC;
    header.type = LOGGER_MSG_TIME_SYNC_RESP;
    header.payload_length = 20U;
    memcpy(packet, &header, sizeof(header));
    memcpy(packet + sizeof(header), &m33_timestamp_us, sizeof(m33_timestamp_us));
    memcpy(packet + sizeof(header) + 8U, &dwt_timestamp_cycles,
           sizeof(dwt_timestamp_cycles));
    memcpy(packet + sizeof(header) + 16U, &dwt_clock_hz, sizeof(dwt_clock_hz));
    header.crc32 = Logger_Crc32(packet, (uint32_t)sizeof(packet));
    memcpy(packet, &header, sizeof(header));
    status = rpmsg_lite_send(g_rpmsg, g_endpoint, g_linux_address,
                             (char *)packet, (uint32_t)sizeof(packet), RL_DONT_BLOCK);
    if (status == RL_SUCCESS)
    {
        g_time_sync_request_pending = 0U;
        __DMB();
        g_time_sync_ready = 1U;
        Pulse_ArmReset();
        g_logger_state = LOGGER_STATE_ARMED;
        LOGGER_DIAG_PRINTF("M33: Time-sync complete; ARMED and waiting for falling edge on P1 (GPIO_IO21) or P2 (GPIO_IO20)\r\n");
    }
}

/*******************************************************************************
- Session sealing, drain, and graceful STOP
 ******************************************************************************/

static void Capture_SealActiveBufferForDrain(void)
{
    uint32_t active = g_active_buffer;
    if (active < LOGGER_CAPTURE_BUFFER_COUNT)
    {
        if ((g_capture_buffers[active].state == (uint32_t)BUFFER_ACTIVE) &&
            (g_capture_buffers[active].count != 0U))
        {
            ADC_SealBuffer(active);
            if (g_active_buffer < LOGGER_CAPTURE_BUFFER_COUNT)
            {
                uint32_t spare = g_active_buffer;
                volatile logger_shared_descriptor_t *spare_descriptor = Capture_GetDescriptor(spare);
                g_capture_buffers[spare].count = 0U;
                g_capture_buffers[spare].cleaned_count = 0U;
                g_capture_buffers[spare].state = (uint32_t)BUFFER_FREE;
                spare_descriptor->state = LOGGER_SHARED_STATE_FREE;
                spare_descriptor->sequence = 0U;
                spare_descriptor->record_count = 0U;
                spare_descriptor->data_crc32 = 0U;
                __DMB();
                Capture_CleanDescriptor(spare);
                g_active_buffer = LOGGER_INVALID_BUFFER;
            }
        }
        else if (g_capture_buffers[active].state == (uint32_t)BUFFER_ACTIVE)
        {
            volatile logger_shared_descriptor_t *descriptor = Capture_GetDescriptor(active);
            g_capture_buffers[active].count = 0U;
            g_capture_buffers[active].cleaned_count = 0U;
            g_capture_buffers[active].state = (uint32_t)BUFFER_FREE;
            descriptor->state = LOGGER_SHARED_STATE_FREE;
            descriptor->sequence = 0U;
            descriptor->record_count = 0U;
            descriptor->data_crc32 = 0U;
            __DMB();
            Capture_CleanDescriptor(active);
        }
    }
    g_active_buffer = LOGGER_INVALID_BUFFER;
    __DMB();
}

static uint32_t Capture_AllPendingDataDrained(void)
{
    uint32_t i;
    if (g_session_start_notify_pending != 0U) { return 0U; }
    if (Pulse_RingCount() != 0U) { return 0U; }
    if (g_active_buffer != LOGGER_INVALID_BUFFER) { return 0U; }
    for (i = 0U; i < LOGGER_CAPTURE_BUFFER_COUNT; i++)
    {
        if ((g_capture_buffers[i].state != (uint32_t)BUFFER_FREE) ||
            (g_release_seen[i] != 0U))
        {
            return 0U;
        }
    }
    return 1U;
}

static void Logger_BeginSessionDrain(const char *reason)
{
    uint64_t end_now = ADC_DWT_NowCycles();
    uint32_t end_sec = 0U;
    uint32_t end_us = 0U;

    g_session_end_cycles = end_now;
    g_adc_capture_enabled = 0U;
    __DMB();
    Pulse_CloseOpenPulses(end_now);
    ADC_AbortPending();
    Capture_SealActiveBufferForDrain();
    g_logger_state = LOGGER_STATE_DRAINING;
    Debug_CyclesToSecUs((end_now >= g_session_start_cycles) ?
                        (end_now - g_session_start_cycles) : 0ULL,
                        &end_sec, &end_us);
    LOGGER_DIAG_PRINTF("M33: Session %u %s at elapsed=%u.%06u s; draining DDR buffers and pulse records\r\n",
                       (unsigned int)g_session_id, reason,
                       (unsigned int)end_sec, (unsigned int)end_us);
}

static void RPMsg_SendStopAck(void)
{
    logger_header_t header;
    int32_t status;
    if ((g_stop_requested == 0U) || (g_stop_finalized == 0U) ||
        (g_stop_ack_sent != 0U) || (g_linux_ready == 0U) ||
        (g_rpmsg == NULL) || (g_endpoint == NULL)) { return; }
    if (Capture_AllPendingDataDrained() == 0U) { return; }
    memset(&header, 0, sizeof(header));
    header.magic = LOGGER_MAGIC;
    header.type = LOGGER_MSG_STOP_ACK;
    status = rpmsg_lite_send(g_rpmsg, g_endpoint, g_linux_address,
                             (char *)&header, sizeof(header), RL_DONT_BLOCK);
    if (status == RL_SUCCESS)
    {
        g_stop_ack_sent = 1U;
        g_logger_state = LOGGER_STATE_STOPPED;
        LOGGER_DIAG_PRINTF("M33: STOP_ACK sent; all shared-DDR buffers and pulses drained\r\n");
    }
}

/*******************************************************************************
- Fault report
 ******************************************************************************/

void Logger_FaultReport(uint32_t *frame, uint32_t exc_return) __attribute__((used));
void Logger_FaultReport(uint32_t *frame, uint32_t exc_return)
{
    PRINTF("\r\n*** HARDFAULT pc=0x%08X lr=0x%08X exc_return=0x%08X\r\n",
           (unsigned int)frame[6], (unsigned int)frame[5], (unsigned int)exc_return);
    PRINTF("*** CFSR=0x%08X HFSR=0x%08X BFAR=0x%08X MMFAR=0x%08X\r\n",
           (unsigned int)SCB->CFSR, (unsigned int)SCB->HFSR,
           (unsigned int)SCB->BFAR, (unsigned int)SCB->MMFAR);
#if defined(__ARM_FEATURE_CMSE) && (__ARM_FEATURE_CMSE == 3)
    PRINTF("*** SFSR=0x%08X SFAR=0x%08X\r\n",
           (unsigned int)SAU->SFSR, (unsigned int)SAU->SFAR);
#endif
    for (;;) { __NOP(); }
}

void HardFault_Handler(void) __attribute__((naked));
void HardFault_Handler(void)
{
    __asm volatile(
        "tst lr, #4      \n"
        "ite eq          \n"
        "mrseq r0, msp   \n"
        "mrsne r0, psp   \n"
        "mov r1, lr      \n"
        "b Logger_FaultReport \n");
}

/*******************************************************************************
- Main
 ******************************************************************************/

int main(void)
{
    BOARD_InitBootPins();
    BOARD_BootClockRUN();
    BOARD_InitDebugConsole();

    LOGGER_DIAG_PRINTF("\r\n====================================================\r\n");
    LOGGER_DIAG_PRINTF(" M33 AD7616 LOGGER v9 (LPSPI3) - Timing Prints + Selectable Pairs\r\n");
    LOGGER_DIAG_PRINTF("====================================================\r\n");

    ADC_HardwareClocksInit();
    ADC_HardwarePinsInit();
    ADC_GPIO_Init();
    ADC_SPI_Init();

    if (s_adc_spi_src_hz == 0U)
    {
        LOGGER_ERROR_PRINTF("FATAL: LPSPI3 clock is 0\r\n");
        while (1) { __NOP(); }
    }

    if (!ADC_Setup())
    {
        ADC_DiagnoseBusy();
        LOGGER_ERROR_PRINTF("FATAL: AD7616 setup failed; check power, straps, and control wiring\r\n");
        while (1) { __NOP(); }
    }

    if (!ADC_DWT_Init())
    {
        LOGGER_ERROR_PRINTF("FATAL: DWT cycle counter is unavailable\r\n");
        while (1) { __NOP(); }
    }
    ADC_UpdateTimingParameters();
    LOGGER_DIAG_PRINTF("M33: DWT clock=%u Hz; LPSPI3 source=%u Hz\r\n",
                       (unsigned int)s_dwt_clock_hz,
                       (unsigned int)s_adc_spi_src_hz);

    ADC_SPI_InitForSampling();
    Timestamp_Init();
    Logger_Crc32Init();
    Capture_InitBuffers();

    if (g_cfg.capture_mode == 1U)
    {
        Logger_DMA_ControllerInit();
        ADC_SPI_DMA_Init();
    }

    Logger_PrintActiveConfig("boot default");
    LOGGER_DIAG_PRINTF("M33: Trigger/Pulse inputs: P1=GPIO_IO21 (pull-up), P2=GPIO_IO20 (pull-up)\r\n");
    LOGGER_DIAG_PRINTF("M33: waiting for Linux HELLO + optional CONFIG_SET + TIME_SYNC\r\n");

    RPMsg_Init();

    for (;;)
    {
        if (s_dwt_ready != 0U)
        {
            (void)ADC_DWT_NowCycles();
        }

        if (g_session_reset_pending != 0U)
        {
            g_session_reset_pending = 0U;
            g_stop_requested = 0U;
            g_stop_finalized = 0U;
            g_stop_ack_sent = 0U;
            g_session_id = 0U;
            g_session_start_notify_pending = 0U;
            g_logger_state = LOGGER_STATE_WAIT_SYNC;
            Capture_InitBuffers();
            s_conv_pending = 0U;
            s_prev_valid = 0U;
            s_paced_started = 0U;
            LOGGER_DIAG_PRINTF("M33: New HELLO received; reset for next run\r\n");
        }

        if ((g_stop_requested != 0U) && (g_stop_finalized == 0U))
        {
            if (g_logger_state == LOGGER_STATE_CAPTURING)
            {
                Logger_BeginSessionDrain("STOP received");
            }
            else
            {
                g_adc_capture_enabled = 0U;
                __DMB();
                Capture_SealActiveBufferForDrain();
                LOGGER_DIAG_PRINTF("M33: STOP received while idle; draining\r\n");
            }
            g_stop_finalized = 1U;
        }

        RPMsg_ProcessBufferReleases();
        RPMsg_ProcessConfigRequest();
        RPMsg_SendTimeSyncResponse();

        /* Poll P1 / P2 edges when ARMED or CAPTURING. */
        Pulse_Poll();

        if ((g_logger_state == LOGGER_STATE_CAPTURING) && (g_stop_requested == 0U))
        {
            if ((s_inactivity_timeout_cycles != 0ULL) &&
                ((ADC_DWT_NowCycles() - g_last_falling_edge_cycles) >= s_inactivity_timeout_cycles))
            {
                Logger_BeginSessionDrain("inactivity timeout reached");
            }
            else
            {
                ADC_CaptureOne();
                Pulse_Poll();
            }
        }

        /* Ensure SESSION_START reaches Linux before any pulse or DDR notifications. */
        RPMsg_SendSessionStartIfPending();
        RPMsg_SendPulseDataPackets(g_logger_state == LOGGER_STATE_DRAINING);
        RPMsg_SendBufferReadyNotifications();

        /* Complete inactivity-triggered session drain and return to ARMED. */
        if ((g_logger_state == LOGGER_STATE_DRAINING) && (g_stop_requested == 0U))
        {
            if (Capture_AllPendingDataDrained() != 0U)
            {
                if (RPMsg_SendSessionEnd())
                {
#if LOGGER_ENABLE_DIAGNOSTIC_PRINTS
                    Debug_PrintSessionSummary();
#endif
                    Capture_ActivateBuffer(0U);
                    Pulse_ArmReset();
                    g_logger_state = LOGGER_STATE_ARMED;
                    LOGGER_DIAG_PRINTF("M33: Session %u closed; ARMED and waiting for falling edge on P1 (GPIO_IO21) or P2 (GPIO_IO20)\r\n",
                                       (unsigned int)g_session_id);
                }
            }
        }

        if (g_stop_requested != 0U)
        {
            if ((g_logger_state == LOGGER_STATE_DRAINING) &&
                (Capture_AllPendingDataDrained() != 0U))
            {
                if (RPMsg_SendSessionEnd())
                {
#if LOGGER_ENABLE_DIAGNOSTIC_PRINTS
                    Debug_PrintSessionSummary();
#endif
                    g_logger_state = LOGGER_STATE_STOPPED;
                }
            }
            RPMsg_SendStopAck();
        }
    }
}

