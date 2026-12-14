#include "tcan4550.h"

#include <string.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "hardware/gpio.h"
#include "board.h"

// ---------------------------------------------------------------------------
// Register map
// ---------------------------------------------------------------------------
#define REG_DEVICE_ID0      0x0000
#define REG_DEVICE_ID1      0x0004
#define REG_SPI_STATUS      0x000C
#define REG_MODE_CONFIG     0x0800
#define REG_DEV_IR          0x0820
#define REG_DEV_IE          0x0830

#define MODE_SEL_MASK       (3u << 6)
#define MODE_SEL_STANDBY    (1u << 6)
#define MODE_SEL_NORMAL     (2u << 6)
#define MODE_WD_EN          (1u << 3)
#define MODE_DEVICE_RESET   (1u << 2)
#define MODE_SWE_DIS        (1u << 1)
#define MODE_TEST_MODE_EN   (1u << 21)
#define MODE_CLK_REF_40MHZ  (1u << 27)

#define DEV_IR_SPIERR       (1u << 3)

// M_CAN core, 0x1000 + standard M_CAN offsets
#define MCAN_DBTP   0x100C
#define MCAN_CCCR   0x1018
#define MCAN_NBTP   0x101C
#define MCAN_ECR    0x1040
#define MCAN_PSR    0x1044
#define MCAN_TDCR   0x1048
#define MCAN_IR     0x1050
#define MCAN_IE     0x1054
#define MCAN_ILS    0x1058
#define MCAN_ILE    0x105C
#define MCAN_GFC    0x1080
#define MCAN_SIDFC  0x1084
#define MCAN_XIDFC  0x1088
#define MCAN_XIDAM  0x1090
#define MCAN_RXF0C  0x10A0
#define MCAN_RXF0S  0x10A4
#define MCAN_RXF0A  0x10A8
#define MCAN_RXBC   0x10AC
#define MCAN_RXF1C  0x10B0
#define MCAN_RXF1S  0x10B4
#define MCAN_RXF1A  0x10B8
#define MCAN_RXESC  0x10BC
#define MCAN_TXBC   0x10C0
#define MCAN_TXFQS  0x10C4
#define MCAN_TXESC  0x10C8
#define MCAN_TXBRP  0x10CC
#define MCAN_TXBAR  0x10D0
#define MCAN_TXEFC  0x10F0

#define CCCR_INIT   (1u << 0)
#define CCCR_CCE    (1u << 1)
#define CCCR_DAR    (1u << 6)
#define CCCR_FDOE   (1u << 8)
#define CCCR_BRSE   (1u << 9)
#define CCCR_PXHD   (1u << 12)
#define CCCR_TXP    (1u << 14)

#define PSR_BO      (1u << 7)
#define PSR_EP      (1u << 5)

#define IR_RF0N     (1u << 0)
#define IR_RF0L     (1u << 3)
#define IR_RF1N     (1u << 4)
#define IR_RF1L     (1u << 7)
#define IR_EP       (1u << 23)
#define IR_BO       (1u << 25)

#define DBTP_TDC    (1u << 23)

// ---------------------------------------------------------------------------
// Message RAM layout (offsets relative to MRAM_BASE; 2 KiB total).
// Every RX/TX element is sized for 64 data bytes: 2 header words + 16 data words.
// ---------------------------------------------------------------------------
#define MRAM_BASE           0x8000
#define MRAM_SIZE           2048
#define ELEM_BYTES          72

#define XID_FILTER_OFFSET   0x000   // 1 extended filter (2 words)
#define XID_FILTER_COUNT    1
#define RXF0_OFFSET         0x008
#define RXF0_COUNT          8
#define RXF1_OFFSET         (RXF0_OFFSET + RXF0_COUNT * ELEM_BYTES)
#define RXF1_COUNT          4
#define TXB_OFFSET          (RXF1_OFFSET + RXF1_COUNT * ELEM_BYTES)
#define TX_DEDICATED_COUNT  1       // buffer 0: heartbeat / control replies
#define TX_FIFO_COUNT       15      // buffers 1..15: forwarded traffic
#define TX_TOTAL            (TX_DEDICATED_COUNT + TX_FIFO_COUNT)

_Static_assert(TXB_OFFSET + TX_TOTAL * ELEM_BYTES <= MRAM_SIZE, "TCAN4550 message RAM overflow");

// Control block accepted into RX FIFO1
#define CTRL_ID_FIRST       0x1FFFF000u
#define CTRL_ID_LAST        0x1FFFF0FFu

#define SPI_OP_WRITE        0x61
#define SPI_OP_READ         0x41

static tcan_status_t st;

static const uint8_t dlc_to_len_table[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

uint8_t tcan_dlc_to_len(uint8_t dlc)
{
    return dlc_to_len_table[dlc & 0x0F];
}

uint8_t tcan_len_to_dlc(uint8_t len)
{
    for (uint8_t dlc = 0; dlc < 16; dlc++) {
        if (dlc_to_len_table[dlc] >= len) {
            return dlc;
        }
    }
    return 15;
}

// ---------------------------------------------------------------------------
// SPI transport: [opcode][addr hi][addr lo][word count] then big-endian words.
// During the 4 command bytes the device shifts out its global status byte first.
// ---------------------------------------------------------------------------
#define SPI_MAX_WORDS 64
static uint8_t spi_tx[4 + SPI_MAX_WORDS * 4];
static uint8_t spi_rx[4 + SPI_MAX_WORDS * 4];

// Datasheet SPI timing: tCSS (CS low -> first SCK) >= 28 ns, tCSH (last SCK ->
// CS high) >= 28 ns, and tCSD (CS high between transactions) >= 125 ns. At
// 150+ MHz, back-to-back register accesses otherwise give a CS-high pulse of
// only a few cycles.
static inline void cs_low(void)
{
    gpio_put(TCAN_CS_PIN, 0);
    busy_wait_at_least_cycles(32);   // tCSS: >= 28 ns even at 1 GHz
}
static inline void cs_high(void)
{
    busy_wait_at_least_cycles(32);   // tCSH
    gpio_put(TCAN_CS_PIN, 1);
    busy_wait_at_least_cycles(256);  // tCSD: >= 125 ns up to ~2 GHz
}

static void check_global_status(uint8_t status)
{
    if (status & DEV_IR_SPIERR) {
        st.spi_error_count++;
    }
}

static void spi_write_words(uint16_t addr, const uint32_t *words, uint32_t count)
{
    while (count > 0) {
        uint32_t n = count > SPI_MAX_WORDS ? SPI_MAX_WORDS : count;
        spi_tx[0] = SPI_OP_WRITE;
        spi_tx[1] = (uint8_t)(addr >> 8);
        spi_tx[2] = (uint8_t)addr;
        spi_tx[3] = (uint8_t)n;
        for (uint32_t i = 0; i < n; i++) {
            uint32_t w = words[i];
            spi_tx[4 + i * 4 + 0] = (uint8_t)(w >> 24);
            spi_tx[4 + i * 4 + 1] = (uint8_t)(w >> 16);
            spi_tx[4 + i * 4 + 2] = (uint8_t)(w >> 8);
            spi_tx[4 + i * 4 + 3] = (uint8_t)w;
        }
        cs_low();
        spi_write_read_blocking(TCAN_SPI, spi_tx, spi_rx, 4 + n * 4);
        cs_high();
        check_global_status(spi_rx[0]);
        addr = (uint16_t)(addr + n * 4);
        words += n;
        count -= n;
    }
}

static void spi_read_words(uint16_t addr, uint32_t *words, uint32_t count)
{
    while (count > 0) {
        uint32_t n = count > SPI_MAX_WORDS ? SPI_MAX_WORDS : count;
        memset(spi_tx, 0, 4 + n * 4);
        spi_tx[0] = SPI_OP_READ;
        spi_tx[1] = (uint8_t)(addr >> 8);
        spi_tx[2] = (uint8_t)addr;
        spi_tx[3] = (uint8_t)n;
        cs_low();
        spi_write_read_blocking(TCAN_SPI, spi_tx, spi_rx, 4 + n * 4);
        cs_high();
        check_global_status(spi_rx[0]);
        for (uint32_t i = 0; i < n; i++) {
            const uint8_t *p = &spi_rx[4 + i * 4];
            words[i] = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
        }
        addr = (uint16_t)(addr + n * 4);
        words += n;
        count -= n;
    }
}

static void reg_write(uint16_t addr, uint32_t value)
{
    spi_write_words(addr, &value, 1);
}

static uint32_t reg_read(uint16_t addr)
{
    uint32_t v = 0;
    spi_read_words(addr, &v, 1);
    return v;
}

// ---------------------------------------------------------------------------
// M_CAN configuration-change helpers
// ---------------------------------------------------------------------------
static bool mcan_enter_config(void)
{
    uint32_t cccr = reg_read(MCAN_CCCR);
    reg_write(MCAN_CCCR, (cccr & ~CCCR_CCE) | CCCR_INIT);
    // M_CAN only enters INIT once the frame on the bus is done; with un-ACKed
    // retransmissions that can take a while.
    absolute_time_t deadline = make_timeout_time_ms(10);
    while ((reg_read(MCAN_CCCR) & CCCR_INIT) == 0) {
        if (time_reached(deadline)) {
            // Withdraw the request, or M_CAN drops into INIT later and stays
            // there (no TX, PSR.ACT "synchronizing") with nobody to clear it.
            reg_write(MCAN_CCCR, reg_read(MCAN_CCCR) & ~(CCCR_INIT | CCCR_CCE));
            st.init_recoveries++;
            return false;
        }
    }
    cccr = reg_read(MCAN_CCCR);
    reg_write(MCAN_CCCR, cccr | CCCR_INIT | CCCR_CCE);
    return true;
}

static bool mcan_exit_config(void)
{
    uint32_t cccr = reg_read(MCAN_CCCR);
    reg_write(MCAN_CCCR, cccr & ~(CCCR_CCE | CCCR_INIT));
    absolute_time_t deadline = make_timeout_time_ms(10);
    while (reg_read(MCAN_CCCR) & CCCR_INIT) {
        if (time_reached(deadline)) {
            return false;
        }
    }
    return true;
}

// Writes NBTP/DBTP/TDCR for the requested data rate. Must be in config mode.
// 40 MHz clock, prescaler 1 throughout:
//   nominal 500k: 80 tq, sample point 80% (matches panda's CAN_SP_NOMINAL)
//   data 2M:      20 tq, sample point 80% (panda CAN_SP_DATA_2M), no TDC needed
//   data 5M:       8 tq, sample point 75% (panda CAN_SP_DATA_5M), TDC enabled
static void write_bit_timing(tcan_data_rate_t rate)
{
    // NBTP: NSJW[31:25] NBRP[24:16] NTSEG1[15:8] NTSEG2[6:0], all value-1.
    const uint32_t ntseg1 = 63, ntseg2 = 16, nsjw = 16, nbrp = 1;
    reg_write(MCAN_NBTP, ((nsjw - 1) << 25) | ((nbrp - 1) << 16) | ((ntseg1 - 1) << 8) | (ntseg2 - 1));

    // DBTP: TDC[23] DBRP[20:16] DTSEG1[12:8] DTSEG2[7:4] DSJW[3:0], all value-1.
    uint32_t dtseg1, dtseg2, dsjw, tdc = 0;
    if (rate == TCAN_DATA_RATE_5M) {
        dtseg1 = 5; dtseg2 = 2; dsjw = 2; tdc = DBTP_TDC;
        // Secondary sample point at the primary sample point, in mtq.
        reg_write(MCAN_TDCR, (uint32_t)(1 + dtseg1) << 8);
    } else {
        dtseg1 = 15; dtseg2 = 4; dsjw = 4;
        reg_write(MCAN_TDCR, 0);
    }
    const uint32_t dbrp = 1;
    reg_write(MCAN_DBTP, tdc | ((dbrp - 1) << 16) | ((dtseg1 - 1) << 8) | ((dtseg2 - 1) << 4) | (dsjw - 1));
}

static void write_cccr_options(bool auto_retransmit)
{
    uint32_t cccr = reg_read(MCAN_CCCR);
    cccr |= CCCR_FDOE | CCCR_BRSE | CCCR_PXHD | CCCR_TXP;
    if (auto_retransmit) {
        cccr &= ~CCCR_DAR;
    } else {
        cccr |= CCCR_DAR;
    }
    reg_write(MCAN_CCCR, cccr);
}

static void configure_mram_and_filters(void)
{
    // Clear the whole message RAM first: it is ECC-protected, and reading
    // never-written words raises ECC errors.
    static const uint32_t zeros[SPI_MAX_WORDS] = {0};
    for (uint32_t off = 0; off < MRAM_SIZE; off += SPI_MAX_WORDS * 4) {
        spi_write_words((uint16_t)(MRAM_BASE + off), zeros, SPI_MAX_WORDS);
    }

    // Global filter: accept all non-matching standard IDs into FIFO0 (ANFS=0),
    // reject non-matching extended IDs (ANFE=2), reject all remote frames.
    reg_write(MCAN_GFC, (0u << 4) | (2u << 2) | (1u << 1) | 1u);
    reg_write(MCAN_SIDFC, 0);                                       // no standard filters
    reg_write(MCAN_XIDFC, ((uint32_t)XID_FILTER_COUNT << 16) | XID_FILTER_OFFSET);
    reg_write(MCAN_XIDAM, 0x1FFFFFFFu);

    // Extended filter 0: classic range filter (EFT=0), store in FIFO1 (EFEC=2).
    uint32_t xf[2] = {(2u << 29) | CTRL_ID_FIRST, (0u << 30) | CTRL_ID_LAST};
    spi_write_words(MRAM_BASE + XID_FILTER_OFFSET, xf, 2);

    // RX FIFOs, blocking mode, no watermark.
    reg_write(MCAN_RXF0C, ((uint32_t)RXF0_COUNT << 16) | RXF0_OFFSET);
    reg_write(MCAN_RXF1C, ((uint32_t)RXF1_COUNT << 16) | RXF1_OFFSET);
    reg_write(MCAN_RXBC, 0);
    reg_write(MCAN_RXESC, 0x777);   // 64-byte data fields for FIFO0, FIFO1, buffers

    // TX: 1 dedicated buffer + 15-element FIFO, 64-byte elements, no event FIFO.
    reg_write(MCAN_TXBC, ((uint32_t)TX_FIFO_COUNT << 24) | ((uint32_t)TX_DEDICATED_COUNT << 16) | TXB_OFFSET);
    reg_write(MCAN_TXESC, 0x7);
    reg_write(MCAN_TXEFC, 0);

    // Interrupts routed to line 0 (-> nINT): new RX message, RX lost, error passive, bus-off.
    reg_write(MCAN_IE, IR_RF0N | IR_RF0L | IR_RF1N | IR_RF1L | IR_EP | IR_BO);
    reg_write(MCAN_ILS, 0);
    reg_write(MCAN_ILE, 1);
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
bool tcan_init(void)
{
    memset(&st, 0, sizeof(st));

    // GPIO: CS idle high, RST low (board_early_init already drove it low), nINT input.
    gpio_init(TCAN_CS_PIN);
    gpio_set_dir(TCAN_CS_PIN, GPIO_OUT);
    gpio_put(TCAN_CS_PIN, 1);
    gpio_init(TCAN_NINT_PIN);
    gpio_set_dir(TCAN_NINT_PIN, GPIO_IN);
    gpio_pull_up(TCAN_NINT_PIN);

    spi_init(TCAN_SPI, 17 * 1000 * 1000);   // device max is 18 MHz
    spi_set_format(TCAN_SPI, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(TCAN_SCK_PIN, GPIO_FUNC_SPI);
    gpio_set_function(TCAN_MOSI_PIN, GPIO_FUNC_SPI);
    gpio_set_function(TCAN_MISO_PIN, GPIO_FUNC_SPI);

    // Hardware reset: >= 30 us pulse, then >= 1 ms before SPI access.
    gpio_put(TCAN_RST_PIN, 1);
    sleep_us(50);
    gpio_put(TCAN_RST_PIN, 0);
    sleep_ms(2);

    st.device_id0 = reg_read(REG_DEVICE_ID0);
    st.device_id1 = reg_read(REG_DEVICE_ID1);
    if (st.device_id0 != 0x4E414354u) {   // "TCAN", little-endian char order
        printf("TCAN4550: bad device id 0x%08lx 0x%08lx\n",
               (unsigned long)st.device_id0, (unsigned long)st.device_id1);
        return false;
    }

    // Mode register: standby, watchdog off, sleep-wake-error timer off, 40 MHz ref.
    uint32_t mode = reg_read(REG_MODE_CONFIG);
    mode &= ~(MODE_SEL_MASK | MODE_WD_EN | MODE_DEVICE_RESET | MODE_TEST_MODE_EN);
    mode |= MODE_SEL_STANDBY | MODE_SWE_DIS | MODE_CLK_REF_40MHZ;
    reg_write(REG_MODE_CONFIG, mode);

    // Clear sticky device flags (PWRON etc.) and SPI status.
    reg_write(REG_DEV_IR, 0xFFFFFFFFu);
    reg_write(REG_SPI_STATUS, 0xFFFFFFFFu);

    // Normal mode first (CCCR.INIT stays set until we're done configuring, so
    // nothing goes on the bus yet), as Zephyr's driver does.
    mode = (mode & ~MODE_SEL_MASK) | MODE_SEL_NORMAL;
    reg_write(REG_MODE_CONFIG, mode);
    sleep_us(100);

    if (!mcan_enter_config()) {
        printf("TCAN4550: M_CAN did not enter INIT\n");
        return false;
    }
    configure_mram_and_filters();
    st.data_rate = TCAN_DATA_RATE_2M;
    write_bit_timing(st.data_rate);
    st.auto_retransmit = false;
    write_cccr_options(st.auto_retransmit);

    // Readback check of something we just wrote, to catch a half-working SPI link.
    if (reg_read(MCAN_XIDAM) != 0x1FFFFFFFu || reg_read(MCAN_RXESC) != 0x777u) {
        printf("TCAN4550: config readback mismatch\n");
        return false;
    }

    reg_write(MCAN_IR, 0xFFFFFFFFu);
    if (!mcan_exit_config()) {
        printf("TCAN4550: M_CAN did not leave INIT\n");
        return false;
    }

    st.initialized = true;
    st.self_test_ok = true;
    printf("TCAN4550 up: 500k / 2M, one-shot TX\n");
    return true;
}

bool tcan_ready(void)
{
    return st.initialized;
}

bool tcan_set_data_rate(tcan_data_rate_t rate)
{
    if (!st.initialized || rate >= TCAN_DATA_RATE_COUNT) {
        return false;
    }
    if (rate == st.data_rate) {
        return true;
    }
    if (!mcan_enter_config()) {
        return false;
    }
    write_bit_timing(rate);
    write_cccr_options(st.auto_retransmit);
    st.data_rate = rate;
    return mcan_exit_config();
}

bool tcan_set_auto_retransmit(bool enabled)
{
    if (!st.initialized) {
        return false;
    }
    if (enabled == st.auto_retransmit) {
        return true;
    }
    if (!mcan_enter_config()) {
        return false;
    }
    st.auto_retransmit = enabled;
    write_cccr_options(enabled);
    return mcan_exit_config();
}

static void write_tx_element(uint32_t index, uint32_t id, bool extended, bool fd, bool brs,
                             const uint8_t *data, uint8_t len)
{
    uint32_t words[2 + 16];
    uint8_t dlc = tcan_len_to_dlc(len);
    uint8_t padded = tcan_dlc_to_len(dlc);
    if (!fd && padded > 8) {
        // Classic frames can't carry more than 8 bytes; caller error -- truncate.
        dlc = 8;
        padded = 8;
        len = len > 8 ? 8 : len;
    }

    words[0] = extended ? ((1u << 30) | (id & 0x1FFFFFFFu)) : ((id & 0x7FFu) << 18);
    words[1] = ((uint32_t)dlc << 16) | (fd ? (1u << 21) : 0) | ((fd && brs) ? (1u << 20) : 0);

    uint8_t bytes[64];
    memset(bytes, 0, sizeof(bytes));
    memcpy(bytes, data, len);
    uint32_t nwords = (uint32_t)(padded + 3) / 4;
    for (uint32_t i = 0; i < nwords; i++) {
        words[2 + i] = (uint32_t)bytes[i * 4] | ((uint32_t)bytes[i * 4 + 1] << 8) |
                       ((uint32_t)bytes[i * 4 + 2] << 16) | ((uint32_t)bytes[i * 4 + 3] << 24);
    }
    spi_write_words((uint16_t)(MRAM_BASE + TXB_OFFSET + index * ELEM_BYTES), words, 2 + nwords);
    reg_write(MCAN_TXBAR, 1u << index);
    st.tx_count++;
}

bool tcan_priority_buffer_free(void)
{
    if (!st.initialized) {
        return false;
    }
    return (reg_read(MCAN_TXBRP) & 1u) == 0;
}

uint8_t tcan_tx_fifo_free(void)
{
    if (!st.initialized) {
        return 0;
    }
    return (uint8_t)(reg_read(MCAN_TXFQS) & 0x3F);
}

bool tcan_send(bool use_priority_buffer, uint32_t id, bool extended, bool fd, bool brs,
               const uint8_t *data, uint8_t len)
{
    if (!st.initialized || st.bus_off || len > 64) {
        return false;
    }
    if (use_priority_buffer) {
        if (!tcan_priority_buffer_free()) {
            return false;
        }
        write_tx_element(0, id, extended, fd, brs, data, len);
        return true;
    }
    uint32_t txfqs = reg_read(MCAN_TXFQS);
    if (txfqs & (1u << 21)) {   // TFQF: FIFO full
        return false;
    }
    uint32_t put_index = (txfqs >> 16) & 0x1F;
    write_tx_element(put_index, id, extended, fd, brs, data, len);
    return true;
}

static bool read_rx_element(uint32_t fifo_offset, uint16_t status_reg, uint16_t ack_reg, tcan_frame_t *out)
{
    uint32_t s = reg_read(status_reg);
    if ((s & 0x7F) == 0) {
        return false;   // fill level 0
    }
    uint32_t get_index = (s >> 8) & 0x3F;
    uint32_t words[2 + 16];
    spi_read_words((uint16_t)(MRAM_BASE + fifo_offset + get_index * ELEM_BYTES), words, 2 + 16);
    reg_write(ack_reg, get_index);

    out->extended = (words[0] >> 30) & 1u;
    out->id = out->extended ? (words[0] & 0x1FFFFFFFu) : ((words[0] >> 18) & 0x7FFu);
    out->fd = (words[1] >> 21) & 1u;
    out->brs = (words[1] >> 20) & 1u;
    out->len = tcan_dlc_to_len((uint8_t)((words[1] >> 16) & 0x0F));
    if (!out->fd && out->len > 8) {
        out->len = 8;
    }
    for (uint32_t i = 0; i < 16; i++) {
        uint32_t w = words[2 + i];
        out->data[i * 4 + 0] = (uint8_t)w;
        out->data[i * 4 + 1] = (uint8_t)(w >> 8);
        out->data[i * 4 + 2] = (uint8_t)(w >> 16);
        out->data[i * 4 + 3] = (uint8_t)(w >> 24);
    }
    st.rx_count++;
    return true;
}

bool tcan_receive(tcan_frame_t *out)
{
    if (!st.initialized) {
        return false;
    }
    // Only touch the SPI bus when the chip says something is pending. nINT is
    // also asserted by unrelated device flags, which tcan_service() clears.
    if (gpio_get(TCAN_NINT_PIN)) {
        return false;
    }
    if (read_rx_element(RXF0_OFFSET, MCAN_RXF0S, MCAN_RXF0A, out)) {
        return true;
    }
    return read_rx_element(RXF1_OFFSET, MCAN_RXF1S, MCAN_RXF1A, out);
}

bool tcan_service(void)
{
    if (!st.initialized) {
        return false;
    }
    bool saw_bus_off = false;

    uint32_t ir = reg_read(MCAN_IR);
    // Leave RF0N/RF1N alone if their FIFOs still hold data: tcan_receive() keys
    // off nINT, so clearing them early would stall the receive path.
    uint32_t clear = ir & ~(IR_RF0N | IR_RF1N);
    if ((reg_read(MCAN_RXF0S) & 0x7F) == 0) clear |= ir & IR_RF0N;
    if ((reg_read(MCAN_RXF1S) & 0x7F) == 0) clear |= ir & IR_RF1N;
    if (ir & (IR_RF0L | IR_RF1L)) {
        st.rx_lost_count++;
    }
    if (clear) {
        reg_write(MCAN_IR, clear);
    }
    // Device-level flags (PWRON, SPIERR, ...): clear so nINT reflects M_CAN only.
    uint32_t dev_ir = reg_read(REG_DEV_IR);
    if (dev_ir & ~0x2u) {   // bit 1 (M_CAN_INT) is just the mirror of MCAN_IR
        reg_write(REG_DEV_IR, dev_ir & ~0x2u);
    }

    uint32_t psr = reg_read(MCAN_PSR);
    uint32_t ecr = reg_read(MCAN_ECR);
    st.tec = (uint8_t)(ecr & 0xFF);
    st.rec = (uint8_t)((ecr >> 8) & 0x7F);
    st.error_passive = (psr & PSR_EP) != 0;
    uint8_t lec = (uint8_t)(psr & 0x7);
    if (lec != 0 && lec != 7) st.last_error_code = lec;
    uint8_t dlec = (uint8_t)((psr >> 8) & 0x7);
    if (dlec != 0 && dlec != 7) st.last_data_error_code = dlec;

    bool bo = (psr & PSR_BO) != 0;
    if (bo && !st.bus_off) {
        st.bus_off_count++;
        saw_bus_off = true;
    }
    st.bus_off = bo;
    // Configuration changes are synchronous, so INIT is never legitimately set
    // here. M_CAN sets it on bus-off (clearing it starts the standard recovery,
    // 128 occurrences of 11 recessive bits); a late-completing config request
    // can also leave it set. Either way, clear it so the link can't wedge.
    uint32_t cccr = reg_read(MCAN_CCCR);
    if (cccr & CCCR_INIT) {
        reg_write(MCAN_CCCR, cccr & ~(CCCR_INIT | CCCR_CCE));
        if (!bo) {
            st.init_recoveries++;
        }
    }
    return saw_bus_off;
}

void tcan_get_status(tcan_status_t *out)
{
    *out = st;
}

void tcan_get_link_regs(uint32_t *psr, uint32_t *txbrp, uint32_t *txfqs)
{
    *psr = reg_read(MCAN_PSR);
    *txbrp = reg_read(MCAN_TXBRP);
    *txfqs = reg_read(MCAN_TXFQS);
}
