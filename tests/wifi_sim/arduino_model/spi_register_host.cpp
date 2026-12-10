// SPI2 register subset in RAM. SDK init and DMA completion are modeled;
// the Arduino sketch, its READY callbacks and its radio/echo handlers run directly.
#include <algorithm>
#include <array>
#include <cassert>
#include <cstddef>
#include <cstdio>
#include <vector>
#include "sdk.h"
#include "s3_ll_subset.h"
#include "../../../ESP32/BenchLink.h"

using gpio_num_t=int;
enum { GPIO_NUM_4=4, GPIO_NUM_10=10, GPIO_NUM_11, GPIO_NUM_12, GPIO_NUM_13,
       GPIO_MODE_OUTPUT=1, SPI2_HOST=1, SPI_DMA_CH_AUTO=3, pdPASS=1 };
constexpr unsigned portMAX_DELAY=~0U;
struct spi_slave_transaction_t {
    size_t length, trans_len;
    const void *tx_buffer;
    void *rx_buffer;
};
struct spi_bus_config_t {
    int sclk_io_num, mosi_io_num, miso_io_num, quadwp_io_num, quadhd_io_num;
    int data4_io_num, data5_io_num, data6_io_num, data7_io_num;
    size_t max_transfer_sz;
};
struct spi_slave_interface_config_t {
    int spics_io_num, mode, queue_size;
    void (*post_setup_cb)(spi_slave_transaction_t*);
    void (*post_trans_cb)(spi_slave_transaction_t*);
};
static spi_dev_t regs;
static spi_slave_interface_config_t iface;
static int ready, transitions;
static bool output, stopped;
static unsigned capacity, physicalBits;
static void (*task)(void*);
static std::array<uint8_t,68> masterData;
static std::vector<std::array<uint8_t,64>> replies;
static std::vector<unsigned> clocks;
static bool corruptLast;
static_assert(offsetof(spi_dev_t,cmd)==SPI_CMD_REG(2),"CMD offset");
static_assert(offsetof(spi_dev_t,user)==SPI_USER_REG(2),"USER offset");
static_assert(offsetof(spi_dev_t,dma_conf)==SPI_DMA_CONF_REG(2),"DMA_CONF offset");
static_assert(offsetof(spi_dev_t,slave1)==SPI_SLAVE1_REG(2),"SLAVE1 offset");

int gpio_reset_pin(int pin) { assert(pin==4); return ESP_OK; }
int gpio_set_direction(int pin,int mode) { assert(pin==4 && mode==GPIO_MODE_OUTPUT && !ready); output=true; return ESP_OK; }
int gpio_set_level(int pin,int level) {
    assert(pin==4);
    if (level) assert(output && !ready && (regs.cmd.val & SPI_USR));
    if (level!=ready) ++transitions;
    ready=level; return ESP_OK;
}
int gpio_pullup_en(int pin) { assert(pin==10); return ESP_OK; }
int spi_slave_initialize(int host,const spi_bus_config_t *b,const spi_slave_interface_config_t *s,int dma) {
    assert(host==SPI2_HOST && dma==SPI_DMA_CH_AUTO && s->spics_io_num==10 && s->queue_size==1);
    assert(b->sclk_io_num==12 && b->mosi_io_num==11 && b->miso_io_num==13);
    assert(b->quadwp_io_num==-1 && b->quadhd_io_num==-1 && b->data4_io_num==-1 &&
           b->data5_io_num==-1 && b->data6_io_num==-1 && b->data7_io_num==-1);
    assert(s->post_setup_cb && s->post_trans_cb && b->max_transfer_sz==68);
    iface=*s; capacity=b->max_transfer_sz;
    spi_ll_slave_init(&regs);
    spi_ll_slave_set_mode(&regs,s->mode,true);
    assert((regs.slave.val & SPI_SLAVE_MODE) && (regs.user.val & SPI_DOUTDIN));
    assert(!regs.misc.ck_idle_edge && !regs.user.rsck_i_edge && !regs.user.tsck_i_edge);
    return ESP_OK;
}
int xTaskCreate(void (*fn)(void*),const char*,unsigned,void*,int,void*) {task=fn;return pdPASS;}
void vTaskDelete(void*) { stopped=true; }
void spi_slave_free(int) { assert(false); }
int spi_slave_transmit(int host,spi_slave_transaction_t *t,unsigned wait) {
    assert(host==SPI2_HOST && wait==portMAX_DELAY && !ready);
    if (replies.size()==clocks.size()) return -1; // exercise driver-error shutdown
    assert(t->length==8*capacity && t->rx_buffer!=t->tx_buffer);
    assert(!(reinterpret_cast<uintptr_t>(t->rx_buffer)&3U) && !(reinterpret_cast<uintptr_t>(t->tx_buffer)&3U));
    spi_ll_dma_rx_enable(&regs,true); spi_ll_dma_tx_enable(&regs,true);
    spi_ll_enable_mosi(&regs,1); spi_ll_enable_miso(&regs,1);
    assert((regs.dma_conf.val & (SPI_DMA_RX_ENA|SPI_DMA_TX_ENA))==(SPI_DMA_RX_ENA|SPI_DMA_TX_ENA));
    spi_ll_user_start(&regs);
    iface.post_setup_cb(t);
    assert(ready && regs.user.usr_mosi && regs.user.usr_miso);
    unsigned index=replies.size();
    physicalBits=clocks[index];
    std::array<uint8_t,64> reply;
    memcpy(reply.data(),t->tx_buffer,reply.size()); replies.push_back(reply);
    // First two transactions handshake. Then inject a normal cell before the fault.
    if (masterData[0]==0xb7) {
        blCell(masterData.data(),0,index<2?BL_SYNC:BL_IDLE,index<2?0:index-2,nullptr,0,0);
        if (corruptLast && index==3) masterData[62]^=1;
    }
    const unsigned stored=std::min<unsigned>(physicalBits,t->length);
    memcpy(t->rx_buffer,masterData.data(),(stored+7)/8);
    // S3 length readback and the IDF full-buffer correction (slave HAL).
    regs.slave1.data_bitlen=stored==t->length?stored-1:stored;
    regs.cmd.usr=0; regs.dma_int_raw.trans_done=1;
    t->trans_len=spi_ll_slave_get_rcv_bitlen(&regs);
    if (t->trans_len==t->length-1) ++t->trans_len;
    iface.post_trans_cb(t);
    assert(!ready);
    regs.dma_int_raw.trans_done=0;
    return ESP_OK;
}

#define CONFIG_IDF_TARGET_ESP32S3 1
#define DMA_ATTR alignas(4)
#define RadioProbeBegin BeginG
#define RadioProbePoll PollG
#define RadioBridgeSpi SpiG
#define RadioBridgeSpiFailed SpiFailedG
#include "../../../ESP32/ESP32.ino"

extern "C" void bench_begin();
extern "C" void bench_launch(unsigned);
extern "C" const char *bench_status(unsigned);
extern "C" const char *bench_command(unsigned,const char *);

int main(int argc,char **argv) {
    assert(argc==2);
    bench_begin();
    assert(startSpi());
    if (!strcmp(argv[1],"echo")) {
        masterData.fill(0x4a); masterData[0]=SPI_ECHO_REQUEST;
        clocks={512,512,544,512};
        task(nullptr);
        assert(replies[1][0]==SPI_ECHO_REQUEST && replies[1][63]==0x4a);
        for (auto b:replies[3]) assert(!b);
        assert(strstr(bench_command(0,"bridge 1234abcd"),"SPI fault=65"));
    } else if (!strcmp(argv[1],"driver")) {
        bench_launch(0);
        masterData[0]=0xb7;
        clocks={512,512,512,512};
        task(nullptr);
        const char *status=bench_status(0);
        assert(strstr(status,"fault=65 ") && strstr(status,"spi_online=0 "));
    } else {
        bench_launch(0);
        masterData[0]=0xb7;
        corruptLast=!strcmp(argv[1],"crc");
        unsigned faultBits=corruptLast?512:std::strtoul(argv[1],nullptr,10);
        clocks={512,512,512,faultBits,512};
        task(nullptr);
        assert(replies[1][2]==BL_READY && blValid(replies[1].data(),0));
        assert(replies[3][2]==BL_IDLE && blValid(replies[3].data(),0));
        assert(replies[4][2]==BL_FAULT && blValid(replies[4].data(),0));
        assert(strstr(bench_status(0),"fault=61 "));
    }
    assert(stopped && !ready && transitions==2*(int)clocks.size());
    printf("ESP32-S3 SPI2 mode 0, TX/RX DMA, READY and %s case passed\n",argv[1]);
}
