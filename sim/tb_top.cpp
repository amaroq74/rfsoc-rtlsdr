// Verilator testbench for rtlsdr_top.
//  - programs registers over AXI-Lite from cfg.txt ("addr value" hex per line)
//  - streams I/Q beats from stim.bin (per beat: 8 x int16 I, then 8 x int16 Q)
//    with occasional valid gaps
//  - models DDR with a randomly back-pressuring AXI4 write slave
//  - dumps BYTE_COUNT per channel and the ring memory to out/
#include "Vrtlsdr_top.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <random>
#include <vector>

static Vrtlsdr_top *top;
static uint64_t cycles = 0;
static std::mt19937 rng(12345);

static const uint64_t RING_BASE = 0x10000000ULL;
static int RING_LOG2 = 16;   // +ring_log2=N overrides
static const int NCH = 8;
static std::vector<uint8_t> ddr;

// ---- AXI4 write slave state ----
static bool aw_pending = false;
static uint64_t aw_addr = 0;
static int w_beats = 0;
static int b_delay = -1;
static uint64_t axi_violations = 0;

static void axi_slave_drive() {
    // decide readies for the coming edge (randomised back-pressure)
    top->m_axi_awready = !aw_pending && (rng() % 4 != 0);
    top->m_axi_wready = aw_pending && w_beats < 16 && (rng() % 3 != 0);
    top->m_axi_bvalid = (b_delay == 0);
    top->m_axi_bresp = 0;
}

static void axi_slave_sample() {
    // called with the values that were present at the rising edge
    if (top->m_axi_awvalid && top->m_axi_awready) {
        aw_pending = true;
        aw_addr = top->m_axi_awaddr;
        w_beats = 0;
        if (top->m_axi_awlen != 15 || top->m_axi_awsize != 4 || (aw_addr & 0xFF)) axi_violations++;
    }
    if (top->m_axi_wvalid && top->m_axi_wready) {
        uint64_t a = aw_addr + 16 * w_beats - RING_BASE;
        if (a + 16 > ddr.size()) {
            axi_violations++;
        } else {
            for (int w = 0; w < 4; w++) {
                uint32_t v = top->m_axi_wdata[w];
                for (int b = 0; b < 4; b++) ddr[a + 4 * w + b] = (v >> (8 * b)) & 0xFF;
            }
        }
        bool last = top->m_axi_wlast;
        w_beats++;
        if (last != (w_beats == 16)) axi_violations++;
        if (w_beats == 16) b_delay = 1 + rng() % 4;
    }
    if (top->m_axi_bvalid && top->m_axi_bready) {
        aw_pending = false;
        b_delay = -1;
    } else if (b_delay > 0) {
        b_delay--;
    }
}

static void tick() {
    axi_slave_drive();
    top->aclk = 0;
    top->eval();
    // sample handshakes as seen just before the edge
    bool awv = top->m_axi_awvalid, awr = top->m_axi_awready;
    (void)awv; (void)awr;
    axi_slave_sample();
    top->aclk = 1;
    top->eval();
    cycles++;
}

static void axil_write(uint32_t addr, uint32_t data) {
    top->s_axil_awaddr = addr;
    top->s_axil_awvalid = 1;
    top->s_axil_wdata = data;
    top->s_axil_wstrb = 0xF;
    top->s_axil_wvalid = 1;
    top->s_axil_bready = 1;
    int guard = 0;
    bool aw_done = false, w_done = false;
    while (!(aw_done && w_done)) {
        top->eval();
        bool a = top->s_axil_awready, w = top->s_axil_wready;
        tick();
        if (a) { aw_done = true; top->s_axil_awvalid = 0; }
        if (w) { w_done = true; top->s_axil_wvalid = 0; }
        if (++guard > 100) { fprintf(stderr, "axil write timeout\n"); exit(1); }
    }
    while (!top->s_axil_bvalid) tick();
    tick();
    top->s_axil_bready = 0;
}

static uint32_t axil_read(uint32_t addr) {
    top->s_axil_araddr = addr;
    top->s_axil_arvalid = 1;
    top->s_axil_rready = 1;
    top->eval();
    while (!top->s_axil_arready) { tick(); top->eval(); }
    tick();
    top->s_axil_arvalid = 0;
    while (!top->s_axil_rvalid) tick();
    uint32_t v = top->s_axil_rdata;
    tick();
    top->s_axil_rready = 0;
    return v;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    const char *pa = Verilated::commandArgsPlusMatch("ring_log2=");
    if (pa && *pa) RING_LOG2 = atoi(pa + strlen("+ring_log2="));
    ddr.assign((size_t)NCH << RING_LOG2, 0);
    top = new Vrtlsdr_top;
    top->aresetn = 0;
    top->s_axis_i_tvalid = 0;
    top->s_axis_q_tvalid = 0;
    for (int i = 0; i < 10; i++) tick();
    top->aresetn = 1;
    for (int i = 0; i < 5; i++) tick();

    uint32_t id = axil_read(0x000);
    if (id != 0x52544C53) { fprintf(stderr, "bad ID %08x\n", id); return 1; }

    // global config
    axil_write(0x010, (uint32_t)RING_BASE);
    axil_write(0x014, (uint32_t)(RING_BASE >> 32));
    axil_write(0x018, RING_LOG2);
    axil_write(0x008, 1);

    std::ifstream cfg("cfg.txt");
    unsigned a, v;
    while (cfg >> std::hex >> a >> v) {
        axil_write(a, v);
        if ((a & 0x3F) == 0x04 && a >= 0x100 && axil_read(a) != v) {
            fprintf(stderr, "readback mismatch at %03x\n", a);
            return 1;
        }
    }

    // stream stimulus
    FILE *f = fopen("stim.bin", "rb");
    if (!f) { perror("stim.bin"); return 1; }
    int16_t beat[16];
    uint64_t nbeats = 0;
    while (fread(beat, sizeof(int16_t), 16, f) == 16) {
        while (rng() % 20 == 0) {          // ~5% valid gaps
            top->s_axis_i_tvalid = 0;
            top->s_axis_q_tvalid = 0;
            tick();
        }
        for (int w = 0; w < 4; w++) {
            top->s_axis_i_tdata[w] = (uint16_t)beat[2 * w] | ((uint32_t)(uint16_t)beat[2 * w + 1] << 16);
            top->s_axis_q_tdata[w] = (uint16_t)beat[8 + 2 * w] | ((uint32_t)(uint16_t)beat[8 + 2 * w + 1] << 16);
        }
        top->s_axis_i_tvalid = 1;
        top->s_axis_q_tvalid = 1;
        tick();
        nbeats++;
    }
    fclose(f);
    top->s_axis_i_tvalid = 0;
    top->s_axis_q_tvalid = 0;
    for (int i = 0; i < 2000; i++) tick();   // drain pipelines and bursts

    FILE *o = fopen("out/counts.txt", "w");
    for (int c = 0; c < NCH; c++) {
        uint32_t base = 0x100 + 0x40 * c;
        fprintf(o, "%d %u %u %u %u\n", c, axil_read(base + 0x18), axil_read(base + 0x1C),
                axil_read(base + 0x20), axil_read(base + 0x24));
    }
    fprintf(o, "axi_err %u violations %llu\n", axil_read(0x01C), (unsigned long long)axi_violations);
    fclose(o);
    FILE *d = fopen("out/ddr.bin", "wb");
    fwrite(ddr.data(), 1, ddr.size(), d);
    fclose(d);
    printf("tb: %llu beats, %llu cycles\n", (unsigned long long)nbeats, (unsigned long long)cycles);
    top->final();
    delete top;
    return 0;
}
