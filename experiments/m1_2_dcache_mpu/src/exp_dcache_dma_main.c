/*
 * exp_dcache_dma_main.c —— M1.2 Cortex-M7 D-Cache / DMA / MPU / TCM 四模式对照与负面陷阱实验
 *
 * 物理约束与前置条件：
 *   1. STM32H723 L1 D-Cache 为 32KB (256 sets × 4 ways × 32 Bytes, Write-Back, Read/Write-Allocate)；
 *   2. 在真机上仅靠 CPU volatile 写可缓存地址仍会经过 L1 D-Cache，无法复现 DMA 旁路；因此 Mode 0
 *      在 STM32H7 上通过硬件 MDMA (0x52000000) MEM2MEM 通道直接经 AXI 总线矩阵写入物理 AXI SRAM，
 *      100% 绕过 Cortex-M7 L1 D-Cache，稳定复现 Stale Read 与 Dirty Eviction；
 *   3. 通用 DMA1/DMA2 无法访问 M7 私有 ITCM/DTCM，因此高频控制状态放 DTCM/ITCM，而外设 DMA 共享缓冲
 *      置于 AXI SRAM，并采用“32B 对齐软维护”或“CONFIG_NOCACHE_MEMORY + ATTR_MPU_RAM_NOCACHE 无缓存段”。
 */

#include <zephyr/kernel.h>
#include <zephyr/cache.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <stdint.h>
#include <string.h>

LOG_MODULE_REGISTER(exp_dcache_mpu, LOG_LEVEL_INF);

#define CACHE_LINE_BYTES 32U
#define EXP_BUF_WORDS    16U
#define CTRL_TICKS_N     100U
#define MCU_CLOCK_HZ     550000000ULL

/* Cortex-M7 CoreDebug / DWT 寄存器直访地址（550MHz 下 1 cycle ≈ 1.818 ns） */
#define M7_COREDEBUG_DEMCR (*(volatile uint32_t *)0xE000EDFCUL)
#define M7_DWT_CTRL        (*(volatile uint32_t *)0xE0001000UL)
#define M7_DWT_CYCCNT      (*(volatile uint32_t *)0xE0001004UL)
#define M7_DEMCR_TRCENA    (1UL << 24)
#define M7_DWT_CYCCNTENA   (1UL << 0)

/*
 * STM32H723 硬件 MDMA (AHB3 @ 0x52000000) MEM2MEM 寄存器定义（RM0468）：
 * MDMA 挂在 AXI 主总线矩阵上，可直接访问 AXI SRAM (0x24000000) 并绕过 CPU L1 D-Cache。
 */
#define STM32H7_RCC_AHB3ENR  (*(volatile uint32_t *)0x580244D4UL)
#define STM32H7_RCC_MDMAEN   (1UL << 0)
#define STM32H7_MDMA_CH0_BASE 0x52000040UL
#define MDMA_CH0_CISR        (*(volatile uint32_t *)(STM32H7_MDMA_CH0_BASE + 0x00UL))
#define MDMA_CH0_CIFCR       (*(volatile uint32_t *)(STM32H7_MDMA_CH0_BASE + 0x04UL))
#define MDMA_CH0_CCR         (*(volatile uint32_t *)(STM32H7_MDMA_CH0_BASE + 0x0CUL))
#define MDMA_CH0_CTCR        (*(volatile uint32_t *)(STM32H7_MDMA_CH0_BASE + 0x10UL))
#define MDMA_CH0_CBNDTR      (*(volatile uint32_t *)(STM32H7_MDMA_CH0_BASE + 0x14UL))
#define MDMA_CH0_CSAR        (*(volatile uint32_t *)(STM32H7_MDMA_CH0_BASE + 0x18UL))
#define MDMA_CH0_CDAR        (*(volatile uint32_t *)(STM32H7_MDMA_CH0_BASE + 0x1CUL))
#define MDMA_CISR_CTCIF      (1UL << 1)
#define MDMA_CISR_TEIF       (1UL << 0)
#define MDMA_CCR_EN          (1UL << 0)
#define MDMA_CCR_SWRQ        (1UL << 16)

enum exp_mode {
    EXP_MODE_BUG_REPRO = 0,
    EXP_MODE_SW_CACHE_MAINT = 1,
    EXP_MODE_MPU_NOCACHE = 2,
    EXP_MODE_DTCM_ITCM = 3,
};

/* Mode 0 / Mode 1 共享缓冲：置于可缓存 AXI SRAM，严格 32B 对齐 */
static volatile uint32_t cached_dma_buf[EXP_BUF_WORDS] __aligned(CACHE_LINE_BYTES);

/* 负面演示结构：故意将邻近控制标志与未 32B 对齐的 16B DMA 缓冲塞进同一条 32B Cache Line */
struct unaligned_hazard_line {
    uint32_t dma_rx_half[4];      /* 16B：未按 32B 对齐结束 */
    uint32_t neighbor_ctrl_flag;  /* 4B：与 dma_rx_half 共享同一条 32B Cache Line */
    uint8_t pad[12];
} __aligned(CACHE_LINE_BYTES);

static volatile struct unaligned_hazard_line unaligned_box;

/*
 * Mode 0 诱发 Dirty Cache Line 逐出所需的踩踏区：
 * 必须 >= 64KB（16384 个 uint32_t = 64KB），完整覆盖 STM32H723 32KB (256 sets × 4 ways × 32B) L1 D-Cache。
 */
static volatile uint32_t evict_scratch[16384] __aligned(CACHE_LINE_BYTES);

/*
 * Mode 2 专用无缓存区：
 *   - 优先使用 CONFIG_NOCACHE_MEMORY=y 提供的 Zephyr __nocache 段；
 *   - 同时与 overlay 中 sram_dma_nocache (ATTR_MPU_RAM_NOCACHE) 区域物理语义保持一致。
 */
#if defined(CONFIG_NOCACHE_MEMORY) && defined(__nocache)
static volatile uint32_t nocache_dma_buf[EXP_BUF_WORDS] __nocache __aligned(CACHE_LINE_BYTES);
#elif DT_NODE_EXISTS(DT_NODELABEL(sram_dma_nocache))
static volatile uint32_t nocache_dma_buf[EXP_BUF_WORDS]
    __attribute__((section("SRAM_NOCACHE"), aligned(CACHE_LINE_BYTES)));
#else
static volatile uint32_t nocache_dma_buf[EXP_BUF_WORDS]
    __attribute__((section(".nocache"), aligned(CACHE_LINE_BYTES)));
#endif

/* 专供 MDMA MEM2MEM 读取的 Non-Cacheable 源字，确保 MDMA 总线立刻看到最新源值 */
#if defined(CONFIG_NOCACHE_MEMORY) && defined(__nocache)
static volatile uint32_t mdma_src_word __nocache __aligned(CACHE_LINE_BYTES);
#else
static volatile uint32_t mdma_src_word __attribute__((section(".nocache"), aligned(CACHE_LINE_BYTES)));
#endif

/* Mode 3 控制热路径与状态：优先放入零等待 DTCM / ITCM（不走 D-Cache，无 Miss 尾延迟） */
#if defined(CONFIG_DTCM_SECTION) || defined(__dtcm_data)
#define EXP_DTCM_ATTR __dtcm_data
#else
#define EXP_DTCM_ATTR
#endif

#if defined(CONFIG_ITCM_SECTION) || defined(__itcm_func)
#define EXP_ITCM_ATTR __itcm_func
#else
#define EXP_ITCM_ATTR
#endif

struct ctrl_tcm_state {
    int32_t vx_mm_s;
    int32_t wz_mrad_s;
    uint32_t tick_count;
    uint32_t crc_acc;
};

static struct ctrl_tcm_state tcm_ctrl_state EXP_DTCM_ATTR;

#if DT_NODE_HAS_STATUS(DT_ALIAS(led0), okay)
static const struct gpio_dt_spec probe_gpio = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static bool probe_gpio_ready = false;
#endif

static inline void dwt_cyccnt_init(void)
{
    M7_COREDEBUG_DEMCR |= M7_DEMCR_TRCENA;
    M7_DWT_CYCCNT = 0U;
    M7_DWT_CTRL |= M7_DWT_CYCCNTENA;
}

static inline uint32_t dwt_now(void)
{
    return M7_DWT_CYCCNT;
}

/*
 * 真实硬件 MDMA MEM2MEM 写入物理 AXI SRAM（绕过 Cortex-M7 L1 D-Cache）：
 *   - 在 STM32H723 真机上开启 MDMA 时钟并使用 Channel 0 将无缓存源字 mdma_src_word 搬运至目标物理地址；
 *   - 在非 STM32H7 编译环境（如 native_sim 沙盒仅作静态/逻辑验证）下提供显式条件回退分支。
 */
static int hw_mdma_mem2mem_write_u32(uintptr_t dst_phys_addr, uint32_t new_val)
{
    mdma_src_word = new_val;

#if defined(CONFIG_SOC_SERIES_STM32H7X)
    STM32H7_RCC_AHB3ENR |= STM32H7_RCC_MDMAEN;
    __asm__ volatile("dsb sy" ::: "memory");

    MDMA_CH0_CCR &= ~MDMA_CCR_EN;
    MDMA_CH0_CIFCR = 0x1FUL;
    /* SINC=10, DINC=10, SSIZE=10(32b), DSIZE=10(32b), SINCOS=10, DINCOS=10, TLEN=3(4B), TRGM=11, SWRM=1 */
    MDMA_CH0_CTCR = (2UL << 0) | (2UL << 2) | (2UL << 4) | (2UL << 6) |
                    (2UL << 8) | (2UL << 10) | (3UL << 18) | (3UL << 28) | (1UL << 30);
    MDMA_CH0_CBNDTR = 4UL;
    MDMA_CH0_CSAR = (uint32_t)(uintptr_t)&mdma_src_word;
    MDMA_CH0_CDAR = (uint32_t)dst_phys_addr;
    MDMA_CH0_CCR = MDMA_CCR_EN | MDMA_CCR_SWRQ;

    for (uint32_t spin = 0U; spin < 100000U; ++spin) {
        uint32_t isr = MDMA_CH0_CISR;
        if ((isr & MDMA_CISR_TEIF) != 0U) {
            MDMA_CH0_CIFCR = 0x1FUL;
            return -5;
        }
        if ((isr & MDMA_CISR_CTCIF) != 0U) {
            MDMA_CH0_CIFCR = 0x1FUL;
            return 0;
        }
    }
    return -110;
#else
    /* 非 STM32H7 目标（例如 native_sim 编译冒烟）：软件仿真目标不支持真 MDMA 硬件矩阵旁路 */
    volatile uint32_t *fallback = (volatile uint32_t *)dst_phys_addr;
    *fallback = mdma_src_word;
    return 0;
#endif
}

static void force_dcache_eviction(void)
{
    uint32_t sum = 0U;
    /* 按 32B 步长 (8 个 uint32_t) 扫穿 64KB 踩踏区，确保把 32KB 4-way D-Cache 全部 256 个 Set 逐出 */
    for (size_t i = 0; i < ARRAY_SIZE(evict_scratch); i += 8U) {
        evict_scratch[i] = (uint32_t)i;
        sum += evict_scratch[i];
    }
    ARG_UNUSED(sum);
}

/* Mode 0：借助 STM32H7 硬件 MDMA MEM2MEM 真实复现 Stale Read 与 Dirty Eviction */
static void run_mode_bug_repro(void)
{
    cached_dma_buf[0] = 0xAAAAAAAAUL;
    (void)sys_cache_data_flush_range((void *)cached_dma_buf, CACHE_LINE_BYTES);

    /* 1) Stale Read：CPU 先读入 Cache，随后硬件 MDMA 绕过 Cache 改写物理 AXI SRAM，CPU 未 Invalidate 再读拿到旧值 */
    uint32_t pre_read = cached_dma_buf[0];
    int dma_rc = hw_mdma_mem2mem_write_u32((uintptr_t)&cached_dma_buf[0], 0xBBBBBBBBUL);
    uint32_t stale_read = cached_dma_buf[0];

    /* 2) Dirty Eviction：CPU 写同 Cache Line [+1] 使整行变 Dirty；MDMA 写 [+2]；64KB 踩踏逐出反踩物理 RAM */
    cached_dma_buf[1] = 0x55555555UL;
    (void)hw_mdma_mem2mem_write_u32((uintptr_t)&cached_dma_buf[2], 0xCCCCCCCCUL);
    force_dcache_eviction();
    (void)sys_cache_data_invd_range((void *)cached_dma_buf, CACHE_LINE_BYTES);
    uint32_t after_evict = cached_dma_buf[2];

    LOG_WRN("[Mode 0 BUG_REPRO] mdma_rc=%d pre=0x%08x stale_read=0x%08x after_evict=0x%08x",
            dma_rc, pre_read, stale_read, after_evict);
}

/* Mode 1：32B 对齐软维护 + 反面教学“未对齐 Invalidate 误伤邻近变量” */
static void run_mode_sw_cache_maint(void)
{
    uint32_t t0 = dwt_now();
    cached_dma_buf[0] = 0x11223344UL;
    int rc_flush = sys_cache_data_flush_range((void *)cached_dma_buf, sizeof(cached_dma_buf));
    (void)hw_mdma_mem2mem_write_u32((uintptr_t)&cached_dma_buf[0], 0x778899AAUL);
    int rc_invd = sys_cache_data_invd_range((void *)cached_dma_buf, sizeof(cached_dma_buf));
    uint32_t rx_val = cached_dma_buf[0];
    uint32_t dt_cycles = dwt_now() - t0;

    /* 负面陷阱演示：邻近变量修改后未 Clean，直接对未对齐前半段做 Invalidate 将把邻近变量清回旧值 */
    unaligned_box.neighbor_ctrl_flag = 0xCAFEBABEUL;
    (void)sys_cache_data_flush_range((void *)&unaligned_box, CACHE_LINE_BYTES);
    unaligned_box.neighbor_ctrl_flag = 0x12345678UL; /* 仅存在于 Dirty D-Cache，RAM 仍是 0xCAFEBABE */
    (void)sys_cache_data_invd_range((void *)unaligned_box.dma_rx_half, sizeof(unaligned_box.dma_rx_half));

    LOG_INF("[Mode 1 SW_CACHE_MAINT] flush_rc=%d invd_rc=%d rx=0x%08x cycles=%u | unaligned_neighbor=0x%08x",
            rc_flush, rc_invd, rx_val, dt_cycles, unaligned_box.neighbor_ctrl_flag);
}

/* Mode 2：CONFIG_NOCACHE_MEMORY + MPU 无缓存区读写基准 */
static void run_mode_mpu_nocache(void)
{
    (void)hw_mdma_mem2mem_write_u32((uintptr_t)&nocache_dma_buf[0], 0xDEADBEEFUL);
    uint32_t t0 = dwt_now();
    uint32_t acc = 0U;
    for (uint32_t i = 0; i < EXP_BUF_WORDS; ++i) {
        acc ^= nocache_dma_buf[i];
    }
    uint32_t dt_cycles = dwt_now() - t0;

    LOG_INF("[Mode 2 MPU_NOCACHE] word0=0x%08x 16-word uncached read cycles=%u acc=0x%08x",
            nocache_dma_buf[0], dt_cycles, acc);
}

/* Mode 3：ITCM + DTCM 100Hz 高确定性控制热路径与周期抖动实测 */
static EXP_ITCM_ATTR uint32_t ctrl_hot_loop_step(struct ctrl_tcm_state *st)
{
    uint32_t t0 = dwt_now();
    st->tick_count++;
    st->vx_mm_s = (st->vx_mm_s + 5) % 800;
    st->wz_mrad_s = (st->wz_mrad_s - 3) % 1200;
    st->crc_acc ^= (uint32_t)(st->vx_mm_s * 31 + st->wz_mrad_s);
    return dwt_now() - t0;
}

static void run_mode_dtcm_itcm_100hz(void)
{
    memset(&tcm_ctrl_state, 0, sizeof(tcm_ctrl_state));
    uint32_t min_cyc = UINT32_MAX;
    uint32_t max_cyc = 0U;
    uint64_t sum_cyc = 0ULL;

    int64_t max_jitter_us = 0;
    int64_t prev_us = k_cyc_to_us_floor64(k_cycle_get_64());

    for (uint32_t i = 0; i < CTRL_TICKS_N; ++i) {
#if DT_NODE_HAS_STATUS(DT_ALIAS(led0), okay)
        if (probe_gpio_ready) {
            (void)gpio_pin_toggle_dt(&probe_gpio);
        }
#endif
        uint32_t cyc = ctrl_hot_loop_step(&tcm_ctrl_state);
        if (cyc < min_cyc) {
            min_cyc = cyc;
        }
        if (cyc > max_cyc) {
            max_cyc = cyc;
        }
        sum_cyc += cyc;

        k_sleep(K_MSEC(10));
        int64_t now_us = k_cyc_to_us_floor64(k_cycle_get_64());
        if (i > 0U) {
            int64_t delta_err = (now_us - prev_us) - 10000LL;
            if (delta_err < 0) {
                delta_err = -delta_err;
            }
            if (delta_err > max_jitter_us) {
                max_jitter_us = delta_err;
            }
        }
        prev_us = now_us;
    }

    uint32_t avg_cyc = (uint32_t)(sum_cyc / CTRL_TICKS_N);
    LOG_INF("[Mode 3 DTCM_ITCM] 100Hz ticks=%u | step_cycles(min/avg/max)=%u/%u/%u | max_10ms_jitter=%lld us",
            tcm_ctrl_state.tick_count, min_cyc, avg_cyc, max_cyc, (long long)max_jitter_us);
}

int main(void)
{
    dwt_cyccnt_init();
#if DT_NODE_HAS_STATUS(DT_ALIAS(led0), okay)
    if (gpio_is_ready_dt(&probe_gpio)) {
        (void)gpio_pin_configure_dt(&probe_gpio, GPIO_OUTPUT_INACTIVE);
        probe_gpio_ready = true;
    }
#endif

    LOG_INF("=== M1.2 D-Cache / MPU / TCM 对照实验启动 (DCACHE=%d, MPU=%d, NOCACHE=%d) ===",
            IS_ENABLED(CONFIG_DCACHE), IS_ENABLED(CONFIG_MPU), IS_ENABLED(CONFIG_NOCACHE_MEMORY));

    run_mode_bug_repro();
    run_mode_sw_cache_maint();
    run_mode_mpu_nocache();
    run_mode_dtcm_itcm_100hz();

    LOG_INF("=== M1.2 4 模式对照实验执行完毕 ===");
    return 0;
}
