/* Stubs for Exynos-only .drv symbols during Phase 1 MSM8960 bring-up. */
#include <stdint.h>

__attribute__((section(".drv.bss"))) struct { uint32_t active, started, pad[6]; } exy_disp_log;
__attribute__((section(".drv.bss"))) struct { uint32_t pad[8]; } exy_gpu_log, exy_touch_log, exy_drv_log;

__attribute__((section(".drv.text"))) uint32_t exy_rtc_read_epoch(void) { return 1735689600u; }
__attribute__((section(".drv.text"))) void exy_rtc_write_epoch(uint32_t s) { (void)s; }
__attribute__((section(".drv.text"))) uint32_t exy_emmc_idma_xfer(uint32_t l, uint32_t n, uint32_t *p, int w) { (void)l;(void)n;(void)p;(void)w; return 1u; }
__attribute__((section(".drv.text"))) void exy_gpu_demo(void) {}
__attribute__((section(".drv.text"))) int exy_aks_get_device_state(void) { return 3; }
__attribute__((section(".drv.text"))) int exy_aks_get_config(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_aks_find_aes(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_aks_hw_aes(void) { return -1; }
__attribute__((section(".drv.text"))) int exy_aks_wrap_key(void) { return -1; }
__attribute__((section(".drv.text"))) int exy_aks_unwrap_key(void) { return -1; }
__attribute__((section(".drv.text"))) int exy_clcd_start(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_clcd_start_hardware(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_clcd_swap_begin(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_clcd_verify_swap(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_clcd_s278(void) { return 0; }
__attribute__((section(".drv.text"))) void exy_clcd_noop(void) {}
__attribute__((section(".drv.text"))) int exy_sgx_start(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_mali_uc_start(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_mali_uc_stop(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_mali_external_method(void) { return -1; }
__attribute__((section(".drv.text"))) int exy_mali_client_memory(void) { return -1; }
__attribute__((section(".drv.text"))) void *exy_audio_get_wl(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_audio_start_io(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_audio_stop_io(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_audio_set_ctrl(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_audio_set_mctrl(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_audio_change_sr(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_audio_change_fmt(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_audio_set_active(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_audio_m7(void) { return 0; }
__attribute__((section(".drv.text"))) int exy_audio_m12(void) { return 0; }
__attribute__((section(".drv.text"))) void *exy_audio_get_out_buf(void) { return 0; }
__attribute__((section(".drv.text"))) void *exy_audio_get_in_buf(void) { return 0; }
__attribute__((section(".drv.text"))) void *exy_audio_get_ctrl_buf(void) { return 0; }
