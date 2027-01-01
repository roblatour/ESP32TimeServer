#pragma once
#include <cstdarg>
#include <cstdint>
#include "esp_err.h"
#include "esp_event.h"
#include "sys/time.h"
#include "soc/soc_caps.h"
typedef void *esp_eth_handle_t;
typedef struct esp_eth_mediator_s esp_eth_mediator_t;
typedef struct esp_eth_mac_s esp_eth_mac_t;
typedef struct esp_eth_phy_s esp_eth_phy_t;
struct esp_eth_mac_s
{
    esp_err_t (*add_mac_filter)(esp_eth_mac_t *mac, uint8_t *addr);
    esp_err_t (*rm_mac_filter)(esp_eth_mac_t *mac, uint8_t *addr);
    esp_err_t (*del)(esp_eth_mac_t *mac);
};
struct esp_eth_phy_s
{
    esp_err_t (*del)(esp_eth_phy_t *phy);
};
typedef struct
{
    uint32_t seconds;
    uint32_t nanoseconds;
} eth_mac_time_t;
typedef enum { ETH_SPEED_10M, ETH_SPEED_100M, ETH_SPEED_1000M, ETH_SPEED_MAX } eth_speed_t;
typedef enum
{
    ETH_CMD_G_MAC_ADDR,
    ETH_CMD_S_MAC_ADDR,
    ETH_CMD_G_PHY_ADDR,
    ETH_CMD_S_PHY_ADDR,
    ETH_CMD_G_AUTONEGO,
    ETH_CMD_S_AUTONEGO,
    ETH_CMD_G_SPEED,
    ETH_CMD_S_SPEED,
    ETH_CMD_S_PROMISCUOUS,
    ETH_CMD_S_FLOW_CTRL,
    ETH_CMD_G_DUPLEX_MODE,
    ETH_CMD_S_DUPLEX_MODE,
    ETH_CMD_S_PHY_LOOPBACK,
    ETH_CMD_READ_PHY_REG,
    ETH_CMD_WRITE_PHY_REG,
} esp_eth_io_cmd_t;
typedef struct
{
    uint32_t reg_addr;
    uint32_t *reg_value_p;
} esp_eth_phy_reg_rw_data_t;
typedef enum
{
    ETHERNET_EVENT_START,
    ETHERNET_EVENT_STOP,
    ETHERNET_EVENT_CONNECTED,
    ETHERNET_EVENT_DISCONNECTED,
} eth_event_t;
extern esp_event_base_t const ETH_EVENT;
typedef struct
{
    uint32_t sw_reset_timeout_ms;
    uint32_t rx_task_stack_size;
    uint32_t rx_task_prio;
    uint32_t flags;
} eth_mac_config_t;
#define ETH_MAC_DEFAULT_CONFIG() {2000, 4096, 15, 0}
typedef struct
{
    int32_t phy_addr;
    uint32_t reset_timeout_ms;
    uint32_t autonego_timeout_ms;
    int reset_gpio_num;
    int32_t hw_reset_assert_time_us;
    int32_t post_hw_reset_delay_ms;
} eth_phy_config_t;
#define ETH_PHY_DEFAULT_CONFIG() {1, 100, 4000, 5, 0, 0}
typedef enum { EMAC_DATA_INTERFACE_RMII, EMAC_DATA_INTERFACE_MII, EMAC_DATA_INTERFACE_RGMII } eth_data_interface_t;
typedef enum { EMAC_CLK_DEFAULT, EMAC_CLK_EXT_IN, EMAC_CLK_OUT } emac_rmii_clock_mode_t;
typedef struct
{
    int mdc_num;
    int mdio_num;
} eth_mac_smi_gpio_config_t;
typedef struct
{
    emac_rmii_clock_mode_t clock_mode;
    int clock_gpio;
} eth_mac_rmii_clock_config_t;
typedef struct
{
    int clock_rx_gpio;
    int clock_tx_gpio;
    int clock_phy_ref_gpio;
} eth_mac_rgmii_clock_config_t;
typedef union
{
    eth_mac_rmii_clock_config_t rmii;
    eth_mac_rgmii_clock_config_t rgmii;
} eth_mac_clock_config_t;
typedef struct
{
    int tx_en_num, txd0_num, txd1_num, crs_dv_num, rxd0_num, rxd1_num;
} eth_mac_rmii_gpio_config_t;
typedef struct
{
    int tx_ctl_num, txd0_num, txd1_num, txd2_num, txd3_num, rx_ctl_num, rxd0_num, rxd1_num, rxd2_num, rxd3_num;
} eth_mac_rgmii_gpio_config_t;
typedef union
{
    eth_mac_rmii_gpio_config_t rmii;
    eth_mac_rgmii_gpio_config_t rgmii;
} eth_mac_dataif_gpio_config_t;
typedef struct
{
    eth_mac_smi_gpio_config_t smi_gpio;
    eth_data_interface_t interface;
    eth_mac_clock_config_t clock_config;
    uint32_t dma_burst_len;
    int intr_priority;
    eth_mac_dataif_gpio_config_t emac_dataif_gpio;
    eth_mac_clock_config_t clock_config_out_in;
} eth_esp32_emac_config_t;
#define ETH_ESP32_EMAC_DEFAULT_CONFIG() eth_esp32_emac_config_t{}
typedef enum { EMAC_PTP_CLK_SRC_XTAL } soc_periph_emac_ptp_clk_src_t;
typedef enum { ETH_PTP_BINARY_ROLLOVER, ETH_PTP_DIGITAL_ROLLOVER } eth_mac_ptp_roll_type_t;
typedef struct
{
    soc_periph_emac_ptp_clk_src_t clk_src;
    float clk_src_period_ns;
    float required_accuracy_ns;
    eth_mac_ptp_roll_type_t roll_type;
} eth_mac_ptp_config_t;
#define ETH_MAC_ESP_PTP_DEFAULT_CONFIG() {EMAC_PTP_CLK_SRC_XTAL, 25, 40, ETH_PTP_BINARY_ROLLOVER}
typedef struct
{
    esp_eth_mac_t *mac;
    esp_eth_phy_t *phy;
    uint32_t check_link_period_ms;
    esp_err_t (*stack_input)(esp_eth_handle_t eth_handle, uint8_t *buffer, uint32_t length, void *priv);
    esp_err_t (*stack_input_info)(esp_eth_handle_t eth_handle, uint8_t *buffer, uint32_t length, void *priv, void *info);
    esp_err_t (*on_lowlevel_init_done)(esp_eth_handle_t eth_handle);
    esp_err_t (*on_lowlevel_deinit_done)(esp_eth_handle_t eth_handle);
    esp_err_t (*read_phy_reg)(esp_eth_handle_t eth_handle, uint32_t phy_addr, uint32_t phy_reg, uint32_t *reg_value);
    esp_err_t (*write_phy_reg)(esp_eth_handle_t eth_handle, uint32_t phy_addr, uint32_t phy_reg, uint32_t reg_value);
} esp_eth_config_t;
#define ETH_DEFAULT_CONFIG(emac, ephy) {emac, ephy, 2000, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr}
typedef struct
{
    clockid_t clock_id;
} esp_eth_clock_cfg_t;
#define CLOCK_PTP_SYSTEM ((clockid_t)19)
typedef bool (*ts_target_exceed_cb_from_isr_t)(esp_eth_mediator_t *eth, void *user_args);
esp_err_t esp_eth_driver_install(const esp_eth_config_t *config, esp_eth_handle_t *out_hdl);
esp_err_t esp_eth_driver_uninstall(esp_eth_handle_t hdl);
esp_err_t esp_eth_start(esp_eth_handle_t hdl);
esp_err_t esp_eth_stop(esp_eth_handle_t hdl);
esp_err_t esp_eth_update_input_path_info(
    esp_eth_handle_t hdl,
    esp_err_t (*stack_input_info)(esp_eth_handle_t hdl, uint8_t *buffer, uint32_t length, void *priv, void *info),
    void *priv);
esp_err_t esp_eth_transmit(esp_eth_handle_t hdl, void *buf, size_t length);
esp_err_t esp_eth_transmit_ctrl_vargs(esp_eth_handle_t hdl, void *ctrl, uint32_t argc, ...);
esp_err_t esp_eth_ioctl(esp_eth_handle_t hdl, esp_eth_io_cmd_t cmd, void *data);
esp_err_t esp_eth_get_mac_instance(esp_eth_handle_t hdl, esp_eth_mac_t **mac);
esp_eth_mac_t *esp_eth_mac_new_esp32(const eth_esp32_emac_config_t *esp32_config, const eth_mac_config_t *config);
esp_eth_phy_t *esp_eth_phy_new_generic(const eth_phy_config_t *config);
esp_err_t esp_eth_mac_ptp_enable(esp_eth_mac_t *mac, const eth_mac_ptp_config_t *config);
esp_err_t esp_eth_mac_set_ptp_time(esp_eth_mac_t *mac, const eth_mac_time_t *time);
esp_err_t esp_eth_mac_get_ptp_time(esp_eth_mac_t *mac, eth_mac_time_t *time);
esp_err_t esp_eth_mac_adj_ptp_time(esp_eth_mac_t *mac, int32_t adj_ppb);
esp_err_t esp_eth_mac_enable_ts4all(esp_eth_mac_t *mac, bool enable);
esp_err_t esp_eth_mac_set_pps_out_gpio(esp_eth_mac_t *mac, int gpio_num);
esp_err_t esp_eth_mac_set_pps_out_freq(esp_eth_mac_t *mac, uint32_t freq_hz);
esp_err_t esp_eth_clock_init(esp_eth_handle_t eth_hndl, const esp_eth_clock_cfg_t *cfg);
