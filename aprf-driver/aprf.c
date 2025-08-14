#include <linux/list.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/math.h>
#include <linux/log2.h>
#include <net/dst.h>
#include <net/xfrm.h>
#include "mac80211.h"
#include <linux/rtnetlink.h>
#include <linux/etherdevice.h>
#include <linux/platform_device.h>
#include <linux/module.h>
#include <net/genetlink.h>
#include <net/netns/generic.h>
#include <linux/ktime.h>
#include <net/net_namespace.h>
#include <linux/rhashtable.h>
#include <linux/nospec.h>
#include "bp-genetlink.h"
#include "aprf_regdomain.h"
#include <linux/rcupdate.h>
#include <linux/skbuff.h>
#include <linux/random.h>
#include <linux/ieee80211.h>
#include <net/cfg80211.h>

#define WARN_QUEUE 10
#define MAX_QUEUE 20

// Define the structure for RSSI loss mapping
struct rssi_loss_mapping {
    int rssi_threshold;           // RSSI threshold in dBm
    int success_probability;      // Success probability in percentage (0-100%)
};

// Example RSSI loss map based on RSSI ranges
static const struct rssi_loss_mapping rssi_loss_map[] = {
    { -30, 100 },  // RSSI > -30 dBm: 100% success
    { -50, 90 },   // -50 dBm < RSSI <= -30 dBm: 90% success
    { -70, 70 },   // -70 dBm < RSSI <= -50 dBm: 70% success
    { -100, 40 },  // RSSI <= -70 dBm: 40% success
};
#define RSSI_LOSS_MAP_SIZE ARRAY_SIZE(rssi_loss_map)

MODULE_AUTHOR("Aleksandr Loshkarev");
MODULE_DESCRIPTION("Software simulator of 802.11 radio(s)");
MODULE_LICENSE("GPL");

int radios = 0;
module_param(radios, int, 0444);
MODULE_PARM_DESC(radios, "Number of simulated radios");

int channels = 1;
module_param(channels, int, 0444);
MODULE_PARM_DESC(channels, "Number of concurrent channels");

bool paged_rx = false;
module_param(paged_rx, bool, 0644);
MODULE_PARM_DESC(paged_rx, "Use paged SKBs for RX instead of linear ones");

bool rctbl = true;
module_param(rctbl, bool, 0444);
MODULE_PARM_DESC(rctbl, "Handle rate control table");

int default_tx_power_dbm = 20;
module_param(default_tx_power_dbm, int, 0444);
MODULE_PARM_DESC(default_tx_power_dbm, "Default transmission power (dBm)");

int default_interference_level = 10;
module_param(default_interference_level, int, 0444);
MODULE_PARM_DESC(default_interference_level, "Default interference probability percentage");

int interference_distance_threshold = 5;
module_param(interference_distance_threshold, int, 0444);
MODULE_PARM_DESC(interference_distance_threshold, "Distance threshold for interference (meters)");


struct aprf_ap_info {
    struct ieee80211_vif *vif;
    u8 bssid[ETH_ALEN];
    char ssid[32];
    struct ieee80211_channel *channel;
    u32 pos_x;
    u32 pos_y;
    int rssi;
    struct list_head list;
};

static LIST_HEAD(aprf_ap_list);
static DEFINE_SPINLOCK(aprf_ap_lock);
static DEFINE_MUTEX(aprf_ap_update_lock);

// Function to register a new AP
int aprf_register_ap(struct ieee80211_vif *vif, struct ieee80211_channel *chan, u32 x, u32 y, int id)
{
    struct aprf_ap_info *ap;

    ap = kzalloc(sizeof(*ap), GFP_KERNEL);
    if (!ap)
        return -ENOMEM;

    ap->vif = vif;
    snprintf(ap->ssid, sizeof(ap->ssid), "APRF_SSID_%d", id);
    memcpy(ap->bssid, vif->addr, ETH_ALEN); // Assign unique BSSID based on vif's MAC

    ap->channel = chan;
    ap->pos_x = x;
    ap->pos_y = y;
    ap->rssi = -50; // Default RSSI; can be updated based on position

    spin_lock_bh(&aprf_ap_lock);
    list_add_tail(&ap->list, &aprf_ap_list);
    spin_unlock_bh(&aprf_ap_lock);

    return 0;
}

// Function to unregister an AP
void aprf_unregister_ap(struct ieee80211_vif *vif)
{
    struct aprf_ap_info *ap, *tmp;

    spin_lock_bh(&aprf_ap_lock);
    list_for_each_entry_safe(ap, tmp, &aprf_ap_list, list) {
        if (ap->vif == vif) {
            list_del(&ap->list);
            kfree(ap);
            break;
        }
    }
    spin_unlock_bh(&aprf_ap_lock);
}

void assign_unique_bssid(struct aprf_ap_info *ap, int id)
{
    // Example: Modify the last byte based on ID for uniqueness
    ap->bssid[5] += id;
}

static inline int log10_approx(unsigned long x) {
    return (ilog2(x)*301)>>10;
}

// Function to simulate additional packet loss due to interference
static bool simulate_interference(void)
{
    u32 rand_val;
    get_random_bytes(&rand_val, sizeof(rand_val));
    rand_val = rand_val % 100;

    if (rand_val < default_interference_level)
        return true;

    return false;
}

static int calculate_rssi(int distance_m, int tx_power_dbm) {
    // Parameters for the Log-Distance Path Loss Model
    int path_loss_exponent = 2; // Free space
    int reference_distance = 1; // in meters
    int reference_losses = 40;   // in dB at reference distance

    if (distance_m < reference_distance)
        distance_m = reference_distance;

    int path_loss = reference_losses + 10 * path_loss_exponent *
                       log10_approx(distance_m / reference_distance);

    return (tx_power_dbm - path_loss);
}

static bool should_drop_packet(int rssi)
{
    int i;
    int prob = 0;

    // Determine success probability based on RSSI
    for (i = 0; i < ARRAY_SIZE(rssi_loss_map); i++) {
        if (rssi > rssi_loss_map[i].rssi_threshold) {
            prob = rssi_loss_map[i].success_probability;
            break;
        }
    }

    // Generate a random number between 0 and 99
    u32 rand;
    get_random_bytes(&rand, sizeof(rand));
    rand = rand % 100;

    // Apply interference-based additional loss
    if (simulate_interference()) {
        // For example, reduce probability by 20%
        prob -= 20;
        if (prob < 0)
            prob = 0;
    }

    if (rand >= prob)
        return true; // Drop the packet

    return false; // Keep the packet
}


#define CHAN2G(_freq)  { \
    .band = NL80211_BAND_2GHZ, \
    .center_freq = (_freq), \
    .hw_value = (_freq), \
}

#define CHAN5G(_freq) { \
    .band = NL80211_BAND_5GHZ, \
    .center_freq = (_freq), \
    .hw_value = (_freq), \
}

#define CHAN6G(_freq) { \
    .band = NL80211_BAND_6GHZ, \
    .center_freq = (_freq), \
    .hw_value = (_freq), \
}

DEFINE_SPINLOCK(hwsim_radio_lock);

struct hwsim_vif_priv {
    u32 magic;
    u8 bssid[ETH_ALEN];
    u16 aid;
    bool assoc:1;
    bool bcn_en:1;
};

struct hwsim_chanctx_priv
{
    u32 magic;
};

void wifi_hwsim_tx_frame(struct ieee80211_hw* hw, struct sk_buff* skb, struct ieee80211_channel* chan);
inline u64 wifi_hwsim_get_tsf_raw(void);
void hwsim_mcast_del_radio(int id, char* hwname, struct genl_info* info);
inline bool hwsim_chans_compat(struct ieee80211_channel* c1, struct ieee80211_channel* c2);
struct wifi_hwsim_data* get_hwsim_data_ref_from_addr(u8* addr);
bool wifi_hwsim_tx_frame_no_nl(const struct ieee80211_hw* hw, struct sk_buff* skb, struct ieee80211_channel* chan);
void wifi_hwsim_monitor_rx(const struct ieee80211_hw* hw, struct sk_buff* tx_skb, const struct ieee80211_channel* chan);
int hwsim_unicast_netgroup(struct wifi_hwsim_data* data, struct sk_buff* skb, int portid);
int wifi_hwsim_addr_match(struct wifi_hwsim_data* data, u8* addr);
int hwsim_ps_rx_ok(struct wifi_hwsim_data* data, struct sk_buff* skb);
void wifi_hwsim_config_mac_nl(struct ieee80211_hw* hw, u8* addr, bool add);
int hwsim_unicast_netgroup(struct wifi_hwsim_data* data, struct sk_buff* skb, int portid);
int hwsim_new_radio_nl(struct sk_buff* msg, struct genl_info* info);
void hwsim_register_wmediumd(const struct net* net, u32 portid);
int wifi_hwsim_get_radio(struct sk_buff* skb, const struct wifi_hwsim_data* data, u32 portid, u32 seq, struct netlink_callback* cb, int flags);
int hwsim_cmd_rx(struct sk_buff *skb_2, struct genl_info *info);
inline u16 trans_tx_rate_flags_ieee2hwsim(const struct ieee80211_tx_rate* rate);

#define HWSIM_VIF_MAGIC 0x69537748

#ifdef CONFIG_DEBUG
#define HWSIM_CHECK_MAGIC(vif) hwsim_check_magic(vif)
#else
#define HWSIM_CHECK_MAGIC(vif) do { } while (0)
#endif

inline void hwsim_check_magic(struct ieee80211_vif *vif);
inline void hwsim_set_magic(const struct ieee80211_vif *vif);
inline void hwsim_clear_magic(const struct ieee80211_vif *vif);

// STA Private Data
struct hwsim_sta_priv {
    u32 magic;
};

#define HWSIM_STA_MAGIC 0x6d537749

#ifdef CONFIG_DEBUG
#define HWSIM_CHECK_STA_MAGIC(sta) hwsim_check_sta_magic(sta)
#else
#define HWSIM_CHECK_STA_MAGIC(sta) do { } while (0)
#endif

inline void hwsim_check_sta_magic(const struct ieee80211_sta *sta);
inline void hwsim_set_sta_magic(const struct ieee80211_sta *sta);
inline void hwsim_clear_sta_magic(const struct ieee80211_sta *sta);

#define HWSIM_CHANCTX_MAGIC 0x6d53774a

#ifdef CONFIG_DEBUG
#define HWSIM_CHECK_CHANCTX_MAGIC(ctx) hwsim_check_chanctx_magic(ctx)
#else
#define HWSIM_CHECK_CHANCTX_MAGIC(ctx) do { } while (0)
#endif

inline void hwsim_check_chanctx_magic(const struct ieee80211_chanctx_conf *c);
inline void hwsim_set_chanctx_magic(const struct ieee80211_chanctx_conf *c);
inline void hwsim_clear_chanctx_magic(const struct ieee80211_chanctx_conf *c);
void hwsim_mcast_config_msg(struct sk_buff* mcast_skb, struct genl_info* info);

enum {
    HWSIM_CMD_UNSPEC,
    HWSIM_CMD_REGISTER,
    HWSIM_CMD_FRAME,
    HWSIM_CMD_TX_INFO_FRAME,
    HWSIM_CMD_NEW_RADIO,
    HWSIM_CMD_DEL_RADIO,
    HWSIM_CMD_GET_RADIO,
    HWSIM_CMD_CHANGE_RADIO,
    HWSIM_CMD_TX_INFO,
    HWSIM_CMD_RX_INFO,
    HWSIM_CMD_ADD_MAC_ADDR,
    HWSIM_CMD_DEL_MAC_ADDR,
    HWSIM_CMD_START_PMSR,
    HWSIM_CMD_ABORT_PMSR,
    HWSIM_CMD_REPORT_PMSR,
    HWSIM_CMD_SET_POS,
    HWSIM_CMD_GET_POS,
    __HWSIM_CMD_MAX,
};
#define HWSIM_CMD_MAX (_HWSIM_CMD_MAX - 1)

#define HWSIM_CMD_CREATE_RADIO   HWSIM_CMD_NEW_RADIO
#define HWSIM_CMD_DESTROY_RADIO  HWSIM_CMD_DEL_RADIO

enum {
    HWSIM_ATTR_UNSPEC,
    HWSIM_ATTR_ADDR_RECEIVER,
    HWSIM_ATTR_ADDR_TRANSMITTER,
    HWSIM_ATTR_FRAME,
    HWSIM_ATTR_FLAGS,
    HWSIM_ATTR_RX_RATE,
    HWSIM_ATTR_SIGNAL,
    HWSIM_ATTR_TX_INFO,
    HWSIM_ATTR_COOKIE,
    HWSIM_ATTR_CHANNELS,
    HWSIM_ATTR_RADIO_ID,
    HWSIM_ATTR_REG_HINT_ALPHA2,
    HWSIM_ATTR_REG_CUSTOM_REG,
    HWSIM_ATTR_REG_STRICT_REG,
    HWSIM_ATTR_SUPPORT_P2P_DEVICE,
    HWSIM_ATTR_USE_CHANCTX,
    HWSIM_ATTR_DESTROY_RADIO_ON_CLOSE,
    HWSIM_ATTR_RADIO_NAME,
    HWSIM_ATTR_NO_VIF,
    HWSIM_ATTR_FREQ,
    HWSIM_ATTR_PAD,
    HWSIM_ATTR_TX_INFO_FLAGS,
    HWSIM_ATTR_PERM_ADDR,
    HWSIM_ATTR_IFTYPE_SUPPORT,
    HWSIM_ATTR_CIPHER_SUPPORT,
    HWSIM_ATTR_MLO_SUPPORT,
    HWSIM_ATTR_PMSR_SUPPORT,
    HWSIM_ATTR_PMSR_REQUEST,
    HWSIM_ATTR_PMSR_RESULT,
    HWSIM_ATTR_FRAME_HEADER,
    HWSIM_ATTR_FRAME_LENGTH,
    HWSIM_ATTR_FRAME_ID,
    HWSIM_ATTR_RECEIVER_INFO,
    HWSIM_ATTR_POS_X,
    HWSIM_ATTR_POS_Y,
    __HWSIM_ATTR_MAX,
};
#define HWSIM_ATTR_MAX (__HWSIM_ATTR_MAX - 1)

enum hwsim_rate_info_attributes {
    __HWSIM_RATE_INFO_ATTR_INVALID,
    HWSIM_RATE_INFO_ATTR_FLAGS,
    HWSIM_RATE_INFO_ATTR_MCS,
    HWSIM_RATE_INFO_ATTR_LEGACY,
    HWSIM_RATE_INFO_ATTR_NSS,
    HWSIM_RATE_INFO_ATTR_BW,
    HWSIM_RATE_INFO_ATTR_HE_GI,
    HWSIM_RATE_INFO_ATTR_HE_DCM,
    HWSIM_RATE_INFO_ATTR_HE_RU_ALLOC,
    HWSIM_RATE_INFO_ATTR_N_BOUNDED_CH,
    HWSIM_RATE_INFO_ATTR_EHT_GI,
    HWSIM_RATE_INFO_ATTR_EHT_RU_ALLOC,
    /* keep last */
    NUM_HWSIM_RATE_INFO_ATTRS,
    HWSIM_RATE_INFO_ATTR_MAX = NUM_HWSIM_RATE_INFO_ATTRS - 1
};

const struct nla_policy hwsim_rate_info_policy[HWSIM_RATE_INFO_ATTR_MAX + 1] = {
    [HWSIM_RATE_INFO_ATTR_FLAGS] = {.type = NLA_U8},
    [HWSIM_RATE_INFO_ATTR_MCS] = {.type = NLA_U8},
    [HWSIM_RATE_INFO_ATTR_LEGACY] = {.type = NLA_U16},
    [HWSIM_RATE_INFO_ATTR_NSS] = {.type = NLA_U8},
    [HWSIM_RATE_INFO_ATTR_BW] = {.type = NLA_U8},
    [HWSIM_RATE_INFO_ATTR_HE_GI] = {.type = NLA_U8},
    [HWSIM_RATE_INFO_ATTR_HE_DCM] = {.type = NLA_U8},
    [HWSIM_RATE_INFO_ATTR_HE_RU_ALLOC] = {.type = NLA_U8},
    [HWSIM_RATE_INFO_ATTR_N_BOUNDED_CH] = {.type = NLA_U8},
    [HWSIM_RATE_INFO_ATTR_EHT_GI] = {.type = NLA_U8},
    [HWSIM_RATE_INFO_ATTR_EHT_RU_ALLOC] = {.type = NLA_U8},
};

const struct nla_policy hwsim_ftm_result_policy[NL80211_PMSR_FTM_RESP_ATTR_MAX + 1] = {
    [NL80211_PMSR_FTM_RESP_ATTR_FAIL_REASON] = {.type = NLA_U32},
    [NL80211_PMSR_FTM_RESP_ATTR_BURST_INDEX] = {.type = NLA_U16},
    [NL80211_PMSR_FTM_RESP_ATTR_NUM_FTMR_ATTEMPTS] = {.type = NLA_U32},
    [NL80211_PMSR_FTM_RESP_ATTR_NUM_FTMR_SUCCESSES] = {.type = NLA_U32},
    [NL80211_PMSR_FTM_RESP_ATTR_BUSY_RETRY_TIME] = {.type = NLA_U8},
    [NL80211_PMSR_FTM_RESP_ATTR_NUM_BURSTS_EXP] = {.type = NLA_U8},
    [NL80211_PMSR_FTM_RESP_ATTR_BURST_DURATION] = {.type = NLA_U8},
    [NL80211_PMSR_FTM_RESP_ATTR_FTMS_PER_BURST] = {.type = NLA_U8},
    [NL80211_PMSR_FTM_RESP_ATTR_RSSI_AVG] = {.type = NLA_U32},
    [NL80211_PMSR_FTM_RESP_ATTR_RSSI_SPREAD] = {.type = NLA_U32},
    [NL80211_PMSR_FTM_RESP_ATTR_TX_RATE] = NLA_POLICY_NESTED(hwsim_rate_info_policy),
    [NL80211_PMSR_FTM_RESP_ATTR_RX_RATE] = NLA_POLICY_NESTED(hwsim_rate_info_policy),
    [NL80211_PMSR_FTM_RESP_ATTR_RTT_AVG] = {.type = NLA_U64},
    [NL80211_PMSR_FTM_RESP_ATTR_RTT_VARIANCE] = {.type = NLA_U64},
    [NL80211_PMSR_FTM_RESP_ATTR_RTT_SPREAD] = {.type = NLA_U64},
    [NL80211_PMSR_FTM_RESP_ATTR_DIST_AVG] = {.type = NLA_U64},
    [NL80211_PMSR_FTM_RESP_ATTR_DIST_VARIANCE] = {.type = NLA_U64},
    [NL80211_PMSR_FTM_RESP_ATTR_DIST_SPREAD] = {.type = NLA_U64},
    [NL80211_PMSR_FTM_RESP_ATTR_LCI] = {.type = NLA_STRING},
    [NL80211_PMSR_FTM_RESP_ATTR_CIVICLOC] = {.type = NLA_STRING},
};

const struct nla_policy hwsim_pmsr_resp_type_policy[NL80211_PMSR_TYPE_MAX + 1] = {
    [NL80211_PMSR_TYPE_FTM] = NLA_POLICY_NESTED(hwsim_ftm_result_policy),
};

const struct nla_policy hwsim_pmsr_resp_policy[NL80211_PMSR_RESP_ATTR_MAX + 1] = {
    [NL80211_PMSR_RESP_ATTR_STATUS] = {.type = NLA_U32},
    [NL80211_PMSR_RESP_ATTR_HOST_TIME] = {.type = NLA_U64},
    [NL80211_PMSR_RESP_ATTR_AP_TSF] = {.type = NLA_U64},
    [NL80211_PMSR_RESP_ATTR_FINAL] = {.type = NLA_FLAG},
    [NL80211_PMSR_RESP_ATTR_DATA] = NLA_POLICY_NESTED(hwsim_pmsr_resp_type_policy),
};

const struct nla_policy hwsim_pmsr_peer_result_policy[NL80211_PMSR_PEER_ATTR_MAX + 1] = {
    [NL80211_PMSR_PEER_ATTR_ADDR] = NLA_POLICY_ETH_ADDR_COMPAT,
    [NL80211_PMSR_PEER_ATTR_CHAN] = {.type = NLA_REJECT},
    [NL80211_PMSR_PEER_ATTR_REQ] = {.type = NLA_REJECT},
    [NL80211_PMSR_PEER_ATTR_RESP] = NLA_POLICY_NESTED(hwsim_pmsr_resp_policy),
};

const struct nla_policy hwsim_pmsr_peers_result_policy[NL80211_PMSR_ATTR_MAX + 1] = {
    [NL80211_PMSR_ATTR_MAX_PEERS] = {.type = NLA_REJECT},
    [NL80211_PMSR_ATTR_REPORT_AP_TSF] = {.type = NLA_REJECT},
    [NL80211_PMSR_ATTR_RANDOMIZE_MAC_ADDR] = {.type = NLA_REJECT},
    [NL80211_PMSR_ATTR_TYPE_CAPA] = {.type = NLA_REJECT},
    [NL80211_PMSR_ATTR_PEERS] = NLA_POLICY_NESTED_ARRAY(hwsim_pmsr_peer_result_policy),
};

const struct nla_policy hwsim_ftm_capa_policy[NL80211_PMSR_FTM_CAPA_ATTR_MAX + 1] = {
    [NL80211_PMSR_FTM_CAPA_ATTR_ASAP] = {.type = NLA_FLAG},
    [NL80211_PMSR_FTM_CAPA_ATTR_NON_ASAP] = {.type = NLA_FLAG},
    [NL80211_PMSR_FTM_CAPA_ATTR_REQ_LCI] = {.type = NLA_FLAG},
    [NL80211_PMSR_FTM_CAPA_ATTR_REQ_CIVICLOC] = {.type = NLA_FLAG},
    [NL80211_PMSR_FTM_CAPA_ATTR_PREAMBLES] = {.type = NLA_U32},
    [NL80211_PMSR_FTM_CAPA_ATTR_BANDWIDTHS] = {.type = NLA_U32},
    [NL80211_PMSR_FTM_CAPA_ATTR_MAX_BURSTS_EXPONENT] = NLA_POLICY_MAX(NLA_U8, 15),
    [NL80211_PMSR_FTM_CAPA_ATTR_MAX_FTMS_PER_BURST] = NLA_POLICY_MAX(NLA_U8, 31),
    [NL80211_PMSR_FTM_CAPA_ATTR_TRIGGER_BASED] = {.type = NLA_FLAG},
    [NL80211_PMSR_FTM_CAPA_ATTR_NON_TRIGGER_BASED] = {.type = NLA_FLAG},
};

const struct nla_policy hwsim_pmsr_capa_type_policy[NL80211_PMSR_TYPE_MAX + 1] = {
    [NL80211_PMSR_TYPE_FTM] = NLA_POLICY_NESTED(hwsim_ftm_capa_policy),
};

const struct nla_policy hwsim_pmsr_capa_policy[NL80211_PMSR_ATTR_MAX + 1] = {
    [NL80211_PMSR_ATTR_MAX_PEERS] = {.type = NLA_U32},
    [NL80211_PMSR_ATTR_REPORT_AP_TSF] = {.type = NLA_FLAG},
    [NL80211_PMSR_ATTR_RANDOMIZE_MAC_ADDR] = {.type = NLA_FLAG},
    [NL80211_PMSR_ATTR_TYPE_CAPA] = NLA_POLICY_NESTED(hwsim_pmsr_capa_type_policy),
    [NL80211_PMSR_ATTR_PEERS] = {.type = NLA_REJECT}, // only for request.
};

struct hwsim_tx_rate {
    s8 idx;
    u8 count;
} __packed;

const struct nla_policy hwsim_genl_policy[HWSIM_ATTR_MAX + 1] = {
    [HWSIM_ATTR_POS_X] = { .type = NLA_U32 },
    [HWSIM_ATTR_POS_Y] = { .type = NLA_U32 },
    [HWSIM_ATTR_ADDR_RECEIVER] = NLA_POLICY_ETH_ADDR_COMPAT,
    [HWSIM_ATTR_ADDR_TRANSMITTER] = NLA_POLICY_ETH_ADDR_COMPAT,
    [HWSIM_ATTR_FRAME] = {.type = NLA_BINARY, .len = IEEE80211_MAX_DATA_LEN},
    [HWSIM_ATTR_FLAGS] = {.type = NLA_U32},
    [HWSIM_ATTR_RX_RATE] = {.type = NLA_U32},
    [HWSIM_ATTR_SIGNAL] = {.type = NLA_U32},
    [HWSIM_ATTR_TX_INFO] = {.type = NLA_BINARY, .len = IEEE80211_TX_MAX_RATES * sizeof(struct hwsim_tx_rate)},
    [HWSIM_ATTR_COOKIE] = {.type = NLA_U64},
    [HWSIM_ATTR_CHANNELS] = {.type = NLA_U32},
    [HWSIM_ATTR_RADIO_ID] = {.type = NLA_U32},
    [HWSIM_ATTR_REG_HINT_ALPHA2] = {.type = NLA_STRING, .len = 2},
    [HWSIM_ATTR_REG_CUSTOM_REG] = {.type = NLA_U32},
    [HWSIM_ATTR_REG_STRICT_REG] = {.type = NLA_FLAG},
    [HWSIM_ATTR_SUPPORT_P2P_DEVICE] = {.type = NLA_FLAG},
    [HWSIM_ATTR_USE_CHANCTX] = {.type = NLA_FLAG},
    [HWSIM_ATTR_DESTROY_RADIO_ON_CLOSE] = {.type = NLA_FLAG},
    [HWSIM_ATTR_RADIO_NAME] = {.type = NLA_STRING},
    [HWSIM_ATTR_NO_VIF] = {.type = NLA_FLAG},
    [HWSIM_ATTR_FREQ] = {.type = NLA_U32},
    [HWSIM_ATTR_TX_INFO_FLAGS] = {.type = NLA_BINARY},
    [HWSIM_ATTR_PERM_ADDR] = NLA_POLICY_ETH_ADDR_COMPAT,
    [HWSIM_ATTR_IFTYPE_SUPPORT] = {.type = NLA_U32},
    [HWSIM_ATTR_CIPHER_SUPPORT] = {.type = NLA_BINARY},
    [HWSIM_ATTR_MLO_SUPPORT] = {.type = NLA_FLAG},
    [HWSIM_ATTR_PMSR_SUPPORT] = NLA_POLICY_NESTED(hwsim_pmsr_capa_policy),
    [HWSIM_ATTR_PMSR_RESULT] = NLA_POLICY_NESTED(hwsim_pmsr_peers_result_policy),
    [HWSIM_ATTR_FRAME_HEADER] = { .type = NLA_BINARY, .len = 32 /* 4 addr + QoS ctrl*/ },
    [HWSIM_ATTR_FRAME_LENGTH] = { .type = NLA_U32 },
    [HWSIM_ATTR_FRAME_ID] = { .type = NLA_U64 },
    [HWSIM_ATTR_RECEIVER_INFO] = { .type = NLA_BINARY },
};

int hwsim_fops_group_read(void* dat, u64* val);
int hwsim_fops_group_write(void* dat, u64 val);
int hwsim_write_simulate_radar(void* dat, u64 val);
int hwsim_fops_ps_read(void* dat, u64* val);
int hwsim_fops_ps_write(void* dat, u64 val);
int hwsim_fops_rx_rssi_read(void* dat, u64* val);
int hwsim_fops_rx_rssi_write(void* dat, u64 val);

struct rhashtable hwsim_radios_rht;

struct genl_family hwsim_genl_family;

enum hwsim_tx_control_flags {
    HWSIM_TX_CTL_REQ_TX_STATUS    = BIT(0),
    HWSIM_TX_CTL_NO_ACK            = BIT(1),
    HWSIM_TX_STAT_ACK            = BIT(2),
};

enum hwsim_tx_rate_flags {
    WIFI_HWSIM_TX_RC_USE_RTS_CTS        = BIT(0),
    WIFI_HWSIM_TX_RC_USE_CTS_PROTECT    = BIT(1),
    WIFI_HWSIM_TX_RC_USE_SHORT_PREAMBLE = BIT(2),

    /* rate index is an HT/VHT MCS instead of an index */
    WIFI_HWSIM_TX_RC_MCS                = BIT(3),
    WIFI_HWSIM_TX_RC_GREEN_FIELD        = BIT(4),
    WIFI_HWSIM_TX_RC_40_MHZ_WIDTH        = BIT(5),
    WIFI_HWSIM_TX_RC_DUP_DATA            = BIT(6),
    WIFI_HWSIM_TX_RC_SHORT_GI            = BIT(7),
    WIFI_HWSIM_TX_RC_VHT_MCS            = BIT(8),
    WIFI_HWSIM_TX_RC_80_MHZ_WIDTH        = BIT(9),
    WIFI_HWSIM_TX_RC_160_MHZ_WIDTH        = BIT(10),
};

struct hwsim_tx_rate_flag {
    s8 idx;
    u16 flags;
} __packed;

enum {
    HWSIM_VQ_TX,
    HWSIM_VQ_RX,
    HWSIM_NUM_VQS,
};

enum hwsim_regtest {
    HWSIM_REGTEST_DISABLED = 0,
    HWSIM_REGTEST_DRIVER_REG_FOLLOW = 1,
    HWSIM_REGTEST_DRIVER_REG_ALL = 2,
    HWSIM_REGTEST_DIFF_COUNTRY = 3,
    HWSIM_REGTEST_WORLD_ROAM = 4,
    HWSIM_REGTEST_CUSTOM_WORLD = 5,
    HWSIM_REGTEST_CUSTOM_WORLD_2 = 6,
    HWSIM_REGTEST_STRICT_FOLLOW = 7,
    HWSIM_REGTEST_STRICT_ALL = 8,
    HWSIM_REGTEST_STRICT_AND_DRIVER_REG = 9,
    HWSIM_REGTEST_ALL = 10,
};

const u32 hwsim_ciphers[] = {
        WLAN_CIPHER_SUITE_WEP40,
        WLAN_CIPHER_SUITE_WEP104,
        WLAN_CIPHER_SUITE_TKIP,
        WLAN_CIPHER_SUITE_CCMP,
        WLAN_CIPHER_SUITE_CCMP_256,
        WLAN_CIPHER_SUITE_GCMP,
        WLAN_CIPHER_SUITE_GCMP_256,
        WLAN_CIPHER_SUITE_AES_CMAC,
        WLAN_CIPHER_SUITE_BIP_CMAC_256,
        WLAN_CIPHER_SUITE_BIP_GMAC_128,
        WLAN_CIPHER_SUITE_BIP_GMAC_256,
};

const struct ieee80211_rate hwsim_rates[] = {
        { .bitrate = 10 },
        { .bitrate = 20, .flags = IEEE80211_RATE_SHORT_PREAMBLE },
        { .bitrate = 55, .flags = IEEE80211_RATE_SHORT_PREAMBLE },
        { .bitrate = 110, .flags = IEEE80211_RATE_SHORT_PREAMBLE },
        { .bitrate = 60 },
        { .bitrate = 90 },
        { .bitrate = 120 },
        { .bitrate = 180 },
        { .bitrate = 240 },
        { .bitrate = 360 },
        { .bitrate = 480 },
        { .bitrate = 540 }
};

const struct ieee80211_channel hwsim_channels_2ghz[] = {
        CHAN2G(2412), /* Channel 1 */
        CHAN2G(2417), /* Channel 2 */
        CHAN2G(2422), /* Channel 3 */
        CHAN2G(2427), /* Channel 4 */
        CHAN2G(2432), /* Channel 5 */
        CHAN2G(2437), /* Channel 6 */
        CHAN2G(2442), /* Channel 7 */
        CHAN2G(2447), /* Channel 8 */
        CHAN2G(2452), /* Channel 9 */
        CHAN2G(2457), /* Channel 10 */
        CHAN2G(2462), /* Channel 11 */
        CHAN2G(2467), /* Channel 12 */
        CHAN2G(2472), /* Channel 13 */
        CHAN2G(2484), /* Channel 14 */
};

const struct ieee80211_channel hwsim_channels_5ghz[] = {
        CHAN5G(5180), /* Channel 36 */
        CHAN5G(5200), /* Channel 40 */
        CHAN5G(5220), /* Channel 44 */
        CHAN5G(5240), /* Channel 48 */

        CHAN5G(5260), /* Channel 52 */
        CHAN5G(5280), /* Channel 56 */
        CHAN5G(5300), /* Channel 60 */
        CHAN5G(5320), /* Channel 64 */

        CHAN5G(5500), /* Channel 100 */
        CHAN5G(5520), /* Channel 104 */
        CHAN5G(5540), /* Channel 108 */
        CHAN5G(5560), /* Channel 112 */
        CHAN5G(5580), /* Channel 116 */
        CHAN5G(5600), /* Channel 120 */
        CHAN5G(5620), /* Channel 124 */
        CHAN5G(5640), /* Channel 128 */
        CHAN5G(5660), /* Channel 132 */
        CHAN5G(5680), /* Channel 136 */
        CHAN5G(5700), /* Channel 140 */

        CHAN5G(5745), /* Channel 149 */
        CHAN5G(5765), /* Channel 153 */
        CHAN5G(5785), /* Channel 157 */
        CHAN5G(5805), /* Channel 161 */
        CHAN5G(5825), /* Channel 165 */
        CHAN5G(5845), /* Channel 169 */

        CHAN5G(5855), /* Channel 171 */
        CHAN5G(5860), /* Channel 172 */
        CHAN5G(5865), /* Channel 173 */
        CHAN5G(5870), /* Channel 174 */

        CHAN5G(5875), /* Channel 175 */
        CHAN5G(5880), /* Channel 176 */
        CHAN5G(5885), /* Channel 177 */
        CHAN5G(5890), /* Channel 178 */
        CHAN5G(5895), /* Channel 179 */
        CHAN5G(5900), /* Channel 180 */
        CHAN5G(5905), /* Channel 181 */

        CHAN5G(5910), /* Channel 182 */
        CHAN5G(5915), /* Channel 183 */
        CHAN5G(5920), /* Channel 184 */
        CHAN5G(5925), /* Channel 185 */
};

const struct ieee80211_channel hwsim_channels_6ghz[] = {
        CHAN6G(5955), /* Channel 1 */
        CHAN6G(5975), /* Channel 5 */
        CHAN6G(5995), /* Channel 9 */
        CHAN6G(6015), /* Channel 13 */
        CHAN6G(6035), /* Channel 17 */
        CHAN6G(6055), /* Channel 21 */
        CHAN6G(6075), /* Channel 25 */
        CHAN6G(6095), /* Channel 29 */
        CHAN6G(6115), /* Channel 33 */
        CHAN6G(6135), /* Channel 37 */
        CHAN6G(6155), /* Channel 41 */
        CHAN6G(6175), /* Channel 45 */
        CHAN6G(6195), /* Channel 49 */
        CHAN6G(6215), /* Channel 53 */
        CHAN6G(6235), /* Channel 57 */
        CHAN6G(6255), /* Channel 61 */
        CHAN6G(6275), /* Channel 65 */
        CHAN6G(6295), /* Channel 69 */
        CHAN6G(6315), /* Channel 73 */
        CHAN6G(6335), /* Channel 77 */
        CHAN6G(6355), /* Channel 81 */
        CHAN6G(6375), /* Channel 85 */
        CHAN6G(6395), /* Channel 89 */
        CHAN6G(6415), /* Channel 93 */
        CHAN6G(6435), /* Channel 97 */
        CHAN6G(6455), /* Channel 181 */
        CHAN6G(6475), /* Channel 105 */
        CHAN6G(6495), /* Channel 109 */
        CHAN6G(6515), /* Channel 113 */
        CHAN6G(6535), /* Channel 117 */
        CHAN6G(6555), /* Channel 121 */
        CHAN6G(6575), /* Channel 125 */
        CHAN6G(6595), /* Channel 129 */
        CHAN6G(6615), /* Channel 133 */
        CHAN6G(6635), /* Channel 137 */
        CHAN6G(6655), /* Channel 141 */
        CHAN6G(6675), /* Channel 145 */
        CHAN6G(6695), /* Channel 149 */
        CHAN6G(6715), /* Channel 153 */
        CHAN6G(6735), /* Channel 157 */
        CHAN6G(6755), /* Channel 161 */
        CHAN6G(6775), /* Channel 165 */
        CHAN6G(6795), /* Channel 169 */
        CHAN6G(6815), /* Channel 173 */
        CHAN6G(6835), /* Channel 177 */
        CHAN6G(6855), /* Channel 181 */
        CHAN6G(6875), /* Channel 185 */
        CHAN6G(6895), /* Channel 189 */
        CHAN6G(6915), /* Channel 193 */
        CHAN6G(6935), /* Channel 197 */
        CHAN6G(6955), /* Channel 201 */
        CHAN6G(6975), /* Channel 205 */
        CHAN6G(6995), /* Channel 209 */
        CHAN6G(7015), /* Channel 213 */
        CHAN6G(7035), /* Channel 217 */
        CHAN6G(7055), /* Channel 221 */
        CHAN6G(7075), /* Channel 225 */
        CHAN6G(7095), /* Channel 229 */
        CHAN6G(7115), /* Channel 233 */
};

struct wifi_hwsim_link_data {
    u32 link_id;
    u64 beacon_int; /* beacon interval in us */
    struct hrtimer beacon_timer;
};

struct hwsim_new_radio_params
{
    unsigned int channels;
    const char* reg_alpha2;
    const struct ieee80211_regdomain* regd;
    bool reg_strict;
    bool use_chanctx;
    u32 pos_x;
    u32 pos_y;
    bool destroy_on_close;
    const char* hwname;
    bool no_vif;
    const u8* perm_addr;
    u32 iftypes;
    u32* ciphers;
    u8 n_ciphers;
    const struct cfg80211_pmsr_capabilities* pmsr_capa;
};

#define HWSIM_MESH_BIT 0

#define HWSIM_DEFAULT_IF_LIMIT \
    (BIT(NL80211_IFTYPE_STATION) | \
     BIT(NL80211_IFTYPE_AP) | \
     HWSIM_MESH_BIT)

#define HWSIM_IFTYPE_SUPPORT_MASK \
    (BIT(NL80211_IFTYPE_STATION) | \
     BIT(NL80211_IFTYPE_AP) | \
     BIT(NL80211_IFTYPE_ADHOC) | \
     BIT(NL80211_IFTYPE_MESH_POINT) | \
     BIT(NL80211_IFTYPE_OCB))

struct wifi_hwsim_data {
    struct list_head list;
    struct list_head interface_list;
    spinlock_t if_lock;
    struct rcu_head rcu_head;
    struct rhash_head rht;
    struct ieee80211_hw *hw;
    struct device *dev;
    struct ieee80211_supported_band bands[NUM_NL80211_BANDS];
    struct ieee80211_channel channels_2ghz[ARRAY_SIZE(hwsim_channels_2ghz)];
    struct ieee80211_channel channels_5ghz[ARRAY_SIZE(hwsim_channels_5ghz)];
    struct ieee80211_channel channels_6ghz[ARRAY_SIZE(hwsim_channels_6ghz)];
    struct ieee80211_rate rates[ARRAY_SIZE(hwsim_rates)];
    struct ieee80211_iface_combination if_combination;
    struct ieee80211_iface_limit if_limits[3];
    int n_if_limits;

    u32 ciphers[ARRAY_SIZE(hwsim_ciphers)];

    struct mac_address addresses[2];
    struct ieee80211_chanctx_conf *chanctx;
    int channels, idx;
    bool use_chanctx;
    bool destroy_on_close;
    u32 portid;
    char alpha2[2];
    const struct ieee80211_regdomain *regd;

    struct ieee80211_channel *tmp_chan;
    struct ieee80211_channel *roc_chan;
    u32 roc_duration;
    struct delayed_work roc_start;
    struct delayed_work roc_done;
    struct delayed_work hw_scan;
    struct cfg80211_scan_request *hw_scan_request;
    struct ieee80211_vif *hw_scan_vif;
    int scan_chan_idx;
    u8 scan_addr[ETH_ALEN];
    struct {
        struct ieee80211_channel *channel;
        unsigned long next_start, start, end;
    } survey_data[ARRAY_SIZE(hwsim_channels_2ghz) +
                  ARRAY_SIZE(hwsim_channels_5ghz) +
                  ARRAY_SIZE(hwsim_channels_6ghz)];

    struct ieee80211_channel *channel;
    enum nl80211_chan_width bw;
    u64 beacon_int; /* beacon interval in us */
    unsigned int rx_filter;
    bool started, idle, scanning;
    struct mutex mutex;
    struct hrtimer beacon_timer;
    enum ps_mode {
        PS_DISABLED, PS_ENABLED, PS_AUTO_POLL, PS_MANUAL_POLL
    } ps;
    bool ps_poll_pending;

    u64 pending_cookie;
    struct sk_buff_head pending; /* packets pending */
    /*
     * Only radios in the same group can communicate together (the
     * channel has to match too). Each bit represents a group. A
     * radio can be in more than one group.
     */
    u64 group;

    /* group shared by radios created in the same netns */
    int netgroup;
    /* wmediumd portid responsible for netgroup of this radio */
    u32 wmediumd;

    /* difference between this hw's clock and the real clock, in usecs */
    s64 tsf_offset;
    s64 bcn_delta;
    /* absolute beacon transmission time. Used to cover up "tx" delay. */
    u64 abs_bcn_ts;

    /* Stats */
    u64 tx_pkts;
    u64 rx_pkts;
    u64 tx_bytes;
    u64 rx_bytes;
    u64 tx_dropped;
    u64 tx_failed;

    /* RSSI in rx status of the receiver */
    int rx_rssi;

    /* only used when pmsr capability is supplied */
    struct cfg80211_pmsr_capabilities pmsr_capa;
    struct cfg80211_pmsr_request *pmsr_request;
    struct wireless_dev *pmsr_request_wdev;

    struct wifi_hwsim_link_data link_data[15];
    struct rhashtable chanctx_table;
    u32 pos_x;
    u32 pos_y;
    struct mutex pos_mutex;
};

const struct rhashtable_params hwsim_rht_params = {
    .nelem_hint = 10000,
    .automatic_shrinking = true,
    .key_len = ETH_ALEN,
    .key_offset = offsetof(struct wifi_hwsim_data, addresses[1]),
    .head_offset = offsetof(struct wifi_hwsim_data, rht),
};

static bool should_simulate_interference(struct ieee80211_channel* chan,
                                         struct wifi_hwsim_data *tx_data,
                                         struct wifi_hwsim_data *rx_data)
{
    int distance = int_sqrt(tx_data->pos_x - rx_data->pos_x)*(tx_data->pos_x - rx_data->pos_x) +
                           (tx_data->pos_y - rx_data->pos_y)*(tx_data->pos_y - rx_data->pos_y);

    if (distance < interference_distance_threshold) {
        // Increase interference probability for closer radios
        return true;
    }

    /* Randomly determine interference based on default_interference_level */
    u32 rand_val;
    get_random_bytes(&rand_val, sizeof(rand_val));
    rand_val = rand_val % 100;

    if (rand_val < default_interference_level)
        return true;

    return false;
}


int hwsim_set_position(struct sk_buff *skb, struct genl_info* info)
{
    struct wifi_hwsim_data* data;
    u32 pos_x, pos_y;

    if (!info->attrs[HWSIM_ATTR_RADIO_ID] ||
        !info->attrs[HWSIM_ATTR_POS_X] ||
        !info->attrs[HWSIM_ATTR_POS_Y])
        return -EINVAL;

    u32 radio_id = nla_get_u32(info->attrs[HWSIM_ATTR_RADIO_ID]);
    data = rhashtable_lookup_fast(&hwsim_radios_rht,
                                  &radio_id,
                                  hwsim_rht_params);
    if (!data)
        return -ENODEV;

    pos_x = nla_get_u32(info->attrs[HWSIM_ATTR_POS_X]);
    pos_y = nla_get_u32(info->attrs[HWSIM_ATTR_POS_Y]);

    mutex_lock(&data->pos_mutex);
    data->pos_x = pos_x;
    data->pos_y = pos_y;
    mutex_unlock(&data->pos_mutex);

    // Notify user-space about the position update if necessary
    // ...

    return 0;
}

int hwsim_get_position(struct sk_buff* skb, struct genl_info* info)
{
    struct wifi_hwsim_data* data;
    struct sk_buff* msg;
    void* msg_head;

    if (!info->attrs[HWSIM_ATTR_RADIO_ID])
        return -EINVAL;

    u32 radio_id = nla_get_u32(info->attrs[HWSIM_ATTR_RADIO_ID]);
    data = rhashtable_lookup_fast(&hwsim_radios_rht,
                                  &radio_id,
                                  hwsim_rht_params);
    if (!data)
        return -ENODEV;

    msg = genlmsg_new(GENLMSG_DEFAULT_SIZE, GFP_KERNEL);
    if (!msg)
        return -ENOMEM;

    msg_head = genlmsg_put(msg, info->snd_portid, info->snd_seq,
                           &hwsim_genl_family, 0, HWSIM_CMD_GET_POS);
    if (!msg_head)
        goto err;

    mutex_lock(&data->pos_mutex);
    if (nla_put_u32(msg, HWSIM_ATTR_POS_X, data->pos_x) ||
        nla_put_u32(msg, HWSIM_ATTR_POS_Y, data->pos_y)) {
        mutex_unlock(&data->pos_mutex);
        goto err;
        }
    mutex_unlock(&data->pos_mutex);

    genlmsg_end(msg, msg_head);

    return genlmsg_reply(msg, info);

    err:
        nlmsg_free(msg);
    return -EMSGSIZE;
}

static void aprf_inject_scan_results(struct wifi_hwsim_data *scanning_radio, 
                                    struct cfg80211_scan_request *req)
{
    struct aprf_ap_info *ap;
    struct cfg80211_bss *bss;
    u32 delta_y, distance_sq;

    spin_lock_bh(&aprf_ap_lock);
    list_for_each_entry(ap, &aprf_ap_list, list) {
        u32 delta_x = scanning_radio->pos_x - ap->pos_x;
        delta_y = scanning_radio->pos_y - ap->pos_y;
        distance_sq = delta_x * delta_x + delta_y * delta_y;
        ap->rssi = calculate_rssi(int_sqrt(distance_sq), default_tx_power_dbm);

        /* Report BSS information using proper cfg80211 API */
        bss = cfg80211_inform_bss(
            scanning_radio->hw->wiphy,
            ap->channel,
            CFG80211_BSS_FTYPE_UNKNOWN,
            ap->bssid,
            0,
            0,
            0,
            ap->ssid,
            strlen(ap->ssid),
            ap->rssi * 100,  /* Convert dBm to mBm */
            GFP_ATOMIC       /* Required for atomic context */
        );

        if (bss) {
            /* Update BSS metadata if needed */
            cfg80211_put_bss(scanning_radio->hw->wiphy, bss);
        }
    }
    spin_unlock_bh(&aprf_ap_lock);

    /* Complete scan with proper timing */
    struct cfg80211_scan_info info = {
        .aborted = false,
    };
    cfg80211_scan_done(req, &info);
}

struct hwsim_itf_recv_info {
    u8 mac_addr[ETH_ALEN];
    u32 signal;
} __packed __aligned(1);

LIST_HEAD(hwsim_radios);

int hwsim_radio_idx;
int hwsim_radios_generation = 1;

struct platform_driver wifi_hwsim_driver = {
    .driver = {
        .name = "aprf",
    },
};

struct hwsim_radiotap_hdr
{
    struct ieee80211_radiotap_header hdr;
    __le64 rt_tsft;
    u8 rt_flags;
    u8 rt_rate;
    __le16 rt_channel;
    __le16 rt_chbitmask;
}
__packed;

struct hwsim_radiotap_ack_hdr
{
    struct ieee80211_radiotap_header hdr;
    u8 rt_flags;
    u8 pad;
    __le16 rt_channel;
    __le16 rt_chbitmask;
}
__packed;

enum hwsim_multicast_groups
{
    HWSIM_MCGRP_CONFIG,
};

const struct genl_multicast_group hwsim_mcgrps[] = {
    [HWSIM_MCGRP_CONFIG] = {.name = "config",},
};

struct wifi_hwsim_addr_match_data
{
    u8 addr[ETH_ALEN];
    bool ret;
};

struct tx_iter_data
{
    struct ieee80211_channel* channel;
    bool receive;
};

unsigned int hwsim_net_id;

DEFINE_IDA(hwsim_netgroup_ida);

struct hwsim_net
{
    int netgroup;
    u32 wmediumd;
};

inline int hwsim_net_get_netgroup(const struct net* net)
{
    const struct hwsim_net* hwsim_net = net_generic(net, hwsim_net_id);

    return hwsim_net->netgroup;
}

inline int hwsim_net_set_netgroup(const struct net* net)
{
    struct hwsim_net* hwsim_net = net_generic(net, hwsim_net_id);

    hwsim_net->netgroup = ida_simple_get(&hwsim_netgroup_ida,
                                         0, 0, GFP_KERNEL);
    return hwsim_net->netgroup >= 0 ? 0 : -ENOMEM;
}

inline u32 hwsim_net_get_wmediumd(const struct net* net)
{
    const struct hwsim_net* hwsim_net = net_generic(net, hwsim_net_id);

    return hwsim_net->wmediumd;
}

inline void hwsim_net_set_wmediumd(const struct net* net, u32 portid)
{
    struct hwsim_net* hwsim_net = net_generic(net, hwsim_net_id);

    hwsim_net->wmediumd = portid;
}

struct class* hwsim_class;

struct net_device* hwsim_mon; /* global monitor netdev */

#define DEFAULT_RX_RSSI -50

#define OUI_QCA 0x001374
#define QCA_NL80211_SUBCMD_TEST 1

extern int hwsim_tx_virtio(struct wifi_hwsim_data *data,
               struct sk_buff *skb);

netdev_tx_t hwsim_mon_xmit(struct sk_buff* skb,
                              struct net_device* dev)
{
    /* TODO: allow packet injection */
    dev_kfree_skb(skb);
    return NETDEV_TX_OK;
}

void hwsim_send_nullfunc(const struct wifi_hwsim_data* data, u8* mac, struct ieee80211_vif* vif, int ps)
{
    const struct hwsim_vif_priv* vp = (void*)vif->drv_priv;
    struct ieee80211_hdr* hdr;

    if (!vp->assoc)
        return;

    struct sk_buff* skb = dev_alloc_skb(sizeof(*hdr));
    if (!skb)
        return;
    hdr = skb_put(skb, sizeof(*hdr) - ETH_ALEN);
    hdr->frame_control = cpu_to_le16(IEEE80211_FTYPE_DATA |
        IEEE80211_STYPE_NULLFUNC |
        IEEE80211_FCTL_TODS |
        (ps ? IEEE80211_FCTL_PM : 0));
    hdr->duration_id = cpu_to_le16(0);
    memcpy(hdr->addr1, vp->bssid, ETH_ALEN);
    memcpy(hdr->addr2, mac, ETH_ALEN);
    memcpy(hdr->addr3, vp->bssid, ETH_ALEN);

    struct ieee80211_tx_info* cb = IEEE80211_SKB_CB(skb);
    cb->control.rates[0].count = 1;
    cb->control.rates[1].idx = -1;

    rcu_read_lock();
    wifi_hwsim_tx_frame(data->hw, skb,
                        rcu_dereference(vif->chanctx_conf)->def.chan);
    rcu_read_unlock();
}

void hwsim_send_nullfunc_ps(void* dat, u8* mac,
                                   struct ieee80211_vif* vif)
{
    const struct wifi_hwsim_data* data = dat;
    hwsim_send_nullfunc(data, mac, vif, 1);
}

void hwsim_send_nullfunc_no_ps(void* dat, u8* mac,
                                      struct ieee80211_vif* vif)
{
    const struct wifi_hwsim_data* data = dat;
    hwsim_send_nullfunc(data, mac, vif, 0);
}

void wifi_hwsim_beacon_tx(void* arg, u8* mac,
                                 struct ieee80211_vif* vif)
{
    struct wifi_hwsim_data* data = arg;
    struct ieee80211_hw* hw = data->hw;
    /* TODO: get MCS */
    int bitrate = 100;

    HWSIM_CHECK_MAGIC(vif);

    if (vif->type != NL80211_IFTYPE_AP &&
        vif->type != NL80211_IFTYPE_MESH_POINT &&
        vif->type != NL80211_IFTYPE_ADHOC &&
        vif->type != NL80211_IFTYPE_OCB)
        return;

    struct sk_buff* skb = ieee80211_beacon_get(hw, vif);
    if (skb == NULL)
        return;
    struct ieee80211_tx_info* info = IEEE80211_SKB_CB(skb);
    if (ieee80211_hw_check(hw, SUPPORTS_RC_TABLE))
        ieee80211_get_tx_rates(vif, NULL, skb,
                               info->control.rates,
                               ARRAY_SIZE(info->control.rates));

    const struct ieee80211_rate* txrate = ieee80211_get_tx_rate(hw, info);
    if (txrate)
        bitrate = txrate->bitrate;

    struct ieee80211_mgmt* mgmt = (struct ieee80211_mgmt*)skb->data;
    /* fake header transmission time */
    data->abs_bcn_ts = wifi_hwsim_get_tsf_raw();

        mgmt->u.beacon.timestamp = cpu_to_le64(data->abs_bcn_ts +
            data->tsf_offset +
            24 * 8 * 10 /
            bitrate);


    wifi_hwsim_tx_frame(hw, skb,
                        rcu_dereference(vif->chanctx_conf)->def.chan);

    while ((skb = ieee80211_get_buffered_bc(hw, vif)) != NULL)
    {
        wifi_hwsim_tx_frame(hw, skb,
                            rcu_dereference(vif->chanctx_conf)->def.chan);
    }

    if (vif->csa_active && ieee80211_beacon_cntdwn_is_complete(vif))
        ieee80211_csa_finish(vif);
}

enum hrtimer_restart wifi_hwsim_beacon(struct hrtimer* timer)
{
    struct wifi_hwsim_data* data =
        container_of(timer, struct wifi_hwsim_data, beacon_timer);
    struct ieee80211_hw* hw = data->hw;
    u64 bcn_int = data->beacon_int;

    if (!data->started)
        return HRTIMER_NORESTART;

    ieee80211_iterate_active_interfaces_atomic(
        hw, IEEE80211_IFACE_ITER_NORMAL,
        wifi_hwsim_beacon_tx, data);

    /* beacon at new TBTT + beacon interval */
    if (data->bcn_delta)
    {
        bcn_int -= data->bcn_delta;
        data->bcn_delta = 0;
    }
    hrtimer_forward_now(&data->beacon_timer,
                        ns_to_ktime(bcn_int * NSEC_PER_USEC));
    return HRTIMER_RESTART;
}

void hwsim_send_ps_poll(void* dat, u8* mac, struct ieee80211_vif* vif)
{
    const struct wifi_hwsim_data* data = dat;
    const struct hwsim_vif_priv* vp = (void*)vif->drv_priv;
    struct ieee80211_pspoll* pspoll;

    if (!vp->assoc)
        return;

    struct sk_buff* skb = dev_alloc_skb(sizeof(*pspoll));
    if (!skb)
        return;
    pspoll = skb_put(skb, sizeof(*pspoll));
    pspoll->frame_control = cpu_to_le16(IEEE80211_FTYPE_CTL |
        IEEE80211_STYPE_PSPOLL |
        IEEE80211_FCTL_PM);
    pspoll->aid = cpu_to_le16(0xc000 | vp->aid);
    memcpy(pspoll->bssid, vp->bssid, ETH_ALEN);
    memcpy(pspoll->ta, mac, ETH_ALEN);

    rcu_read_lock();
    wifi_hwsim_tx_frame(data->hw, skb,
                        rcu_dereference(vif->chanctx_conf)->def.chan);
    rcu_read_unlock();
}

void wifi_hwsim_sta_rc_update(struct ieee80211_hw* hw,
                                     struct ieee80211_vif* vif,
                                     struct ieee80211_sta* sta,
                                     u32 changed)
{
   // struct wifi_hwsim_data* data = hw->priv;
   // u32 bw = U32_MAX;
   // int link_id;

    // rcu_read_lock();
    // for (link_id = 0;
    //      link_id < ARRAY_SIZE(vif->link_conf);
    //      link_id++)
    // {
    //     enum nl80211_chan_width confbw = NL80211_CHAN_WIDTH_20_NOHT;
        // struct ieee80211_bss_conf* vif_conf;
        // struct ieee80211_link_sta* link_sta;
        //
        // link_sta = rcu_dereference(sta->link[link_id]);
        //
        // if (!link_sta)
        //     continue;

        //      switch (link_sta->bandwidth) {
        // #define C(_bw) case IEEE80211_STA_RX_BW_##_bw: bw = _bw; break
        //      C(20);
        //      C(40);
        //      C(80);
        //      C(160);
        //      // C(320);
        // #undef C
        //      }
    //
    // if (!data->use_chanctx) {
    // 	confbw = data->bw;
    // } else {
    // struct ieee80211_chanctx_conf *chanctx_conf;

        // vif_conf = rcu_dereference(vif->link_conf[link_id]);
        // if (WARN_ON(!vif_conf))
        // 	continue;

        // chanctx_conf = rcu_dereference(vif_conf->chanctx_conf);
        //
        // if (!WARN_ON(!chanctx_conf))
        // 	confbw = chanctx_conf->def.width;
        // }
        //
        // WARN(bw > hwsim_get_chanwidth(confbw),
        //      "intf %pM [link=%d]: bad STA %pM bandwidth %d MHz (%d) > channel config %d MHz (%d)\n",
        //      vif->addr, link_id, sta->addr, bw,/* sta->deflink.bandwidth*/0,
        //      hwsim_get_chanwidth(data->bw), data->bw);
        //
        //
        // }
    //rcu_read_unlock();
}

int wifi_hwsim_sta_add(struct ieee80211_hw* hw,
                              struct ieee80211_vif* vif,
                              struct ieee80211_sta* sta)
{
    HWSIM_CHECK_MAGIC(vif);
    hwsim_set_sta_magic(sta);

    return 0;
}

int wifi_hwsim_sta_remove(struct ieee80211_hw* hw,
                                 struct ieee80211_vif* vif,
                                 struct ieee80211_sta* sta)
{
    HWSIM_CHECK_MAGIC(vif);
    hwsim_clear_sta_magic(sta);

    return 0;
}

int wifi_hwsim_sta_state(struct ieee80211_hw* hw,
                                struct ieee80211_vif* vif,
                                struct ieee80211_sta* sta,
                                const enum ieee80211_sta_state old_state,
                                const enum ieee80211_sta_state new_state)
{
    if (new_state == IEEE80211_STA_NOTEXIST)
        return wifi_hwsim_sta_remove(hw, vif, sta);

    if (old_state == IEEE80211_STA_NOTEXIST)
        return wifi_hwsim_sta_add(hw, vif, sta);

    /*
     * when client is authorized (AP station marked as such),
     * enable all links
     */
    // if (vif->type == NL80211_IFTYPE_STATION &&
    //     new_state == IEEE80211_STA_AUTHORIZED && !sta->tdls)

    // ieee80211_set_active_links_async(vif,
    //                   ieee80211_vif_usable_links(vif));

    return 0;
}

void wifi_hwsim_sta_notify(struct ieee80211_hw* hw,
                                  struct ieee80211_vif* vif,
                                  enum sta_notify_cmd cmd,
                                  struct ieee80211_sta* sta)
{
    HWSIM_CHECK_MAGIC(vif);

    switch (cmd)
    {
    case STA_NOTIFY_SLEEP:
    case STA_NOTIFY_AWAKE:
        /* TODO: make good use of these flags */
        break;
    default:
        break;
    }
}

inline void hwsim_check_magic(struct ieee80211_vif *vif) {
    struct hwsim_vif_priv *vp = (void *)vif->drv_priv;
    WARN_ON(vp->magic != HWSIM_VIF_MAGIC);
}

inline void hwsim_set_magic(const struct ieee80211_vif *vif) {
    struct hwsim_vif_priv *vp = (void *)vif->drv_priv;
    vp->magic = HWSIM_VIF_MAGIC;
}

inline void hwsim_clear_magic(const struct ieee80211_vif *vif) {
    struct hwsim_vif_priv *vp = (void *)vif->drv_priv;
    vp->magic = 0;
}

inline void hwsim_check_sta_magic(const struct ieee80211_sta *sta) {
    const struct hwsim_sta_priv *sp = (void *)sta->drv_priv;
    WARN_ON(sp->magic != HWSIM_STA_MAGIC);
}

inline void hwsim_set_sta_magic(const struct ieee80211_sta *sta) {
    struct hwsim_sta_priv *sp = (void *)sta->drv_priv;
    sp->magic = HWSIM_STA_MAGIC;
}

inline void hwsim_clear_sta_magic(const struct ieee80211_sta *sta) {
    struct hwsim_sta_priv *sp = (void *)sta->drv_priv;
    sp->magic = 0;
}

inline void hwsim_check_chanctx_magic(const struct ieee80211_chanctx_conf *c) {
    const struct hwsim_chanctx_priv *cp = (void *)c->drv_priv;
    WARN_ON(cp->magic != HWSIM_CHANCTX_MAGIC);
}

inline void hwsim_set_chanctx_magic(const struct ieee80211_chanctx_conf *c) {
    struct hwsim_chanctx_priv *cp = (void *)c->drv_priv;
    cp->magic = HWSIM_CHANCTX_MAGIC;
}

inline void hwsim_clear_chanctx_magic(const struct ieee80211_chanctx_conf *c) {
    struct hwsim_chanctx_priv *cp = (void *)c->drv_priv;
    cp->magic = 0;
}

int append_radio_msg(struct sk_buff* skb, int id,
                            const struct hwsim_new_radio_params* param)
{
    int ret = nla_put_u32(skb, HWSIM_ATTR_RADIO_ID, id);
    if (ret < 0)
        return ret;

    if (param->channels)
    {
        ret = nla_put_u32(skb, HWSIM_ATTR_CHANNELS, param->channels);
        if (ret < 0)
            return ret;
    }

    if (param->reg_alpha2)
    {
        ret = nla_put(skb, HWSIM_ATTR_REG_HINT_ALPHA2, 2,
                      param->reg_alpha2);
        if (ret < 0)
            return ret;
    }

    if (param->regd)
    {
        int i;
        for (i = 0; i < ARRAY_SIZE(hwsim_world_regdom_custom); i++)
        {
            if (hwsim_world_regdom_custom[i] != param->regd)
                continue;

            ret = nla_put_u32(skb, HWSIM_ATTR_REG_CUSTOM_REG, i);
            if (ret < 0)
                return ret;
            break;
        }
    }

    if (param->reg_strict)
    {
        ret = nla_put_flag(skb, HWSIM_ATTR_REG_STRICT_REG);
        if (ret < 0)
            return ret;
    }

    if (param->use_chanctx)
    {
        ret = nla_put_flag(skb, HWSIM_ATTR_USE_CHANCTX);
        if (ret < 0)
            return ret;
    }

    if (param->hwname)
    {
        ret = nla_put(skb, HWSIM_ATTR_RADIO_NAME,
                      strlen(param->hwname), param->hwname);
        if (ret < 0)
            return ret;
    }

    return 0;
}

void hwsim_mcast_new_radio(int id, struct genl_info* info,
                                  const struct hwsim_new_radio_params* param)
{
    struct sk_buff* mcast_skb = genlmsg_new(GENLMSG_DEFAULT_SIZE, GFP_KERNEL);
    if (!mcast_skb)
        return;

    void* data = genlmsg_put(mcast_skb, 0, 0, &hwsim_genl_family, 0,
                             HWSIM_CMD_NEW_RADIO);
    if (!data)
        goto out_err;

    if (append_radio_msg(mcast_skb, id, param) < 0)
        goto out_err;

    genlmsg_end(mcast_skb, data);

    hwsim_mcast_config_msg(mcast_skb, info);
    return;

out_err:
    nlmsg_free(mcast_skb);
}

const struct ieee80211_sband_iftype_data he_capa_2ghz[] = {
    {
        /* TODO: should we support other types, e.g., P2P?*/
        .types_mask = BIT(NL80211_IFTYPE_STATION) |
        BIT(NL80211_IFTYPE_AP),
        .he_cap = {
            .has_he = true,
            .he_cap_elem = {
                .mac_cap_info[0] =
                IEEE80211_HE_MAC_CAP0_HTC_HE,
                .mac_cap_info[1] =
                IEEE80211_HE_MAC_CAP1_TF_MAC_PAD_DUR_16US |
                IEEE80211_HE_MAC_CAP1_MULTI_TID_AGG_RX_QOS_8,
                .mac_cap_info[2] =
                IEEE80211_HE_MAC_CAP2_BSR |
                IEEE80211_HE_MAC_CAP2_MU_CASCADING |
                IEEE80211_HE_MAC_CAP2_ACK_EN,
                .mac_cap_info[3] =
                IEEE80211_HE_MAC_CAP3_OMI_CONTROL |
                IEEE80211_HE_MAC_CAP3_MAX_AMPDU_LEN_EXP_EXT_3,
                .mac_cap_info[4] = IEEE80211_HE_MAC_CAP4_AMSDU_IN_AMPDU,
                .phy_cap_info[1] =
                IEEE80211_HE_PHY_CAP1_PREAMBLE_PUNC_RX_MASK |
                IEEE80211_HE_PHY_CAP1_DEVICE_CLASS_A |
                IEEE80211_HE_PHY_CAP1_LDPC_CODING_IN_PAYLOAD |
                IEEE80211_HE_PHY_CAP1_MIDAMBLE_RX_TX_MAX_NSTS,
                .phy_cap_info[2] =
                IEEE80211_HE_PHY_CAP2_NDP_4x_LTF_AND_3_2US |
                IEEE80211_HE_PHY_CAP2_STBC_TX_UNDER_80MHZ |
                IEEE80211_HE_PHY_CAP2_STBC_RX_UNDER_80MHZ |
                IEEE80211_HE_PHY_CAP2_UL_MU_FULL_MU_MIMO |
                IEEE80211_HE_PHY_CAP2_UL_MU_PARTIAL_MU_MIMO,

                /* Leave all the other PHY capability bytes
 * unset, as DCM, beam forming, RU and PPE
 * threshold information are not supported
 */
            },
            .he_mcs_nss_supp = {
                .rx_mcs_80 = cpu_to_le16(0xfffa),
                .tx_mcs_80 = cpu_to_le16(0xfffa),
                .rx_mcs_160 = cpu_to_le16(0xffff),
                .tx_mcs_160 = cpu_to_le16(0xffff),
                .rx_mcs_80p80 = cpu_to_le16(0xffff),
                .tx_mcs_80p80 = cpu_to_le16(0xffff),
            },
        },
    },
};

const struct ieee80211_sband_iftype_data he_capa_5ghz[] = {
    {
        /* TODO: should we support other types, e.g., P2P?*/
        .types_mask = BIT(NL80211_IFTYPE_STATION) |
        BIT(NL80211_IFTYPE_AP),
        .he_cap = {
            .has_he = true,
            .he_cap_elem = {
                .mac_cap_info[0] =
                IEEE80211_HE_MAC_CAP0_HTC_HE,
                .mac_cap_info[1] =
                IEEE80211_HE_MAC_CAP1_TF_MAC_PAD_DUR_16US |
                IEEE80211_HE_MAC_CAP1_MULTI_TID_AGG_RX_QOS_8,
                .mac_cap_info[2] =
                IEEE80211_HE_MAC_CAP2_BSR |
                IEEE80211_HE_MAC_CAP2_MU_CASCADING |
                IEEE80211_HE_MAC_CAP2_ACK_EN,
                .mac_cap_info[3] =
                IEEE80211_HE_MAC_CAP3_OMI_CONTROL |
                IEEE80211_HE_MAC_CAP3_MAX_AMPDU_LEN_EXP_EXT_3,
                .mac_cap_info[4] = IEEE80211_HE_MAC_CAP4_AMSDU_IN_AMPDU,
                .phy_cap_info[0] =
                IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_80MHZ_IN_5G |
                IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_160MHZ_IN_5G |
                IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_80PLUS80_MHZ_IN_5G,
                .phy_cap_info[1] =
                IEEE80211_HE_PHY_CAP1_PREAMBLE_PUNC_RX_MASK |
                IEEE80211_HE_PHY_CAP1_DEVICE_CLASS_A |
                IEEE80211_HE_PHY_CAP1_LDPC_CODING_IN_PAYLOAD |
                IEEE80211_HE_PHY_CAP1_MIDAMBLE_RX_TX_MAX_NSTS,
                .phy_cap_info[2] =
                IEEE80211_HE_PHY_CAP2_NDP_4x_LTF_AND_3_2US |
                IEEE80211_HE_PHY_CAP2_STBC_TX_UNDER_80MHZ |
                IEEE80211_HE_PHY_CAP2_STBC_RX_UNDER_80MHZ |
                IEEE80211_HE_PHY_CAP2_UL_MU_FULL_MU_MIMO |
                IEEE80211_HE_PHY_CAP2_UL_MU_PARTIAL_MU_MIMO,

                /* Leave all the other PHY capability bytes
                * unset, as DCM, beam forming, RU and PPE
                * threshold information are not supported
                */
            },
            .he_mcs_nss_supp = {
                .rx_mcs_80 = cpu_to_le16(0xfffa),
                .tx_mcs_80 = cpu_to_le16(0xfffa),
                .rx_mcs_160 = cpu_to_le16(0xfffa),
                .tx_mcs_160 = cpu_to_le16(0xfffa),
                .rx_mcs_80p80 = cpu_to_le16(0xfffa),
                .tx_mcs_80p80 = cpu_to_le16(0xfffa),
            },
        },
    },
};

void wifi_hwsim_he_capab(struct ieee80211_supported_band* sband)
{
    u16 n_iftype_data;

    if (sband->band == NL80211_BAND_2GHZ)
    {
        n_iftype_data = ARRAY_SIZE(he_capa_2ghz);
        sband->iftype_data =
            (struct ieee80211_sband_iftype_data*)he_capa_2ghz;
    }
    else if (sband->band == NL80211_BAND_5GHZ)
    {
        n_iftype_data = ARRAY_SIZE(he_capa_5ghz);
        sband->iftype_data =
            (struct ieee80211_sband_iftype_data*)he_capa_5ghz;
    }
    else
    {
        return;
    }

    sband->n_iftype_data = n_iftype_data;
}

static void wifi_hwsim_del_radio(const struct wifi_hwsim_data* data,
                                 const char* hwname,
                                 struct genl_info* info)
{
    hwsim_mcast_del_radio(data->idx, hwname, info);
    ieee80211_unregister_hw(data->hw);
    device_release_driver(data->dev);
    device_unregister(data->dev);
    ieee80211_free_hw(data->hw);
}

int hwsim_del_radio_nl(struct sk_buff* msg, struct genl_info* info)
{
    struct wifi_hwsim_data* data;
    s64 idx = -1;
    const char* hwname = NULL;

    if (info->attrs[HWSIM_ATTR_RADIO_ID])
    {
        idx = nla_get_u32(info->attrs[HWSIM_ATTR_RADIO_ID]);
    }
    else if (info->attrs[HWSIM_ATTR_RADIO_NAME])
    {
        hwname = kstrndup((char*)nla_data(info->attrs[HWSIM_ATTR_RADIO_NAME]),
                          nla_len(info->attrs[HWSIM_ATTR_RADIO_NAME]),
                          GFP_KERNEL);
        if (!hwname)
            return -ENOMEM;
    }
    else
        return -EINVAL;

    spin_lock_bh(&hwsim_radio_lock);
    list_for_each_entry(data, &hwsim_radios, list)
    {
        if (idx >= 0)
        {
            if (data->idx != idx)
                continue;
        }
        else
        {
            if (!hwname ||
                strcmp(hwname, wiphy_name(data->hw->wiphy)))
                continue;
        }

        if (!net_eq(wiphy_net(data->hw->wiphy), genl_info_net(info)))
            continue;

        list_del(&data->list);
        rhashtable_remove_fast(&hwsim_radios_rht, &data->rht,
                               hwsim_rht_params);
        hwsim_radios_generation++;
        spin_unlock_bh(&hwsim_radio_lock);
        wifi_hwsim_del_radio(data, wiphy_name(data->hw->wiphy), info);
        kfree(hwname);
        return 0;
    }
    spin_unlock_bh(&hwsim_radio_lock);

    kfree(hwname);
    return -ENODEV;
}

int hwsim_get_radio_nl(struct sk_buff* msg, struct genl_info* info)
{
    struct wifi_hwsim_data* data;
    int res = -ENODEV;

    if (!info->attrs[HWSIM_ATTR_RADIO_ID])
        return -EINVAL;
    const int idx = nla_get_u32(info->attrs[HWSIM_ATTR_RADIO_ID]);

    spin_lock_bh(&hwsim_radio_lock);
    list_for_each_entry(data, &hwsim_radios, list)
    {
        if (data->idx != idx)
            continue;

        if (!net_eq(wiphy_net(data->hw->wiphy), genl_info_net(info)))
            continue;

        struct sk_buff* skb = nlmsg_new(NLMSG_DEFAULT_SIZE, GFP_ATOMIC);
        if (!skb)
        {
            res = -ENOMEM;
            goto out_err;
        }

        res = wifi_hwsim_get_radio(skb, data, info->snd_portid,
                                   info->snd_seq, NULL, 0);
        if (res < 0)
        {
            nlmsg_free(skb);
            goto out_err;
        }

        res = genlmsg_reply(skb, info);
        break;
    }

out_err:
    spin_unlock_bh(&hwsim_radio_lock);

    return res;
}

int hwsim_dump_radio_nl(struct sk_buff* skb, struct netlink_callback* cb)
{
    int last_idx = cb->args[0] - 1;
    struct wifi_hwsim_data* data = NULL;
    int res = 0;

    spin_lock_bh(&hwsim_radio_lock);
    cb->seq = hwsim_radios_generation;

    if (last_idx >= hwsim_radio_idx - 1)
        goto done;

    list_for_each_entry(data, &hwsim_radios, list)
    {
        if (data->idx <= last_idx)
            continue;

        if (!net_eq(wiphy_net(data->hw->wiphy), sock_net(skb->sk)))
            continue;

        res = wifi_hwsim_get_radio(skb, data,
                                   NETLINK_CB(cb->skb).portid,
                                   cb->nlh->nlmsg_seq, cb,
                                   NLM_F_MULTI);
        if (res < 0)
            break;

        last_idx = data->idx;
    }

    cb->args[0] = last_idx + 1;

    /* list changed, but no new element sent, set interrupted flag */
    if (skb->len == 0 && cb->prev_seq && cb->seq != cb->prev_seq)
    {
        void* hdr = genlmsg_put(skb, NETLINK_CB(cb->skb).portid,
                                cb->nlh->nlmsg_seq, &hwsim_genl_family,
                                NLM_F_MULTI, HWSIM_CMD_GET_RADIO);
        if (hdr)
        {
            genl_dump_check_consistent(cb, hdr);
            genlmsg_end(skb, hdr);
        }
        else
        {
            res = -EMSGSIZE;
        }
    }

done:
    spin_unlock_bh(&hwsim_radio_lock);
    return res ? : skb->len;
}

int hwsim_register_received_nl(struct sk_buff* skb_2,
                                      struct genl_info* info)
{
    struct net* net = genl_info_net(info);
    struct wifi_hwsim_data* data;
    int chans = 1;

    spin_lock_bh(&hwsim_radio_lock);
    list_for_each_entry(data, &hwsim_radios, list)
        chans = max(chans, data->channels);
    spin_unlock_bh(&hwsim_radio_lock);

    /* In the future we should revise the userspace API and allow it
     * to set a flag that it does support multi-channel, then we can
     * let this pass conditionally on the flag.
     * For current userspace, prohibit it since it won't work right.
     */
    if (chans > 1)
        return -EOPNOTSUPP;

    if (hwsim_net_get_wmediumd(net))
        return -EBUSY;

    hwsim_register_wmediumd(net, info->snd_portid);

    // pr_debug("aprf: received a REGISTER, "
    //          "switching to eltex_wmediumd mode with pid %d\n", info->snd_portid);

    return 0;
}


/* Generic Netlink operations array */

const struct genl_small_ops hwsim_ops[] = {
    {
        .cmd = HWSIM_CMD_REGISTER,
        .validate = GENL_DONT_VALIDATE_STRICT | GENL_DONT_VALIDATE_DUMP,
        .doit = hwsim_register_received_nl,
        .flags = GENL_UNS_ADMIN_PERM,
    },
    {
        .cmd = HWSIM_CMD_SET_POS,
        .validate = GENL_DONT_VALIDATE_STRICT,
        .doit = hwsim_set_position,
        .flags = 0,
    },
    {
        .cmd = HWSIM_CMD_GET_POS,
        .validate = GENL_DONT_VALIDATE_STRICT,
        .doit = hwsim_get_position,
        .dumpit = NULL,
    },
    {
        .cmd = HWSIM_CMD_NEW_RADIO,
        .validate = GENL_DONT_VALIDATE_STRICT | GENL_DONT_VALIDATE_DUMP,
        .doit = hwsim_new_radio_nl,
        .flags = GENL_UNS_ADMIN_PERM,
    },
    {
        .cmd = HWSIM_CMD_DEL_RADIO,
        .validate = GENL_DONT_VALIDATE_STRICT | GENL_DONT_VALIDATE_DUMP,
        .doit = hwsim_del_radio_nl,
        .flags = GENL_UNS_ADMIN_PERM,
    },
    {
        .cmd = HWSIM_CMD_GET_RADIO,
        .validate = GENL_DONT_VALIDATE_STRICT | GENL_DONT_VALIDATE_DUMP,
        .doit = hwsim_get_radio_nl,
        .dumpit = hwsim_dump_radio_nl,
    },
    {
        .cmd = HWSIM_CMD_RX_INFO,
        .validate = GENL_DONT_VALIDATE_STRICT | GENL_DONT_VALIDATE_DUMP,
        .doit = hwsim_cmd_rx,
    },
};

struct genl_family hwsim_genl_family __genl_ro_after_init = {
    .name = "APRF",
    .version = 2,
    .maxattr = HWSIM_ATTR_MAX,
    .policy = hwsim_genl_policy,
    .netnsok = true,
    .module = THIS_MODULE,
    .small_ops = hwsim_ops,
    .n_small_ops = ARRAY_SIZE(hwsim_ops),
    .mcgrps = hwsim_mcgrps,
    .n_mcgrps = ARRAY_SIZE(hwsim_mcgrps),
};

int wifi_hwsim_change_interface(struct ieee80211_hw* hw,
                                       struct ieee80211_vif* vif,
                                       enum nl80211_iftype newtype,
                                       bool newp2p)
{
    struct wifi_hwsim_data* data = hw->priv;
    const u32 _portid = READ_ONCE(data->wmediumd);
    HWSIM_CHECK_MAGIC(vif);

    if (_portid) {
        struct sk_buff *skb = genlmsg_new(GENLMSG_DEFAULT_SIZE, GFP_KERNEL);
        if (!skb)
            return 0;

        void *msg_head = genlmsg_put(skb, 0, 0, &hwsim_genl_family, 0, HWSIM_CMD_CHANGE_RADIO);
        if (!msg_head) {
            nlmsg_free(skb);
            return 0;
        }

        if (nla_put(skb, HWSIM_ATTR_ADDR_TRANSMITTER, ETH_ALEN, data->addresses[1].addr) ||
            nla_put(skb, HWSIM_ATTR_ADDR_RECEIVER, ETH_ALEN, vif->addr)) {
            nlmsg_free(skb);
            return 0;
        }

        genlmsg_end(skb, msg_head);
        hwsim_unicast_netgroup(data, skb,_portid);
    }

    /*
     * interface may change from non-AP to AP in
     * which case this needs to be set up again
     */
    vif->cab_queue = 0;

    return 0;
}

void wifi_hwsim_remove_interface(struct ieee80211_hw* hw, struct ieee80211_vif* vif)
{
    struct wifi_hwsim_data* data = hw->priv;
    const u32 _portid = READ_ONCE(data->wmediumd);

    HWSIM_CHECK_MAGIC(vif);
    // Unregister the AP if it's in AP mode
    if (vif->type == NL80211_IFTYPE_AP) {
        aprf_unregister_ap(vif);
    }
    // Send HWSIM_CMD_DEL_RADIO to wmediumd
    if (_portid) {
        struct sk_buff *skb = genlmsg_new(GENLMSG_DEFAULT_SIZE, GFP_KERNEL);
        if (!skb)
            return;

        void *msg_head = genlmsg_put(skb, 0, 0, &hwsim_genl_family, 0, HWSIM_CMD_DEL_RADIO);
        if (!msg_head) {
            nlmsg_free(skb);
            return;
        }

        if (nla_put(skb, HWSIM_ATTR_ADDR_TRANSMITTER, ETH_ALEN, data->addresses[1].addr) ||
            nla_put(skb, HWSIM_ATTR_ADDR_RECEIVER, ETH_ALEN, vif->addr)) {
            nlmsg_free(skb);
            return;
        }

        genlmsg_end(skb, msg_head);
        hwsim_unicast_netgroup(data, skb,_portid);
    }
    hwsim_clear_magic(vif);
    if (vif->type != NL80211_IFTYPE_MONITOR)
        wifi_hwsim_config_mac_nl(hw, vif->addr, false);
}

int hwsim_clone_frame(struct sk_buff *skb, u8 *dst, u32 rate_idx,
                             u32 freq, u32 signal)
{
    if (!skb || !dst)
        return -EINVAL;
    struct wifi_hwsim_data *data2;
    struct ieee80211_rx_status rx_status;
    struct ieee80211_hdr *hdr;
    struct sk_buff *recv_skb = NULL;

    /* Allocate new skb here */
    recv_skb = alloc_skb(skb->len, GFP_KERNEL);
    if (recv_skb == NULL)
        goto err;

    if (skb->data_len > IEEE80211_MAX_DATA_LEN)
        goto err;

    /* Copy the data */
    skb_put_data(recv_skb, skb->data, skb->len);

    data2 = get_hwsim_data_ref_from_addr(dst);
    if (!data2)
        goto out;

    /* check if radio is configured properly */

    if (data2->idle || !data2->started)
        goto out;

    /* A frame is received from user space */
    memset(&rx_status, 0, sizeof(rx_status));
    /* throw away off-channel packets, but allow both the temporary
     * ("hw" scan/remain-on-channel) and regular channel, since the
     * internal datapath also allows this
     */
    mutex_lock(&data2->mutex);
    rx_status.freq = freq;

    if (rx_status.freq != data2->channel->center_freq &&
        (!data2->tmp_chan ||
        rx_status.freq != data2->tmp_chan->center_freq)) {
        mutex_unlock(&data2->mutex);
        goto out;
    }
    mutex_unlock(&data2->mutex);


    rx_status.band = data2->channel->band;
    rx_status.rate_idx = rate_idx;
    rx_status.signal = signal;

    hdr = (void *)recv_skb->data;

    if (ieee80211_is_beacon(hdr->frame_control) ||
        ieee80211_is_probe_resp(hdr->frame_control))
        rx_status.boottime_ns = ktime_get_boottime_ns();

    memcpy(IEEE80211_SKB_RXCB(recv_skb), &rx_status, sizeof(rx_status));
    data2->rx_pkts++;
    data2->rx_bytes += recv_skb->len;
    ieee80211_rx_irqsafe(data2->hw, recv_skb);

    return 0;
err:
    if (recv_skb)
        dev_kfree_skb(recv_skb);
    pr_err("aprf: error occurred in %s\n", __func__);
out:
    dev_kfree_skb(recv_skb);
    return -EINVAL;
}

void hwsim_cmd_tx(struct ieee80211_hw *hw,
               struct sk_buff *my_skb,
               int dst_portid, const struct ieee80211_channel* channel)
{
    struct sk_buff *skb;
    struct wifi_hwsim_data *data = hw->priv;
    struct ieee80211_hdr *hdr = (struct ieee80211_hdr *) my_skb->data;
    struct ieee80211_tx_info *info = IEEE80211_SKB_CB(my_skb);
    void *msg_head;
    unsigned int hwsim_flags = 0;
    int i;
    struct hwsim_tx_rate tx_attempts[IEEE80211_TX_MAX_RATES];
    struct hwsim_tx_rate_flag tx_attempts_flags[IEEE80211_TX_MAX_RATES];

    if (data->ps != PS_DISABLED)
        hdr->frame_control |= cpu_to_le16(IEEE80211_FCTL_PM);
    /* If the queue contains MAX_QUEUE skb's drop some */
    if (skb_queue_len(&data->pending) >= MAX_QUEUE) {
        /* Droping until WARN_QUEUE level */
        while (skb_queue_len(&data->pending) >= WARN_QUEUE) {
            ieee80211_free_txskb(hw, skb_dequeue(&data->pending));
            data->tx_dropped++;
        }
    }

    skb = genlmsg_new(GENLMSG_DEFAULT_SIZE, GFP_KERNEL);
    if (skb == NULL)
        goto nla_put_failure;

    msg_head = genlmsg_put(skb, 0, 0, &hwsim_genl_family, 0,
                           HWSIM_CMD_TX_INFO);
    if (msg_head == NULL) {
        pr_debug("aprf: problem with msg_head\n");
        goto nla_put_failure;
    }

    if (nla_put(skb, HWSIM_ATTR_ADDR_TRANSMITTER,
            ETH_ALEN, data->addresses[1].addr))
        goto nla_put_failure;

    /* The qos ctrl bytes come after the frame_control, duration, seq_num
       and 3 or 4 addresses of length ETH_ALEN.
       3 addr: 2 + 2 + 2 + 3*6 = 24
       4 addr: 2 + 2 + 2 + 4*6 = 30
       + 2 for Qos
       = 32
    */
    if (nla_put(skb, HWSIM_ATTR_FRAME_HEADER, 32, my_skb->data))
        goto nla_put_failure;

    if (nla_put_u32(skb, HWSIM_ATTR_FRAME_LENGTH, my_skb->len))
        goto nla_put_failure;

    /* We get the flags for this transmission, and we translate them to
       wmediumd flags  */

    if (info->flags & IEEE80211_TX_CTL_REQ_TX_STATUS)
        hwsim_flags |= HWSIM_TX_CTL_REQ_TX_STATUS;

    if (info->flags & IEEE80211_TX_CTL_NO_ACK)
        hwsim_flags |= HWSIM_TX_CTL_NO_ACK;

    if (nla_put_u32(skb, HWSIM_ATTR_FLAGS, hwsim_flags))
        goto nla_put_failure;

    if (nla_put_u32(skb, HWSIM_ATTR_FREQ, channel->center_freq))
        goto nla_put_failure;

    /* We get the tx control (rate and retries) info*/

    for (i = 0; i < IEEE80211_TX_MAX_RATES; i++) {
        tx_attempts[i].idx = info->status.rates[i].idx;
        tx_attempts_flags[i].idx = info->status.rates[i].idx;
        tx_attempts[i].count = info->status.rates[i].count;
        tx_attempts_flags[i].flags = trans_tx_rate_flags_ieee2hwsim(&info->status.rates[i]);
    }

    if (nla_put(skb, HWSIM_ATTR_TX_INFO,
            sizeof(struct hwsim_tx_rate)*IEEE80211_TX_MAX_RATES,
            tx_attempts))
        goto nla_put_failure;

    // if (nla_put(skb, HWSIM_ATTR_TX_INFO_FLAGS,
    //        sizeof(struct hwsim_tx_rate_flag) * IEEE80211_TX_MAX_RATES,
    //        tx_attempts_flags))
    //    goto nla_put_failure;

    /* We create a cookie to identify this skb */
    data->pending_cookie++;
    u64 cookie = data->pending_cookie;
    info->rate_driver_data[0] = (void *)cookie;
    if (nla_put_u64_64bit(skb, HWSIM_ATTR_FRAME_ID, cookie, HWSIM_ATTR_PAD))
        goto nla_put_failure;

    genlmsg_end(skb, msg_head);
    if (hwsim_unicast_netgroup(data, skb, dst_portid))
        goto err_free_txskb;

    /* Enqueue the packet */
    skb_queue_tail(&data->pending, my_skb);
    data->tx_pkts++;
    data->tx_bytes += my_skb->len;
    wifi_hwsim_tx_frame(hw, my_skb, channel);
    return;

nla_put_failure:
    genlmsg_cancel(skb, msg_head);
    return;
err_free_txskb:
    pr_debug("aprf: error occurred in %s\n", __func__);
    ieee80211_free_txskb(hw, my_skb);
    data->tx_failed++;
}

void wifi_hwsim_tx_frame(struct ieee80211_hw* hw,
                                struct sk_buff* skb,
                                struct ieee80211_channel* chan)
{
    struct wifi_hwsim_data* data = hw->priv;
    const u32 _pid = READ_ONCE(data->wmediumd);

    if (ieee80211_hw_check(hw, SUPPORTS_RC_TABLE))
    {
        struct ieee80211_tx_info* txi = IEEE80211_SKB_CB(skb);
        ieee80211_get_tx_rates(txi->control.vif, NULL, skb,
                               txi->control.rates,
                               ARRAY_SIZE(txi->control.rates));
    }

    wifi_hwsim_monitor_rx(hw, skb, chan);

    if (_pid)
        return hwsim_cmd_tx(hw, skb, _pid, chan);

    data->tx_pkts++;
    data->tx_bytes += skb->len;
    wifi_hwsim_tx_frame_no_nl(hw, skb, chan);
    dev_kfree_skb(skb);
}

void wifi_hwsim_tx_iter(void* _data, u8* addr,
                               struct ieee80211_vif* vif)
{
    struct tx_iter_data* data = _data;

    if (!vif->chanctx_conf)
        return;

    if (!hwsim_chans_compat(data->channel, rcu_dereference(vif->chanctx_conf)->def.chan)
    )
        return;

    data->receive = true;
}

bool wifi_hwsim_tx_frame_no_nl(const struct ieee80211_hw* hw,
                                struct sk_buff* skb,
                                struct ieee80211_channel* chan)
{
    if (!skb)
        return false;

    struct wifi_hwsim_data *data = hw->priv;
    struct wifi_hwsim_data* data2;
    bool ack = false;
    struct ieee80211_hdr* hdr = (struct ieee80211_hdr*)skb->data;
    const struct ieee80211_tx_info* info = IEEE80211_SKB_CB(skb);
    struct ieee80211_rx_status rx_status;
    u64 now;

    memset(&rx_status, 0, sizeof(rx_status));
    rx_status.flag |= RX_FLAG_MACTIME_START;
    rx_status.freq = chan->center_freq;
    rx_status.freq_offset = chan->freq_offset ? 1 : 0;
    rx_status.band = chan->band;

    if (info->control.rates[0].flags & IEEE80211_TX_RC_VHT_MCS) {
        rx_status.rate_idx = ieee80211_rate_get_vht_mcs(&info->control.rates[0]);
        rx_status.nss = ieee80211_rate_get_vht_nss(&info->control.rates[0]);
        rx_status.encoding = RX_ENC_VHT;
    } else {
        rx_status.rate_idx = info->control.rates[0].idx;
        if (info->control.rates[0].flags & IEEE80211_TX_RC_MCS)
            rx_status.encoding = RX_ENC_HT;
    }

    if (info->control.rates[0].flags & IEEE80211_TX_RC_40_MHZ_WIDTH)
        rx_status.bw = RATE_INFO_BW_40;
    else if (info->control.rates[0].flags & IEEE80211_TX_RC_80_MHZ_WIDTH)
        rx_status.bw = RATE_INFO_BW_80;
    else if (info->control.rates[0].flags & IEEE80211_TX_RC_160_MHZ_WIDTH)
        rx_status.bw = RATE_INFO_BW_160;
    else
        rx_status.bw = RATE_INFO_BW_20;

    if (info->control.rates[0].flags & IEEE80211_TX_RC_SHORT_GI)
        rx_status.enc_flags |= RX_ENC_FLAG_SHORT_GI;

    if (data->ps != PS_DISABLED)
        hdr->frame_control |= cpu_to_le16(IEEE80211_FCTL_PM);

    /* Release the skb's source info */
    skb_orphan(skb);
    skb_dst_drop(skb);
    skb->mark = 0;
    skb_ext_reset(skb);
    nf_reset_ct(skb);

    /*
     * Get absolute mactime here so all HWs RX at the "same time", and
     * absolute TX time for beacon mactime so the timestamp matches.
     * Giving beacons a different mactime than non-beacons looks messy, but
     * it helps the Toffset be exact and a ~10us mactime discrepancy
     * probably doesn't really matter.
     */
    if (ieee80211_is_beacon(hdr->frame_control) ||
        ieee80211_is_probe_resp(hdr->frame_control)) {
        rx_status.boottime_ns = ktime_get_boottime_ns();
        now = data->abs_bcn_ts;
    } else {
        now = wifi_hwsim_get_tsf_raw();
    }

    /* Copy skb to all enabled radios that are on the current frequency */
    spin_lock(&hwsim_radio_lock);
    list_for_each_entry(data2, &hwsim_radios, list) {
        struct sk_buff* nskb;

        if (data == data2)
            continue;

        if (!data2->started || (data2->idle && !data2->tmp_chan) ||
            !hwsim_ps_rx_ok(data2, skb))
            continue;

        if (!(data->group & data2->group))
            continue;

        if (data->netgroup != data2->netgroup)
            continue;

        /* Path Loss Model for RSSI */
        int distance = int_sqrt((data->pos_x - data2->pos_x)*(data->pos_x - data2->pos_x) +
                               (data->pos_y - data2->pos_y)*(data->pos_y - data2->pos_y));
        int rssi = calculate_rssi(distance, 20); // Assuming Tx power = 20 dBm

        /* Determine packet loss based on RSSI using rssi_loss_map */
        bool drop_packet = false;
        int i;

        for (i = 0; i < RSSI_LOSS_MAP_SIZE; i++) {
            if (rssi > rssi_loss_map[i].rssi_threshold) {
                /* Generate a random number between 0 and 99 */
                u32 rand_val;
                get_random_bytes(&rand_val, sizeof(rand_val));
                rand_val = rand_val % 100;

                if (rand_val >= rssi_loss_map[i].success_probability) {
                    drop_packet = true;
                }
                break;
            }
        }

        /* If no map entry matches, apply the lowest probability */
        if (i == RSSI_LOSS_MAP_SIZE) {
            /* Define default success probability */
            int default_prob = 20; // 20% success probability

            /* Generate a random number between 0 and 99 */
            u32 rand_val;
            get_random_bytes(&rand_val, sizeof(rand_val));
            rand_val = rand_val % 100;

            if (rand_val >= default_prob) {
                drop_packet = true;
            }
        }
        
        /* Simulate interference */
        bool interference = should_simulate_interference(chan, data, data2);

        /* Determine if packet should be dropped */
        drop_packet = false;
        if (interference || should_drop_packet(rssi)) {
            drop_packet = true;
            data2->tx_dropped++;
        }

        if (drop_packet)
            continue; // Drop the packet for this receiver

        /* Create a copy of the skb for the receiver */
        if (skb->len < PAGE_SIZE && paged_rx) {
            struct page* page = alloc_page(GFP_ATOMIC);
            if (!page) {
                __free_page(page);
                continue;
            }
            nskb = dev_alloc_skb(128);
            if (!nskb) {
                __free_page(page);
                continue;
            }
            memcpy(page_address(page), skb->data, skb->len);
            skb_add_rx_frag(nskb, 0, page, 0, skb->len, skb->len);
        } else {
            nskb = skb_copy(skb, GFP_ATOMIC);
            if (!nskb)
                continue;
        }

        if (wifi_hwsim_addr_match(data2, hdr->addr1))
            ack = true;

        rx_status.mactime = now + data2->tsf_offset;
        rx_status.signal = rssi; // Assign calculated RSSI

        memcpy(IEEE80211_SKB_RXCB(nskb), &rx_status, sizeof(rx_status));

        data2->rx_pkts++;
        data2->rx_bytes += nskb->len;
        ieee80211_rx_irqsafe(data2->hw, nskb);
    }
    spin_unlock(&hwsim_radio_lock);

    return ack;

out:
    return ack;
}

void wifi_hwsim_monitor_ack(const struct ieee80211_channel* chan, u8* addr)
{
    if (!netif_running(hwsim_mon))
        return;

    struct sk_buff* skb = dev_alloc_skb(100);
    if (skb == NULL)
        return;

    struct hwsim_radiotap_ack_hdr* hdr = skb_put(skb, sizeof(*hdr));
    hdr->hdr.it_version = PKTHDR_RADIOTAP_VERSION;
    hdr->hdr.it_pad = 0;
    hdr->hdr.it_len = cpu_to_le16(sizeof(*hdr));
    hdr->hdr.it_present = cpu_to_le32((1 << IEEE80211_RADIOTAP_FLAGS) |
        (1 << IEEE80211_RADIOTAP_CHANNEL));
    hdr->rt_flags = 0;
    hdr->pad = 0;
    hdr->rt_channel = cpu_to_le16(chan->center_freq);
    const u16 flags = IEEE80211_CHAN_2GHZ;
    hdr->rt_chbitmask = cpu_to_le16(flags);

    struct ieee80211_hdr* hdr11 = skb_put(skb, 10);
    hdr11->frame_control = cpu_to_le16(IEEE80211_FTYPE_CTL |
        IEEE80211_STYPE_ACK);
    hdr11->duration_id = cpu_to_le16(0);
    memcpy(hdr11->addr1, addr, ETH_ALEN);

    skb->dev = hwsim_mon;
    skb_reset_mac_header(skb);
    skb->ip_summed = CHECKSUM_UNNECESSARY;
    skb->pkt_type = PACKET_OTHERHOST;
    skb->protocol = htons(ETH_P_802_2);
    memset(skb->cb, 0, sizeof(skb->cb));
    netif_rx(skb);
}

void wifi_hwsim_tx(struct ieee80211_hw* hw,
                          struct ieee80211_tx_control* control,
                          struct sk_buff* skb) {
    struct wifi_hwsim_data* data = hw->priv;
    struct ieee80211_tx_info* txi = IEEE80211_SKB_CB(skb);
    const struct ieee80211_hdr* hdr = (void*)skb->data;
    struct ieee80211_channel* channel;

    if (!data || !skb || !txi)
        return;

    if (WARN_ON(skb->len < 10))
    {
        /* Should not happen; just a sanity check for addr1 use */
        ieee80211_free_txskb(hw, skb);
        return;
    }

    if (!data->use_chanctx)
    {
        channel = data->channel;
    }
    else if (txi->hw_queue == 4)
    {
        channel = data->tmp_chan;
    }
    else
    {
        const struct ieee80211_chanctx_conf* chanctx_conf = rcu_dereference(txi->control.vif->chanctx_conf);
        if (chanctx_conf)
            channel = chanctx_conf->def.chan;
        else
            channel = NULL;
    }

    if (WARN(!channel, "TX w/o channel - queue = %d\n", txi->hw_queue))
    {
        ieee80211_free_txskb(hw, skb);
        return;
    }

    if (data->idle && !data->tmp_chan)
    {
        // pr_debug("%d Trying to TX when idle - reject\n",hw->wiphy);
        ieee80211_free_txskb(hw, skb);
        return;
    }

    if (txi->control.vif)
        HWSIM_CHECK_MAGIC(txi->control.vif);
    if (control->sta)
        HWSIM_CHECK_STA_MAGIC(control->sta);

    if (ieee80211_hw_check(hw, SUPPORTS_RC_TABLE))
        ieee80211_get_tx_rates(txi->control.vif, control->sta, skb,
                               txi->control.rates,
                               ARRAY_SIZE(txi->control.rates));

    if (skb->len >= 24 + 8 &&
        ieee80211_is_probe_resp(hdr->frame_control))
    {
        /* fake header transmission time */
        /* TODO: get MCS */
        int bitrate = 100;

        struct ieee80211_mgmt* mgmt = (struct ieee80211_mgmt*)skb->data;
        const struct ieee80211_rate* txrate = ieee80211_get_tx_rate(hw, txi);
        if (txrate)
            bitrate = txrate->bitrate;
        const u64 ts = wifi_hwsim_get_tsf_raw();
        mgmt->u.probe_resp.timestamp =
            cpu_to_le64(ts + data->tsf_offset +
                24 * 8 * 10 / bitrate);
    }

    wifi_hwsim_monitor_rx(hw, skb, channel);

    /* wmediumd mode check */
    const u32 _portid = READ_ONCE(data->wmediumd);

    if (_portid){
        hwsim_cmd_tx(hw, skb, _portid, channel);
        return;
    }

    /* NO wmediumd detected, perfect medium simulation */
    data->tx_pkts++;
    data->tx_bytes += skb->len;
    const bool ack = wifi_hwsim_tx_frame_no_nl(hw, skb, channel);

    if (ack && skb->len >= 16)
        wifi_hwsim_monitor_ack(channel, hdr->addr2);

    ieee80211_tx_info_clear_status(txi);

    /* frame was transmitted at most favorable rate at first attempt */
    txi->control.rates[0].count = 1;
    txi->control.rates[1].idx = -1;

    if (!(txi->flags & IEEE80211_TX_CTL_NO_ACK) && ack)
        txi->flags |= IEEE80211_TX_STAT_ACK;
    ieee80211_tx_status_irqsafe(hw, skb);
}

int hwsim_fops_ps_read(void* dat, u64* val)
{
    const struct wifi_hwsim_data* data = dat;
    *val = data->ps;
    return 0;
}

int hwsim_fops_ps_write(void* dat, u64 val)
{
    struct wifi_hwsim_data* data = dat;

    if (val != PS_DISABLED && val != PS_ENABLED && val != PS_AUTO_POLL &&
        val != PS_MANUAL_POLL)
        return -EINVAL;

    if (val == PS_MANUAL_POLL)
    {
        if (data->ps != PS_ENABLED)
            return -EINVAL;
        local_bh_disable();
        ieee80211_iterate_active_interfaces_atomic(
            data->hw, IEEE80211_IFACE_ITER_NORMAL,
            hwsim_send_ps_poll, data);
        local_bh_enable();
        return 0;
    }
    enum ps_mode old_ps = data->ps;
    data->ps = val;

    local_bh_disable();
    if (old_ps == PS_DISABLED && val != PS_DISABLED)
    {
        ieee80211_iterate_active_interfaces_atomic(
            data->hw, IEEE80211_IFACE_ITER_NORMAL,
            hwsim_send_nullfunc_ps, data);
    }
    else if (old_ps != PS_DISABLED && val == PS_DISABLED)
    {
        ieee80211_iterate_active_interfaces_atomic(
            data->hw, IEEE80211_IFACE_ITER_NORMAL,
            hwsim_send_nullfunc_no_ps, data);
    }
    local_bh_enable();

    return 0;
}

int hwsim_write_simulate_radar(void* dat, u64 val)
{
    const struct wifi_hwsim_data* data = dat;

    ieee80211_radar_detected(data->hw);

    return 0;
}

int hwsim_fops_group_read(void* dat, u64* val)
{
    const struct wifi_hwsim_data* data = dat;
    *val = data->group;
    return 0;
}

int hwsim_fops_group_write(void* dat, u64 val)
{
    struct wifi_hwsim_data* data = dat;
    data->group = val;
    return 0;
}

int hwsim_fops_rx_rssi_read(void* dat, u64* val)
{
    const struct wifi_hwsim_data* data = dat;
    *val = data->rx_rssi;
    return 0;
}

int hwsim_fops_rx_rssi_write(void* dat, u64 val)
{
    struct wifi_hwsim_data* data = dat;
    const int rssi = val;

    if (rssi >= 0 || rssi < -100)
        return -EINVAL;

    data->rx_rssi = rssi;
    return 0;
}

inline u64 wifi_hwsim_get_tsf_raw(void)
{
    return ktime_to_us(ktime_get_real());
}

__le64 __wifi_hwsim_get_tsf(struct wifi_hwsim_data* data)
{
    const u64 now = wifi_hwsim_get_tsf_raw();
    return cpu_to_le64(now + data->tsf_offset);
}

u64 wifi_hwsim_get_tsf(struct ieee80211_hw* hw,
                              struct ieee80211_vif* vif)
{
    struct wifi_hwsim_data* data = hw->priv;
    return le64_to_cpu(__wifi_hwsim_get_tsf(data));
}

void wifi_hwsim_set_tsf(struct ieee80211_hw* hw,
                               struct ieee80211_vif* vif, u64 tsf)
{
    struct wifi_hwsim_data* data = hw->priv;
    const u64 now = wifi_hwsim_get_tsf(hw, vif);
    u32 bcn_int = data->beacon_int;
    u64 delta = abs(tsf - now);

    /* adjust after beaconing with new timestamp at old TBTT */
    if (tsf > now)
    {
        data->tsf_offset += delta;
        data->bcn_delta = do_div(delta, bcn_int);
    }
    else
    {
        data->tsf_offset -= delta;
        data->bcn_delta = -(s64)do_div(delta, bcn_int);
    }
}

void wifi_hwsim_monitor_rx(const struct ieee80211_hw* hw,
                                  struct sk_buff* tx_skb,
                                  const struct ieee80211_channel* chan)
{
    struct wifi_hwsim_data* data = hw->priv;
    struct hwsim_radiotap_hdr* hdr;
    u16 bitrate;
    const struct ieee80211_tx_info* info = IEEE80211_SKB_CB(tx_skb);
    struct ieee80211_rate* txrate = ieee80211_get_tx_rate(hw, info);

    if (!txrate)
        bitrate = 0;
    else
        bitrate = txrate->bitrate;

    if (!netif_running(hwsim_mon))
        return;

    struct sk_buff* skb = skb_copy_expand(tx_skb, sizeof(*hdr), 0, GFP_ATOMIC);
    if (skb == NULL)
        return;

    hdr = skb_push(skb, sizeof(*hdr));
    hdr->hdr.it_version = PKTHDR_RADIOTAP_VERSION;
    hdr->hdr.it_pad = 0;
    hdr->hdr.it_len = cpu_to_le16(sizeof(*hdr));
    hdr->hdr.it_present = cpu_to_le32((1 << IEEE80211_RADIOTAP_FLAGS) |
        (1 << IEEE80211_RADIOTAP_RATE) |
        (1 << IEEE80211_RADIOTAP_TSFT) |
        (1 << IEEE80211_RADIOTAP_CHANNEL));
    hdr->rt_tsft = __wifi_hwsim_get_tsf(data);
    hdr->rt_flags = 0;
    hdr->rt_rate = bitrate / 5;
    hdr->rt_channel = cpu_to_le16(chan->center_freq);
    u16 flags = IEEE80211_CHAN_2GHZ;
    if (txrate && txrate->flags & IEEE80211_RATE_ERP_G)
        flags |= IEEE80211_CHAN_OFDM;
    else
        flags |= IEEE80211_CHAN_CCK;
    hdr->rt_chbitmask = cpu_to_le16(flags);

    skb->dev = hwsim_mon;
    skb_reset_mac_header(skb);
    skb->ip_summed = CHECKSUM_UNNECESSARY;
    skb->pkt_type = PACKET_OTHERHOST;
    skb->protocol = htons(ETH_P_802_2);
    memset(skb->cb, 0, sizeof(skb->cb));
    netif_rx(skb);
}

void wifi_hwsim_addr_iter(void* data, u8* mac,
                                 struct ieee80211_vif* vif)
{
    struct wifi_hwsim_addr_match_data* md = data;

    if (memcmp(mac, md->addr, ETH_ALEN) == 0)
        md->ret = true;
}

int wifi_hwsim_addr_match(struct wifi_hwsim_data* data, u8* addr)
{
    struct wifi_hwsim_addr_match_data md = {
        .ret = false,
    };

    if (data->scanning && memcmp(addr, data->scan_addr, ETH_ALEN) == 0)
        return true;

    memcpy(md.addr, addr, ETH_ALEN);

    ieee80211_iterate_active_interfaces_atomic(data->hw,
                                               IEEE80211_IFACE_ITER_NORMAL,
                                               wifi_hwsim_addr_iter,
                                               &md);

    return md.ret;
}

int hwsim_ps_rx_ok(struct wifi_hwsim_data* data,
                           struct sk_buff* skb)
{
    switch (data->ps)
    {
    case PS_DISABLED:
        return true;
    case PS_ENABLED:
        return false;
    case PS_AUTO_POLL:
        /* TODO: accept (some) Beacons by default and other frames only
     * if pending PS-Poll has been sent */
        return true;
    case PS_MANUAL_POLL:
        /* Allow unicast frames to own address if there is a pending PS-Poll */
        if (data->ps_poll_pending &&
            wifi_hwsim_addr_match(data, skb->data + 4))
        {
            data->ps_poll_pending = false;
            return true;
        }
        return false;
    }

    return true;
}

int hwsim_unicast_netgroup(struct wifi_hwsim_data* data,
                                  struct sk_buff* skb, int portid)
{
    struct net* net = 0;
    bool found = false;
    int res = -ENOENT;

    rcu_read_lock();
    for_each_net_rcu(net)
    {
        if (data->netgroup == hwsim_net_get_netgroup(net))
        {
            res = genlmsg_unicast(net, skb, portid);
            found = true;
            break;
        }
    }
    rcu_read_unlock();

    if (!found)
        nlmsg_free(skb);

    return res;
}

void wifi_hwsim_config_mac_nl(struct ieee80211_hw* hw,
                                     u8* addr, bool add)
{
    struct wifi_hwsim_data* data = hw->priv;
    const u32 _portid = READ_ONCE(data->wmediumd);

    if (!_portid)
        return;

    struct sk_buff* skb = genlmsg_new(GENLMSG_DEFAULT_SIZE, GFP_ATOMIC);
    if (!skb)
        return;

    void* msg_head = genlmsg_put(skb, 0, 0, &hwsim_genl_family, 0,
                                 add ? HWSIM_CMD_ADD_MAC_ADDR : HWSIM_CMD_DEL_MAC_ADDR);
    if (!msg_head)
    {
        goto nla_put_failure;
    }

    if (nla_put(skb, HWSIM_ATTR_ADDR_TRANSMITTER, ETH_ALEN, data->addresses[1].addr))
        goto nla_put_failure;

    if (nla_put(skb, HWSIM_ATTR_ADDR_RECEIVER, ETH_ALEN, addr))
        goto nla_put_failure;

    genlmsg_end(skb, msg_head);
    hwsim_unicast_netgroup(data, skb, _portid);

    return;

nla_put_failure:
    nlmsg_free(skb);
}

inline u16 trans_tx_rate_flags_ieee2hwsim(const struct ieee80211_tx_rate* rate)
{
    u16 result = 0;

    if (rate->flags & IEEE80211_TX_RC_USE_RTS_CTS)
        result |= WIFI_HWSIM_TX_RC_USE_RTS_CTS;
    if (rate->flags & IEEE80211_TX_RC_USE_CTS_PROTECT)
        result |= WIFI_HWSIM_TX_RC_USE_CTS_PROTECT;
    if (rate->flags & IEEE80211_TX_RC_USE_SHORT_PREAMBLE)
        result |= WIFI_HWSIM_TX_RC_USE_SHORT_PREAMBLE;
    if (rate->flags & IEEE80211_TX_RC_MCS)
        result |= WIFI_HWSIM_TX_RC_MCS;
    if (rate->flags & IEEE80211_TX_RC_GREEN_FIELD)
        result |= WIFI_HWSIM_TX_RC_GREEN_FIELD;
    if (rate->flags & IEEE80211_TX_RC_40_MHZ_WIDTH)
        result |= WIFI_HWSIM_TX_RC_40_MHZ_WIDTH;
    if (rate->flags & IEEE80211_TX_RC_DUP_DATA)
        result |= WIFI_HWSIM_TX_RC_DUP_DATA;
    if (rate->flags & IEEE80211_TX_RC_SHORT_GI)
        result |= WIFI_HWSIM_TX_RC_SHORT_GI;
    if (rate->flags & IEEE80211_TX_RC_VHT_MCS)
        result |= WIFI_HWSIM_TX_RC_VHT_MCS;
    if (rate->flags & IEEE80211_TX_RC_80_MHZ_WIDTH)
        result |= WIFI_HWSIM_TX_RC_80_MHZ_WIDTH;
    if (rate->flags & IEEE80211_TX_RC_160_MHZ_WIDTH)
        result |= WIFI_HWSIM_TX_RC_160_MHZ_WIDTH;

    return result;
}

inline bool hwsim_chans_compat(struct ieee80211_channel* c1,
                               struct ieee80211_channel* c2)
{
    if (!c1 || !c2)
        return false;

    return c1->center_freq == c2->center_freq;
}



int wifi_hwsim_start(struct ieee80211_hw* hw)
{
    struct wifi_hwsim_data* data = hw->priv;
    data->started = true;
    return 0;
}

void wifi_hwsim_stop(struct ieee80211_hw* hw)
{
    struct wifi_hwsim_data* data = hw->priv;

    data->started = false;
    hrtimer_cancel(&data->beacon_timer);

    while (!skb_queue_empty(&data->pending))
        ieee80211_free_txskb(hw, skb_dequeue(&data->pending));
}

int wifi_hwsim_add_interface(struct ieee80211_hw* hw,
                                    struct ieee80211_vif* vif)
{
    struct wifi_hwsim_data* data = hw->priv;
    struct ieee80211_channel *chan;
    int pos_x=0, pos_y=0;
    int ap_id;
    if (!data->started) {
        pr_err("aprf: cannot add interface - device not started\n");
        return -EINVAL;
    }

    HWSIM_CHECK_MAGIC(vif);

    if (vif->type != NL80211_IFTYPE_AP)
        goto skip_register;

    // Assign channel based on VIF configuration
    // Assuming you have channel selection logic; here we use a default
    chan = data->channel; 

    // Generate a unique AP ID (could be based on radio index or any unique identifier)
    ap_id = data->idx;

    // Register the AP
    if (aprf_register_ap(vif, chan, pos_x, pos_y, ap_id)) {
        pr_err("APRF: Failed to register AP\n");
        return -ENOMEM;
    }

    
skip_register:
    if (vif->type != NL80211_IFTYPE_MONITOR)
        wifi_hwsim_config_mac_nl(hw, vif->addr, true);

    vif->cab_queue = 0;
    vif->hw_queue[IEEE80211_AC_VO] = 0;
    vif->hw_queue[IEEE80211_AC_VI] = 1;
    vif->hw_queue[IEEE80211_AC_BE] = 2;
    vif->hw_queue[IEEE80211_AC_BK] = 3;

    // Construct and send the message to wmediumd
    const u32 _portid = READ_ONCE(data->wmediumd);
    if (_portid) {
        struct sk_buff *skb = genlmsg_new(GENLMSG_DEFAULT_SIZE, GFP_KERNEL);
        if (!skb)
            return -ENOMEM;

        void *msg_head = genlmsg_put(skb, 0, 0, &hwsim_genl_family, 0, HWSIM_CMD_NEW_RADIO);
        if (!msg_head) {
            nlmsg_free(skb);
            return -ENOMEM;
        }

        if (nla_put(skb, HWSIM_ATTR_ADDR_TRANSMITTER, ETH_ALEN, data->addresses[1].addr) ||
            nla_put(skb, HWSIM_ATTR_ADDR_RECEIVER, ETH_ALEN, vif->addr)) {
            nlmsg_free(skb);
            return -ENOMEM;
        }

        genlmsg_end(skb, msg_head);
        hwsim_unicast_netgroup(data, skb, _portid);
    }

    return 0;
}

const char* const hwsim_chanwidths[] = {
    [NL80211_CHAN_WIDTH_5] = "ht5",
    [NL80211_CHAN_WIDTH_10] = "ht10",
    [NL80211_CHAN_WIDTH_20_NOHT] = "noht",
    [NL80211_CHAN_WIDTH_20] = "ht20",
    [NL80211_CHAN_WIDTH_40] = "ht40",
    [NL80211_CHAN_WIDTH_80] = "vht80",
    [NL80211_CHAN_WIDTH_80P80] = "vht80p80",
    [NL80211_CHAN_WIDTH_160] = "vht160",
    [NL80211_CHAN_WIDTH_1] = "1MHz",
    [NL80211_CHAN_WIDTH_2] = "2MHz",
    [NL80211_CHAN_WIDTH_4] = "4MHz",
    [NL80211_CHAN_WIDTH_8] = "8MHz",
    [NL80211_CHAN_WIDTH_16] = "16MHz",
};

int wifi_hwsim_config(struct ieee80211_hw* hw, u32 changed)
{
    struct wifi_hwsim_data* hwsim = hw->priv;
    const struct ieee80211_conf* conf = &hw->conf;

    hwsim->idle = !!(conf->flags & IEEE80211_CONF_IDLE);

    mutex_lock(&hwsim->mutex);
    if (hwsim->scanning && conf->chandef.chan)
    {
        int idx;
        for (idx = 0; idx < ARRAY_SIZE(hwsim->survey_data); idx++)
        {
            if (hwsim->survey_data[idx].channel == hwsim->channel)
            {
                hwsim->survey_data[idx].start =
                    hwsim->survey_data[idx].next_start;
                hwsim->survey_data[idx].end = jiffies;
                break;
            }
        }

        hwsim->channel = conf->chandef.chan;

        for (idx = 0; idx < ARRAY_SIZE(hwsim->survey_data); idx++)
        {
            if (hwsim->survey_data[idx].channel &&
                hwsim->survey_data[idx].channel != hwsim->channel)
                continue;
            hwsim->survey_data[idx].channel = hwsim->channel;
            hwsim->survey_data[idx].next_start = jiffies;
            break;
        }
    }
    else
    {
        hwsim->channel = conf->chandef.chan;
    }
    mutex_unlock(&hwsim->mutex);

    if (!hwsim->started || !hwsim->beacon_int)
        hrtimer_cancel(&hwsim->beacon_timer);
    else if (!hrtimer_is_queued(&hwsim->beacon_timer))
    {
        u64 tsf = wifi_hwsim_get_tsf_raw();
        u32 bcn_int = hwsim->beacon_int;
        const u64 until_tbtt = bcn_int - do_div(tsf, bcn_int);

        hrtimer_start(&hwsim->beacon_timer,
                      ns_to_ktime(until_tbtt * NSEC_PER_USEC),
                      HRTIMER_MODE_REL_SOFT);
    }

    return 0;
}

void wifi_hwsim_configure_filter(struct ieee80211_hw* hw,
                                        unsigned int changed_flags,
                                        unsigned int* total_flags, u64 multicast)
{
    struct wifi_hwsim_data* data = hw->priv;

    data->rx_filter = 0;
    if (*total_flags & FIF_ALLMULTI)
        data->rx_filter |= FIF_ALLMULTI;
    if (*total_flags & FIF_MCAST_ACTION)
        data->rx_filter |= FIF_MCAST_ACTION;

    *total_flags = data->rx_filter;
}

void wifi_hwsim_bcn_en_iter(void* data, u8* mac,
                                   struct ieee80211_vif* vif)
{
    unsigned int* count = data;
    const struct hwsim_vif_priv* vp = (void*)vif->drv_priv;

    if (vp->bcn_en)
        (*count)++;
}

void wifi_hwsim_bss_info_changed(struct ieee80211_hw* hw,
                                        struct ieee80211_vif* vif,
                                        struct ieee80211_bss_conf* info,
                                        u32 changed)
{
    struct hwsim_vif_priv* vp = (void*)vif->drv_priv;
    struct wifi_hwsim_data* data = hw->priv;

    HWSIM_CHECK_MAGIC(vif);

    // pr_debug( "%d %s(changed=0x%x vif->addr=%pM)\n",hw->wiphy,
    //           __func__, changed, vif->addr);

    if (changed & BSS_CHANGED_BSSID)
    {
        pr_debug( "%d %s: BSSID changed: %pM\n", hw->wiphy, __func__, info->bssid);
        memcpy(vp->bssid, info->bssid, ETH_ALEN);
    }

    if (changed & BSS_CHANGED_ASSOC)
    {
        pr_debug("%d  ASSOC: assoc=%d aid=%d\n", hw->wiphy, info->assoc, info->aid);
        vp->assoc = info->assoc;
        vp->aid = info->aid;
    }

    if (changed & BSS_CHANGED_BEACON_ENABLED)
    {
        // pr_debug( "%d  BCN EN: %d (BI=%u)\n", hw->wiphy,
        //           info->enable_beacon, info->beacon_int);
        vp->bcn_en = info->enable_beacon;
        if (data->started &&
            !hrtimer_is_queued(&data->beacon_timer) &&
            info->enable_beacon)
        {
            data->beacon_int = info->beacon_int * 1024;
            u64 tsf = wifi_hwsim_get_tsf(hw, NULL);
            u32 bcn_int = data->beacon_int;
            const u64 until_tbtt = bcn_int - do_div(tsf, bcn_int);

            hrtimer_start(&data->beacon_timer,
                          ns_to_ktime(until_tbtt * NSEC_PER_USEC),
                          HRTIMER_MODE_REL_SOFT);
        }
        else if (!info->enable_beacon)
        {
            unsigned int count = 0;
            ieee80211_iterate_active_interfaces_atomic(
                data->hw, IEEE80211_IFACE_ITER_NORMAL,
                wifi_hwsim_bcn_en_iter, &count);
            // pr_debug( "%d  beaconing vifs remaining: %u", hw->wiphy,
            //           count);
            if (count == 0)
            {
                hrtimer_cancel(&data->beacon_timer);
                data->beacon_int = 0;
            }
        }
    }

    // if (changed & BSS_CHANGED_ERP_CTS_PROT)
    // {
    //     pr_debug( "%d  ERP_CTS_PROT: %d\n",hw->wiphy,
    //               info->use_cts_prot);
    // }

    // if (changed & BSS_CHANGED_ERP_PREAMBLE)
    // {
    //     pr_debug( "%d  ERP_PREAMBLE: %d\n", hw->wiphy,
    //               info->use_short_preamble);
    // }

    // if (changed & BSS_CHANGED_ERP_SLOT)
    // {
    //     pr_debug( "%d  ERP_SLOT: %d\n",hw->wiphy, info->use_short_slot);
    // }

    // if (changed & BSS_CHANGED_HT)
    // {
    //     pr_debug( "%d  HT: op_mode=0x%x\n", hw->wiphy,
    //               info->ht_operation_mode);
    // }

    // if (changed & BSS_CHANGED_BASIC_RATES)
    // {
    //     pr_debug("%d  BASIC_RATES: 0x%llx\n", hw->wiphy,
    //               (unsigned long long) info->basic_rates);
    // }

    // if (changed & BSS_CHANGED_TXPOWER)
    //     pr_debug( "%s  TX Power: %d dBm\n", hw->wiphy, info->txpower);
}

int wifi_hwsim_set_tim(struct ieee80211_hw* hw,
                              struct ieee80211_sta* sta,
                              bool set)
{
    HWSIM_CHECK_STA_MAGIC(sta);
    return 0;
}

int wifi_hwsim_conf_tx(
    struct ieee80211_hw* hw,
    struct ieee80211_vif* vif, u16 queue,
    const struct ieee80211_tx_queue_params* params)
{
    // pr_debug(  "%d %s (queue=%d txop=%d cw_min=%d cw_max=%d aifs=%d)\n",
    //           hw->wiphy,
    //           __func__, queue,
    //           params->txop, params->cw_min,
    //           params->cw_max, params->aifs);
    return 0;
}

int wifi_hwsim_get_survey(struct ieee80211_hw* hw, int idx,
                                 struct survey_info* survey)
{
    struct wifi_hwsim_data* hwsim = hw->priv;

    if (idx < 0 || idx >= ARRAY_SIZE(hwsim->survey_data))
        return -ENOENT;

    mutex_lock(&hwsim->mutex);
    survey->channel = hwsim->survey_data[idx].channel;
    if (!survey->channel)
    {
        mutex_unlock(&hwsim->mutex);
        return -ENOENT;
    }

    /*
 * Magically conjured dummy values --- this is only ok for simulated hardware.
 *
 * A real driver which cannot determine real values noise MUST NOT
 * report any, especially not a magically conjured ones :-)
 */
    survey->filled = SURVEY_INFO_NOISE_DBM |
        SURVEY_INFO_TIME |
        SURVEY_INFO_TIME_BUSY;
    survey->noise = -92;
    survey->time =
        jiffies_to_msecs(hwsim->survey_data[idx].end -
            hwsim->survey_data[idx].start);
    /* report 12.5% of channel time is used */
    survey->time_busy = survey->time / 8;
    mutex_unlock(&hwsim->mutex);

    return 0;
}

int wifi_hwsim_ampdu_action(struct ieee80211_hw* hw,
                                   struct ieee80211_vif* vif,
                                   struct ieee80211_ampdu_params* params)
{
    const struct ieee80211_sta* sta = params->sta;
    const enum ieee80211_ampdu_mlme_action action = params->action;
    const u16 tid = params->tid;

    switch (action)
    {
    case IEEE80211_AMPDU_TX_START:
        return IEEE80211_AMPDU_TX_START_IMMEDIATE;
    case IEEE80211_AMPDU_TX_STOP_CONT:
    case IEEE80211_AMPDU_TX_STOP_FLUSH:
    case IEEE80211_AMPDU_TX_STOP_FLUSH_CONT:
        ieee80211_stop_tx_ba_cb_irqsafe(vif, sta->addr, tid);
        break;
    case IEEE80211_AMPDU_TX_OPERATIONAL:
        break;
    case IEEE80211_AMPDU_RX_START:
    case IEEE80211_AMPDU_RX_STOP:
        break;
    default:
        return -EOPNOTSUPP;
    }

    return 0;
}

void wifi_hwsim_flush(struct ieee80211_hw* hw,
                             struct ieee80211_vif* vif,
                             u32 queues, bool drop)
{
    /* Not implemented, queues only on kernel side */
}

void hw_scan_work(struct work_struct* work)
{
    struct wifi_hwsim_data* hwsim = container_of(work, struct wifi_hwsim_data, hw_scan.work);
    struct cfg80211_scan_request* req = hwsim->hw_scan_request;
    int dwell;

    if (!req) {
        // No scan request to process
        return;
    }

    // Inject scan results
    aprf_inject_scan_results(hwsim, req);

    mutex_lock(&hwsim->mutex);
    if (hwsim->scan_chan_idx >= req->n_channels)
    {
        struct cfg80211_scan_info info = {
            .aborted = false,
        };

       // pr_debug("%d hw scan complete\n", hwsim->hw->wiphy);
        ieee80211_scan_completed(hwsim->hw, &info);
        hwsim->hw_scan_request = NULL;
        hwsim->hw_scan_vif = NULL;
        hwsim->tmp_chan = NULL;
        mutex_unlock(&hwsim->mutex);
        wifi_hwsim_config_mac_nl(hwsim->hw, hwsim->scan_addr,
                                 false);
        return;
    }

    // pr_debug( "%d hw scan %d MHz\n", hwsim->hw->wiphy,
    //           req->channels[hwsim->scan_chan_idx]->center_freq);

    hwsim->tmp_chan = req->channels[hwsim->scan_chan_idx];
    if (hwsim->tmp_chan->flags & (IEEE80211_CHAN_NO_IR |
            IEEE80211_CHAN_RADAR) ||
        !req->n_ssids)
    {
        dwell = 120;
    }
    else
    {
        dwell = 30;
        /* send probes */
        int i;
        for (i = 0; i < req->n_ssids; i++)
        {
            struct sk_buff* probe = ieee80211_probereq_get(hwsim->hw,
                                                           hwsim->scan_addr,
                                                           req->ssids[i].ssid,
                                                           req->ssids[i].ssid_len,
                                                           req->ie_len);
            if (!probe)
                continue;

            struct ieee80211_mgmt* mgmt = (struct ieee80211_mgmt*)probe->data;
            memcpy(mgmt->da, req->bssid, ETH_ALEN);
            memcpy(mgmt->bssid, req->bssid, ETH_ALEN);

            if (req->ie_len)
                skb_put_data(probe, req->ie, req->ie_len);

            rcu_read_lock();
            if (!ieee80211_tx_prepare_skb(hwsim->hw,
                                          hwsim->hw_scan_vif,
                                          probe,
                                          hwsim->tmp_chan->band,
                                          NULL))
            {
                rcu_read_unlock();
                kfree_skb(probe);
                continue;
            }

            local_bh_disable();
            wifi_hwsim_tx_frame(hwsim->hw, probe,
                                hwsim->tmp_chan);
            rcu_read_unlock();
            local_bh_enable();
        }
    }
    ieee80211_queue_delayed_work(hwsim->hw, &hwsim->hw_scan,
                                 msecs_to_jiffies(dwell));
    hwsim->survey_data[hwsim->scan_chan_idx].channel = hwsim->tmp_chan;
    hwsim->survey_data[hwsim->scan_chan_idx].start = jiffies;
    hwsim->survey_data[hwsim->scan_chan_idx].end =
        jiffies + msecs_to_jiffies(dwell);
    hwsim->scan_chan_idx++;
    mutex_unlock(&hwsim->mutex);
}

int wifi_hwsim_hw_scan(struct ieee80211_hw* hw,
                              struct ieee80211_vif* vif,
                              struct ieee80211_scan_request* hw_req)
{
    struct wifi_hwsim_data* hwsim = hw->priv;
    struct cfg80211_scan_request* req = &hw_req->req;

    mutex_lock(&hwsim->mutex);
    if (WARN_ON(hwsim->tmp_chan || hwsim->hw_scan_request))
    {
        mutex_unlock(&hwsim->mutex);
        return -EBUSY;
    }
    hwsim->hw_scan_request = req;
    hwsim->hw_scan_vif = vif;
    hwsim->scan_chan_idx = 0;
    if (req->flags & NL80211_SCAN_FLAG_RANDOM_ADDR)
        get_random_mask_addr(hwsim->scan_addr,
                             hw_req->req.mac_addr,
                             hw_req->req.mac_addr_mask);
    else
        memcpy(hwsim->scan_addr, vif->addr, ETH_ALEN);
    memset(hwsim->survey_data, 0, sizeof(hwsim->survey_data));
    mutex_unlock(&hwsim->mutex);

    wifi_hwsim_config_mac_nl(hw, hwsim->scan_addr, true);
   // pr_debug( "%d hwsim hw_scan request\n",hw->wiphy);

    ieee80211_queue_delayed_work(hwsim->hw, &hwsim->hw_scan, 0);

    return 0;
}

void wifi_hwsim_cancel_hw_scan(struct ieee80211_hw* hw,
                                      struct ieee80211_vif* vif)
{
    struct wifi_hwsim_data* hwsim = hw->priv;
    struct cfg80211_scan_info info = {
        .aborted = true,
    };

   // pr_debug("%d hwsim cancel_hw_scan\n",hw->wiphy);

    cancel_delayed_work_sync(&hwsim->hw_scan);

    mutex_lock(&hwsim->mutex);
    ieee80211_scan_completed(hwsim->hw, &info);
    hwsim->tmp_chan = NULL;
    hwsim->hw_scan_request = NULL;
    hwsim->hw_scan_vif = NULL;
    mutex_unlock(&hwsim->mutex);
}

static void wifi_hwsim_sw_scan(struct ieee80211_hw* hw,
                               struct ieee80211_vif* vif,
                               const u8* mac_addr)
{
    struct wifi_hwsim_data* hwsim = hw->priv;

    mutex_lock(&hwsim->mutex);

    if (hwsim->scanning)
    {
       // pr_debug("two hwsim sw_scans detected!\n");
        goto out;
    }

   // pr_debug("hwsim sw_scan request, prepping stuff\n");

    memcpy(hwsim->scan_addr, mac_addr, ETH_ALEN);
    wifi_hwsim_config_mac_nl(hw, hwsim->scan_addr, true);
    hwsim->scanning = true;
    memset(hwsim->survey_data, 0, sizeof(hwsim->survey_data));

out:
    mutex_unlock(&hwsim->mutex);
}

void wifi_hwsim_sw_scan_complete(struct ieee80211_hw* hw,
                                        struct ieee80211_vif* vif)
{
    struct wifi_hwsim_data* hwsim = hw->priv;

    mutex_lock(&hwsim->mutex);

   // pr_debug("hwsim sw_scan_complete\n");
    hwsim->scanning = false;
    wifi_hwsim_config_mac_nl(hw, hwsim->scan_addr, false);
    eth_zero_addr(hwsim->scan_addr);

    mutex_unlock(&hwsim->mutex);
}

void hw_roc_start(struct work_struct* work)
{
    struct wifi_hwsim_data* hwsim =
        container_of(work, struct wifi_hwsim_data, roc_start.work);

    mutex_lock(&hwsim->mutex);

   // pr_debug( "%d hwsim ROC begins\n",hwsim->hw->wiphy);
    hwsim->tmp_chan = hwsim->roc_chan;
    ieee80211_ready_on_channel(hwsim->hw);

    ieee80211_queue_delayed_work(hwsim->hw, &hwsim->roc_done,
                                 msecs_to_jiffies(hwsim->roc_duration));

    mutex_unlock(&hwsim->mutex);
}

void hw_roc_done(struct work_struct* work)
{
    struct wifi_hwsim_data* hwsim =
        container_of(work, struct wifi_hwsim_data, roc_done.work);

    mutex_lock(&hwsim->mutex);
    ieee80211_remain_on_channel_expired(hwsim->hw);
    hwsim->tmp_chan = NULL;
    mutex_unlock(&hwsim->mutex);
}

int wifi_hwsim_roc(struct ieee80211_hw* hw,
                          struct ieee80211_vif* vif,
                          struct ieee80211_channel* chan,
                          int duration,
                          enum ieee80211_roc_type type)
{
    struct wifi_hwsim_data* hwsim = hw->priv;

    mutex_lock(&hwsim->mutex);
    if (WARN_ON(hwsim->tmp_chan || hwsim->hw_scan_request))
    {
        mutex_unlock(&hwsim->mutex);
        return -EBUSY;
    }

    hwsim->roc_chan = chan;
    hwsim->roc_duration = duration;
    mutex_unlock(&hwsim->mutex);

    // pr_debug( "%d hwsim ROC (%d MHz, %d ms)\n",hw->wiphy,
    //           chan->center_freq, duration);
    ieee80211_queue_delayed_work(hw, &hwsim->roc_start, HZ / 50);

    return 0;
}

int wifi_hwsim_croc(struct ieee80211_hw* hw,
                           struct ieee80211_vif* vif)
{
    struct wifi_hwsim_data* hwsim = hw->priv;

    cancel_delayed_work_sync(&hwsim->roc_start);
    cancel_delayed_work_sync(&hwsim->roc_done);

    mutex_lock(&hwsim->mutex);
    hwsim->tmp_chan = NULL;
    mutex_unlock(&hwsim->mutex);

  //  pr_debug("%d hwsim ROC canceled\n",hw->wiphy);

    return 0;
}

int wifi_hwsim_tx_last_beacon(struct ieee80211_hw* hw)
{
    return 1;
}

int wifi_hwsim_set_rts_threshold(struct ieee80211_hw* hw, u32 value)
{
    return -EOPNOTSUPP;
}

const char wifi_hwsim_gstrings_stats[][ETH_GSTRING_LEN] = {
    "tx_pkts_nic",
    "tx_bytes_nic",
    "rx_pkts_nic",
    "rx_bytes_nic",
    "d_tx_dropped",
    "d_tx_failed",
    "d_ps_mode",
    "d_group",
};

#define WIFI_HWSIM_SSTATS_LEN ARRAY_SIZE(wifi_hwsim_gstrings_stats)

void wifi_hwsim_get_et_strings(struct ieee80211_hw* hw,
                                      struct ieee80211_vif* vif,
                                      u32 sset, u8* data)
{
    if (sset == ETH_SS_STATS)
        memcpy(data, *wifi_hwsim_gstrings_stats,
               sizeof(wifi_hwsim_gstrings_stats));
}

void wifi_hwsim_get_et_stats(struct ieee80211_hw* hw,
                                    struct ieee80211_vif* vif,
                                    struct ethtool_stats* stats, u64* data)
{
    const struct wifi_hwsim_data* ar = hw->priv;
    int i = 0;

    data[i++] = ar->tx_pkts;
    data[i++] = ar->tx_bytes;
    data[i++] = ar->rx_pkts;
    data[i++] = ar->rx_bytes;
    data[i++] = ar->tx_dropped;
    data[i++] = ar->tx_failed;
    data[i++] = ar->ps;
    data[i++] = ar->group;

    WARN_ON(i != WIFI_HWSIM_SSTATS_LEN);
}

int wifi_hwsim_get_et_sset_count(struct ieee80211_hw* hw,
                                        struct ieee80211_vif* vif, int sset)
{
    if (sset == ETH_SS_STATS)
        return WIFI_HWSIM_SSTATS_LEN;
    return 0;
}

int wifi_hwsim_add_chanctx(struct ieee80211_hw* hw,
                                  struct ieee80211_chanctx_conf* ctx)
{
    struct wifi_hwsim_data* hwsim = hw->priv;

    mutex_lock(&hwsim->mutex);
    hwsim->chanctx = ctx;
    mutex_unlock(&hwsim->mutex);
    hwsim_set_chanctx_magic(ctx);
    // pr_debug(  "%d add channel context control: %d MHz/width: %d/cfreqs:%d/%d MHz\n", hw->wiphy,
    //           ctx->def.chan->center_freq, ctx->def.width,
    //           ctx->def.center_freq1, ctx->def.center_freq2);
    return 0;
}

void wifi_hwsim_remove_chanctx(struct ieee80211_hw* hw,
                                      struct ieee80211_chanctx_conf* ctx)
{
    struct wifi_hwsim_data* hwsim = hw->priv;

    mutex_lock(&hwsim->mutex);
    hwsim->chanctx = NULL;
    mutex_unlock(&hwsim->mutex);
    // pr_debug( "%d remove channel context control: %d MHz/width: %d/cfreqs:%d/%d MHz\n", hw->wiphy,
    //           ctx->def.chan->center_freq, ctx->def.width,
    //           ctx->def.center_freq1, ctx->def.center_freq2);
    HWSIM_CHECK_CHANCTX_MAGIC(ctx);
    hwsim_clear_chanctx_magic(ctx);
}

void wifi_hwsim_change_chanctx(struct ieee80211_hw* hw,
                                      struct ieee80211_chanctx_conf* ctx,
                                      u32 changed)
{
    struct wifi_hwsim_data* hwsim = hw->priv;

    mutex_lock(&hwsim->mutex);
    hwsim->chanctx = ctx;
    mutex_unlock(&hwsim->mutex);
    HWSIM_CHECK_CHANCTX_MAGIC(ctx);
    // pr_debug( "%d change channel context control: %d MHz/width: %d/cfreqs:%d/%d MHz\n", hw->wiphy,
    //           ctx->def.chan->center_freq, ctx->def.width,
    //           ctx->def.center_freq1, ctx->def.center_freq2);
}

int wifi_hwsim_assign_vif_chanctx(struct ieee80211_hw* hw,
                                         struct ieee80211_vif* vif,
                                         struct ieee80211_chanctx_conf* ctx)
{
    HWSIM_CHECK_MAGIC(vif);
    HWSIM_CHECK_CHANCTX_MAGIC(ctx);

    return 0;
}

void wifi_hwsim_unassign_vif_chanctx(struct ieee80211_hw* hw,
                                            struct ieee80211_vif* vif,
                                            struct ieee80211_chanctx_conf* ctx)
{
    HWSIM_CHECK_MAGIC(vif);
    HWSIM_CHECK_CHANCTX_MAGIC(ctx);
}

const struct ieee80211_ops wifi_hwsim_ops = {
    .tx = wifi_hwsim_tx,
    .start = wifi_hwsim_start,
    .stop = wifi_hwsim_stop,
    .add_interface = wifi_hwsim_add_interface,
    .change_interface = wifi_hwsim_change_interface,
    .remove_interface = wifi_hwsim_remove_interface,
    .config = wifi_hwsim_config,
    .configure_filter = wifi_hwsim_configure_filter,
    .bss_info_changed = wifi_hwsim_bss_info_changed,
    .tx_last_beacon = wifi_hwsim_tx_last_beacon,
    .sta_add = wifi_hwsim_sta_add,
    .sta_remove = wifi_hwsim_sta_remove,
    .sta_notify = wifi_hwsim_sta_notify,
    .set_tim = wifi_hwsim_set_tim,
    .conf_tx = wifi_hwsim_conf_tx,
    .get_survey = wifi_hwsim_get_survey,
    .ampdu_action = wifi_hwsim_ampdu_action,
    .flush = wifi_hwsim_flush,
    .get_tsf = wifi_hwsim_get_tsf,
    .set_tsf = wifi_hwsim_set_tsf,
    .get_et_sset_count = wifi_hwsim_get_et_sset_count,
    .get_et_stats = wifi_hwsim_get_et_stats,
    .get_et_strings = wifi_hwsim_get_et_strings,
    .sw_scan_start = wifi_hwsim_sw_scan,
    .sw_scan_complete = wifi_hwsim_sw_scan_complete,
};

const struct ieee80211_ops wifi_hwsim_mchan_ops = {
    .tx = wifi_hwsim_tx,
    .start = wifi_hwsim_start,
    .stop = wifi_hwsim_stop,
    .add_interface = wifi_hwsim_add_interface,
    .change_interface = wifi_hwsim_change_interface,
    .remove_interface = wifi_hwsim_remove_interface,
    .config = wifi_hwsim_config,
    .configure_filter = wifi_hwsim_configure_filter,
    .bss_info_changed = wifi_hwsim_bss_info_changed,
    .tx_last_beacon = wifi_hwsim_tx_last_beacon,
    .sta_add = wifi_hwsim_sta_add,
    .sta_remove = wifi_hwsim_sta_remove,
    .sta_notify = wifi_hwsim_sta_notify,
    .set_tim = wifi_hwsim_set_tim,
    .conf_tx = wifi_hwsim_conf_tx,
    .get_survey = wifi_hwsim_get_survey,
    .ampdu_action = wifi_hwsim_ampdu_action,
    .flush = wifi_hwsim_flush,
    .get_tsf = wifi_hwsim_get_tsf,
    .set_tsf = wifi_hwsim_set_tsf,
    .get_et_sset_count = wifi_hwsim_get_et_sset_count,
    .get_et_stats = wifi_hwsim_get_et_stats,
    .get_et_strings = wifi_hwsim_get_et_strings,
    .sta_add = wifi_hwsim_sta_add,
    .sta_remove = wifi_hwsim_sta_remove,
    .set_tim = wifi_hwsim_set_tim,
    .sta_notify = wifi_hwsim_sta_notify,
    .sw_scan_start = wifi_hwsim_sw_scan,
    .sw_scan_complete = wifi_hwsim_sw_scan_complete,
    .ampdu_action = wifi_hwsim_ampdu_action,
    .get_et_sset_count = wifi_hwsim_get_et_sset_count,
    .get_et_stats = wifi_hwsim_get_et_stats,
    .get_et_strings = wifi_hwsim_get_et_strings,
    .add_chanctx = wifi_hwsim_add_chanctx,
    .remove_chanctx = wifi_hwsim_remove_chanctx,
    .change_chanctx = wifi_hwsim_change_chanctx,
    .assign_vif_chanctx = wifi_hwsim_assign_vif_chanctx,
    .unassign_vif_chanctx = wifi_hwsim_unassign_vif_chanctx,
};


int wifi_hwsim_get_radio(struct sk_buff* skb,
                                const struct wifi_hwsim_data* data,
                                u32 portid, u32 seq,
                                struct netlink_callback* cb, int flags)
{
    struct hwsim_new_radio_params param = {};
    int res = -EMSGSIZE;

    void* hdr = genlmsg_put(skb, portid, seq, &hwsim_genl_family, flags,
                            HWSIM_CMD_GET_RADIO);
    if (!hdr)
        return -EMSGSIZE;

    if (cb)
        genl_dump_check_consistent(cb, hdr);

    if (data->alpha2[0] && data->alpha2[1])
        param.reg_alpha2 = data->alpha2;

    param.reg_strict = !!(data->hw->wiphy->regulatory_flags &
        REGULATORY_STRICT_REG);
    param.use_chanctx = data->use_chanctx;
    param.regd = data->regd;
    param.channels = data->channels;
    param.hwname = wiphy_name(data->hw->wiphy);

    res = append_radio_msg(skb, data->idx, &param);
    if (res < 0)
        goto out_err;

    genlmsg_end(skb, hdr);
    return 0;

out_err:
    genlmsg_cancel(skb, hdr);
    return res;
}

void wifi_hwsim_free(void)
{
    struct wifi_hwsim_data* data;
    struct wifi_hwsim_data* tmp;

    spin_lock_bh(&hwsim_radio_lock);
    while ((data = list_first_entry_or_null(&hwsim_radios,
                                            struct wifi_hwsim_data,
                                            list)))
    {
        list_del(&data->list);
        rhashtable_remove_fast(&hwsim_radios_rht, &data->rht,
                               hwsim_rht_params);
        hwsim_radios_generation++;
        spin_unlock_bh(&hwsim_radio_lock);
        wifi_hwsim_del_radio(data, wiphy_name(data->hw->wiphy),
                             NULL);
        spin_lock_bh(&hwsim_radio_lock);
    }
    spin_unlock_bh(&hwsim_radio_lock);
    class_destroy(hwsim_class);
}

struct net_device_ops hwsim_netdev_ops = {
    .ndo_start_xmit = hwsim_mon_xmit,
    .ndo_set_mac_address = eth_mac_addr,
    .ndo_validate_addr = eth_validate_addr,
};

void hwsim_mon_setup(struct net_device* dev)
{
    u8 addr[ETH_ALEN];

    dev->netdev_ops = &hwsim_netdev_ops;
    dev->needs_free_netdev = true;
    ether_setup(dev);
    dev->priv_flags |= IFF_NO_QUEUE;
    dev->type = ARPHRD_IEEE80211_RADIOTAP;
    eth_zero_addr(addr);
    addr[0] = 0x12;
    eth_hw_addr_set(dev, addr);
}

void hwsim_register_wmediumd(const struct net* net, u32 portid)
{
    struct wifi_hwsim_data* data;

    hwsim_net_set_wmediumd(net, portid);

    spin_lock_bh(&hwsim_radio_lock);
    list_for_each_entry(data, &hwsim_radios, list)
    {
        if (data->netgroup == hwsim_net_get_netgroup(net))
            data->wmediumd = portid;
    }
    spin_unlock_bh(&hwsim_radio_lock);
}

int hwsim_cmd_rx(struct sk_buff *skb_2, struct genl_info *info)
{
    struct ieee80211_hdr *hdr;
    struct wifi_hwsim_data *data2;
    struct ieee80211_tx_info *txi;
    struct hwsim_tx_rate *tx_attempts;
    u64 ret_skb_cookie;
    struct sk_buff *skb, *tmp;
    const u8 *src;
    int i;
    bool found = false;
    u32 recv_len = 0, rate_idx, freq, hwsim_flags;

    if (!info->attrs[HWSIM_ATTR_ADDR_TRANSMITTER] ||
        !info->attrs[HWSIM_ATTR_FLAGS] ||
        !info->attrs[HWSIM_ATTR_FRAME_ID] ||
        !info->attrs[HWSIM_ATTR_SIGNAL] ||
        !info->attrs[HWSIM_ATTR_TX_INFO] ||
        !info->attrs[HWSIM_ATTR_RX_RATE] ||
        !info->attrs[HWSIM_ATTR_FREQ])
        goto out;

    if (!info->attrs[HWSIM_ATTR_RECEIVER_INFO]) {
        recv_len = 0;
    } else {
        recv_len = nla_len(info->attrs[HWSIM_ATTR_RECEIVER_INFO]);
    }
    src = (u8 *)nla_data(info->attrs[HWSIM_ATTR_ADDR_TRANSMITTER]);
    hwsim_flags = nla_get_u32(info->attrs[HWSIM_ATTR_FLAGS]);
    ret_skb_cookie = nla_get_u64(info->attrs[HWSIM_ATTR_FRAME_ID]);
    rate_idx = nla_get_u32(info->attrs[HWSIM_ATTR_RX_RATE]);
    freq = nla_get_u32(info->attrs[HWSIM_ATTR_FREQ]);


    data2 = get_hwsim_data_ref_from_addr(src);
    if (!data2)
        goto out;

    if (hwsim_net_get_netgroup(genl_info_net(info)) != data2->netgroup)
        goto out;

    if (info->snd_portid != data2->wmediumd)
        goto out;

    /* look for the skb matching the cookie passed back from user */
    skb_queue_walk_safe(&data2->pending, skb, tmp) {
        u64 skb_cookie;

        txi = IEEE80211_SKB_CB(skb);
        skb_cookie = (u64)txi->rate_driver_data[0];

        if (skb_cookie == ret_skb_cookie) {
            skb_unlink(skb, &data2->pending);
            found = true;
            break;
        }
    }

    /* not found */
    if (!found) {
        pr_err("aprf: frame not found!");
        goto out;
    }


    // send the frame to the destination station
    if (recv_len > 0) {
        struct hwsim_itf_recv_info *recv_info =
            nla_data(info->attrs[HWSIM_ATTR_RECEIVER_INFO]);
        u32 i, len = recv_len/sizeof(struct hwsim_itf_recv_info);
        for (i = 0; i < len; i++) {
            hwsim_clone_frame(skb, recv_info[i].mac_addr,
                      rate_idx, freq, recv_info[i].signal);
        }
    }

    /* Tx info received because the frame was broadcasted on user space,
     so we get all the necessary info: tx attempts and skb control buff */

    tx_attempts = (struct hwsim_tx_rate *)nla_data(
                   info->attrs[HWSIM_ATTR_TX_INFO]);

    /* now send back TX status */
    txi = IEEE80211_SKB_CB(skb);

    ieee80211_tx_info_clear_status(txi);

    for (i = 0; i < IEEE80211_TX_MAX_RATES; i++) {
        txi->status.rates[i].idx = tx_attempts[i].idx;
        txi->status.rates[i].count = tx_attempts[i].count;
    }

    txi->status.ack_signal = nla_get_u32(info->attrs[HWSIM_ATTR_SIGNAL]);

    if (!(hwsim_flags & HWSIM_TX_CTL_NO_ACK) &&
       (hwsim_flags & HWSIM_TX_STAT_ACK)) {
        if (skb->len >= 16) {
            hdr = (struct ieee80211_hdr *) skb->data;
            wifi_hwsim_monitor_ack(data2->channel,
                           hdr->addr2);
        }
        txi->flags |= IEEE80211_TX_STAT_ACK;
    }
    ieee80211_tx_status_irqsafe(data2->hw, skb);
    return 0;
out:
    return -EINVAL;
}

void hwsim_mcast_config_msg(struct sk_buff* mcast_skb,
                                   struct genl_info* info)
{
    if (info)
        genl_notify(&hwsim_genl_family, mcast_skb, info,
                    HWSIM_MCGRP_CONFIG, GFP_KERNEL);
    else
        genlmsg_multicast(&hwsim_genl_family, mcast_skb, 0,
                          HWSIM_MCGRP_CONFIG, GFP_KERNEL);
}

void hwsim_mcast_del_radio(int id, char* hwname,
                                  struct genl_info* info)
{
    struct sk_buff* skb = genlmsg_new(GENLMSG_DEFAULT_SIZE, GFP_KERNEL);
    if (!skb)
        return;

    void* data = genlmsg_put(skb, 0, 0, &hwsim_genl_family, 0,
                             HWSIM_CMD_DEL_RADIO);
    if (!data)
        goto error;

    int ret = nla_put_u32(skb, HWSIM_ATTR_RADIO_ID, id);
    if (ret < 0)
        goto error;

    ret = nla_put(skb, HWSIM_ATTR_RADIO_NAME, strlen(hwname),
                  hwname);
    if (ret < 0)
        goto error;

    genlmsg_end(skb, data);

    hwsim_mcast_config_msg(skb, info);

    return;

error:
    nlmsg_free(skb);
}

struct wifi_hwsim_data* get_hwsim_data_ref_from_addr(u8* addr)
{
    return rhashtable_lookup_fast(&hwsim_radios_rht,
                                  addr,
                                  hwsim_rht_params);
}

int wifi_hwsim_new_radio(struct genl_info* info, struct hwsim_new_radio_params* param)
{
    int err;
    struct wifi_hwsim_data* data;
    const struct ieee80211_ops* ops = &wifi_hwsim_ops;
    struct net* net;
    int n_limits = 0;
   // INIT_LIST_HEAD(&data->interface_list);


    if (WARN_ON(param->channels > 1 && !param->use_chanctx))
        return -EINVAL;

    spin_lock_bh(&hwsim_radio_lock);
    const int idx = hwsim_radio_idx++;
    //pr_info("APRF: Interface #%d\n", idx);
    spin_unlock_bh(&hwsim_radio_lock);

    if (param->use_chanctx)
        ops = &wifi_hwsim_mchan_ops;
    struct ieee80211_hw* hw = ieee80211_alloc_hw_nm(sizeof(*data), ops, param->hwname);
    if (!hw)
    {
        err = -ENOMEM;
        goto failed;
    }
    /* ieee80211_alloc_hw_nm may have used a default name */
    param->hwname = wiphy_name(hw->wiphy);
    if (info)
        net = genl_info_net(info);
    else
        net = &init_net;
    wiphy_net_set(hw->wiphy, net);
    data = hw->priv;
    data->hw = hw;
    spin_lock_init(&data->if_lock);

    data->dev = device_create(hwsim_class, NULL, 0, hw, "wemu%d", idx);
    if (IS_ERR(data->dev))
    {
        err = -ENOMEM;
        goto failed_drvdata;
    }
    data->dev->driver = &wifi_hwsim_driver.driver;
    err = device_bind_driver(data->dev);
    if (err != 0)
    {
        goto failed_bind;
    }

    skb_queue_head_init(&data->pending);

    SET_IEEE80211_DEV(hw, data->dev);
    if (!param->perm_addr)
    {
        u8 addr[ETH_ALEN];
        eth_zero_addr(addr);
        addr[0] = 0xE8;
        addr[1] = 0x28;
        addr[2] = 0xC1;
        addr[3] = idx >> 8;
        addr[4] = idx;
        addr[5] = (idx * 10) % 256;
        memcpy(data->addresses[0].addr, addr, ETH_ALEN);
        /* possible address clash is checked at hash table insertion */
        memcpy(data->addresses[1].addr, addr, ETH_ALEN);
        data->addresses[1].addr[0] |= 0x40;
        hw->wiphy->n_addresses = 2;
        hw->wiphy->addresses = data->addresses;
    }
    else
    {
        memcpy(data->addresses[0].addr, param->perm_addr, ETH_ALEN);
        /* compatibility with automatically generated mac addr */
        memcpy(data->addresses[1].addr, param->perm_addr, ETH_ALEN);
        hw->wiphy->n_addresses = 2;
        hw->wiphy->addresses = data->addresses;
    }

    data->channels = param->channels;
    data->use_chanctx = param->use_chanctx;
    data->idx = idx;
    data->destroy_on_close = param->destroy_on_close;
    data->pos_x = param->pos_x;
    data->pos_y = param->pos_y;
    // Initialize pos_z if used

    mutex_init(&data->pos_mutex);
    if (info)
        data->portid = info->snd_portid;

    /* setup interface limits, only on interface types we support */
    if (param->iftypes & BIT(NL80211_IFTYPE_ADHOC))
    {
        data->if_limits[n_limits].max = 1;
        data->if_limits[n_limits].types = BIT(NL80211_IFTYPE_ADHOC);
        n_limits++;
    }

    if (param->iftypes & HWSIM_DEFAULT_IF_LIMIT) {
        data->if_limits[n_limits].max = 4096;
        /*
         * For this case, we may only support a subset of
         * HWSIM_DEFAULT_IF_LIMIT, therefore we only want to add the
         * bits that both param->iftypes & HWSIM_DEFAULT_IF_LIMIT have.
         */
        data->if_limits[n_limits].types =
            HWSIM_DEFAULT_IF_LIMIT & param->iftypes;
        n_limits++;
    }


    data->if_combination.num_different_channels = 1;
    data->if_combination.radar_detect_widths =
            BIT(NL80211_CHAN_WIDTH_5) |
            BIT(NL80211_CHAN_WIDTH_10) |
            BIT(NL80211_CHAN_WIDTH_20_NOHT) |
            BIT(NL80211_CHAN_WIDTH_20) |
            BIT(NL80211_CHAN_WIDTH_40) |
            BIT(NL80211_CHAN_WIDTH_80) |
            BIT(NL80211_CHAN_WIDTH_160);


    if (!n_limits)
    {
        err = -EINVAL;
        goto failed_hw;
    }

    data->if_combination.max_interfaces = 0;
    int i;
    for (i = 0; i < n_limits; i++)
        data->if_combination.max_interfaces +=
            data->if_limits[i].max;

    data->if_combination.n_limits = n_limits;
    data->if_combination.limits = data->if_limits;

    /*
     * If we actually were asked to support combinations,
     * advertise them - if there's only a single thing like
     * only IBSS then don't advertise it as combinations.
     */
    if (data->if_combination.max_interfaces > 1)
    {
        hw->wiphy->iface_combinations = &data->if_combination;
        hw->wiphy->n_iface_combinations = 1;
    }

    if (param->ciphers)
    {
        memcpy(data->ciphers, param->ciphers,
               param->n_ciphers * sizeof(u32));
        hw->wiphy->cipher_suites = data->ciphers;
        hw->wiphy->n_cipher_suites = param->n_ciphers;
    }

    INIT_DELAYED_WORK(&data->roc_start, hw_roc_start);
    INIT_DELAYED_WORK(&data->roc_done, hw_roc_done);
    INIT_DELAYED_WORK(&data->hw_scan, hw_scan_work);

    hw->queues = 5;
    hw->offchannel_tx_hw_queue = 4;

    ieee80211_hw_set(hw, SUPPORT_FAST_XMIT);
    ieee80211_hw_set(hw, CHANCTX_STA_CSA);
    ieee80211_hw_set(hw, SUPPORTS_HT_CCK_RATES);
    ieee80211_hw_set(hw, QUEUE_CONTROL);
    ieee80211_hw_set(hw, WANT_MONITOR_VIF);
    ieee80211_hw_set(hw, AMPDU_AGGREGATION);
    ieee80211_hw_set(hw, MFP_CAPABLE);
    ieee80211_hw_set(hw, SIGNAL_DBM);
    ieee80211_hw_set(hw, SUPPORTS_PS);
    ieee80211_hw_set(hw, REPORTS_TX_ACK_STATUS);
    ieee80211_hw_set(hw, TDLS_WIDER_BW);
    ieee80211_hw_set(hw, SUPPORTS_MULTI_BSSID);


    ieee80211_hw_set(hw, HOST_BROADCAST_PS_BUFFERING);
    ieee80211_hw_set(hw, PS_NULLFUNC_STACK);
    if (rctbl)
        ieee80211_hw_set(hw, SUPPORTS_RC_TABLE);


    hw->wiphy->flags &= ~WIPHY_FLAG_PS_ON_BY_DEFAULT;
    hw->wiphy->flags |= WIPHY_FLAG_HAS_REMAIN_ON_CHANNEL |
        WIPHY_FLAG_AP_UAPSD |
        WIPHY_FLAG_HAS_CHANNEL_SWITCH;
    hw->wiphy->features |= NL80211_FEATURE_ACTIVE_MONITOR |
        NL80211_FEATURE_AP_MODE_CHAN_WIDTH_CHANGE |
        NL80211_FEATURE_STATIC_SMPS |
        NL80211_FEATURE_DYNAMIC_SMPS |
        NL80211_FEATURE_SCAN_RANDOM_MAC_ADDR;
    wiphy_ext_feature_set(hw->wiphy, NL80211_EXT_FEATURE_VHT_IBSS);
    wiphy_ext_feature_set(hw->wiphy, NL80211_EXT_FEATURE_BEACON_PROTECTION);
    wiphy_ext_feature_set(hw->wiphy,
                          NL80211_EXT_FEATURE_MULTICAST_REGISTRATIONS);
    wiphy_ext_feature_set(hw->wiphy,
                          NL80211_EXT_FEATURE_BEACON_RATE_LEGACY);

    hw->wiphy->interface_modes = param->iftypes;

    /* ask wifi to reserve space for magic */
    hw->vif_data_size = sizeof(struct hwsim_vif_priv);
    hw->sta_data_size = sizeof(struct hwsim_sta_priv);
    hw->chanctx_data_size = sizeof(struct hwsim_chanctx_priv);

    memcpy(data->channels_2ghz, hwsim_channels_2ghz,
           sizeof(hwsim_channels_2ghz));
    memcpy(data->channels_5ghz, hwsim_channels_5ghz,
           sizeof(hwsim_channels_5ghz));
    memcpy(data->channels_6ghz, hwsim_channels_6ghz,
           sizeof(hwsim_channels_6ghz));
    memcpy(data->rates, hwsim_rates, sizeof(hwsim_rates));
    enum nl80211_band band;
    for (band = NL80211_BAND_2GHZ; band < NUM_NL80211_BANDS; band++)
    {
        struct ieee80211_supported_band* sband = &data->bands[band];

        sband->band = band;

        switch (band)
        {
        case NL80211_BAND_2GHZ:
            sband->channels = data->channels_2ghz;
            sband->n_channels = ARRAY_SIZE(hwsim_channels_2ghz);
            sband->bitrates = data->rates;
            sband->n_bitrates = ARRAY_SIZE(hwsim_rates);
            break;
        case NL80211_BAND_5GHZ:
            sband->channels = data->channels_5ghz;
            sband->n_channels = ARRAY_SIZE(hwsim_channels_5ghz);
            sband->bitrates = data->rates + 4;
            sband->n_bitrates = ARRAY_SIZE(hwsim_rates) - 4;

            sband->vht_cap.vht_supported = true;
            sband->vht_cap.cap =
                IEEE80211_VHT_CAP_MAX_MPDU_LENGTH_11454 |
                IEEE80211_VHT_CAP_SUPP_CHAN_WIDTH_160_80PLUS80MHZ |
                IEEE80211_VHT_CAP_RXLDPC |
                IEEE80211_VHT_CAP_SHORT_GI_80 |
                IEEE80211_VHT_CAP_SHORT_GI_160 |
                IEEE80211_VHT_CAP_TXSTBC |
                IEEE80211_VHT_CAP_RXSTBC_4 |
                IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_MASK;
            // sband->vht_cap.vht_mcs_rx_mcs_map =
            //     cpu_to_le16(IEEE80211_VHT_MCS_SUPPORT_0_9 << 0 |
            //         IEEE80211_VHT_MCS_SUPPORT_0_9 << 2 |
            //         IEEE80211_VHT_MCS_SUPPORT_0_9 << 4 |
            //         IEEE80211_VHT_MCS_SUPPORT_0_9 << 6 |
            //         IEEE80211_VHT_MCS_SUPPORT_0_9 << 8 |
            //         IEEE80211_VHT_MCS_SUPPORT_0_9 << 10 |
            //         IEEE80211_VHT_MCS_SUPPORT_0_9 << 12 |
            //         IEEE80211_VHT_MCS_SUPPORT_0_9 << 14);
            // sband->vht_cap.vht_mcs_tx_mcs_map =
            //     sband->vht_cap.vht_mcs_rx_mcs_map;
            break;
        default:
            continue;
        }

        sband->ht_cap.ht_supported = true;
        sband->ht_cap.cap = IEEE80211_HT_CAP_SUP_WIDTH_20_40 |
            IEEE80211_HT_CAP_GRN_FLD |
            IEEE80211_HT_CAP_SGI_20 |
            IEEE80211_HT_CAP_SGI_40 |
            IEEE80211_HT_CAP_DSSSCCK40;
        sband->ht_cap.ampdu_factor = 0x3;
        sband->ht_cap.ampdu_density = 0x6;
        memset(&sband->ht_cap.mcs, 0,
               sizeof(sband->ht_cap.mcs));
        sband->ht_cap.mcs.rx_mask[0] = 0xff;
        sband->ht_cap.mcs.rx_mask[1] = 0xff;
        sband->ht_cap.mcs.tx_params = IEEE80211_HT_MCS_TX_DEFINED;

        wifi_hwsim_he_capab(sband);

        hw->wiphy->bands[band] = sband;
    }

    /* By default all radios belong to the first group */
    data->group = 1;
    mutex_init(&data->mutex);

    data->netgroup = hwsim_net_get_netgroup(net);
    data->wmediumd = hwsim_net_get_wmediumd(net);

    /* Enable frame retransmissions for lossy channels */
    hw->max_rates = 4;
    hw->max_rate_tries = 11;

    if (param->reg_strict)
        hw->wiphy->regulatory_flags |= REGULATORY_STRICT_REG;
    if (param->regd)
    {
        data->regd = param->regd;
        hw->wiphy->regulatory_flags |= REGULATORY_CUSTOM_REG;
        wiphy_apply_custom_regulatory(hw->wiphy, param->regd);
        /* give the regulatory workqueue a chance to run */
        schedule_timeout_interruptible(1);
    }

    if (param->no_vif)
        ieee80211_hw_set(hw, NO_AUTO_VIF);

    wiphy_ext_feature_set(hw->wiphy, NL80211_EXT_FEATURE_CQM_RSSI_LIST);

    hrtimer_init(&data->beacon_timer, CLOCK_MONOTONIC,
                 HRTIMER_MODE_ABS_SOFT);
    data->beacon_timer.function = wifi_hwsim_beacon;

    err = ieee80211_register_hw(hw);
    if (err < 0)
    {
        pr_info("Register error");
        goto failed_hw;
    }

    if (param->reg_alpha2)
    {
        data->alpha2[0] = param->reg_alpha2[0];
        data->alpha2[1] = param->reg_alpha2[1];
        regulatory_hint(hw->wiphy, param->reg_alpha2);
    }

    spin_lock_bh(&hwsim_radio_lock);
    err = rhashtable_insert_fast(&hwsim_radios_rht, &data->rht,
                                 hwsim_rht_params);
    if (err < 0)
    {
        if (info)
        {
            GENL_SET_ERR_MSG(info, "perm addr already present");
            NL_SET_BAD_ATTR(genl_info_extack(info),
                            info->attrs[HWSIM_ATTR_PERM_ADDR]);
        }
        spin_unlock_bh(&hwsim_radio_lock);
        goto failed_final_insert;
    }

    list_add_tail(&data->list, &hwsim_radios);
    hwsim_radios_generation++;
    spin_unlock_bh(&hwsim_radio_lock);

    hwsim_mcast_new_radio(idx, info, param);

    return idx;

failed_final_insert:
    ieee80211_unregister_hw(data->hw);
failed_hw:
    device_release_driver(data->dev);
failed_bind:
    device_unregister(data->dev);
failed_drvdata:
    ieee80211_free_hw(hw);
failed:
    return err;
}

void remove_user_radios(u32 portid)
{
    struct wifi_hwsim_data *entry, *tmp;
    LIST_HEAD(list);

    spin_lock_bh(&hwsim_radio_lock);
    list_for_each_entry_safe(entry, tmp, &hwsim_radios, list)
    {
        if (entry->destroy_on_close && entry->portid == portid)
        {
            list_move(&entry->list, &list);
            rhashtable_remove_fast(&hwsim_radios_rht, &entry->rht,
                                   hwsim_rht_params);
            hwsim_radios_generation++;
        }
    }
    spin_unlock_bh(&hwsim_radio_lock);

    list_for_each_entry_safe(entry, tmp, &list, list)
    {
        list_del(&entry->list);
        wifi_hwsim_del_radio(entry, wiphy_name(entry->hw->wiphy),
                             NULL);
    }
}

int wifi_hwsim_netlink_notify(struct notifier_block* nb,
                                     unsigned long state,
                                     void* _notify)
{
    const struct netlink_notify* notify = _notify;

    if (state != NETLINK_URELEASE)
        return NOTIFY_DONE;

    remove_user_radios(notify->portid);

    if (notify->portid == hwsim_net_get_wmediumd(notify->net))
    {
        // pr_debug( "aprf: eltex_wmediumd released netlink"
        //     " socket, switching to perfect channel medium\n");
        hwsim_register_wmediumd(notify->net, 0);
    }
    return NOTIFY_DONE;
}

struct notifier_block hwsim_netlink_notifier = {
    .notifier_call = wifi_hwsim_netlink_notify,
};

int __init hwsim_init_netlink(void)
{
    int rc = genl_register_family(&hwsim_genl_family);
    if (rc)
        goto failure;

    rc = netlink_register_notifier(&hwsim_netlink_notifier);
    if (rc)
    {
        genl_unregister_family(&hwsim_genl_family);
        goto failure;
    }

    return 0;

failure:
    pr_err("aprf: error occurred in %s\n", __func__);
    return -EINVAL;
}

__net_init int hwsim_init_net(struct net* net)
{
    return hwsim_net_set_netgroup(net);
}

void __net_exit hwsim_exit_net(struct net* net)
{
    struct wifi_hwsim_data *data, *tmp;
    LIST_HEAD(list);

    spin_lock_bh(&hwsim_radio_lock);
    list_for_each_entry_safe(data, tmp, &hwsim_radios, list)
    {
        if (!net_eq(wiphy_net(data->hw->wiphy), net))
            continue;

        /* Radios created in init_net are returned to init_net. */
        if (data->netgroup == hwsim_net_get_netgroup(&init_net))
            continue;

        list_move(&data->list, &list);
        rhashtable_remove_fast(&hwsim_radios_rht, &data->rht,
                               hwsim_rht_params);
        hwsim_radios_generation++;
    }
    spin_unlock_bh(&hwsim_radio_lock);

    list_for_each_entry_safe(data, tmp, &list, list)
    {
        list_del(&data->list);
        wifi_hwsim_del_radio(data,
                             wiphy_name(data->hw->wiphy),
                             NULL);
    }

    ida_simple_remove(&hwsim_netgroup_ida, hwsim_net_get_netgroup(net));
}

struct pernet_operations hwsim_net_ops = {
    .init = hwsim_init_net,
    .exit = hwsim_exit_net,
    .id = &hwsim_net_id,
    .size = sizeof(struct hwsim_net),
};

void hwsim_exit_netlink(void)
{
    netlink_unregister_notifier(&hwsim_netlink_notifier);
    genl_unregister_family(&hwsim_genl_family);
}

/* ensures ciphers only include ciphers listed in 'hwsim_ciphers' array */
bool hwsim_known_ciphers(u32* ciphers, int n_ciphers)
{
    int i;
    for (i = 0; i < n_ciphers; i++)
    {
        int found = 0;
        int j;
        for (j = 0; j < ARRAY_SIZE(hwsim_ciphers); j++)
        {
            if (ciphers[i] == hwsim_ciphers[j])
            {
                found = 1;
                break;
            }
        }

        if (!found)
            return false;
    }

    return true;
}

int hwsim_new_radio_nl(struct sk_buff* msg, struct genl_info* info)
{
    struct hwsim_new_radio_params param = {0};
    const char* hwname = NULL;

    param.reg_strict = info->attrs[HWSIM_ATTR_REG_STRICT_REG];
    param.channels = channels;
    param.destroy_on_close =
        info->attrs[HWSIM_ATTR_DESTROY_RADIO_ON_CLOSE];

    if (info->attrs[HWSIM_ATTR_CHANNELS])
        param.channels = nla_get_u32(info->attrs[HWSIM_ATTR_CHANNELS]);

    if (param.channels < 1)
    {
        GENL_SET_ERR_MSG(info, "must have at least one channel");
        return -EINVAL;
    }

    if (info->attrs[HWSIM_ATTR_POS_X]) {
        param.pos_x = nla_get_u32(info->attrs[HWSIM_ATTR_POS_X]);
    } else {
        param.pos_x = 0; // Default X position
    }

    if (info->attrs[HWSIM_ATTR_POS_Y]) {
        param.pos_y = nla_get_u32(info->attrs[HWSIM_ATTR_POS_Y]);
    } else {
        param.pos_y = 0; // Default Y position
    }

    if (info->attrs[HWSIM_ATTR_NO_VIF])
        param.no_vif = true;

    if (info->attrs[HWSIM_ATTR_USE_CHANCTX])
        param.use_chanctx = true;
    else
        param.use_chanctx = (param.channels >= 1);

    if (info->attrs[HWSIM_ATTR_REG_HINT_ALPHA2])
        param.reg_alpha2 =
            nla_data(info->attrs[HWSIM_ATTR_REG_HINT_ALPHA2]);

    if (info->attrs[HWSIM_ATTR_REG_CUSTOM_REG])
    {
        u32 idx = nla_get_u32(info->attrs[HWSIM_ATTR_REG_CUSTOM_REG]);

        if (idx >= ARRAY_SIZE(hwsim_world_regdom_custom))
            return -EINVAL;

        idx = array_index_nospec(idx,
                                 ARRAY_SIZE(hwsim_world_regdom_custom));
        param.regd = hwsim_world_regdom_custom[idx];
    }

    if (info->attrs[HWSIM_ATTR_PERM_ADDR])
    {
        if (!is_valid_ether_addr(
            nla_data(info->attrs[HWSIM_ATTR_PERM_ADDR])))
        {
            NL_SET_ERR_MSG_ATTR(genl_info_extack(info),
                                info->attrs[HWSIM_ATTR_PERM_ADDR],
                                "MAC is no valid source addr");
            return -EINVAL;
        }

        param.perm_addr = nla_data(info->attrs[HWSIM_ATTR_PERM_ADDR]);
    }

    if (info->attrs[HWSIM_ATTR_IFTYPE_SUPPORT])
    {
        param.iftypes =
            nla_get_u32(info->attrs[HWSIM_ATTR_IFTYPE_SUPPORT]);

        if (param.iftypes & ~HWSIM_IFTYPE_SUPPORT_MASK)
        {
            NL_SET_ERR_MSG_ATTR(genl_info_extack(info),
                                info->attrs[HWSIM_ATTR_IFTYPE_SUPPORT],
                                "cannot support more iftypes than kernel");
            return -EINVAL;
        }
    }
    else
    {
        param.iftypes = HWSIM_IFTYPE_SUPPORT_MASK;
    }

    if (info->attrs[HWSIM_ATTR_CIPHER_SUPPORT])
    {
        const u32 len = nla_len(info->attrs[HWSIM_ATTR_CIPHER_SUPPORT]);

        param.ciphers =
            nla_data(info->attrs[HWSIM_ATTR_CIPHER_SUPPORT]);

        if (len % sizeof(u32))
        {
            NL_SET_ERR_MSG_ATTR(genl_info_extack(info),
                                info->attrs[HWSIM_ATTR_CIPHER_SUPPORT],
                                "bad cipher list length");
            return -EINVAL;
        }

        param.n_ciphers = len / sizeof(u32);

        if (param.n_ciphers > ARRAY_SIZE(hwsim_ciphers))
        {
            NL_SET_ERR_MSG_ATTR(genl_info_extack(info),
                                info->attrs[HWSIM_ATTR_CIPHER_SUPPORT],
                                "too many ciphers specified");
            return -EINVAL;
        }

        if (!hwsim_known_ciphers(param.ciphers, param.n_ciphers))
        {
            NL_SET_ERR_MSG_ATTR(genl_info_extack(info),
                                info->attrs[HWSIM_ATTR_CIPHER_SUPPORT],
                                "unsupported ciphers specified");
            return -EINVAL;
        }
    }

    if (info->attrs[HWSIM_ATTR_RADIO_NAME])
    {
        hwname = kstrndup((char*)nla_data(info->attrs[HWSIM_ATTR_RADIO_NAME]),
                          nla_len(info->attrs[HWSIM_ATTR_RADIO_NAME]),
                          GFP_KERNEL);
        if (!hwname)
            return -ENOMEM;
        param.hwname = hwname;
    }

    const int ret = wifi_hwsim_new_radio(info, &param);
    kfree(hwname);
    return ret;
}

inline int hwsim_register_virtio_driver(void)
{
    return 0;
}

inline void hwsim_unregister_virtio_driver(void)
{
}

int __init init_wifi_hwsim(void)
{
    if (radios < 0)
        return -EINVAL;

    if (channels < 1)
        return -EINVAL;

    int err = rhashtable_init(&hwsim_radios_rht, &hwsim_rht_params);
    if (err)
        return err;

    err = register_pernet_device(&hwsim_net_ops);
    if (err)
        goto out_free_rht;

    err = platform_driver_register(&wifi_hwsim_driver);
    if (err)
        goto out_unregister_pernet;

    err = hwsim_init_netlink();
    if (err)
        goto out_unregister_driver;

    err = hwsim_register_virtio_driver();
    if (err)
        goto out_exit_netlink;
    hwsim_class = class_create(THIS_MODULE,"aprf");
    if (IS_ERR(hwsim_class))
    {
        err = PTR_ERR(hwsim_class);
        goto out_exit_virtio;
    }

    int i;
    for (i = 0; i < radios; i++)
    {
        struct hwsim_new_radio_params param = {0};

        param.channels = channels;
        param.use_chanctx = channels >= 1;
        param.iftypes = HWSIM_IFTYPE_SUPPORT_MASK;

        err = wifi_hwsim_new_radio(NULL, &param);
        if (err < 0)
            goto out_free_radios;
    }

    hwsim_mon = alloc_netdev(0, "wemu%d", NET_NAME_UNKNOWN,
                             hwsim_mon_setup);
    if (hwsim_mon == NULL)
    {
        err = -ENOMEM;
        goto out_free_radios;
    }

    rtnl_lock();
    err = dev_alloc_name(hwsim_mon, hwsim_mon->name);
    if (err < 0)
    {
        rtnl_unlock();
        goto out_free_mon;
    }

    err = register_netdevice(hwsim_mon);
    if (err < 0)
    {
        rtnl_unlock();
        goto out_free_mon;
    }
    rtnl_unlock();

    return 0;

out_free_mon:
    free_netdev(hwsim_mon);
out_free_radios:
    wifi_hwsim_free();
out_exit_virtio:
    hwsim_unregister_virtio_driver();
out_exit_netlink:
    hwsim_exit_netlink();
out_unregister_driver:
    platform_driver_unregister(&wifi_hwsim_driver);
out_unregister_pernet:
    unregister_pernet_device(&hwsim_net_ops);
out_free_rht:
    rhashtable_destroy(&hwsim_radios_rht);
    return err;
}

module_init(init_wifi_hwsim);

void __exit exit_wifi_hwsim(void)
{
    hwsim_exit_netlink();
    wifi_hwsim_free();
    rhashtable_destroy(&hwsim_radios_rht);
    unregister_netdev(hwsim_mon);
    platform_driver_unregister(&wifi_hwsim_driver);
    unregister_pernet_device(&hwsim_net_ops);
}

module_exit(exit_wifi_hwsim);
