#ifndef APRF_REGDOMAIN_H
#define APRF_REGDOMAIN_H

#include "cfg80211.h"

const struct ieee80211_regdomain hwsim_world_regdom_custom_01 = {
    .n_reg_rules = 5,
    .alpha2 = "99",
    .reg_rules = {
        REG_RULE(2412-10, 2462+10, 40, 0, 20, 0),
        REG_RULE(2484-10, 2484+10, 40, 0, 20, 0),
        REG_RULE(5150-10, 5240+10, 40, 0, 30, 0),
        REG_RULE(5745-10, 5825+10, 40, 0, 30, 0),
        REG_RULE(5855-10, 5925+10, 40, 0, 33, 0),
    }
};

const struct ieee80211_regdomain hwsim_world_regdom_custom_02 = {
    .n_reg_rules = 3,
    .alpha2 = "99",
    .reg_rules = {
        REG_RULE(2412-10, 2462+10, 40, 0, 20, 0),
        REG_RULE(5725-10, 5850+10, 40, 0, 30, NL80211_RRF_NO_IR),
        REG_RULE(5855-10, 5925+10, 40, 0, 33, 0),
    }
};

const struct ieee80211_regdomain hwsim_world_regdom_custom_03 = {
    .n_reg_rules = 6,
    .alpha2 = "99",
    .reg_rules = {
        REG_RULE(2412 - 10, 2462 + 10, 40, 0, 20, 0),
        REG_RULE(2484 - 10, 2484 + 10, 40, 0, 20, 0),
        REG_RULE(5150 - 10, 5240 + 10, 40, 0, 30, 0),
        REG_RULE(5745 - 10, 5825 + 10, 40, 0, 30, 0),
        REG_RULE(5855 - 10, 5925 + 10, 40, 0, 33, 0),
        REG_RULE(5955 - 10, 7125 + 10, 320, 0, 33, 0),
    }
};

const struct ieee80211_regdomain* hwsim_world_regdom_custom[] = {
    &hwsim_world_regdom_custom_01,
    &hwsim_world_regdom_custom_02,
    &hwsim_world_regdom_custom_03,
};

#endif /* APRF_REGDOMAIN_H */
