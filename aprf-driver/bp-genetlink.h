#ifndef BP_GENETLINK_H
#define BP_GENETLINK_H

#include <net/genetlink.h>
#include <linux/version.h>

inline void __bp_genl_info_userhdr_set(struct genl_info *info, void *userhdr)
{
 info->userhdr = userhdr;
}

inline void *__bp_genl_info_userhdr(const struct genl_info *info)
{
 return info->userhdr;
}

 /* For patches applied */
inline struct netlink_ext_ack *genl_info_extack(const struct genl_info *info)
{
 return info->extack;
}

 /* For patches applied */
inline struct netlink_ext_ack *genl_callback_extack(const struct netlink_callback *cb)
{
 return cb->extack;
}

 /* Calculate userhdr */
inline void *genl_info_userhdr(const struct genl_info *info)
{
 return (u8 *)info->genlhdr + GENL_HDRLEN;
}

#define __genl_ro_after_init __ro_after_init

#endif /* BP_GENETLINK_H */
