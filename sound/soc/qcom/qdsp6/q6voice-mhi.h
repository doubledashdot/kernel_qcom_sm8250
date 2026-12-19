/* SPDX-License-Identifier: GPL-2.0 */
#ifndef Q6VOICE_MHI_H
#define Q6VOICE_MHI_H

#include <linux/soc/qcom/apr.h>

int q6voice_mhi_register(struct device *dev);
int q6voice_mhi_get(struct device *dev);
void q6voice_mhi_put(struct device *dev);
bool q6voice_mhi_response(const struct apr_resp_pkt *pkt);

#endif
