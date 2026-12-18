/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MT6357_ACCDET_H_
#define _MT6357_ACCDET_H_

struct snd_soc_component;
struct snd_soc_jack;

#if IS_ENABLED(CONFIG_SND_SOC_MT6357_ACCDET)
int mt6357_accdet_enable_jack_detect(struct snd_soc_component *component,
				     struct snd_soc_jack *jack);
#else
static inline int mt6357_accdet_enable_jack_detect(struct snd_soc_component *component,
						   struct snd_soc_jack *jack)
{
	return -EOPNOTSUPP;
}
#endif
#endif
