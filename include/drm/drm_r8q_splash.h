/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef DRM_R8Q_SPLASH_H
#define DRM_R8Q_SPLASH_H

struct drm_sysfb_device;
struct resource;

#ifdef CONFIG_DRM_R8Q_SPLASH
int r8q_splash_prepare(struct drm_sysfb_device *sysfb, const struct resource *mem);
void r8q_splash_detach(struct drm_sysfb_device *sysfb);
void drm_r8q_splash_frame_done(void);
#else
static inline int r8q_splash_prepare(struct drm_sysfb_device *sysfb,
				    const struct resource *mem)
{
	return 0;
}

static inline void r8q_splash_detach(struct drm_sysfb_device *sysfb) {}
static inline void drm_r8q_splash_frame_done(void) {}
#endif

#endif
