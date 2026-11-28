################################################################################
#
# ws03-userland
#
################################################################################

# Sources in this package are local (SITE_METHOD = local). smolrtsp and the
# four header-only libraries it needs are public MIT tarballs, pinned and
# hashed below, fetched at build time. No file extracted from a camera is
# fetched or installed. See PLACEHOLDERS.md.

WS03_USERLAND_SITE = $(WS03_USERLAND_PKGDIR)/src
WS03_USERLAND_SITE_METHOD = local
# The userland is MIT; sensor_sc4336 is the project's GPL-2.0 driver.
WS03_USERLAND_LICENSE = MIT, GPL-2.0
WS03_USERLAND_LICENSE_FILES = ak_rtsp/LICENSE webui/LICENSE \
	sensor_sc4336/sc4336.c

WS03_USERLAND_DEPENDENCIES = anyka-osdrv-ak3918av130

WS03_USERLAND_SMOLRTSP_URL = https://github.com/OpenIPC/smolrtsp/archive/2d879d3657638bbb55fab3ba6149c86d8a8637da.tar.gz
WS03_USERLAND_SMOLRTSP_SHA = fa2e9cb96d10c5e0c615868e5847b1ff98e7f71cbfcabb8cd1c30ac5548b4476
WS03_USERLAND_SLICE99_URL = https://github.com/hirrolot/slice99/archive/refs/tags/v0.7.8.tar.gz
WS03_USERLAND_SLICE99_SHA = 07b06b29d06eb74798d85e34b2b50af330f5480e96457bcbfd20f5c6f61d1a30
WS03_USERLAND_METALANG99_URL = https://github.com/hirrolot/metalang99/archive/refs/tags/v1.13.5.tar.gz
WS03_USERLAND_METALANG99_SHA = f3d1607d76b4b081d3295661c4c2b8d5fde4d5018b1aa409c84fb3a6660ffb90
WS03_USERLAND_DATATYPE99_URL = https://github.com/hirrolot/datatype99/archive/refs/tags/v1.6.5.tar.gz
WS03_USERLAND_DATATYPE99_SHA = f38c077afdb91b7d754321be5d3c4a43ed5420c1ad51514d1de20023960f9a8e
WS03_USERLAND_INTERFACE99_URL = https://github.com/hirrolot/interface99/archive/refs/tags/v1.0.2.tar.gz
WS03_USERLAND_INTERFACE99_SHA = 8bd007c48cf05436ced60884e8e3a05ede46105f3efae9bf29e0f4d30f938f9e

define WS03_USERLAND_FETCH
	mkdir -p $(@D)/dl && \
	wget -q -O $(@D)/dl/$(1).tar.gz $(2) && \
	echo "$(3)  $(@D)/dl/$(1).tar.gz" | sha256sum -c - && \
	tar -xzf $(@D)/dl/$(1).tar.gz -C $(@D)/dl
endef

define WS03_USERLAND_BUILD_CMDS
	$(call WS03_USERLAND_FETCH,smolrtsp,$(WS03_USERLAND_SMOLRTSP_URL),$(WS03_USERLAND_SMOLRTSP_SHA))
	$(call WS03_USERLAND_FETCH,slice99,$(WS03_USERLAND_SLICE99_URL),$(WS03_USERLAND_SLICE99_SHA))
	$(call WS03_USERLAND_FETCH,metalang99,$(WS03_USERLAND_METALANG99_URL),$(WS03_USERLAND_METALANG99_SHA))
	$(call WS03_USERLAND_FETCH,datatype99,$(WS03_USERLAND_DATATYPE99_URL),$(WS03_USERLAND_DATATYPE99_SHA))
	$(call WS03_USERLAND_FETCH,interface99,$(WS03_USERLAND_INTERFACE99_URL),$(WS03_USERLAND_INTERFACE99_SHA))
	smol=$(@D)/dl/smolrtsp-2d879d3657638bbb55fab3ba6149c86d8a8637da; \
	inc="-I$(@D)/ak_rtsp -I$$smol/include \
		-I$(@D)/dl/slice99-0.7.8 \
		-I$(@D)/dl/datatype99-1.6.5 \
		-I$(@D)/dl/interface99-1.0.2 \
		-I$(@D)/dl/metalang99-1.13.5/include"; \
	cflags="-std=gnu99 -mcpu=arm926ej-s -mfloat-abi=soft -Os -Wall -DSMOLRTSP_WITH_H264 $$inc"; \
	printf '#pragma once\n#define BUILD_NUMBER 2\n#define BUILD_TIMESTAMP "%s"\n#define GIT_HASH "%s"\n' \
		"$$(date -u +%F\ %T)" "ws03-userland" > $(@D)/ak_rtsp/version_info.h; \
	srcs="$(@D)/ak_rtsp/main.c $(@D)/ak_rtsp/isp.c $(@D)/ak_rtsp/vi.c \
		$(@D)/ak_rtsp/venc.c $(@D)/ak_rtsp/audio.c $(@D)/ak_rtsp/g711.c \
		$(@D)/ak_rtsp/jpeg_enc.c $(@D)/ak_rtsp/rtsp.c $(@D)/ak_rtsp/ircut.c \
		$(@D)/ak_rtsp/ae.c $(@D)/ak_rtsp/aec_custom.c $(@D)/ak_rtsp/night.c \
		$(@D)/ak_rtsp/control.c $(@D)/ak_rtsp/version.c \
		$$smol/src/*.c $$smol/src/types/*.c $$smol/src/writer/*.c \
		$$smol/src/transport/*.c $$smol/src/nal/h264.c"; \
	$(TARGET_CC) $$cflags -o $(@D)/ak_rtsp/ak_rtsp $$srcs -pthread -static; \
	$(TARGET_CC) -mcpu=arm926ej-s -Os -Wall -Wextra -Werror \
		-o $(@D)/webui/ws03-ctrl $(@D)/webui/ws03_ctrl.c; \
	$(TARGET_CC) -mcpu=arm926ej-s -Os -Wall -Wextra -Werror \
		-o $(@D)/webui/ws03-onvif $(@D)/webui/ws03_onvif.c
	$(LINUX_MAKE_ENV) $(MAKE) -C $(LINUX_DIR) $(LINUX_MAKE_FLAGS) \
		KBUILD_EXTRA_SYMBOLS=$(@D)/sensor_sc4336/ak_i2c.symvers \
		PWD=$(@D)/sensor_sc4336 M=$(@D)/sensor_sc4336 modules
endef

define WS03_USERLAND_INSTALL_TARGET_CMDS
	$(INSTALL) -m 0755 -d $(TARGET_DIR)/usr/bin $(TARGET_DIR)/ak
	$(INSTALL) -m 0755 -D $(@D)/ak_rtsp/ak_rtsp $(TARGET_DIR)/usr/bin/ak_rtsp
	ln -sf /usr/bin/ak_rtsp $(TARGET_DIR)/ak/ak_rtsp
	$(INSTALL) -m 0755 -D $(@D)/webui/ws03-ctrl $(TARGET_DIR)/usr/bin/ws03-ctrl
	$(INSTALL) -m 0755 -D $(@D)/webui/ws03-onvif $(TARGET_DIR)/usr/bin/ws03-onvif
	$(INSTALL) -m 0755 -d $(TARGET_DIR)/lib/modules/$(LINUX_VERSION_PROBED)/anyka
	$(INSTALL) -m 0644 $(@D)/sensor_sc4336/sensor_sc4336.ko \
		$(TARGET_DIR)/lib/modules/$(LINUX_VERSION_PROBED)/anyka/
endef

# Shell, HTML and the placeholder note are applied by late-overlays.list,
# after the shared overlay, so S50dropbear (no blank-password -B) wins.

$(eval $(generic-package))
